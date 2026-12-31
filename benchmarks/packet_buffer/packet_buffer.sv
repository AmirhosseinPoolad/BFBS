// Shared-memory packet buffer with per-queue admission thresholds and a deficit round-robin scheduler.
//
// Packets arrive on one 128-bit stream with a queue number, are cut into 64-byte cells and stored in a memory that all
// queues share. A packet joins its queue once it is complete, and leaves in the order the scheduler picks.
//
// Time runs in slots of four clocks. A slot takes in at most one cell and sends at most one, so both directions carry one
// beat per clock when cells are full; a shorter last cell still uses its slot. Clocks 0 and 1 of a slot hold the arrival
// transaction (read queue state, then decide and write), clocks 2 and 3 the departure of a cell and one scheduler step.
// Each transaction sees everything the one before wrote, and every memory needs one read and one write port only.
//
// Links. next_mem chains the cells of a packet and the free cells. link_mem, indexed by the first cell of a packet, holds
// first cell and length of the packet behind it in the queue. Cells never used so far come from a counter, so the free
// list needs no initialisation; only the queue state is cleared after reset, which takes QUEUES + 1 clocks.
//
// Admission, per cell: a cell is stored if a cell is free and the number of cells of its queue (packet in progress
// included) is below both cfg_limit and the dynamic threshold free * 2^cfg_alpha / 16. If a cell is refused, if the
// packet is longer than 16383 bytes, or if s_err is set with its last beat, the whole packet is dropped: its cells go
// back to the free list in one step, the rest of it is ignored, and drop_valid pulses once with
//   drop_reason  0 no free cell, 1 limit or threshold, 2 too long, 3 s_err   (highest number wins)
//
// Scheduler: queues with packets wait in a ring in the order they became active. The queue at the front gets its quantum
// (bytes) added to its deficit once per visit and sends packets while the first one fits the deficit. Then it moves to
// the back, or leaves the ring with the deficit cleared when it is empty. Each scheduler step takes one slot: send a
// packet or move on. Quantum 0 holds a
// queue once its deficit is used up. sched_en = 0 stops new picks, packets picked before still leave.
//
// s_*: valid/ready, s_queue on the first beat, s_mod = valid bytes - 1 on the last beat (byte 0 in bits 7:0), s_err on the
//      last beat. s_ready does not depend on the free space.
// m_*: valid/ready, m_queue on every beat, m_mod on the last beat (15 on others), unused bytes are not defined.
// cfg_*: write port of the queue parameters, taken while cfg_ready (always after the clearing). Defaults after reset:
//      limit CELLS, alpha 4 (threshold = free cells), quantum 1518.
// rst is synchronous, active high.
module packet_buffer #(
  parameter  int CELLS  = 8192,                 // power of two
  parameter  int QUEUES = 128,                  // power of two
  localparam int CW = $clog2(CELLS),
  localparam int QW = $clog2(QUEUES),
  localparam int LW = 14                        // packet length and quantum
) (
  input  logic          clk,
  input  logic          rst,

  input  logic          s_valid,
  output logic          s_ready,
  input  logic [127:0]  s_data,
  input  logic [QW-1:0] s_queue,
  input  logic          s_last,
  input  logic [3:0]    s_mod,
  input  logic          s_err,

  output logic          m_valid,
  input  logic          m_ready,
  output logic [127:0]  m_data,
  output logic [QW-1:0] m_queue,
  output logic          m_last,
  output logic [3:0]    m_mod,

  input  logic          cfg_valid,
  output logic          cfg_ready,
  input  logic [QW-1:0] cfg_queue,
  input  logic [CW:0]   cfg_limit,
  input  logic [2:0]    cfg_alpha,
  input  logic [LW-1:0] cfg_quantum,
  input  logic          sched_en,

  output logic          drop_valid,
  output logic [QW-1:0] drop_queue,
  output logic [1:0]    drop_reason,
  output logic [CW:0]   free_cells
);
  // -------------------------------------------------------------------------------------------------------------------
  // Slot phase and clearing of the queue state.
  logic [1:0]    ph;
  logic [QW:0]   clr_cnt;
  logic          clr;
  logic [QW-1:0] clr_q;
  assign clr       = !clr_cnt[QW];
  assign clr_q     = clr_cnt[QW-1:0];
  assign cfg_ready = !clr;
  always_ff @(posedge clk) begin
    ph <= ph + 2'd1;
    if (clr) clr_cnt <= clr_cnt + 1'b1;
    if (rst) begin
      ph      <= '0;
      clr_cnt <= '0;
    end
  end

  // -------------------------------------------------------------------------------------------------------------------
  // Input buffer of four cells. A cell counts as present once it is complete.
  typedef struct packed {
    logic [QW-1:0] queue;
    logic          first;
    logic          last;
    logic          err;
    logic [6:0]    bytes;                       // 1..64
  } cell_t;

  logic [127:0]    in_mem [16];
  logic [127:0]    in_q;
  cell_t [3:0]     in_desc;
  cell_t           d, a;                        // cell at the front, cell in the arrival transaction
  logic [2:0]      in_cells;
  logic [1:0]      in_wc, in_rc, in_wb;
  logic            in_first, in_done, in_pop;
  logic [QW-1:0]   in_queue;
  logic [3:0]      in_ra;

  assign s_ready = !clr && !in_cells[2];
  assign in_done = s_valid && s_ready && (s_last || in_wb == 2'd3);
  assign d       = in_desc[in_rc];

  always_ff @(posedge clk) begin
    if (s_valid && s_ready) in_mem[{in_wc, in_wb}] <= s_data;
    in_q <= in_mem[in_ra];
  end
  always_ff @(posedge clk) begin
    if (s_valid && s_ready) begin
      in_wb <= in_wb + 2'd1;
      if (in_first && in_wb == 2'd0) in_queue <= s_queue;
    end
    if (in_done) begin
      in_desc[in_wc] <= {(in_first && in_wb == 2'd0) ? s_queue : in_queue, in_first, s_last, s_last && s_err,
                         s_last ? {1'b0, in_wb, s_mod} + 7'd1 : 7'd64};
      in_wc    <= in_wc + 2'd1;
      in_wb    <= '0;
      in_first <= s_last;
    end
    in_cells <= in_cells + 3'(in_done) - 3'(in_pop);
    if (rst) begin
      in_cells <= '0;
      in_wc    <= '0;
      in_wb    <= '0;
      in_first <= 1'b1;
    end
  end

  // -------------------------------------------------------------------------------------------------------------------
  // Queue memories, one read and one write port each.
  logic [CW:0]        npkt_mem  [QUEUES];       // packets in the queue
  logic [CW:0]        ncell_mem [QUEUES];       // cells held, packet in progress included
  logic [CW-1:0]      tail_mem  [QUEUES];       // first cell of the last packet
  logic [CW+LW-1:0]   head_mem  [QUEUES];       // first cell and length of the first packet
  logic [LW-1:0]      defi_mem  [QUEUES];       // deficit; what is kept is below a packet length or the quantum
  logic [CW+3:0]      lim_mem   [QUEUES];       // {limit, alpha}
  logic [LW-1:0]      quan_mem  [QUEUES];
  logic [QW-1:0]      ring_mem  [QUEUES];       // active queues
  logic [CW-1:0]      next_mem  [CELLS];
  logic [CW+LW-1:0]   link_mem  [CELLS];
  logic [127:0]       cell_mem  [4*CELLS];

  logic [CW:0]        npkt_q, ncell_q, npkt_wd, ncell_wd, limit;
  logic [2:0]         alpha;
  logic [CW-1:0]      tail_q, next_q, next_ra, next_wa, next_wd, head_cell, link_cell;
  logic [LW-1:0]      head_len, link_len, quantum;
  logic [LW-1:0]      defi_q, defi_wd;
  logic [QW-1:0]      cur, npkt_wa, ncell_wa, head_wa, ring_wd;
  logic [CW+LW-1:0]   head_wd;
  logic               npkt_we, ncell_we, head_we, defi_we, ring_we, next_we, commit;

  // -------------------------------------------------------------------------------------------------------------------
  // Arrival transaction: state read in clock 0 and used in clock 1.
  logic               in_go;                    // clock 1 with a cell
  logic               dropping;                 // rest of a dropped packet
  logic [CW-1:0]      p_first, p_prev;          // first and latest cell of the packet in progress
  logic [LW-7:0]      p_cells;                  // its cells so far; at most 255 are ever given back
  logic [LW-1:0]      p_len;
  logic [CW-1:0]      free_top, new_cell, pkt_first;
  logic [CW:0]        list_cnt, fresh_cnt;      // cells in the free list, cells used at least once
  logic [LW:0]        len_n;
  logic [CW+7:0]      thresh;
  logic               too_long, below, accept, refuse, alloc_q;

  assign in_pop   = in_go && ph == 2'd1;
  assign new_cell = (list_cnt != '0) ? free_top : fresh_cnt[CW-1:0];
  assign len_n    = {1'b0, a.first ? LW'(0) : p_len} + (LW+1)'(a.bytes);
  assign too_long = len_n[LW];
  assign thresh   = {7'd0, free_cells} << alpha;
  assign below    = (ncell_q < limit) && ({3'd0, ncell_q, 4'd0} < thresh);
  assign accept   = in_pop && !dropping && !a.err && !too_long && below && free_cells != '0;
  assign refuse   = in_pop && !dropping && !accept;
  assign commit   = accept && a.last;
  assign pkt_first = a.first ? new_cell : p_first;

  always_ff @(posedge clk) begin
    if (ph == 2'd0) begin
      in_go <= (in_cells != '0);
      a     <= d;
    end
    if (accept) begin
      p_first <= pkt_first;
      p_prev  <= new_cell;
      p_cells <= (a.first ? '0 : p_cells) + 1'b1;
      p_len   <= len_n[LW-1:0];
    end
    if (in_pop) begin
      in_rc    <= in_rc + 2'd1;
      dropping <= !a.last && !accept;
    end
    drop_valid  <= refuse;
    drop_queue  <= a.queue;
    drop_reason <= a.err ? 2'd3 : too_long ? 2'd2 : (free_cells != '0) ? 2'd1 : 2'd0;
    if (rst) begin
      in_go      <= 1'b0;
      in_rc      <= '0;
      dropping   <= 1'b0;
      drop_valid <= 1'b0;
    end
  end

  // -------------------------------------------------------------------------------------------------------------------
  // Departure of cells: e_* is the packet being sent.
  logic               e_valid, e_go, e_last;    // e_go: a cell leaves in this slot, set for clock 3
  logic [CW-1:0]      e_cell;
  logic [QW-1:0]      e_queue;
  logic [LW-1:0]      e_left;                   // bytes still to send
  logic               p_valid;                  // packet picked and waiting for e_*
  logic [CW-1:0]      p_cell;
  logic [QW-1:0]      p_queue;
  logic [LW-1:0]      p_left;
  logic               e_free, e_load;
  logic [2:0]         out_cells;                // cells on the way or in the output buffer

  assign e_last = (e_left <= LW'(64));
  assign e_free = e_go && ph == 2'd3;
  assign e_load = ph == 2'd3 && p_valid && (!e_valid || (e_go && e_last));

  // Scheduler step.
  logic               r_valid, visit;           // a queue is at the front; its quantum is still to be added
  logic               s_go, s_send, s_empty, s_leave, adv;
  logic [QW-1:0]      adv_q;
  logic [QW-1:0]      ring_rp, ring_wp;
  logic [QW:0]        ring_cnt;
  logic [LW:0]        credit;

  assign s_go    = ph == 2'd3 && r_valid && sched_en && (!p_valid || e_load);
  assign credit  = {1'b0, defi_q} + (visit ? {1'b0, quantum} : '0);
  assign s_send  = s_go && ({1'b0, head_len} <= credit);
  assign s_empty = (npkt_q == (CW+1)'(1));
  assign s_leave = s_go && (!s_send || s_empty);     // the front of the ring moves on

  always_ff @(posedge clk) begin
    if (ph == 2'd2) e_go <= e_valid && !out_cells[2];
    if (e_free) begin
      e_cell <= next_q;
      e_left <= e_left - LW'(64);
      if (e_last) e_valid <= 1'b0;
    end
    if (e_load) begin
      e_valid <= 1'b1;
      e_cell  <= p_cell;
      e_queue <= p_queue;
      e_left  <= p_left;
      p_valid <= 1'b0;
    end
    if (s_send) begin
      p_valid <= 1'b1;
      p_cell  <= head_cell;
      p_queue <= cur;
      p_left  <= head_len;
    end
    adv   <= s_send && !s_empty;                // clock 0 puts the packet behind at the head of the queue
    adv_q <= cur;
    if (ph == 2'd0) r_valid <= (ring_cnt != '0);
    if (s_go)       visit   <= s_leave;
    if (s_leave)    ring_rp <= ring_rp + 1'b1;
    if (ring_we)    ring_wp <= ring_wp + 1'b1;
    ring_cnt <= ring_cnt + (QW+1)'(ring_we) - (QW+1)'(s_leave);
    if (rst) begin
      e_valid  <= 1'b0;
      e_go     <= 1'b0;
      p_valid  <= 1'b0;
      adv      <= 1'b0;
      r_valid  <= 1'b0;
      visit    <= 1'b1;
      ring_rp  <= '0;
      ring_wp  <= '0;
      ring_cnt <= '0;
    end
  end

  // -------------------------------------------------------------------------------------------------------------------
  // Free cells.
  always_ff @(posedge clk) begin
    alloc_q <= accept && list_cnt != '0;
    if (accept) begin
      free_cells <= free_cells - 1'b1;
      if (list_cnt != '0) list_cnt <= list_cnt - 1'b1;
      else                fresh_cnt <= fresh_cnt + 1'b1;
    end
    if (refuse && !a.first) begin               // the chain of the packet goes on top of the free list
      free_cells <= free_cells + (CW+1)'(p_cells);
      list_cnt   <= list_cnt + (CW+1)'(p_cells);
      free_top   <= p_first;
    end
    if (alloc_q) free_top <= next_q;            // clock 2
    if (e_free) begin                           // clock 3
      free_cells <= free_cells + 1'b1;
      list_cnt   <= list_cnt + 1'b1;
      free_top   <= e_cell;
    end
    if (rst) begin
      alloc_q    <= 1'b0;
      free_cells <= (CW+1)'(CELLS);
      list_cnt   <= '0;
      fresh_cnt  <= '0;
    end
  end

  // Clock 1: follow the free list, link the new cell or splice a dropped packet. Clocks 2 and 3: follow and free a cell.
  assign next_ra = (ph == 2'd1) ? free_top : e_cell;
  assign next_we = (accept && !a.first) || (refuse && !a.first) || e_free;
  assign next_wa = e_free ? e_cell : p_prev;
  assign next_wd = accept ? new_cell : free_top;
  always_ff @(posedge clk) begin
    if (next_we) next_mem[next_wa] <= next_wd;
    next_q <= next_mem[next_ra];
  end

  // -------------------------------------------------------------------------------------------------------------------
  // Queue state.
  assign npkt_we = clr || commit || s_send;
  assign npkt_wa = clr ? clr_q : s_send ? cur : a.queue;
  assign npkt_wd = clr ? '0 : s_send ? npkt_q - 1'b1 : npkt_q + 1'b1;
  always_ff @(posedge clk) begin
    if (npkt_we) npkt_mem[npkt_wa] <= npkt_wd;
    npkt_q <= npkt_mem[ph[1] ? cur : d.queue];
  end

  assign ncell_we = clr || accept || (refuse && !a.first) || e_free;
  assign ncell_wa = clr ? clr_q : e_free ? e_queue : a.queue;
  assign ncell_wd = clr ? '0 : accept ? ncell_q + 1'b1 : ncell_q - (e_free ? (CW+1)'(1) : (CW+1)'(p_cells));
  always_ff @(posedge clk) begin
    if (ncell_we) ncell_mem[ncell_wa] <= ncell_wd;
    ncell_q <= ncell_mem[ph[1] ? e_queue : d.queue];
  end

  always_ff @(posedge clk) begin
    if (commit) tail_mem[a.queue] <= pkt_first;
    tail_q <= tail_mem[d.queue];
  end
  always_ff @(posedge clk) begin
    // Not for an empty queue: its old tail cell may belong to another packet by now.
    if (commit && npkt_q != '0) link_mem[tail_q] <= {pkt_first, len_n[LW-1:0]};
    {link_cell, link_len} <= link_mem[head_cell];
  end

  // The head is written with the first packet of an empty queue, or in clock 0 after a packet was picked.
  assign head_we = adv || (commit && npkt_q == '0);
  assign head_wa = adv ? adv_q : a.queue;
  assign head_wd = adv ? {link_cell, link_len} : {pkt_first, len_n[LW-1:0]};
  always_ff @(posedge clk) begin
    if (head_we) head_mem[head_wa] <= head_wd;
    {head_cell, head_len} <= head_mem[cur];
  end

  assign defi_we = clr || s_go;
  assign defi_wd = (clr || (s_send && s_empty)) ? '0 : LW'(s_send ? credit - {1'b0, head_len} : credit);
  always_ff @(posedge clk) begin
    if (defi_we) defi_mem[clr ? clr_q : cur] <= defi_wd;
    defi_q <= defi_mem[cur];
  end

  assign ring_we = (commit && npkt_q == '0) || (s_go && !s_send);
  assign ring_wd = (ph == 2'd1) ? a.queue : cur;
  always_ff @(posedge clk) begin
    if (ring_we) ring_mem[ring_wp] <= ring_wd;
    if (ph == 2'd0) cur <= ring_mem[ring_rp];
  end

  always_ff @(posedge clk) begin
    if (clr)            lim_mem[clr_q] <= {(CW+1)'(CELLS), 3'd4};
    else if (cfg_valid) lim_mem[cfg_queue] <= {cfg_limit, cfg_alpha};
    {limit, alpha} <= lim_mem[d.queue];
  end
  always_ff @(posedge clk) begin
    if (clr)            quan_mem[clr_q] <= LW'(1518);
    else if (cfg_valid) quan_mem[cfg_queue] <= cfg_quantum;
    quantum <= quan_mem[cur];
  end

  // -------------------------------------------------------------------------------------------------------------------
  // Cell memory. The four beats of an accepted cell are written from clock 2 to clock 1 of the next slot. Those of a
  // departing cell are read in clocks 0 to 3 of the next slot, always ahead of the writes after the cell is used again.
  logic               w_act, r_act, r_v, o_pop;
  logic [CW-1:0]      w_cell, r_cell;
  logic [1:0]         in_row;
  logic [127:0]       r_q;
  logic [1:0]         r_end;                    // last beat of the cell
  logic [3:0]         r_mod;
  logic               r_last;
  logic [QW-1:0]      r_queue;
  logic [LW-1:0]      e_left_m1;

  typedef struct packed {
    logic             cell_end;
    logic             last;
    logic [3:0]       mod;
    logic [QW-1:0]    queue;
  } tag_t;
  tag_t               r_tag, m_tag;

  assign in_ra     = {(ph == 2'd1) ? in_rc : in_row, ph - 2'd1};
  assign e_left_m1 = e_left - 1'b1;

  always_ff @(posedge clk) begin
    if (w_act) cell_mem[{w_cell, ph - 2'd2}] <= in_q;
    r_q <= cell_mem[{r_cell, ph}];
  end
  always_ff @(posedge clk) begin
    if (ph == 2'd1) begin
      w_act  <= accept;
      w_cell <= new_cell;
      in_row <= in_rc;
    end
    if (ph == 2'd3) begin
      r_act   <= e_go;
      r_cell  <= e_cell;
      r_queue <= e_queue;
      r_last  <= e_last;
      r_end   <= e_last ? e_left_m1[5:4] : 2'd3;
      r_mod   <= e_last ? e_left_m1[3:0] : 4'd15;
    end
    r_v   <= r_act && (ph <= r_end);
    r_tag <= {ph == r_end, r_last && ph == r_end, (ph == r_end) ? r_mod : 4'd15, r_queue};
    if (rst) begin
      w_act <= 1'b0;
      r_act <= 1'b0;
      r_v   <= 1'b0;
    end
  end

  // Output buffer: 16 beats, room for the four cells that may be under way.
  logic [127+$bits(tag_t):0] out_mem [16];
  logic [3:0]                o_wp, o_rp;
  logic [4:0]                o_cnt;

  assign o_pop   = (o_cnt != '0) && (!m_valid || m_ready);
  assign m_last  = m_tag.last;
  assign m_mod   = m_tag.mod;
  assign m_queue = m_tag.queue;
  always_ff @(posedge clk) begin
    if (r_v)   out_mem[o_wp] <= {r_tag, r_q};
    if (o_pop) {m_tag, m_data} <= out_mem[o_rp];
  end
  always_ff @(posedge clk) begin
    if (r_v)   o_wp <= o_wp + 4'd1;
    if (o_pop) o_rp <= o_rp + 4'd1;
    o_cnt <= o_cnt + 5'(r_v) - 5'(o_pop);
    if (o_pop)        m_valid <= 1'b1;
    else if (m_ready) m_valid <= 1'b0;
    out_cells <= out_cells + 3'(e_free) - 3'(m_valid && m_ready && m_tag.cell_end);
    if (rst) begin
      o_wp      <= '0;
      o_rp      <= '0;
      o_cnt     <= '0;
      m_valid   <= 1'b0;
      out_cells <= '0;
    end
  end
endmodule
