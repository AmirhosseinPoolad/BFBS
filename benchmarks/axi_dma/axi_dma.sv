// axi_dma: scatter-gather DMA engine, memory to memory, one 64-bit AXI4 master port, 32-bit byte addresses.
//
// The host writes a chain of descriptors into memory and starts the engine with the address of the first. A descriptor has 32 bytes
// and is 32-byte aligned (the low five bits of descriptor addresses are ignored):
//   byte  0  next    address of the next descriptor
//   byte  4  control bits 23:0 length in bytes, 0 allowed; bit 29 last of the chain; bit 30 fence; bit 31 interrupt when done
//   byte  8  src     any byte address
//   byte 12  dst     any byte address, independent of src
//   byte 16  status  written by the engine when the descriptor is done: bits 23:0 length, bit 24 one, bit 32 a read of the
//                    data failed, bit 33 a write failed, the others zero (8 bytes)
//   byte 24  not used
// Up to four descriptors are in work: the next ones are fetched and their data read while earlier data are still written.
// They are finished strictly in order: the status of a descriptor is written after the responses to all its data, and the
// next status after the response to that. A descriptor that reads what an earlier one in the chain writes needs the fence bit:
// its data are read only after all earlier descriptors are done. Descriptors themselves may be read ahead of a fence.
// Source and target of one descriptor may overlap only if dst is not above src.
//
// Host side (synchronous, active-high reset)
//   start_valid, start_ready, start_desc   begins a chain; taken only while busy is low
//   busy                     from the start until the last status has been written
//   irq                      set when a descriptor with the interrupt bit is done and when a descriptor could not be read;
//                            stays until irq_clr (setting wins in the same clock)
//   done_count               descriptors done since the start, modulo 2^16
//   err                      sticky, cleared by a start: 0 read of data, 1 write of data or of a status, 2 read of a descriptor.
// An error on data does not stop the chain; the bytes that came with the error are written all the same. A descriptor that
// came with an error is not used and ends the chain; those before it are finished.
//
// AXI4 side
//   One ID (no ID ports): answers come back in the order of the addresses, as AXI requires for one ID. AxSIZE is 8 bytes and
//   AxBURST is INCR, tie them off outside; AxLEN has its low four bits here. Bit 1 of a response marks an error. There are no
//   RREADY and BREADY ports, tie them high: read data are only asked for when the data FIFO has room for them, and responses
//   are always taken.
//   Bursts end at 128-byte boundaries, so they have at most 16 beats and never cross 4 KB. Addresses are 8-byte aligned;
//   reads fetch whole words, writes have strobes for exactly the bytes of the target. At most 8 bursts are open in each
//   direction. A write burst starts only when all its data are in the FIFO, so WVALID does not wait for the read side;
//   W data can come before their address is taken.
//   Reset forgets open bursts: the memory side has to be reset together with the engine.
//
// Throughput: one word per clock in each direction for long transfers, if the memory keeps up; one clock more per descriptor if the
// offset of src in its word is above that of dst, and a few clocks for short bursts (a planner needs two clocks per burst).

// First-in first-out queue in registers for the bookkeeping, 2^LD entries.
module dma_queue #(parameter int W = 8, LD = 3) (
  input  logic         clk, rst,
  input  logic         put,
  input  logic [W-1:0] d,
  input  logic         get,
  output logic [W-1:0] q,
  output logic         valid,
  output logic         full
);
  logic [(1<<LD)-1:0][W-1:0] e;
  logic [LD:0]               wp, rp;
  assign valid = wp != rp;
  assign full  = (wp - rp) == {1'b1, {LD{1'b0}}};
  assign q     = e[rp[LD-1:0]];
  always_ff @(posedge clk) begin
    if (put) begin e[wp[LD-1:0]] <= d; wp <= wp + 1'b1; end
    if (get) rp <= rp + 1'b1;
    if (rst) begin wp <= '0; rp <= '0; end
  end
endmodule

module axi_dma #(
  parameter int LF = 9                          // data FIFO: 2^LF words, LF >= 5 (a burst can need 17 words at once)
) (
  input  logic        clk,
  input  logic        rst,
  input  logic        start_valid,
  output logic        start_ready,
  input  logic [31:0] start_desc,
  output logic        busy,
  output logic        irq,
  input  logic        irq_clr,
  output logic [15:0] done_count,
  output logic [2:0]  err,
  // read address and data
  output logic        ar_valid,
  input  logic        ar_ready,
  output logic [31:0] ar_addr,
  output logic [3:0]  ar_len,
  input  logic        r_valid,
  input  logic [63:0] r_data,
  input  logic [1:0]  r_resp,
  input  logic        r_last,
  // write address, data and response
  output logic        aw_valid,
  input  logic        aw_ready,
  output logic [31:0] aw_addr,
  output logic [3:0]  aw_len,
  output logic        w_valid,
  input  logic        w_ready,
  output logic [63:0] w_data,
  output logic [7:0]  w_strb,
  output logic        w_last,
  input  logic        b_valid,
  input  logic [1:0]  b_resp
);
  // ---------------------------------------------------------------------------------------------- descriptors in work
  // A ring of four. Pointers with one bit more: fp fetched, rp read planned, wp write planned, cp done.
  logic [2:0]        fp, rp, wp, cp;
  logic [3:0][26:0]  d_at;                      // its own address / 32
  logic [3:0][31:0]  d_src, d_dst;
  logic [3:0][23:0]  d_len;
  logic [3:0]        d_fence, d_irq;
  logic [3:0]        d_wrote, d_rerr, d_werr;   // all data answered; errors
  logic              start, finish;
  assign start_ready = !busy && !rst;
  assign start       = start_valid && start_ready;

  // ---------------------------------------------------------------------------------------------- fetching the chain
  typedef enum logic [1:0] {F_IDLE, F_ASK, F_WAIT} fetch_t;
  fetch_t       fs;
  logic [26:0]  f_at, f_next;
  logic         f_last, f_bad;
  logic         ar_free, ask_d, ask_f;          // address register free; a data or descriptor burst goes into it
  logic         rq_full, rq_desc, r_desc_v, r_data_v;
  logic [1:0]   rq_slot;
  assign ar_free  = !ar_valid || ar_ready;
  assign ask_f    = fs == F_ASK && ar_free && !rq_full && (fp - cp) != 3'd4;
  assign r_desc_v = r_valid && rq_desc;
  assign r_data_v = r_valid && !rq_desc;
  dma_queue #(.W(3), .LD(3)) u_rq (.clk(clk), .rst(rst), .put(ask_f || ask_d), .d({ask_f, rp[1:0]}), .get(r_valid && r_last),
    .q({rq_desc, rq_slot}), .valid(), .full(rq_full));
  always_ff @(posedge clk) begin
    case (fs)
      F_IDLE: if (start) begin fs <= F_ASK; f_at <= start_desc[31:5]; end
      F_ASK:  if (ask_f) fs <= F_WAIT;
      default: if (r_desc_v) begin
        if (!r_last) begin
          f_next <= r_data[31:5]; f_last <= r_data[61]; f_bad <= r_resp[1];
          d_len[fp[1:0]] <= r_data[55:32]; d_fence[fp[1:0]] <= r_data[62]; d_irq[fp[1:0]] <= r_data[63];
          d_at[fp[1:0]]  <= f_at;
        end else begin
          d_src[fp[1:0]] <= r_data[31:0]; d_dst[fp[1:0]] <= r_data[63:32];
          f_at <= f_next;
          if (!(f_bad || r_resp[1])) fp <= fp + 1'b1;
          fs   <= (f_bad || r_resp[1] || f_last) ? F_IDLE : F_ASK;
        end
      end
    endcase
    if (rst) begin fs <= F_IDLE; fp <= '0; end
  end

  // ---------------------------------------------------------------------------------------------- planning the reads
  typedef enum logic [1:0] {P_LOAD, P_CALC, P_ASK} plan_t;
  plan_t        rs;
  logic [28:0]  r_at;                           // word address
  logic [21:0]  r_left;                         // words of the descriptor still to ask for
  logic [4:0]   r_n;                            // words of this burst
  logic [LF:0]  room;                           // words of the FIFO not asked for
  logic         fifo_get;
  function automatic logic [21:0] words(input logic [2:0] offset, input logic [23:0] len);
    logic [24:0] t;
    t = 25'(len) + 25'(offset) + 25'd7;
    words = t[24:3];
  endfunction
  function automatic logic [4:0] burst(input logic [3:0] at, input logic [21:0] left);
    logic [4:0] n;                              // to the next boundary of 16 words
    n = 5'd16 - {1'b0, at};
    burst = (left < 22'(n)) ? left[4:0] : n;
  endfunction
  assign ask_d = rs == P_ASK && !ask_f && ar_free && !rq_full && room >= (LF+1)'(r_n);
  always_ff @(posedge clk) begin
    case (rs)
      P_LOAD: if (rp != fp && (!d_fence[rp[1:0]] || rp == cp)) begin
        r_at   <= 29'(d_src[rp[1:0]] >> 3);
        r_left <= words(3'(d_src[rp[1:0]]), d_len[rp[1:0]]);
        if (d_len[rp[1:0]] == '0) rp <= rp + 1'b1;
        else rs <= P_CALC;
      end
      P_CALC: begin r_n <= burst(r_at[3:0], r_left); rs <= P_ASK; end
      default: if (ask_d) begin
        r_at   <= r_at + 29'(r_n);
        r_left <= r_left - 22'(r_n);
        rs     <= P_CALC;
        if (r_left == 22'(r_n)) begin rs <= P_LOAD; rp <= rp + 1'b1; end
      end
    endcase
    room <= room - (ask_d ? (LF+1)'(r_n) : '0) + (LF+1)'(fifo_get);
    if (ar_free) begin
      ar_valid <= ask_f || ask_d;
      ar_addr  <= ask_f ? {f_at, 5'd0} : {r_at, 3'd0};
      ar_len   <= ask_f ? 4'd1 : 4'(r_n - 1'b1);
    end
    if (rst) begin rs <= P_LOAD; rp <= '0; room <= {1'b1, {LF{1'b0}}}; ar_valid <= 1'b0; end
  end

  // ---------------------------------------------------------------------------------------------- data FIFO
  logic [63:0]  mem [1 << LF];
  logic [LF:0]  mw, mr;
  logic [63:0]  q;                              // next word, from the memory
  logic         q_v, m_get;
  assign m_get = mw != mr && (!q_v || fifo_get);
  always_ff @(posedge clk) begin
    if (r_data_v) mem[mw[LF-1:0]] <= r_data;
    if (m_get) q <= mem[mr[LF-1:0]];
    if (r_data_v) mw <= mw + 1'b1;
    if (m_get) mr <= mr + 1'b1;
    if (m_get) q_v <= 1'b1;
    else if (fifo_get) q_v <= 1'b0;
    if (rst) begin mw <= '0; mr <= '0; q_v <= 1'b0; end
  end

  // ---------------------------------------------------------------------------------------------- planning the writes
  // With s and d the offsets of source and target in their words, target word k is made of two successive source words. If s > d,
  // the first target word needs source words 0 and 1: word 0 is taken beforehand (early). The last target word can do
  // without a new source word (spare).
  plan_t        ws;
  logic [28:0]  w_at;
  logic [21:0]  w_left;
  logic [4:0]   w_n;
  logic [LF:0]  ready_words;                    // in the FIFO and not promised to a burst
  logic [5:0]   w_need;
  logic         w_first, p_early, p_spare, w_ends;
  logic         aw_free, put_d, put_s;          // a data burst or a status goes into the address register
  logic         bq_full;
  logic [2:0]   s_off, t_off;
  assign s_off   = 3'(d_src[wp[1:0]]);
  assign t_off   = 3'(d_dst[wp[1:0]]);
  assign aw_free = !aw_valid || aw_ready;
  assign w_ends  = w_left == 22'(w_n);
  assign w_need  = 6'(w_n) + 6'(w_first && p_early) - 6'(w_ends && p_spare);
  assign put_d   = ws == P_ASK && !put_s && aw_free && !bq_full && ready_words >= (LF+1)'(w_need);
  always_ff @(posedge clk) begin
    case (ws)
      P_LOAD: if (wp != fp) begin               // the data come in this order as well
        w_at    <= 29'(d_dst[wp[1:0]] >> 3);
        w_left  <= words(t_off, d_len[wp[1:0]]);
        w_first <= 1'b1;
        p_early <= s_off > t_off;
        p_spare <= words(s_off, d_len[wp[1:0]]) != words(t_off, d_len[wp[1:0]]) + 22'(s_off > t_off);
        if (d_len[wp[1:0]] == '0) wp <= wp + 1'b1;
        else ws <= P_CALC;
      end
      P_CALC: begin w_n <= burst(w_at[3:0], w_left); ws <= P_ASK; end
      default: if (put_d) begin
        w_at    <= w_at + 29'(w_n);
        w_left  <= w_left - 22'(w_n);
        w_first <= 1'b0;
        ws      <= P_CALC;
        if (w_ends) begin ws <= P_LOAD; wp <= wp + 1'b1; end
      end
    endcase
    ready_words <= ready_words + (LF+1)'(r_data_v) - (put_d ? (LF+1)'(w_need) : '0);
    if (aw_free) begin
      aw_valid <= put_d || put_s;
      aw_addr  <= put_s ? {d_at[cp[1:0]], 5'd16} : {w_at, 3'd0};
      aw_len   <= put_s ? 4'd0 : 4'(w_n - 1'b1);
    end
    if (rst) begin ws <= P_LOAD; wp <= '0; ready_words <= '0; aw_valid <= 1'b0; end
  end

  // ---------------------------------------------------------------------------------------------- write data
  logic         wq_valid, wq_get, b_stat, b_ends, step, need, lead;
  logic [1:0]   b_slot;
  logic         c_stat, c_first, c_ends;        // burst at the output of the queue
  logic [1:0]   c_slot;
  logic [3:0]   c_len, beat;
  logic [63:0]  prev, joined;
  logic [2:0]   c_s, c_d, c_e, amount;
  logic         had;                            // the early word has been taken
  logic         head, tail;
  dma_queue #(.W(9), .LD(3)) u_wq (.clk(clk), .rst(rst), .put(put_d || put_s),
    .d(put_s ? {1'b1, 1'b1, 1'b1, cp[1:0], 4'd0} : {1'b0, w_first, w_ends, wp[1:0], 4'(w_n - 1'b1)}), .get(wq_get),
    .q({c_stat, c_first, c_ends, c_slot, c_len}), .valid(wq_valid), .full());
  dma_queue #(.W(4), .LD(3)) u_bq (.clk(clk), .rst(rst), .put(put_d || put_s),
    .d(put_s ? {1'b1, 1'b1, cp[1:0]} : {1'b0, w_ends, wp[1:0]}), .get(b_valid), .q({b_stat, b_ends, b_slot}), .valid(), .full(bq_full));

  assign c_s    = 3'(d_src[c_slot]);
  assign c_d    = 3'(d_dst[c_slot]);
  assign c_e    = c_d + 3'(d_len[c_slot]) - 3'd1;       // offset of the last byte
  assign amount = c_s - c_d;                             // bytes to move down
  assign head   = c_first && beat == '0;
  assign tail   = c_ends && beat == c_len;
  assign lead   = head && !c_stat && c_s > c_d && !had;  // only takes the early word
  // the last word is complete without a new source word if its last byte comes from the word before
  assign need   = !c_stat && !(tail && (amount != '0) && 4'(c_e) + 4'(amount) < 4'd8);
  assign step   = wq_valid && (lead ? q_v : (!w_valid || w_ready) && (!need || q_v));
  assign fifo_get = step && (lead || need);
  assign wq_get   = step && !lead && beat == c_len;
  always_comb begin
    joined = q;
    for (int i = 1; i < 8; i++) if (amount == 3'(i)) joined = 64'({q, prev} >> (8 * i));
  end
  always_ff @(posedge clk) begin
    if (fifo_get) prev <= q;
    if (step) begin
      had  <= lead;
      beat <= (lead || beat == c_len) ? '0 : beat + 1'b1;
    end
    if (!w_valid || w_ready) begin
      w_valid <= step && !lead;
      w_data  <= c_stat ? {30'd0, d_werr[c_slot], d_rerr[c_slot], 8'd1, d_len[c_slot]} : joined;
      w_strb  <= c_stat ? 8'hff : (head ? 8'hff << c_d : 8'hff) & (tail ? 8'hff >> (3'd7 - c_e) : 8'hff);
      w_last  <= beat == c_len;
    end
    if (rst) begin w_valid <= 1'b0; had <= 1'b0; beat <= '0; end
  end

  // ---------------------------------------------------------------------------------------------- responses and completion
  logic s_open;                                 // a status is on its way
  // The status goes before data. It becomes possible with a response, which makes a place in the queue of responses, or behind an
  // empty descriptor, when no later data are open: the queue cannot be full here.
  assign put_s  = !s_open && cp != wp && d_wrote[cp[1:0]] && aw_free;
  assign finish = b_valid && b_stat;
  always_ff @(posedge clk) begin
    if (put_s) s_open <= 1'b1;
    if (r_data_v && r_resp[1]) begin d_rerr[rq_slot] <= 1'b1; err[0] <= 1'b1; end
    if (b_valid && b_resp[1]) begin d_werr[b_slot] <= 1'b1; err[1] <= 1'b1; end
    if (b_valid && b_ends && !b_stat) d_wrote[b_slot] <= 1'b1;
    if (ws == P_LOAD && wp != fp && d_len[wp[1:0]] == '0) d_wrote[wp[1:0]] <= 1'b1;    // nothing to write
    if (irq_clr) irq <= 1'b0;
    if (finish) begin
      s_open     <= 1'b0;
      cp         <= cp + 1'b1;
      done_count <= done_count + 1'b1;
      if (d_irq[cp[1:0]]) irq <= 1'b1;
      d_wrote[cp[1:0]] <= 1'b0; d_rerr[cp[1:0]] <= 1'b0; d_werr[cp[1:0]] <= 1'b0;
    end
    if (r_desc_v && r_last && (f_bad || r_resp[1])) begin irq <= 1'b1; err[2] <= 1'b1; end
    if (busy && fs == F_IDLE && fp == cp) busy <= 1'b0;
    if (start) begin busy <= 1'b1; done_count <= '0; err <= '0; end
    if (rst) begin
      busy <= 1'b0; irq <= 1'b0; err <= '0; done_count <= '0; cp <= '0; s_open <= 1'b0; d_wrote <= '0; d_rerr <= '0; d_werr <= '0;
    end
  end
endmodule
