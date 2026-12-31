// ddr_frfcfs: front end of a DDR4 memory controller with out-of-order (FR-FCFS) scheduling.
//
// Function
//   Takes reads and writes of whole bursts (BL8, 8*DQ bits), keeps them in a read queue and a write queue and sends DDR4
//   commands in an order that keeps rows open and banks busy. One rank, 4 bank groups of 4 banks. One DRAM command can be
//   sent per clock, so clk is the DRAM clock and all times are given in clocks. Initialisation, training, ODT, CKE and the
//   strobes belong to the PHY. Not supported: burst chop, auto precharge, power-down, ECC, several ranks.
//
// Requests: a transfer happens in a clock with req_valid && req_ready.
//   read:  one transfer with req_we = 0, req_addr, req_id.
//   write: four transfers in a row, each with 2*DQ bits of req_wdata and its byte strobes. req_we and req_addr count in the
//          first one. The strobes may have any pattern; a write has no answer.
//   req_addr is the number of a burst: {row, bank, column / 8, bank group}, so neighbours lie in different bank groups. With
//   HASH = 1 the bank is exclusive-ored with row[3:2] and the bank group with row[1:0].
// Answers: rsp_valid for four clocks per read, rsp_id with every beat, rsp_last with the fourth. They come in the order in
//   which the DRAM was read, not in the order of the requests, and cannot be stalled.
// Order: a read returns the data of all writes to its address that were accepted before it and of none accepted after it.
//   Requests to different addresses, and reads of the same address, may overtake each other.
//
// Scheduling
//   One queue is served at a time. A request can be served when no older request to the same address waits (reads do not
//   wait for reads). In every clock the first of these that is possible is sent:
//     1. the column command of the oldest request whose row is open and whose timing is met,
//     2. the row command of the oldest request that needs one and whose timing is met: activate if the bank is closed,
//        precharge if another row is open, but not while a request that can be served still wants that row.
//   Fairness: when SKIP column commands of the queue have gone before its oldest request, only that request is served until
//     it is done.
//   From reads to writes, if a write can be served:
//     - when WHI writes wait or a read waits for a write, after at least RMIN reads since the last change and not while the
//       oldest read is served alone; at once if no read can be served;
//     - when no read has been in the queue for WR_WAIT clocks.
//   From writes to reads:
//     - when a read can be served and either at most WLO writes are left and no read waits for one, or WMAX writes have been
//       sent since the change; not while the oldest write is served alone;
//     - when no write can be served.
//   The choice is made one clock ahead, without knowledge of the command that is being sent, and dropped if that command
//     rules it out. So the clock after a row command usually brings no other row command.
//   Refresh (all banks): one becomes due every T_REFI clocks. It is sent when no request is waiting, or before everything
//     else when POSTPONE are due. Rows stay open until a precharge for another row or a refresh.
//
// Pins, all registered: cs_n, act_n, bg, ba and a, with RAS, CAS, WE on a[16:14] of all commands but activate. Commands
//   used: ACT, RD, WR, PRE, PREA, REF. Four clocks of wr_en, wr_data and dm_n begin CWL clocks after a write command. The
//   PHY returns read data in the order of the read commands, four clocks of rd_valid per read, at any delay and with any
//   gaps; up to 16 reads can be on the way. bg, ba and a mean nothing while cs_n is high.
//   With nothing else inside, the first command for a read is on the pins 5 clocks after the clock edge that took the request.
//
// phy_ready: high when the DRAM is initialised; must stay high. Requests are taken before that too.
// rst: synchronous, one clock is enough, at any time. Transfers in a clock with rst high have no effect. All requests inside
//   are forgotten; the data of a write whose command was sent may be lost in part. The DRAM can have open rows then, so the
//   controller waits from phy_ready for the longest of the refresh, activate, precharge, column-spacing and bus-turnaround
//   delays, then closes all banks and refreshes once. At the defaults the initial wait is T_RFC. The PHY must discard
//   outstanding read data on reset.
// idle: no request inside, all answers given, all write data sent.
//
// Memories, all with a clocked read: payload of both queues, write data, and the 16-entry FIFO with the numbers of the reads
//   on the way.
//
// Parameters: DQ data pins, multiple of 8. ROWB 14..17. RQ, WQ entries, powers of 2, 4..64. Times, defaults for DDR4-2400
//   (17-17-17), 8 Gbit x8: 4 <= T_CCD_S <= T_CCD_L, T_RCD and T_RP >= 4, T_RAS >= T_RCD, T_RTP >= 4, T_RRD_S <= T_RRD_L,
//   9 <= CWL <= CL, none above 100 but T_RFC, T_REFI; T_RC = T_RAS + T_RP. T_RFC at least CWL + 4 + T_WR and T_RAS, T_REFI well above
//   T_RFC. 1 <= POSTPONE <= 8. 0 <= WLO < WHI <= WQ. SKIP, RMIN, WMAX, WR_WAIT 1..255.

// One queue: waiting requests, their age, the choice of the next column and row command.
module ddr_queue #(
  parameter int N = 32, D = 32, ROWB = 16, SKIP = 32,
  localparam int IW = $clog2(N), LW = ROWB + 11
) (
  input  logic              clk,
  input  logic              rst,
  // a new request; line = {row, bank, column}
  input  logic              ins,
  input  logic [IW-1:0]     ins_slot,
  input  logic [LW-1:0]     ins_line,
  input  logic [D-1:0]      ins_dep,        // requests it has to wait for
  input  logic              ins_hit,
  output logic [N-1:0]      match,          // entries with the address ins_line that stay
  // the column command of entry pop_idx is sent
  input  logic              pop,
  input  logic [IW-1:0]     pop_idx,
  output logic [N-1:0]      gone,
  input  logic [D-1:0]      done,           // sent, numbered as in ins_dep
  // banks
  input  logic [15:0]       col_ok,         // a column command, a row command can be sent in the next clock
  input  logic [15:0]       row_ok,
  input  logic [15:0]       closing,
  input  logic              act,            // row act_row of bank act_bank was opened
  input  logic [3:0]        act_bank,
  input  logic [ROWB-1:0]   act_row,
  // choice, registered
  output logic              col_v,
  output logic [IW-1:0]     col_idx,
  output logic [3:0]        col_bank,
  output logic              row_v,
  output logic [IW-1:0]     row_idx,
  output logic [3:0]        row_bank,
  output logic [N-1:0]      valid,
  output logic              any,            // some request can be served
  output logic              waits,          // some request waits for another one
  output logic              strict          // only the oldest one is served
);
  logic [N-1:0][3:0]   bank;
  logic [N-1:0]        free, held;          // no, some older request to the same address waits
  logic [N-1:0]        hit;                 // its row is open
  logic [N-1:0]        oldest, first;
  wire  [N-1:0]        prior [N];            // prior[i][j]: entry j came before entry i
  logic [15:0][N-1:0]  of_bank;             // of_bank[b][i]: entry i is for bank b
  logic [7:0]          skipped;
  logic [N-1:0]        can, col_req, row_req, col_g, row_g;
  logic [15:0]         wanted;              // a request that can be served needs the open row

  assign can = valid & free & (oldest | {N{!strict}});
  for (genvar b = 0; b < 16; b++) begin : g_bank
    assign wanted[b] = (can & hit & of_bank[b]) != '0;
  end

  for (genvar i = 0; i < N; i++) begin : g_entry
    logic [LW-1:0]   line;
    logic [ROWB-1:0] row;
    logic [D-1:0]    dep;
    wire             new_i = ins && ins_slot == IW'(i);
    assign bank[i]  = line[7 +: 4];
    assign row      = line[11 +: ROWB];
    assign gone[i]  = pop && pop_idx == IW'(i);
    assign match[i] = valid[i] && !gone[i] && line == ins_line;
    for (genvar b = 0; b < 16; b++) begin : g_of
      assign of_bank[b][i] = bank[i] == 4'(b);
    end
    always_ff @(posedge clk) begin
      dep     <= dep & ~done;
      free[i] <= valid[i] && dep == '0;
      held[i] <= valid[i] && dep != '0;
      if (act && act_bank == bank[i]) hit[i] <= act_row == row;
      if (closing[bank[i]]) hit[i] <= 1'b0;
      if (gone[i]) valid[i] <= 1'b0;
      if (new_i) begin
        valid[i] <= 1'b1;
        line     <= ins_line;
        dep      <= ins_dep;
        hit[i]   <= ins_hit;
      end
      if (rst) valid[i] <= 1'b0;
    end

    // age: one bit per pair of entries, written when either of them is filled
    for (genvar j = 0; j < N; j++) begin : g_age
      if (i < j) begin : g_reg
        logic i_first;
        always_ff @(posedge clk)
          if (new_i)                             i_first <= 1'b0;
          else if (ins && ins_slot == IW'(j))    i_first <= 1'b1;
        assign prior[j][i] = i_first;
        assign prior[i][j] = !i_first;
      end
    end
    assign prior[i][i] = 1'b0;

    assign first[i]   = valid[i] && (valid & prior[i]) == '0;
    assign col_req[i] = can[i] && hit[i] && col_ok[bank[i]];
    assign row_req[i] = can[i] && !hit[i] && row_ok[bank[i]] && !wanted[bank[i]];
    assign col_g[i]   = col_req[i] && (col_req & prior[i]) == '0;
    assign row_g[i]   = row_req[i] && (row_req & prior[i]) == '0;
  end

  always_ff @(posedge clk) begin
    oldest <= first;
    if (pop) skipped <= (gone & oldest) != '0 ? '0 : strict ? skipped : skipped + 8'd1;
    if (rst) skipped <= '0;
  end
  assign strict = skipped == 8'(SKIP);

  logic [IW-1:0] col_i, row_i;
  logic [3:0]    col_b, row_b;
  always_comb begin
    {col_i, row_i, col_b, row_b} = '0;
    for (int i = 0; i < N; i++) begin
      col_i |= {IW{col_g[i]}} & IW'(i);
      row_i |= {IW{row_g[i]}} & IW'(i);
      col_b |= {4{col_g[i]}} & bank[i];
      row_b |= {4{row_g[i]}} & bank[i];
    end
  end
  always_ff @(posedge clk) begin
    col_v    <= col_req != '0;
    row_v    <= row_req != '0;
    col_idx  <= col_i;
    row_idx  <= row_i;
    col_bank <= col_b;
    row_bank <= row_b;
    any      <= can != '0;
    waits    <= (valid & held) != '0;
  end
endmodule

module ddr_frfcfs #(
  parameter int DQ = 16, ROWB = 16, IDW = 8, RQ = 32, WQ = 32,
  parameter bit HASH = 1,
  parameter int CL = 17, CWL = 12, T_RCD = 17, T_RP = 17, T_RAS = 39,
  parameter int T_RRD_S = 4, T_RRD_L = 6, T_FAW = 26, T_CCD_S = 4, T_CCD_L = 6,
  parameter int T_WTR_S = 3, T_WTR_L = 9, T_WR = 18, T_RTP = 9, T_RFC = 420, T_REFI = 9360,
  parameter int POSTPONE = 8, WHI = 24, WLO = 8, WMAX = 32, RMIN = 16, SKIP = 32, WR_WAIT = 32
) (
  input  logic                clk,
  input  logic                rst,
  input  logic                phy_ready,
  output logic                idle,

  input  logic                req_valid,
  output logic                req_ready,
  input  logic                req_we,
  input  logic [ROWB+10:0]    req_addr,
  input  logic [IDW-1:0]      req_id,
  input  logic [2*DQ-1:0]     req_wdata,
  input  logic [DQ/4-1:0]     req_wstrb,

  output logic                rsp_valid,
  output logic                rsp_last,
  output logic [IDW-1:0]      rsp_id,
  output logic [2*DQ-1:0]     rsp_data,

  output logic                cs_n,
  output logic                act_n,
  output logic [1:0]          bg,
  output logic [1:0]          ba,
  output logic [16:0]         a,
  output logic                wr_en,
  output logic [2*DQ-1:0]     wr_data,
  output logic [DQ/4-1:0]     dm_n,
  input  logic                rd_valid,
  input  logic [2*DQ-1:0]     rd_data
);
  localparam int RI = $clog2(RQ), WI = $clog2(WQ), LW = ROWB + 11;
  localparam int BURST = 4;                          // clocks of data per command
  localparam int RD_WR = CL + BURST + 2 - CWL;       // two clocks between read and write data
  localparam int WR_RD = CWL + BURST;                // plus T_WTR
  localparam int WR_PRE = CWL + BURST + T_WR;
  typedef logic [7:0] wait_t;
  typedef struct packed { logic [ROWB-1:0] row; logic [3:0] bank; logic [6:0] col; } line_t;   // bank = {group, bank}

  // clocks still to wait; a command with a distance of n clocks loads n - 1
  function automatic wait_t dec(input wait_t x);
    return x == '0 ? '0 : x - 8'd1;
  endfunction
  function automatic wait_t later(input wait_t x, input wait_t y);
    return x > y ? x : y;
  endfunction

  // ------------------------------------------------------------------ input stage
  line_t             in_line, new_line;
  logic              in_v, in_we, in_go;
  logic [1:0]        in_beat, beat;                  // beat of the word in the stage, of the next transfer
  logic [IDW-1:0]    in_id;
  logic [2*DQ-1:0]   in_data;
  logic [DQ/4-1:0]   in_strb;
  logic [RQ-1:0]     r_valid;
  logic [WQ-1:0]     w_valid, w_busy;                // waiting; place in use until its data are sent
  logic [RI-1:0]     r_slot;
  logic [WI-1:0]     w_free, w_slot, w_slot_q;
  always_comb begin
    new_line.row  = req_addr[11 +: ROWB];
    new_line.bank = {req_addr[1:0], req_addr[10:9]} ^ (HASH ? {req_addr[12:11], req_addr[14:13]} : 4'd0);
    new_line.col  = req_addr[8:2];
    r_slot = '0;
    w_free = '0;
    for (int i = RQ-1; i >= 0; i--) if (!r_valid[i]) r_slot = RI'(i);
    for (int i = WQ-1; i >= 0; i--) if (!w_busy[i])  w_free = WI'(i);
  end
  assign w_slot    = in_beat == 2'd0 ? w_free : w_slot_q;
  assign in_go     = in_v && (!in_we ? r_valid != '1 : in_beat != 2'd0 || w_busy != '1);
  assign req_ready = !in_v || in_go;
  wire   r_ins     = in_go && !in_we;
  wire   w_ins     = in_go && in_we && in_beat == 2'd3;
  always_ff @(posedge clk) begin
    if (in_go) w_slot_q <= w_slot;
    if (req_ready) begin
      in_v    <= req_valid;
      in_beat <= beat;
      in_id   <= req_id;
      in_data <= req_wdata;
      in_strb <= req_wstrb;
      if (req_valid && beat == 2'd0) begin
        in_we   <= req_we;
        in_line <= new_line;
      end
      if (req_valid && (req_we || beat != 2'd0)) beat <= beat + 2'd1;
    end
    if (rst) begin
      in_v <= 1'b0;
      beat <= 2'd0;
    end
  end

  // ------------------------------------------------------------------ bank state
  typedef enum logic [2:0] {S_OFF, S_WAIT, S_CLOSE, S_REF, S_RFC, S_RUN} state_t;
  state_t                 state;
  logic                   wmode;                     // the write queue is served
  logic                   do_col, do_act, do_pre, do_prea, do_ref;
  logic [3:0]             c_bank, r_bank;            // bank of the column, of the row command
  logic [15:0]            is_open;
  logic [15:0][ROWB-1:0]  open_row;
  wait_t [15:0]           t_act, t_pre, t_col;       // per bank: activate, precharge, column command
  wait_t [3:0]            t_act_g, t_rd_g, t_wr_g;   // per bank group
  wait_t                  t_act_s, t_rd_s, t_wr_s;   // all banks
  wait_t [3:0]            t_faw;                     // one for each of the last four activates
  logic [1:0]             faw_p;                     // the oldest of them
  wire do_rd = do_col && !wmode;
  wire do_wr = do_col && wmode;
  always_ff @(posedge clk) begin
    t_act_s <= dec(t_act_s);
    t_rd_s  <= dec(t_rd_s);
    t_wr_s  <= dec(t_wr_s);
    for (int g = 0; g < 4; g++) begin
      t_act_g[g] <= dec(t_act_g[g]);
      t_rd_g[g]  <= dec(t_rd_g[g]);
      t_wr_g[g]  <= dec(t_wr_g[g]);
      t_faw[g]   <= dec(t_faw[g]);
      if (do_act && r_bank[3:2] == 2'(g)) t_act_g[g] <= 8'(T_RRD_L-1);
      if (do_rd && c_bank[3:2] == 2'(g))  t_rd_g[g]  <= 8'(T_CCD_L-1);
      if (do_wr && c_bank[3:2] == 2'(g)) begin
        t_wr_g[g] <= 8'(T_CCD_L-1);
        t_rd_g[g] <= later(dec(t_rd_g[g]), 8'(WR_RD+T_WTR_L-1));    // a long tCCD may still run
      end
      if (do_act && faw_p == 2'(g)) t_faw[g] <= 8'(T_FAW-1);
    end
    if (do_act) begin
      t_act_s <= 8'(T_RRD_S-1);
      faw_p   <= faw_p + 2'd1;
    end
    if (do_rd) begin
      t_rd_s <= 8'(T_CCD_S-1);
      t_wr_s <= later(dec(t_wr_s), 8'(RD_WR-1));
    end
    if (do_wr) begin
      t_wr_s <= 8'(T_CCD_S-1);
      t_rd_s <= later(dec(t_rd_s), 8'(WR_RD+T_WTR_S-1));
    end
    for (int b = 0; b < 16; b++) begin
      t_act[b] <= dec(t_act[b]);
      t_pre[b] <= dec(t_pre[b]);
      t_col[b] <= dec(t_col[b]);
      if (do_act && r_bank == 4'(b)) begin
        is_open[b] <= 1'b1;
        t_pre[b]   <= 8'(T_RAS-1);
        t_col[b]   <= 8'(T_RCD-1);
      end
      if (do_rd && c_bank == 4'(b)) t_pre[b] <= later(dec(t_pre[b]), 8'(T_RTP-1));
      if (do_wr && c_bank == 4'(b)) t_pre[b] <= later(dec(t_pre[b]), 8'(WR_PRE-1));
      if (do_prea || (do_pre && r_bank == 4'(b))) begin
        is_open[b] <= 1'b0;
        t_act[b]   <= 8'(T_RP-1);              // tRC = tRAS + tRP is then kept as well
      end
    end
    if (rst) begin
      is_open <= '0;
      {t_act, t_pre, t_col} <= '0;
      {t_act_g, t_rd_g, t_wr_g} <= '0;
      {t_act_s, t_rd_s, t_wr_s} <= '0;
      t_faw <= '0;
      faw_p <= '0;
    end
  end

  // *_now: the timing allows the command in this clock; *_ok: in the next one, if nothing is sent now
  logic [15:0] rd_now, wr_now, rd_ok, wr_ok, row_now, row_ok, act_zero, pre_zero, closing;
  always_comb
    for (int b = 0; b < 16; b++) begin
      rd_now[b]   = is_open[b] && t_col[b] == '0 && t_rd_g[b/4] == '0 && t_rd_s == '0;
      wr_now[b]   = is_open[b] && t_col[b] == '0 && t_wr_g[b/4] == '0 && t_wr_s == '0;
      rd_ok[b]    = t_col[b] <= 8'd1 && t_rd_g[b/4] <= 8'd1 && t_rd_s <= 8'd1;
      wr_ok[b]    = t_col[b] <= 8'd1 && t_wr_g[b/4] <= 8'd1 && t_wr_s <= 8'd1;
      act_zero[b] = t_act[b] == '0;
      pre_zero[b] = t_pre[b] == '0;
      row_now[b]  = is_open[b] ? pre_zero[b]
                               : act_zero[b] && t_act_g[b/4] == '0 && t_act_s == '0 && t_faw[faw_p] == '0;
      row_ok[b]   = is_open[b] ? t_pre[b] <= 8'd1
                               : t_act[b] <= 8'd1 && t_act_g[b/4] <= 8'd1 && t_act_s <= 8'd1 && t_faw[faw_p] <= 8'd1;
      closing[b]  = do_prea || (do_pre && r_bank == 4'(b));
    end

  // ------------------------------------------------------------------ queues
  typedef struct packed { line_t line; logic [IDW-1:0] id; } rpay_t;
  rpay_t             r_pay;
  line_t             w_pay;
  logic              act_q, pay_w;                   // an activate was sent; the payload is that of a write
  line_t             pay;
  logic              r_col_v, r_row_v, r_any, r_waits, r_strict;
  logic              w_col_v, w_row_v, w_any, w_waits, w_strict;
  logic [RI-1:0]     r_col_idx, r_row_idx;
  logic [WI-1:0]     w_col_idx, w_row_idx;
  logic [3:0]        r_col_bank, r_row_bank, w_col_bank, w_row_bank;
  logic [RQ-1:0]     r_match, r_gone;
  logic [WQ-1:0]     w_match, w_gone;
  logic              in_hit;
  assign pay = pay_w ? w_pay : r_pay.line;
  always_comb begin
    if (act_q && pay.bank == in_line.bank) in_hit = pay.row == in_line.row;
    else in_hit = is_open[in_line.bank] && open_row[in_line.bank] == in_line.row;
    if (closing[in_line.bank]) in_hit = 1'b0;
  end
  always_ff @(posedge clk) begin
    act_q <= do_act;
    if (act_q) open_row[pay.bank] <= pay.row;
  end

  ddr_queue #(.N(RQ), .D(WQ), .ROWB(ROWB), .SKIP(SKIP)) u_rq (
    .clk, .rst, .ins(r_ins), .ins_slot(r_slot), .ins_line(in_line), .ins_dep(w_match), .ins_hit(in_hit), .match(r_match),
    .pop(do_rd), .pop_idx(r_col_idx), .gone(r_gone), .done(w_gone),
    .col_ok(rd_ok), .row_ok, .closing, .act(act_q), .act_bank(pay.bank), .act_row(pay.row),
    .col_v(r_col_v), .col_idx(r_col_idx), .col_bank(r_col_bank),
    .row_v(r_row_v), .row_idx(r_row_idx), .row_bank(r_row_bank),
    .valid(r_valid), .any(r_any), .waits(r_waits), .strict(r_strict));
  ddr_queue #(.N(WQ), .D(WQ+RQ), .ROWB(ROWB), .SKIP(SKIP)) u_wq (
    .clk, .rst, .ins(w_ins), .ins_slot(w_slot), .ins_line(in_line), .ins_dep({w_match, r_match}), .ins_hit(in_hit),
    .match(w_match), .pop(do_wr), .pop_idx(w_col_idx), .gone(w_gone), .done({w_gone, r_gone}),
    .col_ok(wr_ok), .row_ok, .closing, .act(act_q), .act_bank(pay.bank), .act_row(pay.row),
    .col_v(w_col_v), .col_idx(w_col_idx), .col_bank(w_col_bank),
    .row_v(w_row_v), .row_idx(w_row_idx), .row_bank(w_row_bank),
    .valid(w_valid), .any(w_any), .waits(w_waits), .strict(w_strict));

  rpay_t r_mem [RQ];
  line_t w_mem [WQ];
  always_ff @(posedge clk) begin
    if (r_ins) r_mem[r_slot] <= {in_line, in_id};
    if (w_ins) w_mem[w_slot] <= in_line;
    r_pay <= r_mem[do_col ? r_col_idx : r_row_idx];
    w_pay <= w_mem[do_col ? w_col_idx : w_row_idx];
    pay_w <= wmode;
  end

  // ------------------------------------------------------------------ reads or writes
  logic [WI:0] w_count;
  logic [7:0]  sent, quiet;                          // column commands since the change; clocks without a read
  logic        need_w, to_w, to_r;
  assign need_w = w_count >= (WI+1)'(WHI) || r_waits;
  assign to_w   = w_any && (r_any ? need_w && sent >= 8'(RMIN) && !r_strict : need_w || quiet == 8'(WR_WAIT));
  assign to_r   = !w_any || (r_any && !w_strict && ((w_count <= (WI+1)'(WLO) && !r_waits) || sent >= 8'(WMAX)));
  always_ff @(posedge clk) begin
    w_count <= w_count + (WI+1)'(w_ins) - (WI+1)'(do_wr);
    quiet   <= r_valid != '0 ? '0 : quiet == 8'(WR_WAIT) ? quiet : quiet + 8'd1;
    if (do_col && sent != '1) sent <= sent + 8'd1;
    if (wmode ? to_r : to_w) begin
      wmode <= !wmode;
      sent  <= '0;
    end
    if (rst) begin
      w_count <= '0;
      quiet   <= '0;
      sent    <= '0;
      wmode   <= 1'b0;
    end
  end

  // ------------------------------------------------------------------ refresh
  // Reset clears the controller's timestamps but the DRAM still remembers commands already on the pins.
  // Wait out every pre-reset deadline before PREA. PREA itself supplies tRP before REF (and the next ACT).
  function automatic int max_time(input int a, input int b);
    return a > b ? a : b;
  endfunction
  localparam int PRE_WAIT = max_time(T_RAS, max_time(T_RTP, WR_PRE));
  localparam int ACT_WAIT = max_time(T_RP, max_time(T_RRD_L, T_FAW));
  localparam int COL_WAIT = max_time(T_CCD_L, max_time(RD_WR, WR_RD + max_time(T_WTR_S, T_WTR_L)));
  localparam int RESET_WAIT = max_time(T_RFC, max_time(PRE_WAIT, max_time(ACT_WAIT, COL_WAIT)));
  localparam int CW = $clog2(RESET_WAIT + 1), FW = $clog2(T_REFI);
  logic [CW-1:0] cnt;
  logic [FW-1:0] refi;
  logic [3:0]    due;
  logic          ref_go;
  assign ref_go  = due >= 4'(POSTPONE) || (due != '0 && !in_v && r_valid == '0 && w_valid == '0);
  assign do_prea = state == S_CLOSE && pre_zero == '1;
  assign do_ref  = state == S_REF && act_zero == '1;
  always_ff @(posedge clk) begin
    cnt <= cnt - CW'(1);
    case (state)
      S_OFF:   if (phy_ready) state <= S_WAIT;
      S_WAIT:  if (cnt == '0) state <= S_CLOSE;
      S_CLOSE: if (do_prea) state <= S_REF;
      S_REF:   if (do_ref) state <= S_RFC;
      S_RFC:   if (cnt == '0) state <= S_RUN;
      default: if (ref_go) state <= S_CLOSE;
    endcase
    if (state == S_OFF)  cnt <= CW'(RESET_WAIT-1);
    if (do_ref)          cnt <= CW'(T_RFC-2);
    if (state != S_OFF)  refi <= refi == '0 ? FW'(T_REFI-1) : refi - FW'(1);
    due <= due + 4'(state != S_OFF && refi == '0) - 4'(do_ref && due != '0);
    if (rst) begin
      state <= S_OFF;
      refi  <= FW'(T_REFI-1);
      due   <= '0;
    end
  end

  // ------------------------------------------------------------------ command of this clock
  logic [4:0] on_way;                                // reads sent whose data have not all come
  logic       run, rd_end;
  assign run    = state == S_RUN && !ref_go;
  assign c_bank = wmode ? w_col_bank : r_col_bank;
  assign r_bank = wmode ? w_row_bank : r_row_bank;
  assign do_col = run && (wmode ? w_col_v && wr_now[w_col_bank] : r_col_v && rd_now[r_col_bank] && !on_way[4]);
  wire   do_row = run && !do_col && (wmode ? w_row_v : r_row_v) && row_now[r_bank];
  assign do_act = do_row && !is_open[r_bank];
  assign do_pre = do_row && is_open[r_bank];

  // ------------------------------------------------------------------ pins, one clock after the payload was read
  typedef enum logic [2:0] {C_NONE, C_ACT, C_RD, C_WR, C_PRE, C_PREA, C_REF} cmd_t;
  cmd_t cmd_q;
  always_ff @(posedge clk) begin
    cmd_q <= rst ? C_NONE : do_act ? C_ACT : do_rd ? C_RD : do_wr ? C_WR : do_pre ? C_PRE
             : do_prea ? C_PREA : do_ref ? C_REF : C_NONE;
    cs_n     <= rst || cmd_q == C_NONE;
    act_n    <= rst || cmd_q != C_ACT;
    {bg, ba} <= pay.bank;
    case (cmd_q)
      C_ACT:   a <= 17'(pay.row);
      C_RD:    a <= {3'b101, 4'b0100, pay.col, 3'b000};    // a12 high: BL8, a10 low: no auto precharge
      C_WR:    a <= {3'b100, 4'b0100, pay.col, 3'b000};
      C_PRE:   a <= {3'b010, 14'h0000};
      C_PREA:  a <= {3'b010, 14'h0400};
      C_REF:   a <= {3'b001, 14'h0000};
      default: a <= {3'b111, 14'h0000};
    endcase
  end

  // ------------------------------------------------------------------ write data
  logic [2*DQ+DQ/4-1:0]   w_buf [WQ*BURST];
  logic [2*DQ+DQ/4-1:0]   w_q;
  logic [CWL-1:0]         ws_v;                      // writes sent, waiting for their data clocks
  logic [CWL-1:0][WI-1:0] ws_slot;
  logic [1:0]             w_beat;
  logic                   w_run, w_run_q;
  logic [WI-1:0]          w_cur, w_cur_q;
  assign w_run = ws_v[CWL-1] || w_beat != 2'd0;
  assign w_cur = w_beat == 2'd0 ? ws_slot[CWL-1] : w_cur_q;
  always_ff @(posedge clk) begin
    if (in_go && in_we) w_buf[{w_slot, in_beat}] <= {in_strb, in_data};
    w_q             <= w_buf[{w_cur, w_beat}];
    w_cur_q         <= w_cur;
    ws_v            <= {ws_v[CWL-2:0], do_wr};
    ws_slot         <= {ws_slot[CWL-2:0], w_col_idx};
    w_beat          <= w_beat + 2'(w_run);
    w_run_q         <= w_run;
    wr_en           <= w_run_q;
    {dm_n, wr_data} <= w_q;
    if (in_go && in_we)          w_busy[w_slot] <= 1'b1;
    if (w_run && w_beat == 2'd3) w_busy[w_cur]  <= 1'b0;
    if (rst) begin
      ws_v    <= '0;
      w_beat  <= '0;
      w_run_q <= 1'b0;
      wr_en   <= 1'b0;
      w_busy  <= '0;
    end
  end

  // ------------------------------------------------------------------ read data
  logic [IDW-1:0] id_mem [16];
  logic [3:0]     id_wp, id_rp;
  logic [1:0]     r_beat;
  assign rd_end = rd_valid && r_beat == 2'd3;
  always_ff @(posedge clk) begin
    if (cmd_q == C_RD) id_mem[id_wp] <= r_pay.id;
    id_wp     <= id_wp + 4'(cmd_q == C_RD);
    id_rp     <= id_rp + 4'(rd_end);
    r_beat    <= r_beat + 2'(rd_valid);
    on_way    <= on_way + 5'(do_rd) - 5'(rd_end);
    rsp_valid <= rd_valid;
    rsp_last  <= rd_end;
    rsp_id    <= id_mem[id_rp];
    rsp_data  <= rd_data;
    if (rst) begin
      id_wp     <= '0;
      id_rp     <= '0;
      r_beat    <= '0;
      on_way    <= '0;
      rsp_valid <= 1'b0;
      rsp_last  <= 1'b0;
    end
  end
  assign idle = !in_v && r_valid == '0 && w_busy == '0 && on_way == '0 && !rsp_valid && !w_run_q && !wr_en;
endmodule
