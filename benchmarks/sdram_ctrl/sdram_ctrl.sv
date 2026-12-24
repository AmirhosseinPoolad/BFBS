// Controller for a 16-bit single-data-rate SDRAM with four banks (JEDEC command set).
//
// Requests are single 16-bit words with byte strobes, taken when req_valid && req_ready and carried
// out in order. Read data come in request order with rd_valid and cannot be stalled. The word
// address is {row, bank, column}, so a sequential stream moves to the next bank at the end of a row.
//
// Rows stay open after an access. Requests wait in a queue of QD entries; while the oldest ones are
// served, the banks of younger ones are precharged and activated ahead of time, unless an older
// request still needs the same bank. Row commands go before column commands, because each of them
// has to be issued anyway and an early one hides its latency. The burst length is 1, so an open row
// takes a column command, and moves a word, in every clock.
//
// A read that finds its row open and the queue empty has rd_valid high CL + 3 clocks after it was
// accepted; T_RCD more if the bank is closed, T_RP + T_RCD more if another row is open.
//
// Refresh: one is due every T_REFI clocks. It is postponed while there are requests, until POSTPONE
// are due; then it goes first. All rows are closed for it, which also bounds the time a row is open to
// about (POSTPONE + 1) * T_REFI (the usual limit is 100 us).
// Power-down: cke goes low after PD_IDLE clocks without a command or request. Leaving it for a
// request or a refresh costs one clock. Rows stay open meanwhile.
// After reset: T_INIT clocks of waiting, precharge all, 8 refreshes, mode register (burst length 1,
// CAS latency CL). req_ready is low until then. Reset at any time starts this sequence again; requests
// in the queue are lost.
//
// Pins: all outputs are registered. dq_o is to be driven while dq_oe is high. dq_i is taken by
// clk CL clocks after the edge at which the SDRAM takes the read command. One clock is left free on
// the data bus between read and write data. dqm is high until the mode register has been set.
//
// Parameters: times in clocks, 1 .. 16 for T_RCD, T_RP, T_RAS, T_RC, T_RRD, T_WR, T_RFC and T_MRD; the
// defaults are those of a 256 Mbit -75 part at 133 MHz. CL 2 or 3, ROWB 11 .. 13, COLB 2 .. 10,
// QD 2 .. 8, POSTPONE 1 .. 8, PD_IDLE >= 16 (all bank timers have then run out), T_INIT >= 16,
// T_REFI well above T_RFC + T_RP. Not supported: longer bursts, auto precharge, self refresh.

module sdram_ctrl #(
  parameter int ROWB     = 13,
  parameter int COLB     = 9,
  parameter int CL       = 3,
  parameter int QD       = 4,
  parameter int T_RCD    = 3,
  parameter int T_RP     = 3,
  parameter int T_RAS    = 6,
  parameter int T_RC     = 9,
  parameter int T_RRD    = 2,
  parameter int T_WR     = 2,
  parameter int T_RFC    = 9,
  parameter int T_MRD    = 2,
  parameter int T_REFI   = 1039,
  parameter int T_INIT   = 26667,
  parameter int POSTPONE = 8,
  parameter int PD_IDLE  = 64
) (
  input  logic                   clk,
  input  logic                   rst,

  input  logic                   req_valid,
  output logic                   req_ready,
  input  logic                   req_we,
  input  logic [ROWB+COLB+1:0]   req_addr,
  input  logic [15:0]            req_wdata,
  input  logic [1:0]             req_wstrb,
  output logic                   rd_valid,
  output logic [15:0]            rd_data,

  output logic                   cke,
  output logic                   cs_n,
  output logic                   ras_n,
  output logic                   cas_n,
  output logic                   we_n,
  output logic [1:0]             ba,
  output logic [ROWB-1:0]        a,
  output logic [1:0]             dqm,
  output logic [15:0]            dq_o,
  output logic                   dq_oe,
  input  logic [15:0]            dq_i
);
  localparam int N_INIT_REF = 8;
  localparam int CNTW = $clog2(QD + 1);
  localparam int IW   = $clog2(T_INIT);
  localparam int RW   = $clog2(T_REFI);
  localparam int PW   = $clog2(PD_IDLE);

  typedef enum logic [3:0] {               // cs_n, ras_n, cas_n, we_n
    C_NOP = 4'b1111, C_ACT = 4'b0011, C_RD  = 4'b0101, C_WR = 4'b0100,
    C_PRE = 4'b0010, C_REF = 4'b0001, C_MRS = 4'b0000
  } cmd_t;
  typedef enum logic [2:0] {S_INIT, S_PALL, S_REF, S_MODE, S_RUN, S_DOWN} state_t;
  typedef struct packed {
    logic            we;
    logic [ROWB-1:0] row;
    logic [1:0]      bank;
    logic [COLB-1:0] col;
    logic [15:0]     data;
    logic [1:0]      strb;
  } req_t;

  state_t state;
  cmd_t   cmd;                             // command of this clock, on the pins in the next
  logic   up;                              // initialisation finished

  // ---- request queue; entry 0 is the oldest ----
  req_t [QD-1:0]   q;
  logic [CNTW-1:0] count;
  logic            pop;
  req_t            head;
  wire             push = req_valid && req_ready;
  wire  [CNTW-1:0] tail = count - CNTW'(pop);
  assign head      = q[0];
  assign req_ready = up && count != CNTW'(QD);
  always_ff @(posedge clk) begin
    for (int i = 0; i < QD; i++)
      if (push && tail == CNTW'(i)) q[i] <= {req_we, req_addr, req_wdata, req_wstrb};
      else if (pop && i < QD-1)     q[i] <= q[i < QD-1 ? i+1 : i];
    count <= rst ? '0 : tail + CNTW'(push);
  end

  // ---- bank state; a timer at zero allows the command ----
  logic [3:0]           is_open;
  logic [3:0][ROWB-1:0] open_row;
  logic [3:0][3:0]      t_act, t_pre, t_col;   // until activate, precharge, read or write
  logic [3:0]           t_rrd;                 // until an activate of any bank
  logic [2:0]           t_turn;                // until a write, after a read
  logic [3:0]           act_ok, pre_ok, col_ok;
  always_comb
    for (int b = 0; b < 4; b++) begin
      act_ok[b] = t_act[b] == '0;
      pre_ok[b] = t_pre[b] == '0;
      col_ok[b] = t_col[b] == '0;
    end

  function automatic logic [3:0] dec(input logic [3:0] t);
    return t == '0 ? '0 : t - 4'd1;
  endfunction
  function automatic logic [3:0] later(input logic [3:0] t, input logic [3:0] n);
    return dec(t) > n ? dec(t) : n;
  endfunction

  // ---- what the queue wants ----
  logic       row_go, row_act;             // a row command is possible; it is an activate
  logic [1:0] row_bank;
  logic [ROWB-1:0] row_row;
  always_comb begin
    logic older;                           // an older request uses the same bank
    row_go   = 1'b0;
    row_act  = 1'b0;
    row_bank = '0;
    row_row  = '0;
    for (int i = QD-1; i >= 0; i--) begin  // the oldest one wins
      older = 1'b0;
      for (int j = 0; j < i; j++) older |= q[j].bank == q[i].bank;
      if (CNTW'(i) < count && !older) begin
        if (!is_open[q[i].bank] ? act_ok[q[i].bank] && t_rrd == '0
                                : pre_ok[q[i].bank] && open_row[q[i].bank] != q[i].row) begin
          row_go   = 1'b1;
          row_act  = !is_open[q[i].bank];
          row_bank = q[i].bank;
          row_row  = q[i].row;
        end
      end
    end
  end
  wire col_go = count != '0 && is_open[head.bank] && open_row[head.bank] == head.row
                && col_ok[head.bank] && (!head.we || t_turn == '0);

  // ---- refresh bookkeeping ----
  logic [RW-1:0] refi;
  logic [3:0]    due;
  wire           ref_now = due != '0 && (count == '0 || due >= 4'(POSTPONE));

  // ---- command selection ----
  wire           wake = count != '0 || due != '0;
  logic [PW-1:0] idle;
  logic [IW-1:0] init_cnt;
  logic [2:0]    init_ref;
  always_comb begin
    cmd = C_NOP;
    case (state)
      S_PALL: if (&pre_ok && (is_open != '0 || !up)) cmd = C_PRE;
      S_REF:  if (&act_ok) cmd = C_REF;
      S_MODE: if (&act_ok) cmd = C_MRS;
      S_RUN:
        if (!ref_now) begin
          if (row_go && row_act)      cmd = C_ACT;
          else if (row_go)            cmd = C_PRE;
          else if (col_go && head.we) cmd = C_WR;
          else if (col_go)            cmd = C_RD;
        end
      default: ;
    endcase
  end
  assign pop = cmd == C_RD || cmd == C_WR;

  always_ff @(posedge clk) begin
    case (state)
      S_INIT: begin
        init_cnt <= init_cnt - IW'(1);
        if (init_cnt == '0) state <= S_PALL;
      end
      S_PALL: if (cmd == C_PRE || (is_open == '0 && up)) state <= S_REF;
      S_REF:
        if (cmd == C_REF) begin
          init_ref <= init_ref - 3'd1;
          if (up)                   state <= S_RUN;
          else if (init_ref == '0)  state <= S_MODE;
        end
      S_MODE:
        if (cmd == C_MRS) begin
          state <= S_RUN;
          up    <= 1'b1;
        end
      S_RUN:
        if (ref_now) state <= S_PALL;
        else if (count == '0 && idle == PW'(PD_IDLE-1)) state <= S_DOWN;
      S_DOWN: if (wake) state <= S_RUN;
      default: state <= S_INIT;
    endcase

    idle <= state == S_RUN && cmd == C_NOP && count == '0 ? idle + PW'(1) : '0;

    if (up) refi <= refi == '0 ? RW'(T_REFI-1) : refi - RW'(1);
    due <= due + 4'(up && refi == '0) - 4'(up && cmd == C_REF);

    if (rst) begin
      state    <= S_INIT;
      up       <= 1'b0;
      init_cnt <= IW'(T_INIT-1);
      init_ref <= 3'(N_INIT_REF-1);
      idle     <= '0;
      refi     <= RW'(T_REFI-1);
      due      <= '0;
    end
  end

  // ---- bank timers ----
  always_ff @(posedge clk) begin
    for (int b = 0; b < 4; b++) begin
      t_act[b] <= dec(t_act[b]);
      t_pre[b] <= dec(t_pre[b]);
      t_col[b] <= dec(t_col[b]);
      if (cmd == C_ACT && row_bank == 2'(b)) begin
        is_open[b]  <= 1'b1;
        open_row[b] <= row_row;
        t_act[b]    <= 4'(T_RC-1);
        t_pre[b]    <= 4'(T_RAS-1);
        t_col[b]    <= 4'(T_RCD-1);
      end
      if (cmd == C_PRE && (row_bank == 2'(b) || state == S_PALL)) begin
        is_open[b] <= 1'b0;
        t_act[b]   <= later(t_act[b], 4'(T_RP-1));
      end
      if (cmd == C_WR && head.bank == 2'(b)) t_pre[b] <= later(t_pre[b], 4'(T_WR-1));
      if (cmd == C_REF) t_act[b] <= 4'(T_RFC-1);
      if (cmd == C_MRS) t_act[b] <= 4'(T_MRD-1);
    end
    t_rrd  <= cmd == C_ACT ? 4'(T_RRD-1) : dec(t_rrd);
    t_turn <= cmd == C_RD ? 3'(CL+1) : t_turn == '0 ? '0 : t_turn - 3'd1;
    if (rst) begin
      is_open <= '0;
      t_act   <= '0;
      t_pre   <= '0;
      t_col   <= '0;
      t_rrd   <= '0;
      t_turn  <= '0;
    end
  end

  // ---- pins ----
  logic [ROWB-1:0] mode;
  assign mode = ROWB'({3'(CL), 4'b0000});  // sequential, burst length 1
  always_ff @(posedge clk) begin
    {cs_n, ras_n, cas_n, we_n} <= rst ? C_NOP : cmd;
    cke   <= !rst && (state != S_DOWN || wake);   // up one clock before a command
    dq_oe <= !rst && cmd == C_WR;
    dq_o  <= head.data;
    dqm   <= !up ? 2'b11 : cmd == C_WR ? ~head.strb : 2'b00;
    ba    <= cmd == C_MRS ? '0 : pop ? head.bank : row_bank;
    case (cmd)
      C_ACT:   a <= row_row;
      C_PRE:   a <= ROWB'(state == S_PALL) << 10;
      C_MRS:   a <= mode;
      default: a <= ROWB'(head.col);       // a10 low: no auto precharge
    endcase
  end

  // ---- read data ----
  logic [CL:0] rd_sh;                      // a read is on the pins, then CL clocks of latency
  always_ff @(posedge clk) begin
    rd_sh    <= rst ? '0 : {rd_sh[CL-1:0], cmd == C_RD};
    rd_valid <= !rst && rd_sh[CL];
    rd_data  <= dq_i;
  end
endmodule
