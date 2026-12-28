// Self-checking bench for sdram_ctrl.
//
// sdram_model behaves like the memory chip: it stores the data, returns them CL clocks after a read
// on a shared three-state bus, and reports every violation of the command protocol, of the bank
// timing, of the refresh rate and of the bus turnaround. It has its own copy of the timing values.
// It also records the smallest spacing seen for every timing rule, which must be equal to the rule:
// the controller must not be slower than necessary either.
// ctrl_bench sends the requests, and compares the commands on the pins with the accepted
// requests, the read data with a reference memory, and latencies with the documented ones.
//
// Four configurations run one after the other. Prints PASS or FAIL.
`timescale 1ns/1ps

module tb_sdram_ctrl;
  logic clk = 0;
  always #5 clk = ~clk;
  wire f0, f1, f2, f3;
  int  e0, e1, e2, e3;
  // T_RC longer than T_RAS + T_RP, shortest queue, CL 2
  ctrl_bench #(.ROWB(11), .COLB(4), .CL(2), .QD(2), .T_RCD(2), .T_RP(2), .T_RAS(5), .T_RC(10), .T_RRD(3), .T_WR(3),
               .T_RFC(12), .T_MRD(3), .T_REFI(150), .T_INIT(20), .POSTPONE(1), .PD_IDLE(16), .SWEEP(1))
    b0 (.ck(clk), .go(1'b1), .fin(f0), .errors(e0));
  // shortest times, longest T_RFC, longest queue, column addresses up to a9
  ctrl_bench #(.ROWB(12), .COLB(10), .CL(3), .QD(8), .T_RCD(1), .T_RP(1), .T_RAS(2), .T_RC(3), .T_RRD(1), .T_WR(1),
               .T_RFC(16), .T_MRD(1), .T_REFI(100), .T_INIT(16), .POSTPONE(3), .PD_IDLE(20), .SWEEP(1))
    b1 (.ck(clk), .go(f0), .fin(f1), .errors(e1));
  // the defaults
  ctrl_bench #(.ROWB(13), .COLB(9), .CL(3), .QD(4), .T_RCD(3), .T_RP(3), .T_RAS(6), .T_RC(9), .T_RRD(2), .T_WR(2),
               .T_RFC(9), .T_MRD(2), .T_REFI(1039), .T_INIT(26667), .POSTPONE(8), .PD_IDLE(64), .SWEEP(0))
    b2 (.ck(clk), .go(f1), .fin(f2), .errors(e2));
  // longest times. T_RCD stays below T_RAS, otherwise T_RAS + T_RP cannot be reached; PD_IDLE is above T_RC + CL + 3,
  // so that the latency tests do not meet a power-down
  ctrl_bench #(.ROWB(11), .COLB(4), .CL(2), .QD(2), .T_RCD(15), .T_RP(16), .T_RAS(16), .T_RC(16), .T_RRD(16), .T_WR(16),
               .T_RFC(16), .T_MRD(16), .T_REFI(250), .T_INIT(20), .POSTPONE(1), .PD_IDLE(40), .SWEEP(1))
    b3 (.ck(clk), .go(f2), .fin(f3), .errors(e3));
  initial begin
    wait (f3 || e0 + e1 + e2 + e3 >= 20);
    if (e0 + e1 + e2 + e3 == 0) $display("PASS");
    else $display("FAIL: %0d errors", e0 + e1 + e2 + e3);
    $finish;
  end
endmodule

// ---------------------------------------------------------------------------------------------
module sdram_model #(
  parameter int ROWB = 13, COLB = 9, CL = 3, T_RCD = 3, T_RP = 3, T_RAS = 6, T_RC = 9, T_RRD = 2, T_WR = 2,
                T_RFC = 9, T_MRD = 2, T_REFI = 1039, T_INIT = 26667, POSTPONE = 8, PD_IDLE = 64
) (
  input logic clk, rst, cke, cs_n, ras_n, cas_n, we_n,
  input logic [1:0] ba, dqm,
  input logic [ROWB-1:0] a,
  inout wire [15:0] dq
);
  localparam int AW = ROWB + COLB + 2;
  logic [15:0] mem [1 << AW];
  int errors = 0;

  function automatic logic [15:0] fill(input int i);       // contents at power-up
    return 16'(i * 40503) ^ 16'(i >> 11);
  endfunction
  // only the rows the bench uses; the others stay unknown, and reading them is an error
  function automatic int used_row(input int i);
    return i < 8 ? (i << (ROWB-3)) | (7 - i) : i == 8 ? 5 : i == 9 ? 6 : i;   // 0 .. 11: 8 rows, 5, 6, 10, 11
  endfunction
  int adr;
  initial
    for (int r = 0; r < 12; r++)
      for (int i = 0; i < (4 << COLB); i++) begin
        adr = (used_row(r) << (COLB + 2)) + i;
        mem[adr] = fill(adr);
      end

  // what the bench reads: one pulse per read or write command
  logic          ev_rd = 0, ev_wr = 0;
  logic [AW-1:0] ev_addr;
  logic [15:0]   ev_data;
  logic [1:0]    ev_mask;

  int  n = 0;                                               // clock count
  int  phase = 0;                                           // 0 waiting, 1 precharged, 2 mode set
  int  t_rst = 0, n_ref_init = 0, n_ref = 0, t_run = 0, owed = 0, max_owed = 0;
  int  l_act [4], l_pre [4], l_wr [4], l_any_act = -999, l_ref = -999, l_mrs = -999, l_rd = -999, l_cmd = 0;
  logic [3:0] open = 0;
  logic [ROWB-1:0] row [4];
  logic cke_q = 0;
  int  n_down = 0, n_down_open = 0, t_down = 0;
  int  n_act = 0, n_pre = 0, n_col = 0;
  int  m_rcd = 999, m_rp = 999, m_ras = 999, m_rc = 999, m_rrd = 999, m_wr = 999, m_rfc = 999, m_mrd = 999,
       m_rpre = 999, m_turn = 999, m_init = 999999, m_rpref = 999;
  logic [2:0]  p_v = 0;                                     // reads under way
  logic [15:0] p_d [3];
  logic [1:0]  dqm_q = 0;
  logic [15:0] drv = 'z;
  logic        on = 0;
  assign dq = drv;
  initial for (int b = 0; b < 4; b++) begin l_act[b] = -999; l_pre[b] = -999; l_wr[b] = -999; end

  task automatic bad(input string s);
    errors++;
    if (errors < 20) $display("%m: %s, clock %0d", s, n);
  endtask
  // spacing of two commands: at least t; m keeps the smallest
  task automatic gap(input int since, input int t, inout int m, input string s);
    if (n - since < t) bad(s);
    if (n - since < m) m = n - since;
  endtask

  wire [AW-1:0] here = {row[ba], ba, a[COLB-1:0]};
  wire [3:0]    cmd  = {cs_n, ras_n, cas_n, we_n};
  always @(posedge clk) begin
    n <= n + 1;
    ev_rd <= 0;
    ev_wr <= 0;
    cke_q <= cke;
    dqm_q <= dqm;
    if (^{cke, cmd} === 1'bx) begin
      if (n > 3) bad("unknown command");
    end else begin
      if (!cke || !cke_q) begin
        if (!cs_n) bad("command without clock enable");
        if (!cke && cke_q && phase == 2) begin
          n_down <= n_down + 1;
          if (open != 0) n_down_open <= n_down_open + 1;
          t_down <= n;
          if (n - l_cmd < T_RFC || n - l_cmd < T_RC || n - l_rd <= CL + 1) bad("power-down with work under way");
          if (n - l_cmd != PD_IDLE + 1) bad("not PD_IDLE clocks between the last command and power-down");
        end
      end else if (!cs_n) begin
        l_cmd <= n;
        if (phase == 0) begin
          if (cmd != 4'b0010 || !a[10]) bad("first command is not precharge all");
          if (n - t_rst < T_INIT) bad("initial wait too short");
          if (n - t_rst < m_init) m_init <= n - t_rst;
        end
        if (phase != 2 && dqm !== 2'b11) bad("dqm low during initialisation");
        if (n - l_mrs < T_MRD) bad("tMRD");
        if (n - l_mrs < m_mrd) m_mrd <= n - l_mrs;
        case (cmd)
          4'b0010: begin                                    // precharge
            for (int b = 0; b < 4; b++)
              if (a[10] || ba == b) begin
                if (open[b]) begin
                  gap(l_act[b], T_RAS, m_ras, "tRAS");
                  gap(l_wr[b], T_WR, m_wr, "tWR");
                end
                open[b]  <= 0;
                l_pre[b] <= n;
              end
            if (l_rd == n - 1) m_rpre <= 1;
            if (phase == 2 && (a[10] ? open == 0 : !open[ba])) bad("precharge of a closed bank");
            if (phase == 2) n_pre <= n_pre + 1;
            if (phase == 0) phase <= 1;
          end
          4'b0001: begin                                    // refresh
            if (open != 0) bad("refresh with an open row");
            for (int b = 0; b < 4; b++) begin
              gap(l_pre[b], T_RP, m_rpref, "tRP before refresh");
              if (n - l_act[b] < T_RC) bad("tRC before refresh");
            end
            gap(l_ref, T_RFC, m_rfc, "tRFC");
            l_ref <= n;
            if (phase == 1) n_ref_init <= n_ref_init + 1; else n_ref <= n_ref + 1;
          end
          4'b0000: begin                                    // mode register
            if (phase != 1 || n_ref_init != 8) bad("mode register set out of order");
            if (open != 0) bad("mode register set with an open row");
            gap(l_ref, T_RFC, m_rfc, "tRFC before mode");
            if (a !== ROWB'(CL * 16) || ba !== 0) bad("mode register value");
            l_mrs <= n;
            phase <= 2; t_run <= n; n_ref <= 0;
          end
          4'b0011: begin                                    // activate
            if (open[ba]) bad("activate of an open bank");
            gap(l_pre[ba], T_RP, m_rp, "tRP");
            gap(l_act[ba], T_RC, m_rc, "tRC");
            gap(l_any_act, T_RRD, m_rrd, "tRRD");
            gap(l_ref, T_RFC, m_rfc, "tRFC");
            open[ba] <= 1; row[ba] <= a;
            l_act[ba] <= n; l_any_act <= n;
            n_act <= n_act + 1;
          end
          4'b0101, 4'b0100: begin                           // read, write
            if (!open[ba]) bad("access to a closed bank");
            if (a >> COLB != 0) bad("column address bits above the column");
            gap(l_act[ba], T_RCD, m_rcd, "tRCD");
            n_col <= n_col + 1;
            ev_addr <= here;
            if (we_n) begin
              ev_rd <= 1; l_rd <= n;
              if (dq !== 16'hzzzz && !on) bad("bus driven in a read command");
            end else begin
              ev_wr <= 1; ev_data <= dq; ev_mask <= dqm; l_wr[ba] <= n;
              gap(l_rd, CL + 2, m_turn, "bus turnaround");
              if (^dq === 1'bx) bad("unknown write data");
              if (!dqm[0]) mem[here][7:0]  <= dq[7:0];
              if (!dqm[1]) mem[here][15:8] <= dq[15:8];
            end
          end
          default: bad("unsupported command");
        endcase
        if (phase != 2 && (cmd == 4'b0011 || cmd == 4'b0101 || cmd == 4'b0100)) bad("access before initialisation");
      end
      if (phase == 2) begin                                 // refreshes due and not done
        owed = (n - t_run) / T_REFI - n_ref;
        if (owed > max_owed) max_owed = owed;
        if (owed > POSTPONE) bad("refresh too late");
        if (owed < 0) bad("refresh before it is due");
      end
    end
    // The chip has no reset: it carries out what is on its pins. The controller has to start over.
    if (rst) begin
      phase <= 0; n_ref_init <= 0; t_rst <= n;
    end
    // Read data: driven from 6 ns after edge CL-1 to 3 ns after edge CL. dqm masks two clocks later.
    p_v    <= {p_v[1:0], cke && cke_q && cmd == 4'b0101};
    p_d[0] <= mem[here]; p_d[1] <= p_d[0]; p_d[2] <= p_d[1];
    if (p_v[CL-2]) begin
      if (!on) on <= #6 1; else drv <= #3 16'hxxxx;
      drv <= #6 {dqm_q[1] ? 8'hzz : p_d[CL-2][15:8], dqm_q[0] ? 8'hzz : p_d[CL-2][7:0]};
    end else begin
      on  <= #3 0;
      drv <= #3 16'hzzzz;
    end
  end
endmodule

// ---------------------------------------------------------------------------------------------
module ctrl_bench #(
  parameter int ROWB = 13, COLB = 9, CL = 3, QD = 4, T_RCD = 3, T_RP = 3, T_RAS = 6, T_RC = 9, T_RRD = 2, T_WR = 2,
                T_RFC = 9, T_MRD = 2, T_REFI = 1039, T_INIT = 26667, POSTPONE = 8, PD_IDLE = 64, SWEEP = 0
) (
  input  logic ck, go,
  output logic fin,
  output int   errors
);
  localparam int AW = ROWB + COLB + 2;
  localparam int LIMIT = 40 * (T_RC + T_RFC + QD) + 200;    // longest wait for anything
  wire clk = ck && go && !fin;

  logic          rst, req_valid, req_ready, req_we, rd_valid;
  logic [AW-1:0] req_addr;
  logic [15:0]   req_wdata, rd_data, dq_o;
  logic [1:0]    req_wstrb, ba, dqm;
  logic          cke, cs_n, ras_n, cas_n, we_n, dq_oe;
  logic [ROWB-1:0] a;
  wire  [15:0]   dq;
  assign dq = dq_oe ? dq_o : 16'hzzzz;
  sdram_ctrl #(.ROWB(ROWB), .COLB(COLB), .CL(CL), .QD(QD), .T_RCD(T_RCD), .T_RP(T_RP), .T_RAS(T_RAS), .T_RC(T_RC),
    .T_RRD(T_RRD), .T_WR(T_WR), .T_RFC(T_RFC), .T_MRD(T_MRD), .T_REFI(T_REFI), .T_INIT(T_INIT), .POSTPONE(POSTPONE),
    .PD_IDLE(PD_IDLE)) dut (.dq_i(dq), .*);
  sdram_model #(.ROWB(ROWB), .COLB(COLB), .CL(CL), .T_RCD(T_RCD), .T_RP(T_RP), .T_RAS(T_RAS), .T_RC(T_RC),
    .T_RRD(T_RRD), .T_WR(T_WR), .T_RFC(T_RFC), .T_MRD(T_MRD), .T_REFI(T_REFI), .T_INIT(T_INIT), .POSTPONE(POSTPONE),
    .PD_IDLE(PD_IDLE))
    ram (.*);

  int   my_errors = 0;
  assign errors = my_errors + ram.errors;
  task automatic bad(input string s);
    my_errors++;
    if (my_errors < 20) $display("%m: %s, clock %0d", s, ram.n);
  endtask

  // both ends of the bus driving at the same time
  always @(posedge ram.on or posedge dq_oe) begin
    #0.1;
    if (ram.on && dq_oe) bad("bus contention");
  end

  // ---- reference memory: contents after all accepted requests ----
  logic [15:0] ref_mem [1 << AW];
  int adr;
  initial
    for (int r = 0; r < 12; r++)
      for (int i = 0; i < (4 << COLB); i++) begin
        adr = (ram.used_row(r) << (COLB + 2)) + i;
        ref_mem[adr] = ram.fill(adr);
      end

  logic [15:0]    exp_q [$];                 // read data to come
  logic [AW+18:0] cmd_q [$];                 // requests not yet seen on the pins
  logic [AW+18:0] c;
  logic [15:0]    want;
  int  n_req = 0, n_rd = 0, n_check = 0, t_acc, t_data, t_prev = 0, n_gapless = 0, n_wait = 0;
  logic rst_q = 0;
  always @(posedge clk) begin
    rst_q <= rst;
    // the command on the pins at the reset edge is still carried out, the requests behind it are lost
    if (ram.ev_rd || ram.ev_wr) begin
      if (cmd_q.size() == 0) bad("access without a request");
      else begin
        c = cmd_q.pop_front();
        if (c[AW+18] !== ram.ev_wr || c[AW+17:18] !== ram.ev_addr) bad("wrong access");
        if (ram.ev_wr && (c[17:2] !== ram.ev_data || c[1:0] !== ~ram.ev_mask)) bad("wrong write data or strobes");
      end
    end
    if (rst_q) cmd_q.delete();
    if (rst) exp_q.delete();
    else begin
      if (req_ready === 1'bx || rd_valid === 1'bx) begin if (ram.n > 3) bad("unknown handshake"); end
      if (rd_valid) begin
        n_check++;
        t_data = ram.n;
        if (ram.n == t_prev + 1) n_gapless++;
        t_prev = ram.n;
        if (exp_q.size() == 0) bad("read data without a request");
        else begin
          want = exp_q.pop_front();
          if (^want === 1'bx) bad("bench error: read of a word without contents");
          if (rd_data !== want) begin
            bad("wrong read data");
            if (my_errors < 20) $display("  %h, expected %h", rd_data, want);
          end
        end
      end
      if (req_valid && !req_ready) n_wait++;
      if (req_valid && req_ready) begin
        n_req++;
        t_acc = ram.n;
        cmd_q.push_back({req_we, req_addr, req_wdata, req_wstrb});
        if (req_we) begin
          if (req_wstrb[0]) ref_mem[req_addr][7:0]  = req_wdata[7:0];
          if (req_wstrb[1]) ref_mem[req_addr][15:8] = req_wdata[15:8];
        end else exp_q.push_back(ref_mem[req_addr]);
      end
    end
  end

  // ---- requests ----
  logic stop = 0;
  int   w;
  task automatic tick();
    @(posedge clk); #1;
    if (rst) stop = 1;
  endtask

  task automatic req(input logic we, input logic [AW-1:0] addr, input logic [1:0] strb);
    if (!stop) begin
      req_valid = 1; req_we = we; req_addr = addr; req_wdata = 16'($urandom); req_wstrb = strb;
      w = 0;
      @(negedge clk);
      while (!req_ready && !stop) begin
        w++;
        if (w > LIMIT) begin bad("request not taken"); my_errors += 20; stop = 1; end
        if (rst) stop = 1; else @(negedge clk);
      end
      tick();
      req_valid = 0; req_addr = AW'($urandom); req_we = 1'($urandom);
    end
  endtask

  task automatic drain();
    w = 0;
    while ((exp_q.size() != 0 || cmd_q.size() != 0) && w < LIMIT && !stop) begin tick(); w++; end
    if (w >= LIMIT) begin bad("requests not finished"); my_errors += 20; end
  endtask

  function automatic logic [AW-1:0] at(input int row, input int bank, input int col);
    return {ROWB'(row), 2'(bank), COLB'(col)};
  endfunction

  // Random requests over a few rows, whose numbers use the upper and lower address bits
  task automatic traffic(input int count, input int local_pct, input int write_pct, input int idle_pct);
    int r, b, k, x;
    r = 7; b = 0; k = 0;
    for (int i = 0; i < count && !stop; i++) begin
      if ($urandom_range(0, 99) >= local_pct) begin
        x = $urandom_range(0, 7);
        r = (x << (ROWB-3)) | (7 - x);
        b = $urandom_range(0, 3);
      end
      k = $urandom_range(0, 3) == 0 ? $urandom : k + 1;
      while ($urandom_range(0, 99) < idle_pct && !stop) tick();
      req($urandom_range(0, 99) < write_pct, at(r, b, k & 'h20f), $urandom_range(0, 2) == 0 ? 2'($urandom) : 2'b11);
    end
  endtask

  task automatic expect_latency(input int t, input string s);
    drain();
    if (t_data - t_acc != t) begin
      bad(s);
      $display("  latency %0d, expected %0d", t_data - t_acc, t);
    end
  endtask

  task automatic after_refresh();            // right after a refresh, all banks closed and usable
    int k;
    k = ram.n_ref;
    w = 0;
    while (ram.n_ref == k && w < 2*T_REFI + 100) begin tick(); w++; end
    if (ram.n_ref == k) bad("no refresh while idle");
    repeat (T_RFC) tick();
  endtask

  task automatic start(input int len);       // reset, then the whole initialisation
    rst = 1;
    repeat (len) @(posedge clk);
    #2 rst = 0;
    stop = 0; req_valid = 0;
    w = 0;
    while (!req_ready && w < T_INIT + 8*T_RFC + T_RP + 20) begin tick(); w++; end
    if (!req_ready) begin bad("initialisation does not end"); my_errors += 20; end
  endtask

  task automatic limit(input int seen, input int rule, input string s);
    if (seen != rule) begin bad(s); $display("  smallest spacing %0d, rule %0d", seen, rule); end
  endtask

  int  t0, n0, m, off, n_differ, span, n_reset = 0, n_busy = 0, n_lost;
  initial begin
    fin = 0; rst = 0; req_valid = 0; req_we = 0; req_addr = 0; req_wdata = 0; req_wstrb = 0;
    wait (go);
    @(posedge clk); #1;
    start(1);

    // 1. Every address bit by itself, both values, then read back
    for (int i = 0; i <= AW; i++) req(1, i == AW ? '0 : AW'(1) << i, 2'b11);
    for (int i = 0; i <= AW; i++) req(1, i == AW ? '1 : ~(AW'(1) << i), 2'b11);
    for (int i = 0; i <= AW; i++) begin
      req(0, i == AW ? '0 : AW'(1) << i, 2'b11);
      req(0, i == AW ? '1 : ~(AW'(1) << i), 2'b11);
    end
    drain();

    // 2. Read latencies
    for (int b = 0; b < 4; b++) begin
      after_refresh();
      req(0, at(5, b, 1), 2'b11);
      expect_latency(CL + 3 + T_RCD, "read latency, closed bank");
      req(0, at(5, b, 2), 2'b11);
      expect_latency(CL + 3, "read latency, open row");
      repeat (T_RC) tick();
      req(0, at(6, b, 3), 2'b11);
      expect_latency(CL + 3 + T_RP + T_RCD, "read latency, other row");
      w = 0;
      while (cke && w < PD_IDLE + 20) begin tick(); w++; end
      if (cke) bad("no power-down");
      if (ram.n - t_data > PD_IDLE + 2) bad("power-down late");
      req(0, at(6, b, 4), 2'b11);
      expect_latency(CL + 4, "read latency, open row in power-down");
    end

    // 3. Streams: an open row gives a word per clock in both directions
    for (int d = 0; d < 2; d++) begin
      span = COLB < 8 ? 1 << COLB : 64;
      after_refresh();
      req(0, at(11, 0, 0), 2'b11);
      drain();
      n0 = n_check; t0 = ram.n;
      n_gapless = 0;
      for (int i = 0; i < span; i++) req(d == 1, at(11, 0, i), 2'b11);
      if (ram.n - t0 != span) bad("stream not taken in every clock");
      drain();
      if (d == 0 && n_gapless < span - 1) bad("gaps in a read stream");
    end
    //    12 reads in each bank, only bank 0 open. At the first change the new request is alone in the queue
    //    and costs T_RCD clocks. The queue has filled meanwhile, to m requests while a word goes out per clock,
    //    so the next activates start m clocks ahead: one clock for the command and what is left of T_RCD.
    after_refresh();
    req(0, at(10, 0, 0), 2'b11);
    drain();
    n0 = n_check;
    fork
      for (int b = 0; b < 4; b++)
        for (int i = 0; i < 12; i++) req(0, at(10, b, i), 2'b11);
      begin
        while (n_check == n0) @(posedge clk) #1;
        t0 = t_data;
      end
    join
    drain();
    m = QD - 1 < 1 + T_RCD ? QD - 1 : 1 + T_RCD;
    n0 = 47 + T_RCD + 2 * (1 + (T_RCD > m ? T_RCD - m : 0));
    if (t_data - t0 != n0) begin bad("stream across banks"); $display("  %0d clocks, expected %0d", t_data - t0, n0); end

    //    A queue filled during a refresh, all for bank 0 but the last: the oldest request is served first, and
    //    the bank of the last one is opened as soon as T_RRD allows.
    n0 = ram.n_ref;
    w = 0;
    while (ram.n_ref == n0 && w < 2*T_REFI + 100) begin tick(); w++; end
    for (int i = 0; i < QD; i++) req(0, at(5, i == QD-1 ? 1 : 0, i), 2'b11);
    drain();
    if (ram.l_act[1] - ram.l_act[0] != T_RRD) begin bad("activate for the last queue entry"); $display("  after %0d clocks", ram.l_act[1] - ram.l_act[0]); end
    //    Bank 1 has another row open: it is closed in the first clock its request can be seen, although
    //    requests for bank 0 are still being served.
    after_refresh();
    req(0, at(5, 1, 0), 2'b11);
    drain();
    repeat (T_RC) tick();
    for (int i = 0; i < 12; i++) req(0, at(10, 0, i), 2'b11);
    req(0, at(10, 1, 0), 2'b11);
    drain();
    if (ram.l_pre[1] - t_acc != 2) begin bad("precharge ahead"); $display("  after %0d clocks", ram.l_pre[1] - t_acc); end

    // 4. Random traffic
    for (int i = 0; i < 40; i++)
      traffic(400, (i % 4) * 30, (i / 4 % 3) * 45 + 5, (i / 12 % 3) * 40);
    drain();
    //    bursts between pauses of every length around power-down
    for (int i = 0; i < 2*PD_IDLE + 10; i++) begin
      traffic(2, 0, 50, 0);
      repeat (i) tick();
    end
    drain();

    // 5. Refresh under full load for longer than all postponements
    t0 = ram.n;
    while (ram.n - t0 < (POSTPONE + 3) * T_REFI && !stop) traffic(50, 80, 50, 0);
    drain();
    if (ram.max_owed != POSTPONE) begin bad("refresh not postponed as documented"); $display("  %0d", ram.max_owed); end

    //    Requests end at every phase of the refresh timer while refreshes are owed, so some of those made up for
    //    meet the clock in which the next one falls due. None may be lost: the model counts them.
    if (POSTPONE > 1 && T_REFI < 200)
      for (int k = 0; k < T_REFI && errors < 20; k++) begin
        t0 = ram.n;
        while ((ram.owed < 2 || (ram.n - ram.t_run) % T_REFI < k) && !stop && ram.n - t0 < 5 * T_REFI) req(0, at(10, 0, k), 2'b11);
        if (ram.n - t0 >= 5 * T_REFI) begin bad("refreshes not postponed under load"); my_errors += 20; end
        repeat (T_REFI / 2) tick();
      end
    //    Without requests everything owed is made up for, and then nothing is owed right after a refresh. A lost
    //    refresh would stay owed for good.
    repeat (POSTPONE * (T_RFC + 4) + 20) tick();
    after_refresh();
    if (ram.owed != 0) begin bad("refresh lost"); $display("  %0d still owed", ram.owed); end

    // 6. One-clock reset at every offset of the initialisation, of traffic, a power-down and a refresh.
    //    Afterwards memory must hold what was written up to the last write command.
    if (SWEEP != 0)
      for (off = 0; off < T_INIT + 8*T_RFC + 2*T_REFI + 60 && errors < 20; off++) begin
        start(1);
        rst = 1; @(posedge clk); #2; rst = 0; stop = 0;
        fork
          begin
            while (!req_ready && !stop) tick();
            traffic(30, 40, 60, 0);
            repeat (PD_IDLE + 6) if (!stop) tick();
            while (!stop) traffic(10, 50, 60, 20);
          end
          begin
            repeat (off) @(posedge clk);
            #1;
            if (cmd_q.size() != 0) n_busy++;
            n_lost = cmd_q.size();
            rst = 1;
            @(posedge clk); #2;
            rst = 0;
          end
        join
        n_reset++;
        stop = 0;
        start_wait();
        n_differ = 0;
        for (int r = 0; r < 8; r++)
          for (int b = 0; b < 4; b++)
            for (int k = 0; k < 32; k++) begin
              c = (AW+19)'(at((r << (ROWB-3)) | (7 - r), b, k < 16 ? k : 'h200 + k - 16));
              if (ref_mem[c[AW-1:0]] !== ram.mem[c[AW-1:0]]) begin
                ref_mem[c[AW-1:0]] = ram.mem[c[AW-1:0]];
                n_differ++;
              end
            end
        if (n_differ > n_lost) bad("reset lost more than the queue");
        traffic(20, 40, 40, 0);
        drain();
      end

    // 7. Every timing rule was reached exactly
    limit(ram.m_rcd, T_RCD, "tRCD");
    limit(ram.m_rp, T_RP, "tRP");
    limit(ram.m_rpref, T_RP, "tRP before refresh");
    limit(ram.m_ras, T_RAS, "tRAS");
    limit(ram.m_rc, T_RC > T_RAS + T_RP ? T_RC : T_RAS + T_RP, "tRC");
    limit(ram.m_rrd, T_RRD, "tRRD");
    limit(ram.m_wr, T_WR, "tWR");
    limit(ram.m_rfc, T_RFC, "tRFC");
    limit(ram.m_mrd, T_MRD > 2 ? T_MRD : 2, "tMRD");   // the first request is taken after the command
    limit(ram.m_init, T_INIT + 2, "initial wait");
    limit(ram.m_rpre, 1, "read to precharge");
    limit(ram.m_turn, CL + 2, "read to write");
    if (ram.n_down == 0 || ram.n_down_open == 0 || n_wait == 0) bad("coverage");
    $display("CL%0d QD%0d: %0d requests, %0d reads checked, %0d activates, up to %0d refreshes owed, %0d power-downs (%0d with open rows), first command after %0d clocks, %0d resets (%0d with requests waiting), %0d errors",
      CL, QD, n_req, n_check, ram.n_act, ram.max_owed, ram.n_down, ram.n_down_open, ram.m_init, n_reset, n_busy, errors);
    fin = 1;
  end

  task automatic start_wait();               // initialisation after a reset given elsewhere
    req_valid = 0;
    w = 0;
    while (!req_ready && w < T_INIT + 8*T_RFC + T_RP + 20) begin tick(); w++; end
    if (!req_ready) begin bad("initialisation does not end"); my_errors += 20; end
  endtask
endmodule
