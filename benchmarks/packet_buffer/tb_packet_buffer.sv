// Self-checking bench for packet_buffer: a small instance (64 cells, 8 queues) for the corner cases and the default size.
//
// The reference model works on whole packets and counts: it has queues of packet numbers, a ring of queue numbers and cell
// counts, but no cell addresses, lists or pointers. It takes the moments at which cells arrive, cells leave and the
// scheduler steps from the design, and works out by itself what each of these must do. Compared are every drop (clock,
// queue, reason), the free cell count in every clock, and every output beat (order of packets, data, length, queue).
// After each phase all packets the model accepted must have left and all cells must be free.
`timescale 1ns/1ps
module pb_test #(parameter int CELLS = 64, parameter int QUEUES = 8, parameter bit BIG = 0) (
  input logic clk, input logic go, output logic done, output int errors
);
  localparam int CW = $clog2(CELLS), QW = $clog2(QUEUES), MAXP = 65536, QD = CELLS;

  logic          rst = 1, s_valid = 0, s_ready, s_last = 0, s_err = 0, m_valid, m_ready = 0, m_last;
  logic [127:0]  s_data = 0, m_data;
  logic [QW-1:0] s_queue = 0, m_queue, cfg_queue = 0, drop_queue;
  logic [3:0]    s_mod = 0, m_mod;
  logic          cfg_valid = 0, cfg_ready, sched_en = 1, drop_valid;
  logic [CW:0]   cfg_limit = 0, free_cells;
  logic [2:0]    cfg_alpha = 0;
  logic [13:0]   cfg_quantum = 0;
  logic [1:0]    drop_reason;

  packet_buffer #(.CELLS(CELLS), .QUEUES(QUEUES)) dut (.*);

  // packets sent, by number
  logic [15:0]   plen [MAXP];
  logic [QW-1:0] pque [MAXP];
  logic          perr [MAXP];

  // stimulus settings
  int pv = 100, pr = 100, pcfg = 0, psch = 0, lenmode = 0, nq = QUEUES, target = 0;
  int qlo = 0;                                  // queues qlo to qlo + nq - 1,
  bit rr = 0;                                   // taken in turn instead of at random
  bit early = 0;                                // a parameter write waits from the reset on
  bit hold = 0;
  bit all_def = 0;                              // write the settings below into every queue
  int def_lim = CELLS, def_alpha = 4, def_quan = 1518, def_i = 0;

  // model
  int   m_free, m_qc [QUEUES], m_np [QUEUES], m_rp [QUEUES], m_def [QUEUES];
  int   m_lim [QUEUES], m_alp [QUEUES], m_qua [QUEUES];
  logic [15:0] m_fifo [QUEUES * QD];
  int   ring [QUEUES], ring_n, ring_r;
  bit   visit, in_drop, xd, x_ok;
  int   ip, ic, in_cells, xq, xr;               // packet and cell at the input, cells taken for it
  int   lim_s, alp_s, qua_s;
  logic [15:0] outp [MAXP];                     // packets in the order picked
  int   out_n, ep, ec, xp, xb;                  // picked, cell departure (packet, cell), output beat
  int   gp, gb;                                 // packet and beat being driven

  int cyc = 0, beats = 0, npk = 0, hold_chk = 0, tot_in = 0, tot_out = 0, tot_acc = 0;
  int n_drop [4], n_splice = 0, n_free0 = 0, n_ringfull = 0, n_miss = 0, n_stay = 0, n_leave = 0, n_step = 0, n_fresh = 0, n_list = 0;
  int n_part = 0, n_both = 0, n_cfgwait = 0, n_rst = 0, maxlen_out = 0;
  logic hv = 0;
  logic [127+QW+5:0] held;
  initial for (int i = 0; i < 4; i++) n_drop[i] = 0;
  initial errors = 0;
  initial done = 0;

  task automatic fail(input string what);
    errors++;
    if (errors <= 15) $display("ERROR %0d cells: %s at %0t (packet in %0d, out %0d)", CELLS, what, $time, ip, xp);
  endtask

  function automatic logic [127:0] word(input int p, input int b);
    logic [31:0] h;
    h = (p * 32'h9e3779b1) ^ (b * 32'h85ebca77);
    return {h ^ 32'h5a5a1234, h * 32'd2654435, p[15:0], b[15:0], ~h};
  endfunction

  function automatic int newlen(input int mode);
    case (mode)
      0:       return ($urandom_range(9) == 0) ? 64 * $urandom_range(1, 6) + $urandom_range(2) - 1 : $urandom_range(1, 400);
      1:       return 64;
      2:       return $urandom_range(1, 1518);
      5:       return 16383 + gp % 2;           // with s_err on two of four
      3:       return ($urandom_range(1) == 0) ? $urandom_range(16380, 16388) : $urandom_range(1, 16700);
      default: return $urandom_range(1, 64);
    endcase
  endfunction

  function automatic int pct; return $urandom_range(99); endfunction

  task automatic clear_model;
    m_free = CELLS; ring_n = 0; ring_r = 0; visit = 1; in_drop = 0; xd = 0; in_cells = 0;
    ip = 0; ic = 0; out_n = 0; ep = 0; ec = 0; xp = 0; xb = 0; gp = 0; gb = 0; hv <= 0;
    for (int q = 0; q < QUEUES; q++) begin
      m_qc[q] = 0; m_np[q] = 0; m_rp[q] = 0; m_def[q] = 0; m_lim[q] = CELLS; m_alp[q] = 4; m_qua[q] = 1518;
    end
    s_valid <= 0; m_ready <= 0; cfg_valid <= early;
    if (early) begin
      cfg_queue <= QW'($urandom); cfg_limit <= (CW+1)'($urandom_range(4, CELLS)); cfg_alpha <= 3'($urandom); cfg_quantum <= 14'($urandom_range(40, 900));
    end
  endtask

  task automatic model_arrival;
    int q, left, nb;
    bit lastc;
    q = pque[ip]; left = int'(plen[ip]) - 64 * ic; lastc = (left <= 64); nb = lastc ? left : 64;
    if (ic == 0) begin in_drop = 0; in_cells = 0; end
    if (!in_drop) begin
      xr = -1;
      if (m_free == 0) xr = 0;
      else if (m_qc[q] >= lim_s || m_qc[q] * 16 >= m_free * (1 << alp_s)) xr = 1;
      if (64 * ic + nb > 16383) xr = 2;
      if (lastc && perr[ip]) begin if (xr == 2) n_both++; xr = 3; end
      if (xr >= 0) begin
        in_drop = 1; xd = 1; xq = q; n_drop[xr]++;
        m_free += in_cells; m_qc[q] -= in_cells;
        if (in_cells > 0) n_splice++;
      end else begin
        in_cells++; m_free--; m_qc[q]++;
        if (dut.list_cnt != 0) n_list++; else n_fresh++;
        if (m_free == 0) n_free0++;
        if (lastc) begin
          m_fifo[q * QD + (m_rp[q] + m_np[q]) % QD] = 16'(ip);
          if (m_np[q] == 0) begin ring[(ring_r + ring_n) % QUEUES] = q; ring_n++; if (ring_n == QUEUES) n_ringfull++; end
          m_np[q]++; tot_acc++;
        end
      end
    end
    ic++;
    if (lastc) begin ip++; ic = 0; end
  endtask

  task automatic model_step;
    int q, p, cr;
    n_step++;
    if (ring_n == 0) fail("scheduler step without an active queue");
    else begin
      q = ring[ring_r]; p = m_fifo[q * QD + m_rp[q]]; cr = m_def[q] + (visit ? qua_s : 0);
      if (int'(plen[p]) <= cr) begin
        outp[out_n % MAXP] = 16'(p); out_n++;
        m_rp[q] = (m_rp[q] + 1) % QD; m_np[q]--;
        if (!visit) n_stay++;
        if (m_np[q] == 0) begin m_def[q] = 0; ring_r = (ring_r + 1) % QUEUES; ring_n--; visit = 1; n_leave++; end
        else begin m_def[q] = cr - int'(plen[p]); visit = 0; end
      end else begin
        m_def[q] = cr; n_miss++;
        ring[(ring_r + ring_n) % QUEUES] = q; ring_r = (ring_r + 1) % QUEUES; visit = 1;
      end
    end
  endtask

  task automatic model_departure;
    int p;
    if (ep >= out_n) fail("cell leaves without a picked packet");
    else begin
      p = outp[ep]; m_free++; m_qc[pque[p]]--; ec++;
      if (64 * ec >= int'(plen[p])) begin ep++; ec = 0; end
    end
  endtask

  task automatic check_output;
    int p, n;
    logic [127:0] mask;
    beats++;
    if (xp >= out_n) fail("beat without a picked packet");
    else begin
      p = outp[xp]; n = int'(plen[p]) - 16 * xb;
      mask = (n >= 16) ? '1 : (128'd1 << (8 * n)) - 128'd1;
      if (m_queue !== pque[p]) fail("queue");
      if (m_last !== (n <= 16)) fail("last");
      if (m_mod !== ((n >= 16) ? 4'd15 : 4'(n - 1))) fail("mod");
      if (((m_data ^ word(p, xb)) & mask) !== 128'd0) fail("data");
      if (n < 16) n_part++;
      xb++;
      if (n <= 16) begin xp++; xb = 0; tot_out++; if (int'(plen[p]) > maxlen_out) maxlen_out = plen[p]; end
    end
  endtask

  always @(posedge clk) if (go && !done) begin
    cyc <= cyc + 1;
    if (rst) clear_model;
    else begin
      // results of the transactions before
      if (drop_valid !== xd) fail("drop pulse");
      if (xd && (drop_queue !== QW'(xq) || drop_reason !== 2'(xr))) fail("drop queue or reason");
      if (int'(free_cells) != m_free) fail("free cell count");
      xd = 0;
      if (hv) begin
        hold_chk++;
        if (!m_valid || held !== {m_data, m_queue, m_last, m_mod}) fail("output changed while waiting");
      end
      hv   <= m_valid && !m_ready;
      held <= {m_data, m_queue, m_last, m_mod};
      if (m_valid !== 1'b0 && m_valid !== 1'b1) fail("m_valid unknown");
      if (m_valid && m_ready) check_output;
      // transactions of this clock
      if (dut.in_pop) model_arrival;
      if (dut.e_free) model_departure;
      if (dut.s_go) model_step;
      // parameters as read at this edge, before a write takes effect
      if (dut.ph == 2'd0) begin lim_s = m_lim[pque[ip]]; alp_s = m_alp[pque[ip]]; end
      if (dut.ph == 2'd2) qua_s = m_qua[ring[ring_r]];
      if (cfg_valid && cfg_ready) begin
        m_lim[cfg_queue] = cfg_limit; m_alp[cfg_queue] = cfg_alpha; m_qua[cfg_queue] = cfg_quantum;
      end
      // drive
      if (s_valid && s_ready) begin
        gb++;
        if (s_last) begin gp++; gb = 0; npk++; end
      end
      if (!s_valid || s_ready) begin
        if (gp < target && gb == 0) begin
          plen[gp] = 16'(newlen(lenmode)); pque[gp] = QW'(qlo + (rr ? gp % nq : $urandom_range(nq - 1))); perr[gp] = (lenmode == 5) ? 1'(gp >> 1) : (($urandom_range(24) == 0) && lenmode != 1);
        end
        if (gp < target && pct() < pv) begin
          s_valid <= 1; s_data <= word(gp, gb); s_last <= (16 * (gb + 1) >= int'(plen[gp]));
          s_queue <= (gb == 0) ? pque[gp] : QW'($urandom);
          s_mod   <= (16 * (gb + 1) >= int'(plen[gp])) ? 4'(plen[gp] - 1) : 4'($urandom);
          s_err   <= (16 * (gb + 1) >= int'(plen[gp])) ? perr[gp] : 1'($urandom);
        end else s_valid <= 0;
      end
      m_ready  <= pct() < pr;
      sched_en <= !hold && ((psch == 0) || (($urandom_range(199) < 3) ? !sched_en : sched_en));
      if (cfg_valid && !cfg_ready) n_cfgwait++;
      else cfg_valid <= 0;
      if (cfg_valid && !cfg_ready) begin end    // stays until taken
      else if (all_def) begin
        cfg_valid <= 1; cfg_queue <= QW'(def_i); cfg_limit <= (CW+1)'(def_lim); cfg_alpha <= 3'(def_alpha); cfg_quantum <= 14'(def_quan);
        def_i++;
        if (def_i == QUEUES) begin all_def = 0; def_i = 0; end
      end else if ($urandom_range(999) < pcfg) begin
        cfg_valid <= 1; cfg_queue <= QW'($urandom);
        cfg_limit <= ($urandom_range(2) == 0) ? (CW+1)'($urandom_range(CELLS)) : (CW+1)'(CELLS);
        cfg_alpha <= 3'($urandom);
        cfg_quantum <= ($urandom_range(9) == 0) ? 14'd0 : ($urandom_range(3) == 0) ? 14'($urandom_range(16383)) : 14'($urandom_range(40, 2000));
      end
    end
  end

  task automatic restart(input int clocks);
    int t;
    @(negedge clk) rst = 1;
    target = 0; hold = 0; all_def = 0; def_i = 0; pcfg = 0; psch = 0;
    repeat (clocks) @(negedge clk);
    rst = 0; n_rst++;
    if (m_valid !== 0 || s_ready !== 0 || cfg_ready !== 0 || drop_valid !== 0) fail("outputs after reset");
    t = 1;
    while (!cfg_ready && t < 2 * QUEUES) begin @(negedge clk); t++; end
    if (t != QUEUES + 1) fail("clearing time");
    early = 0;
  endtask

  task automatic set_all(input int l, input int a, input int q);
    @(negedge clk); def_lim = l; def_alpha = a; def_quan = q; all_def = 1;
    while (all_def) @(negedge clk);
    repeat (2) @(negedge clk);
  endtask

  task automatic send(input int n);             // n more packets into the design
    int t;
    target = gp + n; t = 0;
    while (ip < target && errors == 0) begin
      @(negedge clk); t++;
      if (t > 2000000) fail("input stalled");
    end
  endtask

  task automatic drain;
    int t;
    t = 0;
    while ((xp < out_n || ring_n > 0) && errors == 0) begin
      @(negedge clk); t++;
      if (t > 3000000) fail("packets left");
    end
    repeat (12) @(negedge clk);
    if (errors == 0 && (m_free != CELLS || dut.list_cnt != dut.fresh_cnt || m_valid)) fail("not empty after draining");
  endtask

  task automatic phase(input string name);
    $display("%0d cells, %s: %0d clocks, %0d packets in, %0d accepted, %0d out", CELLS, name, cyc, npk, tot_acc, tot_out);
  endtask

  int t0, x0;
  initial begin
    wait (go);
    restart(BIG ? 2 : 1);
    if (!BIG) begin
      // free running with changing parameters, four mixes of load
      for (int k = 0; k < 40 && errors == 0; k++) begin
        pv = (k & 1) ? 100 : 60; pr = (k & 2) ? 100 : (k & 4) ? 30 : 75; lenmode = (k % 5 == 4) ? 4 : (k % 5 == 3) ? 2 : 0;
        pcfg = (k & 8) ? 20 : 3; psch = (k >> 1) & 1; nq = (k % 7 == 0) ? 2 : QUEUES;
        send(700);
        pcfg = 0; psch = 0; pr = 100;
        set_all(CELLS, 4, 300);
        drain;
        if (k % 10 == 9) restart(1);
      end
      phase("random");
      // scheduler stopped: fill, then the exact deficit round-robin order of a standing backlog
      for (int k = 0; k < 150 && errors == 0; k++) begin
        pv = 100; pr = 100; nq = QUEUES; lenmode = (k & 1) ? 0 : 4; hold = 1;
        set_all((k % 3 == 2) ? $urandom_range(1, 20) : CELLS, (k % 3 == 1) ? $urandom_range(7) : 7, $urandom_range(20, 700));
        x0 = out_n;
        send((k & 1) ? 40 : 90);
        if (out_n != x0) fail("packet picked while sched_en is low");
        hold = 0; drain;
      end
      phase("backlog");
      // one-clock resets at any point of a busy design
      for (int k = 0; k < 300 && errors == 0; k++) begin
        pv = 100; pr = (k & 1) ? 100 : 50; lenmode = (k & 2) ? 0 : 4; nq = QUEUES; pcfg = 10;
        if (k % 4 == 0) set_all(CELLS / 4, 1, 200);   // values a reset has to replace
        target = gp + 1000;
        repeat ((k < 60) ? 1 + k : $urandom_range(20, 700)) @(negedge clk);
        early = (k % 8 < 4);
        restart(1);
        if (k % 4 == 0) begin pcfg = 0; pr = 100; send(60); drain; end
      end
      phase("reset");
      // full rate: 64-byte packets, one beat per clock in and out
      pv = 100; pr = 100; lenmode = 1; nq = QUEUES; restart(1); set_all(CELLS, 7, 1518);
      send(100); t0 = cyc; x0 = xp; send(2000);
      if (errors == 0 && (cyc - t0 > 8004 || xp - x0 < 1980)) begin fail("rate"); $display("  %0d clocks, %0d packets out", cyc - t0, xp - x0); end
      drain; phase("rate");
      if (n_drop[0] < 200 || n_drop[1] < 1000 || n_drop[3] < 200 || n_splice < 1000 || n_ringfull < 50 || n_miss < 1000 || n_stay < 1000 ||
          n_free0 < 100 || n_fresh < 100 || n_part < 1000 || n_cfgwait < 500) fail("coverage");
    end else begin
      // Fill the memory with the scheduler stopped. First one cell per queue, which fills the ring. Then more than the
      // memory holds into all but eight queues, until their thresholds stop them close to the end; last the eight queues
      // that hold one cell each, whose thresholds let them take what is left. The remaining packets find no free cell.
      hold = 1; set_all(CELLS, 7, 1518);
      rr = 1; lenmode = 1; send(QUEUES);
      if (errors == 0 && ring_n != QUEUES) fail("ring not full");
      rr = 0; lenmode = 2; qlo = 8; nq = QUEUES - 8; send(1300);
      rr = 1; lenmode = 1; qlo = 0; nq = 8; send(100);
      rr = 0; nq = QUEUES; phase("filled");
      if (errors == 0 && (n_free0 == 0 || ring_n != QUEUES)) fail("memory or ring not full");
      hold = 0; drain; phase("drained");
      // longest packets, with limits at both ends
      lenmode = 3; pv = 100; pr = 100; send(60); drain;
      lenmode = 5; send(16); drain; phase("long");
      if (n_both < 4) fail("coverage of too long with s_err");
      // free running at both kinds of length
      for (int k = 0; k < 4 && errors == 0; k++) begin
        lenmode = (k & 1) ? 4 : 2; pr = (k & 2) ? 100 : 60; pcfg = 5; send((k & 1) ? 6000 : 1200);
        pcfg = 0; pr = 100; set_all(CELLS, 4, 1518); drain;
      end
      phase("random");
      restart(1); lenmode = 0; send(300); drain;
      if (n_drop[0] < 10 || n_drop[2] < 4 || n_drop[3] < 20 || maxlen_out != 16383) fail("coverage");
    end
    $display("%0d cells: %0d packets in, %0d out, %0d beats; drops: no cell %0d, limit %0d, long %0d, error %0d; partial packets returned %0d; cells new %0d, reused %0d",
             CELLS, npk, tot_out, beats, n_drop[0], n_drop[1], n_drop[2], n_drop[3], n_splice, n_fresh, n_list);
    $display("  scheduler steps %0d: sent without new quantum %0d, moved on %0d, queue emptied %0d; ring full %0d, memory full %0d; longest %0d; hold checks %0d; resets %0d; parameter writes waited %0d clocks",
             n_step, n_stay, n_miss, n_leave, n_ringfull, n_free0, maxlen_out, hold_chk, n_rst, n_cfgwait);
    done = 1;
  end
endmodule

module tb_packet_buffer;
  logic clk = 0;
  always #5 clk = ~clk;
  logic d0, d1;
  int   e0, e1;
  pb_test #(.CELLS(64), .QUEUES(8), .BIG(0)) small_i (.clk(clk), .go(1'b1), .done(d0), .errors(e0));
  pb_test #(.CELLS(8192), .QUEUES(128), .BIG(1)) full_i (.clk(clk && d0), .go(d0), .done(d1), .errors(e1));
  initial begin
    wait (d0 && (d1 || e0 != 0));
    if (e0 + e1 == 0) $display("PASS"); else $display("FAIL %0d errors", e0 + e1);
    $finish;
  end
  initial begin
    #200_000_000;
    $display("FAIL timeout"); $finish;
  end
endmodule
