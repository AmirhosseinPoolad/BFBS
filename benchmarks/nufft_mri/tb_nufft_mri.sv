// Test bench of nufft_mri: frames and expected pixels from gen_vectors.py, four sizes one after the other.
`timescale 1ns/1ps
module tb_nufft_mri;
  logic [3:0] go = '0, done;
  int errs [4], checks [4];
`ifndef ONLY
 `define ONLY 4'b1111
`endif
  localparam logic [3:0] ONLY = `ONLY;
  if (ONLY[0]) begin : g_a
    tb_run #(.TAG("a"), .LOGG(4), .COILS(4), .FULL(1), .STEP(7)) a (.go(go[0]), .done(done[0]), .errs(errs[0]), .checks(checks[0]));
  end else assign done[0] = 1'b1;
  if (ONLY[1]) begin : g_b
    tb_run #(.TAG("b"), .LOGG(4), .COILS(1), .FULL(1)) b (.go(go[1]), .done(done[1]), .errs(errs[1]), .checks(checks[1]));
  end else assign done[1] = 1'b1;
  if (ONLY[2]) begin : g_c
    tb_run #(.TAG("c"), .LOGG(6), .COILS(3), .FULL(1)) c (.go(go[2]), .done(done[2]), .errs(errs[2]), .checks(checks[2]));
  end else assign done[2] = 1'b1;
  if (ONLY[3]) begin : g_d
    tb_run #(.TAG("d"), .LOGG(8), .COILS(4), .FULL(0)) d (.go(go[3]), .done(done[3]), .errs(errs[3]), .checks(checks[3]));
  end else assign done[3] = 1'b1;

  int te, tc;
  initial begin
    te = 0;
    tc = 0;
    for (int i = 0; i < 4; i++) if (ONLY[i]) begin
      go[i] = 1'b1;
      wait (done[i]);
      te += errs[i];
      tc += checks[i];
    end
    if (te == 0 && tc > 0) $display("PASS %0d checks", tc);
    else $display("FAIL %0d errors in %0d checks", te, tc);
    $finish;
  end
endmodule

module tb_run #(parameter TAG = "a", parameter int LOGG = 4, COILS = 4, FULL = 1, STEP = 1) (
  input logic go, output logic done, output int errs, output int checks
);
  localparam int G = 1 << LOGG, NP = G * G / 4;
  localparam int LX = LOGG + 10;
  localparam int DW = 32 * COILS;
  localparam int W = DW + 17 + 2 * LX;
  localparam int CYCLE = LOGG * (G * G / 16 + 22) + NP + G * G / 16 + 1;   // period of a grid, from the header

  logic clk = 0, rst = 0;
  initial begin
    wait (go);
    while (!done) #5 clk = !clk;
  end

  // ------------------------------------------------------------------------------------------------------------------------- vectors
  logic [W-1:0]  s [];
  logic [31:0]   e [];
  int            first [];                         // first sample of each frame
  int            ns, nf;
  logic [W-1:0]  smem [0:80000];
  logic [31:0]   emem [0:70000];

  // ----------------------------------------------------------------------------------------------------------------------------- dut
  logic                      in_valid = 0, in_ready, in_last, out_valid, out_ready = 0, out_last, out_sat;
  logic signed [LX-1:0]      in_kx, in_ky;
  logic [15:0]               in_dcf;
  logic [DW-1:0]             in_data;
  logic signed [5:0]         out_exp;
  logic [23:0]               out_mag;
  nufft_mri #(.LOGG(LOGG), .COILS(COILS)) dut (.*);

  task automatic fail(input string m);
    errs++;
    if (errs <= 12) $display("ERROR %s t=%0t: %s", TAG, $time, m);
    if (errs == 200) begin
      $display("FAIL %s stopped at 200 errors", TAG);
      $finish;
    end
  endtask
  task automatic same(input string m, input int got, input int want);
    checks++;
    if (got !== want) fail($sformatf("%s: got %0d expected %0d", m, got, want));
  endtask

  // --------------------------------------------------------------------- driver: frames fq[qr..lim-1], checker: the same list in eq
  int  fq [0:65535];
  int  qr = 0, lim = 0, restart = 0, er = 0, idx = 0;
  int  pos = 0, now = 0;
  int  gap_pct = 0, stall_pct = 0;
  logic open = 1;                                  // out_ready may be high
  int  t_last = 0, t_first = 0, t_end = 0, t_prev = 0, pixels = 0;
  int  t_rise = 0, t_fall = 0;
  logic ready_q = 0, hold = 0;
  logic [32:0] held;

  always @(posedge clk) begin
    now <= now + 1;
    ready_q <= in_ready;
    if (in_ready && !ready_q) t_rise <= now;
    if (!in_ready && ready_q) t_fall <= now;
    if (in_valid && in_ready && in_last) t_last <= now;
    if (in_ready === 1'bx || out_valid === 1'bx) if (now > 3) fail("unknown handshake");
    // driver
    if (rst) begin
      qr       <= restart;
      pos      <= first[fq[restart]];
      in_valid <= 1'b0;
    end else if (!in_valid || in_ready) begin
      if (qr < lim && int'($urandom_range(99)) >= gap_pct) begin
        logic [W-1:0] v;
        v = s[pos];
        in_valid <= 1'b1;
        {in_last, in_kx, in_ky, in_dcf, in_data} <= v;
        if (v[W-1]) begin
          qr  <= qr + 1;
          pos <= first[fq[qr+1]];
        end else pos <= pos + 1;
      end else begin
        in_valid <= 1'b0;
        in_last  <= 1'bx;                          // nothing may depend on the inputs of an idle clock
        in_kx    <= 'x;
        in_ky    <= 'x;
        in_dcf   <= 'x;
        in_data  <= 'x;
      end
    end
    // checker
    out_ready <= open && int'($urandom_range(99)) >= stall_pct;
    hold <= out_valid && !out_ready && !rst;
    held <= {out_valid, out_last, out_sat, out_exp, out_mag};
    if (hold) begin
      checks++;
      if ({out_valid, out_last, out_sat, out_exp, out_mag} !== held) fail("output changed while it waited");
    end
    if (rst) begin
      er  <= restart;
      idx <= 0;
    end else if (out_valid && out_ready) begin
      checks++;
      pixels <= pixels + 1;
      if (er >= lim) fail("pixel without a frame");
      else if ({out_last, out_sat, out_exp, out_mag} !== e[fq[er]*NP+idx])
        fail($sformatf("frame %0d pixel %0d: got %h expected %h", fq[er], idx, {out_last, out_sat, out_exp, out_mag}, e[fq[er]*NP+idx]));
      if (idx == 0) t_first <= now;
      if (idx == NP - 1) begin
        idx    <= 0;
        er     <= er + 1;
        t_end  <= now;
        t_prev <= t_end;
      end else idx <= idx + 1;
    end
  end

  int qn = 0;                                      // frames entered in the list
  task automatic put(input int f);
    fq[qn] = f;
    fq[qn+1] = 0;
    qn++;
  endtask
  task automatic start();                          // let the driver see the list; a frame number at qr has just been written
    pos = first[fq[qr]];
    lim = qn;
  endtask
  task automatic drain(input string m);
    int t, limit;
    t = 0;
    limit = 8 * CYCLE * (lim - er + 1) + 20000;    // set once: er moves while the frames come out
    while (er < lim && t < limit) begin
      @(negedge clk);
      t++;
    end
    same({m, ", frames left"}, lim - er, 0);
    repeat (90) @(negedge clk);                    // nothing may follow
    same({m, ", output idle"}, int'(out_valid), 0);
  endtask
  task automatic note(input string m);
    $display("%s: %s, %0d pixels, %0d checks, %0d errors, clock %0d", TAG, m, pixels, checks, errs, now);
    $fflush;
  endtask
  task automatic reset_clock();                    // one clock, whatever is at the ports; the list goes on at restart
    @(negedge clk) rst = 1;
    @(negedge clk) rst = 0;
  endtask

  int base;
  logic [W-1:0] line;
  initial begin
    done = 0;
    errs = 0;
    checks = 0;
    wait (go);
    $readmemh({"in_", TAG, ".hex"}, smem);
    $readmemh({"out_", TAG, ".hex"}, emem);
    ns = smem[0];
    nf = smem[1];
    if ($isunknown(smem[0]) || $isunknown(smem[1]) || ns <= 0 || nf <= 0) begin
      fail("no vectors");
      ns = 1;
      nf = 1;
    end
    s = new [ns];
    e = new [nf * NP];
    first = new [nf + 1];
    first[0] = 0;
    base = 0;
    for (int i = 0; i < ns; i++) begin
      line = smem[i+2];
      s[i] = line;
      if ($isunknown(line)) begin
        fail("vector file cut short or damaged");
        i = ns;
      end else if (line[W-1]) begin
        base++;
        if (base <= nf) first[base] = i + 1;
      end
    end
    same("frames in the file", base, nf);
    same("samples after the end", int'($isunknown(smem[ns+2])), 1);
    for (int i = 0; i < nf * NP; i++) begin
      e[i] = emem[i];
      if ($isunknown(e[i])) begin
        fail("pixel file cut short or damaged");
        i = nf * NP;
      end
    end
    same("pixels after the end", int'($isunknown(emem[nf*NP])), 1);
    if (errs == 0) begin
      put(0);
      restart = 0;
      reset_clock();
      base = now;
      if (FULL) full();
      else begin
        first_frame();
        default_size();
      end
    end
    note("end");
    done = 1;
  end

  // frame 0 alone: the clocks of the header
  task automatic first_frame();
    qn = 0;
    put(0);
    start();
    @(posedge in_ready);
    @(negedge clk);
    @(negedge clk);
    same("clocks from reset to in_ready", t_rise - base, G * G / 16 + 2);
    drain("first frame");
    same("clocks from the last sample to the first pixel", t_first - t_last, LOGG * (G * G / 16 + 22) + 50);
    same("clocks from the first to the last pixel", t_end - t_first, NP - 1);
    same("in_ready low after the last sample", t_rise - t_last - 1, 14);
  endtask

  task automatic default_size();
    // the grid that gets frame 2 (the first one again) is filled with a constant
    put(1);
    start();
    drain("second frame");
    repeat (G * G / 16 + 20) @(negedge clk);
    preset(8000000);
    put(2);
    put(0);
    start();
    drain("default size, back to back");
  endtask

  event ev_preset;
  logic signed [23:0] pval;
  task automatic preset(input int v);
    pval = 24'(v);
    -> ev_preset;
    #1;
  endtask
  if (!FULL) begin : g_preset
    for (genvar c = 0; c < COILS; c++) begin : g_c
      for (genvar b = 0; b < 16; b++) begin : g_b
        always @(ev_preset) for (int i = 0; i < G * G / 16; i++) dut.g_coil[c].g_bank[b].u_bank.u_ram0.mem[i] = {pval, pval};
      end
    end
  end

  task automatic full();
    int d, a, n, again, shut, top;
    first_frame();
    // all frames without a pause
    for (int f = 0; f < nf; f++) put(f);
    start();
    drain("all frames");
    note("all frames");
    // gaps at the input, stalls at the output
    for (int k = 0; k < 3; k++) begin
      gap_pct = k == 0 ? 30 : k == 1 ? 60 : 0;
      stall_pct = k == 0 ? 0 : k == 1 ? 40 : 75;
      for (int f = 0; f < nf; f++) put(int'($urandom_range(nf - 1)));
      start();
      drain("gaps and stalls");
    end
    gap_pct = 0;
    stall_pct = 0;
    // period of the machine with frames of one or few samples: both grids always full
    if (LOGG == 4) begin
      for (int i = 0; i < 6; i++) put(i % 3);
      start();
      drain("short frames");
      same("clocks per frame", t_end - t_prev, CYCLE);
    end
    // output closed until everything is full, then opened
    for (int k = 0; k < 4; k++) begin
      open = 0;
      for (int i = 0; i < 4; i++) put(nf - 1 - i);
      start();
      repeat (4 * CYCLE + 4 * (first[nf] - first[nf-4])) @(negedge clk);
      same("input waits while the output is closed", int'(in_ready), 0);
      same("a pixel waits", int'(out_valid), 1);
      stall_pct = 25 * k;
      open = 1;
      drain("output closed and opened");
      stall_pct = 0;
    end
    // one-clock resets at every offset of three frames, followed at once by two checked frames, one for each grid
    note("frames done, resets");
    // then a second reset 0, 1, 2, ... clocks after the first, up to some clocks after the clearing that the first one starts;
    // at the end resets while the output is closed and everything is full
    top = 0;                                       // the frame after the last one with saturation
    for (int f = 0; f < nf; f++) if ((e[f*NP] & 32'h4000_0000) != 0) top = f + 1;
    n = LOGG == 4 ? 3 * CYCLE / STEP : 10;
    again = LOGG == 4 ? G * G / 16 + 6 : 0;
    shut = LOGG == 4 ? 8 : 2;
    for (int i = 0; i < n + again + shut; i++) begin
      open = i < n + again;
      d = !open ? 5 * CYCLE + i : i >= n ? CYCLE + 5 * (i - n) : LOGG == 4 ? i * STEP : int'($urandom_range(3 * CYCLE));
      if (qn > 60000) begin                        // start the list again
        qn = 0;
        qr = 0;
        er = 0;
        lim = 0;
      end
      if (LOGG == 4) begin
        put(top);                                  // mostly full scale and saturation, so that everything is far from its reset value
        put(top - (i % 7));
        put(i % 2 ? 27 : 29);
      end else begin
        put(4);
        put(2);
        put(4);
      end
      a = qn;
      put(LOGG == 4 ? i % 6 : 4);
      put(LOGG == 4 ? 11 + i % 15 : 3);
      restart = a;
      pos = first[fq[qr]];
      lim = a;
      repeat (d) @(negedge clk);
      if (!open) begin
        same("reset with the output closed, input waits", int'(in_ready), 0);
        same("reset with the output closed, a pixel waits", int'(out_valid), 1);
      end
      rst = 1;
      lim = qn;
      @(negedge clk);
      rst = 0;
      if (i >= n && open) begin
        repeat (i - n) @(negedge clk);
        rst = 1;
        @(negedge clk);
        rst = 0;
      end
      base = now;
      same("in_ready after a reset", int'(in_ready), 0);
      same("out_valid after a reset", int'(out_valid), 0);
      while (!in_ready && now < base + G * G + 100) @(negedge clk);
      @(negedge clk);
      @(negedge clk);
      same("clocks from a reset to in_ready", t_rise - base, G * G / 16 + 2);
      if (!open && i % 2) repeat (2 * CYCLE) @(negedge clk);     // the new frames meet the closed output as well
      open = 1;
      drain("after a reset");
    end
  endtask

  initial begin
    wait (go);
    #(1s) fail("timeout");
    $display("FAIL timeout");
    $finish;
  end
endmodule
