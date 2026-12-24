// Self-checking bench for iir_eq.
//
// Every output sample (value, clip flag, channel number) is compared with an exact integer model
// written as the direct-form difference equation of each band,
//   w[n] = b0 x[n] + (b1 x[n-1] - a1 y[n-1] + 2 e[n-1]) + (b2 x[n-2] - a2 y[n-2] - e[n-2])
//   y[n] = floor(w[n] / 2^23), saturated;  e[n] = w[n] mod 2^23
// where the bracketed terms use the coefficients in force at their own sample. Two checks do not
// depend on that model: the output against a double-precision filter, and the measured
// gain of peaking bands at their centre frequency.
//
// Five sizes run one after the other. Prints PASS or FAIL.
`timescale 1ns/1ps

module tb_iir_eq;
  logic clk = 0;
  always #5 clk = ~clk;
  wire f0, f1, f2, f3, f4;
  int  e0, e1, e2, e3, e4;
  eq_bench #(.NCH(2),  .NBAND(1),  .NRUN(400), .SWEEP(1), .REALS(0)) b0 (.ck(clk), .go(1'b1), .fin(f0), .errors(e0));
  eq_bench #(.NCH(2),  .NBAND(5),  .NRUN(400), .SWEEP(0), .REALS(0)) b4 (.ck(clk), .go(f0),   .fin(f4), .errors(e4));
  eq_bench #(.NCH(8),  .NBAND(4),  .NRUN(400), .SWEEP(1), .REALS(1)) b1 (.ck(clk), .go(f4),   .fin(f1), .errors(e1));
  eq_bench #(.NCH(16), .NBAND(3),  .NRUN(400), .SWEEP(1), .REALS(0)) b2 (.ck(clk), .go(f1),   .fin(f2), .errors(e2));
  eq_bench #(.NCH(64), .NBAND(16), .NRUN(150), .SWEEP(0), .REALS(1)) b3 (.ck(clk), .go(f2),   .fin(f3), .errors(e3));
  initial begin
    wait (f3 || e0 + e1 + e2 + e3 + e4 >= 20);      // no point in going on after 20 errors
    if (e0 + e1 + e2 + e3 + e4 == 0) $display("PASS");
    else $display("FAIL: %0d errors", e0 + e1 + e2 + e3 + e4);
    $finish;
  end
endmodule

module eq_bench #(
  parameter int NCH = 8, NBAND = 4, NRUN = 100, SWEEP = 0, REALS = 0
) (
  input  logic ck, go,
  output logic fin,
  output int   errors
);
  localparam int CW   = $clog2(NCH);
  localparam int BW   = NBAND > 1 ? $clog2(NBAND) : 1;
  localparam int NB   = NCH * NBAND;
  localparam int PASS = NCH > 8 ? NCH : 8;
  localparam int INIT = 1 << (CW + BW);
  localparam longint ONE = 64'sd1 << 23;
  localparam longint TOP = 64'sd1 << 26;
  wire clk = ck && go && !fin;

  logic          rst, cfg_valid, cfg_ready, in_valid, in_ready, out_valid, out_ready, out_clip;
  logic [2:0]    cfg_sel;
  logic [CW-1:0] cfg_ch, out_ch;
  logic [BW-1:0] cfg_band;
  logic [26:0]   cfg_data;
  logic [23:0]   in_data, out_data;
  iir_eq #(.NCH(NCH), .NBAND(NBAND)) dut (.*);

  // ---- integer model ----
  longint cb0 [NB], cb1 [NB], cb2 [NB], ca1 [NB], ca2 [NB];       // in force
  longint x1 [NB], x2 [NB], y1 [NB], y2 [NB], er1 [NB], er2 [NB];
  longint pb1 [NB], pa1 [NB], pb2 [NB], pa2 [NB], qb2 [NB], qa2 [NB];  // of samples n-1 (p), n-2 (q)
  longint hi_s1, lo_s1, hi_w, lo_w;
  int     n_clip_band, n_clip_out, n_edge [8];
  int     frame [NCH];
  logic [CW+24:0] exp_q [$];                   // channel, clip, data
  int     frames, checks;

  // ---- double-precision model ----
  real    r1 [NB], r2 [NB];
  logic   use_real;
  real    real_q [$];
  real    worst, max_bound;

  task automatic model_reset();
    for (int i = 0; i < NB; i++) begin
      cb0[i] = ONE; cb1[i] = 0; cb2[i] = 0; ca1[i] = 0; ca2[i] = 0;
      x1[i] = 0; x2[i] = 0; y1[i] = 0; y2[i] = 0; er1[i] = 0; er2[i] = 0;
      pb1[i] = 0; pa1[i] = 0; pb2[i] = 0; pa2[i] = 0; qb2[i] = 0; qa2[i] = 0;
      r1[i] = 0; r2[i] = 0;
    end
  endtask

  // Runs frame[] through both models and queues what must come out
  task automatic model_frame();
    longint x, y, w, s;
    real    xr, yr, k;
    int     i;
    logic   clip;
    k = 1.0 / 8388608.0;
    for (int c = 0; c < NCH; c++) begin
      x = 2 * longint'(frame[c]);
      xr = 1.0 * frame[c];
      clip = 0;
      for (int b = 0; b < NBAND; b++) begin
        i = b*NCH + c;
        s = pb1[i]*x1[i] - pa1[i]*y1[i] + 2*er1[i] + qb2[i]*x2[i] - qa2[i]*y2[i] - er2[i];
        w = cb0[i]*x + s;
        if (s > hi_s1) hi_s1 = s;
        if (s < lo_s1) lo_s1 = s;
        if (w > hi_w) hi_w = w;
        if (w < lo_w) lo_w = w;
        y = w >>> 23;
        x2[i] = x1[i];   x1[i] = x;
        er2[i] = er1[i]; er1[i] = w - (y <<< 23);
        if (y == TOP)     n_edge[0]++;          // the first values beyond the limits and the last within
        if (y == TOP - 1) n_edge[1]++;
        if (y == -TOP)    n_edge[2]++;
        if (y == -TOP-1)  n_edge[3]++;
        if (y > TOP - 1) begin y = TOP - 1; clip = 1; n_clip_band++; end
        if (y < -TOP)    begin y = -TOP;    clip = 1; n_clip_band++; end
        y2[i] = y1[i];   y1[i] = y;
        qb2[i] = pb2[i]; qa2[i] = pa2[i];
        pb1[i] = cb1[i]; pa1[i] = ca1[i]; pb2[i] = cb2[i]; pa2[i] = ca2[i];
        x = y;
        if (use_real) begin
          yr = k*cb0[i]*xr + r1[i];
          r1[i] = k*cb1[i]*xr - k*ca1[i]*yr + r2[i];
          r2[i] = k*cb2[i]*xr - k*ca2[i]*yr;
          xr = yr;
        end
      end
      y = (x + 1) >>> 1;
      if (y == 8388608)  n_edge[4]++;
      if (y == 8388607)  n_edge[5]++;
      if (y == -8388608) n_edge[6]++;
      if (y == -8388609) n_edge[7]++;
      if (y > 8388607)  begin y = 8388607;  clip = 1; n_clip_out++; end
      if (y < -8388608) begin y = -8388608; clip = 1; n_clip_out++; end
      exp_q.push_back({CW'(c), clip, y[23:0]});
      if (use_real) real_q.push_back(xr);
    end
    frames++;
  endtask

  // ---- output side ----
  int             out_mode;                    // 0 ready, 1 random, 2 mostly stalled, 3 never
  logic [CW+24:0] got, held, want;
  logic           stalled, live;
  longint         cyc, t_first, t_last;
  int             n_out;
  real            d, re [NCH], im [NCH], omega [NCH];
  logic           measure;
  int             m_n;
  assign got = {out_ch, out_clip, out_data};
  always @(posedge clk) begin
    cyc <= cyc + 1;
    if (rst) begin
      live <= 1'b1;
      stalled <= 1'b0;
    end else if (live) begin
      if (out_valid === 1'bx || in_ready === 1'bx || cfg_ready === 1'bx) begin
        errors++; $display("%0dx%0d: unknown handshake", NCH, NBAND);
      end
      if (stalled && (!out_valid || got !== held)) begin
        errors++; $display("%0dx%0d: output changed while stalled", NCH, NBAND);
      end
      if (out_valid && out_ready) begin
        n_out++;
        if (n_out == 1) t_first = cyc;
        if (out_ch == 0) t_last = cyc;
        checks++;
        if (exp_q.size() == 0) begin
          errors++; $display("%0dx%0d: sample without a frame", NCH, NBAND);
        end else begin
          want = exp_q.pop_front();
          if (got !== want) begin
            errors++;
            if (errors < 20) $display("%0dx%0d: ch %0d clip %b %h, expected %0d %b %h, sample %0d", NCH, NBAND,
              out_ch, out_clip, out_data, want[CW+24:25], want[24], want[23:0], checks);
          end
          if (use_real) begin
            d = 1.0*$signed(out_data) - real_q.pop_front();
            if (d < 0) d = -d;
            if (d > worst) worst = d;
            if (d > bound[out_ch]) begin
              errors++;
              if (errors < 20) $display("%0dx%0d: ch %0d is %0.2f LSB off the real filter, limit %0.2f", NCH, NBAND, out_ch, d, bound[out_ch]);
            end
          end
          if (measure) begin
            re[out_ch] = re[out_ch] + 1.0*$signed(out_data)*$cos(omega[out_ch]*m_n);
            im[out_ch] = im[out_ch] + 1.0*$signed(out_data)*$sin(omega[out_ch]*m_n);
            if (out_ch == '1) m_n = m_n + 1;
          end
        end
      end
      stalled <= out_valid && !out_ready;
      held    <= got;
    end
    case (out_mode)
      0:       out_ready <= 1'b1;
      1:       out_ready <= $urandom_range(0, 1);
      2:       out_ready <= $urandom_range(0, 7) == 0;
      default: out_ready <= 1'b0;
    endcase
  end

  // ---- input side ----
  logic stop;                                  // a reset hit the driver
  int   gap, w;
  int   n_cfg_wait, n_in_wait, n_same, n_kept;
  localparam int LIMIT = 40 * (NBAND + 2) * PASS + 1000;

  task automatic tick();
    @(posedge clk); #1;
    if (rst) stop = 1;
  endtask

  task automatic stuck(input int what);
    errors += 20;                              // ends the simulation
    $display("%0dx%0d: stuck waiting (%0d)", NCH, NBAND, what);
    stop = 1;
  endtask

  task automatic sample(input int v);
    while (!stop && $urandom_range(0, 99) < gap) tick();
    if (!stop) begin
      in_valid = 1; in_data = 24'(v);
      w = 0;
      @(negedge clk);
      while (!in_ready && !stop) begin
        w++; n_in_wait++;
        if (w > LIMIT) stuck(1);
        if (rst) stop = 1; else @(negedge clk);
      end
      tick();
      in_valid = 0; in_data = 24'($urandom);
    end
  endtask

  task automatic cfg(input int sel, input int c, input int b, input longint v);
    if (!stop) begin
      cfg_valid = 1; cfg_sel = 3'(sel); cfg_data = 27'(v);
      cfg_ch = CW'(c); cfg_band = BW'(b);
      w = 0;
      @(negedge clk);
      while (!cfg_ready && !stop) begin
        w++; n_cfg_wait++;
        if (w > LIMIT) stuck(2);
        if (rst) stop = 1; else @(negedge clk);
      end
      tick();
      cfg_valid = 0; cfg_data = 27'($urandom); cfg_sel = 3'($urandom);
      cfg_ch = CW'($urandom); cfg_band = BW'($urandom);
    end
  endtask

  longint nb0, nb1, nb2, na1, na2;             // next coefficient set
  task automatic staged();                     // b0, b1, b2, a1 in a random order
    int o;
    o = $urandom_range(0, 3);
    for (int i = 0; i < 4; i++)
      case ((i + o) % 4)                       // address inputs are ignored here
        0: cfg(0, $urandom, $urandom, nb0);
        1: cfg(1, $urandom, $urandom, nb1);
        2: cfg(2, $urandom, $urandom, nb2);
        3: cfg(3, $urandom, $urandom, na1);
      endcase
  endtask
  task automatic in_force(input int c, input int b);
    cb0[b*NCH+c] = nb0; cb1[b*NCH+c] = nb1; cb2[b*NCH+c] = nb2; ca1[b*NCH+c] = na1; ca2[b*NCH+c] = na2;
  endtask
  task automatic commit(input int c, input int b);
    staged();
    cfg(4, c, b, na2);
    in_force(c, b);
  endtask

  // Peaking band: centre f (of the sample rate), quality q, gain g dB
  real pi = 3.14159265358979323846;
  task automatic peaking(input real f, input real q, input real g);
    real ag, al, a0;
    ag = $pow(10.0, g/40.0);
    al = $sin(2.0*pi*f) / (2.0*q);
    a0 = 1.0 + al/ag;
    nb0 = longint'($floor((1.0 + al*ag)/a0 * 8388608.0 + 0.5));
    nb1 = longint'($floor(-2.0*$cos(2.0*pi*f)/a0 * 8388608.0 + 0.5));
    nb2 = longint'($floor((1.0 - al*ag)/a0 * 8388608.0 + 0.5));
    na1 = nb1;
    na2 = longint'($floor((1.0 - al/ag)/a0 * 8388608.0 + 0.5));
  endtask
  task automatic random_band();
    peaking($pow(10.0, -0.001*$urandom_range(310, 3380)), 0.01*$urandom_range(30, 1000),
            0.1*$urandom_range(0, 240) - 12.0);
  endtask
  function automatic longint wild();
    case ($urandom_range(0, 4))
      0, 1:    return TOP - 1;
      2, 3:    return -TOP;
      default: return longint'($signed(27'($urandom)));
    endcase
  endfunction

  // Sends frame[]. changes: commits after the first sample; same: the last one is accepted in the
  // same clock as the last sample and must still count.
  task automatic send(input int changes, input int kind, input int same);
    int c, b;
    for (int i = 0; i < NCH - 1; i++) begin
      sample(frame[i]);
      if (i == 0)
        repeat (changes) begin
          if (kind == 0) random_band();
          else begin nb0 = wild(); nb1 = wild(); nb2 = wild(); na1 = wild(); na2 = wild(); end
          commit($urandom_range(0, NCH-1), $urandom_range(0, NBAND-1));
        end
    end
    if (same != 0 && !stop) begin
      random_band();
      c = $urandom_range(0, NCH-1);
      b = $urandom_range(0, NBAND-1);
      staged();
      w = 0;
      while (!(in_ready && cfg_ready) && !stop) begin tick(); w++; if (w > LIMIT) stuck(3); end
      if (!stop) begin
        in_valid = 1; in_data = 24'(frame[NCH-1]);
        cfg_valid = 1; cfg_sel = 4; cfg_ch = CW'(c); cfg_band = BW'(b); cfg_data = 27'(na2);
        tick();
        in_valid = 0; cfg_valid = 0;
        in_force(c, b);
        n_same++;
      end
    end else sample(frame[NCH-1]);
    if (!stop) model_frame();
  endtask

  task automatic noise(input int amp);         // amp 0: full scale, extremes only
    for (int c = 0; c < NCH; c++)
      frame[c] = amp == 0 ? ($urandom_range(0, 1) ? 8388607 : -8388608) : $signed($urandom_range(0, 2*amp)) - amp;
  endtask

  task automatic drain();
    w = 0;
    while (exp_q.size() != 0 && w < LIMIT) begin tick(); w++; end
    if (exp_q.size() != 0) stuck(4);
    repeat (6) tick();
  endtask

  task automatic few_frames();
    for (int i = 0; i < 5; i++) begin noise(200000); send(0, 0, 0); end
    drain();
  endtask

  task automatic reset();
    rst = 1;
    @(posedge clk); #2;
    rst = 0;
  endtask

  // Called right after a reset: both inputs must stay closed while the memories are initialised
  task automatic check_init();
    in_valid = 0; cfg_valid = 0;
    w = 0;
    while (!in_ready && w <= INIT + 2) begin
      if (cfg_ready) begin errors++; $display("%0dx%0d: cfg_ready during initialisation", NCH, NBAND); end
      tick(); w++;
    end
    if (w != INIT) begin errors++; $display("%0dx%0d: initialisation took %0d clocks", NCH, NBAND, w); end
  endtask

  // Largest possible distance between the device and the ideal filter after len samples, in LSB of
  // the output. The truncation error of a band is anywhere in [0, 1) of the 27-bit format (half an
  // output LSB) and reaches the output through (1 - 1/z)^2 / A(z) of its band and the bands after it.
  // Summing the positive and the negative samples of that impulse response gives the two extremes.
  real bound [NCH];
  task automatic error_bound(input int len);
    real k, u, v, d1, d2, up, dn, sup, sdn;
    int  i;
    k = 1.0 / 8388608.0;
    for (int c = 0; c < NCH; c++) begin
      sup = 0; sdn = 0;
      for (int b = 0; b < NBAND; b++) begin
        up = 0; dn = 0;
        for (int j = b; j < NBAND; j++) begin r1[j] = 0; r2[j] = 0; end
        for (int n = 0; n < len; n++) begin
          u = n == 0 ? 1.0 : n == 1 ? -2.0 : n == 2 ? 1.0 : 0.0;
          for (int j = b; j < NBAND; j++) begin
            i = j*NCH + c;
            if (j == b) begin                  // 1 / A
              v = u + r1[j];
              r1[j] = r2[j] - k*ca1[i]*v;
              r2[j] = -k*ca2[i]*v;
            end else begin
              v = k*cb0[i]*u + r1[j];
              r1[j] = k*cb1[i]*u - k*ca1[i]*v + r2[j];
              r2[j] = k*cb2[i]*u - k*ca2[i]*v;
            end
            u = v;
          end
          if (u > 0) up = up + u; else dn = dn - u;
        end
        sup = sup + up;
        sdn = sdn + dn;
      end
      bound[c] = 0.5 * (sup > sdn ? sup : sdn) + 0.5;   // and the rounding of the output
    end
    for (int i = 0; i < NB; i++) begin r1[i] = 0; r2[i] = 0; end
  endtask

  int  n_abort, n_abort_busy, off, k;
  real g, gmeas, f, centre [NCH], gain [NCH];

  initial begin
    fin = 0; errors = 0; frames = 0; checks = 0; cyc = 0; out_mode = 0; gap = 0; stop = 0;
    use_real = 0; measure = 0; worst = 0; max_bound = 0; n_clip_band = 0; n_clip_out = 0; n_abort = 0; n_abort_busy = 0;
    hi_s1 = 0; lo_s1 = 0; hi_w = 0; lo_w = 0; n_cfg_wait = 0; n_in_wait = 0; n_same = 0; n_kept = 0; n_out = 0;
    live = 0; stalled = 0; m_n = 0;
    for (int i = 0; i < 8; i++) n_edge[i] = 0;
    rst = 0; in_valid = 0; cfg_valid = 0; in_data = 0; cfg_sel = 0; cfg_ch = 0; cfg_band = 0; cfg_data = 0;
    wait (go);
    @(posedge clk); #1;
    reset();
    model_reset();
    check_init();

    // 1. Unity after reset: samples pass unchanged. Back to back, so the frame period shows too.
    n_out = 0;
    for (int i = 0; i < 12; i++) begin noise(8000000); send(0, 0, 0); end
    drain();
    k = int'((t_last - t_first) / 11);
    if (n_clip_band + n_clip_out != 0 || k > NBAND*PASS + 12) begin
      errors++; $display("%0dx%0d: frame period %0d", NCH, NBAND, k);
    end

    // 2. Every band of every channel with its own response, then random traffic with changes on the run
    for (int b = 0; b < NBAND; b++)
      for (int c = 0; c < NCH; c++) begin random_band(); commit(c, b); end
    for (int i = 0; i < NRUN; i++) begin
      if (i % 20 == 0) begin gap = (i/20 % 3) * 30; out_mode = i/60 % 3; end
      noise($urandom_range(0, 3) == 0 ? 8000000 : 200000);
      send($urandom_range(0, 3) == 0 ? $urandom_range(1, 3) : 0, 0, i % 7 == 3);
    end
    drain();

    //    The staging registers keep their values: a set goes to a second band by a write of a2 alone,
    //    then to a third with only one of the other four rewritten. Frames in between show each step.
    gap = 0; out_mode = 0;
    for (int i = 0; i < 8; i++) begin
      random_band();
      commit(i % NCH, 0);
      few_frames();
      cfg(4, (i + 1) % NCH, NBAND - 1, na2);
      in_force((i + 1) % NCH, NBAND - 1);
      few_frames();
      case (i % 4)
        0:       begin nb0 = nb0 + 54321; cfg(0, $urandom, $urandom, nb0); end
        1:       begin nb1 = nb1 + 54321; cfg(1, $urandom, $urandom, nb1); end
        2:       begin nb2 = nb2 + 54321; cfg(2, $urandom, $urandom, nb2); end
        default: begin na1 = na1 + 54321; cfg(3, $urandom, $urandom, na1); end
      endcase
      cfg(4, (i + 1) % NCH, NBAND / 2, na2);
      in_force((i + 1) % NCH, NBAND / 2);
      few_frames();
      n_kept += 2;
    end

    // 3. Output closed: one frame waits in the output buffer, one before its last band, one in the
    //    input buffer. With a single band the last two are the same.
    gap = 0; out_mode = 3;
    fork
      for (int i = 0; i < 6; i++) begin noise(200000); send(0, 0, 0); end
      begin
        repeat (6 * NBAND * PASS + 200) @(posedge clk);
        #1;
        if (in_ready || frames != (NBAND > 1 ? 3 : 2)) begin errors++; $display("%0dx%0d: %0d frames taken with the output closed", NCH, NBAND, frames); end
        out_mode = 0;
      end
      frames = 0;
    join
    drain();

    // 4. Arbitrary coefficients and extreme samples: saturation everywhere, largest sums
    for (int b = 0; b < NBAND; b++)
      for (int c = 0; c < NCH; c++) begin
        nb0 = wild(); nb1 = wild(); nb2 = wild(); na1 = wild(); na2 = wild();
        commit(c, b);
      end
    for (int i = 0; i < NRUN*3/2; i++) begin
      noise(i % 3 == 0 ? 8388607 : 0);
      send(i % 2 == 0 ? $urandom_range(1, 4) : 0, 1, 0);
    end
    drain();
    if (NBAND > 1 && (hi_s1 < 64'sd17800000000000000 || lo_s1 > -64'sd17800000000000000 ||
                      hi_w  < 64'sd22200000000000000 || lo_w  > -64'sd22200000000000000)) begin
      errors++; $display("%0dx%0d: sums not at full scale %0d %0d %0d %0d", NCH, NBAND, lo_s1, hi_s1, lo_w, hi_w);
    end
    if (n_clip_band == 0 || n_clip_out == 0) begin errors++; $display("%0dx%0d: no saturation", NCH, NBAND); end

    //    Then gains stepped so that the results walk across both limits of the 27-bit format (2^26) and
    //    of the output (2^24) one or two units at a time.
    reset();
    model_reset();
    check_init();
    for (int t = 0; t < 2; t++)
      for (int d = -8; d <= 8; d++)
        for (int b = 0; b < NBAND; b += (NBAND > 1 ? NBAND-1 : 1)) begin
          nb0 = (t == 0 ? 64'sd56294996 : 64'sd14073749) + d;   // 2^26 or 2^24 over 1e7, times 2^23
          nb1 = 0; nb2 = 0; na1 = 0; na2 = 0;
          commit(0, b);
          for (int i = 0; i < 4; i++) begin
            noise(1000);
            frame[0] = i[0] ? -5000000 : 5000000;
            send(0, 0, 0);
          end
          drain();                             // the frame may still wait for its start
          nb0 = ONE;
          commit(0, b);
        end
    for (int i = 0; i < 8; i++)
      if (n_edge[i] == 0) begin errors++; $display("%0dx%0d: limit case %0d not reached", NCH, NBAND, i); end

    // 5. Accuracy against a double-precision filter, 20 Hz bands and high Q included. The limit is
    //    worked out per channel in error_bound(); plain truncation would be off by thousands.
    if (REALS != 0) begin
      reset();
      model_reset();
      check_init();
      for (int b = 0; b < NBAND; b++)
        for (int c = 0; c < NCH; c++) begin
          peaking(b == c % NBAND ? 20.0/48000.0 : $pow(10.0, -0.01*$urandom_range(40, 330)),
                  0.1*$urandom_range(5, 80), NBAND > 8 ? 0.1*$urandom_range(0, 40) - 2.5 : 0.1*$urandom_range(0, 80) - 4.0);
          commit(c, b);
        end
      error_bound(NBAND > 8 ? 500 : 6000);
      for (int c = 0; c < NCH; c++) if (bound[c] > max_bound) max_bound = bound[c];
      use_real = 1;
      n_clip_band = 0; n_clip_out = 0;
      for (int i = 0; i < (NBAND > 8 ? 500 : 6000); i++) begin noise(150000); send(0, 0, 0); end
      drain();
      if (n_clip_band + n_clip_out != 0) begin errors++; $display("%0dx%0d: clipped in the accuracy run", NCH, NBAND); end
      use_real = 0;

      // 6. Gain at the centre frequency of one band per channel, the others flat
      if (NBAND <= 8) begin
        reset();
        model_reset();
        check_init();
        for (int c = 0; c < NCH; c++) begin
          centre[c] = 1.0 * (1 + 3*c*c) / 480.0;  // whole periods in 480 samples
          omega[c]  = 2.0*pi*centre[c];
          gain[c]   = 4.0*c - 12.0;
          peaking(centre[c], 2.0, gain[c]);
          commit(c, c % NBAND);
          re[c] = 0; im[c] = 0;
        end
        for (int i = 0; i < 4800 + 480; i++) begin
          for (int c = 0; c < NCH; c++) frame[c] = $rtoi(500000.0 * $sin(omega[c]*i));
          if (i == 4800) begin drain(); m_n = 0; measure = 1; end
          send(0, 0, 0);
        end
        drain();
        measure = 0;
        for (int c = 0; c < NCH; c++) begin
          gmeas = 20.0 * $ln($sqrt(re[c]*re[c] + im[c]*im[c]) / 240.0 / 500000.0) / $ln(10.0);
          if (gmeas - gain[c] > 0.01 || gain[c] - gmeas > 0.01) begin
            errors++; $display("%0dx%0d: gain %0.3f dB, designed %0.3f", NCH, NBAND, gmeas, gain[c]);
          end
        end
      end
    end

    // 7. One-clock reset at every offset of the initialisation and three loaded frames. Afterwards
    //    everything is flat and silent again, and a changed band works.
    if (SWEEP != 0)
      for (off = 0; off < INIT + 20 + 3*(NBAND*PASS + 12) && errors == 0; off++) begin
        reset();                               // known state, input opens after INIT clocks
        model_reset();
        out_mode = off % 3 == 2 ? 3 : 0;
        stop = 0;
        fork
          begin
            nb0 = TOP-1; nb1 = TOP/2; nb2 = -TOP; na1 = TOP/3; na2 = TOP/5;
            for (int i = 0; i < 4 && !stop; i++) begin
              noise(0);
              commit($urandom_range(0, NCH-1), $urandom_range(0, NBAND-1));
              send(1, 1, 0);
            end
            while (!stop) tick();
          end
          begin
            repeat (off) @(posedge clk);
            #1;
            if (dut.v != 0) n_abort_busy++;
            rst = 1;
            @(posedge clk); #2;
            rst = 0;
          end
        join
        stop = 0; in_valid = 0; cfg_valid = 0; out_mode = 0;
        exp_q.delete();
        model_reset();
        n_abort++;
        check_init();
        noise(8000000); send(0, 0, 0);
        noise(8000000); send(1, 0, 0);
        noise(1000000); send(0, 0, 0);
        noise(1000000); send(0, 0, 0);
        drain();
      end

    if (n_cfg_wait == 0 || n_in_wait == 0 || n_same == 0) begin errors++; $display("coverage %0d %0d %0d", n_cfg_wait, n_in_wait, n_same); end
    $display("%0dx%0d: %0d samples checked, period %0d clocks, off the real filter by up to %0.2f LSB (limits up to %0.2f), s1 %0d..%0d, w %0d..%0d, %0d commits with the last sample, %0d from kept values, %0d resets (%0d with the pipeline busy), %0d errors",
      NCH, NBAND, checks, k, worst, max_bound, lo_s1, hi_s1, lo_w, hi_w, n_same, n_kept, n_abort, n_abort_busy, errors);
    fin = 1;
  end
endmodule
