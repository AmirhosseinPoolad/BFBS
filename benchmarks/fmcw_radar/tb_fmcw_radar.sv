// Self-checking bench for fmcw_radar.
//
// Scenes are sums of point targets and noise, computed from the phase of each target at every sample, chirp and
// antenna. The reference model works on real numbers and on direct sums, not on fast transforms or running
// sums:
//  - every value written into the cube after the range and after the Doppler transform is compared with a windowed
//    discrete Fourier sum of the stage's input,
//  - the list of targets is computed from the Doppler values by adding up the training cells of every cell,
//  - the beams are direct sums over the array.
// Scenes with known targets are also compared with the positions that were put in.
// Prints PASS or FAIL.
`timescale 1ns/1ps

module tb_fmcw_radar;
  logic clk = 0;
  always #5 clk = ~clk;
  wire f0, f1, f2, f3;
  int  e0, e1, e2, e3;
  // fewest chirps, more beams than the Doppler phase resolution, short list of targets
  radar_bench #(.NRX(2), .LR(5), .LD(4), .LA(6), .TR(2), .GR(2), .TD(2), .GD(2), .LDET(3), .FRAMES(60), .RESETS(0))
    b0 (.clk, .go(1'b1), .fin(f0), .errors(e0));
  // fewest range bins, longest windows for both sizes
  radar_bench #(.NRX(4), .LR(4), .LD(5), .LA(4), .TR(4), .GR(3), .TD(8), .GD(4), .LDET(6), .FRAMES(40), .RESETS(0))
    b1 (.clk, .go(f0), .fin(f1), .errors(e1));
  // one-clock resets at every third clock of two overlapping frames, and at every clock where a frame ends
  radar_bench #(.NRX(2), .LR(4), .LD(4), .LA(4), .TR(2), .GR(2), .TD(2), .GD(2), .LDET(4), .FRAMES(0), .RESETS(3))
    b2 (.clk, .go(f1), .fin(f2), .errors(e2));
  // the defaults
  radar_bench #(.NRX(8), .LR(9), .LD(7), .LA(6), .TR(8), .GR(2), .TD(8), .GD(2), .LDET(10), .FRAMES(0), .RESETS(0))
    b3 (.clk, .go(f2), .fin(f3), .errors(e3));
  initial begin
    wait (f3 || e0 + e1 + e2 + e3 >= 20);
    if (e0 + e1 + e2 + e3 == 0) $display("PASS");
    else $display("FAIL: %0d errors", e0 + e1 + e2 + e3);
    $finish;
  end
endmodule

module radar_bench #(
  parameter int NRX = 8, LR = 9, LD = 7, LA = 6, TR = 8, GR = 2, TD = 8, GD = 2, LDET = 10, FRAMES = 3, RESETS = 0
) (
  input  logic clk, go,
  output logic fin,
  output int   errors
);
  localparam int  NR = 1 << LR, ND = 1 << LD, NA = 1 << LA, NE = 2*NRX, NC = 2*ND, NDET = 1 << LDET;
  localparam int  PW = 36 + $clog2(NRX) + 1, BW = 2*(18 + $clog2(NRX) + 4);
  localparam real PI = 3.14159265358979323846;
  localparam int  BIG = NR > 64;                       // only a part of the transforms is compared

  logic                         rst, in_valid, in_ready, det_valid, det_ready, det_eof;
  logic [2:0]                   cfg_rshift, cfg_dshift;
  logic [7:0]                   cfg_alpha_r, cfg_alpha_d;
  logic [24*NRX-1:0]            in_data;
  logic [LR-1:0]                det_range;
  logic [LD-1:0]                det_doppler;
  logic [LA-1:0]                det_angle;
  logic [PW-1:0]                det_power;
  logic [BW-1:0]                det_beam;
  wire ck = clk && go && !fin;
  fmcw_radar #(.NRX(NRX), .LR(LR), .LD(LD), .LA(LA), .TR(TR), .GR(GR), .TD(TD), .GD(GD), .LDET(LDET)) dut (.clk(ck), .*);

  wire [36*NRX-1:0] rs_ = dut.rs, ds_ = dut.dw_d;    // values on their way into the cube

  initial errors = 0;
  int n = 0;                                           // clocks
  task automatic bad(input string s);
    errors++;
    if (errors < 20) $display("%m: %s, clock %0d", s, n);
  endtask

  // ---------------- scenes ----------------
  // frames under way are kept in slots f % 4
  int  sre [4*NC*NR*NRX], sim_ [4*NC*NR*NRX];
  logic [21:0] cfg [4];
  logic quiet [4];                                     // the frame counts for the mean error
  int  nt [4];                                         // known targets of the frame, -1: none known
  int  tr_ [4*8], td_ [4*8], ta_ [4*8];
  real cr [NR], cd [ND], wr [NR], wd [ND];             // cosines and windows
  initial begin
    for (int i = 0; i < NR + ND; i++) begin sb[2*i] = 0; sb[2*i+1] = 0; nb[i] = 0; end
    for (int i = 0; i < NR; i++) begin cr[i] = $cos(2*PI*i/NR); wr[i] = 0.5 - 0.5*$cos(2*PI*i/NR); end
    for (int i = 0; i < ND; i++) begin cd[i] = $cos(2*PI*i/ND); wd[i] = 0.5 - 0.5*$cos(2*PI*i/ND); end
  end
  function automatic int clip(input real v);
    int i;
    i = $rtoi($floor(v + 0.5));
    return i > 2047 ? 2047 : i < -2048 ? -2048 : i;
  endfunction
  function automatic int rnd(input int lo, input int hi);
    return $urandom_range(hi - lo) + lo;
  endfunction

  int  t_f [8], t_d [8], t_u [8];                      // eighths of a bin
  real t_a [8], t_p [8], xr, xi, ph;
  int  nn, noise, at, ix;
  // kind 0: known targets on the grid, 1: targets anywhere, 2: noise only, 3: very small noise, 4: zeros,
  // 5: extreme samples, 6: full-scale tone, 7: many targets, 8: the same power in all range bins of one Doppler
  // bin (one sample per chirp, a quarter of the chirp after its start), 9: noise for powers of a few units,
  // 10: a target in one receiver only, so that beams are equal, 11: two chirps per transmitter, a quarter of the
  // frame from both ends: the power of the even Doppler bins is the same and that of the odd ones zero, so the mean of
  // the training cells along Doppler is exactly half the power of a peak, 12: small noise in all samples, for the mean
  // error, 13: the lowest value in all samples, which gives the highest power possible
  task automatic scene(input int s, input int kind, input logic [21:0] c);
    int apart;
    cfg[s] = c;
    nt[s]  = -1;
    quiet[s] = kind == 12;
    nn     = kind == 0 ? rnd(1, 4) : kind == 1 ? rnd(1, 6) : kind == 6 || kind == 10 ? 1 : kind == 7 ? 8 : 0;
    noise  = kind == 0 ? 3 : kind == 1 ? rnd(0, 40) : kind == 2 ? 600 : kind == 3 ? 2 : kind == 9 || kind == 12 ? 20 : 0;
    for (int i = 0; i < nn; i++) begin
      t_f[i] = rnd(0, 8*NR - 1); t_d[i] = rnd(0, 8*ND - 1); t_u[i] = rnd(0, 8*NA - 1);
      t_a[i] = kind == 6 ? 2047.0 * 1.4142 : kind == 7 ? 250.0 : rnd(30, 330);
      t_p[i] = kind == 6 ? 2*PI*rnd(0, 7)/8 : 2*PI*rnd(0, 999)/1000;
      if (kind == 0) begin
        // far enough apart in range that no target is in the training or guard cells of another
        apart  = NR / nn;
        t_f[i] = 8 * ((i * apart + rnd(0, apart > 2*(TR+GR+2) ? apart - 2*(TR+GR+2) : 0)) % NR);
        t_d[i] = 8 * rnd(0, ND-1);
        t_u[i] = 8 * rnd(0, NA-1);
        t_a[i] = rnd(150, 400);
      end
    end
    if (kind == 0 && (nn == 1 || NR / nn > 2*(TR+GR+2))) begin
      nt[s] = nn;
      for (int i = 0; i < nn; i++) begin tr_[8*s+i] = t_f[i]/8; td_[8*s+i] = t_d[i]/8; ta_[8*s+i] = t_u[i]/8; end
    end
    for (int m = 0; m < NC; m++)
      for (int k = 0; k < NR; k++)
        for (int a = 0; a < NRX; a++) begin
          xr = 0; xi = 0;
          for (int i = 0; i < nn; i++) begin
            ph = 2*PI*(t_f[i]*k/(8.0*NR) + t_d[i]*(m/2.0)/(8.0*ND) + t_u[i]*((m%2)*NRX + a)/(8.0*NA)) + t_p[i];
            // Doppler bins of the upper half are negative speeds: the phase per half period differs by pi
            if (t_d[i] >= 4*ND) ph = ph - 2*PI*(m/2.0);
            xr = xr + t_a[i]*$cos(ph);
            xi = xi + t_a[i]*$sin(ph);
          end
          if (noise > 0) begin xr = xr + rnd(-noise, noise); xi = xi + rnd(-noise, noise); end
          if (kind == 5) begin xr = $urandom_range(1) ? 2047 : -2048; xi = $urandom_range(1) ? 2047 : -2048; end
          if (kind == 10 && (a != 0 || m % 2 != 0)) begin xr = 0; xi = 0; end
          if (kind == 8) begin xr = k == NR/4 ? 1600 : 0; xi = 0; end
          if (kind == 11) begin xr = m/2 == ND/4 || m/2 == 3*ND/4 ? 1600 : 0; xi = 0; end
          if (kind == 13) begin xr = -2048; xi = -2048; end
          ix = ((s*NC + m)*NR + k)*NRX + a;
          sre[ix] = clip(xr); sim_[ix] = clip(xi);
        end
  endtask

  // ---------------- range transform: every value written, against a Fourier sum ----------------
  function automatic real absr(input real v); return v < 0 ? -v : v; endfunction
  function automatic real lim(input real v); return v > 131071 ? 131071.0 : v < -131072 ? -131072.0 : v; endfunction
  // Largest error allowed for a value, in units of the cube: half a unit for the last rounding; six standard
  // deviations of the roundings before (window and twiddle products, together 0.35 units of the internal format
  // per input value, n values, divided by 2^(2+shift)); and the error of the twiddle factors (up to 2^-17 in each
  // part and stage, three stages in quadrature) times the root of n times the energy of the input.
  function automatic real tol(input int n, input int shift, input real energy);
    return 0.55 + 6*0.35*$sqrt(1.0*n) / (4 << shift) + 1.8*7.7e-6*$sqrt(n*energy);
  endfunction
  real tl, en;
  // Mean error of each bin in the internal format: truncation instead of rounding stays below the limits above, but
  // moves the mean. Only frames of small noise with shift 0 count. There the roundings of different values are
  // independent, while a clean tone repeats the same ones in every chirp and receiver, and the errors of the twiddle
  // factors, which grow with the signal, are small. Rounding halves up moves the mean by up to 0.5; the limit adds
  // six standard deviations of the mean of nb values.
  real sb [2*NR + 2*ND];
  int  nb [NR + ND];
  task automatic bias(input int k, input int shift, input real dr, input real di);
    if (shift != 0) bad("bench: frame for the mean error with a shift");
    sb[2*k] = sb[2*k] + dr*4; sb[2*k+1] = sb[2*k+1] + di*4; nb[k] = nb[k] + 1;
  endtask
  task automatic check_bias();
    for (int k = 0; k < NR + ND; k++)
      if (nb[k] < 512) bad("bench: too few values for the mean error");
      else begin
        zz = 0.7 + 6*$sqrt((0.1225*(k < NR ? NR : ND) + 1.6) / nb[k]);
        for (int j = 0; j < 2; j++) begin
          er = sb[2*k+j] / nb[k];
          if (absr(er) > zz) begin bad("mean error"); if (errors < 20) $display("  bin %0d part %0d: %0.2f, limit %0.2f", k, j, er, zz); end
          if (absr(er)/zz > max_b) max_b = absr(er)/zz;
        end
      end
  endtask
  real max_b = 0;
  int  gr [NR*NC*NRX], gi [NR*NC*NRX];                 // values in the cube: after the range transform
  int  hr [NR*NC*NRX], hi_ [NR*NC*NRX];                // and after the Doppler transform
  int  f_w = 0, n_w = 0, f_d = 0, n_d = 0, n_cmp = 0;
  real max_r = 0, max_d = 0, er, ei, zz, sc;
  logic sat_r, sat_d, near;
  logic sat_w [4], near_w [4];
  int  bin, ch, dq, tx, bx, lx;
  task automatic range_beat();
    ch  = {dut.cw_a[1][LD-1:0], dut.cw_a[1][LD]};
    bin = dut.cw_a[1][LR+LD:LD+1];
    if (n_w % NR == 0 && ch != n_w / NR) bad("chirps out of order");
    if (n_w == 0) begin sat_w[f_w%4] = 0; near_w[f_w%4] = 0; end
    sc = 1.0 / (1 << cfg[f_w%4][21:19]) * 16;
    for (int a = 0; a < NRX; a++) begin
      bx = (bin*NC + ch)*NRX + a;
      gr[bx] = $signed(rs_[36*a +: 18]); gi[bx] = $signed(rs_[36*a+18 +: 18]);
      if (!BIG || (ch % 61 == 5 && a == ch / 61 % NRX && bin % 3 == 0)) begin
        er = 0; ei = 0; en = 0;
        for (int k = 0; k < NR; k++) begin
          lx = (((f_w%4)*NC + ch)*NR + k)*NRX + a;
          en = en + wr[k]*wr[k]*(1.0*sre[lx]*sre[lx] + 1.0*sim_[lx]*sim_[lx]);
          er = er + wr[k]*(sre[lx]*cr[bin*k % NR] + sim_[lx]*cr[(bin*k + NR - NR/4) % NR]);
          ei = ei + wr[k]*(sim_[lx]*cr[bin*k % NR] - sre[lx]*cr[(bin*k + NR - NR/4) % NR]);
        end
        er = er*sc; ei = ei*sc;
        tl = tol(NR, cfg[f_w%4][21:19], en*sc*sc);
        if (absr(er) > 131071.5 + tl || absr(ei) > 131071.5 + tl) sat_w[f_w%4] = 1;
        else if (absr(er) > 131071 - tl || absr(ei) > 131071 - tl) near_w[f_w%4] = 1;
        zz = absr(gr[bx] - lim(er)); if (zz/tl > max_r) max_r = zz/tl;
        if (zz > tl) bad("range value");
        zz = absr(gi[bx] - lim(ei)); if (zz/tl > max_r) max_r = zz/tl;
        if (zz > tl) bad("range value");
        if ((absr(gr[bx]-lim(er)) > tl || absr(gi[bx]-lim(ei)) > tl) && errors < 20) $display("  frame %0d chirp %0d bin %0d rx %0d: %0d %0d, expected %0.2f %0.2f, limit %0.2f, shift %0d", f_w, ch, bin, a, gr[bx], gi[bx], er, ei, tl, cfg[f_w%4][21:19]);
        if (quiet[f_w%4]) bias(bin, cfg[f_w%4][21:19], gr[bx] - er, gi[bx] - ei);
        n_cmp = n_cmp + 1;
      end
    end
    n_w = n_w + 1;
    if (n_w == NR*NC) begin n_w = 0; f_w = f_w + 1; end
  endtask

  // ---------------- Doppler transform, and the list of targets that has to follow ----------------
  longint pow [NR*ND];
  logic [LR+LD+PW-1:0] want [$];                       // targets of the frame being processed
  int     n_found;
  logic   sat_all, near_all;
  longint pc, sum;
  int     cnt;
  logic   ok;
  function automatic longint at_p(input int r, input int d);
    return r < 0 || r >= NR ? 0 : pow[r*ND + ((d + 2*ND) % ND)];
  endfunction
  task automatic dop_beat();
    dq  = dut.dw_a[LD-1:0];
    tx  = dut.dw_a[LD];
    bin = dut.dw_a[LR+LD:LD+1];
    if (n_d % ND == 0 && (bin != n_d / NC || tx != n_d / ND % 2)) bad("Doppler blocks out of order");
    if (n_d == 0) begin sat_d = 0; near = 0; end
    sc = 1.0 / (1 << cfg[f_d%4][18:16]);
    for (int a = 0; a < NRX; a++) begin
      bx = (bin*NC + 2*dq + tx)*NRX + a;
      hr[bx] = $signed(ds_[36*a +: 18]); hi_[bx] = $signed(ds_[36*a+18 +: 18]);
      if (!BIG || (bin % 5 == 1 && a == bin / 5 % NRX && dq % 3 == 0)) begin
        er = 0; ei = 0; en = 0;
        for (int k = 0; k < ND; k++) begin
          lx = (bin*NC + 2*k + tx)*NRX + a;
          en = en + wd[k]*wd[k]*(1.0*gr2[lx]*gr2[lx] + 1.0*gi2[lx]*gi2[lx]);
          er = er + wd[k]*(gr2[lx]*cd[dq*k % ND] + gi2[lx]*cd[(dq*k + ND - ND/4) % ND]);
          ei = ei + wd[k]*(gi2[lx]*cd[dq*k % ND] - gr2[lx]*cd[(dq*k + ND - ND/4) % ND]);
        end
        er = er*sc; ei = ei*sc;
        tl = tol(ND, cfg[f_d%4][18:16], en*sc*sc);
        if (absr(er) > 131071.5 + tl || absr(ei) > 131071.5 + tl) sat_d = 1;
        else if (absr(er) > 131071 - tl || absr(ei) > 131071 - tl) near = 1;
        zz = absr(hr[bx] - lim(er)); if (zz/tl > max_d) max_d = zz/tl;
        if (zz > tl) bad("Doppler value");
        zz = absr(hi_[bx] - lim(ei)); if (zz/tl > max_d) max_d = zz/tl;
        if (zz > tl) bad("Doppler value");
        if ((absr(hr[bx]-lim(er)) > tl || absr(hi_[bx]-lim(ei)) > tl) && errors < 20) $display("  frame %0d range %0d Doppler %0d tx %0d rx %0d: %0d %0d, expected %0.2f %0.2f, limit %0.2f, shift %0d", f_d, bin, dq, tx, a, hr[bx], hi_[bx], er, ei, tl, cfg[f_d%4][18:16]);
        if (quiet[f_d%4]) bias(NR + dq, cfg[f_d%4][18:16], hr[bx] - er, hi_[bx] - ei);
        n_cmp = n_cmp + 1;
      end
    end
    n_d = n_d + 1;
    if (n_d == NR*NC) begin
      n_d = 0;
      sat_all  = sat_w[f_d%4] || sat_d;
      near_all = near_w[f_d%4] || near;
      for (int r = 0; r < NR; r++)
        for (int d = 0; d < ND; d++) begin
          pc = 0;
          for (int k = 0; k < NE; k++) begin
            bx = (r*NC + 2*d + k/NRX)*NRX + k%NRX;
            pc = pc + longint'(hr[bx])*hr[bx] + longint'(hi_[bx])*hi_[bx];
          end
          pow[r*ND + d] = pc;
        end
      want.delete();
      n_found = 0;
      for (int r = 0; r < NR; r++)
        for (int d = 0; d < ND; d++) begin
          pc = at_p(r, d);
          ok = pc > at_p(r-1, d) && pc >= at_p(r+1, d) && pc > at_p(r, d-1) && pc >= at_p(r, d+1);
          if (ok) begin
            sum = 0; cnt = 0;
            for (int k = GR+1; k <= GR+TR; k++) begin
              sum = sum + at_p(r-k, d) + at_p(r+k, d);
              cnt = cnt + (r-k >= 0 ? 1 : 0) + (r+k < NR ? 1 : 0);
            end
            if (16*pc*cnt <= sum*cfg[f_d%4][15:8]) ok = 0;
            sum = 0;
            for (int k = GD+1; k <= GD+TD; k++) sum = sum + at_p(r, d-k) + at_p(r, d+k);
            if (16*pc*2*TD <= sum*cfg[f_d%4][7:0]) ok = 0;
          end
          if (ok) begin
            n_found = n_found + 1;
            if (want.size() < NDET) want.push_back({LR'(r), LD'(d), PW'(pc)});
          end
        end
      f_d = f_d + 1;
    end
  endtask

  // Values of the range transform for the frame being processed: the Doppler stage reads them while the next
  // frame arrives. Copied when a frame is complete and the one before it is finished.
  int gr2 [NR*NC*NRX], gi2 [NR*NC*NRX], f_c = 0;

  // ---------------- reported targets ----------------
  int  n_last = 0;                                     // targets found in the last frame
  logic top_p = 0;                                     // the highest power possible was reported
  int  f_o = 0, n_o = 0, n_det = 0, n_dropped = 0, n_satf = 0, n_known = 0, n_tie = 0, n_edge = 0, n_empty = 0;
  int  hit_k;
  longint yr, yi, best;
  int  bi, sd, co, si, n_same;
  logic seen [8];
  logic [LR+LD+PW-1:0] w;
  logic [LR+LD+LA+PW+BW:0] held;
  logic held_v = 0;
  task automatic target();
    w = want.pop_front();
    if (w !== {det_range, det_doppler, det_power}) begin
      bad("wrong target");
      if (errors < 20) $display("  range %0d Doppler %0d power %0d, expected %0d %0d %0d", det_range, det_doppler, det_power,
        w[LR+LD+PW-1:LD+PW], w[LD+PW-1:PW], w[PW-1:0]);
    end
    // all beams, exactly: factors rounded to 16 fraction bits, sums rounded once to 2 fraction bits
    best = -1; bi = 0; n_same = 0;
    sd = int'(w[LD+PW-1:PW]);
    if (sd >= ND/2) sd = sd - ND;
    for (int b = 0; b < NA; b++) begin
      yr = 0; yi = 0;
      for (int k = 0; k < NE; k++) begin
        bx = (int'(w[LR+LD+PW-1:LD+PW])*NC + 2*int'(w[LD+PW-1:PW]) + k/NRX)*NRX + k%NRX;
        ph = 2*PI*(1.0*b*k/NA + (k >= NRX ? sd/(2.0*ND) : 0.0));
        co = $rtoi($floor(65536*$cos(ph) + 0.5)); si = $rtoi($floor(65536*$sin(ph) + 0.5));
        yr = yr + longint'(hr[bx])*co + longint'(hi_[bx])*si;
        yi = yi + longint'(hi_[bx])*co - longint'(hr[bx])*si;
      end
      yr = (yr + 8192) >>> 14; yi = (yi + 8192) >>> 14;
      yr = yr*yr + yi*yi;
      if (yr == best) n_same = n_same + 1;
      if (yr > best) begin best = yr; bi = b; n_same = 0; end
    end
    if (n_same > 0) n_tie = n_tie + 1;
    if (det_angle !== LA'(bi) || det_beam !== BW'(best)) begin
      bad("wrong beam");
      if (errors < 20) $display("  angle %0d power %0d, expected %0d %0d", det_angle, det_beam, bi, best);
    end
    if (det_range < WRX || det_range >= NR - WRX) n_edge = n_edge + 1;
    // known targets
    if (nt[f_o%4] > 0)
      for (int i = 0; i < nt[f_o%4]; i++)
        if (det_range == tr_[8*(f_o%4)+i] && det_doppler == td_[8*(f_o%4)+i] && det_angle == ta_[8*(f_o%4)+i]) seen[i] = 1;
    if (det_power == PW'(NE) << 35) top_p = 1;
    n_o   = n_o + 1;
    n_det = n_det + 1;
  endtask
  localparam int WRX = TR + GR;
  task automatic frame_end();
    if (want.size() != 0) bad("targets missing");
    if (det_power[15:0] != n_o || n_o != (n_found > NDET ? NDET : n_found)) bad("wrong number of targets");
    if (det_power[31:16] != n_found - n_o) bad("wrong number of dropped targets");
    if (!BIG && !near_all && det_power[PW-1:32] != sat_all) bad("saturation flag");
    if ({det_range, det_doppler, det_angle, det_beam} != 0) bad("end-of-frame fields");
    if (nt[f_o%4] > 0)
      for (int i = 0; i < nt[f_o%4]; i++) begin
        if (!seen[i]) begin
          bad("known target not reported");
          if (errors < 20) $display("  range %0d Doppler %0d angle %0d", tr_[8*(f_o%4)+i], td_[8*(f_o%4)+i], ta_[8*(f_o%4)+i]);
        end
        n_known = n_known + 1;
      end
    for (int i = 0; i < 8; i++) seen[i] = 0;
    n_dropped = n_dropped + (n_found - n_o);
    if (det_power[32]) n_satf = n_satf + 1;
    if (n_o == 0) n_empty = n_empty + 1;
    n_last = n_found;
    n_o = 0;
    f_o = f_o + 1;
  endtask

  // ---------------- monitors ----------------
  logic model = 1;                                     // compare with the model (off during the reset sweep)
  logic [LR+LD+LA+PW+BW:0] log [$];                    // beats, for runs that must repeat
  int   n_stall = 0, n_block = 0;
  always @(posedge ck) begin
    n <= n + 1;
    if (!rst) begin
      if (det_valid === 1'bx || in_ready === 1'bx) begin if (n > 2) bad("unknown handshake"); end
      if (held_v && (!det_valid || held !== {det_eof, det_range, det_doppler, det_angle, det_power, det_beam})) bad("output changed while waiting");
      if (model) begin
        if (dut.cw_v[1]) range_beat();
        if (dut.dw_v) begin
          if (n_d == 0) begin
            if (f_w <= f_d) bad("processing starts before the frame is complete");
          end
          dop_beat();
        end
        if (f_c < f_w && f_c == f_o) begin
          for (int i = 0; i < NR*NC*NRX; i++) begin gr2[i] = gr[i]; gi2[i] = gi[i]; end
          f_c = f_c + 1;
        end
        if (det_valid && det_ready) begin
          if (f_d <= f_o) bad("output before its frame");
          else if (det_eof) frame_end();
          else if (want.size() == 0) bad("target that should not be reported");
          else target();
        end
      end
      if (det_valid && det_ready) log.push_back({det_eof, det_range, det_doppler, det_angle, det_power, det_beam});
      if (det_valid && !det_ready) n_stall++;
      if (in_valid && !in_ready) n_block++;
    end
    held_v <= !rst && det_valid && !det_ready;
    held   <= {det_eof, det_range, det_doppler, det_angle, det_power, det_beam};
  end

  // ---------------- stimulus ----------------
  int  ready_pct = 100, f_in = 0;
  always @(posedge ck) #1 det_ready = $urandom_range(99) < ready_pct;

  // Longest wait for the input or for a free slot: a few frames and a full list at the slowest det_ready
  localparam int PATIENCE = 4*NC*NR + NDET*(NA + 400);
  int   n_wait;
  task automatic blocked(); bad("input blocked"); errors += 20; stop = 1; endtask
  logic stop = 0;                                      // give up sending: a reset
  task automatic send(input int s, input int idle_pct, input int count);   // the first count samples of a frame
    for (int i = 0; i < count && !stop; i++) begin
      while ($urandom_range(99) < idle_pct) begin
        in_valid = 0; in_data = {NRX{24'($urandom)}}; {cfg_rshift, cfg_dshift, cfg_alpha_r, cfg_alpha_d} = 22'($urandom);
        @(posedge ck); #1;
      end
      in_valid = 1;
      for (int a = 0; a < NRX; a++) begin
        in_data[24*a +: 12] = 12'(sre[(s*NC*NR + i)*NRX + a]);
        in_data[24*a+12 +: 12] = 12'(sim_[(s*NC*NR + i)*NRX + a]);
      end
      {cfg_rshift, cfg_dshift, cfg_alpha_r, cfg_alpha_d} = i == 0 ? cfg[s] : 22'($urandom);
      @(negedge ck);
      n_wait = 0;
      while (!in_ready && !stop) begin
        @(negedge ck);
        n_wait++;
        if (n_wait > PATIENCE) blocked();
      end
      if (!stop) begin @(posedge ck); #1; end
      in_valid = 0;
    end
  endtask

  task automatic frame(input int kind, input logic [21:0] c, input int idle_pct);
    n_wait = 0;
    while (f_in - f_o >= 3 && !stop) begin                   // slot still in use
      @(posedge ck); #1 n_wait++;
      if (n_wait > PATIENCE) blocked();
    end
    scene(f_in % 4, kind, c);
    f_in = f_in + 1;
    send((f_in - 1) % 4, idle_pct, NC*NR);
  endtask

  int guard_;
  task automatic drain();
    guard_ = 0;
    while (f_o < f_in && guard_ < 40*NC*NR + 4000*NDET) begin @(posedge ck); #1; guard_++; end
    if (f_o < f_in) begin bad("frame not finished"); errors += 20; end
  endtask

  function automatic logic [21:0] pick();
    return {3'(rnd(0, 7)), 3'(rnd(0, 7)), 8'(rnd(8, 120)), 8'(rnd(8, 120))};
  endfunction
  localparam int SR = LR - 2 > 7 ? 7 : LR - 2, SD = LD - 1 > 7 ? 7 : LD - 1;   // shifts without saturation
  localparam logic [21:0] USUAL = {3'(SR), 3'(SD), 8'd64, 8'd48};

  // Time from the first sample to the end-of-frame beat, for a frame on its own
  int t_first, t_eof, t_empty, n_rst = 0, n_busy = 0, n_end = 0, n_offer = 0, n_wrap = 0;
  always @(posedge ck) if (det_valid && det_ready && det_eof) t_eof <= n;
  task automatic timing();
    for (int i = 0; i < (BIG ? 0 : 3); i++) begin
      repeat (20) @(posedge ck);
      #1 log.delete();
      t_first = n;
      frame(i == 0 ? 4 : i == 1 ? 1 : 7, USUAL, 0);
      drain();
      @(posedge ck); #1;
      if (i == 0) begin
        t_empty = t_eof - t_first;
        if (log.size() != 1) bad("bench: the empty frame has targets");
        if (t_empty > 4*NR*ND + WRX*(ND + 2*(TD+GD) + 8) + 4*(NR+ND) + 64) bad("frame takes too long");
      end else if (t_eof - t_first != t_empty + (log.size() - 1)*(NA + 16 + $clog2(NE))) bad("clocks per target");
      $display("  frame with %0d targets: %0d clocks", log.size() - 1, t_eof - t_first);
    end
  endtask

  // The step is RESETS clocks, and one clock from the end of each frame until its last range values are stored, so
  // that the one clock in which a frame becomes complete is hit.
  // Reset for one clock while two frames are under way, one in the input and one being processed, both with other
  // settings and with limited values. The next frame starts in the clock after the reset; its beats must be the same
  // as those of an earlier run that was compared with the model. After every eighth reset, and after those in which a
  // frame becomes complete, three frames follow without a gap, so that the third has to wait for the memory of the first; they must also take the same time.
  // In two of three resets a sample is offered in the clock of the reset; it must leave no trace.
  int n_fr, t_three;
  logic at_end;
  task automatic after_reset(input int frames);
    n_fr = frames;
    log.delete();
    t_first = n;
    for (int i = 0; i < n_fr; i++) send((f_in + 3) % 4, 0, NC*NR);
    guard_ = 0;
    while (log.size() < n_fr*good.size() && guard_ < 4*NC*NR) begin @(posedge ck); #1; guard_++; end
    if (log.size() != n_fr*good.size()) bad("wrong number of beats after a reset");
    else for (int i = 0; i < log.size(); i++) if (log[i] !== good[i % good.size()]) bad("different result after a reset");
  endtask
  logic [LR+LD+LA+PW+BW:0] good [$];
  task automatic sweep();
    log.delete();
    frame(1, USUAL, 0);
    drain();
    @(posedge ck); #1;
    good = log;
    if (good.size() < 3) bad("bench: too few targets for the reset sweep");
    scene(f_in % 4, 6, {3'd0, 3'd0, 8'd20, 8'd20});
    scene((f_in + 1) % 4, 5, {3'd1, 3'd1, 8'd9, 8'd9});
    model = 0;
    after_reset(3);
    t_three = n - t_first;
    for (int off = 1; off < 3*NC*NR + 200 && errors < 20; off += off % (NC*NR) < 3*NR + 60 ? 1 : RESETS) begin
      stop = 0;
      fork
        begin
          send(f_in % 4, 0, NC*NR);
          send((f_in + 1) % 4, 0, NC*NR);
          send(f_in % 4, 0, NC*NR);
        end
        begin
          repeat (off) @(posedge ck);
          #1;
          stop = 1;
          rst = 1;
          if (dut.busy != 0) n_busy++;
          at_end = dut.cw_end;
          if (at_end) n_end++;
          @(negedge ck); #1;                           // the sender has stopped
          if (n_rst % 3 != 2) begin
            in_valid = 1; in_data = {NRX{24'($urandom)}}; {cfg_rshift, cfg_dshift, cfg_alpha_r, cfg_alpha_d} = 22'($urandom);
            if (in_ready) n_offer++;
            if (in_ready && dut.ib_n == '1) n_wrap++;
          end
          @(posedge ck); #1;
          rst = 0;
          in_valid = 0;
        end
      join
      stop = 0;
      after_reset(n_rst % 8 == 0 || at_end ? 3 : 1);
      if (n_fr == 3 && n - t_first != t_three) bad("different time after a reset");
      if (errors > 0) $display("  reset after %0d clocks", off);
      n_rst++;
    end
    if (n_end < 2) bad("bench: no reset in the clock in which a frame becomes complete");
    if (n_wrap < 2) bad("bench: no sample offered during a reset at the end of a chirp");
    $display("  %0d resets, %0d while a frame was being processed, %0d in the clock in which a frame becomes complete, %0d with a sample offered (%0d the last of a chirp)",
      n_rst, n_busy, n_end, n_offer, n_wrap);
  endtask

  initial begin
    fin = 0; rst = 1; in_valid = 0; in_data = 0; {cfg_rshift, cfg_dshift, cfg_alpha_r, cfg_alpha_d} = 0;
    for (int i = 0; i < 8; i++) seen[i] = 0;
    wait (go);
    @(posedge ck); #1 rst = 0;

    // two frames without a gap: the input never waits
    frame(0, USUAL, 0);
    frame(BIG ? 7 : 1, USUAL, 0);
    if (n_block != 0) bad("input waited during the first two frames");
    if (!BIG && FRAMES > 0) begin
      for (int i = 0; i < 4; i++) frame(0, USUAL, 0);
      // a full-scale tone: only the range values are limited, then only the Doppler values, then none
      frame(6, {3'd0, 3'd7, 16'h4030}, 0);
      frame(6, {3'(SR), 3'd0, 16'h4030}, 0);
      frame(6, USUAL, 0);
      drain();
      if (n_satf != 2) bad("saturation not reached as planned");
      // Doppler threshold: a factor of 32/16 is met exactly and finds nothing, 31/16 finds the peaks
      frame(11, {3'(SR), 3'd0, 8'd8, 8'd32}, 0);
      drain();
      if (n_last != 0) bad("bench: targets at an equal Doppler threshold");
      frame(11, {3'(SR), 3'd0, 8'd8, 8'd31}, 0);
      drain();
      if (n_last < ND/2) bad("bench: no targets below the Doppler threshold");
      frame(13, {3'd0, 3'd0, 8'd8, 8'd8}, 0);
      drain();
      if (!top_p) bad("bench: highest power not reached");
      for (int i = 0; i < 12; i++) frame(12, {3'd0, 3'd0, 8'd64, 8'd48}, 0);
      for (int i = 0; i < FRAMES; i++) begin
        ready_pct = i % 3 == 0 ? 100 : i % 3 == 1 ? 50 : 5;
        // kind 8: the factor 15/16 finds bin 0 of the range, 16/16 finds nothing
        frame(i % 11, i % 11 == 8 ? {3'(SR), 3'(SD), 7'(7 + i/11 % 2), 1'(1 - i/11 % 2), 8'd8} : i % 11 == 9 ? {3'd7, 3'd4, 8'd12, 8'd12} :
              i % 11 == 0 || rnd(0, 2) == 0 ? USUAL : pick(), i % 7 == 0 ? 60 : 0);
      end
      // Sums of the training cells near their largest values. A sum that has lost its upper bits only adds targets, so
      // that one factor is high, the other low, and the list is left room: at every scaling of the range transform,
      // extreme samples, noise and the highest power, and the scenes with levels in only one range bin or two Doppler bins.
      drain();
      ready_pct = 100;
      for (int sh = 0; sh <= SR; sh++) begin
        frame(11, {3'(sh), 3'd0, 8'd8, 8'd32}, 0); drain();
        frame(11, {3'(sh), 3'd0, 8'd8, 8'd31}, 0); drain();
        frame(8, {3'(sh), 3'd0, 8'd16, 8'd8}, 0); drain();
        frame(8, {3'(sh), 3'(SD), 8'd16, 8'd8}, 0); drain();
        frame(8, {3'(sh), 3'd0, 8'd15, 8'd8}, 0); drain();
        for (int k = 0; k < 3; k++) begin
          frame(k == 0 ? 5 : k == 1 ? 2 : 13, {3'(sh), 3'd0, k == 1 ? 16'hc8c8 : 16'hffff}, 0); drain();
          frame(k == 0 ? 5 : k == 1 ? 2 : 13, {3'(sh), 3'd0, 8'd40, 8'd8}, 0); drain();
          frame(k == 0 ? 5 : k == 1 ? 2 : 13, {3'(sh), 3'd0, 8'd8, 8'd40}, 0); drain();
        end
        frame(5, {3'(sh), 3'd0, 8'd255, 8'd8}, 0); drain();
        frame(5, {3'(sh), 3'd0, 8'd8, 8'd255}, 0); drain();
      end
    end
    drain();
    ready_pct = 100;
    timing();
    if (!BIG && FRAMES > 0) check_bias();
    if (RESETS > 0) sweep();
    $display("NRX %0d NR %0d ND %0d NA %0d: %0d frames, %0d targets (%0d near the ends of the range, %0d with equal beams), %0d known targets, %0d dropped, %0d frames with saturation, %0d without targets, %0d values compared, largest deviations %0.2f and %0.2f of the limit, mean error %0.2f of its limit, %0d clocks waiting for det_ready, %0d for in_ready, %0d errors",
      NRX, NR, ND, NA, f_o, n_det, n_edge, n_tie, n_known, n_dropped, n_satf, n_empty, n_cmp, max_r, max_d, max_b, n_stall, n_block, errors);
    fin = 1;
  end
endmodule
