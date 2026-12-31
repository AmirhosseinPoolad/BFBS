// Testbench of sar_rda. Each sar_test drives one size. A model in real numbers, written from the sums in the header of the
// design with radix-2 transforms of its own (compared with direct sums first), gives the expected images. It also predicts
// the rounding noise from the word lengths, and both the largest and the mean square deviation have to agree with that.
//   - random data and tables (coefficients, shifts over the ends of the line, phases, amplitudes, shift masks)
//   - amplitude and looks, compared bit by bit with values computed from y of the same frame
//   - point targets of a radar with hyperbolic range history: position, width and height of the response, and the loss
//     without migration correction
//   - each cause of each saturation flag alone (real and imaginary part, every lane) with the saturated values, and no
//     flag for values between two blocks; smallest input at full gain, configuration waiting for the end of a frame,
//     gaps, stalls, no idle clock at full speed
//   - one-clock resets in every clock of the way of a frame, each followed by frames that must repeat exactly, values and times
//   - cfg_ready compared in every clock with the count of the frames inside
// round_test checks the rounding unit alone for every input.
// Three selections, by parameters of tb_sar_rda:
//   (default)     16 x 16 with every test above but the radar, resets at a few offsets only, and 64 x 32 with one random configuration and at full speed
//   EXTENDED = 1  six sizes, resets at every offset, the radar at 256 x 256
//   FULL_SIZE = 1 the radar at 1024 x 1024 alone, two hours and more
`timescale 1ns/1ps
module round_test #(parameter int IW = 10, SH = 4, OW = 4) (output int errs, output int checks);
  logic signed [IW-1:0] x;
  logic signed [OW-1:0] y;
  logic                 sat;
  sar_round #(.IW(IW), .SH(SH), .OW(OW)) dut (.*);
  initial begin
    int n, q, rest;
    errs = 0; checks = 0;
    n = 1 << SH;
    for (int v = -(1 << (IW - 1)); v < (1 << (IW - 1)); v++) begin
      x = IW'(v);
      #0.001;
      rest = v & (n - 1); q = (v - rest) / n;
      if (2 * rest > n || (2 * rest == n && (q & 1))) q++;
      checks++;
      if (sat !== (q >= (1 << (OW - 1)) || q < -(1 << (OW - 1)))) errs++;
      if (q >= (1 << (OW - 1))) q = (1 << (OW - 1)) - 1;
      if (q < -(1 << (OW - 1))) q = -(1 << (OW - 1));
      if (y !== OW'(q)) errs++;
    end
    if (errs != 0) $display("ERROR rounding %0d bits to %0d, %0d dropped: %0d errors", IW, OW, SH, errs);
  end
endmodule

module sar_test #(
  parameter int NR = 64,
  parameter int NA = 32,
  parameter int NRAND = 6,                      // random configurations
  parameter bit BRIEF = 0,                      // long frames: one configuration, with positions far outside
  parameter int SWEEP = 0,                      // resets: distance of the offsets, 1 for all of them, 0 for none
  parameter bit FLAGS = 1,                      // saturation flags, smallest input
  parameter bit SCENE = 0,                      // point targets
  parameter int RATE = 0                        // most clocks per frame at full speed, 0: the input never waits
) (
  input  logic clk,
  output logic done,
  output int   errs,
  output int   checks
);
  localparam int  LR = $clog2(NR), LA = $clog2(NA), NM = (NR > NA) ? NR : NA, NP = NR * NA, SLOTS = 3;
  localparam real PI2 = 6.283185307179586;
  localparam real LIM = 131072.0;               // full scale of 22 bits with 4 below the LSB, and of 18 bits

  logic         rst = 1'b1;
  logic         cfg_valid = 1'b0, cfg_ready, in_valid = 1'b0, in_ready, out_valid, out_ready = 1'b1, out_last, sat_clr = 1'b0;
  logic [15:0]  cfg_addr = '0;
  logic [35:0]  cfg_data = '0;
  logic [31:0]  in_data = '0;
  logic [127:0] out_data;
  logic [3:0]   sat;
  logic         ck;
  assign ck = clk && !done;
  sar_rda #(.NR(NR), .NA(NA)) dut (.clk(ck), .*);

  task automatic bad(input string what);
    errs++;
    if (errs < 20) $display("ERROR %0dx%0d %s t=%0t", NR, NA, what, $time);
  endtask

  // ------------------------------------------------------------------------------------------------ model
  int  hr [NR], hi [NR], cf [256], base [NA], slope [NA], amp [NA];
  int  p0 [NA], p1 [NA];
  int  mask [4];
  int  xr [SLOTS*NP], xi [SLOTS*NP];            // input
  real er [SLOTS*NP], ei [SLOTS*NP];            // expected y
  real sr [NP], si [NP];
  real wr [NM], wi [NM], tc [NM], ts [NM];
  real sigma2 [SLOTS];                          // predicted noise of a component
  real nv;                                      // noise so far, in squares of the input LSB
  logic [3:0] over;                             // a level could saturate: range FFT, its inverse, azimuth FFT, inverse
  logic [2:0] over_h;                           // reference, step 3, output

  function automatic real rnd(input real lo, input real hi_);
    rnd = lo + (hi_ - lo) * ($itor($urandom >> 1) / 2147483648.0);
  endfunction

  // forward transform of w, decimation in frequency; the shift bits divide by two level by level
  task automatic transform(input int n, input int which, inout real noise);
    int  half, st, j, b;
    real ar, ai, br, bi, mx, m, pw;
    st = NM / n;
    b = 0;
    for (half = n / 2; half > 0; half = half / 2) begin
      real g;
      g = ((mask[which] >> b) & 1) ? 0.5 : 1.0;
      mx = 0.0; pw = 0.0;
      for (int s = 0; s < n; s += 2 * half)
        for (int i = 0; i < half; i++) begin
          ar = (wr[s+i] + wr[s+i+half]) * g; ai = (wi[s+i] + wi[s+i+half]) * g;
          br = (wr[s+i] - wr[s+i+half]) * g; bi = (wi[s+i] - wi[s+i+half]) * g;
          m = ar * ar + ai * ai; if (m > mx) mx = m; pw += m;
          m = br * br + bi * bi; if (m > mx) mx = m; pw += m;
          j = i * st;
          wr[s+i] = ar; wi[s+i] = ai;
          wr[s+i+half] = br * tc[j] + bi * ts[j];
          wi[s+i+half] = bi * tc[j] - br * ts[j];
          j = 0;
        end
      if (mx > 0.98 * LIM * LIM) over[which] = 1'b1;
      noise = noise * 2.0 * g * g + ((g < 1.0) ? 1.0 / 8 / 256 : 0.0);
      if (b % 2 == 1 && half > 1) noise += 1.0 / 12 / 256 + pw / n / 12 / 4294967296.0;
      st = st * 2;
      b++;
    end
    for (int i = 0; i < n; i++) begin           // bit reversal
      j = 0;
      for (int k = 0; k < b; k++) if ((i >> k) & 1) j |= 1 << (b - 1 - k);
      if (j > i) begin
        ar = wr[i]; wr[i] = wr[j]; wr[j] = ar;
        ar = wi[i]; wi[i] = wi[j]; wi[j] = ar;
      end
    end
  endtask

  task automatic inverse(input int n, input int which, inout real noise);     // through the conjugate
    for (int i = 0; i < n; i++) wi[i] = -wi[i];
    transform(n, which, noise);
    for (int i = 0; i < n; i++) wi[i] = -wi[i];
  endtask

  // y of the input in slot k
  task automatic model(input int k);
    real    n1, n2, n3, pw, ph, c, s, tr, ti, g2, a2, mx;
    longint pos, inc;
    int     p, n, u;
    over = '0; over_h = '0; mx = 0.0;
    n1 = 0.0; pw = 0.0; g2 = 0.0;
    for (int r = 0; r < NR; r++) g2 += ($itor(hr[r]) * hr[r] + $itor(hi[r]) * hi[r]) / 4294967296.0 / NR;
    for (int a = 0; a < NA; a++) begin
      for (int r = 0; r < NR; r++) begin wr[r] = xr[k*NP+a*NR+r]; wi[r] = xi[k*NP+a*NR+r]; end
      n1 = 0.0;
      transform(NR, 0, n1);
      for (int r = 0; r < NR; r++) begin
        tr = (wr[r] * hr[r] - wi[r] * hi[r]) / 65536.0; ti = (wr[r] * hi[r] + wi[r] * hr[r]) / 65536.0;
        wr[r] = tr; wi[r] = ti;
        if (tr > 0.99 * LIM || -tr > 0.99 * LIM || ti > 0.99 * LIM || -ti > 0.99 * LIM) over_h[0] = 1'b1;
      end
      n1 = n1 * g2 + 1.0 / 12 / 256;
      inverse(NR, 1, n1);
      for (int r = 0; r < NR; r++) begin sr[a*NR+r] = wr[r]; si[a*NR+r] = wi[r]; end
    end
    n1 += 1.0 / 12;
    for (int r = 0; r < NR; r++) begin
      for (int a = 0; a < NA; a++) begin wr[a] = sr[a*NR+r]; wi[a] = si[a*NR+r]; end
      n2 = n1;
      transform(NA, 2, n2);
      for (int a = 0; a < NA; a++) begin sr[a*NR+r] = wr[a]; si[a*NR+r] = wi[a]; end
    end
    n2 += 1.0 / 12;
    a2 = 0.0; g2 = 0.0;
    for (int f = 0; f < NA; f++) begin
      a2 += $itor(amp[f]) * amp[f] / 4294967296.0 / NA;
      for (int r = 0; r < NR; r++) begin wr[r] = sr[f*NR+r]; wi[r] = si[f*NR+r]; end
      pos = longint'(base[f]) * 1024;
      inc = longint'(slope[f]) + 1073741824;
      for (int r = 0; r < NR; r++) begin
        p = int'((pos + r * inc + 16777216) >>> 25);           // in 1/32 of a sample
        u = p & 31;
        n = (p - u) / 32 - 3;
        tr = 0.0; ti = 0.0;
        for (int t = 0; t < 8; t++)
          if (n + t >= 0 && n + t < NR) begin
            tr += wr[n+t] * cf[8*u+t]; ti += wi[n+t] * cf[8*u+t];
            g2 += $itor(cf[8*u+t]) * cf[8*u+t] / 4294967296.0 / NP;
          end
        tr = tr / 65536.0; ti = ti / 65536.0;
        if (tr > 0.99 * LIM || -tr > 0.99 * LIM || ti > 0.99 * LIM || -ti > 0.99 * LIM) over_h[1] = 1'b1;
        p = p0[f] + r * p1[f];
        p = ((p + 524288) >>> 20) & 4095;
        ph = PI2 * p / 4096.0;
        c = $cos(ph) * amp[f] / 65536.0; s = $sin(ph) * amp[f] / 65536.0;
        sr[f*NR+r] = tr * c - ti * s;
        si[f*NR+r] = tr * s + ti * c;
        pw += (tr * tr + ti * ti) / NP;
        if (sr[f*NR+r] > 0.99 * LIM || -sr[f*NR+r] > 0.99 * LIM || si[f*NR+r] > 0.99 * LIM || -si[f*NR+r] > 0.99 * LIM) over_h[1] = 1'b1;
      end
    end
    // rounding of the coefficient: factor of the phase (times amp), and the product with amp
    n3 = (n2 * g2 + 1.0 / 12 / 256) * a2 + 1.0 / 12 + pw * (1.0 + a2) / 12 / 4294967296.0;
    for (int r = 0; r < NR; r++) begin
      for (int a = 0; a < NA; a++) begin wr[a] = sr[a*NR+r]; wi[a] = si[a*NR+r]; end
      n2 = n3;
      inverse(NA, 3, n2);
      for (int a = 0; a < NA; a++) begin
        er[k*NP+a*NR+r] = wr[a]; ei[k*NP+a*NR+r] = wi[a];
        if (wr[a] > mx) mx = wr[a];
        if (-wr[a] > mx) mx = -wr[a];
        if (wi[a] > mx) mx = wi[a];
        if (-wi[a] > mx) mx = -wi[a];
      end
    end
    if (mx > 32000.0) over_h[2] = 1'b1;
    sigma2[k] = n2 + 1.0 / 12;
  endtask

  // ------------------------------------------------------------------------------------------------ monitor
  int  slot_q [$];                              // frames sent: slot of the expected values
  int  beat = 0, got_frames = 0;
  int  mode_slc = 1, mode_looks = 0, exact = 0; // exact: compare with the kept y; mode_slc = 2: any value
  int  tol = 0;                                 // allowed difference then
  int  kr [SLOTS*NP], ki [SLOTS*NP];            // y as delivered
  real sum2, worst;
  real worst_ratio = 0.0, rms_hi = 0.0, rms_lo = 9.0;
  int  n_sat = 0;                               // clocks with a flag up
  int  ends [$];                                // clocks in which frames ended
  int  now = 0, prev_out = 0, end_out = 0, first_in = 0, last_out = 0, n_stall = 0, n_gap = 0, n_low = 0;
  logic [128:0] held;
  logic         was_held = 1'b0;

  function automatic longint isqrt(input longint v);
    longint x;
    x = longint'($rtoi($sqrt($itor(v))));
    while (x * x > v) x--;
    while ((x + 1) * (x + 1) <= v) x++;
    isqrt = x;
  endfunction

  task automatic beat_in(input logic [127:0] d, input logic last);
    int     k, g, a, r, i, vr, vi, nl;
    longint pw;
    real    dr, di, sig;
    if (slot_q.size() == 0) bad("beat without a frame");
    else begin
      k = slot_q[0];
      nl = mode_slc ? 1 : 1 << mode_looks;
      g = beat / (NA / nl); a = (beat % (NA / nl)) * nl;
      if (mode_slc != 2) for (int l = 0; l < 4; l++) begin
        r = 4 * g + l; i = k * NP + a * NR + r;
        checks++;
        if (mode_slc) begin
          vr = int'($signed(d[32*l +: 16])); vi = int'($signed(d[32*l+16 +: 16]));
          if (^d[32*l +: 32] === 1'bx) bad("unknown value");
          else if (exact) begin
            if (vr > kr[i] + tol || vr < kr[i] - tol || vi > ki[i] + tol || vi < ki[i] - tol) bad($sformatf("line %0d sample %0d: %0d %0d, before %0d %0d", a, r, vr, vi, kr[i], ki[i]));
          end else begin
            kr[i] = vr; ki[i] = vi;
            dr = vr - er[i]; di = vi - ei[i];
            if (dr < 0) dr = -dr;
            if (di < 0) di = -di;
            sum2 += dr * dr + di * di;
            if (di > dr) dr = di;
            if (dr > worst) worst = dr;
            sig = $sqrt(sigma2[k]);
            if (dr > 8.0 * sig + 0.5)
              bad($sformatf("line %0d sample %0d: %0d %0d expected %.2f %.2f (noise %.2f)", a, r, vr, vi, er[i], ei[i], sig));
          end
        end else begin
          pw = 0;
          for (int j = 0; j < nl; j++) pw += longint'(kr[i+j*NR]) * kr[i+j*NR] + longint'(ki[i+j*NR]) * ki[i+j*NR];
          pw = isqrt(pw >> mode_looks);
          if (d[32*l +: 32] !== 32'(pw)) bad($sformatf("line %0d sample %0d: amplitude %0d expected %0d", a, r, d[32*l +: 32], pw));
        end
      end
      if (last !== (beat == NP / 4 / nl - 1)) bad("out_last");
      beat++;
      if (beat == NP / 4 / nl) begin
        if (mode_slc == 1 && !exact) begin
          sum2 = $sqrt(sum2 / (2.0 * NP) / sigma2[k]); worst = worst / $sqrt(sigma2[k]);
          if (sum2 > rms_hi) rms_hi = sum2;
          if (sum2 < rms_lo) rms_lo = sum2;
          if (worst > worst_ratio) worst_ratio = worst;
          if (sum2 > 1.25) bad($sformatf("rms error %.3f of the prediction", sum2));
        end
        sum2 = 0.0; worst = 0.0; beat = 0; got_frames++; prev_out = end_out; end_out = now; ends.push_back(now);
        k = slot_q.pop_front();
      end
    end
  endtask

  always @(posedge ck) begin
    now++;
    if (rst) begin
      if (in_ready || cfg_ready) bad("ready during reset");
      slot_q.delete(); beat = 0; sum2 = 0.0; worst = 0.0; was_held = 1'b0;
    end else begin
      if (cfg_valid && cfg_ready && (sent != 0 || slot_q.size() != 0)) bad("configuration taken inside a frame");
      if (cfg_valid && in_ready && sent == 0 && slot_q.size() == 0) bad("sample taken before a waiting write");
      if (was_held && (!out_valid || {out_last, out_data} !== held)) bad("waiting beat changed");
      if (out_valid === 1'bx) bad("out_valid unknown");
      if (out_valid && out_ready) begin beat_in(out_data, out_last); last_out = now; end
      held = {out_last, out_data};
      was_held = out_valid && !out_ready;
      if (was_held) n_stall++;
      if (in_valid && !in_ready) n_low++;
      if (sat != '0) n_sat++;
    end
  end

  // configuration is possible exactly while no frame is inside; looked at between the clock edges, when both sides are settled
  always @(negedge ck) begin
    #1;
    if (cfg_ready !== (!rst && sent == 0 && slot_q.size() == 0)) bad("cfg_ready against the frames inside");
  end

  // ------------------------------------------------------------------------------------------------ drivers
  int gaps = 0, stalls = 0, hold = 0, sent = 0;
  always @(negedge ck) begin
    if (hold > 0) hold--;
    else if ($urandom_range(99) < stalls) hold = ($urandom_range(9) == 0) ? 40 : $urandom_range(3, 1);
    out_ready = hold == 0;
  end

  int patience, cpat;
  task automatic frame(input int k);
    logic ok;
    for (int i = 0; i < NP; i++) begin
      while ($urandom_range(99) < gaps) begin n_gap++; @(negedge ck); end
      in_valid = 1'b1; in_data = {16'(xi[k*NP+i]), 16'(xr[k*NP+i])};
      ok = 1'b0; patience = 0;
      while (!ok) begin
        @(posedge ck);
        ok = in_ready;
        if (ok && i == 0) begin slot_q.push_back(k); first_in = now; end
        if (ok) sent = (i + 1) % NP;
        patience++;
        if (patience > 20 * NP + 5000) begin bad("input blocked"); $display("FAIL: input blocked"); $finish; end
        @(negedge ck);
      end
      in_valid = 1'b0; in_data = $urandom;
    end
  endtask

  task automatic wr1(input int kind, input int index, input logic [35:0] d);
    logic ok;
    cfg_valid = 1'b1; cfg_addr = {4'(kind), 12'(index)}; cfg_data = d;
    ok = 1'b0; cpat = 0;
    while (!ok) begin
      @(posedge ck);
      ok = cfg_ready;
      cpat++;
      if (cpat > 40 * NP + 5000) begin bad("configuration blocked"); $display("FAIL: configuration blocked"); $finish; end
      @(negedge ck);
    end
    cfg_valid = 1'b0; cfg_addr = 16'($urandom); cfg_data = {4'($urandom), $urandom};
  endtask

  task automatic drain();
    int k;
    k = 0;
    while (slot_q.size() != 0 && k < 40 * NP + 5000) begin @(negedge ck); k++; end
    if (slot_q.size() != 0) begin bad("output missing"); slot_q.delete(); beat = 0; end
    repeat (4) @(negedge ck);
  endtask

  task automatic load_mode(input int slc, input int looks);
    wr1(0, 4, {4'($urandom), 29'($urandom), 1'(slc), 2'(looks)});
    mode_slc = slc; mode_looks = looks;
  endtask
  task automatic load_masks();
    for (int i = 0; i < 4; i++) wr1(0, i, 36'(mask[i]));
  endtask
  task automatic load_tables();
    for (int i = 0; i < NR; i++) wr1(1, i, {18'(hi[i]), 18'(hr[i])});
    for (int i = 0; i < 256; i++) wr1(2, i, 36'(cf[i]));
    for (int i = 0; i < NA; i++) begin
      wr1(3, i, {4'($urandom), base[i]}); wr1(4, i, {4'($urandom), slope[i]});
      wr1(5, i, {4'($urandom), p0[i]}); wr1(6, i, {4'($urandom), p1[i]}); wr1(7, i, {18'($urandom), 18'(amp[i])});
    end
    // addresses without a register, with data that would be seen
    for (int k = 0; k < 16; k++) begin
      if (k == 0) begin wr1(0, 5, '1); wr1(0, 16 + 4, '1); wr1(0, 2048, '1); end
      else if (k == 1) begin if (NR < 4096) wr1(1, NR + 1, '1); wr1(1, 2048 + 3, '1); end
      else if (k == 2) begin wr1(2, 256 + 3, '1); wr1(2, 2048 + 4, '1); end
      else if (k < 8) begin if (NA < 4096) begin wr1(k, NA + 2, '1); wr1(k, 2048 + (NA & 2047) + 1, '1); end end
      else wr1(k, $urandom_range(7), '1);
    end
  endtask

  // ------------------------------------------------------------------------------------------------ stimulus
  task automatic random_tables(input int how);
    real ph, m;
    for (int i = 0; i < NR; i++) begin
      ph = rnd(0.0, PI2); m = rnd(0.4, 1.3);
      hr[i] = int'(65536.0 * m * $cos(ph)); hi[i] = int'(65536.0 * m * $sin(ph));
    end
    for (int i = 0; i < 256; i++) cf[i] = int'(rnd(-36000.0, 36000.0));
    if (how == 0) for (int u = 0; u < 32; u++) cf[8*u+3+$urandom_range(1)] = $urandom_range(1) ? 131071 : -131072;
    for (int f = 0; f < NA; f++) begin
      case ((f + how) % 4)
        0: begin base[f] = int'(rnd(-3.0, 3.0) * 1048576.0); slope[f] = int'(rnd(-0.01, 0.01) * 1073741824.0); end
        1: begin base[f] = int'(rnd(-NR * 1.0, NR * 1.0) * 1048576.0); slope[f] = int'(rnd(-0.3, 0.3) * 1073741824.0); end
        2: begin base[f] = int'(rnd(0.0, NR * 1.0) * 1048576.0); slope[f] = int'(rnd(-1.99, 0.0) * 1073741824.0); end
        default: begin base[f] = int'(rnd(-NR * 1.0, 0.0) * 1048576.0); slope[f] = int'(rnd(0.0, 1.99) * 1073741824.0); end
      endcase
      p0[f] = $urandom; p1[f] = $urandom;
      amp[f] = int'(rnd(-1.0, 1.0) * 131071.0);
    end
    if (how == 1) begin                         // the ends of the ranges
      base[0] = 32'h7fffffff; slope[0] = 32'h7fffffff; base[1] = 32'h80000000; slope[1] = 32'h80000000;
      base[2] = 32'h80000000; slope[2] = 32'h7fffffff; base[3] = 32'h7fffffff; slope[3] = 32'h80000000;
      base[4] = 0; slope[4] = 0; base[5] = -(NR - 1) * 1048576; slope[5] = 0; base[6] = (NR - 1) * 1048576; slope[6] = 0;
    end
  endtask
  task automatic random_input(input int k, input int full);
    for (int i = 0; i < NP; i++) begin
      xr[k*NP+i] = int'($signed(16'($urandom))); xi[k*NP+i] = int'($signed(16'($urandom)));
      if (full != 0) begin xr[k*NP+i] = xr[k*NP+i] < 0 ? -32768 : 32767; xi[k*NP+i] = xi[k*NP+i] < 0 ? -32768 : 32767; end
    end
  endtask
  // Random shift masks; where the model finds a level near full scale, one more division is added.
  int n_fit;
  task automatic fit(input int k);
    for (int i = 0; i < 4; i++) mask[i] = $urandom & $urandom & (((i < 2) ? NR : NA) - 1);
    fit_now(k);
  endtask
  task automatic fit_now(input int k);
    model(k);
    for (n_fit = 0; n_fit < 200 && (over != '0 || over_h != '0); n_fit++) begin
      if (over[0]) mask[0] = more(mask[0], LR);
      else if (over_h[0]) begin
        if (mask[0] != NR - 1) mask[0] = more(mask[0], LR);
        else for (int i = 0; i < NR; i++) begin hr[i] = hr[i] / 2; hi[i] = hi[i] / 2; end
      end else if (over[1]) mask[1] = more(mask[1], LR);
      else if (over[2]) mask[2] = more(mask[2], LA);
      else if (over_h[1]) begin
        if (mask[2] != NA - 1) mask[2] = more(mask[2], LA);
        else mask[1] = more(mask[1], LR);
      end else if (mask[3] != NA - 1) mask[3] = more(mask[3], LA);
      else for (int i = 0; i < NA; i++) amp[i] = amp[i] / 2;
      model(k);
    end
    if (n_fit == 200) bad("no shift masks found");
  endtask
  function automatic int more(input int m, input int n);        // sets one of the zero bits
    int b;
    b = $urandom_range(n - 1);
    while ((m >> b) & 1 && m != (1 << n) - 1) b = (b + 1) % n;
    more = m | (1 << b);
  endfunction

  task automatic random_runs();
    for (int n = 0; n < NRAND; n++) begin
      random_tables(BRIEF ? 1 : n % 3);
      random_input(0, n % 4 == 3);
      fit(0);
      random_input(1, 0); random_input(2, 0);
      for (int k = 1; k < SLOTS; k++) begin
        model(k);
        for (int i = 0; i < 20 && (over != '0 || over_h != '0); i++) begin
          for (int j = 0; j < NP; j++) begin xr[k*NP+j] = xr[k*NP+j] * 3 / 4; xi[k*NP+j] = xi[k*NP+j] * 3 / 4; end
          model(k);
        end
      end
      load_tables(); load_masks(); load_mode(1, $urandom_range(3));
      @(negedge ck); sat_clr = 1'b1; @(negedge ck); sat_clr = 1'b0;
      gaps = (n % 3 == 1) ? 20 : 0; stalls = (n % 3 == 2) ? 30 : 0;
      for (int k = 0; k < SLOTS; k++) frame(k);
      // the same frames as amplitude; the write waits for the end of the last one
      for (int lk = 0; lk < (BRIEF ? 1 : 4); lk++) begin
        load_mode(0, BRIEF ? 3 : (lk + n) % 4);
        frame(lk % SLOTS);
        if (lk == n % 4 && !BRIEF) frame((lk + 1) % SLOTS);
      end
      drain();
      if (sat != '0) bad($sformatf("saturation flags %b without a cause", sat));
      $display("%0dx%0d configuration %0d: shift masks %h %h %h %h, noise %.2f, %0d errors", NR, NA, n, 12'(mask[0]), 12'(mask[1]), 12'(mask[2]), 12'(mask[3]), $sqrt(sigma2[0]), errs);
      $fflush;
      gaps = 0; stalls = 0;
    end
  endtask

  // full speed: the input never waits
  int life = 0, period = 0;                     // measured by stream(): clocks of a frame inside, clocks between frames
  task automatic stream();
    int low, t0, n;
    load_mode(1, 0);
    exact = 1;
    low = n_low; t0 = now;
    for (n = 0; n < 7; n++) frame(n % SLOTS);
    if (RATE == 0 && (n_low != low || now - t0 != 7 * NP)) bad($sformatf("input held for %0d clocks, %0d clocks for 7 frames", n_low - low, now - t0));
    if (RATE != 0) begin                        // two frames in turn differ, so the mean of eight
      t0 = now;
      for (n = 7; n < 15; n++) frame(n % SLOTS);
      if (now - t0 > 8 * RATE) bad($sformatf("%0d clocks for 8 frames", now - t0));
      $display("%0dx%0d: %0d clocks for 8 frames", NR, NA, now - t0);
    end
    t0 = first_in;
    drain();
    life = last_out - t0; period = last_out - prev_out;
    $fflush;
    $display("%0dx%0d: %0d clocks from the first sample to the last beat of a frame at full speed, input held %0d; %0d clocks between frames", NR, NA, life, n_low - low, period);
    exact = 0;
  endtask

  // Flags. Unit tables, then one thing too large. The input is constant or an impulse in one direction, so the image is known:
  // Doppler bin tone with the value (vr, vi) in the range bins of `where`; with pairs also bin tone + NA/2.
  int col = -1;                                 // one range bin, or -1 for all
  task automatic flat_tables();
    for (int i = 0; i < NR; i++) begin hr[i] = 65536; hi[i] = 0; end
    for (int i = 0; i < 256; i++) cf[i] = (i % 8 == 3) ? 65536 : 0;
    for (int f = 0; f < NA; f++) begin base[f] = 0; slope[f] = 0; p0[f] = 0; p1[f] = 0; amp[f] = 65536; end
    mask[0] = NR - 1; mask[1] = 0; mask[2] = NA - 1; mask[3] = 0;
    if (col >= 0) begin mask[0] = 0; mask[1] = NR - 1; end      // an impulse does not grow in the first transform
  endtask
  task automatic all_amp(input int v);
    for (int f = 0; f < NA; f++) amp[f] = v;
  endtask
  task automatic all_tap3(input int v);
    for (int i = 0; i < 256; i++) cf[i] = (i % 8 == 3) ? v : 0;
  endtask
  task automatic only_bin(input int f);         // the others look at samples outside the line
    for (int i = 0; i < NA; i++) if (i != f) base[i] = 2 * NR * 1048576;
  endtask
  // lines: 0 all, 1 line 0, 2 even ones, 3 all but line 0 one smaller;  sample 0 only with first
  task automatic fill(input int lines, input logic first, input int re, input int im);
    for (int a = 0; a < NA; a++)
      for (int r = 0; r < NR; r++) begin
        logic on;
        on = (lines == 0 || lines == 3 || (lines == 1 && a == 0) || (lines == 2 && a % 2 == 0)) && (col < 0 || r == col) && (!first || r == 0);
        xr[a*NR+r] = on ? re : 0;
        xi[a*NR+r] = on ? im : 0;
        if (on && lines == 3 && a == 0) begin
          if (re != 0) xr[r]--;
          if (im != 0) xi[r]--;
        end
      end
  endtask
  int n_case = 0;
  task automatic flag_case(input string what, input logic [3:0] want, input real vr, input real vi,
                           input int tone = 0, input logic pairs = 0, input logic halves = 0, input int looks = -1);
    real c, s;
    for (int a = 0; a < NA; a++) begin
      c = $cos(PI2 * ((tone * a) % NA) / NA); s = $sin(PI2 * ((tone * a) % NA) / NA);
      if (pairs) begin c = (a % 2 == 0) ? 2.0 * c : 0.0; s = (a % 2 == 0) ? 2.0 * s : 0.0; end
      for (int r = 0; r < NR; r++)
        if ((col < 0 || r == col) && (!halves || r % (NR / 2) == 0)) begin
          kr[a*NR+r] = int'(vr * c - vi * s); ki[a*NR+r] = int'(vr * s + vi * c);
        end else begin kr[a*NR+r] = 0; ki[a*NR+r] = 0; end
    end
    load_tables(); load_masks(); load_mode(looks < 0, looks < 0 ? 0 : looks);
    @(negedge ck); sat_clr = 1'b1; @(negedge ck); sat_clr = 1'b0;
    @(negedge ck);
    if (sat != '0) bad("flags not cleared");
    exact = 1; tol = 2;
    frame(0);
    drain();
    exact = 0; tol = 0;
    checks++; n_case++;
    if (sat !== want) bad($sformatf("%s: flags %b expected %b", what, sat, want));
  endtask
  // with sat_clr held each flag follows its cause: up for `clocks` clocks
  task automatic flag_clocks(input string what, input int clocks);
    int n0;
    sat_clr = 1'b1;
    @(negedge ck); @(negedge ck);
    n0 = n_sat; mode_slc = 2;
    frame(0);
    drain();
    checks++;
    if (n_sat - n0 != clocks) bad($sformatf("%s: flag up for %0d clocks, expected %0d", what, n_sat - n0, clocks));
    if (sat != '0) bad("flag up with sat_clr");
    sat_clr = 1'b0;
  endtask
  task automatic flags();
    real vr, vi;
    int  c, f, re, im;
    flat_tables(); fill(0, 0, 30000, -30000);
    flag_case("nothing too large", 4'b0000, 30000, -30000);
    // range compression: real part, then imaginary part
    for (c = 0; c < 2; c++) begin
      re = c ? 0 : 30000; im = c ? -30000 : 0;
      vr = c ? 0.0 : 8192.0; vi = c ? -8192.0 : 0.0;
      flat_tables(); all_amp(8192); mask[0] = 0; mask[1] = 1; fill(0, 0, re, im);
      flag_case("range FFT", 4'b0001, vr, vi);
      mask[0] = (NR - 1) & ~3;                  // 120000, times 1.5
      for (int i = 0; i < NR; i++) hr[i] = 100000;
      flag_case("reference", 4'b0001, vr, vi);
      if (c == 1) flag_clocks("reference", NA);
      // the even bins alone saturate, the last level divides
      flat_tables(); all_amp(8192); mask[0] = (1 << (LR - 4)) - 1; mask[1] = NR / 2; fill(0, 1, re, im);
      for (int i = 1; i < NR; i += 2) hr[i] = 0;
      flag_case("range inverse FFT", 4'b0001, vr, vi, 0, 0, 1);
      // 131071.84 fits into 22 bits, but not into the 18 of the memory
      flat_tables(); all_amp(8192); mask[0] = (NR - 1) & ~3; fill(0, 0, c ? 5000 : 32000, c ? 32000 : 5000);
      for (int i = 0; i < NR; i++) begin hr[i] = 67108; hi[i] = c ? 5 : -5; end
      flag_case("range output", 4'b0001, c ? 2558.7 : 16384.0, c ? 16384.0 : 2558.7);
    end
    for (int l = 0; l < 4; l++) begin
      c = l % 2; f = 5 * l;
      re = c ? 0 : 30000; im = c ? -30000 : 0;
      // azimuth FFT, output: one range bin of the lane
      col = 5 * l;
      flat_tables(); all_amp(8192); mask[2] = NA / 2; fill(2, 0, re, im);
      flag_case("azimuth FFT", 4'b0010, c ? 0.0 : 8192.0, c ? -8192.0 : 0.0, 0, 1);
      flat_tables(); all_amp(8192); mask[2] = (1 << (LA - 3)) - 1; fill(3, 0, c ? 0 : 16384, c ? 16384 : 0);
      flag_case("azimuth FFT to 18 bits", 4'b0010, c ? 0.0 : 16384.0, c ? 16384.0 : 0.0);
      flat_tables(); all_tap3(98304); fill(0, 0, re, im);
      flag_case("output", 4'b1000, c ? 0.0 : 32767.0, c ? -32768.0 : 0.0);
      if (l == 3) flag_clocks("output", NA);
      col = -1;
      // step 3: one Doppler bin of the lane, made by an impulse in line 0
      vr = c ? 0.0 : 16384.0; vi = c ? -16384.0 : 0.0;
      flat_tables(); mask[0] = (NR - 1) & ~3; mask[2] = 0; all_amp(8192); all_tap3(131071); only_bin(f); fill(1, 0, re, im);
      flag_case("interpolator", 4'b0100, vr, vi, f);
      all_amp(100000); all_tap3(65536); mask[3] = 7;
      flag_case("filter", 4'b0100, vr, vi, f);
      flat_tables(); mask[2] = 0; only_bin(f); amp[f] = -131072; p0[f] = c ? 32'hc0000000 : 32'h80000000; fill(1, 0, 10000, 0);
      flag_case("filter coefficient", 4'b0100, c ? 0.0 : 20000.0, c ? 20000.0 : 0.0, f);
    end
    for (c = 0; c < 2; c++) begin
      // bins 0 and NA/2 overflow at the first level, the last three divide
      flat_tables(); mask[0] = (NR - 1) & ~3; mask[2] = 0; all_amp(0); amp[0] = 65536; amp[NA/2] = 65536;
      mask[3] = 7 << (LA - 3); fill(1, 0, c ? 0 : 25000, c ? -25000 : 0);
      flag_case("azimuth inverse FFT", 4'b0010, c ? 0.0 : 8192.0, c ? -8192.0 : 0.0, 0, 1);
      // all taps at the maximum, 15 times full scale
      flat_tables(); mask[2] = (NA - 1) & ~3; all_amp(8192);
      for (int i = 0; i < 256; i++) cf[i] = 131071;
      fill(0, 0, c ? -30000 : 30000, c ? 30000 : -30000);
      flag_case("sum of eight", 4'b0100, c ? -16384.0 : 16384.0, c ? 16384.0 : -16384.0);
    end
    // largest power: eight looks of -32768 - 32768j
    flat_tables(); all_tap3(98304); fill(0, 0, -30000, -30000);
    flag_case("largest amplitude", 4'b1000, -32768.0, -32768.0, 0, 0, 0, 3);
    flat_tables(); fill(0, 0, 30000, 30000);
    flag_case("after all", 4'b0000, 30000, 30000);
  endtask

  // smallest input at the largest gain: no level divides, the LSB of the input is worth NR * NA
  task automatic small_input();
    int m;
    flat_tables();
    for (int i = 0; i < 4; i++) mask[i] = 0;
    m = 14000 / NP;
    for (int i = 0; i < NP; i++) begin xr[i] = int'($urandom_range(2 * m)) - m; xi[i] = int'($urandom_range(2 * m)) - m; end
    model(0);
    if (over != '0 || over_h != '0) bad("small input too large");
    load_tables(); load_masks(); load_mode(1, 0);
    frame(0);
    drain();
    if (sat != '0) bad("saturation with a small input");
  endtask

  // Raw samples pass the range transform between two blocks and meet H(0) there: one of them times H(0) is just too large.
  // The line itself has the sum -1 - j, so nothing in the image is.
  task automatic between_blocks();
    flat_tables();
    for (int i = 0; i < NR; i++) begin hr[i] = (i == 0) ? -131072 : 0; hi[i] = hr[i]; end
    mask[0] = 0;
    fill(0, 1, -32768, -32768);
    for (int a = 0; a < NA; a++) begin xr[a*NR+1] = 32767; xi[a*NR+1] = 32767; end
    flag_case("product between blocks", 4'b0000, 0.0, 4.0);
  endtask
  // The first frame after a reset in the middle of the transforms, 130000 + 130000j in the memory: turned by any angle, as a
  // twiddle factor left over from before the reset would do, that does not fit into its 18 bits. No flag may come up.
  task automatic full_after_reset();
    flat_tables(); all_amp(8192); mask[0] = (NR - 1) & ~3;
    for (int i = 0; i < SLOTS * NP; i++) begin xr[i] = 32500; xi[i] = 32500; end
    flag_case("full scale in the memory", 4'b0000, 16250.0, 16250.0);
    for (int d = 0; d < period; d += (SWEEP == 1) ? 5 : 85) begin
      mode_slc = 2;
      stream_for(life + d);
      pulse();
      in_valid = 1'b0;
      mode_slc = 1; exact = 1; tol = 2;
      frame(0);
      drain();
      exact = 0; tol = 0;
      checks++;
      if (sat != '0) bad($sformatf("flags %b in the first frame after a reset", sat));
    end
  endtask
  // The same with line 0 alone, and no level of the azimuth FFT divides. The memory shows line 0 before the first block begins, and
  // these values reach the output of the transform, turned by the factor left over, while no block is there.
  task automatic line_after_reset();
    flat_tables(); all_amp(8192); mask[0] = (NR - 1) & ~3; mask[2] = 0; mask[3] = NA - 1;
    fill(1, 0, 32500, 32500);
    for (int i = NP; i < SLOTS * NP; i++) begin xr[i] = xr[i-NP]; xi[i] = xi[i-NP]; end
    for (int i = 0; i < NP; i++) begin kr[i] = (i < NR) ? 16250 : 0; ki[i] = kr[i]; end
    load_tables(); load_masks(); load_mode(1, 0);
    @(negedge ck); sat_clr = 1'b1; @(negedge ck); sat_clr = 1'b0;
    for (int d = 0; d < period; d += (SWEEP == 1) ? 5 : 85) begin
      mode_slc = 2;
      stream_for(life + d);
      pulse();
      in_valid = 1'b0;
      mode_slc = 1; exact = 1; tol = 2;
      frame(0);
      drain();
      exact = 0; tol = 0;
      checks++;
      if (sat != '0) bad($sformatf("flags %b in the first frame of one line after a reset", sat));
    end
  endtask

  // ------------------------------------------------------------------------------------------------ point targets
  // Units: range in samples, azimuth in lines. A target at range R is seen in line a at d = sqrt(R^2 + (v (a - a0))^2); its echo
  // is a chirp of tp samples and rate kc delayed by d, with the carrier phase -F d (turns).
  localparam int  TARGETS = 5;
  localparam real TP = (NR >= 1024) ? 200.0 : 48.0, KC = 0.8 / TP;
  localparam real RS = (NR >= 1024) ? 20000.0 : 2000.0;                      // range of sample 0
  localparam real FC = (NR >= 1024) ? 5.0 : 2.0, VEL = 2.5;
  int ta [TARGETS], tr_ [TARGETS];
  task automatic echoes(input int k);
    real d, t, ph, s;
    ta[0] = NA / 2;     tr_[0] = NR / 2 - 20;
    ta[1] = NA / 2 + 3 * NA / 64 + 9; tr_[1] = NR / 2 + 11;
    ta[2] = NA / 3;     tr_[2] = 3;
    ta[3] = 2 * NA / 3; tr_[3] = NR - int'(TP) - NR / 32;
    ta[4] = NA / 4;     tr_[4] = NR / 3 + 30;
    for (int a = 0; a < NA; a++)
      for (int r = 0; r < NR; r++) begin sr[a*NR+r] = 0.0; si[a*NR+r] = 0.0; end
    for (int n = 0; n < TARGETS; n++)
      for (int a = 0; a < NA; a++) begin
        d = RS + tr_[n];
        d = $sqrt(d * d + VEL * VEL * (a - ta[n]) * (a - ta[n]));
        s = VEL * VEL * (a - ta[n]) / d * FC;
        if (s < 0.46 && s > -0.46)              // antenna beam
          for (int r = $rtoi(d - RS) + 1; r < d - RS + TP && r < NR; r++) begin
            t = r - (d - RS);
            ph = PI2 * (0.5 * KC * (t - TP / 2) * (t - TP / 2) - FC * d);
            sr[a*NR+r] += 5000.0 * $cos(ph); si[a*NR+r] += 5000.0 * $sin(ph);
          end
      end
    for (int i = 0; i < NP; i++) begin xr[k*NP+i] = int'(sr[i]); xi[k*NP+i] = int'(si[i]); end
  endtask
  task automatic radar_tables();
    real ph, x, f, dop, s, n0, m;
    for (int r = 0; r < NR; r++) begin
      ph = PI2 * 0.5 * KC * (r - TP / 2) * (r - TP / 2);
      wr[r] = (r < TP) ? $cos(ph) : 0.0; wi[r] = (r < TP) ? $sin(ph) : 0.0;
    end
    n0 = 0.0; mask[0] = 0;
    transform(NR, 0, n0);
    for (int r = 0; r < NR; r++) begin
      f = ((r < NR / 2) ? r : r - NR) * 1.0 / NR;
      m = (f < 0.4 && f > -0.4) ? (0.54 + 0.46 * $cos(PI2 * f / 0.8)) / $sqrt(TP / 0.8) : 0.0;
      hr[r] = int'(65536.0 * m * wr[r]); hi[r] = int'(-65536.0 * m * wi[r]);
    end
    for (int u = 0; u < 32; u++) begin
      s = 0.0;
      for (int pass = 0; pass < 2; pass++)
        for (int t = 0; t < 8; t++) begin
          x = t - 3 - u / 32.0;
          m = (x == 0.0) ? 1.0 : $sin(PI2 / 2 * x) / (PI2 / 2 * x);
          m = m * (0.5 + 0.5 * $cos(PI2 / 2 * x / 5.0));
          if (pass == 0) s += m; else cf[8*u+t] = int'(65536.0 * m / s);
        end
    end
    for (int i = 0; i < NA; i++) begin
      f = ((i < NA / 2) ? i : i - NA) * 1.0 / NA;
      dop = $sqrt(1.0 - (f / (FC * VEL)) * (f / (FC * VEL)));
      base[i]  = int'(RS * (1.0 / dop - 1.0) * 1048576.0);
      slope[i] = int'((1.0 / dop - 1.0) * 1073741824.0);
      x = FC * dop * RS; x = x - $floor(x); if (x >= 0.5) x = x - 1.0;
      p0[i] = int'(x * 4294967295.0);
      x = FC * dop; x = x - $floor(x); if (x >= 0.5) x = x - 1.0;
      p1[i] = int'(x * 4294967295.0);
      amp[i] = (f < 0.42 && f > -0.42) ? int'(65536.0 * (0.54 + 0.46 * $cos(PI2 * f / 0.84))) : 0;
    end
  endtask
  real peak [TARGETS];
  function automatic real power(input int a, input int r);
    power = (a < 0 || a >= NA || r < 0 || r >= NR) ? 0.0 : $itor(kr[a*NR+r]) * kr[a*NR+r] + $itor(ki[a*NR+r]) * ki[a*NR+r];
  endfunction
  task automatic scene();
    real m, side, first_peak;
    int  pa, pr, near, low;
    echoes(0);
    for (int mig = 1; mig >= ((NR >= 1024) ? 1 : 0); mig--) begin
      if (mig == 1) begin
        radar_tables();
        for (int i = 0; i < 4; i++) mask[i] = 0;
        if (NR >= 1024) begin                   // one pass of the model takes many minutes: start with masks that fit
          mask[0] = 'h120; mask[1] = 'h1ef; mask[2] = 'h151; mask[3] = 'h3ff;
        end
        fit_now(0);
        $display("%0dx%0d scene: shift masks %h %h %h %h after %0d steps", NR, NA, 12'(mask[0]), 12'(mask[1]), 12'(mask[2]), 12'(mask[3]), n_fit);
        $fflush;
      end else begin                            // everything as before, but no shifts
        for (int f = 0; f < NA; f++) begin base[f] = 0; slope[f] = 0; end
        model(0);
      end
      if (over != '0 || over_h != '0) bad("scene too large");
      load_tables(); load_masks(); load_mode(1, 0);
      @(negedge ck); sat_clr = 1'b1; @(negedge ck); sat_clr = 1'b0;
      low = n_low;
      frame(0);
      if (NR >= 1024) frame(0);                 // directly behind it, compared as well
      if (n_low != low) bad("input held in the scene");
      drain();
      if (sat != '0) bad("saturation in the scene");
      for (int n = 0; n < TARGETS; n++) begin
        m = 0.0; pa = 0; pr = 0;
        for (int a = ta[n] - 6; a <= ta[n] + 6; a++)
          for (int r = tr_[n] - 6; r <= tr_[n] + 6; r++)
            if (power(a, r) > m) begin m = power(a, r); pa = a; pr = r; end
        side = power(ta[n] - 4, tr_[n]);
        if (power(ta[n] + 4, tr_[n]) > side) side = power(ta[n] + 4, tr_[n]);
        if (power(ta[n], tr_[n] - 4) > side) side = power(ta[n], tr_[n] - 4);
        if (power(ta[n], tr_[n] + 4) > side) side = power(ta[n], tr_[n] + 4);
        $display("%0dx%0d target %0d line %0d sample %0d: peak %0d at %0d %0d, four pixels away %.1f dB%s", NR, NA, n, ta[n], tr_[n],
                 $rtoi($sqrt(m)), pa, pr, 10.0 * $log10((side + 1.0) / (m + 1.0)), mig ? "" : " (no migration correction)");
        checks++;
        if (mig == 1) begin
          peak[n] = m;
          if (pa != ta[n] || pr != tr_[n] || m < 1.0e6 || side * 100.0 > m) bad("target not in focus");
        end else if (m > 0.6 * peak[n]) bad(  // 0.44 by theory
          "migration correction makes no difference");
      end
      if (mig == 1) begin                       // nothing else in the image
        side = 0.0;
        for (int a = 0; a < NA; a++)
          for (int r = 0; r < NR; r++) if (power(a, r) > side) begin
            near = 0;
            for (int n = 0; n < TARGETS; n++)
              if ((a - ta[n]) * (a - ta[n]) <= 144 || (r - tr_[n]) * (r - tr_[n]) <= 144) near = 1;
            if (near == 0) side = power(a, r);
          end
        $display("%0dx%0d rest of the image %.1f dB below the first target", NR, NA, 10.0 * $log10(peak[0] / (side + 1.0)));
        if (side * 100.0 > peak[0]) bad("rest of the image too bright");
      end
    end
    if (NR < 1024) begin
      load_mode(0, 2);
      frame(0);
      drain();
    end
  endtask

  // ------------------------------------------------------------------------------------------------ resets
  // Frames 0 to 2 have been checked before; after a reset each has to come out the same again. The input runs at full speed.
  int si_ = 0, sk = 0;                          // next sample and frame of the stream
  task automatic stream_for(input int clocks);
    logic ok;
    for (int c = 0; c < clocks; c++) begin
      in_valid = 1'b1; in_data = {16'(xi[sk*NP+si_]), 16'(xr[sk*NP+si_])};
      @(posedge ck);
      ok = in_ready;
      if (ok) begin
        if (si_ == 0) slot_q.push_back(sk);
        si_++;
        sent = si_ % NP;
        if (si_ == NP) begin si_ = 0; sk = (sk + 1) % SLOTS; end
      end
      @(negedge ck);
    end
  endtask
  // one clock of reset with a sample and a write at the ports, which must both be lost
  task automatic pulse();
    rst = 1'b1; in_valid = 1'b1; in_data = $urandom; sent = 0; si_ = 0;
    cfg_valid = 1'b1; cfg_addr = 16'h0004; cfg_data = 36'(3 - 3 * mode_slc);
    @(negedge ck);
    rst = 1'b0; cfg_valid = 1'b0;
    if (out_valid) bad("beat after reset");
    n_rst++;
  endtask
  int n_rst = 0, min_frames = 1000, f0 = 0;
  int times [$];                                // end of each frame after a reset, the same after every one in a mode
  task automatic check_after(input int clocks); // the frames after a reset
    int t0;
    f0 = got_frames; t0 = now; ends.delete();
    stream_for(clocks);
    for (int i = 0; i < ends.size(); i++) begin
      checks++;
      if (i == times.size()) times.push_back(ends[i] - t0);
      else if (ends[i] - t0 != times[i]) bad($sformatf("frame %0d ends %0d clocks after a reset, before %0d", i, ends[i] - t0, times[i]));
    end
    for (int i = ends.size(); i < times.size(); i++)
      if (times[i] + 2 < clocks) bad($sformatf("frame %0d has not ended %0d clocks after a reset, before %0d", i, clocks, times[i]));
    if (got_frames - f0 < min_frames) min_frames = got_frames - f0;
  endtask
  task automatic sweep();
    exact = 1;
    // steady state: the distance from the last reset grows by one, over two frames, one in each half of the memory
    load_mode(0, 0);
    for (int d = 0; d < 2 * period && errs < 20; d += SWEEP) begin
      check_after(life + period + 10 + d);
      pulse();
    end
    check_after(life + period + 10);
    in_valid = 1'b0;
    pulse(); in_valid = 1'b0;
    if (times.size() < 3) bad("fewer than three frames after every reset");
    // filling up from the first sample on; y comes without the clocks of the root
    load_mode(1, 0);
    times.delete();
    for (int d = 1; d < life && errs < 20; d += 3 * SWEEP) begin
      stream_for(d); pulse();
      check_after(life + period + 10); pulse();
    end
    in_valid = 1'b0;
    if (min_frames < 2) bad("fewer than two frames after a reset");
    exact = 0;
  endtask

  // A reset finds nothing inside, one or two clocks long, with a sample and a write at the ports: the write must be lost.
  task automatic idle_resets();
    exact = 1;
    for (int n = 1; n <= 2; n++) begin
      load_mode(n - 1, 0);
      frame(0); drain();
      rst = 1'b1; in_valid = 1'b1; in_data = $urandom;
      cfg_valid = 1'b1; cfg_addr = 16'h0004; cfg_data = 36'(3 + 4 * (2 - n));
      repeat (n) @(negedge ck);
      rst = 1'b0; in_valid = 1'b0; cfg_valid = 1'b0; n_rst++;
      frame(0); drain();
    end
    exact = 0;
  endtask
  // Everything saturates when the reset comes: the flags have to be down in the next clock and to stay down.
  task automatic flag_resets();
    int n_up;
    n_up = 0;
    random_tables(0);
    for (int k = 0; k < SLOTS; k++) random_input(k, 1);
    for (int i = 0; i < 4; i++) mask[i] = 0;
    load_tables(); load_masks(); load_mode(1, 0);
    mode_slc = 2;
    for (int d = 1; d < life + 40; d += (SWEEP == 1) ? 17 : 170) begin
      stream_for(d + 40);
      if (sat == '1) n_up++;
      pulse();
      in_valid = 1'b0;
      for (int i = 0; i < life; i++) begin
        checks++;
        if (sat !== '0) bad("flag after reset");
        @(negedge ck);
      end
    end
    if (n_up == 0) bad("never all flags up at a reset");
  endtask

  // the transforms of the model against direct sums
  task automatic self_check();
    real xx [NM], xy [NM], a, b, noise;
    int  n;
    n = (NR < 64) ? NR : 64;
    for (int i = 0; i < 4; i++) mask[i] = 0;
    mask[0] = 5;
    for (int i = 0; i < n; i++) begin xx[i] = rnd(-1.0, 1.0); xy[i] = rnd(-1.0, 1.0); wr[i] = xx[i]; wi[i] = xy[i]; end
    noise = 0.0;
    transform(n, 0, noise);
    for (int k = 0; k < n; k++) begin
      a = 0.0; b = 0.0;
      for (int i = 0; i < n; i++) begin
        a += xx[i] * $cos(PI2 * i * k / n) + xy[i] * $sin(PI2 * i * k / n);
        b += xy[i] * $cos(PI2 * i * k / n) - xx[i] * $sin(PI2 * i * k / n);
      end
      a = a / 4.0 - wr[k]; b = b / 4.0 - wi[k];
      if (a * a + b * b > 1.0e-18) bad("transform of the model");
    end
  endtask

  initial begin
    done = 0; errs = 0; checks = 0; sum2 = 0.0; worst = 0.0;
    for (int i = 0; i < NM; i++) begin tc[i] = $cos(PI2 * i / NM); ts[i] = $sin(PI2 * i / NM); end
    self_check();
    @(negedge ck);
    rst = 1'b0;
    if (NRAND > 0) begin
      random_runs();
      if (!BRIEF) stream();
      if (SWEEP != 0) begin
        sweep();
        idle_resets();
        $display("%0dx%0d reset sweep done: %0d resets, at least %0d frames checked after each", NR, NA, n_rst, min_frames);
        $fflush;
      end
      if (SWEEP != 0) flag_resets();
      if (!BRIEF && FLAGS) begin flags(); small_input(); between_blocks(); end
      if (SWEEP != 0) begin full_after_reset(); line_after_reset(); end
      if (NRAND >= 3 && (n_gap == 0 || n_stall == 0)) bad("case never reached");
    end
    if (SCENE) scene();
    $display("%0dx%0d: %0d checks, %0d errors, %0d frames; error against prediction: rms %.3f to %.3f, largest %.2f", NR, NA,
             checks, errs, got_frames, rms_lo, rms_hi, worst_ratio);
    $fflush;
    done = 1;
  end
endmodule

module tb_sar_rda #(parameter bit EXTENDED = 0, parameter bit FULL_SIZE = 0);
  logic clk = 1'b0;
  always #5 clk = ~clk;
  localparam int T = FULL_SIZE ? 1 : EXTENDED ? 6 : 2;
  logic [T-1:0] done;
  int errs [T];
  int checks [T];
  if (FULL_SIZE) begin : g_full
    sar_test #(.NRAND(0), .SCENE(1), .NR(1024), .NA(1024)) t0 (.clk(clk), .done(done[0]), .errs(errs[0]), .checks(checks[0]));
  end else if (EXTENDED) begin : g_ext
    sar_test #(.NR(16), .NA(16), .NRAND(9), .SWEEP(1), .RATE(336)) t0 (.clk(clk), .done(done[0]), .errs(errs[0]), .checks(checks[0]));
    sar_test #(.NR(64), .NA(32), .NRAND(9)) t1 (.clk(clk), .done(done[1]), .errs(errs[1]), .checks(checks[1]));
    sar_test #(.NR(16), .NA(4096), .NRAND(1), .BRIEF(1)) t2 (.clk(clk), .done(done[2]), .errs(errs[2]), .checks(checks[2]));
    sar_test #(.NR(1024), .NA(16), .NRAND(1), .BRIEF(1)) t3 (.clk(clk), .done(done[3]), .errs(errs[3]), .checks(checks[3]));
    sar_test #(.NR(256), .NA(256), .NRAND(0), .SCENE(1)) t4 (.clk(clk), .done(done[4]), .errs(errs[4]), .checks(checks[4]));
    sar_test #(.NR(32), .NA(64), .NRAND(3)) t5 (.clk(clk), .done(done[5]), .errs(errs[5]), .checks(checks[5]));
  end else begin : g_short
    sar_test #(.NR(16), .NA(16), .NRAND(4), .SWEEP(29), .RATE(336)) t0 (.clk(clk), .done(done[0]), .errs(errs[0]), .checks(checks[0]));
    sar_test #(.NR(64), .NA(32), .NRAND(1), .FLAGS(0)) t1 (.clk(clk), .done(done[1]), .errs(errs[1]), .checks(checks[1]));
  end
  int re [3];
  int rc [3];
  round_test #(.IW(12), .SH(4), .OW(6)) r0 (.errs(re[0]), .checks(rc[0]));
  round_test #(.IW(11), .SH(1), .OW(10)) r1 (.errs(re[1]), .checks(rc[1]));
  round_test #(.IW(14), .SH(6), .OW(8)) r2 (.errs(re[2]), .checks(rc[2]));
  initial begin
    int e, c;
    wait (&done);
    e = re[0] + re[1] + re[2]; c = rc[0] + rc[1] + rc[2];
    for (int i = 0; i < T; i++) begin e += errs[i]; c += checks[i]; end
    if (e == 0) $display("PASS: %0d checks", c);
    else $display("FAIL: %0d errors", e);
    $finish;
  end
endmodule
