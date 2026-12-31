// sar_rda: synthetic aperture radar image formation, range-Doppler algorithm for stripmap data.
//
// A frame is NA pulses (lines) of NR complex range samples. With x(a, r) the input, a = 0..NA-1, r = 0..NR-1:
//   1. range compression of each line:  s(a, .) = IDFT_NR( DFT_NR(x(a, .)) * H )             H: loaded table
//   2. azimuth DFT of each range bin:   S(f, r) = DFT_NA( s(., r) )                         f: Doppler bin
//   3. range cell migration correction and azimuth filter of each Doppler bin:
//        n + u/32 = r + base(f) + r * slope(f), rounded to 1/32 of a sample (upwards at the middle); n integer, u = 0..31
//        T(f, r)  = sum(t = 0..7) c(u, t) * S(f, n - 3 + t),  samples outside 0..NR-1 count as zero
//        Y(f, r)  = T(f, r) * amp(f) * exp(j 2 pi (p0(f) + r * p1(f)))
//   4. azimuth inverse DFT:             y(a, r) = IDFT_NA( Y(., r) )
//   5. output of y itself or of its amplitude, averaged over 1, 2, 4 or 8 successive lines (looks).
// All geometry (chirp, windows, hyperbolic range history, Doppler centroid) is in the tables, which the host computes.
//
//   sar_range     one lane: line buffer, FFT, reference, reorder, inverse FFT
//   sar_corner    corner-turn memory for two frames; four samples per clock along a line or across four lines
//   sar_azimuth   four lanes: passes A (azimuth FFT), B (step 3), C (inverse FFT) over a frame, A and B in place
//   sar_rcmc      step 3 for one lane
//   sar_out       output buffer, amplitude, looks
//
// Interface (synchronous, active-high reset; valid/ready, data moves when both are high)
//   in_*    one sample {im, re} per clock, 16 bits each, lines in order, r counts first. No frame marks: a frame is
//           NR * NA samples, the first one after reset begins a frame.
//   out_*   NA beats for r = 0..3, then for r = 4..7 and so on; a counts within them (NA / looks beats with looks).
//           Lane l = r % 4 is in bits 32 l +: 32: {im, re}, 16 bits each, or the amplitude, 16 bits unsigned, zeros above.
//           out_last marks the last beat of a frame.
//   cfg_*   tables and settings. Taken only while no frame is inside, that is between the last output beat of a frame
//           and the first input sample of the next; a waiting write goes first, and in_ready is low for it.
//           cfg_addr = {kind[3:0], index[11:0]}
//             kind 0  index 0: shift mask of the range FFT, 1: range inverse FFT, 2: azimuth FFT, 3: azimuth inverse
//                     FFT; 4: {slc, log2 of the looks (2 bits)}; slc = 1 gives y itself and ignores the looks
//             kind 1  H(index), index = 0..NR-1                      {im, re}, 18 bits each, 16 of them fraction
//             kind 2  c(u, t), index = 8 u + t                       18 bits, 16 fraction
//             kind 3  base(index), index = f = 0..NA-1               32 bits, 20 fraction, in samples
//             kind 4  slope(f)                                       32 bits, 30 fraction
//             kind 5  p0(f)       kind 6  p1(f)                      32 bits, all fraction, in turns
//             kind 7  amp(f)                                         18 bits, 16 fraction
//           All but p0 and p1 are signed. Other addresses are accepted and ignored. Tables and settings survive reset; after
//           power-up everything has to be written once.
//   sat     sticky saturation flags: 0 range compression, 1 azimuth FFTs, 2 step 3, 3 output rounding to 16 bits.
//           sat_clr clears them; a saturation in the same clock wins.
// in_ready and cfg_ready are low during reset. Reset drops all frames inside and clears the flags.
//
// Number formats. The FFTs work on 22 bits, 4 of them below the LSB of the input. Bit b of a shift mask divides by two after
// butterfly level b (b = 0 first); without it the level saturates if needed. The corner-turn memory holds 18 bits with
// the LSB of the input. With all masks 0 the gain is that of the sums above without the factor 1/N of an inverse DFT.
// Results are rounded to nearest, ties to even. Twiddle factors and the phase factor have 16 fraction bits; the phase is
// rounded to 1/4096 turn. Amplitude = floor(sqrt(floor(mean of re^2 + im^2))).
//
// Throughput: the three passes need 3/4 of the time in which a frame comes in, and the latencies have to fit into the rest.
// With NR and NA of 32 or more (one of them at least 64) they do: one sample per clock, in_ready stays high as long as the
// output is not held up. Narrower frames can take longer than NR * NA clocks: 31 % at 16 x 16, 10 % at 64 x 16 (NR x NA), 7 % at
// 16 x 64, 4 % at 256 x 16.
//
// Parameters: NR = 16..1024, NA = 16..4096, powers of two.

package sar_pkg;
  // cos and sin of 2 pi k / m, 16 fraction bits, 0 <= k < m / 4, m a power of two up to 2^29
  function automatic logic [35:0] cossin(input longint k, input longint m);
    longint a, x, x2, c, s, t;
    logic upper;
    a     = (k << 32) / m;                                   // turns, 32 fraction bits
    upper = a > (64'sd1 << 29);
    if (upper) a = (64'sd1 << 30) - a;                       // distance from the nearest axis
    x   = (a * 64'sd6746518852) >>> 32;                      // radians, 30 fraction bits
    x2  = (x * x) >>> 30;
    c   = 64'sd1 << 30;
    s   = 64'sd1 << 30;
    for (int i = 4; i > 0; i--) begin
      c = (64'sd1 << 30) - ((x2 * c) >>> 30) / (2 * i * (2 * i - 1));
      s = (64'sd1 << 30) - ((x2 * s) >>> 30) / (2 * i * (2 * i + 1));
    end
    s = (x * s) >>> 30;
    c = (c + 8192) >>> 14;
    s = (s + 8192) >>> 14;
    if (upper) begin t = c; c = s; s = t; end
    cossin = {18'(c), 18'(s)};
  endfunction
endpackage

// ---------------------------------------------------------------------------------------------------------------------
// Drops SH low bits (nearest, ties to even) and saturates to OW bits. Combinational.
module sar_round #(parameter int IW = 24, SH = 4, OW = 18) (
  input  logic signed [IW-1:0] x,
  output logic signed [OW-1:0] y,
  output logic                 sat
);
  logic signed [IW-SH:0] q;
  logic                  up;
  if (SH == 1) begin : g_one
    assign up = x[0] & x[1];
  end else begin : g_more
    assign up = x[SH-1] & (x[SH] | (|x[SH-2:0]));
  end
  assign q   = (IW-SH+1)'($signed(x[IW-1:SH])) + $signed({{IW-SH{1'b0}}, up});
  assign sat = (q[IW-SH:OW-1] != {IW-SH-OW+2{q[IW-SH]}});
  assign y   = sat ? {q[IW-SH], {OW-1{~q[IW-SH]}}} : q[OW-1:0];
endmodule

// Complex product a * b, SH fraction bits dropped. Four clocks.
module sar_cmul #(parameter int AW = 22, BW = 18, SH = 16, OW = 22) (
  input  logic               clk,
  input  logic [1:0][AW-1:0] a,                 // [0] real, [1] imaginary, as everywhere here
  input  logic [1:0][BW-1:0] b,
  output logic [1:0][OW-1:0] y,
  output logic               sat
);
  logic signed [AW-1:0]    ar, ai;
  logic signed [BW-1:0]    br, bi;
  logic signed [AW+BW-1:0] rr, ii, ri, ir;
  logic signed [AW+BW:0]   sr, si;
  logic signed [OW-1:0]    qr, qi;
  logic                    tr, ti;
  always_ff @(posedge clk) begin
    ar <= a[0]; ai <= a[1]; br <= b[0]; bi <= b[1];
    rr <= ar * br; ii <= ai * bi; ri <= ar * bi; ir <= ai * br;
    sr <= rr - ii; si <= ri + ir;
    y[0] <= qr; y[1] <= qi; sat <= tr | ti;
  end
  sar_round #(.IW(AW+BW+1), .SH(SH), .OW(OW)) u_r (.x(sr), .y(qr), .sat(tr));
  sar_round #(.IW(AW+BW+1), .SH(SH), .OW(OW)) u_i (.x(si), .y(qi), .sat(ti));
endmodule

// Blocks of 2^LN samples are marked by a pulse with their first sample. act: a sample of a block is here, idx: which one.
module sar_run #(parameter int LN = 10) (
  input  logic          clk, rst,
  input  logic          start,
  output logic          act,
  output logic [LN-1:0] idx
);
  logic          run;
  logic [LN-1:0] nxt;
  assign act = start | run;
  assign idx = start ? '0 : nxt;
  always_ff @(posedge clk) begin
    if (act) begin
      nxt <= idx + 1'b1;
      run <= !(&idx);
    end
    if (rst) run <= 1'b0;
  end
endmodule

// Delay of N clocks for a start pulse, cleared by reset.
module sar_delay #(parameter int N = 4) (
  input  logic clk, rst, d,
  output logic q
);
  logic [N-1:0] sr;
  always_ff @(posedge clk) sr <= rst ? '0 : N'({sr, d});
  assign q = sr[N-1];
endmodule

// ---------------------------------------------------------------------------------------------------------------------
// Pipeline FFT, radix 2^2 with single-path delay feedback, L lanes with one control. Natural order in, bit-reversed out.
// Blocks may follow each other directly or after any gap: data moves in every clock, and between blocks a butterfly
// stores its input and lets the last differences out, as it does in the first half of a round.
// ---------------------------------------------------------------------------------------------------------------------
module sar_bf #(parameter int LN = 10, LD = 9, W = 22, L = 1, ROT = 0) (
  input  logic                     clk, rst,
  input  logic                     shift,
  input  logic                     is,
  input  logic [L-1:0][1:0][W-1:0] x,
  output logic                     os,          // three clocks and 2^LD samples after is
  output logic [L-1:0][1:0][W-1:0] y,
  output logic                     sat          // of y, also between blocks
);
  localparam int D = 1 << LD;
  logic                    act, r1, sel, rot, s2;
  logic [LN-1:0]           idx, c1;
  logic [L-1:0][1:0][W:0]  fb, wr;
  logic [L-1:0][1:0]       st;

  sar_run #(.LN(LN)) u_run (.clk(clk), .rst(rst), .start(is), .act(act), .idx(idx));
  if (ROT != 0) begin : g_rot                   // lower input of the second half times -j
    assign rot = act & (&idx[LD+1:LD]);
  end else begin : g_plain
    assign rot = 1'b0;
  end
  assign sel = r1 & c1[LD];

  always_ff @(posedge clk) begin
    c1 <= idx;
    r1 <= act & !rst;
    s2 <= r1 & (c1 == LN'(D)) & !rst;
    os <= s2 & !rst;
  end

  // what was written D clocks ago
  if (LD >= 4) begin : g_ram
    logic [L*2*(W+1)-1:0] mem [D];
    logic [LD-1:0]        p;
    always_ff @(posedge clk) begin
      p  <= rst ? '0 : p + 1'b1;
      fb <= mem[LD'(p + 1'b1)];
      mem[p] <= wr;
    end
  end else begin : g_reg
    logic [D-1:0][L*2*(W+1)-1:0] sr;
    if (D == 1) begin : g_1
      always_ff @(posedge clk) sr <= wr;
    end else begin : g_n
      always_ff @(posedge clk) sr <= {sr[D-2:0], wr};
    end
    assign fb = sr[D-1];
  end

  for (genvar l = 0; l < L; l++) begin : g_lane
    for (genvar c = 0; c < 2; c++) begin : g_c
      logic signed [W-1:0] straight, other;
      logic signed [W:0]   xs, fs, us, turned;  // xs, us: registers
      logic signed [W-1:0] half;
      logic                hs, ov;
      assign straight = x[l][c];
      assign other    = x[l][1-c];
      assign turned   = (c == 0) ? (W+1)'(other) : -(W+1)'(other);    // -j (a + jb) = b - ja
      assign fs = fb[l][c];
      assign wr[l][c] = sel ? fs - xs : xs;
      always_ff @(posedge clk) begin
        xs <= rot ? turned : (W+1)'(straight);
        us <= sel ? fs + xs : fs;
      end
      assign ov = us[W] ^ us[W-1];
      sar_round #(.IW(W+1), .SH(1), .OW(W)) u_half (.x(us), .y(half), .sat(hs));
      always_ff @(posedge clk) begin
        y[l][c]  <= shift ? half : ov ? {us[W], {W-1{~us[W]}}} : us[W-1:0];
        st[l][c] <= shift ? hs : ov;
      end
    end
  end
  assign sat = |st;
endmodule

// Twiddle factors behind a pair of butterflies, for sub-blocks of 2^LM samples. Six clocks.
module sar_twiddle #(parameter int LN = 10, LM = 10, W = 22, L = 1) (
  input  logic                     clk, rst,
  input  logic                     is,
  input  logic [L-1:0][1:0][W-1:0] x,
  output logic                     os,
  output logic [L-1:0][1:0][W-1:0] y,
  output logic                     sat
);
  localparam int M = 1 << LM;
  logic                     act;
  logic [LN-1:0]            idx;
  logic [LM-1:0]            e, k1, k2;
  logic [35:0]              rom [M];
  logic [1:0][17:0]         w;
  logic [L-1:0][1:0][W-1:0] d1, d2;
  logic [L-1:0]             st;
  initial begin                                  // exp(-j 2 pi k / M): {im, re}
    logic [17:0] c, s;
    for (int k = 0; k < M / 4; k++) begin
      {c, s} = sar_pkg::cossin(longint'(k), longint'(M));
      rom[k]         = {-s, c};
      rom[k + M/4]   = {-c, -s};
      rom[k + M/2]   = {s, -c};
      rom[k + 3*M/4] = {c, s};
    end
  end

  sar_run #(.LN(LN)) u_run (.clk(clk), .rst(rst), .start(is), .act(act), .idx(idx));
  // quarter q of a sub-block has the factor W_M^(k q'), q' = q with its two bits exchanged
  assign k1 = idx[LM-2] ? '0 : LM'(idx[LM-3:0]);
  assign k2 = LM'(idx[LM-3:0]);
  always_ff @(posedge clk) begin
    e  <= (idx[LM-1] ? k2 : '0) + (idx[LM-2] ? LM'({k2, 1'b0}) : '0);
    w  <= rom[e];
    d1 <= x;
    d2 <= d1;
  end
  for (genvar l = 0; l < L; l++) begin : g_lane
    sar_cmul #(.AW(W), .BW(18), .SH(16), .OW(W)) u_mul (.clk(clk), .a(d2[l]), .b(w), .y(y[l]), .sat(st[l]));
  end
  assign sat = |st;
  sar_delay #(.N(6)) u_s (.clk(clk), .rst(rst), .d(is), .q(os));
endmodule

module sar_fft #(parameter int LN = 10, W = 22, L = 1) (
  input  logic                     clk, rst,
  input  logic [LN-1:0]            shift,
  input  logic                     is,
  input  logic [L-1:0][1:0][W-1:0] x,
  output logic                     os,
  output logic [L-1:0][1:0][W-1:0] y,
  output logic                     sat          // some value inside a block was saturated
);
  logic [LN-1:0] any;
  for (genvar k = 0; k < LN; k++) begin : g_level
    logic                     si, sb, so, act, bad, wrong;
    logic [L-1:0][1:0][W-1:0] di, db, d_o;      // before the butterfly, behind it, behind the twiddle factors
    logic [LN-1:0]            unused;
    if (k == 0) begin : g_in
      assign si = is;
      assign di = x;
    end else begin : g_chain
      assign si = g_level[k-1].so;
      assign di = g_level[k-1].d_o;
    end
    sar_bf #(.LN(LN), .LD(LN-1-k), .W(W), .L(L), .ROT(k % 2)) u_bf (
      .clk(clk), .rst(rst), .shift(shift[k]), .is(si), .x(di), .os(sb), .y(db), .sat(bad));
    sar_run #(.LN(LN)) u_a (.clk(clk), .rst(rst), .start(sb), .act(act), .idx(unused));
    if (k % 2 == 1 && k < LN - 1) begin : g_tw
      logic          acto, bado;
      logic [LN-1:0] unused_o;
      sar_twiddle #(.LN(LN), .LM(LN+1-k), .W(W), .L(L)) u_tw (
        .clk(clk), .rst(rst), .is(sb), .x(db), .os(so), .y(d_o), .sat(bado));
      sar_run #(.LN(LN)) u_t (.clk(clk), .rst(rst), .start(so), .act(acto), .idx(unused_o));
      assign wrong = (bad & act) | (bado & acto);
    end else begin : g_wire
      assign so    = sb;
      assign d_o   = db;
      assign wrong = bad & act;
    end
    assign any[k] = wrong;
  end
  assign os = g_level[LN-1].so;
  assign y  = g_level[LN-1].d_o;
  always_ff @(posedge clk) sat <= !rst && (|any);
endmodule

// ---------------------------------------------------------------------------------------------------------------------
// Range compression. Collects a line, then sends it through in 2^LR successive clocks, so gaps at the input do not matter.
// ---------------------------------------------------------------------------------------------------------------------
module sar_range #(parameter int LR = 10, LA = 10) (
  input  logic             clk, rst,
  input  logic [LR-1:0]    shift_f, shift_i,
  input  logic             h_we,                // reference table
  input  logic [LR-1:0]    h_addr,
  input  logic [35:0]      h_data,
  input  logic             in_valid,
  output logic             in_room,
  input  logic [31:0]      in_data,
  input  logic             frame_free,          // the memory for the next frame may be written
  output logic             frame_start,         // it has been taken
  output logic             wv,                  // compressed sample
  output logic [LA-1:0]    wa,
  output logic [LR-1:0]    wr,
  output logic [35:0]      wd,
  output logic             frame_done,          // the last sample of a frame was written
  output logic             sat
);
  localparam int NR = 1 << LR;
  function automatic logic [LR-1:0] rev(input logic [LR-1:0] v);
    for (int i = 0; i < LR; i++) rev[i] = v[LR-1-i];
  endfunction

  // line buffer, two halves
  logic [31:0]     lmem [2*NR];
  logic [31:0]     lq;
  logic [LR:0]     wp;
  logic [1:0]      full;
  logic            rh, run, go, first;
  logic [LR-1:0]   rc, ra;
  logic [LA-1:0]   line;
  assign in_room = !full[wp[LR]];
  assign go = full[rh] && (!run || (&rc)) && (line != '0 || frame_free);
  assign ra = go ? '0 : rc + 1'b1;
  assign frame_start = go && line == '0;
  always_ff @(posedge clk) begin
    if (in_valid) lmem[wp] <= in_data;
    lq    <= lmem[{go ? rh : !rh, ra}];         // rh moves on with go
    first <= go & !rst;
    rc    <= ra;
    if (in_valid) begin
      wp <= wp + 1'b1;
      if (&wp[LR-1:0]) full[wp[LR]] <= 1'b1;
    end
    if (go) begin
      full[rh] <= 1'b0;
      rh   <= !rh;
      line <= line + 1'b1;
    end
    run <= go | (run & !(&rc));
    if (rst) begin
      wp <= '0; full <= '0; rh <= 1'b0; line <= '0; run <= 1'b0;
    end
  end

  // forward transform and reference
  logic [0:0][1:0][21:0] x, fy, iy;
  logic                  fs, fbad, mact, mbad, ms, is, ibad;
  logic [LR-1:0]         fi, mi;
  logic                  fact;
  logic [1:0][21:0]      f1, m;
  logic [35:0]           hmem [NR];
  logic [1:0][17:0]      h;
  assign x[0][0] = 22'($signed({lq[15:0], 4'b0}));
  assign x[0][1] = 22'($signed({lq[31:16], 4'b0}));
  sar_fft #(.LN(LR), .W(22), .L(1)) u_fft (
    .clk(clk), .rst(rst), .shift(shift_f), .is(first), .x(x), .os(fs), .y(fy), .sat(fbad));
  sar_run #(.LN(LR)) u_f (.clk(clk), .rst(rst), .start(fs), .act(fact), .idx(fi));
  always_ff @(posedge clk) begin
    if (h_we) hmem[h_addr] <= h_data;
    h  <= hmem[rev(fi)];
    f1 <= fy[0];
  end
  sar_cmul #(.AW(22), .BW(18), .SH(16), .OW(22)) u_ref (.clk(clk), .a(f1), .b(h), .y(m), .sat(mbad));
  sar_delay #(.N(5)) u_ms (.clk(clk), .rst(rst), .d(fs), .q(ms));
  sar_run #(.LN(LR)) u_m (.clk(clk), .rst(rst), .start(ms), .act(mact), .idx(mi));

  // bit-reversed to natural order, two halves; the inverse transform is the forward one with real and imaginary exchanged
  logic [43:0]           omem [2*NR];
  logic [43:0]           oq;
  logic                  oh, os0, oact;
  logic [LR-1:0]         oi;
  always_ff @(posedge clk) begin
    if (mact) omem[{oh, rev(mi)}] <= m;
    if (mact && (&mi)) oh <= !oh;
    os0 <= mact & (&mi) & !rst;
    oq  <= omem[{!oh, oi}];
    is  <= os0 & !rst;
    if (rst) oh <= 1'b0;
  end
  sar_run #(.LN(LR)) u_o (.clk(clk), .rst(rst), .start(os0), .act(oact), .idx(oi));
  logic [0:0][1:0][21:0] ix;
  assign ix[0][0] = oq[43:22];
  assign ix[0][1] = oq[21:0];
  logic                  ys, yact;
  logic [LR-1:0]         yi;
  sar_fft #(.LN(LR), .W(22), .L(1)) u_ifft (
    .clk(clk), .rst(rst), .shift(shift_i), .is(is), .x(ix), .os(ys), .y(iy), .sat(ibad));
  sar_run #(.LN(LR)) u_y (.clk(clk), .rst(rst), .start(ys), .act(yact), .idx(yi));

  logic signed [21:0] yre, yim;
  logic signed [17:0] qre, qim;
  logic               tre, tim;
  logic [LA-1:0]      wline;
  assign yre = iy[0][1];
  assign yim = iy[0][0];
  sar_round #(.IW(22), .SH(4), .OW(18)) u_r (.x(yre), .y(qre), .sat(tre));
  sar_round #(.IW(22), .SH(4), .OW(18)) u_i (.x(yim), .y(qim), .sat(tim));
  always_ff @(posedge clk) begin
    wv <= yact & !rst;
    wr <= rev(yi);
    wa <= wline;
    wd <= {qim, qre};
    frame_done <= yact & (&yi) & (&wline) & !rst;
    if (yact && (&yi)) wline <= wline + 1'b1;
    sat <= !rst && (fbad || ibad || (mbad && mact) || ((tre || tim) && yact));
    if (rst) wline <= '0;
  end
endmodule

// ---------------------------------------------------------------------------------------------------------------------
// Corner-turn memory: two frames, each in four banks with one write and one read port. Sample (a, r) is in bank (a + r) % 4 at
// {a, r / 4}, so four neighbours in either direction are in different banks. The range side writes single samples into
// one frame, the azimuth side reads and writes groups of four in the other:
//   row = 0: samples (i, 4 g + lane)      row = 1: samples (4 g + lane, i)
// Four clocks from address to data.
// ---------------------------------------------------------------------------------------------------------------------
module sar_corner #(parameter int LR = 10, LA = 10, LG = 8, LM = 10) (
  input  logic             clk,
  input  logic             sv, sframe,          // range side
  input  logic [LA-1:0]    sa,
  input  logic [LR-1:0]    sr,
  input  logic [35:0]      sd,
  input  logic             busy,                // azimuth side: works on `frame`, no writing from the range side there
  input  logic             frame, row,
  input  logic [LG-1:0]    rg,
  input  logic [LM-1:0]    ri,
  output logic [3:0][35:0] rd,
  input  logic             wv,
  input  logic [LG-1:0]    wg,
  input  logic [LM-1:0]    wi,
  input  logic [3:0][35:0] wd
);
  localparam int AW = LA + LR - 2;
  logic [3:0][35:0]      q2;
  logic [2:0][1:0]       rot;                   // ri % 4 on its way with the data
  always_ff @(posedge clk) rot <= {rot[1:0], ri[1:0]};

  for (genvar b = 0; b < 4; b++) begin : g_bank
    logic [1:0]    rl, wl, sb;                  // lane whose sample is in this bank
    logic [AW-1:0] ra, wa, sadr;
    logic          wv1, sv1, sf1;
    logic [35:0]   wd1, sd1;
    assign rl = 2'(b) - ri[1:0];
    assign wl = 2'(b) - wi[1:0];
    assign sb = sa[1:0] + sr[1:0];
    always_ff @(posedge clk) begin
      ra   <= row ? {(LA-2)'(rg), rl, (LR-2)'(ri[LM-1:2])} : {LA'(ri), (LR-2)'(rg)};
      wa   <= row ? {(LA-2)'(wg), wl, (LR-2)'(wi[LM-1:2])} : {LA'(wi), (LR-2)'(wg)};
      wv1  <= wv;
      wd1  <= wd[wl];
      sv1  <= sv && sb == 2'(b);
      sf1  <= sframe;
      sadr <= {sa, sr[LR-1:2]};
      sd1  <= sd;
    end
    logic [1:0][35:0] q;
    for (genvar f = 0; f < 2; f++) begin : g_frame
      logic [35:0]   mem [1 << AW];
      logic          own, we;
      logic [AW-1:0] adr;
      logic [35:0]   d;
      assign own = busy && frame == 1'(f);
      assign we  = own ? wv1 : sv1 && sf1 == 1'(f);
      assign adr = own ? wa : sadr;
      assign d   = own ? wd1 : sd1;
      always_ff @(posedge clk) begin
        if (we) mem[adr] <= d;
        q[f] <= mem[ra];
      end
    end
    always_ff @(posedge clk) q2[b] <= q[frame];
  end
  for (genvar l = 0; l < 4; l++) begin : g_lane
    logic [1:0] from;
    assign from = 2'(l) + rot[2];
    always_ff @(posedge clk) rd[l] <= q2[from];
  end
endmodule

// ---------------------------------------------------------------------------------------------------------------------
// Range cell migration correction and azimuth filter of one lane, which has the Doppler bins f = 4 g + lane. A row is written
// into one half of a buffer of eight banks (bank = n % 8), while the row before is read from the other half, eight
// neighbours in every clock. start comes with the first sample of a row, os with the first result. Between two rows at least
// two clocks have to pass (there are five): the last results of a row may still need its first samples.
// ---------------------------------------------------------------------------------------------------------------------
module sar_rcmc #(parameter int LR = 10, LG = 8) (
  input  logic              clk, rst,
  input  logic              cfg_we,             // for this lane; coefficients go to all lanes
  input  logic [2:0]        cfg_kind,
  input  logic [LG-1:0]     cfg_g,
  input  logic              coef_we,
  input  logic [7:0]        coef_addr,
  input  logic [35:0]       cfg_data,
  input  logic              start,
  input  logic [35:0]       x,                  // {im, re}
  output logic              os,
  output logic [35:0]       y,
  output logic              sat
);
  localparam int LB  = LR - 3;                  // address of a sample in its bank

  // parameters of the next row
  logic [31:0]        base_m [1 << LG], slope_m [1 << LG], p0_m [1 << LG], p1_m [1 << LG];
  logic [17:0]        amp_m [1 << LG];
  logic [LG-1:0]      g;
  logic signed [31:0] base_q, slope_q;
  logic [31:0]        p0_q, p1_q, p1_r;
  logic [17:0]        amp_q;
  logic signed [43:0] inc_q, inc_r;
  // rows in and out
  logic               wact, rs, ract, wh, rh;
  logic [LR-1:0]      wi, ri;
  sar_run #(.LN(LR)) u_w (.clk(clk), .rst(rst), .start(start), .act(wact), .idx(wi));
  sar_run #(.LN(LR)) u_r (.clk(clk), .rst(rst), .start(rs), .act(ract), .idx(ri));
  always_ff @(posedge clk) begin
    if (cfg_we && cfg_kind == 3'd3) base_m[cfg_g]  <= cfg_data[31:0];
    if (cfg_we && cfg_kind == 3'd4) slope_m[cfg_g] <= cfg_data[31:0];
    if (cfg_we && cfg_kind == 3'd5) p0_m[cfg_g]    <= cfg_data[31:0];
    if (cfg_we && cfg_kind == 3'd6) p1_m[cfg_g]    <= cfg_data[31:0];
    if (cfg_we && cfg_kind == 3'd7) amp_m[cfg_g]   <= cfg_data[17:0];
    base_q  <= base_m[g];
    slope_q <= slope_m[g];
    p0_q    <= p0_m[g];
    p1_q    <= p1_m[g];
    amp_q   <= amp_m[g];
    inc_q   <= 44'(slope_q) + 44'sd1073741824;  // 1 + slope
    rs      <= wact & (&wi) & !rst;
    if (wact && (&wi)) begin wh <= !wh; rh <= wh; end
    if (rs) g <= g + 1'b1;                      // back at 0 after the last row of a frame
    if (rst) begin g <= '0; wh <= 1'b0; end
  end

  // clock 1: position with 30 fraction bits, phase in turns
  logic signed [43:0] pos;
  logic [31:0]        ph;
  logic [17:0]        amp_r;
  always_ff @(posedge clk) begin
    if (rs) begin
      pos   <= 44'(base_q) <<< 10;
      ph    <= p0_q;
      inc_r <= inc_q;
      p1_r  <= p1_q;
      amp_r <= amp_q;
    end else if (ract) begin
      pos   <= pos + inc_r;
      ph    <= ph + p1_r;
    end
  end
  // clock 2: rounded to 1/32 sample and 1/4096 turn; clock 3: first of the eight samples
  logic signed [18:0] p32;
  logic [11:0]        ang;
  logic signed [14:0] n3;
  logic [4:0]         u3;
  logic [4:1]         hs;                       // buffer half of the row
  always_ff @(posedge clk) begin
    p32 <= pos[43:25] + 19'(pos[24]);
    ang <= ph[31:20] + 12'(ph[19]);
    n3  <= 15'($signed(p32[18:5])) - 15'sd3;
    u3  <= p32[4:0];
    hs  <= {hs[3:1], rh};
  end
  // clock 4: address of each bank, coefficients of the phase; clock 5: samples, coefficients turned to the banks
  logic [2:0]         low4;
  logic [7:0][17:0]   c4;
  logic [7:0]         in4, in5;
  logic [7:0][17:0]   c5, c6;
  logic [7:0][35:0]   d5;
  logic [8*36-1:0]    d6;
  always_ff @(posedge clk) low4 <= n3[2:0];
  for (genvar b = 0; b < 8; b++) begin : g_bank
    logic [17:0]        cmem [32];              // tap b
    logic [35:0]        mem [2 << LB];
    logic signed [12:0] block;
    logic [LB-1:0]      adr4;
    logic [2:0]         tap;
    assign block = 13'($signed(n3[14:3])) + 13'(3'(b) < n3[2:0]);
    assign tap   = 3'(b) - low4;
    always_ff @(posedge clk) begin
      if (coef_we && coef_addr[2:0] == 3'(b)) cmem[coef_addr[7:3]] <= cfg_data[17:0];
      if (wact && wi[2:0] == 3'(b)) mem[{wh, wi[LR-1:3]}] <= x;
      c4[b]   <= cmem[u3];
      in4[b]  <= block[12:LB] == '0;            // 0 <= block < NR / 8
      adr4    <= block[LB-1:0];
      d5[b]   <= mem[{hs[4], adr4}];
      in5[b]  <= in4[b];
      c5[b]   <= c4[tap];
      d6[36*b +: 36] <= in5[b] ? d5[b] : '0;
      c6[b]   <= c5[b];
    end
  end
  // clocks 7 to 10: products and sums, clock 11: 22 bits, 4 of them below the LSB of the samples
  logic [1:0][21:0]   t11;
  logic [1:0]         t11s;
  for (genvar c = 0; c < 2; c++) begin : g_sum
    logic [7:0][35:0]   p;
    logic [3:0][36:0]   s1;
    logic [1:0][37:0]   s2;
    logic signed [38:0] s3;
    logic signed [21:0] q;
    logic               qs;
    always_ff @(posedge clk) begin
      for (int b = 0; b < 8; b++) p[b]  <= 36'($signed(d6[36*b + 18*c +: 18])) * 36'($signed(c6[b]));
      for (int i = 0; i < 4; i++) s1[i] <= 37'($signed(p[2*i])) + 37'($signed(p[2*i+1]));
      for (int i = 0; i < 2; i++) s2[i] <= 38'($signed(s1[2*i])) + 38'($signed(s1[2*i+1]));
      s3 <= 39'($signed(s2[0])) + 39'($signed(s2[1]));
    end
    sar_round #(.IW(39), .SH(12), .OW(22)) u_q (.x(s3), .y(q), .sat(qs));
    always_ff @(posedge clk) begin t11[c] <= q; t11s[c] <= qs; end
  end
  // filter coefficient: phase factor (clock 3), times amplitude (clocks 4 to 6), then in step with t11
  logic [35:0]           sc [4096];
  logic [35:0]           sc3;
  logic [17:0]           amp2, amp3;
  logic signed [17:0]    ks, kc, ka;
  logic signed [35:0]    ms, mc;
  logic signed [17:0]    rs18, rc18;
  logic                  satc, sats;
  logic [11:6][1:0][17:0] w;
  logic [11:6]           ws;
  initial begin                                  // exp(j 2 pi k / 4096): {im, re}
    logic [17:0] c, s;
    for (int k = 0; k < 1024; k++) begin
      {c, s} = sar_pkg::cossin(longint'(k), 64'sd4096);
      sc[k]        = {s, c};
      sc[k + 1024] = {c, -s};
      sc[k + 2048] = {-s, -c};
      sc[k + 3072] = {-c, s};
    end
  end
  sar_round #(.IW(36), .SH(16), .OW(18)) u_c (.x(mc), .y(rc18), .sat(satc));
  sar_round #(.IW(36), .SH(16), .OW(18)) u_s (.x(ms), .y(rs18), .sat(sats));
  always_ff @(posedge clk) begin
    amp2 <= amp_r;
    amp3 <= amp2;
    sc3 <= sc[ang];
    kc  <= sc3[17:0]; ks <= sc3[35:18]; ka <= amp3;
    mc  <= kc * ka;   ms <= ks * ka;
    w   <= {w[10:6], rs18, rc18};
    ws  <= {ws[10:6], satc | sats};
  end
  // clocks 12 to 15, output register
  logic [1:0][17:0] z;
  logic             zs, bad;
  sar_cmul #(.AW(22), .BW(18), .SH(20), .OW(18)) u_f (.clk(clk), .a(t11), .b(w[11]), .y(z), .sat(zs));
  logic [3:0]       pre;
  logic             oact;
  logic [LR-1:0]    oi;
  sar_delay #(.N(16)) u_o (.clk(clk), .rst(rst), .d(rs), .q(os));
  sar_run #(.LN(LR)) u_a (.clk(clk), .rst(rst), .start(os), .act(oact), .idx(oi));
  always_ff @(posedge clk) begin
    y   <= z;
    pre <= {pre[2:0], ws[11] | (|t11s)};
    bad <= zs | pre[3];
  end
  assign sat = bad & oact;
endmodule

// ---------------------------------------------------------------------------------------------------------------------
// Output: collects four blocks of NA beats in bit-reversed order and sends them in natural order. A block is asked for
// (take) only while there is room for it. With slc = 0 the four lanes pass through amplitude and averaging.
// ---------------------------------------------------------------------------------------------------------------------
module sar_out #(parameter int LR = 10, LA = 10) (
  input  logic             clk, rst,
  input  logic             slc,
  input  logic [1:0]       looks,
  output logic             room,
  input  logic             take,
  input  logic             wv,
  input  logic [LA-1:0]    wi,
  input  logic [3:0][31:0] wd,
  output logic             out_valid,
  input  logic             out_ready,
  output logic [127:0]     out_data,
  output logic             out_last
);
  localparam int NA = 1 << LA;
  logic             en, rv, done;
  logic [2:0]       owed, avail;                // blocks asked for and not yet read, blocks complete
  logic [1:0]       wb, rb;
  logic [LA-1:0]    rc;
  logic [LR-3:0]    group;
  logic             wdone;
  assign en    = !out_valid || out_ready;
  assign rv    = avail != '0;
  assign done  = en && rv && (&rc);
  assign wdone = wv && (&wi);                   // the last index is the same in both orders
  assign room  = owed < 3'd4;

  // clock 1: buffer output
  logic [3:0][31:0] q;
  logic             v1, last1, first1, full1;   // first and last line of a group of looks
  logic [2:0]       mask;
  assign mask = {looks == 2'd3, looks >= 2'd2, looks >= 2'd1};
  for (genvar l = 0; l < 4; l++) begin : g_buf
    logic [31:0] mem [4*NA];
    always_ff @(posedge clk) begin
      if (wv) mem[{wb, wi}] <= wd[l];
      if (en) q[l] <= mem[{rb, rc}];
    end
  end
  always_ff @(posedge clk) begin
    if (wdone) wb <= wb + 1'b1;
    if (en && rv) rc <= rc + 1'b1;
    if (done) begin rb <= rb + 1'b1; group <= group + 1'b1; end
    owed  <= owed + 3'(take) - 3'(done);
    avail <= avail + 3'(wdone) - 3'(done);
    if (en) begin
      v1     <= rv;
      last1  <= (&rc) && (&group);
      first1 <= (rc[2:0] & mask) == '0;
      full1  <= (rc[2:0] & mask) == mask;
    end
    if (rst) begin
      wb <= '0; rb <= '0; rc <= '0; group <= '0; owed <= '0; avail <= '0; v1 <= 1'b0;
    end
  end

  // Clock 2: operands, 3: squares, 4: power, 5: sum over the looks, 6: mean, 7 to 22: root, one bit per clock. A register of
  // the amplitude moves only with a valid item.
  logic [22:2]      v, last;
  logic [4:2]       first, full;
  logic [3:0][15:0] root;
  always_ff @(posedge clk) begin
    if (en) begin
      v     <= {v[21:5], v[4] && full[4], v[3:2], v1 && !slc};
      last  <= {last[21:2], last1};
      first <= {first[3:2], first1};
      full  <= {full[3:2], full1};
    end
    if (rst) v <= '0;
  end

  for (genvar l = 0; l < 4; l++) begin : g_amp
    logic signed [15:0] re, im;
    logic signed [31:0] rr, ii;
    logic [31:0]        pw;
    logic [34:0]        acc;
    logic [31:0]        mean;
    always_ff @(posedge clk) if (en) begin
      if (v1 && !slc) begin re <= q[l][15:0]; im <= q[l][31:16]; end
      if (v[2]) begin rr <= re * re; ii <= im * im; end
      if (v[3]) pw   <= 32'(rr) + 32'(ii);
      if (v[4]) acc  <= (first[4] ? '0 : acc) + 35'(pw);
      if (v[5]) mean <= 32'(acc >> looks);
    end
    for (genvar i = 0; i < 16; i++) begin : g_root
      logic [31:0] radi, rad;                   // bits of the mean not yet used, from the top
      logic [17:0] cur, sub, rem;
      logic [15:0] rti, rt;
      logic        ge;
      if (i == 0) begin : g_first
        assign radi = mean;
        assign rti  = '0;
        assign cur  = {16'd0, radi[31:30]};
      end else begin : g_next
        assign radi = g_root[i-1].rad;
        assign rti  = g_root[i-1].rt;
        assign cur  = {g_root[i-1].rem[15:0], radi[31:30]};
      end
      assign sub = {rti, 2'b01};
      assign ge  = cur >= sub;
      always_ff @(posedge clk) if (en && v[6+i]) begin
        rem <= ge ? cur - sub : cur;
        rt  <= {rti[14:0], ge};
        rad <= {radi[29:0], 2'b00};
      end
    end
    assign root[l] = g_root[15].rt;
    always_ff @(posedge clk) if (en) out_data[32*l +: 32] <= slc ? q[l] : {16'd0, root[l]};
  end
  always_ff @(posedge clk) begin
    if (en) begin
      out_valid <= slc ? v1 : v[22];
      out_last  <= slc ? last1 : last[22];
    end
    if (rst) out_valid <= 1'b0;
  end
endmodule

// ---------------------------------------------------------------------------------------------------------------------
// Azimuth processing of whole frames in three passes, four lanes. One FFT serves passes A and C.
// ---------------------------------------------------------------------------------------------------------------------
module sar_azimuth #(parameter int LR = 10, LA = 10) (
  input  logic             clk, rst,
  input  logic [LA-1:0]    shift_f, shift_i,
  input  logic             cfg_we,              // kinds 2 to 7
  input  logic [2:0]       cfg_kind,
  input  logic [11:0]      cfg_index,
  input  logic [35:0]      cfg_data,
  input  logic             frame_done,          // from the range side
  output logic             released,            // the frame may be overwritten
  input  logic             sv, sframe,
  input  logic [LA-1:0]    sa,
  input  logic [LR-1:0]    sr,
  input  logic [35:0]      sd,
  input  logic             room,                // to the output buffer
  output logic             take,
  output logic             ov,
  output logic [LA-1:0]    oi,
  output logic [3:0][31:0] od,
  output logic             sat_fft, sat_mig, sat_out
);
  localparam int LM = (LR > LA) ? LR : LA;
  localparam int LG = LM - 2;
  typedef enum logic [1:0] {IDLE, A, B, C} pass_t;
  pass_t          pass;
  logic           frame;
  logic [1:0]     ready;                        // frames written completely
  logic           row;
  logic [LG-1:0]  lastg;                        // last block of the pass
  logic [LM-1:0]  lasti;                        // last sample of a block
  function automatic logic [LA-1:0] rev(input logic [LA-1:0] v);
    for (int i = 0; i < LA; i++) rev[i] = v[LA-1-i];
  endfunction
  assign row   = pass == B;
  assign lastg = row ? LG'((1 << (LA-2)) - 1) : LG'((1 << (LR-2)) - 1);
  assign lasti = row ? LM'((1 << LR) - 1) : LM'((1 << LA) - 1);

  // reading: blocks of four neighbouring range bins (A, C) or lines (B)
  logic           go, more, iact, ifirst, iend, pass_done;
  logic [2:0]     gap;
  logic [LG-1:0]  nextg, ig;
  logic [LM-1:0]  ii;
  assign iend = ii == lasti;
  assign go   = more && (row ? (!iact && gap == '0) : (!iact || iend)) && (pass != C || room);
  assign take = go && pass == C;
  always_ff @(posedge clk) begin
    ifirst <= go;
    if (gap != '0) gap <= gap - 1'b1;
    if (iact) ii <= ii + 1'b1;
    if (iact && iend) begin iact <= 1'b0; gap <= 3'd4; end
    if (go) begin
      iact  <= 1'b1;
      ii    <= '0;
      ig    <= nextg;
      nextg <= nextg + 1'b1;
      if (nextg == lastg) more <= 1'b0;
    end
    if (frame_done) ready[sframe] <= 1'b1;
    released <= 1'b0;
    case (pass)
      IDLE: if (ready[frame]) begin pass <= A; more <= 1'b1; nextg <= '0; end
      A:    if (pass_done) begin pass <= B; more <= 1'b1; nextg <= '0; end
      B:    if (pass_done) begin pass <= C; more <= 1'b1; nextg <= '0; end
      default: if (pass_done) begin
        pass <= IDLE;
        ready[frame] <= 1'b0;
        frame <= !frame;
        released <= 1'b1;
      end
    endcase
    if (rst) begin
      pass <= IDLE; frame <= 1'b0; ready <= '0; more <= 1'b0; iact <= 1'b0; gap <= '0; ifirst <= 1'b0; released <= 1'b0;
    end
  end

  logic [3:0][35:0] rd, wd;
  logic             first, wv;
  logic [LG-1:0]    wg;
  logic [LM-1:0]    wi;
  sar_corner #(.LR(LR), .LA(LA), .LG(LG), .LM(LM)) u_mem (
    .clk(clk), .sv(sv), .sframe(sframe), .sa(sa), .sr(sr), .sd(sd),
    .busy(pass != IDLE), .frame(frame), .row(row), .rg(ig), .ri(ii), .rd(rd), .wv(wv), .wg(wg), .wi(wi), .wd(wd));
  sar_delay #(.N(4)) u_first (.clk(clk), .rst(rst), .d(ifirst), .q(first));

  // FFT; the inverse has real and imaginary part exchanged at both ends
  logic [3:0][1:0][21:0] x, y;
  logic                  fs, fbad, fact;
  logic [LA-1:0]         fi;
  sar_fft #(.LN(LA), .W(22), .L(4)) u_fft (
    .clk(clk), .rst(rst), .shift(pass == C ? shift_i : shift_f), .is(first && !row), .x(x), .os(fs), .y(y), .sat(fbad));
  sar_run #(.LN(LA)) u_f (.clk(clk), .rst(rst), .start(fs), .act(fact), .idx(fi));

  // migration correction
  logic [3:0]            ms, mbad;
  logic [3:0][35:0]      my;
  logic                  mact;
  logic [LR-1:0]         mi;
  for (genvar l = 0; l < 4; l++) begin : g_lane
    logic signed [21:0] re, im;
    logic signed [17:0] r18, i18;
    logic signed [15:0] r16, i16;
    logic [3:0]         s;
    logic [35:0]        ri;                     // quiet in pass B
    assign ri = pass == C ? {rd[l][17:0], rd[l][35:18]} : pass == A ? rd[l] : '0;
    assign x[l][0] = 22'($signed({ri[17:0], 4'b0}));
    assign x[l][1] = 22'($signed({ri[35:18], 4'b0}));
    assign re = y[l][0];
    assign im = y[l][1];
    sar_round #(.IW(22), .SH(4), .OW(18)) u_r18 (.x(re), .y(r18), .sat(s[0]));
    sar_round #(.IW(22), .SH(4), .OW(18)) u_i18 (.x(im), .y(i18), .sat(s[1]));
    sar_round #(.IW(22), .SH(4), .OW(16)) u_r16 (.x(re), .y(r16), .sat(s[2]));
    sar_round #(.IW(22), .SH(4), .OW(16)) u_i16 (.x(im), .y(i16), .sat(s[3]));
    logic s18, s16;
    always_ff @(posedge clk) begin
      wd[l] <= row ? my[l] : {i18, r18};
      od[l] <= {r16, i16};
      s18   <= fact && pass == A && (s[0] || s[1]) && !rst;
      s16   <= fact && pass == C && (s[2] || s[3]) && !rst;
    end
    sar_rcmc #(.LR(LR), .LG(LA-2)) u_mig (
      .clk(clk), .rst(rst),
      .cfg_we(cfg_we && cfg_index[1:0] == 2'(l) && (cfg_index >> LA) == '0), .cfg_kind(cfg_kind),
      .cfg_g(cfg_index[LA-1:2]),
      .coef_we(cfg_we && cfg_kind == 3'd2 && cfg_index[11:8] == '0), .coef_addr(cfg_index[7:0]),
      .cfg_data(cfg_data), .start(first && row), .x(rd[l]), .os(ms[l]), .y(my[l]), .sat(mbad[l]));
  end
  sar_run #(.LN(LR)) u_m (.clk(clk), .rst(rst), .start(ms[0]), .act(mact), .idx(mi));

  // writing back (A, B) or to the output (C); the last write ends the pass
  logic [LG-1:0] doneg;
  logic          wend;
  assign wend = row ? mact && (&mi) : fact && (&fi);
  always_ff @(posedge clk) begin
    wv <= (row ? mact : fact && pass == A) && !rst;
    wg <= doneg;
    wi <= row ? LM'(mi) : LM'(rev(fi));
    ov <= fact && pass == C && !rst;
    oi <= rev(fi);
    if (wend) doneg <= doneg + 1'b1;
    pass_done <= wend && doneg == lastg && !rst;
    if (pass_done || rst) doneg <= '0;
  end
  // flags
  logic [3:0] s18v, s16v;
  for (genvar l = 0; l < 4; l++) begin : g_flag
    assign s18v[l] = g_lane[l].s18;
    assign s16v[l] = g_lane[l].s16;
  end
  always_ff @(posedge clk) begin
    sat_fft <= !rst && (fbad || (|s18v));
    sat_mig <= !rst && (|mbad);
    sat_out <= !rst && (|s16v);
  end
endmodule

// ---------------------------------------------------------------------------------------------------------------------
module sar_rda #(
  parameter int NR = 1024,                      // range samples of a line
  parameter int NA = 1024                       // lines of a frame
) (
  input  logic         clk,
  input  logic         rst,
  input  logic         cfg_valid,
  output logic         cfg_ready,
  input  logic [15:0]  cfg_addr,
  input  logic [35:0]  cfg_data,
  input  logic         in_valid,
  output logic         in_ready,
  input  logic [31:0]  in_data,
  output logic         out_valid,
  input  logic         out_ready,
  output logic [127:0] out_data,
  output logic         out_last,
  input  logic         sat_clr,
  output logic [3:0]   sat
);
  localparam int LR = $clog2(NR);
  localparam int LA = $clog2(NA);

  // frames inside, from the first sample taken to the last beat given
  logic [2:0]       frames;
  logic [LR+LA-1:0] count;
  logic             room_in, take_in, enter, leave, we;
  assign cfg_ready = frames == '0 && !rst;
  assign in_ready  = room_in && !(frames == '0 && cfg_valid) && !rst;
  assign take_in   = in_valid && in_ready;
  assign we        = cfg_valid && cfg_ready;
  assign enter     = take_in && count == '0;
  assign leave     = out_valid && out_ready && out_last;
  always_ff @(posedge clk) begin
    if (take_in) count <= count + 1'b1;
    frames <= frames + 3'(enter) - 3'(leave);
    if (rst) begin count <= '0; frames <= '0; end
  end

  // settings
  logic [3:0][11:0] shifts;
  logic             slc;
  logic [1:0]       looks;
  logic [3:0]       kind;
  logic [11:0]      index;
  assign {kind, index} = cfg_addr;
  always_ff @(posedge clk)
    if (we && kind == 4'd0) begin
      for (int i = 0; i < 4; i++) if (index == 12'(i)) shifts[i] <= cfg_data[11:0];
      if (index == 12'd4) {slc, looks} <= cfg_data[2:0];
    end

  // memory frames: taken by the range side, returned by the azimuth side
  logic [1:0]       used;
  logic             fillf, wframe, freef;       // frame of the next line 0, of the samples written, next one to return
  logic             start, released, fdone;
  logic             wv, take, room, ov;
  logic [LA-1:0]    wa, oi;
  logic [LR-1:0]    wr;
  logic [35:0]      wd;
  logic [3:0][31:0] od;
  logic [3:0]       hit;
  always_ff @(posedge clk) begin
    if (start) begin used[fillf] <= 1'b1; fillf <= !fillf; end
    if (released) begin used[freef] <= 1'b0; freef <= !freef; end
    if (fdone) wframe <= !wframe;
    if (rst) begin used <= '0; fillf <= 1'b0; wframe <= 1'b0; freef <= 1'b0; end
  end

  sar_range #(.LR(LR), .LA(LA)) u_range (
    .clk(clk), .rst(rst), .shift_f(shifts[0][LR-1:0]), .shift_i(shifts[1][LR-1:0]),
    .h_we(we && kind == 4'd1 && (index >> LR) == '0), .h_addr(index[LR-1:0]), .h_data(cfg_data),
    .in_valid(take_in), .in_room(room_in), .in_data(in_data),
    .frame_free(!used[fillf]), .frame_start(start),
    .wv(wv), .wa(wa), .wr(wr), .wd(wd), .frame_done(fdone), .sat(hit[0]));

  sar_azimuth #(.LR(LR), .LA(LA)) u_azimuth (
    .clk(clk), .rst(rst), .shift_f(shifts[2][LA-1:0]), .shift_i(shifts[3][LA-1:0]),
    .cfg_we(we && !kind[3]), .cfg_kind(kind[2:0]), .cfg_index(index), .cfg_data(cfg_data),
    .frame_done(fdone), .released(released),
    .sv(wv), .sframe(wframe), .sa(wa), .sr(wr), .sd(wd),
    .room(room), .take(take), .ov(ov), .oi(oi), .od(od),
    .sat_fft(hit[1]), .sat_mig(hit[2]), .sat_out(hit[3]));

  sar_out #(.LR(LR), .LA(LA)) u_out (
    .clk(clk), .rst(rst), .slc(slc), .looks(looks), .room(room), .take(take), .wv(ov), .wi(oi), .wd(od),
    .out_valid(out_valid), .out_ready(out_ready), .out_data(out_data), .out_last(out_last));

  always_ff @(posedge clk) sat <= rst ? '0 : hit | (sat_clr ? '0 : sat);
endmodule
