// FMCW radar signal processor: from ADC samples to a list of targets with range, speed and angle.
//
// Antennas: NRX receivers half a wavelength apart; two transmitters NRX/2 wavelengths apart that send
// alternate chirps. Together they act as an array of 2*NRX elements with half-wavelength spacing.
// A frame is 2*ND chirps (transmitter 0, 1, 0, 1, ...) of NR complex samples per receiver.
//
// 1. Range: each chirp is weighted with a Hann window and transformed (NR points, all receivers at
//    once). The spectra go into the radar cube, a memory of two banks: one fills while the other is
//    processed.
// 2. Doppler: for every range bin and transmitter, Hann window and ND-point transform over the
//    chirps, written back into the same place of the cube. The powers of all 2*NRX channels are added.
// 3. Detection: a cell is a target if its power P exceeds alpha times the mean of its training cells, along
//    range and along Doppler (cell-averaging CFAR), and it is a local peak in both directions
//    (P > lower neighbour, P >= upper neighbour). Training cells are the TR (TD) cells beyond GR (GD) guard
//    cells on both sides. Doppler is circular. Range is not: cells outside 0 .. NR-1 are left
//    out of the mean, and count as zero in the peak comparison.
// 4. Angle: for each target, the 2*NRX values of its cell are read from the cube, the phase that the target's
//    motion adds between the two transmitters is taken out, and NA beams are formed. The strongest
//    is reported, the lowest number if several are equal.
//
// Input: one sample of all receivers per clock with in_valid && in_ready; in_data[rx] = {Q, I}. A sample offered
// while rst is high is dropped, although in_ready may be high.
// Frames follow each other without a marker, counted from reset. The cfg inputs are taken with the first
// sample of a frame and hold for that frame:
//   cfg_rshift, cfg_dshift  the range and Doppler transforms are divided by 2^shift (see formats)
//   cfg_alpha_r, _d         threshold factors for range and Doppler, unsigned with 4 fraction bits
//
// Output: det_valid && det_ready. One beat per target in the order of range, then Doppler, and one
// beat with det_eof = 1 after the last target of the frame:
//   det_eof = 0: det_range, det_doppler (two's complement: positive for a phase that grows from chirp to
//     chirp), det_angle (two's complement: phase step between elements = 2 pi angle / NA),
//     det_power = sum of the channel powers, det_beam = power of the strongest beam (4 fraction bits)
//   det_eof = 1: det_power = {saturated, dropped[15:0], targets[15:0]}, the other fields are zero.
//     "targets" were reported, "dropped" were found when the list of 2^LDET entries was full, "saturated"
//     tells that a value in the cube was limited.
//
// Formats: cube values have 18 bits. With shift s a full-scale tone (amplitude 2^(ADCW-1)) gives
// a range peak of 2^(ADCW-1) * NR/2 * 2^(4-s), and a range value v that is the same in all chirps gives a Doppler
// peak of v * ND/2 * 2^-s, both rounded and limited to 18 bits.
// The beams use cosines rounded to 16 fraction bits; their sums are exact and are rounded once, to 2 fraction
// bits.
//
// Speed: a sample per clock, a chirp per NR clocks. Processing starts when a frame is complete and takes 2*NR*ND
// clocks, (TR+GR) * (ND + 2*(TD+GD) + 8) for the last rows of the detector, a few pipeline lengths, and
// NA + 16 + log2(2*NRX) clocks per target. in_ready goes low when a third frame arrives before the first one is finished.
//
// Parameters: NRX a power of two >= 2; LR, LD, LA = log2 of NR, ND, NA, LR and LD >= 4;
// GR and GD >= 2, TR and TD powers of two >= 2;
// NR >= 2*(TR+GR) + 2 and ND >= 2*(TD+GD) + 8. Not included: calibration of the channels, correction of range
// migration, and resolving ambiguous speeds.

package radar_math;
  // round(2^16 * cos(2 pi k / n)), n a multiple of 4; power series with 28 fraction bits
  function automatic logic signed [17:0] cosq(input int k, input int n);
    longint x, x2, t, s;
    int     m;
    logic   neg;
    m = k % n;
    if (m > n/2) m = n - m;
    neg = m > n/4;
    if (neg) m = n/2 - m;
    x  = (64'sd1686629713 * m) / n;         // 2 pi * 2^28
    x2 = (x * x) >>> 28;
    t  = 64'sd1 <<< 28;
    s  = t;
    for (int i = 1; i < 9; i++) begin
      t = -((t * x2) >>> 28) / ((2*i - 1) * (2*i));
      s = s + t;
    end
    s = (s + 64'sd2048) >>> 12;
    return neg ? 18'(-s) : 18'(s);
  endfunction
endpackage

// Memory with one write port and one read port; the read data are registered.
module radar_ram #(parameter int DW = 36, AW = 10, DEPTH = 1 << AW) (
  input  logic          clk, we,
  input  logic [AW-1:0] wa, ra,
  input  logic [DW-1:0] d,
  output logic [DW-1:0] q
);
  logic [DW-1:0] mem [DEPTH];
  always_ff @(posedge clk) begin
    if (we) mem[wa] <= d;
    q <= mem[ra];
  end
endmodule

// {cos, sin} of 2 pi a / 2^LOG, one clock
module radar_sincos #(parameter int LOG = 8) (
  input  logic           clk,
  input  logic [LOG-1:0] a,
  output logic [35:0]    q
);
  localparam int N = 1 << LOG;
  logic [35:0] rom [N];
  initial for (int i = 0; i < N; i++) rom[i] = {radar_math::cosq(i, N), radar_math::cosq(i + N - N/4, N)};
  always_ff @(posedge clk) q <= rom[a];
endmodule

// Hann window for NCH complex lanes. a is the position in the block, one clock before its data d; the result
// has FR more fraction bits, three clocks after d.
module radar_window #(parameter int NCH = 8, LOG = 9, WI = 12, FR = 6, WO = WI + FR) (
  input  logic                           clk,
  input  logic [LOG-1:0]                 a,
  input  logic [NCH-1:0][1:0][WI-1:0]    d,
  output logic [NCH-1:0][1:0][WO-1:0]    q
);
  localparam int N = 1 << LOG;
  logic [16:0] rom [N];                    // 0 .. 2^16
  function automatic logic [16:0] hann(input int i);
    int v;
    v = 65536 - radar_math::cosq(i, N);
    return v[17:1];
  endfunction
  initial for (int i = 0; i < N; i++) rom[i] = hann(i);
  logic [16:0] w;
  logic signed [17:0] w1;
  always_ff @(posedge clk) begin
    w  <= rom[a];
    w1 <= {1'b0, w};
  end
  for (genvar c = 0; c < NCH; c++) begin : lane
    for (genvar p = 0; p < 2; p++) begin : part
      logic signed [WI-1:0]  x;
      logic signed [WI+17:0] m;
      always_ff @(posedge clk) begin
        x       <= d[c][p];
        m       <= x * w1;
        q[c][p] <= WO'((m + (WI+18)'(1 << (15-FR))) >>> (16-FR));
      end
    end
  end
endmodule

// Delay by 2^LD clocks
module radar_delay #(parameter int W = 36, LD = 4) (
  input  logic         clk, rst,
  input  logic [W-1:0] d,
  output logic [W-1:0] q
);
  localparam int N = 1 << LD;
  if (LD >= 4) begin : g_ram
    logic [LD-1:0] p;
    always_ff @(posedge clk) p <= rst ? '0 : p + LD'(1);
    radar_ram #(.DW(W), .AW(LD)) u (.clk, .we(1'b1), .wa(p), .ra(p + LD'(1)), .d, .q);
  end else if (LD > 0) begin : g_reg
    logic [N-1:0][W-1:0] sh;
    always_ff @(posedge clk) sh <= {sh[N-2:0], d};
    assign q = sh[N-1];
  end else begin : g_one
    always_ff @(posedge clk) q <= d;
  end
endmodule

// One radix-2 butterfly stage with delay feedback of 2^LD clocks. sop marks the first beat of a block of 2^LOG
// contiguous beats; blocks may follow at any distance. ROT: the second stage of a radix-4 pair, which
// multiplies the last quarter of each group by -j before the butterfly.
module radar_bfly #(parameter int NCH = 8, W = 19, LOG = 9, LD = 8, ROT = 0) (
  input  logic                        clk, rst, sop,
  input  logic [NCH-1:0][1:0][W-1:0]  d,
  output logic                        sop_o,
  output logic [NCH-1:0][1:0][W:0]    q
);
  logic [LOG-1:0] cnt;
  logic           first;                   // the first result of the block is still to come
  wire  [LOG-1:0] c   = sop ? '0 : cnt;
  wire            add = c[LD];
  wire            rot = ROT != 0 && add && c[(LD+1) % LOG];
  wire            now = first && !sop && c == LOG'(1 << LD);
  always_ff @(posedge clk) begin
    cnt   <= rst ? '0 : c + LOG'(1);
    first <= !rst && (sop || (first && !now));
    sop_o <= !rst && now;
  end
  logic [NCH-1:0][1:0][W:0] fb, old;
  radar_delay #(.W(NCH*2*(W+1)), .LD(LD)) u_dl (.clk, .rst, .d(fb), .q(old));
  for (genvar k = 0; k < NCH; k++) begin : lane
    wire signed [W:0] re = (W+1)'($signed(d[k][0])), im = (W+1)'($signed(d[k][1]));
    wire signed [W:0] xr = rot ? im : re, xi = rot ? -re : im;
    wire signed [W:0] or_ = old[k][0], oi = old[k][1];
    assign fb[k][0] = add ? or_ - xr : xr;
    assign fb[k][1] = add ? oi - xi : xi;
    always_ff @(posedge clk) begin
      q[k][0] <= add ? or_ + xr : or_;
      q[k][1] <= add ? oi + xi : oi;
    end
  end
endmodule

// Twiddle factors after a radix-4 pair: beat {k1, k2, n} of each group of 2^LM is multiplied by
// exp(-2 pi j n (k1 + 2 k2) / 2^LM). Four clocks.
module radar_twiddle #(parameter int NCH = 8, W = 21, LM = 9) (
  input  logic                        clk, rst, sop,
  input  logic [NCH-1:0][1:0][W-1:0]  d,
  output logic                        sop_o,
  output logic [NCH-1:0][1:0][W-1:0]  q
);
  logic [LM-1:0] cnt, e;
  wire  [LM-1:0] c = sop ? '0 : cnt;
  wire  [LM-1:0] n = LM'(c[LM-3:0]);
  logic [2:0]    s;
  logic [35:0]   tw;
  always_ff @(posedge clk) begin
    cnt        <= rst ? '0 : c + LM'(1);
    e          <= (c[LM-1] ? n : '0) + (c[LM-2] ? n << 1 : '0);
    {sop_o, s} <= rst ? '0 : {s, sop};
  end
  radar_sincos #(.LOG(LM)) u_rom (.clk, .a(e), .q(tw));
  wire signed [17:0] co = tw[35:18], si = tw[17:0];
  logic [NCH-1:0][1:0][W-1:0] d1, d2;
  always_ff @(posedge clk) begin
    d1 <= d;
    d2 <= d1;
  end
  for (genvar k = 0; k < NCH; k++) begin : lane
    wire signed [W-1:0] xr = d2[k][0], xi = d2[k][1];
    logic signed [W+17:0] rc, is, ic, rs;
    always_ff @(posedge clk) begin
      rc <= xr * co;
      is <= xi * si;
      ic <= xi * co;
      rs <= xr * si;
      q[k][0] <= W'(((W+19)'(rc) + (W+19)'(is) + (W+19)'(32768)) >>> 16);
      q[k][1] <= W'(((W+19)'(ic) - (W+19)'(rs) + (W+19)'(32768)) >>> 16);
    end
  end
endmodule

// 2^LOG-point transform of NCH lanes, radix-2^2 with single-path delay feedback, no scaling. The input comes in
// order, the output in bit-reversed order. The input must be Hann-weighted: samples that are 2^LOG / 2^s apart then add
// up to at most half their number, so after s stages the magnitude is below 2^(WI-1+s) / sqrt(2) and the rotations by
// the twiddle factors cannot leave the range of a component.
module radar_fft #(parameter int NCH = 8, LOG = 9, WI = 18) (
  input  logic                             clk, rst, sop,
  input  logic [NCH-1:0][1:0][WI-1:0]      d,
  output logic                             sop_o,
  output logic [NCH-1:0][1:0][WI+LOG-1:0]  q
);
  for (genvar s = 0; s < LOG; s++) begin : st
    localparam int W = WI + s;
    logic                     si, sb, so;
    logic [NCH-1:0][1:0][W-1:0] x;
    logic [NCH-1:0][1:0][W:0]   b, y;
    if (s == 0) begin : g_in
      assign si = sop;
      assign x  = d;
    end else begin : g_in
      assign si = st[s-1].so;
      assign x  = st[s-1].y;
    end
    radar_bfly #(.NCH(NCH), .W(W), .LOG(LOG), .LD(LOG-1-s), .ROT(s % 2)) u_bf (.clk, .rst, .sop(si), .d(x), .sop_o(sb), .q(b));
    if (s % 2 == 1 && s < LOG-1) begin : g_tw
      radar_twiddle #(.NCH(NCH), .W(W+1), .LM(LOG+1-s)) u_tw (.clk, .rst, .sop(sb), .d(b), .sop_o(so), .q(y));
    end else begin : g_tw
      assign so = sb;
      assign y  = b;
    end
  end
  assign sop_o = st[LOG-1].so;
  assign q     = st[LOG-1].y;
endmodule

// Division by 2^(sh+2) with rounding, limited to WO bits. Two clocks.
module radar_scale #(parameter int NCH = 8, WI = 28, WO = 18) (
  input  logic                          clk,
  input  logic [2:0]                    sh,
  input  logic [NCH-1:0][1:0][WI-1:0]   d,
  output logic [NCH-1:0][1:0][WO-1:0]   q,
  output logic                          sat          // some lane was limited
);
  logic [NCH-1:0][1:0] lim;
  for (genvar c = 0; c < NCH; c++) begin : lane
    for (genvar p = 0; p < 2; p++) begin : part
      logic signed [WI:0] v;
      wire over = v[WI:WO-1] != {(WI-WO+2){v[WI]}};
      always_ff @(posedge clk) begin
        v         <= ((WI+1)'($signed(d[c][p])) + ((WI+1)'(2) <<< sh)) >>> (4'(sh) + 4'd2);
        q[c][p]   <= over ? {v[WI], {(WO-1){!v[WI]}}} : v[WO-1:0];
        lim[c][p] <= over;
      end
    end
  end
  assign sat = |lim;
endmodule

// Sum of 2^LOG signed numbers, LOG clocks
module radar_sum #(parameter int LOG = 3, W = 36) (
  input  logic                          clk,
  input  logic [(1<<LOG)-1:0][W-1:0]    d,
  output logic signed [W+LOG-1:0]       q
);
  for (genvar l = 0; l <= LOG; l++) begin : lv
    logic [(1 << (LOG-l))-1:0][W+l-1:0] v;
    if (l == 0) begin : g
      assign v = d;
    end else begin : g
      for (genvar i = 0; i < (1 << (LOG-l)); i++) begin : n
        always_ff @(posedge clk) v[i] <= (W+l)'($signed(lv[l-1].v[2*i])) + (W+l)'($signed(lv[l-1].v[2*i+1]));
      end
    end
  end
  assign q = lv[LOG].v[0];
endmodule

// Unsigned product of a wide and a narrow number, split into two multipliers. Three clocks.
module radar_mulw #(parameter int WA = 44, WB = 8) (
  input  logic             clk,
  input  logic [WA-1:0]    a,
  input  logic [WB-1:0]    b,
  output logic [WA+WB-1:0] p
);
  localparam int L = 22;
  logic [WA-1:0]      a1;
  logic [WB-1:0]      b1;
  logic [L+WB-1:0]    lo;
  logic [WA-L+WB-1:0] hi;
  always_ff @(posedge clk) begin
    a1 <= a;
    b1 <= b;
    lo <= a1[L-1:0] * b1;
    hi <= a1[WA-1:L] * b1;
    p  <= {hi, L'(0)} + (WA+WB)'(lo);
  end
endmodule

// CFAR detection. Rows (range bins) arrive in order, each as 2^LD powers in any order of the Doppler bins, at least
// 2^(LD+1) clocks apart. The decision for a row follows TR+GR rows later.
module radar_cfar #(parameter int LR = 9, LD = 7, PW = 40, TR = 8, GR = 2, TD = 8, GD = 2) (
  input  logic          clk, rst,
  input  logic [7:0]    alpha_r, alpha_d,
  input  logic          p_valid, p_last,               // p_last: last power of the row
  input  logic          p_row0,                        // parity of the row
  input  logic [LD-1:0] p_dop,
  input  logic [PW-1:0] p,
  output logic          hit, done,                     // done: one clock after the last cell of the frame
  output logic [LR-1:0] hit_row,
  output logic [LD-1:0] hit_dop,
  output logic [PW-1:0] hit_p
);
  localparam int NR = 1 << LR, ND = 1 << LD, WR = TR + GR, WD = TD + GD;
  localparam int PER = ND + 2*WD + 8;                  // clocks per row of the scan
  localparam int NW = $clog2(2*TR + 1), SW = PW + $clog2(TR), TW = $clog2(PER);
  localparam int CW = PW + NW + 12;

  // ---- scan: one pass over the Doppler bins per row, and WR passes with empty rows at the end ----
  logic [LR:0]   r;                                    // row that enters; the row under test is r - WR
  logic          run, waiting, tail;
  logic [TW-1:0] t;                                    // clocks since the pass started
  logic          t_end;
  wire           go   = (waiting || tail) && !run && t_end;
  wire           real_ = r < (LR+1)'(NR);
  logic [LR:0]   r_next;
  logic          v1;
  logic [LD-1:0] d, d1;
  always_ff @(posedge clk) begin
    t       <= go ? '0 : t_end ? t : t + TW'(1);
    t_end   <= !go && (t_end || t == TW'(PER-3));
    waiting <= (waiting && !go) || (p_valid && p_last);
    if (go) begin
      run    <= 1'b1;
      d      <= '0;
      r      <= r_next;
      r_next <= r_next == (LR+1)'(NR + WR - 1) ? '0 : r_next + (LR+1)'(1);
      tail   <= r_next >= (LR+1)'(NR - 1) && r_next != (LR+1)'(NR + WR - 1);
    end else if (run) begin
      d <= d + LD'(1);
      if (d == '1) run <= 1'b0;
    end
    v1 <= run;
    d1 <= d;
    if (rst) begin
      run <= 1'b0; waiting <= 1'b0; tail <= 1'b0; r_next <= '0; t_end <= 1'b1; v1 <= 1'b0;
    end
  end

  // ---- row delays: the powers of one Doppler bin at rows r, r-TR, .. ----
  function automatic int len(input int i);             // rows of each segment
    return i == 0 || i == 5 ? TR : i == 1 ? GR - 1 : i == 4 ? GR : 1;
  endfunction
  function automatic int off(input int i);             // row r - off comes out of segment i
    return i == 0 ? TR : i == 1 ? WR - 1 : i == 2 ? WR : i == 3 ? WR + 1 : i == 4 ? WR + 1 + GR : WR + 1 + WR;
  endfunction
  logic [PW-1:0]      p_in;
  logic [5:0][PW-1:0] seg, tap;
  logic [5:0]         tap_ok;                          // the row exists in this frame
  radar_ram #(.DW(PW), .AW(LD+1)) u_row (.clk, .we(p_valid), .wa({p_row0, p_dop}), .ra({r[0], d}), .d(p), .q(p_in));
  wire [PW-1:0] newest = real_ ? p_in : '0;
  for (genvar i = 0; i < 6; i++) begin : sg
    localparam int L = len(i), O = off(i), LW = L > 1 ? $clog2(L) : 1;
    logic [LW-1:0] ptr;                                // row within the segment
    logic [PW-1:0] sd, sq;
    assign seg[i] = sq;
    if (i == 0) begin : g_d
      assign sd = newest;
    end else begin : g_d
      assign sd = seg[i-1];
    end
    always_ff @(posedge clk) begin
      if (rst) ptr <= '0;
      else if (v1 && d1 == '1) ptr <= ptr == LW'(L-1) ? '0 : ptr + LW'(1);
      if (go) tap_ok[i] <= r_next >= (LR+1)'(O);
    end
    if (L > 1) begin : g
      radar_ram #(.DW(PW), .AW(LW+LD), .DEPTH(L*ND)) u (.clk, .we(v1), .wa({ptr, d1}), .ra({ptr, d}),
        .d(sd), .q(sq));
    end else begin : g
      radar_ram #(.DW(PW), .AW(LD)) u (.clk, .we(v1), .wa(d1), .ra(d), .d(sd), .q(sq));
    end
    assign tap[i] = tap_ok[i] ? seg[i] : '0;
  end

  // ---- sums of the training rows above and below, kept for every Doppler bin ----
  logic [2*SW-1:0] sums;
  logic            r0;
  logic [SW-1:0]   up2, dn2;
  wire  [SW-1:0]   up = (r0 ? '0 : sums[2*SW-1:SW]) + SW'(newest) - SW'(tap[0]);
  wire  [SW-1:0]   dn = (r0 ? '0 : sums[SW-1:0]) + SW'(tap[4]) - SW'(tap[5]);
  radar_ram #(.DW(2*SW), .AW(LD)) u_sum (.clk, .we(v1), .wa(d1), .ra(d), .d({up, dn}), .q(sums));
  logic [NW-1:0]   n_up, n_dn, n_all;                  // number of rows in them
  always_ff @(posedge clk) begin
    if (go) begin
      r0   <= r_next == '0;
      n_up <= (r_next == '0 ? '0 : n_up) + NW'(r_next < (LR+1)'(NR)) - NW'(r_next >= (LR+1)'(TR) && r_next < (LR+1)'(NR + TR));
      n_dn <= (r_next == '0 ? '0 : n_dn) + NW'(r_next >= (LR+1)'(off(4))) - NW'(r_next >= (LR+1)'(off(5)));
    end
    n_all <= n_up + n_dn;
  end

  // ---- comparison along range ----
  logic [6:0]         v;                               // v[i]: clock i+2 of the pipeline
  logic [6:0][LD-1:0] dd;
  logic [5:0][PW:0]   c;                               // {peak, power}
  logic [SW:0]        s_r;
  logic [PW+NW-1:0]   m_p;
  logic [SW+8:0]      m_s;
  logic               ok_r;
  always_ff @(posedge clk) begin
    up2 <= up;
    dn2 <= dn;
    s_r <= (SW+1)'(up2) + (SW+1)'(dn2);
    c   <= {c[4:0], {tap[2] > tap[3] && tap[2] >= tap[1], tap[2]}};
    v   <= rst ? '0 : {v[5:0], v1 && tap_ok[2]};
    dd  <= {dd[5:0], d1};
    ok_r <= c[4][PW] && CW'(m_p) << 4 > CW'(m_s);
  end
  radar_mulw #(.WA(SW+1), .WB(8))  u_ms (.clk, .a(s_r), .b(alpha_r), .p(m_s));
  radar_mulw #(.WA(PW),   .WB(NW)) u_mp (.clk, .a(c[1][PW-1:0]), .b(n_all), .p(m_p));

  // ---- the row again, with WD bins repeated at both ends ----
  localparam int IW = $clog2(ND + 2*WD + 1);
  logic          half, half2, run2, start2, w1, w1_ok;
  logic [IW-1:0] i2;
  logic [LR-1:0] row2, row_n;
  logic [PW:0]   q2;                                   // {passed along range, power}
  wire           wr_end = v[5] && dd[5] == '1;
  radar_ram #(.DW(PW+1), .AW(LD+1)) u_buf (.clk, .we(v[5]), .wa({half, dd[5]}), .ra({half2, LD'(i2) - LD'(WD)}),
    .d({ok_r, c[5][PW-1:0]}), .q(q2));
  always_ff @(posedge clk) begin
    start2 <= wr_end;
    if (wr_end) begin
      half  <= !half;
      half2 <= half;
      row2  <= row_n;
      row_n <= row_n + LR'(1);
    end
    if (start2) begin
      run2 <= 1'b1;
      i2   <= '0;
    end else if (run2) begin
      i2 <= i2 + IW'(1);
      if (i2 == IW'(ND + 2*WD - 1)) run2 <= 1'b0;
    end
    w1    <= run2;
    w1_ok <= run2 && i2 >= IW'(2*WD);
    if (rst) begin
      start2 <= 1'b0; run2 <= 1'b0; half <= 1'b0; row_n <= '0; w1 <= 1'b0; w1_ok <= 1'b0;
    end
  end

  // ---- comparison along Doppler: sh[WD] is the cell under test, sh[0] is WD bins above it ----
  localparam int SD = PW + $clog2(TD);
  logic [2*WD:0][PW:0] sh;
  logic [SD-1:0]       hi, lo;
  logic [SD:0]         s_d;
  logic [SD+8:0]       m_d;
  logic [5:0]          u;
  logic [4:0][PW:0]    e;                              // {passed so far, power}
  logic [LD-1:0]       dop;
  logic [LR-1:0]       row3;
  always_ff @(posedge clk) begin
    if (start2) begin
      sh <= '0;
      hi <= '0;
      lo <= '0;
    end else if (w1) begin
      sh <= {sh[2*WD-1:0], q2};
      hi <= hi + SD'(q2[PW-1:0]) - SD'(sh[TD-1][PW-1:0]);
      lo <= lo + SD'(sh[WD+GD][PW-1:0]) - SD'(sh[2*WD][PW-1:0]);
    end
    s_d <= (SD+1)'(hi) + (SD+1)'(lo);
    e   <= {e[3:0], {sh[WD][PW] && sh[WD][PW-1:0] > sh[WD+1][PW-1:0] && sh[WD][PW-1:0] >= sh[WD-1][PW-1:0], sh[WD][PW-1:0]}};
    u   <= rst ? '0 : {u[4:0], w1_ok};
    hit <= !rst && u[4] && e[3][PW] && (SD+9)'(e[3][PW-1:0]) << ($clog2(TD) + 5) > m_d;
    hit_p   <= e[3][PW-1:0];
    hit_dop <= dop;
    hit_row <= row3;
    if (u[3] && !u[4]) dop <= '0;
    else dop <= dop + LD'(1);
    done <= !rst && u[4] && !u[3] && row3 == '1;
  end
  always_ff @(posedge clk) if (u[2] && !u[3]) row3 <= row2;
  radar_mulw #(.WA(SD+1), .WB(8)) u_md (.clk, .a(s_d), .b(alpha_d), .p(m_d));
endmodule

// Beams of the array for one target. start: x holds the 2*NRX values of the cell (element 0 first) and stays
// until done. phase1 is the phase that the motion adds to the elements of transmitter 1, in units of
// 2 pi / 2^LP.
module radar_beams #(parameter int LCH = 4, W = 18, LA = 6, LP = 8, YW = W + LCH + 3) (
  input  logic                              clk, rst, start,
  input  logic [(1<<LCH)-1:0][1:0][W-1:0]   x,
  input  logic [LP-1:0]                     phase1,
  output logic                              done,
  output logic [LA-1:0]                     angle,
  output logic [2*YW-1:0]                   power
);
  localparam int NCH = 1 << LCH, LAT = LCH + 7;
  logic [LA-1:0]    a;
  logic             run;
  logic [LAT-1:0]   v;                                 // v[i]: beam under way, i+1 clocks after its phase
  logic [NCH-1:0][W+18:0] re, im;
  for (genvar c = 0; c < NCH; c++) begin : ch
    logic [LP-1:0] ph;
    logic [35:0]   cs;
    always_ff @(posedge clk)
      if (start) ph <= c >= NCH/2 ? phase1 : '0;
      else       ph <= ph + LP'(c << (LP-LA));
    radar_sincos #(.LOG(LP)) u_rom (.clk, .a(ph), .q(cs));
    logic signed [17:0]  co, si;
    logic signed [W+17:0] rc, is, ic, rs;
    wire signed [W-1:0]  xr = x[c][0], xi = x[c][1];
    always_ff @(posedge clk) begin
      {co, si} <= cs;
      rc <= xr * co;
      is <= xi * si;
      ic <= xi * co;
      rs <= xr * si;
      re[c] <= (W+19)'(rc) + (W+19)'(is);
      im[c] <= (W+19)'(ic) - (W+19)'(rs);
    end
  end
  logic signed [W+18+LCH:0] sr, si_;
  radar_sum #(.LOG(LCH), .W(W+19)) u_sr (.clk, .d(re), .q(sr));
  radar_sum #(.LOG(LCH), .W(W+19)) u_si (.clk, .d(im), .q(si_));
  logic signed [YW-1:0]   yr, yi;                      // 2 fraction bits
  logic signed [2*YW-1:0] rr, ii;
  logic [2*YW-1:0]        pw;
  logic [LA-1:0]          n;
  wire                    first = n == '0;
  always_ff @(posedge clk) begin
    if (start) begin
      run <= 1'b1;
      a   <= '0;
    end else if (run) begin
      a <= a + LA'(1);
      if (a == '1) run <= 1'b0;
    end
    v  <= {v[LAT-2:0], run};
    yr <= YW'((sr + (W+19+LCH)'(8192)) >>> 14);
    yi <= YW'((si_ + (W+19+LCH)'(8192)) >>> 14);
    rr <= yr * yr;
    ii <= yi * yi;
    pw <= rr + ii;
    n  <= v[LAT-1] ? n + LA'(1) : '0;
    if (v[LAT-1] && (first || pw > power)) begin
      power <= pw;
      angle <= n;
    end
    done <= !rst && v[LAT-1] && n == '1;
    if (rst) begin
      run <= 1'b0; v <= '0; n <= '0;
    end
  end
endmodule

module fmcw_radar #(
  parameter int NRX  = 8,
  parameter int LR   = 9,
  parameter int LD   = 7,
  parameter int LA   = 6,
  parameter int ADCW = 12,
  parameter int TR   = 8,
  parameter int GR   = 2,
  parameter int TD   = 8,
  parameter int GD   = 2,
  parameter int LDET = 10,
  localparam int W   = 18,
  localparam int LCH = $clog2(NRX) + 1,
  localparam int PW  = 2*W + LCH,
  localparam int BW  = 2*(W + LCH + 3)
) (
  input  logic                           clk,
  input  logic                           rst,
  input  logic [2:0]                     cfg_rshift,
  input  logic [2:0]                     cfg_dshift,
  input  logic [7:0]                     cfg_alpha_r,
  input  logic [7:0]                     cfg_alpha_d,
  input  logic                           in_valid,
  output logic                           in_ready,
  input  logic [NRX-1:0][1:0][ADCW-1:0]  in_data,
  output logic                           det_valid,
  input  logic                           det_ready,
  output logic                           det_eof,
  output logic [LR-1:0]                  det_range,
  output logic [LD-1:0]                  det_doppler,
  output logic [LA-1:0]                  det_angle,
  output logic [PW-1:0]                  det_power,
  output logic [BW-1:0]                  det_beam
);
  localparam int NR = 1 << LR, ND = 1 << LD;
  localparam int CA = LR + 1 + LD;                     // address in a cube bank: {range, transmitter, chirp}
  typedef struct packed {logic [2:0] rshift, dshift; logic [7:0] alpha_r, alpha_d;} cfg_t;

  // ---- chirp buffer: two banks per receiver; a bank is free again once its transform has begun, because the
  //      reader never stops and the writer cannot overtake it ----
  logic          ib_w, ib_r;                           // bank being written, bank to be read next
  logic [1:0]    ib_full;
  logic [LR-1:0] ib_n;
  logic [LD:0]   ib_chirp;
  cfg_t          cfg_in;                               // configuration of the frame being received
  wire           take = in_valid && in_ready;
  logic          rr, rr_start;                         // a chirp is being read
  logic [LR-1:0] rr_n;
  logic          rr_bank;
  logic [LD:0]   rr_next;                              // number of the next chirp to be read
  logic          cube_next;                            // cube bank it goes to
  logic [1:0]    busy;                                 // cube bank holds a frame that is not finished
  assign in_ready = !ib_full[ib_w];
  assign rr_start = ib_full[ib_r] && (!rr || rr_n == '1) && !(rr_next == '0 && busy[cube_next]);
  always_ff @(posedge clk) begin
    if (take) begin
      if (ib_n == '0 && ib_chirp == '0) cfg_in <= {cfg_rshift, cfg_dshift, cfg_alpha_r, cfg_alpha_d};
      ib_n <= ib_n + LR'(1);
      if (ib_n == '1) begin
        ib_w          <= !ib_w;
        ib_full[ib_w] <= 1'b1;
        ib_chirp      <= ib_chirp + (LD+1)'(1);
      end
    end
    rr_n <= rr_n + LR'(1);
    if (rr_start) begin
      rr            <= 1'b1;
      rr_n          <= '0;
      rr_bank       <= ib_r;
      ib_r          <= !ib_r;
      ib_full[ib_r] <= 1'b0;
      rr_next       <= rr_next + (LD+1)'(1);
      if (rr_next == '1) cube_next <= !cube_next;
    end else if (rr_n == '1) rr <= 1'b0;
    if (rst) begin
      ib_w <= 1'b0; ib_r <= 1'b0; ib_full <= '0; ib_n <= '0; ib_chirp <= '0;
      rr <= 1'b0; rr_next <= '0; cube_next <= 1'b0;
    end
  end
  logic [NRX-1:0][1:0][ADCW-1:0] ib_q;
  for (genvar c = 0; c < NRX; c++) begin : ib
    radar_ram #(.DW(2*ADCW), .AW(LR+1)) u (.clk, .we(take), .wa({ib_w, ib_n}), .ra({rr_bank, rr_n}), .d(in_data[c]), .q(ib_q[c]));
  end

  // ---- range transform ----
  localparam int RI = ADCW + 6, RO = RI + LR;
  logic [3:0]                  r_sop;
  logic                        rf_sop;
  logic [NRX-1:0][1:0][RI-1:0] rw;
  logic [NRX-1:0][1:0][RO-1:0] rf, rf1;
  radar_window #(.NCH(NRX), .LOG(LR), .WI(ADCW), .FR(6)) u_rwin (.clk, .a(rr_n), .d(ib_q), .q(rw));
  always_ff @(posedge clk) r_sop <= rst ? '0 : {r_sop[2:0], rr && rr_n == '0};
  radar_fft #(.NCH(NRX), .LOG(LR), .WI(RI)) u_rfft (.clk, .rst, .sop(r_sop[3]), .d(rw), .sop_o(rf_sop), .q(rf));

  // ---- range spectra into the cube ----
  cfg_t          cfg_r;                                // configuration of the frame at this point
  cfg_t [1:0]    cfg_b;                                // and of the frame in each bank
  logic          cw_run, cw_bank, cw_sat, cw_lim, r_done;
  logic [1:0]    cw_v;
  logic [LR-1:0] cw_n;
  logic [LD:0]   cw_chirp;
  logic [1:0][CA-1:0] cw_a;
  logic [NRX-1:0][1:0][W-1:0] rs;
  function automatic logic [LR-1:0] rev_r(input logic [LR-1:0] x);
    for (int i = 0; i < LR; i++) rev_r[i] = x[LR-1-i];
  endfunction
  function automatic logic [LD-1:0] rev_d(input logic [LD-1:0] x);
    for (int i = 0; i < LD; i++) rev_d[i] = x[LD-1-i];
  endfunction
  wire [LD:0] cw_chirp_n = cw_chirp + (LD+1)'(cw_run && cw_n == '1);   // the next spectrum may start in this clock
  wire cw_end = cw_v[1] && cw_a[1] == '1;              // bin NR-1 comes last, in the last chirp of transmitter 1
  always_ff @(posedge clk) begin
    rf1 <= rf;
    if (rf_sop) begin
      cw_run <= 1'b1;
      cw_n   <= '0;
      if (cw_chirp_n == '0) cfg_r <= cfg_in;
    end else if (cw_run) begin
      cw_n <= cw_n + LR'(1);
      if (cw_n == '1) cw_run <= 1'b0;
    end
    cw_chirp <= cw_chirp_n;
    cw_v <= {cw_v[0], cw_run};
    cw_a <= {cw_a[0], {rev_r(cw_n), cw_chirp[0], cw_chirp[LD:1]}};
    if (cw_v[1]) cw_sat <= cw_lim || (cw_sat && cw_a[1] != '0);
    if (cw_v[1] && cw_a[1] == '0) cfg_b[cw_bank] <= cfg_r;
    r_done <= !rst && cw_end;
    if (cw_end) cw_bank <= !cw_bank;
    if (rst) begin
      cw_run <= 1'b0; cw_v <= '0; cw_chirp <= '0; cw_bank <= 1'b0;
    end
  end
  radar_scale #(.NCH(NRX), .WI(RO), .WO(W)) u_rsc (.clk, .sh(cfg_r.rshift), .d(rf1), .q(rs), .sat(cw_lim));

  // ---- the cube ----
  logic                        pb;                     // bank being processed
  logic [CA-1:0]               c_ra;
  logic                        dw_v;
  logic [CA-1:0]               dw_a;
  logic [NRX-1:0][1:0][W-1:0]  dw_d, c_q;
  logic [1:0][NRX-1:0][1:0][W-1:0] bank_q;
  for (genvar b = 0; b < 2; b++) begin : bank
    wire proc = pb == 1'(b) && busy[b];
    for (genvar c = 0; c < NRX; c++) begin : rx
      radar_ram #(.DW(2*W), .AW(CA)) u (.clk, .we(proc ? dw_v : cw_v[1] && cw_bank == 1'(b)), .wa(proc ? dw_a : cw_a[1]),
        .ra(c_ra), .d(proc ? dw_d[c] : rs[c]), .q(bank_q[b][c]));
    end
  end
  always_ff @(posedge clk) c_q <= bank_q[pb];

  // ---- processing of a frame ----
  typedef enum logic [2:0] {P_IDLE, P_DOP, P_NEXT, P_POP, P_READ, P_BEAMS, P_OUT} state_t;
  state_t        st;
  cfg_t          cfg_p;
  logic          free, cf_done, dop_sat;
  logic [CA-1:0] dr_a;
  logic          dr_run, dr_end;
  logic [1:0]    range_sat;                            // of the frame in each bank
  assign free = st == P_OUT && det_ready && det_eof;
  always_ff @(posedge clk) begin
    if (r_done) range_sat[!cw_bank] <= cw_sat;
    for (int b = 0; b < 2; b++)
      busy[b] <= !rst && ((busy[b] && !(free && pb == 1'(b))) || (r_done && cw_bank != 1'(b)));
  end

  // Doppler transform
  localparam int DI = W + 2, DO = DI + LD;
  logic [5:0]                  d_sop;
  logic                        df_sop;
  logic [LD-1:0]               dr_a1;
  logic [NRX-1:0][1:0][DI-1:0] dwin;
  logic [NRX-1:0][1:0][DO-1:0] df;
  always_ff @(posedge clk) begin
    dr_a1 <= dr_a[LD-1:0];
    d_sop <= rst ? '0 : {d_sop[4:0], dr_run && dr_a[LD-1:0] == '0};
  end
  radar_window #(.NCH(NRX), .LOG(LD), .WI(W), .FR(2)) u_dwin (.clk, .a(dr_a1), .d(c_q), .q(dwin));
  radar_fft #(.NCH(NRX), .LOG(LD), .WI(DI)) u_dfft (.clk, .rst, .sop(d_sop[4]), .d(dwin), .sop_o(df_sop), .q(df));

  // write-back
  logic [NRX-1:0][1:0][DO-1:0] df1;
  logic                        dn_run, dn_lim;
  logic [CA-1:0]               dn;
  logic [1:0]                  dn_v;
  logic [1:0][CA-1:0]          dn_a;
  always_ff @(posedge clk) begin
    df1 <= df;
    if (df_sop) dn_run <= 1'b1;
    else if (dn[LD-1:0] == '1) dn_run <= 1'b0;
    if (st == P_IDLE) dn <= '0;
    else if (dn_run) dn <= dn + CA'(1);
    dn_v <= {dn_v[0], dn_run};
    dn_a <= {dn_a[0], {dn[CA-1:LD], rev_d(dn[LD-1:0])}};
    if (st == P_IDLE) dop_sat <= 1'b0;
    else if (dn_v[1] && dn_lim) dop_sat <= 1'b1;
    if (rst) begin
      dn_run <= 1'b0; dn_v <= '0;
    end
  end
  radar_scale #(.NCH(NRX), .WI(DO), .WO(W)) u_dsc (.clk, .sh(cfg_p.dshift), .d(df1), .q(dw_d), .sat(dn_lim));
  assign dw_v = dn_v[1];
  assign dw_a = dn_a[1];

  // power, added over the receivers and then over the transmitters
  localparam int LN = LCH - 1, LAT = LN + 2;           // clocks from the value to the sum over the receivers
  logic [NRX-1:0][2*W-1:0]   pr, pi_;
  logic [NRX-1:0][2*W:0]     ps;
  logic signed [2*W+LN:0]    prx;
  logic [LAT:0]              pv;
  logic [LAT:0][CA-1:0]      pa;
  logic [2*W+LN-1:0]         prx1, tx0;
  for (genvar c = 0; c < NRX; c++) begin : pwr
    wire signed [W-1:0] zr = dw_d[c][0], zi = dw_d[c][1];
    always_ff @(posedge clk) begin
      pr[c]  <= zr * zr;
      pi_[c] <= zi * zi;
      ps[c]  <= (2*W+1)'(pr[c]) + (2*W+1)'(pi_[c]);
    end
  end
  radar_sum #(.LOG(LN), .W(2*W+1)) u_prx (.clk, .d(ps), .q(prx));
  always_ff @(posedge clk) begin
    pv   <= rst ? '0 : {pv[LAT-1:0], dw_v};
    pa   <= {pa[LAT-1:0], dw_a};
    prx1 <= prx[2*W+LN-1:0];
  end
  wire pt = pa[LAT][LD];                               // transmitter
  radar_ram #(.DW(2*W+LN), .AW(LD)) u_tx0 (.clk, .we(pv[LAT] && !pt), .wa(pa[LAT][LD-1:0]), .ra(pa[LAT-1][LD-1:0]),
    .d(prx1), .q(tx0));

  // detection
  logic          hit;
  logic [LR-1:0] hit_row;
  logic [LD-1:0] hit_dop;
  logic [PW-1:0] hit_p;
  radar_cfar #(.LR(LR), .LD(LD), .PW(PW), .TR(TR), .GR(GR), .TD(TD), .GD(GD)) u_cfar (.clk, .rst,
    .alpha_r(cfg_p.alpha_r), .alpha_d(cfg_p.alpha_d), .p_valid(pv[LAT] && pt), .p_last(pa[LAT][LD-1:0] == '1),
    .p_row0(pa[LAT][LD+1]), .p_dop(pa[LAT][LD-1:0]), .p(PW'(prx1) + PW'(tx0)), .hit, .done(cf_done), .hit_row, .hit_dop, .hit_p);

  // list of targets
  logic [LDET:0]          n_hit, n_out;
  logic [15:0]            n_drop;
  logic [LR+LD+PW-1:0]    item;
  wire                    full = n_hit[LDET];
  radar_ram #(.DW(LR+LD+PW), .AW(LDET)) u_list (.clk, .we(hit && !full), .wa(n_hit[LDET-1:0]), .ra(n_out[LDET-1:0]),
    .d({hit_row, hit_dop, hit_p}), .q(item));
  always_ff @(posedge clk)
    if (st == P_IDLE) begin
      n_hit  <= '0;
      n_drop <= '0;
    end else if (hit) begin
      if (!full)             n_hit  <= n_hit + (LDET+1)'(1);
      else if (n_drop != '1) n_drop <= n_drop + 16'd1;
    end

  // ---- control and angle ----
  localparam int LP = LA > LD+1 ? LA : LD+1;           // phase resolution of the beams
  logic [2:0]                      rd;                 // clocks in P_READ
  logic [2*NRX-1:0][1:0][W-1:0]    x;                  // values of the 2*NRX elements
  logic                            b_done;
  logic [LA-1:0]                   b_angle;
  logic [BW-1:0]                   b_power;
  logic [LR-1:0]                   i_row;
  logic [LD-1:0]                   i_dop;
  logic [PW-1:0]                   i_p;
  assign {i_row, i_dop, i_p} = item;
  assign c_ra = st == P_DOP ? dr_a : {i_row, rd[0], i_dop};
  radar_beams #(.LCH(LCH), .W(W), .LA(LA), .LP(LP)) u_beams (.clk, .rst, .start(st == P_READ && rd == 3'd4), .x,
    .phase1(LP'($signed(i_dop)) << (LP-LD-1)), .done(b_done), .angle(b_angle), .power(b_power));
  always_ff @(posedge clk) begin
    dr_run <= st == P_DOP && (dr_run ? dr_a != '1 : dr_a == '0 && !dr_end);
    rd     <= st == P_READ ? rd + 3'd1 : '0;
    if (rd == 3'd2) x[NRX-1:0]     <= c_q;
    if (rd == 3'd3) x[2*NRX-1:NRX] <= c_q;
    case (st)
      P_IDLE: begin
        dr_a   <= '0;
        dr_end <= 1'b0;
        n_out  <= '0;
        if (busy[pb]) begin
          st    <= P_DOP;
          cfg_p <= cfg_b[pb];
        end
      end
      P_DOP: begin
        if (dr_run) begin
          dr_a <= dr_a + CA'(1);
          if (dr_a == '1) dr_end <= 1'b1;
        end
        if (cf_done) st <= P_NEXT;
      end
      P_NEXT: st <= n_out == n_hit ? P_OUT : P_POP;    // the list entry is read
      P_POP: st <= P_READ;
      P_READ: if (rd == 3'd4) st <= P_BEAMS;
      P_BEAMS: if (b_done) st <= P_OUT;
      P_OUT:
        if (det_ready) begin
          st    <= det_eof ? P_IDLE : P_NEXT;
          n_out <= n_out + (LDET+1)'(1);
          if (det_eof) pb <= !pb;
        end
      default: st <= P_IDLE;
    endcase
    if (rst) begin
      st <= P_IDLE; pb <= 1'b0; dr_run <= 1'b0;
    end
  end
  assign det_valid   = st == P_OUT;
  assign det_eof     = det_valid && n_out == n_hit;
  assign det_range   = det_eof ? '0 : i_row;
  assign det_doppler = det_eof ? '0 : i_dop;
  assign det_angle   = det_eof ? '0 : b_angle;
  assign det_beam    = det_eof ? '0 : b_power;
  assign det_power   = det_eof ? PW'({range_sat[pb] || dop_sat, n_drop, 16'(n_hit)}) : i_p;
endmodule
