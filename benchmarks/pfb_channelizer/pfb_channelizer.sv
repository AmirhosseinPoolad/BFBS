// pfb_channelizer: polyphase filter bank channelizer, four complex samples per clock.
//
// Splits a complex baseband stream into N equally spaced channels. Each channel is the input mixed
// down by k/N of the sample rate, low-pass filtered with a prototype filter of T*N coefficients and
// decimated by N (critically sampled). For output frame m = 0, 1, ... and channel k
//     y[n] = sum(i = 0..T-1) h[i*N + n] * x[(m-T+1+i)*N + n],   n = 0..N-1
//     X[k] = sum(n = 0..N-1) y[n] * exp(-2*pi*j*n*k/N)
// where x[0] is the first sample after reset and samples before it count as zero.
//
//   pfb_fir      one filter per input lane: history RAM, T coefficient RAMs, 2T multipliers, adder tree
//   pfb_bf2      radix-2 butterfly with feedback delay; pairs of them and a twiddle multiplier make
//                a radix-2^2 pipeline FFT of N/4 points, one per lane, all lanes sharing the control
//   pfb_cmul     twiddle multiplication, inside the lane FFTs and between them and the last step
//   pfb_dft4     4-point DFT across the lanes
//   pfb_reorder  bit-reversed to natural order in a single buffer
//
// Interface (synchronous, active-high reset)
//   coef_we, coef_addr, coef_data   write h[coef_addr], signed, 17 fraction bits. Load before the first
//                      sample; writing while samples are accepted gives undefined results for the
//                      frames in progress. Reset does not clear the coefficients.
//   fft_shift[b]       1: divide by 2 with rounding after butterfly level b (b = 0 first). Hold constant
//                      from reset on. With all ones a butterfly can saturate only by the rounding of a
//                      full-scale difference, by one LSB; twiddle products can still saturate.
//   in_valid, in_data  four consecutive samples, {x3, x2, x1, x0} with x0 first, each {im, re}. Always
//                      accepted; in_valid may have gaps. The first beat after reset starts frame 0.
//   out_valid, out_sof, out_index, out_data
//                      beat q = out_index carries channels {q+3N/4, q+N/2, q+N/4, q}, each {im, re};
//                      out_sof marks q = 0. There is no backpressure.
//   ovf[2:0]           sticky saturation flags: 0 filter, 1 FFT, 2 output rounding; cleared by ovf_clr
//                      (a saturation in the same clock wins) or reset. They also react to samples whose
//                      output frame has not appeared yet.
// The design holds no timer: data moves only as beats arrive, and the first beat of frame m leaves
// with beat (m+2)*N/4 - 1 of the input, counted from 0. An output beat appears exactly
//     13 + clog2(T) + 3*log2(N/4) + 5*log2(N/4)/2 - 2   (58 with the defaults)
// clocks after the input beat that releases it.
//
// Number formats: the filter output keeps WD bits with 17 - FSH fraction bits relative to the input
// LSB; the FFT works on WD bits; the output drops the WD - OW lowest bits. Every rounding is to the
// nearest value, ties to even, and every reduction in width saturates. With the defaults
//     out = X / 2^(number of ones in fft_shift)   (h scaled so that 1.0 = 2^17),
// and the filter output can reach four times the input full scale.
// Twiddle factors have 16 fraction bits.
//
// Parameters: N = 64, 256 or 1024 channels; T >= 2 taps per branch. IW, CW, WD, OW and FSH name the word
// lengths and are meant to stay at their defaults; other values have not been verified.

package pfb_pkg;
    // sine and cosine of x (radians, 30 fraction bits, 0..pi/4) by Taylor series, 30 fraction bits
    function automatic longint tay(input longint x, input bit cosine);
        longint t, s;
        t = cosine ? 64'sd1073741824 : x; s = t;
        for (int i = cosine ? 1 : 2; i < 13; i += 2) begin
            t = -((((t * x) >>> 30) * x) >>> 30) / (i * (i + 1));
            s += t;
        end
        tay = s;
    endfunction
    // round(65536 * cos) and round(-65536 * sin) of 2 pi k / m, m a multiple of 8, 0 <= k < m
    function automatic logic [35:0] twiddle(input int k, input int m);
        int o, r;
        longint x, c, s, u, v;
        o = k / (m / 8); r = k % (m / 8);
        if (o % 2 == 1) r = m / 8 - r;                      // distance to the nearest axis
        x = (64'sd6746518852 * r + m / 2) / m;              // 2 pi
        c = (tay(x, 1'b1) + 8192) >>> 14; s = (tay(x, 1'b0) + 8192) >>> 14;
        case (o)
        0:       begin u =  c; v =  s; end
        1:       begin u =  s; v =  c; end
        2:       begin u = -s; v =  c; end
        3:       begin u = -c; v =  s; end
        4:       begin u = -c; v = -s; end
        5:       begin u = -s; v = -c; end
        6:       begin u =  s; v = -c; end
        default: begin u =  c; v = -s; end
        endcase
        twiddle = {18'(u), 18'(-v)};
    endfunction
endpackage

// Drop SH low bits (nearest, ties to even) and saturate to OW bits. Combinational.
module pfb_round #(parameter int IW = 24, SH = 1, OW = 22) (
    input  logic signed [IW-1:0] x,
    output logic signed [OW-1:0] y,
    output logic                 sat
);
    logic signed [IW-SH:0] q;                   // one bit more for the carry
    if (SH == 1) begin : g_1
        assign q = $signed({x[IW-1], x[IW-1:1]}) + $signed({{IW-1{1'b0}}, x[0] & x[1]});
    end else begin : g_n
        wire up = x[SH-1] & (x[SH] | (|x[SH-2:0]));
        assign q = $signed({x[IW-1], x[IW-1:SH]}) + $signed({{IW-SH{1'b0}}, up});
    end
    assign sat = (q[IW-SH:OW-1] != {IW-SH-OW+2{q[IW-SH]}});
    assign y   = sat ? {q[IW-SH], {OW-1{~q[IW-SH]}}} : q[OW-1:0];
endmodule

// ---------------------------------------------------------------------------------------------
// Polyphase filter of one lane. All lanes run in step; the beat address comes from the top.
// ---------------------------------------------------------------------------------------------
module pfb_fir #(parameter int M = 256, T = 8, IW = 16, CW = 18, WD = 22, FSH = 13) (
    input  logic                     clk,
    input  logic [T-1:0]             c_we,      // one per tap
    input  logic [$clog2(M)-1:0]     c_addr,
    input  logic [CW-1:0]            c_data,
    input  logic                     v0,
    input  logic [$clog2(M)-1:0]     a0,
    input  logic [2*IW-1:0]          x0,
    input  logic                     v1,        // v0 one clock later
    input  logic [$clog2(M)-1:0]     a1,
    input  logic [T-1:0]             live1,     // the sample of tap i exists
    output logic signed [WD-1:0]     yr, yi,    // 4 + clog2(T) clocks after x0
    output logic                     sat
);
    localparam int LT = $clog2(T), PW = IW + CW, AW = PW + LT, TT = 1 << LT;
    logic [(T-1)*2*IW-1:0] hist [0:M-1];        // the T-1 samples before the current one, newest lowest
    logic [(T-1)*2*IW-1:0] h1;
    logic [2*IW-1:0]       x1;
    wire  [T*2*IW-1:0]     all1 = {h1, x1};     // age 0 lowest
    always_ff @(posedge clk) begin
        h1 <= hist[a0];
        x1 <= x0;
        if (v1) hist[a1] <= all1[(T-1)*2*IW-1:0];
    end
    // adder tree: node i of level l, level 0 holds the products
    for (genvar l = 0; l <= LT; l++) begin : g_l
        for (genvar i = 0; i < (TT >> l); i++) begin : g_n
            logic signed [PW+l-1:0] nr, ni;
            if (l > 0) begin : g_add
                always_ff @(posedge clk) begin
                    nr <= g_l[l-1].g_n[2*i].nr + g_l[l-1].g_n[2*i+1].nr;
                    ni <= g_l[l-1].g_n[2*i].ni + g_l[l-1].g_n[2*i+1].ni;
                end
            end else if (i < T) begin : g_tap
                logic [CW-1:0]        cmem [0:M-1];
                logic signed [CW-1:0] c1, c2;
                logic signed [IW-1:0] r2, i2;
                wire  [2*IW-1:0]      s1 = all1[(T-1-i)*2*IW +: 2*IW];
                always_ff @(posedge clk) begin
                    if (c_we[i]) cmem[c_addr] <= c_data;
                    c1 <= cmem[a0];
                    c2 <= c1;
                    r2 <= live1[i] ? s1[IW-1:0] : '0;
                    i2 <= live1[i] ? s1[2*IW-1:IW] : '0;
                    nr <= r2 * c2;
                    ni <= i2 * c2;
                end
            end else begin : g_pad              // T is not a power of two
                assign nr = '0;
                assign ni = '0;
            end
        end
    end
    logic signed [WD-1:0] qr, qi;
    logic                 tr, ti;
    pfb_round #(.IW(AW), .SH(FSH), .OW(WD)) u_r (.x(g_l[LT].g_n[0].nr), .y(qr), .sat(tr));
    pfb_round #(.IW(AW), .SH(FSH), .OW(WD)) u_i (.x(g_l[LT].g_n[0].ni), .y(qi), .sat(ti));
    always_ff @(posedge clk) begin yr <= qr; yi <= qi; sat <= tr | ti; end
endmodule

// ---------------------------------------------------------------------------------------------
// Butterfly with feedback delay of D beats, four lanes. During the first D beats of each 2D the input is
// stored and the differences of the previous round leave; then sums leave and differences are
// stored. ROT = 1 multiplies the lower input by -j in the second half of each 4D beats. Three
// clocks from input to output; the first D beats after reset give no output.
// ---------------------------------------------------------------------------------------------
module pfb_bf2 #(parameter int D = 16, WD = 22, ROT = 0) (
    input  logic                clk, rst, shift,
    input  logic                iv,
    input  logic [8*WD-1:0]     id,
    output logic                ov,
    output logic [8*WD-1:0]     od,
    output logic                sat
);
    localparam int LD = $clog2(D), RW = WD + 1;     // RW holds an unrounded sum
    logic [LD+1:0]     c0, c1;                      // beats modulo 4D
    logic              full;                        // D beats have been stored
    logic              v1, v2, e1;                  // e1: this beat gives an output
    logic [8*RW-1:0]   x1, fb, wr, raw;
    wire               sel1 = c1[LD];
    always_ff @(posedge clk) begin
        if (rst) begin c0 <= '0; full <= 1'b0; v1 <= 1'b0; e1 <= 1'b0; v2 <= 1'b0; ov <= 1'b0; end
        else begin
            v1 <= iv; e1 <= iv & full; v2 <= e1; ov <= v2;
            if (iv) begin
                c0 <= c0 + 1'b1;
                if (c0 == (LD+2)'(D - 1)) full <= 1'b1;
            end
        end
        c1 <= c0;
    end
    // feedback delay, written with the beat in the second clock
    if (D >= 16) begin : g_ram
        logic [8*RW-1:0] mem [0:D-1];
        always_ff @(posedge clk) begin
            fb <= mem[c0[LD-1:0]];
            if (v1) mem[c1[LD-1:0]] <= wr;
        end
    end else begin : g_reg
        logic [D*8*RW-1:0] sr;
        always_ff @(posedge clk) if (v1) sr <= (D*8*RW)'({sr, wr});
        assign fb = sr[(D-1)*8*RW +: 8*RW];
    end
    logic [7:0] st;
    for (genvar l = 0; l < 4; l++) begin : g_lane
        wire signed [RW-1:0] ir = $signed(id[2*l*WD +: WD]);
        wire signed [RW-1:0] ii = $signed(id[(2*l+1)*WD +: WD]);
        wire                 rot = (ROT != 0) & (&c0[LD+1:LD]);
        logic signed [RW-1:0] xr, xi;
        wire signed [RW-1:0] fr = fb[2*l*RW +: RW];
        wire signed [RW-1:0] fi = fb[(2*l+1)*RW +: RW];
        logic signed [RW-1:0] ur, ui;
        always_ff @(posedge clk) begin
            xr <= rot ? ii : ir;                    // -j * (a + jb) = b - ja
            xi <= rot ? -ir : ii;
            ur <= sel1 ? fr + xr : fr;
            ui <= sel1 ? fi + xi : fi;
        end
        assign wr[2*l*RW +: RW]     = sel1 ? fr - xr : xr;
        assign wr[(2*l+1)*RW +: RW] = sel1 ? fi - xi : xi;
        pfb_scale #(.WD(WD)) u_r (.clk(clk), .shift(shift), .x(ur), .y(od[2*l*WD +: WD]), .sat(st[2*l]));
        pfb_scale #(.WD(WD)) u_i (.clk(clk), .shift(shift), .x(ui), .y(od[(2*l+1)*WD +: WD]), .sat(st[2*l+1]));
    end
    assign sat = ov & (|st);
endmodule

// WD+1 bits to WD bits: divide by two with rounding, or saturate only. One register.
module pfb_scale #(parameter int WD = 22) (
    input  logic                 clk, shift,
    input  logic signed [WD:0]   x,
    output logic signed [WD-1:0] y,
    output logic                 sat
);
    logic signed [WD-1:0] yh;
    logic                 sh;
    wire                  s1 = x[WD] ^ x[WD-1];
    pfb_round #(.IW(WD+1), .SH(1), .OW(WD)) u_h (.x(x), .y(yh), .sat(sh));
    always_ff @(posedge clk) begin
        y   <= shift ? yh : s1 ? {x[WD], {WD-1{~x[WD]}}} : x[WD-1:0];
        sat <= shift ? sh : s1;
    end
endmodule

// ---------------------------------------------------------------------------------------------
// Complex multiplication by a twiddle factor {cos, sin}, 16 fraction bits. Three clocks.
// ---------------------------------------------------------------------------------------------
module pfb_cmul #(parameter int WD = 22) (
    input  logic                 clk,
    input  logic signed [WD-1:0] ar, ai,
    input  logic [35:0]          w,
    output logic signed [WD-1:0] yr, yi,
    output logic                 sat
);
    // |w| <= 2^16, so the products and their sums stay below sqrt(2) * 2^(WD-1+16)
    logic signed [WD+16:0] rr, ii, ri, ir, sr, si;
    logic signed [WD-1:0]  qr, qi;
    logic                  tr, ti;
    wire  signed [17:0]    c = w[35:18], s = w[17:0];
    always_ff @(posedge clk) begin
        rr <= ar * c; ii <= ai * s; ri <= ar * s; ir <= ai * c;
        sr <= rr - ii; si <= ri + ir;
        yr <= qr; yi <= qi; sat <= tr | ti;
    end
    pfb_round #(.IW(WD+17), .SH(16), .OW(WD)) u_r (.x(sr), .y(qr), .sat(tr));
    pfb_round #(.IW(WD+17), .SH(16), .OW(WD)) u_i (.x(si), .y(qi), .sat(ti));
endmodule

// Twiddle table of size M with a registered output: word k = exp(-2 pi j k / M)
module pfb_rom import pfb_pkg::*; #(parameter int M = 1024) (
    input  logic                 clk,
    input  logic [$clog2(M)-1:0] a,
    output logic [35:0]          q
);
    logic [35:0] rom [0:M-1];
    initial for (int k = 0; k < M; k++) rom[k] = twiddle(k, M);
    always_ff @(posedge clk) q <= rom[a];
endmodule

// ---------------------------------------------------------------------------------------------
// Twiddle multiplication after a pair of butterflies working on blocks of M beats: beat {k1, k2, n}
// of a block is multiplied by exp(-2 pi j n (k1 + 2 k2) / M). Five clocks.
// ---------------------------------------------------------------------------------------------
module pfb_twiddle #(parameter int M = 256, WD = 22) (
    input  logic                clk, rst,
    input  logic                iv,
    input  logic [8*WD-1:0]     id,
    output logic                ov,
    output logic [8*WD-1:0]     od,
    output logic                sat
);
    localparam int LM = $clog2(M);
    logic [LM-1:0]   c, e1;
    logic [8*WD-1:0] d1, d2;
    logic [35:0]     w2;
    logic [4:0]      v;
    logic [3:0]      st;
    wire  [LM-1:0]   n = {2'b00, c[LM-3:0]};
    always_ff @(posedge clk) begin
        if (rst) begin c <= '0; v <= '0; end
        else begin
            v <= {v[3:0], iv};
            if (iv) c <= c + 1'b1;
        end
        e1 <= (c[LM-1] ? n : '0) + (c[LM-2] ? n << 1 : '0);
        d1 <= id; d2 <= d1;
    end
    pfb_rom #(.M(M)) u_rom (.clk(clk), .a(e1), .q(w2));
    for (genvar l = 0; l < 4; l++) begin : g_lane
        pfb_cmul #(.WD(WD)) u_m (.clk(clk), .ar(d2[2*l*WD +: WD]), .ai(d2[(2*l+1)*WD +: WD]), .w(w2),
                                 .yr(od[2*l*WD +: WD]), .yi(od[(2*l+1)*WD +: WD]), .sat(st[l]));
    end
    assign ov  = v[4];
    assign sat = ov & (|st);
endmodule

// ---------------------------------------------------------------------------------------------
// Combines the lane FFTs: lane l is multiplied by exp(-2 pi j l q / N), q the (bit-reversed) index of
// the beat, then a 4-point DFT across the lanes in two butterfly levels. Nine clocks.
// ---------------------------------------------------------------------------------------------
module pfb_dft4 #(parameter int N = 1024, WD = 22) (
    input  logic                clk, rst,
    input  logic [1:0]          shift,
    input  logic                iv,
    input  logic [8*WD-1:0]     id,
    output logic                ov,
    output logic [8*WD-1:0]     od,
    output logic                sat
);
    localparam int LN = $clog2(N), LM = LN - 2;
    logic [LM-1:0]   c, q0;
    logic [3:1][LN-1:0] e1;
    logic [8*WD-1:0] d1, d2, m, a;              // m: after the twiddles, a: after the first level
    logic [8:0]      v;
    logic [2:0]      sm;
    logic [WD*2-1:0] z3, z4;
    logic [7:0]      sa, sb;
    for (genvar i = 0; i < LM; i++) assign q0[i] = c[LM-1-i];
    always_ff @(posedge clk) begin
        if (rst) begin c <= '0; v <= '0; end
        else begin
            v <= {v[7:0], iv};
            if (iv) c <= c + 1'b1;
        end
        e1[1] <= LN'(q0);
        e1[2] <= LN'({q0, 1'b0});
        e1[3] <= LN'(q0) + LN'({q0, 1'b0});
        d1 <= id; d2 <= d1;
        z3 <= d2[0 +: 2*WD]; z4 <= z3; m[0 +: 2*WD] <= z4;      // lane 0 has no twiddle
    end
    for (genvar l = 1; l < 4; l++) begin : g_tw
        logic [35:0] w2;
        pfb_rom  #(.M(N))   u_rom (.clk(clk), .a(e1[l]), .q(w2));
        pfb_cmul #(.WD(WD)) u_m (.clk(clk), .ar(d2[2*l*WD +: WD]), .ai(d2[(2*l+1)*WD +: WD]), .w(w2),
                                 .yr(m[2*l*WD +: WD]), .yi(m[(2*l+1)*WD +: WD]), .sat(sm[l-1]));
    end
    // level 1: a0 = m0 + m2, a1 = m0 - m2, a2 = m1 + m3, a3 = m1 - m3
    // level 2: r0 = a0 + a2, r1 = a1 - j a3, r2 = a0 - a2, r3 = a1 + j a3
    for (genvar p = 0; p < 4; p++) begin : g_c     // {lane pair, component}
        wire signed [WD:0] x = $signed(m[p*WD +: WD]), y = $signed(m[(p+4)*WD +: WD]);
        wire signed [WD:0] f = $signed(a[(p % 2)*WD + (p / 2)*2*WD +: WD]);
        wire signed [WD:0] g = (p == 2) ? $signed(a[7*WD +: WD]) : (p == 3) ? $signed(a[6*WD +: WD]) : $signed(a[(4+p)*WD +: WD]);
        localparam int IA = (p / 2) * 4 + p % 2;        // where the sum of level 1 goes
        logic signed [WD:0] s1, t1, s2, t2;
        always_ff @(posedge clk) begin
            s1 <= x + y;
            t1 <= x - y;
            // -j (u + jw) = w - ju, so output 1 takes +im(a3) in re and -re(a3) in im
            s2 <= (p == 3) ? f - g : f + g;
            t2 <= (p == 3) ? f + g : f - g;
        end
        pfb_scale #(.WD(WD)) u_a (.clk(clk), .shift(shift[0]), .x(s1), .y(a[IA*WD +: WD]), .sat(sa[2*p]));
        pfb_scale #(.WD(WD)) u_b (.clk(clk), .shift(shift[0]), .x(t1), .y(a[(IA+2)*WD +: WD]), .sat(sa[2*p+1]));
        pfb_scale #(.WD(WD)) u_c (.clk(clk), .shift(shift[1]), .x(s2), .y(od[p*WD +: WD]), .sat(sb[2*p]));
        pfb_scale #(.WD(WD)) u_d (.clk(clk), .shift(shift[1]), .x(t2), .y(od[(p+4)*WD +: WD]), .sat(sb[2*p+1]));
    end
    assign ov  = v[8];
    assign sat = (v[4] & (|sm)) | (v[6] & (|sa)) | (v[8] & (|sb));
endmodule

// ---------------------------------------------------------------------------------------------
// Beats of a frame of M arrive in bit-reversed order and leave in natural order. One buffer: each
// frame is written to the places the previous one is read from, so the address order alternates
// between linear and bit-reversed. The first frame after reset gives no output.
// ---------------------------------------------------------------------------------------------
module pfb_reorder #(parameter int M = 256, W = 144) (
    input  logic                 clk, rst,
    input  logic                 iv,
    input  logic [W-1:0]         id,
    output logic                 ov,
    output logic [$clog2(M)-1:0] oi,
    output logic [W-1:0]         od
);
    localparam int LM = $clog2(M);
    logic [W-1:0]  mem [0:M-1];
    logic [LM-1:0] c, r, a;
    logic          flip, full;
    for (genvar i = 0; i < LM; i++) assign r[i] = c[LM-1-i];
    assign a = flip ? r : c;
    always_ff @(posedge clk) begin
        if (rst) begin c <= '0; flip <= 1'b0; full <= 1'b0; ov <= 1'b0; end
        else begin
            ov <= iv & full;
            if (iv) begin
                c <= c + 1'b1;
                if (&c) begin flip <= ~flip; full <= 1'b1; end
            end
        end
        if (iv) begin
            od <= mem[a];
            mem[a] <= id;
            oi <= c;
        end
    end
endmodule

// ---------------------------------------------------------------------------------------------
module pfb_channelizer #(
    parameter int N   = 1024,                   // channels
    parameter int T   = 8,                      // taps per branch
    parameter int IW  = 16,                     // input component
    parameter int CW  = 18,                     // coefficient
    parameter int WD  = 22,                     // internal component
    parameter int OW  = 18,                     // output component
    parameter int FSH = 13                      // bits dropped after the filter
) (
    input  logic                     clk, rst,
    input  logic                     coef_we,
    input  logic [$clog2(N*T)-1:0]   coef_addr,
    input  logic [CW-1:0]            coef_data,
    input  logic [$clog2(N)-1:0]     fft_shift,
    input  logic                     in_valid,
    input  logic [8*IW-1:0]          in_data,
    output logic                     out_valid,
    output logic                     out_sof,
    output logic [$clog2(N)-3:0]     out_index,
    output logic [8*OW-1:0]          out_data,
    input  logic                     ovf_clr,
    output logic [2:0]               ovf
);
    localparam int LN = $clog2(N), M = N / 4, LM = LN - 2, S = LM / 2;     // S butterfly pairs per lane
    localparam int LT = $clog2(T), FD = LT + 4;                             // filter delay

    // ---- input registers, beat and frame counters ----
    logic            v0, v1;
    logic [8*IW-1:0] x0;
    logic [LM-1:0]   a0, a1;
    logic [T-1:0]    live0, live1;              // tap i has a sample; tap T-1 (the newest) always
    always_ff @(posedge clk) begin
        if (rst) begin v0 <= 1'b0; v1 <= 1'b0; a0 <= '0; live0 <= {1'b1, {T-1{1'b0}}}; end
        else begin
            v0 <= in_valid; v1 <= v0;
            if (v0) begin
                a0 <= a0 + 1'b1;
                if (&a0) live0 <= {1'b1, live0[T-1:1]};
            end
        end
        x0 <= in_data; a1 <= a0; live1 <= live0;
    end

    // ---- filters ----
    logic            cw1;
    logic [LN+$clog2(T)-1:0] ca1;
    logic [CW-1:0]   cd1;
    always_ff @(posedge clk) begin cw1 <= coef_we; ca1 <= coef_addr; cd1 <= coef_data; end
    logic [FD-2:0]   fv;
    logic [3:0]      fs;
    logic [8*WD-1:0] fd;
    always_ff @(posedge clk) if (rst) fv <= '0; else fv <= {fv[FD-3:0], v1};
    for (genvar l = 0; l < 4; l++) begin : g_fir
        logic [T-1:0] we;
        for (genvar i = 0; i < T; i++) assign we[i] = cw1 & (ca1[1:0] == 2'(l)) & (32'(ca1) >> LN == i);
        pfb_fir #(.M(M), .T(T), .IW(IW), .CW(CW), .WD(WD), .FSH(FSH)) u_f (
            .clk(clk), .c_we(we), .c_addr(ca1[LN-1:2]), .c_data(cd1), .v0(v0), .a0(a0), .x0(x0[2*l*IW +: 2*IW]),
            .v1(v1), .a1(a1), .live1(live1), .yr(fd[2*l*WD +: WD]), .yi(fd[(2*l+1)*WD +: WD]), .sat(fs[l]));
    end
    wire f_valid = fv[FD-2];

    // ---- lane FFTs: stage s works on blocks of M / 4^s beats ----
    wire             sv [0:S];
    wire  [8*WD-1:0] sd [0:S];
    wire  [S-1:0]    ss;
    assign sv[0] = f_valid;
    assign sd[0] = fd;
    for (genvar s = 0; s < S; s++) begin : g_s
        localparam int B = M >> (2 * s);
        wire             va, vb, ta, tb;
        wire  [8*WD-1:0] da, db;
        pfb_bf2 #(.D(B/2), .WD(WD), .ROT(0)) u_1 (.clk(clk), .rst(rst), .shift(fft_shift[2*s]), .iv(sv[s]), .id(sd[s]), .ov(va), .od(da), .sat(ta));
        pfb_bf2 #(.D(B/4), .WD(WD), .ROT(1)) u_2 (.clk(clk), .rst(rst), .shift(fft_shift[2*s+1]), .iv(va), .id(da), .ov(vb), .od(db), .sat(tb));
        if (B > 4) begin : g_tw
            wire tc;
            pfb_twiddle #(.M(B), .WD(WD)) u_t (.clk(clk), .rst(rst), .iv(vb), .id(db), .ov(sv[s+1]), .od(sd[s+1]), .sat(tc));
            assign ss[s] = ta | tb | tc;
        end else begin : g_last
            assign sv[s+1] = vb;
            assign sd[s+1] = db;
            assign ss[s] = ta | tb;
        end
    end

    // ---- across the lanes, output rounding, reorder ----
    logic            xv, xs, rv, ro;
    logic [8*WD-1:0] xd;
    logic [8*OW-1:0] rd, rq;
    logic [7:0]      rt;
    pfb_dft4 #(.N(N), .WD(WD)) u_dft4 (.clk(clk), .rst(rst), .shift(fft_shift[LN-1:LN-2]), .iv(sv[S]), .id(sd[S]), .ov(xv), .od(xd), .sat(xs));
    for (genvar i = 0; i < 8; i++) begin : g_o
        pfb_round #(.IW(WD), .SH(WD-OW), .OW(OW)) u_o (.x(xd[i*WD +: WD]), .y(rq[i*OW +: OW]), .sat(rt[i]));
    end
    always_ff @(posedge clk) begin
        if (rst) begin rv <= 1'b0; ro <= 1'b0; end
        else begin rv <= xv; ro <= xv & (|rt); end
        rd <= rq;
    end
    pfb_reorder #(.M(M), .W(8*OW)) u_ord (.clk(clk), .rst(rst), .iv(rv), .id(rd), .ov(out_valid), .oi(out_index), .od(out_data));
    assign out_sof = out_valid & (out_index == '0);

    // ---- saturation flags ----
    logic [2:0] of;
    always_ff @(posedge clk) begin
        if (rst) begin of <= '0; ovf <= '0; end
        else begin
            of  <= {ro, (|ss) | xs, f_valid & (|fs)};
            ovf <= (ovf_clr ? 3'b000 : ovf) | of;
        end
    end
endmodule
