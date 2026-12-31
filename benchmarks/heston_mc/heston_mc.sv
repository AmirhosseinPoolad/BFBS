// heston_mc: Monte Carlo pricer for the Heston stochastic-volatility model. NG groups of GL lanes; every lane advances one path by one time
// step per clock and works on L paths in turn, so NG*GL path steps are done per clock.
//
//   per lane:   two uniform generators -> Box-Muller -> z1, z2 -> step of x and v -> 2^x -> sum of S, largest and smallest x
//   per group:  payoff unit, one option of one path per clock -> sums per option          all groups: adder tree -> result memory
//
// Model, full-truncation Euler scheme, x = log2 S, v+ = max(v, 0), z1 and z2 independent standard normal numbers:
//   x' = x + MU - HDT * v+ + A * sqrt(v+) * z1                          dS = (r - q) S dt + sqrt(v) S dW1
//   v' = v + KT - KDT * v+ + B * sqrt(v+) * (RHO * z1 + RHC * z2)       dv = kappa (theta - v) dt + xi sqrt(v) dW2,  dW1 dW2 = rho dt
//   with  MU = (r - q) dt log2(e),  HDT = dt/2 log2(e),  A = sqrt(dt) log2(e),  B = xi sqrt(dt),  KT = kappa theta dt,  KDT = kappa dt,
//   RHO = rho,  RHC = sqrt(1 - rho^2).
//   x and v saturate at the ends of their range (S from 2^-8 to 2^8; choose the unit of money so that S starts near 1).
//
// A run: BATCHES times NG*GL*L paths of STEPS steps each. For each of the O options the sums over all paths of P, P^2 and P*S_T, where P is the
// payoff at the end, not discounted, and S_T the final price. The mean, its standard error and the use of S_T as control variate are left to the host (an
// option "call, strike 0" gives the sums of S_T and S_T^2).
//   Payoff: underlying U: 0 S_T   1 mean of S after steps 1 .. STEPS   2 largest S   3 smallest S (both with the start value)
//           call max(U - K, 0), put max(K - U, 0); digital: 1 where that is above 0
//           barrier: up is hit when the largest x >= H, down when the smallest x <= H; knock-out pays if not hit, knock-in if hit
//
// Random numbers: each lane has two LFSR113 generators (L'Ecuyer 1999), one for the radius, U1 = (n + 1/2) / 2^32, one for the angle, the upper 26
//   bits of n as a fraction of a turn. A run starts them from SEED: state word k (z1..z4) of generator g of lane i is fmix32(SEED + j * 9e3779b9h) | 80h,
//   j = 8*i + 4*g + k, with the finaliser fmix32 of MurmurHash3. A lane draws for its paths in turn, step after step. The results depend on
//   SEED and on NG*GL and L, not on timing.
//
// Number formats (Sa.b: sign, a integer and b fraction bits; Ua.b without sign)
//   x, v, X0, V0, KT, H: S3.28.  MU: S0.31.  HDT: U0.26.  A, B, KDT: U1.24, B at most 1.4.  RHO, RHC: S1.24, |.| <= 1.
//   v+ enters products as U3.23, sqrt(v+) is U2.24, z S3.22, RHO*z1 + RHC*z2 S4.22.  S, K, U, P: U8.24.  In P^2 and P*S_T both factors are rounded to U8.16.
//   ln, sqrt, sin, cos and 2^x come from tables of 256 or 512 parabolas, within 2^-25 of the exact function before scaling. Products are rounded half up.
//
// Host port: a transfer when cfg_valid && cfg_ready; writes wait while busy, reads do not. Reads answer with cfg_rvalid 2 clocks later.
//   0 write 1: start; read {batches finished [31:1], busy [0]}
//   1 STEPS   2 BATCHES   3 SEED   4 X0   5 V0   6 MU   7 HDT   8 A   9 B   10 RHO   11 RHC   12 KT   13 KDT
//     STEPS 1..8191, 0 counts as 8192; the sum of S holds 4096 steps at any price, more only while it is below 2^20.
//     BATCHES 1..2^27-1, 0 counts as 2^27; the sums hold 2^32 paths at any price. MU is rounded to 2^-28, so its bits 1 and 0 have no effect.
//   14 ASH 0..15, 2^ASH >= STEPS   15 INV U1.24     the mean of S is taken as sum * INV / 2^ASH, saturated: INV = 2^ASH / STEPS, smallest ASH
//   64 + 4*o + {0 K, 1 H, 2 kind}   kind: [1:0] underlying  [2] put  [3] digital  [4] barrier  [5] up  [6] knock-in
//   128 + 8*o + w, read only: w = 0,1 sum of P (.24)   2,3,4 sum of P^2 (.32)   5,6,7 sum of P*S_T (.32), low word first; 0 before the first run has ended
//   Registers read back without the bits they do not have. Other addresses read as 0. Each read sees the results of the last run completed at request acceptance.
// Reset (one clock is enough) stops a run, clears all registers and makes the results read as 0. Transfers in a clock with rst high have no effect.
//
// Time of a run: 8*NG*GL clocks for the seeds, then BATCHES * STEPS * L clocks, and about GL*O*L for the payoffs of the last batch. The payoff
//   units work beside the next batch; when STEPS < GL*O its last step waits for them.
// Parameters: NG 1..64; GL, L, O powers of two, GL 2..16, L 32..256, O 4..16. The default has 2 groups of 8 lanes. A group adds throughput
//   and no new function. Simulated as NG x GL, L, O: 1x2, 32, 4; 3x4, 64, 16; 1x2, 256, 8; 2x8, 64, 8 (default); 20x8, 64, 8; 64x16, 32, 4.

// Tables of the functions: per segment {value at the left end [64:36], slope [35:14], curvature [13:0]}, all with 28 fraction bits and x counted in
// segments, for the parabola through the ends and the middle of the segment. The tables are computed once here, the ROMs of the lanes copy them.
package hm_tables;
    localparam int LN = 0, SIN = 1, COS = 2, POW = 3, ROOT = 4;

    function real f(input integer kind, input integer i, input real x);
        real t;
        begin
            t = ((i % 256) + x) / 256.0;
            case (kind)
                LN:      f = $ln(1.0 + t);
                SIN:     f = $sin(1.5707963267948966 * t);
                COS:     f = $cos(1.5707963267948966 * t);
                POW:     f = $exp(0.6931471805599453 * t);
                default: f = $sqrt((i >= 256) ? 2.0 + 2.0*t : 1.0 + t);
            endcase
        end
    endfunction
    function [64:0] entry(input integer kind, input integer i);
        real    y0, y1, y2;
        integer a, b, c;                    // a real assigned to an integer is rounded
        begin
            y0 = f(kind, i, 0.0);
            y1 = f(kind, i, 0.5);
            y2 = f(kind, i, 1.0);
            a  = 268435456.0 * y0;
            b  = 268435456.0 * (4.0*y1 - 3.0*y0 - y2);
            c  = 268435456.0 * (2.0*(y0 + y2) - 4.0*y1);
            entry = {a[28:0], b[21:0], c[13:0]};
        end
    endfunction
    function [256*65-1:0] table_of(input integer kind, input integer first);
        integer i;
        begin
            table_of = '0;
            for (i = 0; i < 256; i = i + 1) table_of[65*i +: 65] = entry(kind, first + i);
        end
    endfunction

    localparam [256*65-1:0] T_LN    = table_of(LN, 0);
    localparam [256*65-1:0] T_SIN   = table_of(SIN, 0);
    localparam [256*65-1:0] T_COS   = table_of(COS, 0);
    localparam [256*65-1:0] T_POW   = table_of(POW, 0);
    localparam [512*65-1:0] T_ROOT  = {table_of(ROOT, 256), table_of(ROOT, 0)};
endpackage

// y = f(x) for x in [0,1), y with 26 fraction bits, 6 clocks.
// KIND LN: ln(1+x)   SIN: sin(pi/2 x)   COS: cos(pi/2 x)   POW: 2^x   ROOT: sqrt(1+x), with odd = 1 sqrt(2+2x)
module hm_func #(
    parameter int KIND = 0
) (
    input  logic        clk,
    input  logic        odd,
    input  logic [23:0] x,
    output logic [26:0] y
);
    localparam int AB = (KIND == hm_tables::ROOT) ? 9 : 8;
    localparam [2**AB*65-1:0] T = (KIND == hm_tables::LN)  ? hm_tables::T_LN  : (KIND == hm_tables::SIN) ? hm_tables::T_SIN :
                                  (KIND == hm_tables::COS) ? hm_tables::T_COS : (KIND == hm_tables::POW) ? hm_tables::T_POW : hm_tables::T_ROOT;
    logic [64:0] rom [0:2**AB-1];
    logic [2**AB*65-1:0] all;               // the table as a variable: selecting from the parameter 256 times is very slow in simulation
    initial begin
        all = T;
        for (int i = 0; i < 2**AB; i++) rom[i] = all[65*i +: 65];
    end

    logic [64:0]        q1, q2;
    logic [15:0]        r1, r2, r3, r4;
    logic [28:0]        c3, c4, c5;
    logic signed [21:0] b3;
    logic signed [30:0] m3;
    logic signed [22:0] u4;
    logic signed [39:0] m5;
    logic signed [30:0] s5;
    assign s5 = $signed({2'b00, c5}) + 31'(m5 >>> 16) + 31'sd2;
    always_ff @(posedge clk) begin
        q1 <= rom[AB'({odd, x[23:16]})];
        r1 <= x[15:0];
        q2 <= q1;
        r2 <= r1;
        m3 <= $signed(q2[13:0]) * $signed({1'b0, r2});
        b3 <= q2[35:14];
        c3 <= q2[64:36];
        r3 <= r2;
        u4 <= 23'(b3) + 23'(m3 >>> 16);
        c4 <= c3;
        r4 <= r3;
        m5 <= u4 * $signed({1'b0, r4});
        c5 <= c4;
        y  <= s5[28:2];
    end
endmodule

// Square root of an integer: r = sqrt(n) * 2^11 (cut to an integer), n = 0 gives 0; 9 clocks
module hm_sqrt (
    input  logic        clk,
    input  logic [31:0] n,
    output logic [26:0] r
);
    logic [31:0]     n1;
    logic [4:0]      p, p1;                 // place of the leading one
    logic [23:0]     x2;
    logic            odd2;
    logic [26:0]     y8;
    logic [8:2][4:0] e;                     // {nonzero, places to shift down}
    always_comb begin
        p = '0;
        for (int i = 0; i < 32; i++) if (n[i]) p = 5'(i);
    end
    always_ff @(posedge clk) begin
        n1   <= n;
        p1   <= p;
        x2   <= 24'(({n1, 24'd0} << (5'd31 - p1)) >> 31);
        odd2 <= p1[0];
        e    <= {e[7:2], n1 != '0, ~p1[4:1]};
        r    <= e[8][4] ? y8 >> e[8][3:0] : '0;
    end
    hm_func #(.KIND(hm_tables::ROOT)) root (.clk, .odd(odd2), .x(x2), .y(y8));
endmodule

// S = 2^x, x S3.28, S U8.24; 7 clocks
module hm_exp2 (
    input  logic        clk,
    input  logic [31:0] x,
    output logic [31:0] s
);
    logic [26:0]     y;
    logic [6:1][3:0] e;                     // 7 - integer part
    hm_func #(.KIND(hm_tables::POW)) pow (.clk, .odd(1'b0), .x(x[27:4]), .y);
    always_ff @(posedge clk) begin
        e <= {e[5:1], 4'd7 - x[31:28]};
        s <= {y, 5'd0} >> e[6];
    end
endmodule

// LFSR113, one number per clock with step
module hm_lfsr113 (
    input  logic        clk,
    input  logic        load,
    input  logic [1:0]  word,
    input  logic [31:0] seed,
    input  logic        step,
    output logic [31:0] u
);
    logic [31:0] a, b, c, d, na, nb, nc, nd;
    assign na = {a[31:1], 1'b0} << 18 ^ (a << 6  ^ a) >> 13;
    assign nb = {b[31:3], 3'b0} << 2  ^ (b << 2  ^ b) >> 27;
    assign nc = {c[31:4], 4'b0} << 7  ^ (c << 13 ^ c) >> 21;
    assign nd = {d[31:7], 7'b0} << 13 ^ (d << 3  ^ d) >> 12;
    always_ff @(posedge clk) begin
        if (load) begin
            case (word)
                2'd0:    a <= seed;
                2'd1:    b <= seed;
                2'd2:    c <= seed;
                default: d <= seed;
            endcase
        end else if (step) begin
            a <= na;
            b <= nb;
            c <= nc;
            d <= nd;
        end
        if (step) u <= na ^ nb ^ nc ^ nd;
    end
endmodule

// One lane. The clock of a signal is counted from the token (go, slot, first, last) that starts the step: t_go[0] is the token itself.
module hm_lane #(
    parameter int L  = 64,
    parameter int SB = 6
) (
    input  logic                clk,
    input  logic                seed_a, seed_b,
    input  logic [1:0]          seed_word,
    input  logic [31:0]         seed,
    input  logic [36:0]         t_go, t_first, t_last,
    input  logic [36:0][SB-1:0] t_slot,
    input  logic [31:0]         x0, v0, mu, kt,
    input  logic [25:0]         hdt,
    input  logic [24:0]         sa, sb, kdt,
    input  logic [25:0]         rho, rhc,
    input  logic [SB-1:0]       rslot,          // results of the last finished batch, one clock
    output logic [31:0]         r_s, r_max, r_min,
    output logic [43:0]         r_sum
);
    // ---- radius: sqrt(-2 ln U1), U1 = m / 2^33 with m = 2n + 1
    logic [31:0]        n1, n2;
    logic [5:0]         p1, p2;                 // place of the leading one of m
    logic [23:0]        f3;
    logic [8:3][5:0]    k;                      // 33 - place
    logic [26:0]        ln9;
    logic [30:0]        kln2 [0:63];            // table of k * ln 2, 26 fraction bits
    logic [30:0]        kl9, g9;
    logic [31:0]        g10;                    // -2 ln U1, U6.26
    logic [26:0]        rad19;                  // U3.24
    logic [25:0]        rad20;                  // U3.23
    hm_lfsr113 gen_a (.clk, .load(seed_a), .word(seed_word), .seed, .step(t_go[0]), .u(n1));
    always_comb begin
        p1 = '0;
        for (int i = 0; i < 32; i++) if (n1[i]) p1 = 6'(i + 1);
    end
    initial for (int i = 0; i < 64; i++) kln2[i] = 31'(i * 46516320);
    assign g9 = kl9 - 31'(ln9);                 // never negative: ln9 is at most ln 2 - 2^-25
    always_ff @(posedge clk) begin
        n2    <= n1;
        p2    <= p1;
        f3    <= 24'(({n2, 1'b1, 24'd0} << (6'd32 - p2)) >> 32);
        k     <= {k[7:3], 6'd33 - p2};
        kl9   <= kln2[k[8]];
        g10   <= {g9, 1'b0};
        rad20 <= 26'((28'(rad19) + 28'd1) >> 1);
    end
    hm_func #(.KIND(hm_tables::LN)) ln (.clk, .odd(1'b0), .x(f3), .y(ln9));
    hm_sqrt root_r (.clk, .n(g10), .r(rad19));

    // ---- angle, from the second generator 12 clocks later
    logic [31:0]        n13;
    logic [19:14][1:0]  quad;
    logic [26:0]        sin19, cos19;
    logic [24:0]        sin_u, cos_u;           // U1.24
    logic signed [25:0] c20, s20;               // S1.24
    logic signed [52:0] z1p, z2p;
    logic signed [25:0] z1, z2;                 // S3.22, clock 22
    hm_lfsr113 gen_b (.clk, .load(seed_b), .word(seed_word), .seed, .step(t_go[12]), .u(n13));
    hm_func #(.KIND(hm_tables::SIN)) sine   (.clk, .odd(1'b0), .x(n13[29:6]), .y(sin19));
    hm_func #(.KIND(hm_tables::COS)) cosine (.clk, .odd(1'b0), .x(n13[29:6]), .y(cos19));
    assign sin_u = 25'((sin19 + 27'd2) >> 2);
    assign cos_u = 25'((cos19 + 27'd2) >> 2);
    always_ff @(posedge clk) begin
        quad <= {quad[18:14], n13[31:30]};
        case (quad[19])
            2'd0:    begin c20 <=  $signed({1'b0, cos_u}); s20 <=  $signed({1'b0, sin_u}); end
            2'd1:    begin c20 <= -$signed({1'b0, sin_u}); s20 <=  $signed({1'b0, cos_u}); end
            2'd2:    begin c20 <= -$signed({1'b0, cos_u}); s20 <= -$signed({1'b0, sin_u}); end
            default: begin c20 <=  $signed({1'b0, sin_u}); s20 <= -$signed({1'b0, cos_u}); end
        endcase
        z1p <= $signed({1'b0, rad20}) * c20;
        z2p <= $signed({1'b0, rad20}) * s20;
        z1  <= 26'((z1p + 53'sd16777216) >>> 25);
        z2  <= 26'((z2p + 53'sd16777216) >>> 25);
    end

    // ---- state of the paths: v is read early for the root and again, with x, for the step
    logic [31:0]        xmem [0:L-1];
    logic [31:0]        vmem [0:L-1], vmem2 [0:L-1];
    logic [31:0]        v9, vs9, v10, x23, v23, vs23, x24, v24;
    logic [25:0]        vp24;                   // U3.23
    logic [26:0]        sg19;                   // sqrt(v+), U2.25
    logic [25:0]        sg20;
    logic [50:0]        ap, bp;
    logic signed [26:0] a22, b22, b23, b24;     // A sqrt(v+), B sqrt(v+): U3.23, U2.24
    logic signed [52:0] az23, bw25;
    logic signed [51:0] r1, r2;
    logic signed [26:0] w24;                    // S4.22
    logic signed [35:0] az24, az25, az26, bw26;
    logic [51:0]        hv25;
    logic [50:0]        kv25;
    logic signed [35:0] x25, x26, x27, v25, v26, v27;
    logic [31:0]        x28, v28;
    function automatic logic [31:0] sat(input logic signed [35:0] a);
        return (a[35:31] == '0 || a[35:31] == '1) ? a[31:0] : {a[35], {31{!a[35]}}};
    endfunction
    assign vs23 = t_first[23] ? v0 : v23;
    assign vs9 = t_first[9] ? v0 : v9;
    hm_sqrt root_v (.clk, .n(v10), .r(sg19));
    always_ff @(posedge clk) begin
        if (t_go[28]) begin
            xmem [t_slot[28]] <= x28;
            vmem [t_slot[28]] <= v28;
            vmem2[t_slot[28]] <= v28;
        end
        v9   <= vmem[t_slot[8]];
        v10  <= vs9[31] ? '0 : vs9;
        sg20 <= 26'((28'(sg19) + 28'd1) >> 1);
        ap   <= $signed({1'b0, sg20}) * $signed({1'b0, sa});
        bp   <= $signed({1'b0, sg20}) * $signed({1'b0, sb});
        a22  <= $signed({1'b0, 26'((ap + 51'd16777216) >> 25)});
        b22  <= $signed({1'b0, 26'((bp + 51'd8388608) >> 24)});
        b23  <= b22;
        b24  <= b23;
        x23  <= xmem [t_slot[22]];
        v23  <= vmem2[t_slot[22]];
        x24  <= t_first[23] ? x0 : x23;
        v24  <= vs23;
        vp24 <= vs23[31] ? '0 : vs23[30:5];

        az23 <= a22 * z1;
        r1   <= $signed(rho) * z1;
        r2   <= $signed(rhc) * z2;
        w24  <= 27'((53'(r1) + 53'(r2) + 53'sd8388608) >>> 24);
        bw25 <= b24 * w24;
        hv25 <= $signed({1'b0, hdt}) * $signed({1'b0, vp24});
        kv25 <= $signed({1'b0, kdt}) * $signed({1'b0, vp24});

        az24 <= 36'((az23 + 53'sd65536) >>> 17);
        az25 <= az24;
        az26 <= az25;
        bw26 <= 36'((bw25 + 53'sd131072) >>> 18);
        x25  <= 36'($signed(x24)) + 36'(($signed(mu) + 33'sd4) >>> 3);
        v25  <= 36'($signed(v24)) + 36'($signed(kt));
        x26  <= x25 - $signed(36'((hv25 + 52'd1048576) >> 21));
        v26  <= v25 - $signed(36'((kv25 + 51'd262144) >> 19));
        x27  <= x26 + az26;
        v27  <= v26 + bw26;
        x28  <= sat(x27);
        v28  <= sat(v27);
    end

    // ---- largest and smallest x, sum of S
    logic [31:0] hmem [0:L-1], lmem [0:L-1];
    logic [43:0] amem [0:L-1];
    logic [31:0] h27, h28, h29, l27, l28, l29, s35;
    logic [43:0] a34, a35, a36;
    hm_exp2 price (.clk, .x(x28), .s(s35));
    always_ff @(posedge clk) begin
        if (t_go[29]) begin
            hmem[t_slot[29]] <= h29;
            lmem[t_slot[29]] <= l29;
        end
        if (t_go[36]) amem[t_slot[36]] <= a36;
        h27 <= hmem[t_slot[26]];
        l27 <= lmem[t_slot[26]];
        h28 <= t_first[27] ? x0 : h27;
        l28 <= t_first[27] ? x0 : l27;
        h29 <= ($signed(x28) > $signed(h28)) ? x28 : h28;
        l29 <= ($signed(x28) < $signed(l28)) ? x28 : l28;
        a34 <= amem[t_slot[33]];
        a35 <= t_first[34] ? '0 : a34;
        a36 <= a35 + 44'(s35);
    end

    // ---- results of finished paths for the payoff unit
    logic [31:0] rsmem [0:L-1], rhmem [0:L-1], rlmem [0:L-1];
    logic [43:0] ramem [0:L-1];
    always_ff @(posedge clk) begin
        if (t_go[35] && t_last[35]) rsmem[t_slot[35]] <= s35;
        if (t_go[29] && t_last[29]) begin
            rhmem[t_slot[29]] <= h29;
            rlmem[t_slot[29]] <= l29;
        end
        if (t_go[36] && t_last[36]) ramem[t_slot[36]] <= a36;
        r_s   <= rsmem[rslot];
        r_max <= rhmem[rslot];
        r_min <= rlmem[rslot];
        r_sum <= ramem[rslot];
    end
endmodule

// Payoff unit of a group. The clock of a signal is counted from the token (go, slot, lane, opt, fst); the option fields arrive at the clock in their name.
module hm_payoff #(
    parameter int GL = 8,
    parameter int L  = 64,
    parameter int O  = 8,
    parameter int GB = 3,
    parameter int SB = 6,
    parameter int OB = 3
) (
    input  logic                clk, rst,
    input  logic                go, fst,        // fst: first path of the run, the sums start from 0
    input  logic [GB-1:0]       lane,
    input  logic [OB-1:0]       opt,
    input  logic [GL-1:0][31:0] r_s, r_max, r_min,          // clock 1
    input  logic [GL-1:0][43:0] r_sum,
    input  logic [3:0]          ash,
    input  logic [24:0]         inv,
    input  logic [31:0]         h2,
    input  logic                up2, small2,
    input  logic [1:0]          und10,
    input  logic [31:0]         k11,
    input  logic                put11, dig12, ben12, in12,
    output logic [223:0]        acc16           // sums of the option of clock 0: {P*S_T, P^2, P}
);
    logic [17:1]            g, f;
    logic [17:1][OB-1:0]    o;
    logic [GB-1:0]          lane1;
    logic [31:0]            max2, min2, lg3, e10, u11, pay13, pay14, pay15, pay16;
    logic [43:0]            sum2;
    logic [13:2][31:0]      st;                 // S_T
    logic [31:0]            m3;
    logic [26:0]            m4;                 // sum / 2^ASH, U8.19
    logic [51:0]            m5;
    logic [33:0]            m5r;
    logic [10:6][31:0]      mean;
    logic [12:3]            hit;
    logic signed [32:0]     d12;
    logic [23:0]            p14, s14;           // U8.16
    logic [47:0]            pp15, ps15, pp16, ps16;
    logic [223:0]           amem [0:O-1];
    logic [223:0]           acc15, acc17;

    function automatic logic [23:0] r16(input logic [31:0] a);      // U8.24 to U8.16
        logic [24:0] b;
        b = 25'((33'(a) + 33'd128) >> 8);
        return b[24] ? '1 : b[23:0];
    endfunction

    hm_exp2 pow (.clk, .x(lg3), .s(e10));
    assign m5r = 34'((m5 + 52'd262144) >> 19);
    always_ff @(posedge clk) begin
        g <= rst ? '0 : {g[16:1], go};
        f <= {f[16:1], fst};
        o <= {o[16:1], opt};
        lane1 <= lane;

        max2  <= r_max[lane1];
        min2  <= r_min[lane1];
        sum2  <= r_sum[lane1];
        st    <= {st[12:2], r_s[lane1]};

        lg3   <= small2 ? min2 : max2;
        hit   <= {hit[11:3], up2 ? $signed(max2) >= $signed(h2) : $signed(min2) <= $signed(h2)};
        m3    <= 32'(sum2 >> ash);
        m4    <= 27'((33'(m3) + 33'd16) >> 5);
        m5    <= $signed({1'b0, m4}) * $signed({1'b0, inv});
        mean  <= {mean[9:6], (m5r[33:32] != '0) ? 32'hffffffff : m5r[31:0]};

        u11   <= (und10 == 2'd0) ? st[10] : (und10 == 2'd1) ? mean[10] : e10;
        d12   <= put11 ? $signed({1'b0, k11}) - $signed({1'b0, u11}) : $signed({1'b0, u11}) - $signed({1'b0, k11});
        pay13 <= (d12 > 33'sd0 && (!ben12 || hit[12] == in12)) ? (dig12 ? 32'h01000000 : d12[31:0]) : '0;
        pay14 <= pay13;
        p14   <= r16(pay13);
        s14   <= r16(st[13]);
        pay15 <= pay14;
        pp15  <= $signed({1'b0, p14}) * $signed({1'b0, p14});
        ps15  <= $signed({1'b0, p14}) * $signed({1'b0, s14});
        pay16 <= pay15;
        pp16  <= pp15;
        ps16  <= ps15;

        acc15 <= amem[o[14]];
        acc16 <= f[15] ? '0 : acc15;
        acc17 <= {acc16[223:144] + 80'(ps16), acc16[143:64] + 80'(pp16), acc16[63:0] + 64'(pay16)};
        if (g[17]) amem[o[17]] <= acc17;
    end
endmodule

// GL lanes and their payoff unit. Everything that comes from the sequencer is registered here once.
module hm_group #(
    parameter int GL = 8,
    parameter int L  = 64,
    parameter int O  = 8,
    parameter int GN = 0,               // number of the group
    parameter int GB = 3,
    parameter int SB = 6,
    parameter int OB = 3
) (
    input  logic                clk, rst,
    input  logic                seed_v,
    input  logic [12:0]         seed_j,
    input  logic [31:0]         seed,
    input  logic                go, first, last,
    input  logic [SB-1:0]       slot,
    input  logic [31:0]         x0, v0, mu, kt,
    input  logic [25:0]         hdt,
    input  logic [24:0]         sa, sb, kdt,
    input  logic [25:0]         rho, rhc,
    input  logic                pgo, pfst,
    input  logic [SB-1:0]       pslot,
    input  logic [GB-1:0]       plane,
    input  logic [OB-1:0]       popt,
    input  logic [3:0]          ash,
    input  logic [24:0]         inv,
    input  logic [31:0]         h2,
    input  logic                up2, small2,
    input  logic [1:0]          und10,
    input  logic [31:0]         k11,
    input  logic                put11, dig12, ben12, in12,
    output logic [223:0]        acc16
);
    logic                   sv;
    logic [12:0]            sj;
    logic [31:0]            sd;
    logic [36:0]            t_go, t_first, t_last;
    logic [36:0][SB-1:0]    t_slot;
    logic [31:0]            c_x0, c_v0, c_mu, c_kt;
    logic [25:0]            c_hdt, c_rho, c_rhc;
    logic [24:0]            c_sa, c_sb, c_kdt;
    logic                   qgo, qfst;
    logic [SB-1:0]          qslot;
    logic [GB-1:0]          qlane;
    logic [OB-1:0]          qopt;
    logic [GL-1:0][31:0]    r_s, r_max, r_min;
    logic [GL-1:0][43:0]    r_sum;
    always_ff @(posedge clk) begin
        sv      <= seed_v;
        sj      <= seed_j;
        sd      <= seed;
        t_go    <= rst ? '0 : {t_go[35:0], go};
        t_first <= {t_first[35:0], first};
        t_last  <= {t_last[35:0], last};
        t_slot  <= {t_slot[35:0], slot};
        c_x0    <= x0;
        c_v0    <= v0;
        c_mu    <= mu;
        c_kt    <= kt;
        c_hdt   <= hdt;
        c_sa    <= sa;
        c_sb    <= sb;
        c_kdt   <= kdt;
        c_rho   <= rho;
        c_rhc   <= rhc;
        qgo     <= pgo && !rst;
        qfst    <= pfst;
        qslot   <= pslot;
        qlane   <= plane;
        qopt    <= popt;
    end
    genvar i;
    generate for (i = 0; i < GL; i = i + 1) begin : g_lane
        logic mine;
        assign mine = sv && sj[12:3] == 10'(GN*GL + i);
        hm_lane #(.L(L), .SB(SB)) lane (
            .clk, .seed_a(mine && !sj[2]), .seed_b(mine && sj[2]), .seed_word(sj[1:0]), .seed(sd),
            .t_go, .t_first, .t_last, .t_slot,
            .x0(c_x0), .v0(c_v0), .mu(c_mu), .kt(c_kt), .hdt(c_hdt), .sa(c_sa), .sb(c_sb), .kdt(c_kdt), .rho(c_rho), .rhc(c_rhc),
            .rslot(qslot), .r_s(r_s[i]), .r_max(r_max[i]), .r_min(r_min[i]), .r_sum(r_sum[i]));
    end endgenerate
    hm_payoff #(.GL(GL), .L(L), .O(O), .GB(GB), .SB(SB), .OB(OB)) payoff (
        .clk, .rst, .go(qgo), .fst(qfst), .lane(qlane), .opt(qopt), .r_s, .r_max, .r_min, .r_sum,
        .ash, .inv, .h2, .up2, .small2, .und10, .k11, .put11, .dig12, .ben12, .in12, .acc16);
endmodule

module heston_mc #(
    parameter int NG = 2,               // groups
    parameter int GL = 8,               // lanes per group
    parameter int L  = 64,              // paths in turn per lane
    parameter int O  = 8                // options
) (
    input  logic        clk,
    input  logic        rst,            // synchronous

    input  logic        cfg_valid,
    output logic        cfg_ready,
    input  logic        cfg_we,
    input  logic [7:0]  cfg_addr,
    input  logic [31:0] cfg_wdata,
    output logic        cfg_rvalid,
    output logic [31:0] cfg_rdata,

    output logic        busy
);
    localparam int GB  = $clog2(GL);
    localparam int SB  = $clog2(L);
    localparam int OB  = $clog2(O);
    localparam int TB  = $clog2(NG);            // levels of the adder tree
    localparam int NT  = 1 << TB;
    localparam int LAT = 38;                    // clocks from the issue of a path step until its results can be read
    localparam int FT  = 17 + TB;               // clocks from a read token until its sums leave the tree

    // ------------------------------------------------------------------------------------------------ registers
    logic [12:0]        steps;
    logic [26:0]        batches;
    logic [31:0]        seed, x0, v0, mu, kt;
    logic [25:0]        hdt, rho, rhc;
    logic [24:0]        sa, sb, kdt, inv;
    logic [3:0]         ash;
    logic [O-1:0][31:0] ok, oh;
    logic [O-1:0][6:0]  okind;
    logic               wr, start;
    assign wr    = cfg_valid && cfg_ready && cfg_we;
    assign start = wr && cfg_addr == 8'd0 && cfg_wdata[0];
    always_ff @(posedge clk) begin
        if (rst) begin
            steps   <= '0;
            batches <= '0;
            seed    <= '0;
            x0      <= '0;
            v0      <= '0;
            mu      <= '0;
            hdt     <= '0;
            sa      <= '0;
            sb      <= '0;
            rho     <= '0;
            rhc     <= '0;
            kt      <= '0;
            kdt     <= '0;
            ash     <= '0;
            inv     <= '0;
            ok      <= '0;
            oh      <= '0;
            okind   <= '0;
        end else if (wr) begin
            case (cfg_addr)
                8'd1:    steps   <= cfg_wdata[12:0];
                8'd2:    batches <= cfg_wdata[26:0];
                8'd3:    seed    <= cfg_wdata;
                8'd4:    x0      <= cfg_wdata;
                8'd5:    v0      <= cfg_wdata;
                8'd6:    mu      <= cfg_wdata;
                8'd7:    hdt     <= cfg_wdata[25:0];
                8'd8:    sa      <= cfg_wdata[24:0];
                8'd9:    sb      <= cfg_wdata[24:0];
                8'd10:   rho     <= cfg_wdata[25:0];
                8'd11:   rhc     <= cfg_wdata[25:0];
                8'd12:   kt      <= cfg_wdata;
                8'd13:   kdt     <= cfg_wdata[24:0];
                8'd14:   ash     <= cfg_wdata[3:0];
                8'd15:   inv     <= cfg_wdata[24:0];
                default: ;
            endcase
            for (int i = 0; i < O; i++) if (cfg_addr[7:2] == 6'(16 + i)) begin
                if (cfg_addr[1:0] == 2'd0) ok[i]    <= cfg_wdata;
                if (cfg_addr[1:0] == 2'd1) oh[i]    <= cfg_wdata;
                if (cfg_addr[1:0] == 2'd2) okind[i] <= cfg_wdata[6:0];
            end
        end
    end

    // ------------------------------------------------------------------------------------------------ seeds: fmix32 of a counter
    typedef enum logic [2:0] {IDLE, SEED, SETTLE, RUN, PAY, FLUSH, READ, WAIT} state_t;
    state_t             state;
    logic [13:0]        j;
    logic               jend;
    logic [31:0]        h0, h1, h2, h3, h4, h5;
    logic [5:0]         hv;
    logic [5:0][12:0]   hj;
    assign jend = j == 14'(8*NG*GL - 1);
    always_ff @(posedge clk) begin
        j  <= (state == SEED) ? j + 14'd1 : '0;
        h0 <= (state == SEED) ? ((j == '0) ? seed : h0 + 32'h9e3779b9) : h0;
        h1 <= h0 ^ h0 >> 16;
        h2 <= h1 * 32'h85ebca6b;
        h3 <= h2 ^ h2 >> 13;
        h4 <= h3 * 32'hc2b2ae35;
        h5 <= (h4 ^ h4 >> 16) | 32'h80;
        hv <= rst ? '0 : {hv[4:0], state == SEED};
        hj <= {hj[4:0], j[12:0]};
    end

    // ------------------------------------------------------------------------------------------------ sequencer
    logic [SB-1:0]      slot;
    logic [12:0]        step;
    logic [26:0]        batch, done;            // being issued, finished
    logic               last_step, hold, issue;
    logic               pbusy;                  // payoffs of a batch are outstanding, from the first token of its last step on
    logic [5:0]         lat;                    // clocks until its results can be read
    logic               prun;
    logic [SB+GB+OB-1:0] pcnt;                  // {slot, lane, option}
    logic               pend;
    logic [4:0]         wcnt;
    logic               go, first, last;
    logic [SB-1:0]      tslot;
    logic               pgo, pfst, pread;
    logic [SB+GB+OB-1:0] ptok;
    assign last_step = step + 13'd1 == steps;
    assign hold      = slot == '0 && last_step && pbusy;
    assign issue     = state == RUN && !hold;
    assign pend      = prun && pcnt == '1;
    logic publish_results;
    assign publish_results = state == WAIT && wcnt == 5'(FT + 2);
    assign busy      = state != IDLE;
    always_ff @(posedge clk) begin
        go    <= issue && !rst;
        slot  <= (state == RUN) ? slot + SB'(issue) : '0;
        tslot <= slot;
        first <= step == '0;
        last  <= last_step;
        if (state != RUN) begin
            step  <= '0;
            batch <= '0;
        end else if (issue && slot == '1) begin
            step <= last_step ? '0 : step + 13'd1;
            if (last_step) batch <= batch + 27'd1;
        end
        lat   <= (issue && last_step && slot == '0) ? 6'(LAT) : lat - 6'(lat != '0);
        pcnt  <= prun ? pcnt + 1'b1 : (state == READ) ? pcnt + 1'b1 : '0;
        ptok  <= pcnt;
        pfst  <= done == '0 && pcnt[SB+GB+OB-1:OB] == '0 && prun;
        wcnt  <= (state == SETTLE || state == FLUSH || state == WAIT) ? wcnt + 5'd1 : '0;
        if (start) done <= '0;
        else if (pend) done <= done + 27'd1;
        if (rst) begin
            state <= IDLE;
            pbusy <= 1'b0;
            prun  <= 1'b0;
            pgo   <= 1'b0;
            pread <= 1'b0;
            lat   <= '0;
            done  <= '0;
        end else begin
            pbusy <= (issue && last_step && slot == '0) || (pbusy && !pend);
            prun  <= lat == 6'd1 || (prun && !pend);
            pgo   <= prun;
            pread <= state == READ;
            case (state)
                IDLE:    if (start) state <= SEED;
                SEED:    if (jend) state <= SETTLE;
                SETTLE:  if (wcnt == 5'd7) state <= RUN;
                RUN:     if (issue && slot == '1 && last_step && batch + 27'd1 == batches) state <= PAY;
                PAY:     if (!pbusy) state <= FLUSH;
                FLUSH:   if (wcnt == 5'd19) state <= READ;
                READ:    if (pcnt[OB-1:0] == '1) state <= WAIT;
                WAIT:    if (publish_results) state <= IDLE;
            endcase
        end
    end

    // option fields for the payoff units, registered at the clock of a unit at which they are needed
    logic [12:0][OB-1:0] od;                    // od[0] is the option of the token
    logic [31:0]        f_h2, f_k11;
    logic               f_up2, f_small2, f_put11, f_dig12, f_ben12, f_in12;
    logic [1:0]         f_und10;
    logic [12:1][OB-1:0] odr;
    logic [OB-1:0]      o2, o11;
    logic [6:0]         kind2, kind10, kind11, kind12;
    assign od     = {odr, ptok[OB-1:0]};
    assign o2     = od[2];
    assign o11    = od[11];
    assign kind2  = okind[od[2]];
    assign kind10 = okind[od[10]];
    assign kind11 = okind[od[11]];
    assign kind12 = okind[od[12]];
    always_ff @(posedge clk) begin
        odr      <= od[11:0];
        f_h2     <= oh[o2];
        f_up2    <= kind2[5];
        f_small2 <= kind2[1:0] == 2'd3;
        f_und10  <= kind10[1:0];
        f_k11    <= ok[o11];
        f_put11  <= kind11[2];
        f_dig12  <= kind12[3];
        f_ben12  <= kind12[4];
        f_in12   <= kind12[6];
    end

    // ------------------------------------------------------------------------------------------------ groups and adder tree
    logic [2*NT-1:1][223:0] sum;                // node n adds nodes 2n and 2n+1
    genvar i;
    generate for (i = 0; i < NT; i = i + 1) begin : g_leaf
        if (i < NG) begin : g_group
            hm_group #(.GL(GL), .L(L), .O(O), .GN(i), .GB(GB), .SB(SB), .OB(OB)) group (
                .clk, .rst, .seed_v(hv[5]), .seed_j(hj[5]), .seed(h5), .go, .first, .last, .slot(tslot),
                .x0, .v0, .mu, .kt, .hdt, .sa, .sb, .kdt, .rho, .rhc,
                .pgo, .pfst, .pslot(ptok[SB+GB+OB-1:GB+OB]), .plane(ptok[GB+OB-1:OB]), .popt(ptok[OB-1:0]), .ash, .inv,
                .h2(f_h2), .up2(f_up2), .small2(f_small2), .und10(f_und10), .k11(f_k11), .put11(f_put11), .dig12(f_dig12), .ben12(f_ben12), .in12(f_in12),
                .acc16(sum[NT+i]));
        end else begin : g_none
            assign sum[NT+i] = '0;
        end
    end
    for (i = 1; i < NT; i = i + 1) begin : g_add
        logic [223:0] s;
        always_ff @(posedge clk)
            s <= {sum[2*i][223:144] + sum[2*i+1][223:144], sum[2*i][143:64] + sum[2*i+1][143:64], sum[2*i][63:0] + sum[2*i+1][63:0]};
        assign sum[i] = s;
    end endgenerate

    // ------------------------------------------------------------------------------------------------ results and host port
    logic [FT:1]        fv;
    logic [FT:1][OB-1:0] fo;
    logic [223:0]       rmem [0:2*O-1];         // each bank holds all options of one run
    logic               visible_bank, r1have;
    logic [223:0]       rq;
    logic               have;                   // a run has ended since the reset
    logic               r1v, r1res;
    logic [2:0]         r1w;
    logic [31:0]        rreg, r1d;
    logic [7:0][31:0]   rw;
    assign cfg_ready = !(cfg_we && busy);
    assign rw        = {32'(rq[223:208]), rq[207:144], 32'(rq[143:128]), rq[127:0]};
    always_comb begin
        rreg = '0;
        case (cfg_addr)
            8'd0:    rreg = {4'd0, done, busy};
            8'd1:    rreg = 32'(steps);
            8'd2:    rreg = 32'(batches);
            8'd3:    rreg = seed;
            8'd4:    rreg = x0;
            8'd5:    rreg = v0;
            8'd6:    rreg = mu;
            8'd7:    rreg = 32'(hdt);
            8'd8:    rreg = 32'(sa);
            8'd9:    rreg = 32'(sb);
            8'd10:   rreg = 32'(rho);
            8'd11:   rreg = 32'(rhc);
            8'd12:   rreg = kt;
            8'd13:   rreg = 32'(kdt);
            8'd14:   rreg = 32'(ash);
            8'd15:   rreg = 32'(inv);
            default: ;
        endcase
        for (int i = 0; i < O; i++) if (cfg_addr[7:2] == 6'(16 + i)) begin
            case (cfg_addr[1:0])
                2'd0:    rreg = ok[i];
                2'd1:    rreg = oh[i];
                2'd2:    rreg = 32'(okind[i]);
                default: ;
            endcase
        end
    end
    always_ff @(posedge clk) begin
        fo <= {fo[FT-1:1], ptok[OB-1:0]};
        if (fv[FT]) rmem[{~visible_bank, fo[FT]}] <= sum[1];
        rq    <= rmem[{visible_bank, cfg_addr[3 +: OB]}];
        r1have <= have;
        r1d   <= rreg;
        r1w   <= cfg_addr[2:0];
        r1res <= cfg_addr[7] && 32'(cfg_addr[6:3]) < O;
        cfg_rdata <= !r1res ? r1d : r1have ? rw[r1w] : '0;
        if (rst) begin
            fv         <= '0;
            have       <= 1'b0;
            visible_bank <= 1'b0;
            r1v        <= 1'b0;
            cfg_rvalid <= 1'b0;
        end else begin
            fv         <= {fv[FT-1:1], pread};
            if (publish_results) begin
                visible_bank <= ~visible_bank;
                have <= 1'b1;
            end
            r1v        <= cfg_valid && cfg_ready && !cfg_we;
            cfg_rvalid <= r1v;
        end
    end
endmodule
