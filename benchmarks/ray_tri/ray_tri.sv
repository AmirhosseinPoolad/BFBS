// ray_tri: ray-triangle intersection array (Moller-Trumbore, binary32) with nearest-hit reduction.
//
// 2^LU units test one ray against 2^LU triangles, a batch, in every clock. A ray names a range of batches (the whole
// scene, or the leaf of a bounding volume hierarchy) and gets the nearest hit in it. For a ray o + t*d and a triangle
// with vertices v0, v1, v2, e1 = v1 - v0, e2 = v2 - v0:
//   p = d x e2   s = o - v0   q = s x e1   det = e1.p   u' = s.p   v' = d.q   t' = e2.q
//   t = t'/det   hit point = (1-u-v)*v0 + u*v1 + v*v2 with u = u'/det, v = v'/det
// Signs below are taken relative to the sign of det. The triangle is hit if det, u', v', t' are all finite, det is not 0,
// u' >= 0, v' >= 0, u' + v' <= |det|, and tmin*|det| < t' < tmax*|det|; with culling only if det > 0, which is
// the side from which v0, v1, v2 run counterclockwise. Points on an edge belong to the triangle.
//
// Arithmetic: every sum and product is rounded to binary32 by itself, to nearest even; subnormal operands and results
// count as 0 of the same sign, infinities and NaN follow IEEE 754. a x b is a1*b2 - a2*b1 and so on, a.b is
// (a0*b0 + a1*b1) + a2*b2. The two tests against tmin and tmax and the choice of the nearest hit inside a batch are exact
// (t'a * det b against t'b * det a, full products); of equal hits the lower unit wins. t, u and v of that hit are
// then divided, correctly rounded, and the batches of a ray are compared by the rounded t; of equal ones the first wins.
//
// Triangles: three beats v0, v1, v2 = {z, y, x} with tri_valid, always taken; tri_addr = {batch, unit} is read with the
// first. The edges are computed on the way in. A ray sees a triangle whose third beat came at least 7 clocks
// before its own third beat. Triangles in reach of a ray that has no result yet must not be written. A place without
// a triangle is filled with one of no area, three times the same point.
// Rays: three beats, taken when ray_valid and ray_ready are high:
//   0  origin {z, y, x}      1  direction {z, y, x}, any length but 0
//   2  tmin in 31:0, tmax in 63:32 (not negative, tmax may be infinite), and from bit 64: first batch (LB bits), number
//      of batches (LB+1 bits, 0..2^LB, going on at batch 0 after the last), tag (LT bits), cull, any
//   With any the result is the nearest hit of the first batch that has one, for shadow rays; batches after it are
//   skipped as soon as the hit is known, 52 + 5*LU clocks after that batch.
// Results: one per ray in the order of the rays, held until res_ready: hit, t, u, v, triangle {batch, unit}, tag; all but
// the tag are 0 without a hit.
// Rate: a ray takes max(3, batches) clocks, with any at most k + 52 + 5*LU if batch k (from 0) of its list has a hit.
// From its third beat to its result there are 82 + 5*LU + batches clocks (at least 1 batch) if no ray is before it.
// 2^LF rays can be under way or waiting as results; one more is taken in and then waits, with ray_ready low, for a
// result to be taken. Waiting results leave one per clock.
// rst (synchronous) drops rays, results and triangles under way. The triangle memories keep their contents, except that
// the place of a dropped triangle (third beat less than 8 clocks before rst, or missing) is undefined until loaded again.
//
// Not included: traversal of a hierarchy, transforms, watertight edge rules, other rounding modes, subnormals.
// Parameters: LU 1..8, LB >= 1, LT >= 1, LF 1..8, and 2*LB + LT <= 29, so that the third beat of a ray holds everything.

// ---------------------------------------------------------------- N registers in a row
module rt_dly #(parameter int W = 32, parameter int N = 4) (
    input  logic         clk,
    input  logic [W-1:0] d,
    output logic [W-1:0] q
);
    logic [N:1][W-1:0] r;
    always_ff @(posedge clk) begin
        r[1] <= d;
        for (int i = 2; i <= N; i++) r[i] <= r[i-1];
    end
    assign q = r[N];
endmodule

// ---------------------------------------------------------------- memory, one write and one read port
module rt_ram #(parameter int W = 96, parameter int A = 10) (
    input  logic         clk,
    input  logic         we,
    input  logic [A-1:0] wa,
    input  logic [W-1:0] d,
    input  logic         re,
    input  logic [A-1:0] ra,
    output logic [W-1:0] q
);
    logic [W-1:0] mem [2**A];
    always_ff @(posedge clk) begin
        if (we) mem[wa] <= d;
        if (re) q <= mem[ra];
    end
endmodule

// ---------------------------------------------------------------- binary32 product, 4 clocks
module rt_mul (
    input  logic        clk,
    input  logic [31:0] a, b,
    output logic [31:0] y
);
    logic               s1, s2, s3;
    logic               nan1, nan2, nan3, inf1, inf2, inf3, zero1, zero2, zero3;
    logic signed [24:0] ma, mb;                        // signed with a 0 in front
    logic signed [49:0] pr;
    logic [7:0]         ea, eb;
    logic signed [9:0]  e2, e3;
    logic [24:0]        m3;
    wire                za = a[30:23] == '0, zb = b[30:23] == '0;
    wire                xa = &a[30:23], xb = &b[30:23];
    wire                na = xa && a[22:0] != '0, nb = xb && b[22:0] != '0;
    wire                up = pr[47];
    wire  [23:0]        m  = up ? pr[47:24] : pr[46:23];
    wire                g  = up ? pr[23] : pr[22];
    wire                st = (up && pr[22]) || pr[21:0] != '0;
    wire signed [9:0]   product_exp = e2 + 10'(up);
    // At exponent zero, an all-ones significand reaches the midpoint between
    // the largest subnormal and the smallest normal. Ties round to the normal.
    wire                round_to_min = product_exp == 10'sd0 && (&m);
    wire signed [9:0]   e  = e3 + 10'(m3[24]);
    always_ff @(posedge clk) begin
        s1 <= a[31] ^ b[31];
        ea <= a[30:23];
        eb <= b[30:23];
        ma <= {2'b01, a[22:0]};
        mb <= {2'b01, b[22:0]};
        nan1  <= na || nb || (xa && zb) || (xb && za);
        inf1  <= xa || xb;
        zero1 <= za || zb;

        pr <= ma * mb;
        e2 <= 10'(ea) + 10'(eb) - 10'd127;
        {s2, nan2, inf2, zero2} <= {s1, nan1, inf1, zero1};

        m3 <= {1'b0, m} + 25'(round_to_min || (g && (st || m[0])));
        e3 <= product_exp;
        {s3, nan3, inf3, zero3} <= {s2, nan2, inf2, zero2};

        y <= nan3 ? 32'h7fc00000 :
             inf3 || (!zero3 && e >= 10'sd255) ? {s3, 8'hff, 23'd0} :
             zero3 || e <= 10'sd0 ? {s3, 31'd0} : {s3, e[7:0], m3[22:0]};
    end
endmodule

// ---------------------------------------------------------------- binary32 sum, 7 clocks
module rt_add (
    input  logic        clk,
    input  logic [31:0] a, b,
    output logic [31:0] y
);
    // 1: which one is larger   2: exchange, difference of the exponents   3: shift   4: sum   5: leading zeros   6: shift
    // 7: round
    logic [31:0]       a1, b1;
    logic              swap;
    logic              s2, s3, s4, s5, s6, sub2, sub3;
    logic              nan1, nan2, nan3, nan4, nan5, nan6, inf1, inf2, inf3, inf4, inf5, inf6;
    logic [7:0]        e2, e3, e4, e5, gap;
    logic [23:0]       big2, big3, sml2;
    logic [26:0]       sml3;
    logic [27:0]       sum4, sum5, sum6;
    (* fsm_encoding = "none" *)                         // a shift count, not a state
    logic [4:0]        lz5;
    logic signed [9:0] e6;
    logic              zero6;
    wire               xa = &a[30:23], xb = &b[30:23];
    wire               na = xa && a[22:0] != '0, nb = xb && b[22:0] != '0;
    wire  [31:0]       hi = swap ? b1 : a1, lo = swap ? a1 : b1;
    wire               hz = hi[30:23] == '0, lz = lo[30:23] == '0;
    // the smaller one, moved right; the last bit collects what falls out
    logic [26:0]       sh;
    logic              lost;
    always_comb begin
        sh = {sml2, 3'b000};
        lost = 1'b0;
        for (int i = 0; i < 5; i++) if (gap[i]) begin
            lost = lost || (sh & ((27'd1 << (1 << i)) - 27'd1)) != '0;
            sh = sh >> (1 << i);
        end
        if (gap[7:5] != '0) begin
            lost = sml2 != '0;
            sh = '0;
        end
    end
    // leading zeros of the sum
    logic [27:0]       n;
    logic [4:0]        cnt;
    always_comb begin
        n = sum4;
        cnt = '0;
        for (int i = 4; i >= 0; i--) if ((n >> (28 - (1 << i))) == '0) begin
            n = n << (1 << i);
            cnt[i] = 1'b1;
        end
    end
    wire  [24:0]       m7 = {1'b0, sum6[27:4]} + 25'(sum6[3] && (sum6[2:0] != '0 || sum6[4]));
    wire signed [9:0]  e7 = e6 + 10'(m7[24]);
    always_ff @(posedge clk) begin
        a1   <= a;
        b1   <= b;
        swap <= b[30:0] > a[30:0];
        nan1 <= na || nb || (xa && xb && a[31] != b[31]);
        inf1 <= xa || xb;

        s2   <= hz ? a1[31] && b1[31] : hi[31];
        sub2 <= hi[31] != lo[31];
        e2   <= hi[30:23];
        gap <= hi[30:23] - lo[30:23];
        big2 <= hz ? '0 : {1'b1, hi[22:0]};
        sml2 <= lz ? '0 : {1'b1, lo[22:0]};
        {nan2, inf2} <= {nan1, inf1};

        sml3 <= {sh[26:1], sh[0] || lost};
        big3 <= big2;
        {s3, sub3, e3, nan3, inf3} <= {s2, sub2, e2, nan2, inf2};

        sum4 <= sub3 ? {1'b0, big3, 3'b000} - {1'b0, sml3} : {1'b0, big3, 3'b000} + {1'b0, sml3};
        {s4, e4, nan4, inf4} <= {s3, e3, nan3, inf3};

        sum5 <= sum4;
        lz5  <= cnt;
        {s5, e5, nan5, inf5} <= {s4, e4, nan4, inf4};

        sum6  <= sum5 << lz5;
        zero6 <= sum5 == '0;
        e6    <= 10'(e5) + 10'd1 - 10'(lz5);
        // equal numbers of opposite sign give +0; two zeros keep the sign they share
        s6    <= s5 && (sum5 != '0 || e5 == '0);
        {nan6, inf6} <= {nan5, inf5};

        y <= nan6 ? 32'h7fc00000 :
             inf6 || (!zero6 && e7 >= 10'sd255) ? {s6, 8'hff, 23'd0} :
             zero6 || e7 <= 10'sd0 ? {s6, 31'd0} : {s6, e7[7:0], m7[22:0]};
    end
endmodule

// ---------------------------------------------------------------- a0*b0 - a1*b1, 11 clocks
module rt_det2 (
    input  logic        clk,
    input  logic [31:0] a0, b0, a1, b1,
    output logic [31:0] y
);
    logic [31:0] m0, m1;
    rt_mul u_m0 (.clk, .a(a0), .b(b0), .y(m0));
    rt_mul u_m1 (.clk, .a(a1), .b(b1), .y(m1));
    rt_add u_s  (.clk, .a(m0), .b({!m1[31], m1[30:0]}), .y);
endmodule

// ---------------------------------------------------------------- cross product, 11 clocks
module rt_cross (
    input  logic             clk,
    input  logic [2:0][31:0] a, b,
    output logic [2:0][31:0] y
);
    for (genvar i = 0; i < 3; i++) begin : g_c
        localparam int J = (i + 1) % 3, L = (i + 2) % 3;
        rt_det2 u_d (.clk, .a0(a[J]), .b0(b[L]), .a1(a[L]), .b1(b[J]), .y(y[i]));
    end
endmodule

// ---------------------------------------------------------------- scalar product, 18 clocks
module rt_dot (
    input  logic             clk,
    input  logic [2:0][31:0] a, b,
    output logic [31:0]      y
);
    logic [2:0][31:0] m;
    logic [31:0]      s, m2;
    for (genvar i = 0; i < 3; i++) begin : g_m
        rt_mul u_m (.clk, .a(a[i]), .b(b[i]), .y(m[i]));
    end
    rt_add u_s0 (.clk, .a(m[0]), .b(m[1]), .y(s));
    rt_dly #(.W(32), .N(7)) u_d (.clk, .d(m[2]), .q(m2));
    rt_add u_s1 (.clk, .a(s), .b(m2), .y);
endmodule

// ---------------------------------------------------------------- exact product of two positive numbers, 3 clocks
// key = {exponent, 48 bits of the product}: keys are in the order of the products. 0 has key 0, infinity all ones.
module rt_key (
    input  logic        clk,
    input  logic [30:0] a, b,
    output logic [57:0] key
);
    logic signed [24:0] ma, mb;
    logic signed [49:0] pr;
    logic [7:0]         ea, eb;
    logic [8:0]         e2;
    logic               zero1, zero2, inf1, inf2;
    always_ff @(posedge clk) begin
        ma <= {2'b01, a[22:0]};
        mb <= {2'b01, b[22:0]};
        ea <= a[30:23];
        eb <= b[30:23];
        zero1 <= a[30:23] == '0 || b[30:23] == '0;
        inf1  <= &a[30:23] || &b[30:23];
        pr <= ma * mb;
        e2 <= 9'(ea) + 9'(eb);
        {zero2, inf2} <= {zero1, inf1};
        key <= zero2 ? '0 : inf2 ? '1 : {10'(e2) + 10'(pr[47]), pr[47] ? pr[47:0] : {pr[46:0], 1'b0}};
    end
endmodule

// ---------------------------------------------------------------- quotient of two positive numbers, 29 clocks
module rt_div (
    input  logic        clk,
    input  logic [30:0] a, b,                          // b neither 0 nor infinite
    output logic [30:0] y
);
    localparam int N = 26;                             // quotient bits: one before the point, 23, round, one more
    logic [N:0][24:0]   r;                             // remainder, before step i
    logic [N:0][23:0]   m;                             // divisor
    logic [N:0][N-1:0]  q;
    logic signed [9:0]  e0, e1, e2;
    logic               z0, z1, z2;
    logic [24:0]        m2;
    always_ff @(posedge clk) begin
        r[0] <= {2'b01, a[22:0]};
        m[0] <= {1'b1, b[22:0]};
        q[0] <= '0;
        e0   <= 10'(a[30:23]) - 10'(b[30:23]) + 10'd126;
        z0   <= a[30:23] == '0;
    end
    for (genvar i = 0; i < N; i++) begin : g_s
        wire [25:0] df = {1'b0, r[i]} - {2'b00, m[i]};
        always_ff @(posedge clk) begin
            r[i+1] <= df[25] ? {r[i][23:0], 1'b0} : {df[23:0], 1'b0};
            m[i+1] <= m[i];
            q[i+1] <= {q[i][N-2:0], !df[25]};
        end
    end
    rt_dly #(.W(11), .N(N)) u_e (.clk, .d({z0, e0}), .q({z1, e1}));
    wire               up = q[N][N-1];
    wire  [23:0]       f  = up ? q[N][N-1:2] : q[N][N-2:1];
    wire               g  = up ? q[N][1] : q[N][0];
    wire               st = (up && q[N][0]) || r[N] != '0;
    wire signed [9:0]  quotient_exp = e1 + 10'(up);
    wire               round_to_min = quotient_exp == 10'sd0 && (&f);
    wire signed [9:0]  e  = e2 + 10'(m2[24]);
    always_ff @(posedge clk) begin
        m2 <= {1'b0, f} + 25'(round_to_min || (g && (st || f[0])));
        e2 <= quotient_exp;
        z2 <= z1;
        y  <= z2 || e <= 10'sd0 ? '0 : e >= 10'sd255 ? {8'hff, 23'd0} : {e[7:0], m2[22:0]};
    end
endmodule

// ---------------------------------------------------------------- one unit: triangle memories and the test
// The operands of a batch are wanted at different clocks. The memories are read then, so only the four results and one
// product per scalar product wait in registers. Clock 0 is the one in which e2 leaves its memory.
module rt_unit #(parameter int LB = 10) (
    input  logic             clk,
    input  logic             we_v0, we_e1, we_e2,
    input  logic [LB-1:0]    wa_v0, wa_e,
    input  logic [95:0]      wd_v0, wd_e,
    input  logic [LB-1:0]    ra_e2, ra_v0, ra_e1, ra_e2b,      // one clock before 0, 4, 11, 22
    input  logic [2:0][31:0] d0, o4, d22,              // the ray at clocks 0, 4, 22
    input  logic [30:0]      tmin40, tmax40,
    input  logic             cull47,
    output logic             hit,                      // at clock 49
    output logic [30:0]      t, u, v, det
);
    logic [2:0][31:0] v0, e1, e2, e2b, p, s, q;
    logic [31:0]      det29, u29, det40, u40, v40, t40, det47, u47, v47, t47, w47;
    rt_ram #(.W(96), .A(LB)) u_v0  (.clk, .we(we_v0), .wa(wa_v0), .d(wd_v0), .re(1'b1), .ra(ra_v0),  .q(v0));
    rt_ram #(.W(96), .A(LB)) u_e1  (.clk, .we(we_e1), .wa(wa_e),  .d(wd_e),  .re(1'b1), .ra(ra_e1),  .q(e1));
    rt_ram #(.W(96), .A(LB)) u_e2  (.clk, .we(we_e2), .wa(wa_e),  .d(wd_e),  .re(1'b1), .ra(ra_e2),  .q(e2));
    rt_ram #(.W(96), .A(LB)) u_e2b (.clk, .we(we_e2), .wa(wa_e),  .d(wd_e),  .re(1'b1), .ra(ra_e2b), .q(e2b));

    rt_cross u_p (.clk, .a(d0), .b(e2), .y(p));                                                     //  0 .. 11
    for (genvar i = 0; i < 3; i++) begin : g_s
        rt_add u_s (.clk, .a(o4[i]), .b({!v0[i][31], v0[i][30:0]}), .y(s[i]));                      //  4 .. 11
    end
    rt_dot   u_det (.clk, .a(e1), .b(p), .y(det29));                                                // 11 .. 29
    rt_dot   u_u   (.clk, .a(s),  .b(p), .y(u29));
    rt_cross u_q   (.clk, .a(s),  .b(e1), .y(q));                                                   // 11 .. 22
    rt_dot   u_v   (.clk, .a(d22), .b(q), .y(v40));                                                 // 22 .. 40
    rt_dot   u_t   (.clk, .a(e2b), .b(q), .y(t40));
    rt_dly #(.W(64), .N(11)) u_d0 (.clk, .d({det29, u29}), .q({det40, u40}));
    rt_add   u_w   (.clk, .a(u40), .b(v40), .y(w47));                                               // 40 .. 47
    rt_dly #(.W(128), .N(7)) u_d1 (.clk, .d({det40, u40, v40, t40}), .q({det47, u47, v47, t47}));

    // tmin * |det| < |t'| < tmax * |det|; the key of t' is that of t' * 1.0
    logic [57:0] k_lo, k_hi, k_t;
    logic        lo44, hi44, lo48, hi48;
    rt_key u_lo (.clk, .a(tmin40), .b(det40[30:0]), .key(k_lo));
    rt_key u_hi (.clk, .a(tmax40), .b(det40[30:0]), .key(k_hi));
    rt_dly #(.W(58), .N(3)) u_kt (.clk, .d(t40[30:23] == '0 ? 58'd0 :
        {10'(t40[30:23]) + 10'd127, 1'b1, t40[22:0], 24'd0}), .q(k_t));
    rt_dly #(.W(2), .N(4)) u_r (.clk, .d({lo44, hi44}), .q({lo48, hi48}));

    logic sgn_ok, fin_ok, sum_ok;
    logic [3:0][30:0] r48;
    wire  s47 = det47[31];
    always_ff @(posedge clk) begin
        lo44   <= k_lo < k_t;
        hi44   <= k_t < k_hi;
        sgn_ok <= (u47[31] == s47 || u47[30:23] == '0) && (v47[31] == s47 || v47[30:23] == '0) && t47[31] == s47 &&
                  !(cull47 && s47);
        fin_ok <= det47[30:23] != '0 && !(&det47[30:23]) && !(&u47[30:23]) && !(&v47[30:23]) && !(&t47[30:23]);
        sum_ok <= w47[30:0] <= det47[30:0];
        r48    <= {t47[30:0], u47[30:0], v47[30:0], det47[30:0]};
        hit    <= sgn_ok && fin_ok && sum_ok && lo48 && hi48;
        {t, u, v, det} <= r48;
    end
endmodule

// ---------------------------------------------------------------- nearer one of two hits, 5 clocks; a wins if equal
module rt_near #(parameter int LU = 7) (
    input  logic          clk,
    input  logic          a_hit, b_hit,
    input  logic [30:0]   a_t, a_u, a_v, a_det, b_t, b_u, b_v, b_det,
    input  logic [LU-1:0] a_id, b_id,
    output logic          y_hit,
    output logic [30:0]   y_t, y_u, y_v, y_det,
    output logic [LU-1:0] y_id
);
    localparam int W = 125 + LU;
    logic [57:0]  ka, kb;
    logic [W-1:0] a4, b4;
    logic         lt;
    rt_key u_a (.clk, .a(a_t), .b(b_det), .key(ka));
    rt_key u_b (.clk, .a(b_t), .b(a_det), .key(kb));
    rt_dly #(.W(W), .N(4)) u_da (.clk, .d({a_hit, a_t, a_u, a_v, a_det, a_id}), .q(a4));
    rt_dly #(.W(W), .N(4)) u_db (.clk, .d({b_hit, b_t, b_u, b_v, b_det, b_id}), .q(b4));
    always_ff @(posedge clk) begin
        lt <= kb < ka;
        {y_hit, y_t, y_u, y_v, y_det, y_id} <= b4[W-1] && (!a4[W-1] || lt) ? b4 : a4;
    end
endmodule

// ---------------------------------------------------------------- top: loading, issue, tree, division, results
module ray_tri #(
    parameter int LU = 7,                              // units
    parameter int LB = 10,                             // triangles per unit = batches
    parameter int LT = 8,                              // bits of a tag
    parameter int LF = 6                               // results under way or waiting
) (
    input  logic             clk,
    input  logic             rst,
    input  logic             tri_valid,
    input  logic [LB+LU-1:0] tri_addr,
    input  logic [95:0]      tri_data,
    input  logic             ray_valid,
    output logic             ray_ready,
    input  logic [95:0]      ray_data,
    output logic             res_valid,
    input  logic             res_ready,
    output logic             res_hit,
    output logic [31:0]      res_t, res_u, res_v,
    output logic [LB+LU-1:0] res_tri,
    output logic [LT-1:0]    res_tag
);
    localparam int P = 1 << LU;
    localparam int T_HIT = 50, T_ROOT = T_HIT + 5*LU, T_DIV = T_ROOT + 29;      // clocks after the issue of a batch

    // ---- triangles: v0 goes straight in, the edges through the subtractors ----
    logic                ld_v;
    logic [1:0]          ld_k;                         // which vertex
    logic [LB+LU-1:0]    ld_a;
    logic [2:0][31:0]    ld_d, ld_v0, ld_e;
    logic [7:1]          lp_v, lp_k;                   // edges in the subtractors, lp_k: e2
    logic [LB+LU-1:0]    lp_a;
    logic [1:0]          tri_k;
    always_ff @(posedge clk) begin
        ld_v <= tri_valid;
        ld_k <= tri_k;
        ld_d <= tri_data;
        if (tri_valid) begin
            tri_k <= tri_k == 2'd2 ? 2'd0 : tri_k + 2'd1;
            if (tri_k == 2'd0) ld_a <= tri_addr;
        end
        if (ld_v && ld_k == 2'd0) ld_v0 <= ld_d;
        lp_v <= {lp_v[6:1], ld_v && ld_k != 2'd0};
        lp_k <= {lp_k[6:1], ld_k == 2'd2};
        if (rst) begin
            tri_k <= '0;
            ld_v  <= 1'b0;
            lp_v  <= '0;
        end
    end
    for (genvar i = 0; i < 3; i++) begin : g_e
        rt_add u_e (.clk, .a(ld_d[i]), .b({!ld_v0[i][31], ld_v0[i][30:0]}), .y(ld_e[i]));
    end
    rt_dly #(.W(LB+LU), .N(7)) u_la (.clk, .d(ld_a), .q(lp_a));

    // ---- rays: three beats into a buffer, then one batch per clock ----
    typedef struct packed {
        logic             any, cull;
        logic [LT-1:0]    tag;
        logic [LB:0]      count;
        logic [LB-1:0]    batch;
        logic [31:0]      tmax, tmin;
        logic [2:0][31:0] d, o;
    } ray_t;
    typedef struct packed {                            // what goes along with a batch
        logic             none;                        // no batch: ends a ray of no batches or a stopped one
        logic             last, any;
        logic [LF:0]      seq;                         // number of the ray
        logic [LT-1:0]    tag;
        logic [LB-1:0]    batch;
    } op_t;
    ray_t                buf_q, act;
    logic                buf_v, act_v;
    logic [1:0]          ray_k;
    logic [LF:0]         act_seq, credit;
    logic                stop_v;
    logic [LF:0]         stop_seq;
    logic                pop;
    wire                 stop  = stop_v && act.any && stop_seq == act_seq;
    wire                 none  = stop || act.count == '0;
    wire                 last  = none || act.count == (LB+1)'(1);
    wire                 load  = buf_v && credit != '0 && (!act_v || last);
    assign ray_ready = !buf_v || load;
    always_ff @(posedge clk) begin
        if (load) begin
            act     <= buf_q;
            act_seq <= act_seq + 1'b1;
            buf_v   <= 1'b0;
        end else if (act_v && !last) begin
            act.batch <= act.batch + 1'b1;
            act.count <= act.count - 1'b1;
        end
        act_v <= load || (act_v && !last);
        if (ray_valid && ray_ready) begin
            ray_k <= ray_k == 2'd2 ? 2'd0 : ray_k + 2'd1;
            case (ray_k)
                2'd0:    buf_q.o <= ray_data;
                2'd1:    buf_q.d <= ray_data;
                default: begin
                    {buf_q.any, buf_q.cull, buf_q.tag, buf_q.count, buf_q.batch, buf_q.tmax, buf_q.tmin} <=
                        ray_data[0 +: 64 + 2*LB + 1 + LT + 2];
                    buf_v <= 1'b1;
                end
            endcase
        end
        credit <= credit - (LF+1)'(load) + (LF+1)'(pop);
        if (rst) begin
            buf_v   <= 1'b0;
            act_v   <= 1'b0;
            ray_k   <= '0;
            act_seq <= '0;
            credit  <= (LF+1)'(1 << LF);
        end
    end

    // ---- the ray and the batch number, delayed for all units together; index = clocks after the issue ----
    logic [22:1][LB-1:0]       b_d;
    logic [23:1][95:0]         d_d;
    logic [5:1][95:0]          o_d;
    logic [61:0]               tm41;
    logic                      cull48;
    logic [T_DIV:1]            c_v;
    op_t  [T_DIV:1]            c;
    always_ff @(posedge clk) begin
        b_d <= {b_d[21:1], act.batch};
        d_d <= {d_d[22:1], act.d};
        o_d <= {o_d[4:1], act.o};
        c_v <= {c_v[T_DIV-1:1], act_v};
        c   <= {c[T_DIV-1:1], {none, last, act.any, act_seq, act.tag, act.batch}};
        if (rst) c_v <= '0;
    end
    rt_dly #(.W(62), .N(41)) u_tm (.clk, .d({act.tmin[30:0], act.tmax[30:0]}), .q(tm41));
    rt_dly #(.W(1),  .N(48)) u_cu (.clk, .d(act.cull), .q(cull48));

    // ---- units and tree: node n has the children 2n and 2n+1, unit i is node P+i ----
    wire                    n_hit [1:2*P-1];
    wire  [30:0]            n_t [1:2*P-1], n_u [1:2*P-1], n_v [1:2*P-1], n_det [1:2*P-1];
    wire  [LU-1:0]          n_id [1:2*P-1];
    for (genvar i = 0; i < P; i++) begin : g_u
        wire mine_v0 = ld_a[LU-1:0] == LU'(i), mine_e = lp_a[LU-1:0] == LU'(i);
        assign n_id[P+i] = LU'(i);
        rt_unit #(.LB(LB)) u_unit (.clk,
            .we_v0(ld_v && ld_k == 2'd0 && mine_v0), .wa_v0(ld_a[LU +: LB]), .wd_v0(ld_d),
            .we_e1(lp_v[7] && !lp_k[7] && mine_e), .we_e2(lp_v[7] && lp_k[7] && mine_e), .wa_e(lp_a[LU +: LB]), .wd_e(ld_e),
            .ra_e2(act.batch), .ra_v0(b_d[4]), .ra_e1(b_d[11]), .ra_e2b(b_d[22]),
            .d0(d_d[1]), .o4(o_d[5]), .d22(d_d[23]), .tmin40(tm41[61:31]), .tmax40(tm41[30:0]), .cull47(cull48),
            .hit(n_hit[P+i]), .t(n_t[P+i]), .u(n_u[P+i]), .v(n_v[P+i]), .det(n_det[P+i]));
    end
    for (genvar n = 1; n < P; n++) begin : g_n
        rt_near #(.LU(LU)) u_near (.clk,
            .a_hit(n_hit[2*n]), .a_t(n_t[2*n]), .a_u(n_u[2*n]), .a_v(n_v[2*n]), .a_det(n_det[2*n]), .a_id(n_id[2*n]),
            .b_hit(n_hit[2*n+1]), .b_t(n_t[2*n+1]), .b_u(n_u[2*n+1]), .b_v(n_v[2*n+1]), .b_det(n_det[2*n+1]), .b_id(n_id[2*n+1]),
            .y_hit(n_hit[n]), .y_t(n_t[n]), .y_u(n_u[n]), .y_v(n_v[n]), .y_det(n_det[n]), .y_id(n_id[n]));
    end

    // ---- a hit ends an any-hit ray that is still being issued ----
    always_ff @(posedge clk) begin
        stop_v   <= c_v[T_ROOT] && !c[T_ROOT].none && n_hit[1] && !rst;
        stop_seq <= c[T_ROOT].seq;
    end

    // ---- division and the best of the batches ----
    logic          x_hit, best_v;
    logic [LU-1:0] x_id;
    typedef struct packed {
        logic             hit;
        logic [30:0]      t, u, v;
        logic [LB+LU-1:0] id;
    } hit_t;
    hit_t          x, best;
    rt_div u_dt (.clk, .a(n_t[1]), .b(n_det[1]), .y(x.t));
    rt_div u_du (.clk, .a(n_u[1]), .b(n_det[1]), .y(x.u));
    rt_div u_dv (.clk, .a(n_v[1]), .b(n_det[1]), .y(x.v));
    rt_dly #(.W(LU+1), .N(29)) u_dh (.clk, .d({n_hit[1], n_id[1]}), .q({x_hit, x_id}));
    assign x.hit = x_hit && !c[T_DIV].none;
    assign x.id  = {c[T_DIV].batch, x_id};
    wire           take = x.hit && (!best_v || (!c[T_DIV].any && x.t < best.t));
    wire hit_t     now  = take ? x : best_v ? best : '0;

    logic                          f_we, f_v;
    logic [LF:0]                   wp, rp;
    logic [$bits(hit_t)+LT-1:0]    f_d, f_q;
    hit_t                          y;
    wire                           f_re = wp != rp && (!f_v || res_ready);
    always_ff @(posedge clk) begin
        if (c_v[T_DIV]) begin
            best   <= now;
            best_v <= now.hit && !c[T_DIV].last;
        end
        f_we <= c_v[T_DIV] && c[T_DIV].last;
        f_d  <= {now, c[T_DIV].tag};
        if (f_we) wp <= wp + 1'b1;
        if (f_re) rp <= rp + 1'b1;
        f_v <= f_re || (f_v && !res_ready);
        if (rst) begin
            best_v <= 1'b0;
            f_we   <= 1'b0;
            wp     <= '0;
            rp     <= '0;
            f_v    <= 1'b0;
        end
    end
    rt_ram #(.W($bits(hit_t) + LT), .A(LF)) u_fifo (.clk, .we(f_we), .wa(wp[LF-1:0]), .d(f_d), .re(f_re), .ra(rp[LF-1:0]), .q(f_q));
    assign {y, res_tag} = f_q;
    assign res_valid = f_v;
    assign pop       = res_valid && res_ready;
    assign res_hit   = y.hit;
    assign res_t     = {1'b0, y.t};
    assign res_u     = {1'b0, y.u};
    assign res_v     = {1'b0, y.v};
    assign res_tri   = y.id;
endmodule
