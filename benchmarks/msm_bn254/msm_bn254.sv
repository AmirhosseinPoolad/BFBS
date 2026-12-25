// msm_bn254: multi-scalar multiplication R = k_0*P_0 + k_1*P_1 + ... on the curve BN254
// (alt_bn128) G1, y^2 = x^3 + 3 over the 254-bit prime P. This sum dominates the proving time of
// pairing based proof systems such as Groth16 and of polynomial commitments.
//
// Input (in_valid/in_ready): 6 beats of 128 bits per term, low half first: x, y (affine, plain integers
//   below P, not Montgomery form) and the scalar k, any 256-bit unsigned value (bits from SCALAR_W up
//   are ignored). x = y = 0 stands for the point at infinity. in_last marks the last beat of the
//   last term of a job; the number of terms is not limited. A term with x or y >= P is left out and
//   sets res_err. If in_last comes on another beat than the 6th, the incomplete term is left out,
//   the job ends there and res_err is set. That a point lies on the curve is not checked, the result
//   is meaningless if one does not.
// Output (res_valid/res_ready): 4 beats, x low, x high, y low, y high, plain integers below P. res_last
//   marks the 4th beat. res_inf (the sum is the point at infinity, x = y = 0) and res_err hold
//   for all 4 beats. The next job is accepted after the 4th beat.
// rst (synchronous, one clock is enough) drops the job; in_ready then stays low while the buckets are cleared,
//   WL * 2^(C-1) clocks.
//
// Method (Pippenger): scalars are recoded into W signed C-bit digits in -2^(C-1) .. 2^(C-1)-1. For every
//   window w a point is added to or subtracted from bucket |digit|. Afterwards the buckets of a window
//   are summed up with their weights by running sums, and the window sums are combined by C
//   doublings per window. With the defaults: W = 24 windows of 1024 buckets.
// Architecture: LANES lanes, each with WL = W/LANES (rounded up) windows, their buckets in block RAM and a fully pipelined
//   point adder that starts one addition per clock. A term is broadcast; each lane needs a clock per digit.
//   An addition takes 100 clocks from bucket read to write-back. An operation whose bucket is still in the
//   adder goes to a retry FIFO and lets the following ones pass (the order of additions does not matter).
//   The top window has only a few scalar bits; its additions alternate between 2^SEG_LOG copies of its buckets.
//   The reduction uses the same adders. For it, a window is cut into 2^SEG_LOG segments so that enough
//   independent running sums are there to fill the pipeline.
// Timing (defaults): 6 clocks per term, the rate of the input, plus one clock for every retry; in the worst case,
//   equal scalars in all terms, one term per about 120 clocks (an addition and the way round the retry FIFO). About 48000 clocks from the last term to the result.
// Coordinates inside are homogeneous (X:Y:Z), and the powers of R = 2^264 left by the Montgomery
//   reductions are common to X, Y and Z, so neither input nor output needs a domain conversion.
// Restrictions: SEG_LOG >= 1, C >= SEG_LOG + 2, SCALAR_W <= 256.

// Shift register, N clocks
module msm_dly #(
    parameter int W = 8,
    parameter int N = 1
) (
    input  logic         clk,
    input  logic [W-1:0] d,
    output logic [W-1:0] q
);
    generate if (N == 1) begin : g_one
        always_ff @(posedge clk) q <= d;
    end else begin : g_many
        logic [N*W-1:0] sr;
        always_ff @(posedge clk) sr <= {sr[(N-1)*W-1:0], d};
        assign q = sr[N*W-1 -: W];
    end endgenerate
endmodule


// Two-clock adder, carry chain cut in the middle
module msm_add2 #(
    parameter int W = 396
) (
    input  logic         clk,
    input  logic [W-1:0] a,
    input  logic [W-1:0] b,
    output logic [W-1:0] s
);
    localparam int L = W / 2;
    localparam int H = W - L;
    logic [L:0]   lo;
    logic [H-1:0] ah, bh;
    always_ff @(posedge clk) begin
        lo <= {1'b0, a[L-1:0]} + {1'b0, b[L-1:0]};
        ah <= a[W-1:L];
        bh <= b[W-1:L];
        s  <= {ah + bh + H'(lo[L]), lo[L-1:0]};
    end
endmodule


// W x W product, W = 66..68, three limbs, six multipliers of at most 25x25. 7 clocks.
// CB = 1: b is a constant and is not registered (same in the modules below).
module msm_ka3 #(
    parameter int W  = 66,
    parameter bit CB = 1'b0
) (
    input  logic           clk,
    input  logic [W-1:0]   a,
    input  logic [W-1:0]   b,
    output logic [2*W-1:0] p
);
    localparam int H = W - 44;                 // top limb
    logic [21:0]  a0, a1, b0, b1;
    logic [H-1:0] a2, b2;
    logic [22:0]  a01, b01;
    logic [H:0]   a02, a12, b02, b12;
    always_ff @(posedge clk) begin
        a0  <= a[21:0];
        a1  <= a[43:22];
        a2  <= a[W-1:44];
        a01 <= 23'(a[21:0]) + 23'(a[43:22]);
        a02 <= (H+1)'(a[21:0]) + (H+1)'(a[W-1:44]);
        a12 <= (H+1)'(a[43:22]) + (H+1)'(a[W-1:44]);
    end
    logic [22:0] b01_d;
    logic [H:0]  b02_d, b12_d;
    assign b01_d = 23'(b[21:0]) + 23'(b[43:22]);
    assign b02_d = (H+1)'(b[21:0]) + (H+1)'(b[W-1:44]);
    assign b12_d = (H+1)'(b[43:22]) + (H+1)'(b[W-1:44]);
    generate if (CB) begin : g_const
        assign {b2, b1, b0}    = b;
        assign {b01, b02, b12} = {b01_d, b02_d, b12_d};
    end else begin : g_var
        always_ff @(posedge clk) begin
            {b2, b1, b0}    <= b;
            {b01, b02, b12} <= {b01_d, b02_d, b12_d};
        end
    end endgenerate

    // products, two registers
    logic [43:0]    d0m, d1m, d0, d1, d0x, d1x;
    logic [2*H-1:0] d2m, d2, d2x;
    logic [45:0]    c01m, c01, c01x;
    logic [2*H+1:0] c02m, c12m, c02, c12, c02x, c12x;
    logic [44:0]    q01;
    logic [2*H:0]   q02, q12;
    logic [44:0]    e01;
    logic [H+22:0]  e02, e12;
    logic [2*W-1:0] base, s0, s1;
    always_ff @(posedge clk) begin
        d0m  <= a0 * b0;
        d1m  <= a1 * b1;
        d2m  <= a2 * b2;
        c01m <= a01 * b01;
        c02m <= a02 * b02;
        c12m <= a12 * b12;
        {d0, d1, d2, c01, c02, c12} <= {d0m, d1m, d2m, c01m, c02m, c12m};
        // cross terms: a0*b1 + a1*b0 = (a0+a1)*(b0+b1) - a0*b0 - a1*b1 and so on
        q01  <= 45'(d0) + 45'(d1);
        q02  <= (2*H+1)'(d0) + (2*H+1)'(d2);
        q12  <= (2*H+1)'(d1) + (2*H+1)'(d2);
        {d0x, d1x, d2x, c01x, c02x, c12x} <= {d0, d1, d2, c01, c02, c12};
        e01  <= 45'(c01x - 46'(q01));
        e02  <= (H+23)'(c02x - (2*H+2)'(q02));
        e12  <= (H+23)'(c12x - (2*H+2)'(q12));
        base <= {d2x, d1x, d0x};
        s0   <= base + ((2*W)'(e02) << 44);
        s1   <= ((2*W)'(e01) << 22) + ((2*W)'(e12) << 66);
        p    <= s0 + s1;
    end
endmodule


// Low 66 bits of a 66 x 66 product, six 22x22 multipliers. 6 clocks.
module msm_lo3 #(
    parameter bit CB = 1'b0
) (
    input  logic        clk,
    input  logic [65:0] a,
    input  logic [65:0] b,
    output logic [65:0] p
);
    logic [21:0] a0, a1, a2, b0, b1, b2;
    logic [43:0] m00m, m01m, m10m, m00, m01, m10, m00x, m00y, t1, u;
    logic [21:0] m02m, m11m, m20m, m02, m11, m20, t2;
    generate if (CB) begin : g_const
        assign {b2, b1, b0} = b;
    end else begin : g_var
        always_ff @(posedge clk) {b2, b1, b0} <= b;
    end endgenerate
    always_ff @(posedge clk) begin
        {a2, a1, a0} <= a;
        m00m <= a0 * b0;
        m01m <= a0 * b1;
        m10m <= a1 * b0;
        m02m <= a0 * b2;
        m11m <= a1 * b1;
        m20m <= a2 * b0;
        {m00, m01, m10, m02, m11, m20} <= {m00m, m01m, m10m, m02m, m11m, m20m};
        t1   <= m01 + m10;
        t2   <= m02 + m11 + m20;
        m00x <= m00;
        u    <= t1 + {t2, 22'd0};
        m00y <= m00x;
        p    <= {44'(m00y[43:22]) + u, m00y[21:0]};
    end
endmodule


// W x W product, W = 132 or 133, 18 multipliers. 11 clocks.
module msm_ka6 #(
    parameter int W  = 132,
    parameter bit CB = 1'b0
) (
    input  logic           clk,
    input  logic [W-1:0]   a,
    input  logic [W-1:0]   b,
    output logic [2*W-1:0] p
);
    localparam int H = W - 66;
    logic [65:0]  a0, b0;
    logic [H-1:0] a1, b1;
    logic [H:0]   as, bs, bs_d;
    assign bs_d = (H+1)'(b[65:0]) + (H+1)'(b[W-1:66]);
    always_ff @(posedge clk) begin
        {a1, a0} <= a;
        as       <= (H+1)'(a[65:0]) + (H+1)'(a[W-1:66]);
    end
    generate if (CB) begin : g_const
        assign {b1, b0} = b;
        assign bs       = bs_d;
    end else begin : g_var
        always_ff @(posedge clk) begin
            {b1, b0} <= b;
            bs       <= bs_d;
        end
    end endgenerate

    logic [131:0]   p0;
    logic [2*H-1:0] p1;
    logic [2*H+1:0] pm, pmx;
    msm_ka3 #(.W(66),  .CB(CB)) u0 (.clk(clk), .a(a0), .b(b0), .p(p0));
    msm_ka3 #(.W(H),   .CB(CB)) u1 (.clk(clk), .a(a1), .b(b1), .p(p1));
    msm_ka3 #(.W(H+1), .CB(CB)) um (.clk(clk), .a(as), .b(bs), .p(pm));

    logic [2*H:0]   q;
    logic [H+66:0]  mid;
    logic [2*W-1:0] base1, base2;
    always_ff @(posedge clk) begin
        q     <= (2*H+1)'(p0) + (2*H+1)'(p1);
        pmx   <= pm;
        base1 <= {p1, p0};
        mid   <= (H+67)'(pmx - (2*H+2)'(q));
        base2 <= base1;
        p     <= {base2[2*W-1:66] + (2*W-66)'(mid), base2[65:0]};
    end
endmodule


// Low 132 bits of a 132 x 132 product, 18 multipliers. 8 clocks.
module msm_lo6 #(
    parameter bit CB = 1'b0
) (
    input  logic         clk,
    input  logic [131:0] a,
    input  logic [131:0] b,
    output logic [131:0] p
);
    logic [131:0] f;
    logic [65:0]  l1, l2, m;
    msm_ka3 #(.W(66), .CB(CB)) uf (.clk(clk), .a(a[65:0]),   .b(b[65:0]),   .p(f));
    msm_lo3 #(.CB(CB))         u1 (.clk(clk), .a(a[65:0]),   .b(b[131:66]), .p(l1));
    msm_lo3 #(.CB(CB))         u2 (.clk(clk), .a(a[131:66]), .b(b[65:0]),   .p(l2));
    always_ff @(posedge clk) begin
        m <= l1 + l2;
        p <= {f[131:66] + m, f[65:0]};
    end
endmodule


// 264 x 264 product, 54 multipliers. 16 clocks.
module msm_mul #(
    parameter bit CB = 1'b0
) (
    input  logic         clk,
    input  logic [263:0] a,
    input  logic [263:0] b,
    output logic [527:0] p
);
    logic [131:0] a0, a1, b0, b1;
    logic [132:0] as, bs, bs_d;
    assign bs_d = 133'(b[131:0]) + 133'(b[263:132]);
    always_ff @(posedge clk) begin
        {a1, a0} <= a;
        as       <= 133'(a[131:0]) + 133'(a[263:132]);
    end
    generate if (CB) begin : g_const
        assign {b1, b0} = b;
        assign bs       = bs_d;
    end else begin : g_var
        always_ff @(posedge clk) begin
            {b1, b0} <= b;
            bs       <= bs_d;
        end
    end endgenerate

    logic [263:0] p0, p1;
    logic [265:0] pm, pmx;
    msm_ka6 #(.W(132), .CB(CB)) u0 (.clk(clk), .a(a0), .b(b0), .p(p0));
    msm_ka6 #(.W(132), .CB(CB)) u1 (.clk(clk), .a(a1), .b(b1), .p(p1));
    msm_ka6 #(.W(133), .CB(CB)) um (.clk(clk), .a(as), .b(bs), .p(pm));

    logic [264:0] q, mid;
    logic [527:0] base1, base2;
    always_ff @(posedge clk) begin
        q     <= 265'(p0) + 265'(p1);
        pmx   <= pm;
        base1 <= {p1, p0};
        mid   <= 265'(pmx - 266'(q));
        base2 <= base1;
    end
    msm_add2 #(.W(396)) u_s (.clk(clk), .a(base2[527:132]), .b(396'(mid)), .s(p[527:132]));
    msm_dly  #(.W(132), .N(2)) u_l (.clk(clk), .d(base2[131:0]), .q(p[131:0]));
endmodule


// Low 264 bits of a 264 x 264 product, 54 multipliers. 12 clocks.
module msm_mullo #(
    parameter bit CB = 1'b0
) (
    input  logic         clk,
    input  logic [263:0] a,
    input  logic [263:0] b,
    output logic [263:0] p
);
    logic [263:0] f;
    logic [131:0] l1, l2, m, mx;
    msm_ka6 #(.W(132), .CB(CB)) uf (.clk(clk), .a(a[131:0]),   .b(b[131:0]),   .p(f));
    msm_lo6 #(.CB(CB))          u1 (.clk(clk), .a(a[131:0]),   .b(b[263:132]), .p(l1));
    msm_lo6 #(.CB(CB))          u2 (.clk(clk), .a(a[263:132]), .b(b[131:0]),   .p(l2));
    always_ff @(posedge clk) m <= l1 + l2;
    msm_dly #(.W(132), .N(2)) u_m (.clk(clk), .d(m), .q(mx));
    always_ff @(posedge clk) p <= {f[263:132] + mx, f[131:0]};
endmodule


// Montgomery reduction t = T / 2^264 mod P, t < T/2^264 + P. 108 multipliers, 29 clocks.
module msm_redc (
    input  logic         clk,
    input  logic [515:0] t_in,
    output logic [253:0] t_out
);
    localparam logic [263:0] P =
        264'h0030644e72e131a029b85045b68181585d97816a916871ca8d3c208c16d87cfd47;
    localparam logic [263:0] PINV =            // -1/P mod 2^264
        264'h6ff57a22b791888c6bd8afcbd01833da809ede7d651eca6ac987d20782e4866389;
    logic [263:0] m;
    logic [527:0] mp;
    msm_mullo #(.CB(1'b1)) u_m  (.clk(clk), .a(t_in[263:0]), .b(PINV), .p(m));
    msm_mul   #(.CB(1'b1)) u_mp (.clk(clk), .a(m), .b(P), .p(mp));

    // The low halves of T and m*P add up to 0 or 2^264; the carry is 1 unless the low half of T is 0.
    logic [21:0]  nzg;
    logic         nz, nz_d;
    logic [251:0] hi;
    always_ff @(posedge clk) begin
        for (int i = 0; i < 22; i = i + 1) nzg[i] <= |t_in[12*i +: 12];
        nz <= |nzg;
    end
    msm_dly #(.W(1),   .N(26)) u_nz (.clk(clk), .d(nz), .q(nz_d));
    msm_dly #(.W(252), .N(28)) u_hi (.clk(clk), .d(t_in[515:264]), .q(hi));
    always_ff @(posedge clk) t_out <= mp[517:264] + 254'(hi) + 254'(nz_d);
endmodule


// Complete addition on y^2 = x^3 + 3 in projective coordinates (Renes, Costello, Batina 2015,
// algorithm 7): valid for equal points, opposite points and the identity (0:1:0). One addition per
// clock, 97 clocks. 12 products and 9 reductions, 1620 multipliers.
// Coordinates are any representatives below 2^254 = 1.32 P. Results stay below 1.17 P without a final
// subtraction, because R = 2^264 leaves a factor P/R < 2^-10 on the size of the products.
// Every coordinate of the result carries the same power of R, so it needs no correction.
module msm_padd (
    input  logic         clk,
    input  logic [253:0] x1, y1, z1,
    input  logic [253:0] x2, y2, z2,
    output logic [253:0] x3, y3, z3
);
    localparam logic [263:0] P =
        264'h0030644e72e131a029b85045b68181585d97816a916871ca8d3c208c16d87cfd47;
    localparam logic [263:0] P3  = 264'd3 * P;
    localparam logic [263:0] P10 = 264'd10 * P;
    localparam logic [515:0] PP146 = 516'(P) * 516'(P) * 516'd146;

    // first layer: x1x2, y1y2, z1z2 and the three products of sums
    logic [5:0][263:0] ma, mb;
    always_ff @(posedge clk) begin
        ma[0] <= 264'(x1);
        mb[0] <= 264'(x2);
        ma[1] <= 264'(y1);
        mb[1] <= 264'(y2);
        ma[2] <= 264'(z1);
        mb[2] <= 264'(z2);
        ma[3] <= 264'(x1) + 264'(y1);
        mb[3] <= 264'(x2) + 264'(y2);
        ma[4] <= 264'(y1) + 264'(z1);
        mb[4] <= 264'(y2) + 264'(z2);
        ma[5] <= 264'(x1) + 264'(z1);
        mb[5] <= 264'(x2) + 264'(z2);
    end
    logic [5:0][527:0] mt;
    logic [5:0][253:0] r;
    genvar i;
    generate for (i = 0; i < 6; i = i + 1) begin : g_l1
        msm_mul  u_m (.clk(clk), .a(ma[i]), .b(mb[i]), .p(mt[i]));
        msm_redc u_r (.clk(clk), .t_in(mt[i][515:0]), .t_out(r[i]));
    end endgenerate

    // t3 = x1y2 + x2y1, t4 = y1z2 + y2z1, ty = x1z2 + x2z1 (each below 4.01 P),
    // t0 = 3 x1x2, zp = y1y2 + 9 z1z2, tm = y1y2 - 9 z1z2, y9 = 9 ty
    logic [263:0] q3, q4, qy, k3, k4, ky, z9, x3a, x3b, x3c, y1a, y1k;
    logic [263:0] t3, t4, ty, zp, tm, t3c, t4c, zpc, tmc, y9;
    always_ff @(posedge clk) begin
        q3  <= 264'(r[0]) + 264'(r[1]);
        q4  <= 264'(r[1]) + 264'(r[2]);
        qy  <= 264'(r[0]) + 264'(r[2]);
        k3  <= 264'(r[3]) + P3;
        k4  <= 264'(r[4]) + P3;
        ky  <= 264'(r[5]) + P3;
        z9  <= {7'd0, r[2], 3'd0} + 264'(r[2]);
        x3a <= {9'd0, r[0], 1'b0} + 264'(r[0]);
        y1a <= 264'(r[1]);
        y1k <= 264'(r[1]) + P10;

        t3  <= k3 - q3;
        t4  <= k4 - q4;
        ty  <= ky - qy;
        zp  <= y1a + z9;
        tm  <= y1k - z9;
        x3b <= x3a;

        y9  <= {ty[260:0], 3'd0} + ty;
        {t3c, t4c, zpc, tmc, x3c} <= {t3, t4, zp, tm, x3b};
    end

    // second layer: x3 = t3 tm - t4 y9, y3 = tm zp + y9 t0, z3 = zp t4 + t0 t3
    logic [5:0][527:0] w;
    msm_mul u_w0 (.clk(clk), .a(t3c), .b(tmc), .p(w[0]));
    msm_mul u_w1 (.clk(clk), .a(t4c), .b(y9),  .p(w[1]));
    msm_mul u_w2 (.clk(clk), .a(tmc), .b(zpc), .p(w[2]));
    msm_mul u_w3 (.clk(clk), .a(y9),  .b(x3c), .p(w[3]));
    msm_mul u_w4 (.clk(clk), .a(zpc), .b(t4c), .p(w[4]));
    msm_mul u_w5 (.clk(clk), .a(x3c), .b(t3c), .p(w[5]));

    // x3 sum: 146 P^2 keeps it positive, carry-save stage for the third operand
    logic [515:0] xs, xc, xt, yt, zt, w1n;
    logic [253:0] yr, zr;
    assign w1n = ~w[1][515:0];
    always_ff @(posedge clk) begin
        xs <= w[0][515:0] ^ w1n ^ PP146;
        xc <= {(w[0][514:0] & w1n[514:0]) | (w[0][514:0] & PP146[514:0]) | (w1n[514:0] & PP146[514:0]), 1'b1};
    end
    msm_add2 #(.W(516)) u_xs (.clk(clk), .a(xs), .b(xc), .s(xt));
    msm_add2 #(.W(516)) u_ys (.clk(clk), .a(w[2][515:0]), .b(w[3][515:0]), .s(yt));
    msm_add2 #(.W(516)) u_zs (.clk(clk), .a(w[4][515:0]), .b(w[5][515:0]), .s(zt));
    msm_redc u_rx (.clk(clk), .t_in(xt), .t_out(x3));
    msm_redc u_ry (.clk(clk), .t_in(yt), .t_out(yr));
    msm_redc u_rz (.clk(clk), .t_in(zt), .t_out(zr));
    msm_dly #(.W(508), .N(1)) u_yz (.clk(clk), .d({yr, zr}), .q({y3, z3}));
endmodule


// One lane: bucket memory for WL windows, one point adder, and a small register file of points for the
// bucket reduction. During accumulation the lane works on its own; during the reduction it carries out
// the operations of the common sequencer (op_*), one per clock, result readable PIPE clocks later.
module msm_lane #(
    parameter int C    = 10,                   // digit width
    parameter int WL   = 13,                   // windows of this lane
    parameter int RD   = 104,                  // register file depth
    parameter int KTOP = WL,                   // position of the window that is spread over the segments, WL: none
    parameter int GLOG = 7,                    // log2 of the buckets per segment
    parameter bit EXT  = 1'b1,                 // lane takes operands from other lanes
    parameter int AW   = $clog2(WL << (C-1)),
    parameter int RAW  = $clog2(RD)
) (
    input  logic              clk,
    input  logic              rst,
    // terms: affine point and WL digits, each stored with an offset of 2^(C-1)
    input  logic              pt_valid,
    output logic              pt_ready,
    input  logic [253:0]      pt_x,
    input  logic [253:0]      pt_y,
    input  logic [WL*C-1:0]   pt_dig,
    output logic              idle,
    // sequencer: reg[op_dst] = reg[op_a] + (bucket[op_bk] | reg[op_b] | ext_in)
    input  logic              op_v,
    input  logic              op_red,          // operands come from the memories
    input  logic              op_usebk,
    input  logic              op_useext,
    input  logic              op_clrbk,        // bucket[op_bk] = identity, after its use
    input  logic              op_clrrf,        // reg[op_dst] = identity
    input  logic [RAW-1:0]    op_a,
    input  logic [RAW-1:0]    op_b,
    input  logic [RAW-1:0]    op_dst,
    input  logic [AW-1:0]     op_bk,
    input  logic [761:0]      ext_in,
    output logic [761:0]      rfa_q,           // reg[op_a], reg[op_b]
    output logic [761:0]      rfb_q
);
    localparam int BD    = WL << (C-1);
    localparam int PLAT  = 97;                 // msm_padd
    localparam int RQAW  = 5;                  // retry FIFO, 32 entries
    localparam int RQHI  = 24;
    localparam int KW    = $clog2(WL + 1);
    localparam logic [253:0] P =
        254'h30644e72e131a029b85045b68181585d97816a916871ca8d3c208c16d87cfd47;
    localparam logic [761:0] IDENT = {254'd0, 254'd1, 254'd0};

    // ---- S0: next digit of the current term, or a retry ----
    logic              cur_v;
    logic [253:0]      cur_x, cur_y;
    logic [WL*C-1:0]   cur_dig;
    logic [KW-1:0]     cur_k;
    logic [AW-1:0]     cur_base;
    logic              rq_v;
    logic [AW+508:0]   rq_q;                   // {bucket, negate, x, y}
    logic [RQAW:0]     rq_cnt;

    logic [C-1:0]      dig;
    logic              dig_nz, dig_neg, rq_hi, take_rq, take_new, step, last_k;
    logic [C-2:0]      dig_idx, dig_idx0;
    assign dig      = cur_dig[C-1:0];
    assign dig_nz   = dig != {1'b1, {(C-1){1'b0}}};
    assign dig_neg  = !dig[C-1];
    assign dig_idx0 = dig_neg ? ~dig[C-2:0] : dig[C-2:0] - 1'b1;      // |digit| - 1
    // The top window has few scalar bits and would hit the same few buckets again and again. Its
    // additions go to the segments in turn, each of which holds a copy of these buckets.
    generate if (KTOP < WL) begin : g_spread
        logic [C-2-GLOG:0] copy;
        assign dig_idx = (cur_k == KW'(KTOP)) ? {copy, dig_idx0[GLOG-1:0]} : dig_idx0;
        always_ff @(posedge clk) begin
            if (rst)                                 copy <= '0;
            else if (take_new && cur_k == KW'(KTOP)) copy <= copy + 1'b1;
        end
    end else begin : g_plain
        assign dig_idx = dig_idx0;
    end endgenerate
    assign rq_hi    = rq_cnt >= (RQAW+1)'(RQHI);
    assign take_rq  = rq_v && (rq_hi || !(cur_v && dig_nz));
    assign take_new = cur_v && dig_nz && !rq_hi;
    assign step     = cur_v && (!dig_nz || take_new);
    assign last_k   = cur_k == KW'(WL - 1);
    assign pt_ready = !cur_v || (step && last_k);
    always_ff @(posedge clk) begin
        if (pt_valid && pt_ready) begin
            cur_x    <= pt_x;
            cur_y    <= pt_y;
            cur_dig  <= pt_dig;
            cur_k    <= '0;
            cur_base <= '0;
        end else if (step) begin
            cur_dig  <= cur_dig >> C;
            cur_k    <= cur_k + 1'b1;
            cur_base <= cur_base + (AW'(1) << (C-1));
        end
        if (pt_ready) cur_v <= pt_valid;
        if (rst) cur_v <= 1'b0;
    end

    // ---- S1: is a sum for this bucket still in the adder? ----
    // Two bits per bucket, one flipped when an addition starts and one when it is written back;
    // they differ while the addition is under way. A write-back in the clock of the lookup is
    // seen one clock late, which only costs a retry.
    logic              s0_v, s1_v, s1_neg;
    logic [AW-1:0]     s0_bk, s1_bk;
    logic [253:0]      s1_x, s1_y;
    logic              ta [0:BD-1];
    logic              tb [0:BD-1];
    logic              ta_q, tb_q, ta_cur, busy, issue;
    logic              byp_v, byp_t;
    logic [AW-1:0]     byp_bk;
    logic              wb_v, wb_rf, wb_t;
    logic [AW-1:0]     wb_bk;
    logic [RAW-1:0]    wb_rd;
    logic              clr2;
    logic [AW-1:0]     bk2;
    assign s0_v   = take_rq || take_new;
    assign s0_bk  = take_rq ? rq_q[509 +: AW] : cur_base + AW'(dig_idx);
    assign ta_cur = byp_v ? byp_t : ta_q;
    assign busy   = ta_cur != tb_q;
    assign issue  = s1_v && !busy;
    always_ff @(posedge clk) begin
        s1_v  <= s0_v;
        s1_bk <= s0_bk;
        {s1_neg, s1_x, s1_y} <= take_rq ? rq_q[508:0] : {dig_neg, cur_x, cur_y};
        // the write of the operation just ahead is not in ta_q yet
        byp_v <= issue && s0_bk == s1_bk;
        byp_t <= !ta_cur;
        if (rst) s1_v <= 1'b0;
    end
    always_ff @(posedge clk) begin
        ta_q <= ta[s0_bk];
        if (clr2)       ta[bk2]   <= 1'b0;
        else if (issue) ta[s1_bk] <= !ta_cur;
    end
    always_ff @(posedge clk) begin
        tb_q <= tb[s0_bk];
        if (clr2)                tb[bk2]   <= 1'b0;
        else if (wb_v && !wb_rf) tb[wb_bk] <= wb_t;
    end

    // ---- retry FIFO: operations that found their bucket busy ----
    logic [AW+508:0]   rq_mem [0:(1<<RQAW)-1];
    logic [RQAW-1:0]   rq_wp, rq_rp;
    logic              rq_push, rq_pop;
    assign rq_push = s1_v && busy;
    assign rq_pop  = (!rq_v || take_rq) && rq_cnt != 0;
    always_ff @(posedge clk) begin
        if (rq_push) rq_mem[rq_wp] <= {s1_bk, s1_neg, s1_x, s1_y};
        if (rq_pop)  rq_q <= rq_mem[rq_rp];
    end
    always_ff @(posedge clk) begin
        if (rq_push) rq_wp <= rq_wp + 1'b1;
        if (rq_pop)  rq_rp <= rq_rp + 1'b1;
        rq_cnt <= rq_cnt + (RQAW+1)'(rq_push) - (RQAW+1)'(rq_pop);
        rq_v   <= rq_pop || (rq_v && !take_rq);
        if (rst) begin
            rq_wp  <= '0;
            rq_rp  <= '0;
            rq_cnt <= '0;
            rq_v   <= 1'b0;
        end
    end

    // ---- S1..S3: memories ----
    logic [761:0]      bk_mem [0:BD-1];
    logic [761:0]      rfa_mem [0:RD-1];
    logic [761:0]      rfb_mem [0:RD-1];
    logic [761:0]      bk_r, bk_q, rfa_r, rfb_r;
    wire  [761:0]      res;                    // sum from the adder
    logic              rf_we;
    logic [RAW-1:0]    rf_wa;
    logic [761:0]      rf_wd;
    always_ff @(posedge clk) begin
        bk_r <= bk_mem[op_red ? op_bk : s1_bk];
        bk_q <= bk_r;
        clr2 <= op_clrbk && !rst;
        bk2  <= op_bk;
        if (clr2)                bk_mem[bk2]   <= IDENT;
        else if (wb_v && !wb_rf) bk_mem[wb_bk] <= res;
    end
    assign rf_we = op_clrrf || (wb_v && wb_rf);
    assign rf_wa = op_clrrf ? op_dst : wb_rd;
    assign rf_wd = op_clrrf ? IDENT : res;
    always_ff @(posedge clk) begin
        rfa_r <= rfa_mem[op_a];
        if (rf_we) rfa_mem[rf_wa] <= rf_wd;
    end
    always_ff @(posedge clk) begin
        rfb_r <= rfb_mem[op_b];
        if (rf_we) rfb_mem[rf_wa] <= rf_wd;
    end
    always_ff @(posedge clk) begin
        rfa_q <= rfa_r;
        rfb_q <= rfb_r;
    end

    // ---- S3: operands ----
    logic              s2_neg, red2, red3, ubk2, ubk3, uext2, uext3;
    logic [253:0]      s2_x, s2_y, s3_x, s3_y;
    logic [761:0]      pa, pb, pb_red;
    generate if (EXT) begin : g_ext
        assign pb_red = ubk3 ? bk_q : uext3 ? ext_in : rfb_q;
    end else begin : g_noext
        assign pb_red = ubk3 ? bk_q : rfb_q;
    end endgenerate
    always_ff @(posedge clk) begin
        {s2_neg, s2_x, s2_y} <= {s1_neg, s1_x, s1_y};
        s3_x <= s2_x;
        s3_y <= s2_neg ? P - s2_y : s2_y;
        {red2, ubk2, uext2} <= {op_red, op_usebk, op_useext};
        {red3, ubk3, uext3} <= {red2, ubk2, uext2};
        pa <= red3 ? rfa_q  : bk_q;
        pb <= red3 ? pb_red : {s3_x, s3_y, 254'd1};
    end
    wire add_clk;                              // net of its own, a simulation can hold the adder
    assign add_clk = clk;
    msm_padd u_add (
        .clk(add_clk),
        .x1(pa[761:508]), .y1(pa[507:254]), .z1(pa[253:0]),
        .x2(pb[761:508]), .y2(pb[507:254]), .z2(pb[253:0]),
        .x3(res[761:508]), .y3(res[507:254]), .z3(res[253:0]));

    // ---- destination of each addition ----
    logic [PLAT+2:0]   v_sr;
    always_ff @(posedge clk) v_sr <= rst ? '0 : {v_sr[PLAT+1:0], issue || op_v};
    assign wb_v = v_sr[PLAT+2];
    msm_dly #(.W(AW + RAW + 2), .N(PLAT + 3)) u_tag (
        .clk(clk), .d({op_red, !ta_cur, s1_bk, op_dst}), .q({wb_rf, wb_t, wb_bk, wb_rd}));

    logic [7:0]        infl;
    always_ff @(posedge clk) begin
        if (rst) infl <= '0;
        else     infl <= infl + 8'(issue) - 8'(wb_v && !wb_rf);
    end
    assign idle = !cur_v && !s1_v && !rq_v && rq_cnt == 0 && infl == 0;
endmodule


// (X/Z, Y/Z) mod P by the binary extended Euclidean algorithm; Z = 0 gives inf and (0, 0).
// Inputs below 2 P. About 1000 clocks from start to the done pulse: each of the at most 508 halvings of
// u or v costs one clock and up to four for the subtraction before it.
module msm_div (
    input  logic         clk,
    input  logic         rst,
    input  logic         start,
    input  logic [253:0] xi, yi, zi,
    output logic         done,
    output logic         inf,
    output logic [253:0] xo, yo
);
    localparam logic [254:0] P =
        255'h30644e72e131a029b85045b68181585d97816a916871ca8d3c208c16d87cfd47;
    typedef enum logic [2:0] {IDLE, CANON, TEST, SWAP, SUB, FIX} state_t;
    state_t       st;
    logic [253:0] u, v;                        // v is always odd
    logic [253:0] ru, rv, qu, qv;              // ru * Z = X * u, rv * Z = X * v, same for q and Y
    logic         ge, first;
    logic [254:0] rd, qd, u_p, ru_p, qu_p;     // differences, bit 254 = borrow
    assign u_p  = {1'b0, u}  - P;
    assign ru_p = {1'b0, ru} - P;
    assign qu_p = {1'b0, qu} - P;

    function automatic logic [253:0] half(input logic [253:0] a);
        logic [254:0] t;
        t = {1'b0, a} + (a[0] ? P : 255'd0);
        return t[254:1];
    endfunction

    always_ff @(posedge clk) begin
        done <= 1'b0;
        case (st)
            IDLE: if (start) begin
                {u, ru, qu} <= {zi, xi, yi};
                st          <= CANON;
            end
            CANON: begin
                if (!u_p[254])  u  <= u_p[253:0];
                if (!ru_p[254]) ru <= ru_p[253:0];
                if (!qu_p[254]) qu <= qu_p[253:0];
                v     <= P[253:0];
                rv    <= '0;
                qv    <= '0;
                first <= 1'b1;
                st    <= TEST;
            end
            TEST: begin
                first <= 1'b0;
                ge    <= u >= v;
                if (u == 0) begin              // v = gcd = 1, or Z was 0 to begin with
                    done <= 1'b1;
                    inf  <= first;
                    xo   <= rv;
                    yo   <= qv;
                    st   <= IDLE;
                end else if (!u[0]) begin
                    u  <= u >> 1;
                    ru <= half(ru);
                    qu <= half(qu);
                end else
                    st <= SWAP;
            end
            SWAP: begin
                if (!ge) begin
                    {u, v}   <= {v, u};
                    {ru, rv} <= {rv, ru};
                    {qu, qv} <= {qv, qu};
                end
                st <= SUB;
            end
            SUB: begin
                u  <= u - v;
                rd <= {1'b0, ru} - {1'b0, rv};
                qd <= {1'b0, qu} - {1'b0, qv};
                st <= FIX;
            end
            FIX: begin
                ru <= rd[253:0] + (rd[254] ? P[253:0] : 254'd0);
                qu <= qd[253:0] + (qd[254] ? P[253:0] : 254'd0);
                st <= TEST;
            end
            default: st <= IDLE;
        endcase
        if (rst) begin
            st   <= IDLE;
            done <= 1'b0;
        end
    end
endmodule


module msm_bn254 #(
    parameter int C        = 11,               // digit width, 2^(C-1) buckets per window
    parameter int LANES    = 4,                // point adders
    parameter int SEG_LOG  = 4,                // log2 of the segments per window in the reduction
    parameter int SCALAR_W = 256               // scalar bits used
) (
    input  logic         clk,
    input  logic         rst,
    input  logic         in_valid,
    output logic         in_ready,
    input  logic [127:0] in_data,
    input  logic         in_last,
    output logic         res_valid,
    input  logic         res_ready,
    output logic [127:0] res_data,
    output logic         res_last,
    output logic         res_inf,
    output logic         res_err
);
    localparam int W    = (SCALAR_W + 2 + C - 1) / C;     // windows; the recoded scalar needs SCALAR_W + 2 bits
    localparam int WL   = (W + LANES - 1) / LANES;        // windows per lane
    localparam int DW   = W * C;
    localparam int BD   = WL << (C-1);                    // buckets per lane
    localparam int AW   = $clog2(BD);
    localparam int S    = 1 << SEG_LOG;
    localparam int GLOG = C - 1 - SEG_LOG;                // log2 of the buckets per segment
    localparam int TOPB = SCALAR_W - (W - 1) * C;         // scalar bits in the top window, digit <= 2^TOPB
    localparam bit SPR  = TOPB <= GLOG;                   // they fit into a segment: keep a copy in each
    localparam int NT   = WL * S;                         // running sums per lane
    localparam int RD   = 2 * NT;                         // register file: {window, T or A, segment}
    localparam int RAW  = $clog2(RD);
    localparam int PIPE = 101;                            // distance of dependent operations
    localparam int RND  = (RD > PIPE) ? RD : PIPE;        // clocks per bucket round
    localparam int STP  = WL + PIPE;                      // clocks per step of the window phase
    localparam int CW   = $clog2(RND + STP);
    localparam int WW   = (WL > 1) ? $clog2(WL) : 1;
    localparam int LW   = (LANES > 1) ? $clog2(LANES) : 1;
    localparam int DBW  = $clog2(C + 1);
    localparam logic [LW-1:0] HL0 = LW'((W - 1) % LANES); // lane and position of the top window
    localparam logic [WW-1:0] HW0 = WW'((W - 1) / LANES);
    localparam logic [255:0] P =
        256'h30644e72e131a029b85045b68181585d97816a916871ca8d3c208c16d87cfd47;
    localparam logic [DW-1:0] OFFS = {W{1'b1, {(C-1){1'b0}}}};

    typedef enum logic [3:0] {
        SWEEP, ACC, CLRF, BUCK, LASTA, SUFT, SUMT, SUMA, DBLV, ADDV, CLRH, HADD, HDBL, READ, DIV, OUT
    } state_t;
    state_t st;

    // ---- input: 6 beats per term ----
    logic [639:0]      ib;
    logic [2:0]        beat;
    logic              last_in, err;
    logic              t_v, t_chk, t_bad, t_inf;
    logic [255:0]      t_x, t_y, t_k;
    logic              fin_beat, t_move;
    assign fin_beat = beat == 3'd5;
    assign in_ready = st == ACC && !last_in && !(fin_beat && t_v);

    // ---- terms on their way to the lanes ----
    logic [LANES-1:0]  nx_v, pt_ready, lane_idle;
    logic [253:0]      nx_x, nx_y;
    logic [DW-1:0]     nx_dig;
    assign t_move = t_v && t_chk && (nx_v & ~pt_ready) == '0;
    logic job_done;
    always_ff @(posedge clk) begin
        if (in_valid && in_ready) begin
            ib   <= {in_data, ib[639:128]};
            beat <= (fin_beat || in_last) ? 3'd0 : beat + 1'b1;
            if (in_last) last_in <= 1'b1;
            if (in_last && !fin_beat) err <= 1'b1;
        end
        // check, then recode: digit = field - 2^(C-1) after adding 2^(C-1) in every field
        t_chk <= t_v && !t_move;
        t_bad <= t_x >= P || t_y >= P;
        t_inf <= t_x == 0 && t_y == 0;
        if (t_move) begin
            t_v <= 1'b0;
            if (t_bad) err <= 1'b1;
        end
        if (in_valid && in_ready && fin_beat) begin
            t_v <= 1'b1;
            {t_k, t_y, t_x} <= {in_data, ib};
        end
        nx_v <= nx_v & ~pt_ready;
        if (t_move) begin
            nx_v   <= {LANES{!t_bad && !t_inf}};
            nx_x   <= t_x[253:0];
            nx_y   <= t_y[253:0];
            nx_dig <= DW'(t_k[SCALAR_W-1:0]) + OFFS;
        end
        if (job_done) begin
            last_in <= 1'b0;
            err     <= 1'b0;
        end
        if (rst) begin
            beat    <= '0;
            last_in <= 1'b0;
            err     <= 1'b0;
            t_v     <= 1'b0;
            t_chk   <= 1'b0;
            nx_v    <= '0;
        end
    end
    logic drained;
    always_ff @(posedge clk) drained <= !rst && st == ACC && last_in && !t_v && nx_v == '0 && (&lane_idle);

    // ---- sequencer of the reduction ----
    // BUCK   per segment s, buckets from the top: T_s += B, A_s += T_s (value before this round)
    // LASTA  A_s += T_s once more: A_s = sum of (j+1)*B[s][j], T_s = sum of B[s][j]
    // SUFT   T_s += T_(s+1) for s = S-2..1; SUMT T_(S-1) += T_s: V = sum of s*T_s
    // SUMA   A_0 += A_s; DBLV V = 2*V, GLOG times; ADDV A_0 += V is the sum of the window
    //        except for a spread top window, whose segments all have the weights 1, 2, ...
    // HADD   H += window sum, HDBL H = 2*H, C times, from the top window down; H is T_0 of lane 0
    logic [AW-1:0]      sw;                    // sweep counter
    logic [CW-1:0]      cyc;
    logic [WW-1:0]      wi;
    logic [SEG_LOG-1:0] si, sg;                // segment in a round, segment of a step
    logic               ph;
    logic [GLOG-1:0]    j;
    logic [DBW-1:0]     db;
    logic [LW-1:0]      hl;
    logic [WW-1:0]      hw;
    logic               act;                   // operations of this round or step not all issued
    logic               round_end, step_end, w_last;      // LASTA and the steps end with all sums written
    assign w_last    = wi == WW'(WL - 1);
    assign round_end = cyc == ((st == LASTA) ? CW'(RND + PIPE - 1) : CW'(RND - 1));
    assign step_end  = cyc == ((st == HADD || st == HDBL) ? CW'(PIPE - 1) : CW'(STP - 1));

    logic               o_red, o_usebk, o_useext, o_clrbk, o_clrrf;
    logic [LANES-1:0]   o_v;
    logic [RAW-1:0]     o_a, o_b, o_dst;
    logic [AW-1:0]      o_bk;
    logic [LW-1:0]      o_sel;
    localparam logic T = 1'b0;
    localparam logic A = 1'b1;
    localparam logic [SEG_LOG-1:0] STOP = '1;

    logic               d_start, d_done, d_inf;
    logic [253:0]       d_x, d_y;
    logic [1:0]         ob;

    always_ff @(posedge clk) begin
        o_v      <= '0;
        o_red    <= st != ACC && st != SWEEP;
        o_usebk  <= 1'b0;
        o_useext <= 1'b0;
        o_clrbk  <= 1'b0;
        o_clrrf  <= 1'b0;
        d_start  <= 1'b0;
        cyc      <= cyc + 1'b1;
        case (st)
            SWEEP: begin
                o_clrbk <= 1'b1;
                o_bk    <= sw;
                sw      <= sw + 1'b1;
                if (sw == AW'(BD - 1)) begin
                    sw <= '0;
                    st <= ACC;
                end
            end
            ACC: if (drained) st <= CLRF;
            CLRF: begin
                o_clrrf <= 1'b1;
                o_dst   <= RAW'(sw);
                sw      <= sw + 1'b1;
                cyc     <= '0;
                act     <= 1'b1;
                wi      <= '0;
                si      <= '0;
                ph      <= T;
                j       <= '1;
                if (sw == AW'(RD - 1)) begin
                    sw <= '0;
                    st <= BUCK;
                end
            end
            BUCK, LASTA: begin
                // T and A operation of a segment in turn
                o_v     <= {LANES{act && (st == BUCK || ph == A)}};
                o_a     <= RAW'({wi, ph, si});
                o_dst   <= RAW'({wi, ph, si});
                o_b     <= RAW'({wi, T, si});
                o_bk    <= AW'({wi, si, j});
                o_usebk <= ph == T;
                o_clrbk <= act && st == BUCK && ph == T;
                ph      <= !ph;
                if (ph == A) begin
                    si <= si + 1'b1;
                    if (si == STOP) begin
                        wi <= w_last ? '0 : wi + 1'b1;
                        if (w_last) act <= 1'b0;
                    end
                end
                if (round_end) begin
                    cyc <= '0;
                    act <= 1'b1;
                    wi  <= '0;
                    si  <= '0;
                    ph  <= T;
                    j   <= j - 1'b1;
                    if (st == LASTA) begin
                        sg <= STOP - 1'b1;
                        db <= '0;
                        st <= (SEG_LOG > 1) ? SUFT : SUMA;
                        if (SEG_LOG == 1) sg <= STOP;
                    end else if (j == 0)
                        st <= LASTA;
                end
            end
            SUFT, SUMT, SUMA, DBLV, ADDV: begin
                o_v <= {LANES{act}};
                if (SPR && st == ADDV && wi == HW0) o_v[HL0] <= 1'b0;
                case (st)
                    SUFT:    {o_dst, o_a, o_b} <= {RAW'({wi, T, sg}),   RAW'({wi, T, sg}),   RAW'({wi, T, sg + 1'b1})};
                    SUMT:    {o_dst, o_a, o_b} <= {RAW'({wi, T, STOP}), RAW'({wi, T, STOP}), RAW'({wi, T, sg})};
                    SUMA:    {o_dst, o_a, o_b} <= {RAW'({wi, A, {SEG_LOG{1'b0}}}), RAW'({wi, A, {SEG_LOG{1'b0}}}), RAW'({wi, A, sg})};
                    DBLV:    {o_dst, o_a, o_b} <= {3{RAW'({wi, T, STOP})}};
                    default: {o_dst, o_a, o_b} <= {RAW'({wi, A, {SEG_LOG{1'b0}}}), RAW'({wi, A, {SEG_LOG{1'b0}}}), RAW'({wi, T, STOP})};
                endcase
                wi <= w_last ? '0 : wi + 1'b1;
                if (w_last) act <= 1'b0;
                if (step_end) begin
                    cyc <= '0;
                    act <= 1'b1;
                    wi  <= '0;
                    sg  <= sg - 1'b1;
                    case (st)
                        SUFT: if (sg == SEG_LOG'(1)) begin
                            sg <= STOP - 1'b1;
                            st <= SUMT;
                        end
                        SUMT: if (sg == SEG_LOG'(1)) begin
                            sg <= STOP;
                            st <= SUMA;
                        end
                        SUMA: if (sg == SEG_LOG'(1)) st <= DBLV;
                        DBLV: begin
                            db <= db + 1'b1;
                            if (db == DBW'(GLOG - 1)) st <= ADDV;
                        end
                        default: st <= CLRH;
                    endcase
                end
            end
            CLRH: begin
                o_clrrf <= 1'b1;
                o_dst   <= '0;
                cyc     <= '0;
                hl      <= HL0;
                hw      <= HW0;
                st      <= HADD;
            end
            HADD, HDBL: begin
                o_v[0]   <= act;
                act      <= 1'b0;
                o_dst    <= '0;
                o_a      <= '0;
                o_b      <= (st == HADD) ? RAW'({hw, A, {SEG_LOG{1'b0}}}) : '0;
                o_useext <= st == HADD;
                if (step_end) begin
                    cyc <= '0;
                    act <= 1'b1;
                    if (st == HADD) begin
                        db <= '0;
                        st <= (hl == 0 && hw == 0) ? READ : HDBL;
                        hl <= (hl == 0) ? LW'(LANES - 1) : hl - 1'b1;
                        if (hl == 0) hw <= hw - 1'b1;
                    end else begin
                        db <= db + 1'b1;
                        if (db == DBW'(C - 1)) st <= HADD;
                    end
                end
            end
            READ: if (cyc == CW'(4)) begin     // H has reached the output register of the register file
                d_start <= 1'b1;
                st      <= DIV;
            end
            DIV: if (d_done) st <= OUT;
            OUT: if (res_ready && ob == 2'd3) st <= ACC;
            default: st <= SWEEP;
        endcase
        if (st == HADD && !step_end) o_sel <= hl;
        if (rst) begin
            st      <= SWEEP;
            sw      <= '0;
            o_v     <= '0;
            o_clrbk <= 1'b0;
            o_clrrf <= 1'b0;
            d_start <= 1'b0;
        end
    end
    assign job_done = st == OUT && res_ready && ob == 2'd3;

    // ---- lanes: lane l has the windows l, l + LANES, l + 2*LANES, ... ----
    logic [LANES-1:0][761:0] rfa, rfb;
    logic [761:0]            ext;
    assign ext = rfb[o_sel];
    genvar l, k;
    generate for (l = 0; l < LANES; l = l + 1) begin : g_lane
        logic [WL*C-1:0] dig;
        for (k = 0; k < WL; k = k + 1) begin : g_d
            if (k*LANES + l < W) begin : g_w
                assign dig[C*k +: C] = nx_dig[C*(k*LANES + l) +: C];
            end else begin : g_none            // digit 0
                assign dig[C*k +: C] = {1'b1, {(C-1){1'b0}}};
            end
        end
        msm_lane #(.C(C), .WL(WL), .RD(RD), .GLOG(GLOG), .EXT(l == 0),
                   .KTOP((SPR && l == (W-1) % LANES) ? (W-1) / LANES : WL)) u (
            .clk(clk), .rst(rst),
            .pt_valid(nx_v[l]), .pt_ready(pt_ready[l]), .pt_x(nx_x), .pt_y(nx_y), .pt_dig(dig),
            .idle(lane_idle[l]),
            .op_v(o_v[l]), .op_red(o_red), .op_usebk(o_usebk), .op_useext(o_useext),
            .op_clrbk(o_clrbk), .op_clrrf(o_clrrf),
            .op_a(o_a), .op_b(o_b), .op_dst(o_dst), .op_bk(o_bk),
            .ext_in(ext), .rfa_q(rfa[l]), .rfb_q(rfb[l]));
    end endgenerate

    // ---- affine result ----
    msm_div u_div (
        .clk(clk), .rst(rst), .start(d_start),
        .xi(rfa[0][761:508]), .yi(rfa[0][507:254]), .zi(rfa[0][253:0]),
        .done(d_done), .inf(d_inf), .xo(d_x), .yo(d_y));
    always_ff @(posedge clk) begin
        if (rst)                        ob <= '0;
        else if (res_valid && res_ready) ob <= ob + 1'b1;
    end
    assign res_valid = st == OUT;
    assign res_last  = ob == 2'd3;
    assign res_inf   = d_inf;
    assign res_err   = err;
    logic [511:0] res_all;
    assign res_all  = {2'b00, d_y, 2'b00, d_x};
    assign res_data = res_all[128*ob +: 128];
endmodule
