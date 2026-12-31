// volume_render: ray caster for volume data with trilinear sampling, gradient shading and front-to-back compositing.
//
// The volume holds N x N x N samples of 8 bits. For every pixel (x, y) of the image one ray is followed:
//     start  p = O + x * OU + y * OV        step  d = D + x * DU + y * DV        sample k at p + k * d,  k = 0 .. steps - 1
//   With DU = DV = 0 the view is parallel, otherwise it is a perspective (the step length then varies over the image, as the
//   samples of all rays with the same k lie in one plane). Vectors are in voxels, three signed 32-bit numbers with 20 fraction
//   bits; sums wrap, so a ray has to start within +-2048. Only samples with 0 <= p < N - 1 in all three axes count. Their range
//   of k is computed exactly before the ray starts, so the empty space in front of and behind the volume costs no time.
// One sample
//   value     trilinear interpolation of the 8 voxels around p, 10 bits of the position's fraction, result 8.8
//   gradient  the derivative of the same interpolant, S8.7 per axis
//   colour    transfer function: 256 entries {opacity 16, blue 8, green 8, red 8}, interpolated between entry i and i + 1
//   light     lum = ka + kd * |g . L| / |g|,  high = ks * (|g . H| / |g|) ^ (2 ^ se);  colour' = min(1, colour * lum + high)
//             ka, kd, ks in 1/128; L, H signed with 14 fraction bits (unit vectors expected, the cosines are limited to 1).
//             Both sides of a surface are lit. Without a gradient the first cosine is 1 and the second 0.
//   blending  w = opacity * T;  C = C + w * colour';  T = T - w,  from C = 0 and T = 1. The ray ends after its last sample, or
//             earlier after the first sample that leaves T <= limit (in 1/65536; 0 switches this off).
//   The pixel is {alpha = 1 - T (at most 255), blue, green, red}, 8 bits each, colours multiplied by alpha. A ray that misses gives 0.
//   All intermediate results are truncated or rounded as written in vr_engine; the image does not depend on the timing.
//
// Host port: wr_valid/wr_ready, wr_sel, wr_addr, wr_data. wr_ready is low while a frame is rendered.
//   wr_sel 0  register wr_addr[4:0], wr_data[31:0]:
//             0-2 O, 3-5 OU, 6-8 OV, 9-11 D, 12-14 DU, 15-17 DV (x, y, z each)
//             18, 19, 20  {H, L} of x, y, z, 16 bits each            21  {se[2:0], ks[7:0], kd[7:0], ka[7:0]}, se 0 to 5
//             22  limit[15:0]          23  {steps[9:0], height - 1 [7:0], width - 1 [7:0]}, steps 1 or more; others: no effect
//   wr_sel 1  transfer function entry wr_addr[7:0], wr_data[39:0]
//   wr_sel 2  eight voxels at once: wr_addr = {z, y, x} / 2 (coordinates without their lowest bit), byte 4 * z[0] + 2 * y[0] + x[0]
//   wr_sel 3  no effect
//   start     taken when busy = 0; a write in the same clock comes first. busy is high from the next clock until the image is
//             complete, done is high in the first clock after it.
//   rd_valid, rd_addr = {y, x}  reads the last complete image at any time, also while the next one is rendered; rd_data comes
//             with rd_dvalid 3 clocks later. A read in the clock of done already sees the new image.
// Rate: ENG samples per clock while every engine has at least 48 rays; at most one ray per clock.
// Reset (rst): synchronous, active high, one clock is enough. It ends a frame without done and drops reads. The volume, the
//   transfer function and the registers are kept; there is no valid image until the next done.
//
// Parameters: LN (N = 2^LN, 4 to 8, default 7: 128^3), ENG (engines, an even number from 2 on, default 24).
// Memories: one copy of the volume for every two engines, in 8 banks by the lowest bits of x, y and z, so that the 8 voxels around
//   any point are read together. The first engine's read port is also the write port; the host only writes when nothing is read.

// ------------------------------------------------------------------------- delay of N clocks, not reset
module vr_dly #(parameter int W = 1, N = 1) (
    input  logic         clk,
    input  logic [W-1:0] d,
    output logic [W-1:0] q
);
    logic [N-1:0][W-1:0] r;
    if (N == 1) begin : g1
        always_ff @(posedge clk) r <= d;
    end else begin : gn
        always_ff @(posedge clk) r <= {r[N-2:0], d};
    end
    assign q = r[N-1];
endmodule


// ------------------------------------------------------------------------- a + (b - a) * f, 3 clocks; R fraction bits rounded off
module vr_lerp #(parameter int W = 9, F = 10, R = 0, OW = 19) (
    input  logic                 clk,
    input  logic signed [W-1:0]  a, b,
    input  logic [F-1:0]         f,
    output logic signed [OW-1:0] y
);
    localparam int PW = W + F + 2;
    logic signed [W:0]    d1;
    logic signed [F:0]    f1;
    logic signed [W-1:0]  a1, a2;
    logic signed [PW-1:0] p2, s;
    localparam logic signed [PW-1:0] HALF = (R == 0) ? '0 : PW'(1) <<< (R > 0 ? R - 1 : 0);
    assign s = (PW'(a2) <<< F) + p2 + HALF;
    always_ff @(posedge clk) begin
        d1 <= (W+1)'(b) - (W+1)'(a);
        f1 <= $signed({1'b0, f});
        a1 <= a;
        p2 <= d1 * f1;
        a2 <= a1;
        y  <= OW'(s >>> R);
    end
endmodule


// ------------------------------------------------------------------------- queue, first word shown at the output; never overfilled by its users
module vr_fifo #(parameter int W = 8, LD = 6) (
    input  logic         clk, rst,
    input  logic         push,
    input  logic [W-1:0] d,
    input  logic         pop,                       // only with valid
    output logic         valid,
    output logic [W-1:0] q
);
    logic [W-1:0] mem [2**LD];
    logic [LD:0]  wp, rp, rn;
    assign rn = rp + (LD+1)'(pop);
    always_ff @(posedge clk) begin
        if (push) mem[wp[LD-1:0]] <= d;
        q <= mem[rn[LD-1:0]];
    end
    always_ff @(posedge clk) begin
        wp    <= wp + (LD+1)'(push);
        rp    <= rn;
        valid <= wp != rn;                          // a word can be shown in the second clock after its push
        if (rst) begin
            wp    <= '0;
            rp    <= '0;
            valid <= 1'b0;
        end
    end
endmodule


// ------------------------------------------------------------------------- one copy of the volume: 8 banks, 2 reads per clock
module vr_volume #(parameter int LN = 7) (
    input  logic                       clk,
    input  logic                       we,
    input  logic [3*LN-4:0]            waddr,
    input  logic [63:0]                wdata,
    input  logic [7:0][3*LN-4:0]       ra, rb,      // address for each bank
    output logic [7:0][7:0]            qa, qb       // 2 clocks later
);
    for (genvar b = 0; b < 8; b++) begin : g_bank
        logic [7:0]      mem [2**(3*LN-3)];
        logic [3*LN-4:0] aa;
        logic [7:0]      a1, b1;
        assign aa = we ? waddr : ra[b];
        always_ff @(posedge clk) begin
            if (we) mem[aa] <= wdata[8*b +: 8];
            a1 <= mem[aa];
        end
        always_ff @(posedge clk) b1 <= mem[rb[b]];
        always_ff @(posedge clk) begin
            qa[b] <= a1;
            qb[b] <= b1;
        end
    end
endmodule


// ------------------------------------------------------------------------- 1 / sqrt(m), m = 0.25 .. 1 in 32 bits; result 2.16, 3 clocks
module vr_rsqrt (
    input  logic        clk,
    input  logic [31:0] m,                          // m[31:30] != 0
    output logic [17:0] r
);
    // entry i: 2^20 / sqrt(i) and the way down to entry i + 1
    logic [27:0] rom [256];
    function automatic logic [17:0] point(input int i);
        logic [47:0] v;
        logic [23:0] g;
        v = (48'd1 << 42) / 48'(i);
        g = '0;
        for (int k = 19; k >= 0; k--)
            if (48'(g | (24'd1 << k)) * 48'(g | (24'd1 << k)) <= v) g = g | (24'd1 << k);
        return 18'((g + 24'd1) >> 1);
    endfunction
    initial begin
        for (int i = 0; i < 256; i++)
            rom[i] = (i < 64) ? 28'd0 : {point(i), 10'(point(i) - point(i + 1))};
    end
    logic [27:0]        q1;
    logic [9:0]         f1;
    logic signed [21:0] p2;
    logic [17:0]        b2;
    always_ff @(posedge clk) begin
        q1 <= rom[m[31:24]];
        f1 <= m[23:14];
        p2 <= $signed({1'b0, q1[9:0]}) * $signed({1'b0, f1});
        b2 <= q1[27:10];
        r  <= b2 - 18'(p2[19:10]);
    end
endmodule


// ------------------------------------------------------------------------- range of steps inside the volume and first sample, 17 clocks
module vr_setup #(parameter int LN = 7) (
    input  logic             clk, rst,
    input  logic             in_valid,
    input  logic [2:0][31:0] p, d,
    input  logic [15:0]      id,
    input  logic [9:0]       steps,
    output logic             out_valid,
    output logic [2:0][LN+19:0] out_p, out_d,       // the first sample inside; the bits above are 0 there
    output logic [9:0]       out_n,                 // number of samples, 0: the ray misses
    output logic [15:0]      out_id
);
    localparam int                 QB  = 10;        // quotient bits
    localparam int                 PB  = LN + 20;   // bits of a position inside the volume; steps are used modulo 2^PB
    localparam logic signed [33:0] TOP = 34'((2**LN - 1) * 2**20);

    // Each axis: with the axis mirrored for negative steps the ray enters after ceil(-p / |d|) steps and is outside again after
    // ceil((TOP - p) / |d|). ceil(n / d) = floor((n - 1) / d) + 1. From n - 1 = 1024 d on, and for d = 0, all quotient bits are 1:
    // the bound is then 1024, behind every step.
    typedef struct packed {
        logic          zero;
        logic [31:0]   dv;                          // divisor
        logic [31:0]   rem;                         // remainder; n - 1 is at most 2^31 + TOP
        logic [QB-1:0] quo;
    } step_t;
    logic [5:0][QB:0] bound;                        // axis 0..2: first step inside; 3..5: first step behind
    for (genvar i = 0; i < 6; i++) begin : g_div
        localparam int A = i % 3;
        logic signed [33:0]  pm, n;
        logic [31:0]         m1, d1;
        logic                z1;                    // n <= 0: the bound is 0
        logic signed [33:0]  pr;
        logic [31:0]         dr;
        assign pm = d[A][31] ? TOP - 34'sd1 - 34'($signed(p[A])) : 34'($signed(p[A]));
        assign n  = (i < 3) ? -pr : TOP - pr;
        always_ff @(posedge clk) begin
            pr <= pm;
            dr <= d[A][31] ? -d[A] : d[A];
            m1 <= 32'(n - 34'sd1);
            z1 <= n <= 34'sd0;
            d1 <= dr;
        end
        for (genvar k = 0; k <= QB; k++) begin : g_step
            step_t q;                               // state behind k steps
            if (k == 0) begin : g_in
                assign q = {z1, d1, m1, QB'(0)};
            end else begin : g_div
                logic [41:0] sub;
                logic        ge;
                assign sub = 42'(g_step[k-1].q.dv) << (QB - k);
                assign ge  = 42'(g_step[k-1].q.rem) >= sub;
                always_ff @(posedge clk)
                    q <= {g_step[k-1].q.zero, g_step[k-1].q.dv,
                          ge ? g_step[k-1].q.rem - sub[31:0] : g_step[k-1].q.rem, g_step[k-1].q.quo[QB-2:0], ge};
            end
        end
        step_t e;
        assign e = g_step[QB].q;
        always_ff @(posedge clk)
            bound[i] <= e.zero ? '0 : (QB+1)'(e.quo) + (QB+1)'(1);
    end

    // 13: bounds, 14: range, 15 and 16: product, 17: sum
    logic [2:0][PB-1:0]  p13, d13, p14, d14, p15, d15, p16, d16;
    logic [15:0]         id13;
    logic [QB:0]         lo, hi, lo_n, hi_n;
    logic [9:0]          n15, n16;
    logic [16:0]         v;
    vr_dly #(.W(6*PB), .N(13)) u_pd (.clk(clk), .d({p[2][PB-1:0], p[1][PB-1:0], p[0][PB-1:0], d[2][PB-1:0], d[1][PB-1:0], d[0][PB-1:0]}),
        .q({p13, d13}));
    vr_dly #(.W(16),  .N(17)) u_id (.clk(clk), .d(id), .q(out_id));
    always_comb begin
        lo_n = '0;
        hi_n = {1'b0, steps};
        for (int a = 0; a < 6; a++) begin
            if (a < 3 && bound[a] > lo_n)  lo_n = bound[a];
            if (a >= 3 && bound[a] < hi_n) hi_n = bound[a];
        end
    end
    logic signed [10:0]      k15;                   // a first step of 1024 only occurs with a ray that misses
    for (genvar a = 0; a < 3; a++) begin : g_mul
        logic signed [27:0]    ml;                  // step count times lower 16 and upper bits of the step
        logic signed [PB-5:0]  mh;
        always_ff @(posedge clk) begin
            ml       <= k15 * $signed({1'b0, d15[a][15:0]});
            mh       <= k15 * $signed({1'b0, d15[a][PB-1:16]});
            out_p[a] <= p16[a] + PB'(ml) + {mh[PB-17:0], 16'd0};
        end
    end
    always_ff @(posedge clk) begin
        lo <= lo_n;
        hi <= hi_n;
        {p14, d14} <= {p13, d13};
        k15 <= $signed({1'b0, lo[9:0]});
        n15 <= (hi > lo) ? 10'(hi - lo) : 10'd0;
        {p15, d15} <= {p14, d14};
        {p16, d16} <= {p15, d15};
        n16   <= n15;
        out_n <= n16;
        out_d <= d16;
        v     <= {v[15:0], in_valid};
        if (rst) v <= '0;
    end
    assign out_valid = v[16];
endmodule


// ------------------------------------------------------------------------- ray engine: 48 rays in turn, one sample per clock
module vr_engine #(parameter int LN = 7) (
    input  logic                 clk, rst,
    // settings, constant during a frame
    input  logic [2:0][15:0]     light, half,
    input  logic [7:0]           ka, kd, ks,
    input  logic [2:0]           se,
    input  logic [15:0]          limit,
    input  logic                 tf_we,
    input  logic [7:0]           tf_addr,
    input  logic [39:0]          tf_data,
    // rays; the sender keeps at most 64 rays and pixels here
    input  logic                 ray_push,
    input  logic [2:0][LN+19:0]  ray_p, ray_d,
    input  logic [9:0]           ray_n,
    input  logic [15:0]          ray_id,
    // volume
    output logic [7:0][3*LN-4:0] va,
    input  logic [7:0][7:0]      vq,
    // pixels
    output logic                 px_valid,
    input  logic                 px_pop,
    output logic [15:0]          px_id,
    output logic [31:0]          px
);
    localparam int PB = LN + 20;                    // position bits
    localparam int T = 48;                          // more than the clocks from the choice of a ray to the end of its sample (37)

    // ---- a turn: the ray in the slot goes on, or an empty slot takes a new one
    logic [5:0]        slot, slot1, slot2, slot3;
    logic [T-1:0]      live;
    logic              run1, new_v, load1, kill;
    logic [5:0]        kill_slot;
    logic [2:0][PB-1:0] new_p, new_d, mp, md, p2, d2, p3;
    logic [9:0]        new_n, mn, n2, n3;
    logic [15:0]       new_id;
    logic              v2, first2, wr3;
    vr_fifo #(.W(6*PB+26), .LD(6)) u_rays (.clk(clk), .rst(rst), .push(ray_push), .d({ray_p, ray_d, ray_n, ray_id}),
        .pop(load1), .valid(new_v), .q({new_p, new_d, new_n, new_id}));
    logic [3*PB+9:0] st_mem [64];                      // next sample and samples left
    logic [3*PB-1:0] sd_mem [64];                      // step
    always_ff @(posedge clk) begin
        if (wr3) st_mem[slot3] <= {p3, n3};
        {mp, mn} <= st_mem[slot];
    end
    always_ff @(posedge clk) begin
        if (load1) sd_mem[slot1] <= new_d;
        md <= sd_mem[slot];
    end
    assign run1  = live[slot1];
    assign load1 = !run1 && new_v && !rst;
    for (genvar a = 0; a < 3; a++) begin : g_step
        always_ff @(posedge clk) p3[a] <= p2[a] + d2[a];
    end
    always_ff @(posedge clk) begin
        slot   <= (slot == 6'(T - 1)) ? 6'd0 : slot + 6'd1;
        slot1  <= slot;
        slot2  <= slot1;
        slot3  <= slot2;
        p2     <= run1 ? mp : new_p;
        d2     <= run1 ? md : new_d;
        n2     <= run1 ? mn : new_n;
        v2     <= run1 || new_v;
        first2 <= !run1;
        n3     <= n2 - 10'd1;
        wr3    <= v2;
        if (kill) live[kill_slot] <= 1'b0;
        if (v2)   live[slot2]     <= n2 > 10'd1;
        if (rst) begin
            slot <= '0;
            v2   <= 1'b0;
            live <= '0;
        end
    end

    // ---- valid, first, last and slot travel with the sample; the numbers are clocks after the corners are known (c0)
    localparam int L = 35;                          // stages behind the choice (v2 is stage 0, c0 is stage 4)
    logic [L:0]      sv, sf, sl;
    logic [L:0][5:0] ss;
    logic [L-1:0]      sv_r, sf_r, sl_r;
    logic [L-1:0][5:0] ss_r;
    assign sv = {sv_r, v2};
    assign sf = {sf_r, first2};
    assign sl = {sl_r, n2 <= 10'd1};
    assign ss = {ss_r, slot2};
    always_ff @(posedge clk) begin
        sv_r <= sv[L-1:0];
        sf_r <= sf[L-1:0];
        sl_r <= sl[L-1:0];
        ss_r <= ss[L-1:0];
        if (rst) sv_r <= '0;
    end
    logic none2, none_a;                            // a ray that misses passes as one sample without opacity
    assign none2 = n2 == 10'd0;

    // ---- voxels
    logic [2:0]       odd1, odd3;
    logic [2:0][9:0]  fr1, f;
    logic [7:0][7:0]  c;                            // corner {z, y, x}
    for (genvar b = 0; b < 8; b++) begin : g_adr
        logic [2:0][LN-2:0] h;
        for (genvar a = 0; a < 3; a++) begin : g_ax // the even bank holds the neighbour of an odd coordinate
            assign h[a] = p2[a][21 +: LN-1] + (LN-1)'(((b >> a) & 1) == 0 && p2[a][20]);
        end
        always_ff @(posedge clk) begin
            va[b] <= h;
            c[b]  <= vq[3'(b) ^ odd3];
        end
    end
    for (genvar a = 0; a < 3; a++) begin : g_fr
        always_ff @(posedge clk) begin
            odd1[a] <= p2[a][20];
            fr1[a]  <= p2[a][19:10];
        end
    end
    vr_dly #(.W(3),  .N(2)) u_odd (.clk(clk), .d(odd1), .q(odd3));
    vr_dly #(.W(30), .N(3)) u_fr  (.clk(clk), .d(fr1),  .q(f));

    // ---- value and gradient: y, z, x in turn
    logic [9:0]         fz3, fx6, fx4, fz1;
    logic [1:0][1:0][18:0] yv;                      // [z][x], S8.10 like all of these but yd
    logic [1:0][18:0]      zv, zd, yz;
    logic [1:0][1:0][9:0]  yd;                      // S9
    logic signed [18:0] gx7, gy7, gz7;
    logic signed [16:0] val9;                       // 8.8
    logic [2:0][15:0]   g8;                         // S8.7
    vr_dly #(.W(10), .N(3)) u_fz3 (.clk(clk), .d(f[2]), .q(fz3));
    vr_dly #(.W(10), .N(4)) u_fx4 (.clk(clk), .d(f[0]), .q(fx4));
    vr_dly #(.W(10), .N(2)) u_fx6 (.clk(clk), .d(fx4),  .q(fx6));
    vr_dly #(.W(10), .N(1)) u_fz1 (.clk(clk), .d(f[2]), .q(fz1));
    for (genvar x = 0; x < 2; x++) begin : g_x
        for (genvar z = 0; z < 2; z++) begin : g_z
            vr_lerp #(.W(9), .F(10), .R(0), .OW(19)) u_y (.clk(clk), .a($signed({1'b0, c[4*z+x]})), .b($signed({1'b0, c[4*z+2+x]})),
                .f(f[1]), .y(yv[z][x]));
            always_ff @(posedge clk) yd[z][x] <= $signed({2'b00, c[4*z+2+x]}) - $signed({2'b00, c[4*z+x]});
        end
        vr_lerp #(.W(19), .F(10), .R(10), .OW(19)) u_z  (.clk(clk), .a(yv[0][x]), .b(yv[1][x]), .f(fz3), .y(zv[x]));
        vr_lerp #(.W(10), .F(10), .R(0),  .OW(19)) u_yz (.clk(clk), .a(yd[0][x]), .b(yd[1][x]), .f(fz1), .y(yz[x]));
        always_ff @(posedge clk) zd[x] <= yv[1][x] - yv[0][x];
    end
    vr_lerp #(.W(19), .F(10), .R(12), .OW(17)) u_val (.clk(clk), .a(zv[0]), .b(zv[1]), .f(fx6), .y(val9));
    vr_lerp #(.W(19), .F(10), .R(10), .OW(19)) u_gy  (.clk(clk), .a(yz[0]), .b(yz[1]), .f(fx4), .y(gy7));
    vr_lerp #(.W(19), .F(10), .R(10), .OW(19)) u_gz  (.clk(clk), .a(zd[0]), .b(zd[1]), .f(fx4), .y(gz7));
    always_ff @(posedge clk) begin
        gx7   <= zv[1] - zv[0];
        g8[0] <= 16'((gx7 + 19'sd4) >>> 3);
        g8[1] <= 16'((gy7 + 19'sd4) >>> 3);
        g8[2] <= 16'((gz7 + 19'sd4) >>> 3);
    end

    // ---- cosines: |g . L| / |g| with |g|^2 brought to 0.25 .. 1 by an even shift
    logic [2:0][31:0]   gg9, gl9, gh9;              // products, signed
    logic [31:0]        mag10, mag11, m12;
    logic signed [33:0] dl10, dh10;
    logic [31:0]        dl11, dh11, dl12, dh12, nl13, nh13;
    logic [3:0]         sh_n, sh12;
    logic               flat12, flat16;
    logic [17:0]        rs16, nl16, nh16;
    logic signed [37:0] cl17, ch17;
    logic               flat17;
    logic [15:0]        cos_l, cos_h;               // 18
    logic [31:0]        m13;
    for (genvar a = 0; a < 3; a++) begin : g_dot
        always_ff @(posedge clk) begin
            gg9[a] <= $signed(g8[a]) * $signed(g8[a]);
            gl9[a] <= $signed(g8[a]) * $signed(light[a]);
            gh9[a] <= $signed(g8[a]) * $signed(half[a]);
        end
    end
    always_comb begin
        sh_n = 4'd15;
        for (int i = 0; i < 16; i++)
            if (mag11[2*i +: 2] != 2'b00) sh_n = 4'(15 - i);
    end
    always_ff @(posedge clk) begin
        mag10  <= gg9[0] + gg9[1] + gg9[2];
        dl10   <= 34'($signed(gl9[0])) + 34'($signed(gl9[1])) + 34'($signed(gl9[2]));
        dh10   <= 34'($signed(gh9[0])) + 34'($signed(gh9[1])) + 34'($signed(gh9[2]));
        mag11  <= mag10;
        dl11   <= 32'(dl10[33] ? -dl10 : dl10);
        dh11   <= 32'(dh10[33] ? -dh10 : dh10);
        m12    <= mag11;
        dl12   <= dl11;
        dh12   <= dh11;
        sh12   <= sh_n;
        flat12 <= mag11 == 32'd0;
        m13    <= m12 << {sh12, 1'b0};
        nl13   <= dl12 << sh12;                     // |g . L| <= |g| |L| keeps this below 2^32
        nh13   <= dh12 << sh12;
        cl17   <= $signed({1'b0, nl16}) * $signed({1'b0, rs16});
        ch17   <= $signed({1'b0, nh16}) * $signed({1'b0, rs16});
        flat17 <= flat16;
        cos_l  <= (flat17 || cl17[37:32] != 6'd0) ? 16'hffff : cl17[31:16];
        cos_h  <= (ch17[37:32] != 6'd0) ? 16'hffff : ch17[31:16];     // 0 without a gradient, as |g . H| is 0
    end
    vr_rsqrt u_rs (.clk(clk), .m(m13), .r(rs16));
    vr_dly #(.W(1),  .N(4)) u_fl (.clk(clk), .d(flat12), .q(flat16));
    vr_dly #(.W(36), .N(3)) u_nl (.clk(clk), .d({nl13[31:14], nh13[31:14]}), .q({nl16, nh16}));

    // ---- highlight: up to 5 squarings; then both light terms
    logic [5:0][15:0]   pw;                         // 18 .. 23
    logic [4:0][15:0]   pw_r;
    logic [15:0]        cos_l23;
    logic signed [25:0] kd24, ks24;
    logic [17:0]        lum25;
    logic [16:0]        hi25, hi26;
    assign pw = {pw_r, cos_h};
    for (genvar i = 0; i < 5; i++) begin : g_pow
        logic signed [33:0] sq;
        assign sq = $signed({1'b0, pw[i]}) * $signed({1'b0, pw[i]});
        always_ff @(posedge clk) pw_r[i] <= (3'(i) < se) ? sq[31:16] : pw[i];
    end
    vr_dly #(.W(16), .N(5)) u_cl (.clk(clk), .d(cos_l), .q(cos_l23));
    always_ff @(posedge clk) begin
        kd24  <= $signed({1'b0, cos_l23}) * $signed({1'b0, kd});
        ks24  <= $signed({1'b0, pw[5]}) * $signed({1'b0, ks});
        lum25 <= {1'b0, ka, 9'd0} + 18'(kd24[23:7]);
        hi25  <= ks24[23:7];
        hi26  <= hi25;
    end

    // ---- transfer function: even and odd entries apart, so that entry i and i + 1 are read together
    logic [39:0]        tf_even [128];
    logic [39:0]        tf_odd  [128];
    logic [6:0]         te10, to10;
    logic [7:0]         tf10, tf11, tf12;
    logic               sw10, sw11;
    logic [39:0]        qe11, qo11, ta12, tb12;
    logic [2:0][16:0]   rgb15;
    logic signed [16:0] al15;
    logic [2:0][15:0]   rgb25;
    logic [15:0]        al28;
    always_ff @(posedge clk) begin
        if (tf_we && !tf_addr[0]) tf_even[tf_addr[7:1]] <= tf_data;
        qe11 <= tf_even[te10];
    end
    always_ff @(posedge clk) begin
        if (tf_we && tf_addr[0]) tf_odd[tf_addr[7:1]] <= tf_data;
        qo11 <= tf_odd[to10];
    end
    always_ff @(posedge clk) begin
        te10 <= val9[15:9] + 7'(val9[8]);           // behind entry 255 the fraction is 0
        to10 <= val9[15:9];
        sw10 <= val9[8];
        tf10 <= val9[7:0];
        sw11 <= sw10;
        tf11 <= tf10;
        ta12 <= sw11 ? qo11 : qe11;
        tb12 <= sw11 ? qe11 : qo11;
        tf12 <= tf11;
    end
    for (genvar i = 0; i < 3; i++) begin : g_tf
        vr_lerp #(.W(9), .F(8), .R(0), .OW(17)) u_c (.clk(clk), .a($signed({1'b0, ta12[8*i +: 8]})), .b($signed({1'b0, tb12[8*i +: 8]})),
            .f(tf12), .y(rgb15[i]));
        vr_dly #(.W(16), .N(10)) u_d (.clk(clk), .d(rgb15[i][15:0]), .q(rgb25[i]));
    end
    vr_lerp #(.W(17), .F(8), .R(8), .OW(17)) u_a (.clk(clk), .a($signed({1'b0, ta12[39:24]})), .b($signed({1'b0, tb12[39:24]})),
        .f(tf12), .y(al15));
    vr_dly #(.W(1),  .N(19)) u_na (.clk(clk), .d(none2), .q(none_a));       // c0 is 4 clocks behind stage 0
    logic [15:0] al16;
    always_ff @(posedge clk) al16 <= none_a ? 16'd0 : al15[15:0];
    vr_dly #(.W(16), .N(12)) u_da (.clk(clk), .d(al16), .q(al28));

    // ---- shaded colour and blending
    logic [2:0][15:0]   col27, col28, col29, acc27, acc28, acc29, acc30, acc31;
    logic [16:0]        tr27, tr28, tr29, tr30, tr31, w29;
    logic signed [34:0] wp;
    logic [64:0]        ac_mem [64];                // {T, C} of each slot
    logic [15:0]        id_mem [64];
    logic [15:0]        id31;
    logic               full31;
    assign wp = $signed({1'b0, tr28}) * $signed({1'b0, al28});
    for (genvar i = 0; i < 3; i++) begin : g_col
        logic signed [35:0] cp26;
        logic [18:0]        cs;
        logic signed [34:0] cw30;
        assign cs = {1'b0, cp26[33:16]} + {2'b00, hi26};
        always_ff @(posedge clk) begin
            cp26     <= $signed({1'b0, rgb25[i]}) * $signed({1'b0, lum25});
            col27[i] <= (cs[18:16] != 3'd0) ? 16'hffff : cs[15:0];
            cw30     <= $signed({1'b0, w29}) * $signed({1'b0, col29[i]});
            acc31[i] <= acc30[i] + cw30[31:16];
        end
    end
    always_ff @(posedge clk) begin
        if (sv[L]) ac_mem[ss[L]] <= {tr31, acc31};
        {tr27, acc27} <= ac_mem[ss[L-5]];
    end
    always_ff @(posedge clk) begin
        if (load1) id_mem[slot1] <= new_id;
        id31 <= id_mem[ss[L-1]];
    end
    always_ff @(posedge clk) begin
        col28 <= col27;
        col29 <= col28;
        tr28  <= sf[L-4] ? 17'h10000 : tr27;
        acc28 <= sf[L-4] ? '0 : acc27;
        w29   <= wp[32:16];
        tr29  <= tr28;
        acc29 <= acc28;
        tr30  <= tr29 - w29;
        acc30 <= acc29;
        tr31  <= tr30;
    end

    // ---- end of a ray
    logic [16:0] op31;
    assign full31    = tr31 <= {1'b0, limit};
    assign kill      = sv[L] && full31;
    assign kill_slot = ss[L];
    assign op31      = 17'h10000 - tr31;
    vr_fifo #(.W(48), .LD(6)) u_px (.clk(clk), .rst(rst), .push(sv[L] && (sl[L] || full31)),
        .d({id31, op31[16] ? 8'hff : op31[15:8], acc31[2][15:8], acc31[1][15:8], acc31[0][15:8]}),
        .pop(px_pop), .valid(px_valid), .q({px_id, px}));
endmodule


// ------------------------------------------------------------------------- top
module volume_render #(parameter int LN = 7, ENG = 24) (
    input  logic                clk, rst,
    // host writes
    input  logic                wr_valid,
    output logic                wr_ready,
    input  logic [1:0]          wr_sel,
    input  logic [3*LN-4:0]     wr_addr,
    input  logic [63:0]         wr_data,
    // frame
    input  logic                start,
    output logic                busy, done,
    // image
    input  logic                rd_valid,
    input  logic [15:0]         rd_addr,
    output logic                rd_dvalid,
    output logic [31:0]         rd_data
);
    // ---- registers and tables
    logic [5:0][2:0][31:0] cam;                     // O, OU, OV, D, DU, DV
    logic [2:0][15:0]      light, half;
    logic [7:0]            ka, kd, ks, xmax, ymax;
    logic [2:0]            se;
    logic [15:0]           limit;
    logic [9:0]            steps;
    logic                  take;
    logic [1:0]            wv1, wv2;                // transfer function, volume
    logic [3*LN-4:0]       wa1, wa2;
    logic [63:0]           wd1, wd2;
    assign wr_ready = !busy;
    assign take     = wr_valid && wr_ready && !rst;
    for (genvar i = 0; i < 6; i++) begin : g_cam
        for (genvar a = 0; a < 3; a++) begin : g_ax
            always_ff @(posedge clk)
                if (take && wr_sel == 2'd0 && wr_addr[4:0] == 5'(3 * i + a)) cam[i][a] <= wr_data[31:0];
        end
    end
    for (genvar a = 0; a < 3; a++) begin : g_light
        always_ff @(posedge clk)
            if (take && wr_sel == 2'd0 && wr_addr[4:0] == 5'(18 + a)) {half[a], light[a]} <= wr_data[31:0];
    end
    always_ff @(posedge clk) begin
        if (take && wr_sel == 2'd0) begin
            case (wr_addr[4:0])
                5'd21:   {se, ks, kd, ka}    <= wr_data[26:0];
                5'd22:   limit               <= wr_data[15:0];
                5'd23:   {steps, ymax, xmax} <= wr_data[25:0];
                default: ;
            endcase
        end
        wv1 <= {take && wr_sel == 2'd2, take && wr_sel == 2'd1};
        wa1 <= wr_addr;
        wd1 <= wr_data;
        wv2 <= wv1;
        wa2 <= wa1;
        wd2 <= wd1;                                 // not reset: a write taken before a reset is carried out
    end

    // ---- rays, row by row; a new one whenever setup and queue have room for it
    logic             gen, issue, set_v, q_valid, q_pop, pix_v;
    logic [2:0][31:0] row_p, row_d, ray_p, ray_d;
    logic [2:0][LN+19:0] set_p, set_d, q_p, q_d;
    logic [7:0]       x, y;
    logic [6:0]       ahead;                        // rays in setup and queue
    logic [16:0]      open;                         // pixels under way
    logic [9:0]       set_n, q_n;
    logic [15:0]      set_id, q_id, pix_id;
    logic [31:0]      pix;
    logic             front;                        // image buffer the host reads
    logic             arm;                          // the clock after start: a register written together with start is loaded
    assign issue = gen && !ahead[6];
    for (genvar a = 0; a < 3; a++) begin : g_ray
        always_ff @(posedge clk) begin
            if (!busy || arm) begin
                row_p[a] <= cam[0][a];
                ray_p[a] <= cam[0][a];
                row_d[a] <= cam[3][a];
                ray_d[a] <= cam[3][a];
            end else if (issue) begin
                if (x == xmax) begin
                    row_p[a] <= row_p[a] + cam[2][a];
                    ray_p[a] <= row_p[a] + cam[2][a];
                    row_d[a] <= row_d[a] + cam[5][a];
                    ray_d[a] <= row_d[a] + cam[5][a];
                end else begin
                    ray_p[a] <= ray_p[a] + cam[1][a];
                    ray_d[a] <= ray_d[a] + cam[4][a];
                end
            end
        end
    end
    always_ff @(posedge clk) begin
        done  <= 1'b0;
        arm   <= start && !busy;
        ahead <= ahead + 7'(issue) - 7'(q_pop);
        open  <= open + 17'(issue) - 17'(pix_v);
        if (start && !busy) begin
            busy <= 1'b1;
            x    <= '0;
            y    <= '0;
        end
        if (arm) gen <= 1'b1;
        if (issue) begin
            x <= x + 8'd1;
            if (x == xmax) begin
                x <= '0;
                y <= y + 8'd1;
                if (y == ymax) gen <= 1'b0;
            end
        end
        if (pix_v && !gen && open == 17'd1) begin
            busy  <= 1'b0;
            done  <= 1'b1;
            front <= !front;
        end
        if (rst) begin
            busy  <= 1'b0;
            done  <= 1'b0;
            arm   <= 1'b0;
            gen   <= 1'b0;
            ahead <= '0;
            open  <= '0;
            front <= 1'b0;
        end
    end
    vr_setup #(.LN(LN)) u_setup (.clk(clk), .rst(rst), .in_valid(issue), .p(ray_p), .d(ray_d), .id({y, x}), .steps(steps),
        .out_valid(set_v), .out_p(set_p), .out_d(set_d), .out_n(set_n), .out_id(set_id));
    vr_fifo #(.W(6*LN+146), .LD(6)) u_queue (.clk(clk), .rst(rst), .push(set_v), .d({set_p, set_d, set_n, set_id}),
        .pop(q_pop), .valid(q_valid), .q({q_p, q_d, q_n, q_id}));

    // ---- each clock another engine may take a ray, if it has fewer than 64
    localparam int EW = $clog2(ENG);
    logic [EW-1:0]        turn;
    logic [ENG-1:0]       has_room, to_eng, px_valid, px_pop;
    logic [2:0][LN+19:0]  b_p, b_d;
    logic [9:0]           b_n;
    logic [15:0]          b_id;
    logic [ENG-1:0][47:0] px;
    logic [ENG:0]         ch_v;
    logic [ENG:0][47:0]   ch;                       // the chain; engine 0 is next to the image
    logic [ENG-1:0]       ch_vr;
    logic [ENG-1:0][47:0] ch_r;
    assign q_pop = q_valid && has_room[turn];
    always_ff @(posedge clk) begin
        turn <= (turn == EW'(ENG - 1)) ? '0 : turn + EW'(1);
        {b_p, b_d, b_n, b_id} <= {q_p, q_d, q_n, q_id};
        if (rst) turn <= '0;
    end

    // ---- engines, two to a copy of the volume; the pixels leave on a chain of registers
    logic [ENG-1:0][7:0][3*LN-4:0] va;
    logic [ENG-1:0][7:0][7:0]      vq;
    for (genvar e = 0; e < ENG; e++) begin : g_eng
        logic [6:0] held;                           // rays and pixels in the engine
        assign has_room[e] = !held[6];
        always_ff @(posedge clk) begin
            to_eng[e] <= q_pop && turn == EW'(e);
            held    <= held + 7'(q_pop && turn == EW'(e)) - 7'(px_pop[e]);
            if (rst) begin
                to_eng[e] <= 1'b0;
                held    <= '0;
            end
        end
        vr_engine #(.LN(LN)) u_eng (.clk(clk), .rst(rst), .light(light), .half(half), .ka(ka), .kd(kd), .ks(ks), .se(se), .limit(limit),
            .tf_we(wv2[0]), .tf_addr(wa2[7:0]), .tf_data(wd2[39:0]),
            .ray_push(to_eng[e]), .ray_p(b_p), .ray_d(b_d), .ray_n(b_n), .ray_id(b_id), .va(va[e]), .vq(vq[e]),
            .px_valid(px_valid[e]), .px_pop(px_pop[e]), .px_id(px[e][47:32]), .px(px[e][31:0]));
        assign px_pop[e] = px_valid[e] && !ch_v[e+1];
        always_ff @(posedge clk) begin
            ch_vr[e] <= ch_v[e+1] || px_valid[e];
            ch_r[e]  <= ch_v[e+1] ? ch[e+1] : px[e];
            if (rst) ch_vr[e] <= 1'b0;
        end
    end
    assign ch_v          = {1'b0, ch_vr};
    assign ch            = {48'd0, ch_r};
    assign pix_v         = ch_v[0];
    assign {pix_id, pix} = ch[0];
    for (genvar e = 0; e < ENG; e += 2) begin : g_vol
        vr_volume #(.LN(LN)) u_vol (.clk(clk), .we(wv2[1]), .waddr(wa2), .wdata(wd2), .ra(va[e]), .rb(va[e+1]), .qa(vq[e]), .qb(vq[e+1]));
    end

    // ---- two images: one is written, the other one read
    logic [31:0] image [2**17];
    logic [16:0] ra1;
    logic [31:0] rd2;
    logic [2:0]  rv;
    always_ff @(posedge clk) begin
        if (pix_v) image[{!front, pix_id}] <= pix;
        rd2 <= image[ra1];
    end
    always_ff @(posedge clk) begin
        ra1     <= {front, rd_addr};
        rd_data <= rd2;
        rv      <= {rv[1:0], rd_valid};
        if (rst) rv <= '0;
    end
    assign rd_dvalid = rv[2];
endmodule
