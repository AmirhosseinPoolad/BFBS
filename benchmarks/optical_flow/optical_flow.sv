// Dense optical flow of a video stream, iterative Lucas-Kanade, one pixel per clock.
//
//   s_pix -+-> frame store -> smooth -> gradient -> iteration 0 -> 1 -> ... -> ITERS-1 -> FIFO -> m_*
//          +----------------> smooth ----^
//
// For every pixel p of a frame the core returns the displacement (u, v) of the image between the previous frame I and
// this frame J, so that J(p + (u, v)) looks like I(p) around p. The previous frame is kept on the chip.
//
// Function (pixel (0,0) is the first of a frame, x to the right, y down; the frame is W x H):
//   smoothing   S = (B + 4) >> 3, B = 3x3 binomial sum [1 2 1]' * [1 2 1] of the 8-bit pixels; 9 bits, 0..510
//   gradient    gx = SI(x+1, y) - SI(x-1, y),  gy = SI(x, y+1) - SI(x, y-1), previous frame, not halved
//   iteration   J(p) = SJ(p + flow(p)), bilinear between four pixels, rounded to 9 bits (half up)
//               gt(p) = J(p) - SI(p) - (gx*u + gy*v) / 128, the quotient rounded (half up)
//               A, B, C = sums of gx*gx, gx*gy, gy*gy over the (2R+1) x (2R+1) window around p
//               P, Q = sums of gx*gt, gy*gt over the window, in units of 16, rounded (half up)
//               flow(p) = 32 / (A*C - B*B) * (B*Q - C*P, B*P - A*Q) pixels, rounded to 1/64 (nearest, half away from
//               0) and clipped to -511..511 of them; the first iteration starts from flow 0
// Every pixel is warped by its own flow, and the image is linearised around that flow; the window therefore gives the
// whole flow and not a step to be added, which keeps the iteration from amplifying differences between neighbours.
// The rounding of P and Q costs less than 1/64 pixel if cfg_eig_min is 2048 or more. A pixel has weight 0 in the sums
// if its gradient needs smoothed values from the outermost pixels of the frame (x < 2, x > W-3, y < 2, y > H-3), or
// if one of the four pixels read from J is one of these or outside. If the smaller eigenvalue of [A B; B C] is below
// cfg_eig_min, or the determinant is 0, the iteration leaves the flow of the pixel as it was. m_ok is 1 if this
// happened in no iteration; otherwise the flow is not to be trusted. cfg_eig_min is in the units of A, B, C (9-bit
// values, doubled gradient).
//
// Limits: one scale, no pyramid. The flow range is +-511/64 pixels, but the method follows only shifts that are small
// against the size of the image structures.
//
// Streams: transfer on valid && ready. s_pix comes line by line without markers, W*H pixels per frame, counted from the
// reset. Results leave in the same order; m_sof marks the first of a frame, m_eol the last of each line. The first frame
// after a reset only fills the frame store and gives no results. cfg_eig_min is sampled with the first pixel of a frame
// and holds for the results of that frame. s_ready is not gated by rst: a pixel offered during rst is dropped.
//
// Timing: the core runs through a raster of (W + XS) x (H + YS) steps per frame, XS = 2 + ITERS*R and
// YS = XS + 9*(ITERS-1). s_ready is low in the added steps at the end of each line and of each frame; they push the last
// results out, so a frame is complete without pixels of the next one. The result for (x, y) belongs to step
// (x+XS, y+YS) and is at m_valid 37*ITERS clocks after it. A step is taken in every clock, except that steps with a
// pixel wait for s_valid and all wait while OUT_DEPTH results are under way or not yet taken. The pipeline never stalls.
//
// Memories (all with clocked reads): previous frame, W*H bytes; lines for the smoothing, gradient and window units; for
// each warp 18 lines of J in four banks, which give any 2x2 pixels per clock. The side data that waits for the arithmetic
// is in short circular buffers. A reset leaves the memories as they are: whatever was written before the start of a
// frame is masked by position.
//
// Parameters: W, H >= 16; R = 1..7 (window 3x3 to 15x15); ITERS >= 1; OUT_DEPTH a power of two, at least 2, above 37*ITERS for full
// rate.
module optical_flow #(
    parameter int W         = 1920,
    parameter int H         = 1080,
    parameter int R         = 7,
    parameter int ITERS     = 3,
    parameter int OUT_DEPTH = 256
) (
    input  logic               clk,
    input  logic               rst,          // synchronous

    input  logic        [25:0] cfg_eig_min,

    input  logic               s_valid,
    output logic               s_ready,
    input  logic        [7:0]  s_pix,

    output logic               m_valid,
    input  logic               m_ready,
    output logic signed [9:0]  m_u,          // 1/64 pixel
    output logic signed [9:0]  m_v,
    output logic               m_ok,
    output logic               m_sof,
    output logic               m_eol
);
    localparam int WARP_LINES = 9;                                   // lines J runs ahead of the pixel being warped
    localparam int XS = 2 + ITERS * R;
    localparam int YS = XS + WARP_LINES * (ITERS - 1);
    localparam int XT = W + XS;
    localparam int YT = H + YS;
    localparam int FW = $clog2(W * H);
    localparam int CW = $clog2(OUT_DEPTH) + 1;

    // ---- raster and input ----
    logic [$clog2(XT)-1:0] x;
    logic [$clog2(YT)-1:0] y;
    logic [CW-1:0]         used;                                     // results under way or in the FIFO
    logic                  have_prev, room, in_img, step, gives, take;
    logic [25:0]           eig_in;

    assign room    = !used[CW-1];
    assign in_img  = (x < W) && (y < H);
    assign s_ready = room && in_img;
    assign step    = room && (s_valid || !in_img);
    assign gives   = step && have_prev && (x >= XS) && (y >= YS);
    assign take    = m_valid && m_ready;

    of_raster #(.XT(XT), .YT(YT)) u_raster (.clk, .rst, .step, .x, .y);

    always_ff @(posedge clk) begin
        used <= used + CW'(gives) - CW'(take);
        if (step && x == XT - 1 && y == YT - 1) have_prev <= 1'b1;
        if (step && x == 0 && y == 0)           eig_in <= cfg_eig_min;
        if (rst) begin
            used      <= '0;
            have_prev <= 1'b0;
        end
    end

    // ---- previous frame: read and replaced pixel by pixel ----
    logic [7:0]    frame [W*H];
    logic [FW-1:0] fa;
    logic [7:0]    i_q, j_q, i_pix, j_pix;
    logic          v1, v2;

    always_ff @(posedge clk) begin
        if (step && in_img) begin
            i_q       <= frame[fa];
            frame[fa] <= s_pix;
            fa        <= (fa == FW'(W * H - 1)) ? '0 : fa + 1'b1;
        end
        j_q   <= s_pix;
        i_pix <= have_prev ? i_q : 8'd0;                             // nothing stored yet: black
        j_pix <= j_q;
        v1    <= step;
        v2    <= v1;
        if (rst) begin
            fa <= '0;
            v1 <= 1'b0;
            v2 <= 1'b0;
        end
    end

    // ---- smoothing and gradient ----
    logic              sm_v, gr_v;
    logic [8:0]        sm_i, sm_j, gr_i, gr_j;
    logic signed [9:0] gr_x, gr_y;

    of_smooth #(.XT(XT)) u_smooth_i (.clk, .rst, .in_v(v2), .in_p(i_pix), .out_v(sm_v), .out_s(sm_i));
    of_smooth #(.XT(XT)) u_smooth_j (.clk, .rst, .in_v(v2), .in_p(j_pix), .out_v(),     .out_s(sm_j));
    of_gradient #(.XT(XT)) u_gradient (.clk, .rst, .in_v(sm_v), .in_i(sm_i), .in_j(sm_j),
                                       .out_v(gr_v), .out_i(gr_i), .out_j(gr_j), .out_gx(gr_x), .out_gy(gr_y));

    // ---- iterations ----
    for (genvar k = 0; k <= ITERS; k++) begin : it
        logic              v, ok;
        logic [8:0]        i, j;
        logic signed [9:0] gx, gy, fu, fv;
        if (k == 0) begin : g_first
            assign v  = gr_v;
            assign ok = 1'b1;
            assign i  = gr_i;
            assign j  = gr_j;
            assign gx = gr_x;
            assign gy = gr_y;
            assign fu = '0;
            assign fv = '0;
        end else begin : g_unit
            localparam int SX = 2 + (k - 1) * R;                     // shift of the pixels at the input of this iteration
            localparam int SY = SX + ((k > 1) ? (k - 2) * WARP_LINES : 0);
            of_iteration #(.W(W), .H(H), .XT(XT), .YT(YT), .R(R), .SX(SX), .SY(SY), .WARP((k > 1) ? WARP_LINES : 0),
                           .LAST(k == ITERS)) u_iter (
                .clk, .rst, .eig_min(eig_in),
                .in_v(it[k-1].v), .in_ok(it[k-1].ok), .in_i(it[k-1].i), .in_j(it[k-1].j),
                .in_gx(it[k-1].gx), .in_gy(it[k-1].gy), .in_fu(it[k-1].fu), .in_fv(it[k-1].fv),
                .out_v(v), .out_ok(ok), .out_i(i), .out_j(j), .out_gx(gx), .out_gy(gy), .out_fu(fu), .out_fv(fv));
        end
    end

    // ---- results ----
    logic [$clog2(XT)-1:0] ox;
    logic [$clog2(YT)-1:0] oy;
    logic                  o_live, push, pull;
    logic [22:0]           fifo [OUT_DEPTH];
    logic [CW-1:0]         wp, rp;

    of_raster #(.XT(XT), .YT(YT)) u_out_raster (.clk, .rst, .step(it[ITERS].v), .x(ox), .y(oy));

    assign push = it[ITERS].v && o_live && (ox >= XS) && (oy >= YS);
    assign pull = (wp != rp) && (!m_valid || m_ready);

    always_ff @(posedge clk) begin
        if (it[ITERS].v && ox == XT - 1 && oy == YT - 1) o_live <= 1'b1;
        if (push) begin
            fifo[wp[CW-2:0]] <= {ox == XT - 1, ox == XS && oy == YS, it[ITERS].ok, it[ITERS].fv, it[ITERS].fu};
            wp <= wp + 1'b1;
        end
        if (pull) begin
            {m_eol, m_sof, m_ok, m_v, m_u} <= fifo[rp[CW-2:0]];
            rp <= rp + 1'b1;
        end
        if (pull)         m_valid <= 1'b1;
        else if (m_ready) m_valid <= 1'b0;
        if (rst) begin
            o_live  <= 1'b0;
            m_valid <= 1'b0;
            wp      <= '0;
            rp      <= '0;
        end
    end
endmodule

// Position of the current step in the raster.
module of_raster #(
    parameter int XT = 32,
    parameter int YT = 32
) (
    input  logic                  clk,
    input  logic                  rst,
    input  logic                  step,
    output logic [$clog2(XT)-1:0] x,
    output logic [$clog2(YT)-1:0] y
);
    always_ff @(posedge clk) begin
        if (step) begin
            x <= (x == XT - 1) ? '0 : x + 1'b1;
            if (x == XT - 1) y <= (y == YT - 1) ? '0 : y + 1'b1;
        end
        if (rst) begin
            x <= '0;
            y <= '0;
        end
    end
endmodule

// Delay by N steps in a circular buffer; q follows its step by one clock. N >= 2.
module of_delay #(
    parameter int DW = 8,
    parameter int N  = 32
) (
    input  logic          clk,
    input  logic          rst,
    input  logic          step,
    input  logic [DW-1:0] d,
    output logic [DW-1:0] q
);
    localparam int AW = $clog2(N);
    logic [DW-1:0] mem [N];
    logic [AW-1:0] p;

    always_ff @(posedge clk) begin
        if (step) begin
            q      <= mem[p];
            mem[p] <= d;
            p      <= (p == AW'(N - 1)) ? '0 : p + 1'b1;
        end
        if (rst) p <= '0;
    end
endmodule

// 3x3 binomial filter, 5 clocks. The result belongs to the pixel one line and one column before the input.
module of_smooth #(
    parameter int XT = 32
) (
    input  logic       clk,
    input  logic       rst,
    input  logic       in_v,
    input  logic [7:0] in_p,
    output logic       out_v,
    output logic [8:0] out_s
);
    logic [4:1]  v;
    logic [7:0]  p1, r0, l1, r1, r2;                                 // r0 the newest line, r2 the oldest
    logic [9:0]  c0, c1, c2;                                         // column sums, c0 the newest
    logic [11:0] sum;

    of_delay #(.DW(8), .N(XT)) u_line1 (.clk, .rst, .step(in_v), .d(in_p), .q(l1));
    of_delay #(.DW(8), .N(XT)) u_line2 (.clk, .rst, .step(v[1]), .d(l1),   .q(r2));

    always_ff @(posedge clk) begin
        p1 <= in_p;
        r0 <= p1;
        r1 <= l1;
        if (v[2]) begin
            c0 <= 10'(r0) + 10'({r1, 1'b0}) + 10'(r2);
            c1 <= c0;
            c2 <= c1;
        end
        sum   <= 12'(c0) + 12'({c1, 1'b0}) + 12'(c2);
        out_s <= 9'((sum + 12'd4) >> 3);
        v     <= {v[3:1], in_v};
        out_v <= v[4];
        if (rst) begin
            v     <= '0;
            out_v <= 1'b0;
        end
    end
endmodule

// Central differences of I, 3 clocks. All results belong to the pixel one line and one column before the input.
module of_gradient #(
    parameter int XT = 32
) (
    input  logic              clk,
    input  logic              rst,
    input  logic              in_v,
    input  logic        [8:0] in_i,
    input  logic        [8:0] in_j,
    output logic              out_v,
    output logic        [8:0] out_i,
    output logic        [8:0] out_j,
    output logic signed [9:0] out_gx,
    output logic signed [9:0] out_gy
);
    logic       v1, v2;
    logic [8:0] i1, r0, l1, j1, r1, r2, rj;                          // r0 newest line, r1 and rj middle line, r2 oldest
    logic [8:0] r0_d, r1_d, r1_dd, r2_d, rj_d;                       // one and two columns earlier

    of_delay #(.DW(18), .N(XT)) u_line1 (.clk, .rst, .step(in_v), .d({in_j, in_i}), .q({j1, l1}));
    of_delay #(.DW(9),  .N(XT)) u_line2 (.clk, .rst, .step(v1),   .d(l1),           .q(r2));

    always_ff @(posedge clk) begin
        i1 <= in_i;
        r0 <= i1;
        r1 <= l1;
        rj <= j1;
        if (v2) begin
            r0_d   <= r0;
            r1_d   <= r1;
            r1_dd  <= r1_d;
            r2_d   <= r2;
            rj_d   <= rj;
            out_gx <= $signed({1'b0, r1})   - $signed({1'b0, r1_dd});
            out_gy <= $signed({1'b0, r0_d}) - $signed({1'b0, r2_d});
            out_i  <= r1_d;
            out_j  <= rj_d;
        end
        v1    <= in_v;
        v2    <= v1;
        out_v <= v2;
        if (rst) begin
            v1    <= 1'b0;
            v2    <= 1'b0;
            out_v <= 1'b0;
        end
    end
endmodule

// One Lucas-Kanade iteration: warp (WARP > 0), window sums, solution, new flow. 24 clocks and 13 for the warp, 1 without.
// At a step (x, y) the inputs belong to pixel (x - SX, y - SY), the results to (x - SX - R, y - SY - WARP - R).
module of_iteration #(
    parameter int W    = 32,
    parameter int H    = 32,
    parameter int XT   = 40,
    parameter int YT   = 40,
    parameter int R    = 2,
    parameter int SX   = 2,
    parameter int SY   = 2,
    parameter int WARP = 0,
    parameter bit LAST = 0                                          // no iteration follows: out_i, out_j, out_gx, out_gy are 0
) (
    input  logic               clk,
    input  logic               rst,
    input  logic        [25:0] eig_min,                              // taken with the first step of a frame
    input  logic               in_v,
    input  logic               in_ok,
    input  logic        [8:0]  in_i,
    input  logic        [8:0]  in_j,
    input  logic signed [9:0]  in_gx,
    input  logic signed [9:0]  in_gy,
    input  logic signed [9:0]  in_fu,
    input  logic signed [9:0]  in_fv,
    output logic               out_v,
    output logic               out_ok,
    output logic        [8:0]  out_i,
    output logic        [8:0]  out_j,
    output logic signed [9:0]  out_gx,
    output logic signed [9:0]  out_gy,
    output logic signed [9:0]  out_fu,
    output logic signed [9:0]  out_fv
);
    localparam int N   = 2 * R + 1;
    localparam int SYW = SY + WARP;                                  // line shift at the window unit
    localparam int DW  = 59;                                         // {ok, fu, fv, gx, gy, i, j}
    // fields that are needed again: the flow is constant before the first iteration, and the images end with the last one
    localparam int TOP     = (WARP == 0 && !LAST) ? 38 : DW;         // fields below bit TOP are carried
    localparam int C_LOW   = LAST ? 18 : 0;                          // to the centre: without i and j
    localparam int S_LOW   = LAST ? 38 : 0;                          // along the solver: flow only
    localparam int GW  = 14;                                         // |gt| <= 510 + 2 * 510 * 511 / 128

    // ---- difference between the frames ----
    logic              w_v, w_m;                                     // w_m: the pixel counts in the sums
    logic [DW-1:0]     w_d;
    logic signed [GW-1:0] w_gt;

    if (WARP == 0) begin : g_direct
        logic [$clog2(XT)-1:0] dx;
        logic [$clog2(YT)-1:0] dy;
        of_raster #(.XT(XT), .YT(YT)) u_raster (.clk, .rst, .step(in_v), .x(dx), .y(dy));
        always_ff @(posedge clk) begin
            w_v  <= in_v && !rst;
            w_m  <= (dx >= SX + 2) && (dx <= SX + W - 3) && (dy >= SY + 2) && (dy <= SY + H - 3);
            w_d  <= {in_ok, in_fu, in_fv, in_gx, in_gy, in_i, in_j};
            w_gt <= GW'($signed({1'b0, in_j})) - GW'($signed({1'b0, in_i}));
        end
    end else begin : g_warp
        of_warp #(.W(W), .H(H), .XT(XT), .YT(YT), .SX(SX), .SY(SY), .LINES(WARP), .DW(DW), .GW(GW), .LAST(LAST)) u_warp (
            .clk, .rst, .in_v, .in_d({in_ok, in_fu, in_fv, in_gx, in_gy, in_i, in_j}),
            .out_v(w_v), .out_m(w_m), .out_d(w_d), .out_gt(w_gt));
    end

    // ---- window: the item entering at the bottom right, the centre, the item leaving at the top right ----
    logic [$clog2(XT)-1:0] x;
    logic [$clog2(YT)-1:0] y;
    logic [6:1]            v, first;                                 // first step of a frame
    logic [5:1]            top;                                      // no line of this frame above
    logic [2:1]            old;                                      // the leaving item belongs to this frame
    logic [GW+20:0]        new1, new2;                               // {counts, gx, gy, gt}
    logic [DW-1:0]         c_d;
    logic                  c_m, o_m;
    logic [GW-1:0]         c_gt;
    logic [GW+19:0]        o_d;

    of_raster #(.XT(XT), .YT(YT)) u_raster (.clk, .rst, .step(w_v), .x, .y);
    of_delay #(.DW(TOP - C_LOW + 1 + GW), .N(R * XT + R)) u_centre (.clk, .rst, .step(w_v), .d({w_m, w_gt, w_d[TOP-1:C_LOW]}),
                                                                   .q({c_m, c_gt, c_d[TOP-1:C_LOW]}));
    if (TOP < DW)  begin : g_const_flow  assign c_d[DW-1:TOP] = {1'b1, 20'd0}; end
    if (C_LOW > 0) begin : g_no_images   assign c_d[C_LOW-1:0] = '0; end
    of_delay #(.DW(GW + 21), .N((R + 1) * XT - R)) u_oldest (.clk, .rst, .step(v[1]), .d({c_m, c_d[37:18], c_gt}), .q({o_m, o_d}));

    logic signed [9:0]    nx, ny, ox, oy;
    logic signed [GW-1:0] nt, ot;
    logic [4:0][23:0]     np, op;                                    // products xx, xy, yy, xt, yt; entering and leaving
    logic [4:0][30:0]     s;                                         // their sums over the window

    always_ff @(posedge clk) begin
        new1  <= {w_m, w_d[37:18], w_gt};
        new2  <= new1;
        first <= {first[5:1], (x == 0) && (y == 0)};
        top   <= {top[4:1], y <= SYW};
        old   <= {old[1], y >= SYW + N};
        {nx, ny, nt} <= new2[GW+20] ? new2[GW+19:0] : '0;
        {ox, oy, ot} <= (o_m && old[2]) ? o_d : '0;
        np[0] <= nx * nx;
        np[1] <= nx * ny;
        np[2] <= ny * ny;
        np[3] <= nx * nt;
        np[4] <= ny * nt;
        op[0] <= ox * ox;
        op[1] <= ox * oy;
        op[2] <= oy * oy;
        op[3] <= ox * ot;
        op[4] <= oy * ot;
        v     <= {v[5:1], w_v};
        if (rst) v <= '0;
    end

    // column sums over N lines, one per column of the raster, and the running sum over the last N of them
    for (genvar k = 0; k < 5; k++) begin : g_sum
        localparam int PB = (k < 3) ? 20 : 24;                       // bits of a product; 3 more in a column, 7 in the window
        logic        [PB+2:0]      col [XT];
        logic signed [PB+2:0]      col_q, col_n;
        logic signed [PB:0]        diff;
        logic signed [PB+6:0]      acc;
        logic [N-1:0][PB+2:0]      last;
        logic [$clog2(XT)-1:0]     ra, wa;
        assign s[k] = 31'(acc);
        always_ff @(posedge clk) begin
            if (v[4]) begin
                col_q <= col[ra];
                ra    <= (ra == XT - 1) ? '0 : ra + 1'b1;
            end
            diff <= (PB+1)'($signed(np[k])) - (PB+1)'($signed(op[k]));
            if (v[5]) col_n <= (top[5] ? '0 : col_q) + (PB+3)'(diff);
            if (v[6]) begin
                col[wa] <= col_n;
                wa      <= (wa == XT - 1) ? '0 : wa + 1'b1;
                last    <= {last[N-2:0], col_n};
                acc     <= acc + (PB+7)'(col_n) - (PB+7)'($signed(last[N-1]));
            end
            if (rst) begin
                ra   <= '0;
                wa   <= '0;
                last <= '0;
                acc  <= '0;
            end
        end
    end

    // ---- solution ----
    logic [23:7]        t;                                           // valid along the solver, t[7] with the sums
    logic        [25:0] eig;
    logic signed [26:0] a, b, c, p, q, ae, ce;
    logic signed [53:0] ac, bb, bq, cp, bp, aq, ee, det, nu, nv, em;
    logic               pos1, pos2, good, su, sv;
    logic        [51:0] mu, mv, dd;

    always_ff @(posedge clk) begin
        if (v[6] && first[6]) eig <= eig_min;
        t <= {t[22:7], v[6]};
        if (rst) t <= '0;

        a  <= s[0][26:0];
        b  <= s[1][26:0];
        c  <= s[2][26:0];
        p  <= 27'(($signed(s[3]) + 31'sd8) >>> 4);
        q  <= 27'(($signed(s[4]) + 31'sd8) >>> 4);
        ae <= $signed(s[0][26:0]) - $signed({1'b0, eig});
        ce <= $signed(s[2][26:0]) - $signed({1'b0, eig});

        ac   <= a * c;
        bb   <= b * b;
        ee   <= ae * ce;
        bq   <= b * q;
        cp   <= c * p;
        bp   <= b * p;
        aq   <= a * q;
        pos1 <= !ae[26] && !ce[26];

        det  <= ac - bb;
        em   <= ee - bb;                                             // >= 0: both eigenvalues are at least eig
        nu   <= bq - cp;
        nv   <= bp - aq;
        pos2 <= pos1;

        good <= pos2 && !em[53] && (det != 0);
        su   <= nu[53];
        sv   <= nv[53];
        mu   <= 52'(nu[53] ? -nu : nu);
        mv   <= 52'(nv[53] ? -nv : nv);
        dd   <= det[51:0];
    end

    // 32 * mu / dd pixels in units of 1/128: ten quotient bits of 4 * mu / dd, one per clock
    for (genvar k = 0; k <= 10; k++) begin : g_div
        logic [51:0] ru, rv, d;                                      // remainder < d
        logic [9:0]  qu, qv;
        logic [4:0]  fl;                                             // {good, sign u, sign v, u too large, v too large}
        if (k == 0) begin : g_load
            always_ff @(posedge clk) begin
                ru <= {mu[49:0], 2'b00};
                rv <= {mv[49:0], 2'b00};
                d  <= dd;
                qu <= '0;
                qv <= '0;
                fl <= {good, su, sv, {mu, 2'b00} >= 54'(dd), {mv, 2'b00} >= 54'(dd)};
            end
        end else begin : g_bit
            logic [52:0] tu, tv;
            logic        gu, gv;
            assign tu = {g_div[k-1].ru, 1'b0};
            assign tv = {g_div[k-1].rv, 1'b0};
            assign gu = tu >= {1'b0, g_div[k-1].d};
            assign gv = tv >= {1'b0, g_div[k-1].d};
            always_ff @(posedge clk) begin
                ru <= 52'(gu ? tu - {1'b0, g_div[k-1].d} : tu);
                rv <= 52'(gv ? tv - {1'b0, g_div[k-1].d} : tv);
                d  <= g_div[k-1].d;
                qu <= {g_div[k-1].qu[8:0], gu};
                qv <= {g_div[k-1].qv[8:0], gv};
                fl <= g_div[k-1].fl;
            end
        end
    end

    // ---- new flow ----
    logic [DW-1:0]     e_d;                                          // side data of the centre pixel
    logic signed [9:0] nu_q, nv_q;
    logic              good_q;

    of_delay #(.DW(TOP - S_LOW), .N(21)) u_side (.clk, .rst, .step(1'b1), .d(c_d[TOP-1:S_LOW]), .q(e_d[TOP-1:S_LOW]));
    if (TOP < DW)  begin : g_const_side  assign e_d[DW-1:TOP] = {1'b1, 20'd0}; end
    if (S_LOW > 0) begin : g_flow_only   assign e_d[S_LOW-1:0] = '0; end

    function automatic logic signed [9:0] finish(input logic neg, input logic big, input logic [9:0] h);
        logic [10:0] m;
        m = (11'(h) + 11'd1) >> 1;
        if (big || m > 11'd511) m = 11'd511;
        finish = 10'(neg ? -m : m);
    endfunction

    always_ff @(posedge clk) begin
        nu_q   <= finish(g_div[10].fl[3], g_div[10].fl[1], g_div[10].qu);
        nv_q   <= finish(g_div[10].fl[2], g_div[10].fl[0], g_div[10].qv);
        good_q <= g_div[10].fl[4];

        out_fu <= good_q ? nu_q : e_d[57:48];
        out_fv <= good_q ? nv_q : e_d[47:38];
        out_ok <= e_d[58] && good_q;
        {out_gx, out_gy, out_i, out_j} <= e_d[37:0];
        out_v  <= t[23] && !rst;
    end
endmodule

// gt of the later iterations: J at the displaced position minus I and the part the flow explains, 13 clocks. The
// pixel waits LINES = 9 lines, so that the lines of J it can reach (8 up to 8 down) are in the ring of 18 while the ninth
// line down is being written.
module of_warp #(
    parameter int W     = 32,
    parameter int H     = 32,
    parameter int XT    = 40,
    parameter int YT    = 40,
    parameter int SX    = 2,
    parameter int SY    = 2,
    parameter int LINES = 9,
    parameter int DW    = 59,
    parameter int GW    = 14,
    parameter bit LAST  = 0                                         // out_d without i and j
) (
    input  logic              clk,
    input  logic              rst,
    input  logic              in_v,
    input  logic [DW-1:0]     in_d,                                  // {ok, fu, fv, gx, gy, i, j}
    output logic              out_v,
    output logic              out_m,                                 // the pixel counts in the sums
    output logic [DW-1:0]     out_d,
    output logic signed [GW-1:0] out_gt
);
    localparam int W_LOW = LAST ? 9 : 0;                             // j is needed again only by a following iteration
    localparam int S_LOW = LAST ? 18 : 0;                            // i ends here
    localparam int HALF = (W + 1) / 2;
    localparam int AW   = $clog2(9 * HALF);
    localparam int PW   = $clog2((XT > YT) ? XT : YT) + 2;

    logic [$clog2(XT)-1:0] x;
    logic [$clog2(YT)-1:0] y;
    logic [12:1]           v;
    logic [12:3]           m;
    logic [DW-1:0]         d1, d12;                                  // the pixel after its wait, and with the result

    of_raster #(.XT(XT), .YT(YT)) u_raster (.clk, .rst, .step(in_v), .x, .y);
    of_delay #(.DW(DW - W_LOW), .N(LINES * XT)) u_wait (.clk, .rst, .step(in_v), .d(in_d[DW-1:W_LOW]), .q(d1[DW-1:W_LOW]));
    of_delay #(.DW(DW - S_LOW), .N(10)) u_side (.clk, .rst, .step(1'b1), .d(d1[DW-1:S_LOW]), .q(d12[DW-1:S_LOW]));
    if (LAST) begin : g_no_images
        assign d1[W_LOW-1:0]  = '0;
        assign d12[S_LOW-1:0] = '0;
    end

    function automatic logic [AW-1:0] base(input logic [3:0] n);     // first address of a ring line within its bank
        base = '0;
        for (int i = 1; i < 9; i++) if (n == i) base = AW'(i * HALF);
    endfunction

    // ---- write side ----
    logic [4:0]    wr_row, w_row;                                    // ring line of this step, 0..17
    logic [PW-1:0] w_col;
    logic          we1, we2, w_odd_row, w_odd_col;
    logic [AW-1:0] w_addr;
    logic [8:0]    w_j1, w_j2;

    always_ff @(posedge clk) begin
        if (in_v && x == XT - 1) wr_row <= (wr_row == 5'd17) ? '0 : wr_row + 1'b1;
        we1       <= in_v && (x >= SX) && (x < SX + W);
        w_row     <= wr_row;
        w_col     <= PW'(x) - PW'(SX);
        w_j1      <= in_d[8:0];
        we2       <= we1;
        w_odd_row <= w_row[0];
        w_odd_col <= w_col[0];
        w_addr    <= base(w_row[4:1]) + AW'(w_col >> 1);
        w_j2      <= w_j1;
        if (rst) begin
            wr_row <= '0;
            we1    <= 1'b0;
            we2    <= 1'b0;
        end
    end

    // ---- read addresses ----
    logic signed [PW-1:0] px, py, xi, yi;                            // pixel; upper left of the four pixels in J
    logic signed [9:0]    fu, fv;
    logic                 counts;
    logic [5:0]           rr;
    logic [4:0]           row, row_n;                                // ring lines of the upper and lower pixels
    logic [AW-1:0]        be, bo, ce, co;                            // even and odd line, even and odd column
    logic [7:2][5:0]      fx;                                        // fractions
    logic [10:2][5:0]     fy;
    logic [5:2]           oc, ol;                                    // left column odd, upper line odd

    assign fu    = d1[57:48];
    assign fv    = d1[47:38];
    assign rr    = 6'(w_row) + 6'(18 - LINES) + 6'(fv >>> 6);
    assign row_n = (row == 5'd17) ? '0 : row + 1'b1;

    always_ff @(posedge clk) begin
        px <= $signed(PW'(x)) - $signed(PW'(SX));
        py <= $signed(PW'(y)) - $signed(PW'(SY + LINES));

        xi     <= px + PW'(fu >>> 6);
        yi     <= py + PW'(fv >>> 6);
        counts <= (px >= 2) && (px <= W - 3) && (py >= 2) && (py <= H - 3);
        row    <= (rr >= 6'd18) ? 5'(rr - 6'd18) : rr[4:0];

        be <= base(row[0] ? row_n[4:1] : row[4:1]);
        bo <= base(row[0] ? row[4:1] : row_n[4:1]);
        ce <= AW'((xi + 1) >>> 1);
        co <= AW'(xi >>> 1);

        fx <= {fx[6:2], fu[5:0]};
        fy <= {fy[9:2], fv[5:0]};
        oc <= {oc[4:2], px[0] ^ fu[6]};
        ol <= {ol[4:2], rr[0]};

        v <= {v[11:1], in_v};
        m <= {m[11:3], counts && (xi >= 1) && (xi <= W - 3) && (yi >= 1) && (yi <= H - 3)};
        if (rst) v <= '0;
    end

    // ---- four banks, {odd line, odd column} ----
    logic [3:0][8:0] rd;
    for (genvar k = 0; k < 4; k++) begin : g_bank
        logic [8:0]    mem [9 * HALF];
        logic [AW-1:0] ra;
        logic [8:0]    q;
        assign rd[k] = q;
        always_ff @(posedge clk) begin
            if (we2 && {w_odd_row, w_odd_col} == 2'(k)) mem[w_addr] <= w_j2;
            ra <= ((k >= 2) ? bo : be) + ((k % 2 == 1) ? co : ce);
            q  <= mem[ra];
        end
    end

    // ---- I plus the brightness change that the flow explains ----
    logic signed [9:0]    gx2, gy2, fu2, fv2;
    logic signed [19:0]   gu3, gv3;
    logic signed [GW-1:0] e4, e5, e12;
    logic [4:2][8:0]      i4;

    always_ff @(posedge clk) begin
        gx2 <= d1[37:28];
        gy2 <= d1[27:18];
        fu2 <= fu;
        fv2 <= fv;
        gu3 <= gx2 * fu2;
        gv3 <= gy2 * fv2;
        e4  <= GW'((21'(gu3) + 21'(gv3) + 21'sd64) >>> 7);
        i4  <= {i4[3:2], d1[17:9]};
        e5  <= e4 + GW'($signed({1'b0, i4[4]}));
    end
    of_delay #(.DW(GW), .N(6)) u_explained (.clk, .rst, .step(1'b1), .d(e5), .q(e12));

    // ---- bilinear interpolation: two lines along x, then along y ----
    logic        [8:0]  p00, p01, p10, p11;                          // {line, column}
    logic        [8:0]  up7, up8, lo7, lo8, jw;
    logic signed [9:0]  dup, dlo;
    logic signed [16:0] mup, mlo;
    logic        [14:0] up9, lo9, up10, up11;                        // 6 fraction bits
    logic signed [15:0] dy;
    logic signed [22:0] my;

    always_ff @(posedge clk) begin
        p00 <= rd[{ ol[5],  oc[5]}];
        p01 <= rd[{ ol[5], !oc[5]}];
        p10 <= rd[{!ol[5],  oc[5]}];
        p11 <= rd[{!ol[5], !oc[5]}];

        dup <= $signed({1'b0, p01}) - $signed({1'b0, p00});
        dlo <= $signed({1'b0, p11}) - $signed({1'b0, p10});
        up7 <= p00;
        lo7 <= p10;

        mup <= dup * $signed({1'b0, fx[7]});
        mlo <= dlo * $signed({1'b0, fx[7]});
        up8 <= up7;
        lo8 <= lo7;

        up9 <= 15'($signed({2'b00, up8, 6'd0}) + mup);
        lo9 <= 15'($signed({2'b00, lo8, 6'd0}) + mlo);

        dy   <= $signed({1'b0, lo9}) - $signed({1'b0, up9});
        up10 <= up9;

        my   <= dy * $signed({1'b0, fy[10]});
        up11 <= up10;

        jw <= 9'(($signed({2'b00, up11, 6'd0}) + my + 23'sd2048) >>> 12);

        out_gt <= GW'($signed({1'b0, jw})) - e12;
        out_d  <= d12;
        out_m  <= m[12];
        out_v  <= v[12] && !rst;
    end
endmodule
