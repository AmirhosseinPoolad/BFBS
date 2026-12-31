// mandelbrot: renders frames of the Mandelbrot set and of Julia sets, deep zooms included.
//
// Every pixel iterates z <- z^2 + c in fixed point with W = 26 * LIMBS bits (104 with the defaults, enough to magnify by about
// 10^26) until |z|^2 >= 256 or the point is known to stay inside. UNITS iteration units work side by side; each takes nine
// pixels at a time through one pipelined loop and finishes one iteration per clock. Results are coloured on their way out.
//
// Configuration, cfg_we with cfg_addr and cfg_data, any time:
//   0x400 + i    palette entry i, {red, green, blue}; takes effect at once
//   4 * r + k    bits 32k+31 .. 32k of coordinate r (signed, W-10 fraction bits; bits from W on are ignored):
//                r = 0, 1  corner, real and imaginary part       2, 3  step from one pixel to the next in a row
//                    4, 5  step from one row to the next         6, 7  c of the Julia set
//   0x20         iteration limit, 24 bits
//   0x21         {height - 1, width - 1}, 12 bits each
//   0x22         palette offset, 10 integer and 8 fraction bits
//   0x23         palette density, entries per iteration, 4 integer and 12 fraction bits
//   0x24         {Julia set, colour of the inside}, 1 + 24 bits
//   The registers from 0 to 0x24 are copied when a frame starts, so the next frame can be prepared while one is drawn; a write
//   in the clock of start already belongs to the next frame.
//   Nothing here is cleared by rst.
//
// Frame: start is taken when busy is low and ignored otherwise. Pixel (x, y) belongs to the point corner + x * column step +
// y * row step (modulo the number range, exact sums). In the Mandelbrot set that point is c and z starts at 0; for a Julia set
// it is the first z. Each part of the Julia c must lie within -256 .. 256; the points may be anywhere in the number range.
//
// Output, out_valid/out_ready, one beat per pixel in the order the pixels finish, not in raster order:
//   out_x, out_y   the pixel
//   out_kind       0  |z|^2 reached 256; out_iter = n of the first such z (z_0 is the starting value)
//                  1  the limit was reached without that, out_iter = limit
//                  2  z_n has occurred before, so the orbit is a cycle and never leaves; out_iter = n. z is compared with the
//                     value saved last; values are saved at n = 0, 1, 2, 4, 8 ... (Brent's method). Checked in the order 0, 1, 2.
//   out_rgb        inside colour for kinds 1 and 2. For kind 0 the smooth count nu = n + 1 - log2(log2(|z|^2) / 8), not below
//                  0, gives the palette position nu * density + offset, modulo 1024, interpolated between two entries.
//   out_last       last beat of the frame; busy falls after it was taken.
//
// Arithmetic: products are exact; both parts of z^2 + c are rounded down once to W-10 fraction bits.
//
// Timing: one pixel per clock can enter and leave. A pixel stays 9 * (n + 1) clocks in its unit (n = out_iter). Pixels wait in
// front of the units only while all slots are taken; those that still wait when the last pixel has entered go round until a slot is
// free. With the output open a frame therefore takes about (sum of n + 1 over the pixels) / UNITS clocks, one pixel per clock at
// best, plus at most the 9 * (n + 1) clocks of its longest pixel for the end, in which the units run empty, and the way through
// the chains. A frame of one pixel: 9 * (n + 1) + UNITS + 14 clocks from start to output.
//
// Parameters: LIMBS 2 .. 4; UNITS >= 2, up to 400.

package mandel_pkg;
    localparam int LB = 26, IB = 10;                    // bits per limb, integer bits of a coordinate
    typedef struct packed {
        logic [11:0] py, px;
        logic [1:0]  kind;
        logic [23:0] n;
        logic [21:0] mag;                               // |z|^2, 20 integer and 2 fraction bits
    } res_t;
endpackage

// ---------------------------------------------------------------------------------------------
// N rows to two rows with the same sum modulo 2^W, plus K (K at most the number of full-adder rows). Combinational.
// ---------------------------------------------------------------------------------------------
module mandel_csa #(parameter int N = 4, W = 208, K = 0) (
    input  logic [N-1:0][W-1:0] r,
    output logic [W-1:0]        s, c
);
    if (N == 2) begin : g_end
        assign s = r[0];
        assign c = r[1];
    end else begin : g_level
        localparam int G = N / 3, M = N - G;
        function automatic logic [M-1:0][W-1:0] level(input logic [N-1:0][W-1:0] r);
            logic [W-1:0] a, b, d, maj;
            for (int g = 0; g < G; g++) begin
                a = r[3*g]; b = r[3*g+1]; d = r[3*g+2];
                maj = (a & b) | (a & d) | (b & d);
                level[2*g]   = a ^ b ^ d;
                level[2*g+1] = {maj[W-2:0], 1'(g < K)};
            end
            for (int i = 3 * G; i < N; i++) level[i-G] = r[i];
        endfunction
        wire [M-1:0][W-1:0] q = level(r);
        mandel_csa #(.N(M), .W(W), .K(K > G ? K - G : 0)) u_next (.r(q), .s, .c);
    end
endmodule

// ---------------------------------------------------------------------------------------------
// Square of a signed number of W+1 bits as two rows modulo 2^(2W). Two clocks: limb products, carry-save sum.
// ---------------------------------------------------------------------------------------------
module mandel_square #(parameter int LIMBS = 4, localparam int LB = mandel_pkg::LB, W = LB * LIMBS) (
    input  logic           clk,
    input  logic [W:0]     a,
    output logic [2*W-1:0] s, c
);
    localparam int ROWS = LIMBS == 2 ? 2 : 4;
    logic [LIMBS-1:0][LB:0] l;                          // limbs, the top one signed, the others with a zero in front
    for (genvar i = 0; i < LIMBS; i++) begin : g_limb
        assign l[i] = (i == LIMBS - 1) ? a[W -: LB+1] : {1'b0, a[LB*i +: LB]};
    end
    // Row 0 holds the squares. The mixed products count twice and fit behind one another in up to three rows:
    // (0,1) (0,3) / (0,2) (1,3) / (1,2) (2,3)
    localparam int PB = 2 * LB + 2;
    logic [15:0][PB-1:0]  p;                            // product i, j at 4 * i + j
    for (genvar i = 0; i < 4; i++) begin : g_i
        for (genvar j = 0; j < 4; j++) begin : g_j
            if (j >= i && j < LIMBS) begin : g_mul
                logic signed [PB-1:0] m;
                always_ff @(posedge clk) m <= $signed(l[i]) * $signed(l[j]);
                assign p[4*i+j] = m;
            end else begin : g_none
                assign p[4*i+j] = '0;
            end
        end
    end
    // product k of p as a number of 2W bits, unsigned or signed
    function automatic logic [2*W-1:0] u(input logic [15:0][PB-1:0] p, input int k);
        u = (2*W)'(p[k]);
    endfunction
    function automatic logic [2*W-1:0] t(input logic [15:0][PB-1:0] p, input int k);
        t = (2*W)'($signed(p[k]));
    endfunction
    logic [3:0][2*W-1:0] r;
    logic [2*W-1:0]      s1, c1;
    assign r[0] = u(p, 0) | u(p, 5) << 2*LB | u(p, 10) << 4*LB | u(p, 15) << 6*LB;
    if (LIMBS == 2) begin : g_rows
        assign r[3:1] = {(4*W)'(0), t(p, 1) << LB+1};
    end else if (LIMBS == 3) begin : g_rows
        assign r[3:1] = {t(p, 6) << 3*LB+1, t(p, 2) << 2*LB+1, u(p, 1) << LB+1};
    end else begin : g_rows
        assign r[3:1] = {u(p, 6) << 3*LB+1 | t(p, 11) << 5*LB+1, u(p, 2) << 2*LB+1 | t(p, 7) << 4*LB+1, u(p, 1) << LB+1 | t(p, 3) << 3*LB+1};
    end
    mandel_csa #(.N(ROWS), .W(2*W)) u_csa (.r(r[ROWS-1:0]), .s(s1), .c(c1));
    always_ff @(posedge clk) begin s <= s1; c <= c1; end
endmodule

// a + b in two clocks, half the carry chain in each
module mandel_add #(parameter int W = 208) (
    input  logic         clk,
    input  logic [W-1:0] a, b,
    output logic [W-1:0] y
);
    localparam int H = W / 2;
    logic [H:0]     lo;
    logic [W-H-1:0] ah, bh;
    always_ff @(posedge clk) begin
        lo <= {1'b0, a[H-1:0]} + {1'b0, b[H-1:0]};
        ah <= a[W-1:H]; bh <= b[W-1:H];
        y  <= {ah + bh + (W-H)'(lo[H]), lo[H-1:0]};
    end
endmodule

// ---------------------------------------------------------------------------------------------
// Iteration unit: a loop of nine stages with a pixel in each. The number behind a name is the stage.
// A pixel that is finished while the result register is full goes round unchanged until there is room.
// ---------------------------------------------------------------------------------------------
module mandel_unit import mandel_pkg::*; #(parameter int LIMBS = 4, localparam int W = LB * LIMBS) (
    input  logic          clk, rst,
    input  logic          julia,
    input  logic [W-1:0]  jx, jy,
    input  logic [23:0]   limit,
    input  logic          p_valid,                      // next pixel
    output logic          p_take,
    output logic          p_free,                       // a slot is empty, it comes by within nine clocks
    input  logic [W-1:0]  p_x, p_y,
    input  logic [11:0]   p_px, p_py,
    output logic          r_valid,                      // result
    input  logic          r_take,
    output res_t          r_data
);
    localparam int FR = W - IB, S = 8;
    logic [S:0]        v;                               // slot in use
    logic [S:0]        fin;                             // finished, waiting for the result register
    logic [S:0][23:0]  pos, n;                          // {py, px}; iteration count
    logic [S:0][1:0]   kind;
    logic [S:0][21:0]  mag;
    logic [S:0][W-1:0] cx, cy, sx, sy;                  // c and the saved z of the pixel
    logic [2:0][W-1:0] x, y;
    logic              save0;                           // z is to be saved in this round
    logic [S:1][23:0]  n1;                              // n + 1
    logic [S:2]        save;                            // for the next round
    logic              eqx1, eqy1, zero1, lim1;
    logic [7:2]        lim, cyc;
    logic [W-1:0]      xn7, yn7, xn8, yn8;
    logic [W:0]        sum2;
    logic [2*W-1:0]    xs, xc, ys, yc, zs, zc, rs_x, rc_x, rs_y, rc_y, rs_m, rc_m;
    logic [2*W-1:0]    ax5, bx5, ay5, by5, am5, bm5, fx7, fy7, m7;

    // stages 0 to 2: x + y; 2 to 4: the squares of x, y and x + y
    mandel_add #(.W(W+1)) u_sum (.clk, .a({x[0][W-1], x[0]}), .b({y[0][W-1], y[0]}), .y(sum2));
    mandel_square #(.LIMBS(LIMBS)) u_xx (.clk, .a({x[2][W-1], x[2]}), .s(xs), .c(xc));
    mandel_square #(.LIMBS(LIMBS)) u_yy (.clk, .a({y[2][W-1], y[2]}), .s(ys), .c(yc));
    mandel_square #(.LIMBS(LIMBS)) u_ss (.clk, .a(sum2),              .s(zs), .c(zc));
    // stage 5: x^2 - y^2 + cx, (x+y)^2 - x^2 - y^2 + cy and x^2 + y^2 as two rows each; -a = ~a + 1
    mandel_csa #(.N(5), .W(2*W), .K(2)) u_cx (.r({(2*W)'(cx[4]) << FR, ~yc, ~ys, xc, xs}), .s(rs_x), .c(rc_x));
    mandel_csa #(.N(7), .W(2*W), .K(4)) u_cy (.r({(2*W)'(cy[4]) << FR, ~yc, ~ys, ~xc, ~xs, zc, zs}), .s(rs_y), .c(rc_y));
    mandel_csa #(.N(4), .W(2*W))        u_cm (.r({yc, ys, xc, xs}), .s(rs_m), .c(rc_m));
    // stage 7
    mandel_add #(.W(2*W)) u_ax (.clk, .a(ax5), .b(bx5), .y(fx7));
    mandel_add #(.W(2*W)) u_ay (.clk, .a(ay5), .b(by5), .y(fy7));
    mandel_add #(.W(2*W)) u_am (.clk, .a(am5), .b(bm5), .y(m7));
    assign xn7 = fx7[FR +: W];
    assign yn7 = fy7[FR +: W];

    // stage 7: finished?
    wire        esc7  = |m7[2*W-1 : 2*FR+8];
    wire        fin8  = fin[7] || esc7 || lim[7] || cyc[7];
    wire [1:0]  kind8 = fin[7] ? kind[7] : esc7 ? 2'd0 : lim[7] ? 2'd1 : 2'd2;
    wire [21:0] mag8  = fin[7] ? mag[7] : m7[2*W-1 -: 22];
    wire room  = !r_valid || r_take;
    wire free8 = !v[S] || (fin[S] && room);
    assign p_take = free8 && p_valid;
    assign p_free = !(&v);
    always_ff @(posedge clk) begin
        // travelling with the pixel; stage 0 gets the pixel back from stage 8 or a new one
        v    <= {v[S-1:0], free8 ? p_valid : 1'b1};
        fin  <= {fin8, fin[S-2:0], fin[S] && !free8};
        pos  <= {pos[S-1:0], free8 ? {p_py, p_px} : pos[S]};
        n    <= {n[S-1:0], free8 ? 24'd0 : fin[S] ? n[S] : n1[S]};
        kind <= {kind8, kind[S-2:0], kind[S]};
        mag  <= {mag8, mag[S-2:0], mag[S]};
        cx   <= {cx[S-1:0], !free8 ? cx[S] : julia ? jx : p_x};
        cy   <= {cy[S-1:0], !free8 ? cy[S] : julia ? jy : p_y};
        sx   <= {sx[S-1:1], save0 ? x[0] : sx[0], sx[S]};
        sy   <= {sy[S-1:1], save0 ? y[0] : sy[0], sy[S]};
        x    <= {x[1:0], !free8 ? xn8 : julia ? p_x : W'(0)};
        y    <= {y[1:0], !free8 ? yn8 : julia ? p_y : W'(0)};
        save0 <= free8 || save[S];
        ax5 <= rs_x; bx5 <= rc_x; ay5 <= rs_y; by5 <= rc_y; am5 <= rs_m; bm5 <= rc_m;
        // the count, the limit, the comparison with the saved value
        n1 <= {n1[S-1:1], n[0] + 24'd1};
        save <= {save[S-1:2], (n1[1] & n[1]) == '0};            // n + 1 is a power of two
        lim1 <= (n[0] == limit); zero1 <= (n[0] == '0);
        eqx1 <= (x[0] == sx[0]);     eqy1 <= (y[0] == sy[0]);
        lim[7:2] <= {lim[6:2], lim1};
        cyc[7:2] <= {cyc[6:2], eqx1 && eqy1 && !zero1};
        xn8 <= xn7; yn8 <= yn7;
        // result register
        if (room) begin
            r_valid <= v[S] && fin[S];
            r_data  <= {pos[S], kind[S], n[S], mag[S]};
        end
        if (rst) begin r_valid <= 1'b0; v <= '0; end
    end
endmodule

// ---------------------------------------------------------------------------------------------
// Buffer of two entries between two places of a chain; both handshakes come from registers
// ---------------------------------------------------------------------------------------------
module mandel_skid #(parameter int W = 8) (
    input  logic         clk, rst,
    input  logic         i_valid,
    output logic         i_ready,
    input  logic [W-1:0] i_data,
    output logic         o_valid,
    input  logic         o_take,
    output logic [W-1:0] o_data
);
    logic         v1;
    logic [W-1:0] d1;
    assign i_ready = !v1;
    always_ff @(posedge clk) begin
        if (!o_valid || o_take) begin
            o_valid <= v1 || i_valid;
            o_data  <= v1 ? d1 : i_data;
            v1      <= 1'b0;
        end else if (i_valid && !v1) begin
            v1 <= 1'b1;
        end
        if (!v1) d1 <= i_data;
        if (rst) begin o_valid <= 1'b0; v1 <= 1'b0; end
    end
endmodule

// ---------------------------------------------------------------------------------------------
// log2(1 + i / 1024), 12 fraction bits, rounded; clocked read
// ---------------------------------------------------------------------------------------------
module mandel_log (
    input  logic        clk, en,
    input  logic [9:0]  i,
    output logic [11:0] y
);
    logic [11:0] rom [0:1023];
    logic [63:0] v;
    logic [16:0] l;
    // squaring a number in 1 .. 2 doubles its logarithm: one bit of the result per step
    initial for (int k = 0; k < 1024; k++) begin
        v = 64'(1024 + k) << 21;                        // 31 fraction bits
        l = '0;
        for (int b = 0; b < 17; b++) begin
            v = (v * v) >> 31;
            l = {l[15:0], v[32]};
            if (v[32]) v = v >> 1;
        end
        rom[k] = 12'((l + 17'd16) >> 5);
    end
    always_ff @(posedge clk) if (en) y <= rom[i];
endmodule

// ---------------------------------------------------------------------------------------------
// Colour of a result, ten clocks, moves on when en is high
// ---------------------------------------------------------------------------------------------
module mandel_colour import mandel_pkg::*; (
    input  logic        clk, rst, en,
    input  logic        pal_we,
    input  logic [9:0]  pal_addr,
    input  logic [23:0] pal_data,
    input  logic [15:0] density,
    input  logic [17:0] offset,
    input  logic [23:0] rgb_in,
    input  logic        i_valid, i_last,
    input  res_t        i_data,
    output logic        o_valid, o_last,
    output res_t        o_data,
    output logic [23:0] o_rgb
);
    localparam int D = 10;
    logic [D:1] v, last;
    res_t [D:1] d;
    always_ff @(posedge clk) begin
        if (en) begin
            v <= {v[D-1:1], i_valid}; last <= {last[D-1:1], i_last}; d <= {d[D-1:1], i_data};
        end
        if (rst) v <= '0;
    end
    assign {o_valid, o_last, o_data} = {v[D], last[D], d[D]};

    // log2 |z|^2 = 8 + e + log2(mantissa); an escaped |z|^2 has its leading one at bit 10 .. 21 of mag
    logic [3:0]  e, e1, e2;
    logic [9:0]  f1, f3;
    logic [11:0] la2, lb4;
    logic        two3, two4;
    wire  [21:0] mag = i_data.mag;
    always_comb begin
        e = '0;
        for (int i = 1; i < 12; i++) if (mag[10+i]) e = 4'(i);
    end
    wire [21:0] nrm = mag >> e;
    wire [16:0] l2 = {5'd8 + 5'(e2), la2};              // 8 .. 20
    mandel_log u_la (.clk, .en, .i(f1), .y(la2));
    mandel_log u_lb (.clk, .en, .i(f3), .y(lb4));
    // nu, palette position
    wire  signed [37:0] nu4 = $signed({2'b00, d[4].n, 12'd0}) + 38'sd4096 - $signed({25'd0, two4, lb4});
    logic [33:0]        nu5;
    logic [32:0]        pl6, ph6;
    logic [17:0]        pos7;
    wire  [33:0]        prod6 = 34'(pl6) + {ph6[16:0], 17'd0};
    // palette: even and odd entries apart, so that two neighbours are read together
    logic [23:0]        even [0:511], odd [0:511];
    logic [23:0]        qe8, qo8, a8, b8;
    logic               sw8;
    logic [7:0]         fr8;
    wire  [8:0]         ae7 = pos7[17:9] + 9'(pos7[8]);
    assign a8 = sw8 ? qo8 : qe8;
    assign b8 = sw8 ? qe8 : qo8;
    logic [2:0][7:0]         a9;
    logic signed [2:0][17:0] p9;
    always_ff @(posedge clk) begin
        if (pal_we && !pal_addr[0]) even[pal_addr[9:1]] <= pal_data;
        if (pal_we &&  pal_addr[0]) odd[pal_addr[9:1]]  <= pal_data;
        if (en) begin
            e1 <= e; f1 <= nrm[9:0]; e2 <= e1;
            two3 <= l2[16]; f3 <= l2[16] ? l2[15:6] : l2[14:5]; two4 <= two3;
            nu5 <= nu4[37] ? '0 : nu4[33:0];
            pl6 <= nu5[16:0] * density; ph6 <= nu5[33:17] * density;
            pos7 <= prod6[33:16] + offset;
            qe8 <= even[ae7]; qo8 <= odd[pos7[17:9]]; sw8 <= pos7[8]; fr8 <= pos7[7:0];
            for (int k = 0; k < 3; k++) begin
                a9[k] <= a8[8*k +: 8];
                p9[k] <= $signed({1'b0, b8[8*k +: 8]} - {1'b0, a8[8*k +: 8]}) * $signed({1'b0, fr8});
                o_rgb[8*k +: 8] <= (d[9].kind != '0) ? rgb_in[8*k +: 8] : 8'(a9[k] + 8'((p9[k] + 18'd128) >> 8));
            end
        end
    end
endmodule

// ---------------------------------------------------------------------------------------------
module mandelbrot import mandel_pkg::*; #(
    parameter int LIMBS = 4,
    parameter int UNITS = 30
) (
    input  logic        clk,
    input  logic        rst,                            // synchronous, stops a frame at once, start is ignored
    input  logic        cfg_we,
    input  logic [10:0] cfg_addr,
    input  logic [31:0] cfg_data,
    input  logic        start,
    output logic        busy,
    output logic        out_valid,
    input  logic        out_ready,
    output logic [11:0] out_x,
    output logic [11:0] out_y,
    output logic [1:0]  out_kind,
    output logic [23:0] out_iter,
    output logic [23:0] out_rgb,
    output logic        out_last
);
    localparam int W = LB * LIMBS, PW = 2 * W + 25, RW = $bits(res_t);

    // --- registers: as written, and as used by the frame ---
    typedef struct packed {
        logic              julia;
        logic [23:0]       rgb_in;
        logic [15:0]       density;
        logic [17:0]       offset;
        logic [11:0]       ymax, xmax;
        logic [23:0]       limit;
    } cfg_t;
    cfg_t              cfg, use_q;
    logic [7:0][W-1:0] co, use_co;                      // the coordinates
    wire  go = start && !busy;
    always_ff @(posedge clk) begin
        if (cfg_we && !cfg_addr[10]) begin
            case (cfg_addr[9:0])
                10'h20:  cfg.limit <= cfg_data[23:0];
                10'h21:  {cfg.ymax, cfg.xmax} <= cfg_data[23:0];
                10'h22:  cfg.offset <= cfg_data[17:0];
                10'h23:  cfg.density <= cfg_data[15:0];
                10'h24:  {cfg.julia, cfg.rgb_in} <= cfg_data[24:0];
                default: ;
            endcase
        end
        if (go) begin use_q <= cfg; use_co <= co; end
    end
    for (genvar r = 0; r < 8; r++) begin : g_co
        for (genvar b = 0; b < W; b++) begin : g_bit
            always_ff @(posedge clk) if (cfg_we && cfg_addr == 11'(4 * r + b / 32)) co[r][b] <= cfg_data[b % 32];
        end
    end

    // --- scan: the point of every pixel by repeated addition ---
    logic         scan, first;
    logic [11:0]  px, py;
    logic [W-1:0] cur_x, cur_y, row_x, row_y;
    logic         push;
    wire          eol = (px == use_q.xmax);
    wire  [W-1:0] nrow_x = row_x + use_co[4], nrow_y = row_y + use_co[5];
    always_ff @(posedge clk) begin
        if (go) begin scan <= 1'b1; first <= 1'b1; px <= '0; py <= '0; end
        if (first) begin
            first <= 1'b0;
            cur_x <= use_co[0]; cur_y <= use_co[1]; row_x <= use_co[0]; row_y <= use_co[1];
        end
        if (push) begin
            px <= eol ? '0 : px + 1'b1;
            if (eol) begin
                py <= py + 1'b1; row_x <= nrow_x; row_y <= nrow_y;
                if (py == use_q.ymax) scan <= 1'b0;
            end
            cur_x <= eol ? nrow_x : cur_x + use_co[2];
            cur_y <= eol ? nrow_y : cur_y + use_co[3];
        end
        if (rst) begin scan <= 1'b0; first <= 1'b0; end
    end

    // --- units between two chains: pixels pass until a unit has a free slot, results are collected on the way out ---
    // Behind the last pixel of the scan the pixel chain is closed to a ring: what has found no slot starts again at the first unit,
    // marked by the top bit, and now stops at the first unit with an empty slot until that slot comes by.
    logic [UNITS:0]           pv, pr, qv, qr;           // link i leads to place i
    logic [UNITS:0][PW-1:0]   pd;
    logic [UNITS:0][RW-1:0]   qd;
    logic                     waits;                    // a pixel stands at the last place
    wire                      again = !scan && waits;   // without it the ring gets the resting scan values, so an empty ring is still
    assign pv[0] = again ? pv[UNITS] : scan && !first;
    assign pd[0] = again ? {1'b1, pd[UNITS][PW-2:0]} : {1'b0, py, px, cur_y, cur_x};
    assign push  = scan && !first && pr[0];
    assign pr[UNITS] = !scan && pr[0];                  // during the scan the last place waits for its unit
    assign qv[0] = 1'b0;
    assign qd[0] = '0;
    for (genvar i = 0; i < UNITS; i++) begin : g_unit
        logic          hv, take, free, stay, rv, rtake, qi;
        logic [PW-1:0] h;
        res_t          rd;
        mandel_skid #(.W(PW)) u_in (.clk, .rst, .i_valid(pv[i]), .i_ready(pr[i]), .i_data(pd[i]),
                                    .o_valid(hv), .o_take(take || pr[i+1] && !stay), .o_data(h));
        if (i == UNITS - 1) begin : g_last
            assign waits = hv;
        end
        assign stay = h[PW-1] && free;
        assign pv[i+1] = hv && !take && !stay;
        assign pd[i+1] = h;
        mandel_unit #(.LIMBS(LIMBS)) u_iter (
            .clk, .rst, .julia(use_q.julia), .jx(use_co[6]), .jy(use_co[7]), .limit(use_q.limit),
            .p_valid(hv), .p_take(take), .p_free(free), .p_x(h[W-1:0]), .p_y(h[2*W-1:W]), .p_px(h[2*W +: 12]), .p_py(h[2*W+12 +: 12]),
            .r_valid(rv), .r_take(rtake), .r_data(rd));
        assign rtake = rv && qi && !qv[i];              // results from further up go first
        assign qr[i] = qi;
        mandel_skid #(.W(RW)) u_out (.clk, .rst, .i_valid(qv[i] || rv), .i_ready(qi), .i_data(qv[i] ? qd[i] : rd),
                                     .o_valid(qv[i+1]), .o_take(qr[i+1]), .o_data(qd[i+1]));
    end

    // --- colour, end of the frame ---
    logic [12:0] flying;                            // pixels between scan and colour
    res_t        od;
    wire         en   = !out_valid || out_ready;
    wire         pull = qv[UNITS] && en;
    assign qr[UNITS] = en;
    mandel_colour u_col (
        .clk, .rst, .en, .pal_we(cfg_we && cfg_addr[10]), .pal_addr(cfg_addr[9:0]), .pal_data(cfg_data[23:0]),
        .density(use_q.density), .offset(use_q.offset), .rgb_in(use_q.rgb_in),
        .i_valid(qv[UNITS]), .i_last(!scan && flying == 13'd1), .i_data(qd[UNITS]),
        .o_valid(out_valid), .o_last(out_last), .o_data(od), .o_rgb(out_rgb));
    assign out_x = od.px;
    assign out_y = od.py;
    assign out_kind = od.kind;
    assign out_iter = od.n;
    always_ff @(posedge clk) begin
        flying <= flying + 13'(push) - 13'(pull);
        if (go) busy <= 1'b1;
        else if (out_valid && out_ready && out_last) busy <= 1'b0;
        if (rst) begin busy <= 1'b0; flying <= '0; end
    end
endmodule
