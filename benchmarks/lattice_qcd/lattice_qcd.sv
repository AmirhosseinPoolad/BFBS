// lattice_qcd: Wilson fermion hopping term on a four-dimensional lattice, a line of LX sites per clock, with a Jacobi solver loop.
//
// One sweep computes for every site s of the periodic lattice LX x LY x LZ x LT
//     x'(s) = b(s) + kappa * D x(s)
//     D x(s) = sum over mu = x, y, z, t of  (1 - G_mu) U_mu(s) x(s + mu)  +  (1 + G_mu) U_mu(s - mu)^H x(s - mu)
//   x, b: spinor fields (4 spins x 3 colours, complex); U: gauge field, a 3 x 3 complex matrix for each site and direction.
//   With dagger = 1 the signs in front of G_mu change places, which gives the adjoint of D.
// A run makes 0 to 65535 sweeps, each on the result of the one before: the Jacobi iteration for (1 - kappa D) x = b. One sweep
//   with b = x and -kappa applies the Wilson matrix itself, one with b = 0 and kappa = 1 is D alone. The unit does not test for
//   convergence. Antiperiodic boundaries are made by the host, by negating the links that cross them.
//
// Gamma matrices (DeGrand-Rossi basis; the upper right 2 x 2 block, rows separated by semicolons; the lower left block is its
//   adjoint, the others are 0):  G_x = 0 i; i 0    G_y = 0 -1; 1 0    G_z = i 0; 0 -i    G_t = 1 0; 0 1
//
// Host port (one complex number per clock, {imaginary, real}, IEEE binary32 each)
//   site = x + LX * (y + LY * (z + LZ * t))
//   wr_valid/wr_ready  wr_sel 0: x, 1: b, 2: x and b, 3: links. wr_word = 3 * spin + colour (0..11) for the spinors,
//                      9 * mu + 3 * row + column (0..35) for the links; other values write nothing.
//   rd_valid/rd_ready  reads x; rd_word 0..11 as for writing. The value comes with rd_dvalid 5 clocks later and cannot be stalled.
//                      It is the one before a write taken in the same clock.
//   start              taken when busy = 0, together with sweeps, kappa and dagger. A write or read taken in the same clock comes
//                      before the run.
//   busy, done         busy is high from the clock after start to the end of the run. done is high for one clock, the first after
//                      the run; with sweeps = 0 that is the clock after start, and x stays as it is.
//   wr_ready and rd_ready are the inverse of busy.
// Rate: a sweep takes LY * LZ * LT + 43 clocks; the 43 clocks empty the pipeline, as the next sweep reads what this one writes.
// Reset (rst): synchronous, active high, one clock is enough. It ends a run without done and drops reads under way. After it x has
//   to be written again; b and the links are kept.
//
// Arithmetic: binary32, round to nearest even. Subnormal operands and results are taken as zero with their sign. Infinities and
//   NaN follow IEEE 754, every NaN result is 7fc00000. The order of the additions is fixed (see lq_row and lq_site), so results can
//   be reproduced bit by bit.
//
// Parameters: LX (sites per clock, default 4: 2400 multipliers) 2 or more, LY 8 or more, LZ 4 or more, LT 8 or more; all powers of two.
// Memories: x has two buffers, read and written in turn, each in 8 banks with bank = (y + 2 z + 3 t) mod 8. A line of sites in x is
//   one address, and the line and its neighbours in y, z and t lie in 7 different banks, also across the boundaries. The links of
//   y, z and t are split by the lowest bit of their own coordinate, so U(s) and U(s - mu) are read together.

// ------------------------------------------------------------------------- binary32 product, 3 clocks
module lq_fmul (
    input  logic        clk,
    input  logic [31:0] a, b,
    output logic [31:0] p
);
    typedef struct packed {
        logic              s, zero, inf, nan;
        logic signed [9:0] e;
        logic [47:0]       m;
    } product_t;
    typedef struct packed {
        logic              s, zero, inf, nan;
        logic signed [9:0] e;
        logic [22:0]       f;
        logic              up;                      // round up
    } rounding_t;
    product_t  n1, r1;
    rounding_t n2, r2;
    logic [31:0] n3;
    logic        a0, b0, ax, bx;
    logic [9:0]  er;
    logic [22:0] fr;
    always_comb begin                               // 1: multiply; exponent 0 is zero, 255 infinity or NaN
        a0 = (a[30:23] == 8'd0);
        b0 = (b[30:23] == 8'd0);
        ax = (a[30:23] == 8'd255);
        bx = (b[30:23] == 8'd255);
        n1.s    = a[31] ^ b[31];
        n1.zero = a0 || b0;
        n1.inf  = ax || bx;
        n1.nan  = (ax && a[22:0] != 0) || (bx && b[22:0] != 0) || (ax && b0) || (bx && a0);
        n1.e    = {2'b00, a[30:23]} + {2'b00, b[30:23]} - 10'd127;
        n1.m    = 48'($signed({2'b01, a[22:0]}) * $signed({2'b01, b[22:0]}));
    end
    always_comb begin                               // 2: normalise by one place, decide the rounding
        {n2.s, n2.zero, n2.inf, n2.nan} = {r1.s, r1.zero, r1.inf, r1.nan};
        n2.e  = r1.e + {9'd0, r1.m[47]};
        n2.f  = r1.m[47] ? r1.m[46:24] : r1.m[45:23];
        n2.up = r1.m[47] ? r1.m[23] && (r1.m[24] || r1.m[22:0] != 0) : r1.m[22] && (r1.m[23] || r1.m[21:0] != 0);
    end
    always_comb begin                               // 3: round; the carry may go into the exponent
        {er, fr} = {r2.e, r2.f} + {32'd0, r2.up};
        if (r2.nan)                             n3 = 32'h7fc0_0000;
        else if (r2.inf)                        n3 = {r2.s, 8'hff, 23'd0};
        else if (r2.zero || $signed(er) < 1)    n3 = {r2.s, 31'd0};
        else if ($signed(er) > 254)             n3 = {r2.s, 8'hff, 23'd0};
        else                                    n3 = {r2.s, er[7:0], fr};
    end
    always_ff @(posedge clk) begin
        r1 <= n1;
        r2 <= n2;
        p  <= n3;
    end
endmodule


// ------------------------------------------------------------------------- binary32 sum, 4 clocks
module lq_fadd (
    input  logic        clk,
    input  logic [31:0] a, b,
    output logic [31:0] s
);
    typedef struct packed {
        logic        s, sub, inf, nan;
        logic [7:0]  e, d;                          // exponent, places to align
        logic [23:0] g, l;                          // significand of the operand with the greater and the lesser magnitude
    } operands_t;
    typedef struct packed {
        logic        s, inf, nan;
        logic [7:0]  e;
        logic [27:0] m;                             // carry, 24 bits, 3 bits behind the last place
    } sum_t;
    typedef struct packed {
        logic              s, zero, inf, nan;
        logic signed [9:0] e;
        logic [22:0]       f;
        logic              up;                      // round up
    } rounding_t;
    operands_t n1, r1;
    sum_t      n2, r2;
    rounding_t n3, r3;
    logic [31:0] g, l, n4;
    logic [26:0] shifted, lost, l_al;
    logic [4:0]  lz;
    logic [27:0] m;
    logic [9:0]  er;
    logic [22:0] fr;
    always_comb begin                               // 1: greater magnitude first; exponent 0 is zero
        {g, l} = (a[30:0] >= b[30:0]) ? {a, b} : {b, a};
        n1.s   = g[31] && (g[30:23] != 0 || l[31]);             // two zeros: negative only if both are
        n1.sub = a[31] ^ b[31];
        n1.inf = (g[30:23] == 8'd255);
        n1.nan = (g[30:23] == 8'd255) && (g[22:0] != 0 || (l[30:23] == 8'd255 && (a[31] ^ b[31])));
        n1.e   = g[30:23];
        n1.d   = g[30:23] - l[30:23];
        n1.g   = (g[30:23] == 0) ? 24'd0 : {1'b1, g[22:0]};
        n1.l   = (l[30:23] == 0) ? 24'd0 : {1'b1, l[22:0]};
    end
    always_comb begin                               // 2: align, add or subtract
        shifted = {r1.l, 3'd0} >> r1.d[4:0];
        lost    = {r1.l, 3'd0} & ~(27'h7ff_ffff << r1.d[4:0]);
        l_al    = (r1.d > 8'd26) ? {26'd0, r1.l != 0} : {shifted[26:1], shifted[0] || lost != 0};
        {n2.s, n2.inf, n2.nan, n2.e} = {r1.s, r1.inf, r1.nan, r1.e};
        n2.m    = r1.sub ? {1'b0, r1.g, 3'd0} - {1'b0, l_al} : {1'b0, r1.g, 3'd0} + {1'b0, l_al};
    end
    always_comb begin                               // 3: normalise by 16, 8, 4, 2 and 1 places, decide the rounding
        m = r2.m;
        lz[4] = (m[27:12] == 0);
        if (lz[4]) m = {m[11:0], 16'd0};
        lz[3] = (m[27:20] == 0);
        if (lz[3]) m = {m[19:0], 8'd0};
        lz[2] = (m[27:24] == 0);
        if (lz[2]) m = {m[23:0], 4'd0};
        lz[1] = (m[27:26] == 0);
        if (lz[1]) m = {m[25:0], 2'd0};
        lz[0] = !m[27];
        if (lz[0]) m = {m[26:0], 1'b0};
        {n3.inf, n3.nan} = {r2.inf, r2.nan};
        n3.zero = !m[27];
        n3.s    = r2.s && (m[27] || r2.e == 0);                 // x - x is +0
        n3.e    = {2'b00, r2.e} + 10'd1 - {5'd0, lz};
        n3.f    = m[26:4];
        n3.up   = m[3] && (m[4] || m[2:0] != 0);
    end
    always_comb begin                               // 4: round; the carry may go into the exponent
        {er, fr} = {r3.e, r3.f} + {32'd0, r3.up};
        if (r3.nan)                             n4 = 32'h7fc0_0000;
        else if (r3.inf)                        n4 = {r3.s, 8'hff, 23'd0};
        else if (r3.zero || $signed(er) < 1)    n4 = {r3.s, 31'd0};
        else if ($signed(er) > 254)             n4 = {r3.s, 8'hff, 23'd0};
        else                                    n4 = {r3.s, er[7:0], fr};
    end
    always_ff @(posedge clk) begin
        r1 <= n1;
        r2 <= n2;
        r3 <= n3;
        s  <= n4;
    end
endmodule


// ------------------------------------------------------------------------- delay line
module lq_delay #(parameter int W = 32, N = 4) (
    input  logic         clk,
    input  logic [W-1:0] d,
    output logic [W-1:0] q
);
    logic [N-1:0][W-1:0] r;
    always_ff @(posedge clk) r <= (N*W)'({r, d});
    assign q = r[N-1];
endmodule


// ------------------------------------------------------------------------- row of a matrix times a vector, 15 clocks
// (u0 v0 + u1 v1) + u2 v2; each complex product is  re: ur vr - ui vi,  im: ur vi + ui vr;  CONJ = 1 takes -ui for ui
module lq_row #(parameter bit CONJ = 1'b0) (
    input  logic             clk,
    input  logic [2:0][63:0] u, v,
    output logic [63:0]      y
);
    logic [2:0][63:0] c;
    logic [63:0]      c01, c2d;
    for (genvar k = 0; k < 3; k++) begin : g_c
        logic [31:0] rr, ii, ri, ir;
        lq_fmul u_rr (.clk(clk), .a(u[k][31:0]),  .b(v[k][31:0]),  .p(rr));
        lq_fmul u_ii (.clk(clk), .a(u[k][63:32]), .b(v[k][63:32]), .p(ii));
        lq_fmul u_ri (.clk(clk), .a(u[k][31:0]),  .b(v[k][63:32]), .p(ri));
        lq_fmul u_ir (.clk(clk), .a(u[k][63:32]), .b(v[k][31:0]),  .p(ir));
        lq_fadd u_re (.clk(clk), .a(rr), .b({ii[31] ^ !CONJ, ii[30:0]}), .s(c[k][31:0]));
        lq_fadd u_im (.clk(clk), .a(ri), .b({ir[31] ^ CONJ, ir[30:0]}),  .s(c[k][63:32]));
    end
    lq_delay #(.W(64), .N(4)) u_d (.clk(clk), .d(c[2]), .q(c2d));
    for (genvar i = 0; i < 2; i++) begin : g_s
        lq_fadd u_01 (.clk(clk), .a(c[0][32*i +: 32]), .b(c[1][32*i +: 32]), .s(c01[32*i +: 32]));
        lq_fadd u_2  (.clk(clk), .a(c01[32*i +: 32]),  .b(c2d[32*i +: 32]),  .s(y[32*i +: 32]));
    end
endmodule


// ------------------------------------------------------------------------- one of the eight directions, 19 clocks
// (1 -+ G) U psi: two spins are formed, multiplied by the link (which comes 4 clocks after psi), the other two follow from them
module lq_dir #(parameter int MU = 0, parameter bit BACK = 1'b0) (
    input  logic              clk,
    input  logic              minus,                // 1 - G, else 1 + G
    input  logic [11:0][63:0] psi,
    input  logic [8:0][63:0]  u,                    // [3 * row + column]
    output logic [11:0][63:0] y
);
    // the element of G in the row of spin 0 and of spin 1 is i^PH, in the column of the partner
    localparam logic [1:0] PH0 = (MU == 0) ? 2'd1 : (MU == 1) ? 2'd2 : (MU == 2) ? 2'd1 : 2'd0;
    localparam logic [1:0] PH1 = (MU == 0) ? 2'd1 : (MU == 1) ? 2'd0 : (MU == 2) ? 2'd3 : 2'd0;

    function automatic logic [63:0] turn(input logic [63:0] c, input logic [1:0] ph);      // c * i^ph
        case (ph)
            2'd0:    turn = c;
            2'd1:    turn = {c[31:0], !c[63], c[62:32]};
            2'd2:    turn = {!c[63], c[62:32], !c[31], c[30:0]};
            default: turn = {!c[31], c[30:0], c[63:32]};
        endcase
    endfunction

    for (genvar a = 0; a < 2; a++) begin : g_a
        localparam logic [1:0] PH = (a == 0) ? PH0 : PH1;
        localparam int PARTNER = (MU < 2) ? 3 - a : 2 + a;
        logic [2:0][63:0] h, up;
        for (genvar c = 0; c < 3; c++) begin : g_col
            logic [63:0]      own, q, w;
            logic [2:0][63:0] row;
            assign own = psi[3*a + c];
            assign q   = turn(psi[3*PARTNER + c], PH);
            lq_fadd u_re (.clk(clk), .a(own[31:0]),  .b({q[31] ^ minus, q[30:0]}),  .s(h[c][31:0]));
            lq_fadd u_im (.clk(clk), .a(own[63:32]), .b({q[63] ^ minus, q[62:32]}), .s(h[c][63:32]));
            for (genvar k = 0; k < 3; k++) begin : g_k
                assign row[k] = BACK ? u[3*k + c] : u[3*c + k];
            end
            lq_row #(.CONJ(BACK)) u_row (.clk(clk), .u(row), .v(h), .y(up[c]));
            assign w = turn(up[c], 2'd0 - PH);
            assign y[3*a + c]       = up[c];
            assign y[3*PARTNER + c] = {w[63] ^ minus, w[62:32], w[31] ^ minus, w[30:0]};
        end
    end
endmodule


// ------------------------------------------------------------------------- one site, 38 clocks
// b + kappa * (((x+ + x-) + (y+ + y-)) + ((z+ + z-) + (t+ + t-)));  the links come 4, b comes 34 clocks after the spinors
module lq_site (
    input  logic                   clk,
    input  logic                   dagger,
    input  logic [31:0]            kappa,
    input  logic [7:0][11:0][63:0] nb,              // neighbours x+ x- y+ y- z+ z- t+ t-, x+ at index 0
    input  logic [7:0][8:0][63:0]  u,
    input  logic [11:0][63:0]      b,
    output logic [11:0][63:0]      y
);
    for (genvar d = 0; d < 8; d++) begin : g_d
        localparam bit BACK = (d % 2 == 1);
        logic              minus;
        logic [23:0][31:0] t;                       // real numbers from here on
        assign minus = BACK ? dagger : !dagger;
        lq_dir #(.MU(d / 2), .BACK(BACK)) u_dir (.clk(clk), .minus(minus), .psi(nb[d]), .u(u[d]), .y(t));
    end
    for (genvar c = 0; c < 24; c++) begin : g_c
        logic [31:0] tx, ty, tz, tt, txy, tzt, sum, scaled;
        lq_fadd u_x  (.clk(clk), .a(g_d[0].t[c]), .b(g_d[1].t[c]), .s(tx));
        lq_fadd u_y  (.clk(clk), .a(g_d[2].t[c]), .b(g_d[3].t[c]), .s(ty));
        lq_fadd u_z  (.clk(clk), .a(g_d[4].t[c]), .b(g_d[5].t[c]), .s(tz));
        lq_fadd u_t  (.clk(clk), .a(g_d[6].t[c]), .b(g_d[7].t[c]), .s(tt));
        lq_fadd u_xy (.clk(clk), .a(tx), .b(ty), .s(txy));
        lq_fadd u_zt (.clk(clk), .a(tz), .b(tt), .s(tzt));
        lq_fadd u_s  (.clk(clk), .a(txy), .b(tzt), .s(sum));
        lq_fmul u_k  (.clk(clk), .a(kappa), .b(sum), .p(scaled));
        lq_fadd u_b  (.clk(clk), .a(b[c/2][32*(c%2) +: 32]), .b(scaled), .s(y[c/2][32*(c%2) +: 32]));
    end
endmodule


// ------------------------------------------------------------------------- memory for complex numbers, read in one clock
module lq_ram #(parameter int D = 128, parameter int AW = $clog2(D)) (
    input  logic          clk,
    input  logic          we,
    input  logic [AW-1:0] wa, ra,
    input  logic [63:0]   d,
    output logic [63:0]   q
);
    logic [63:0] mem [0:D-1];
    always_ff @(posedge clk) begin
        if (we) mem[wa] <= d;
        q <= mem[ra];
    end
endmodule


// ------------------------------------------------------------------------- top
module lattice_qcd #(
    parameter  int LX = 4, LY = 8, LZ = 8, LT = 16,
    localparam int XW = $clog2(LX), YW = $clog2(LY), ZW = $clog2(LZ), TW = $clog2(LT),
    localparam int LW = YW + ZW + TW,               // line number {t, z, y}
    localparam int SW = LW + XW
) (
    input  logic          clk,
    input  logic          rst,
    input  logic          wr_valid,
    output logic          wr_ready,
    input  logic [1:0]    wr_sel,
    input  logic [SW-1:0] wr_site,
    input  logic [5:0]    wr_word,
    input  logic [63:0]   wr_data,
    input  logic          rd_valid,
    output logic          rd_ready,
    input  logic [SW-1:0] rd_site,
    input  logic [3:0]    rd_word,
    output logic          rd_dvalid,
    output logic [63:0]   rd_data,
    input  logic          start,
    input  logic [15:0]   sweeps,
    input  logic [31:0]   kappa,
    input  logic          dagger,
    output logic          busy,
    output logic          done
);
    localparam int LINES = LY * LZ * LT, BW = LW - 3;
    // pipeline stages: line number 0, bank address 1, bank output 2, buffer chosen 3, then
    localparam int S_NB = 4, S_LINK = 8, S_B = 38, S_OUT = 42, S_WR = 43;       // neighbours, links, b, results, write
    typedef logic [LX-1:0][11:0][63:0] spinors_t;                               // a line of sites
    typedef logic [LX-1:0][8:0][63:0]  links_t;

    function automatic logic [2:0] bank(input logic [LW-1:0] l);
        bank = l[2:0] + {l[YW +: 2], 1'b0} + l[YW + ZW +: 3] + {l[YW + ZW +: 2], 1'b0};
    endfunction
    // line of the neighbour at bank distance o: +-1 is y, +-2 z, +-3 t; 0 and the unused 4 give the line itself
    function automatic logic [LW-1:0] step(input logic [LW-1:0] l, input logic [2:0] o);
        logic [YW-1:0] y;
        logic [ZW-1:0] z;
        logic [TW-1:0] t;
        {t, z, y} = l;
        case (o)
            3'd1:    y = y + 1'b1;
            3'd7:    y = y - 1'b1;
            3'd2:    z = z + 1'b1;
            3'd6:    z = z - 1'b1;
            3'd3:    t = t + 1'b1;
            3'd5:    t = t - 1'b1;
            default: ;
        endcase
        step = {t, z, y};
    endfunction

    // ------------------------------------------------------------ control
    logic                  running, draining, cur;  // cur: buffer that holds x
    logic [15:0]           left;
    logic [31:0]           kap;
    logic                  dag;
    logic [LW-1:0]         line;
    logic [S_WR:1]         v_q;
    logic [S_WR:1][LW-1:0] ln_q;
    logic [S_WR:0]         v;                       // a line is in this stage
    logic [S_WR:0][LW-1:0] ln;                      // its number
    assign v        = {v_q, running};
    assign ln       = {ln_q, line};
    assign busy     = running || draining;
    assign wr_ready = !busy;
    assign rd_ready = !busy;
    always_ff @(posedge clk) begin
        v_q  <= v[S_WR-1:0];
        ln_q <= ln[S_WR-1:0];
        done <= 1'b0;
        if (!busy && start) begin
            kap  <= kappa;
            dag  <= dagger;
            left <= sweeps;
            line <= '0;
            if (sweeps != 0) running <= 1'b1;
            else             done    <= 1'b1;
        end
        if (running) begin
            line <= line + 1'b1;
            if (&line) begin
                running  <= 1'b0;
                draining <= 1'b1;
            end
        end
        if (draining && v[S_WR] && (&ln[S_WR])) begin           // the last line is being written
            draining <= 1'b0;
            cur      <= !cur;
            left     <= left - 1'b1;
            if (left != 16'd1) running <= 1'b1;
            else               done    <= 1'b1;
        end
        if (rst) begin
            running  <= 1'b0;
            draining <= 1'b0;
            cur      <= 1'b0;
            done     <= 1'b0;
            v_q      <= '0;
        end
    end

    // ------------------------------------------------------------ writes: from the host, or the results of a sweep
    spinors_t            res, w_data;
    logic                w_x, w_b, w_u, w_buf;
    logic [LW-1:0]       w_line;
    logic [XW-1:0]       w_lane;
    logic [5:0]          w_word;
    logic [63:0]         w_host;
    logic [2:0]          w_bank;
    always_ff @(posedge clk) begin
        w_x    <= wr_valid && wr_ready && !wr_sel[0] && !rst;
        w_b    <= wr_valid && wr_ready && (wr_sel == 2'd1 || wr_sel == 2'd2) && !rst;
        w_u    <= wr_valid && wr_ready && wr_sel == 2'd3 && !rst;
        w_line <= v[S_OUT] ? ln[S_OUT] : wr_site[SW-1:XW];
        w_bank <= bank(v[S_OUT] ? ln[S_OUT] : wr_site[SW-1:XW]);
        w_buf  <= cur ^ v[S_OUT];
        w_lane <= wr_site[XW-1:0];
        w_word <= wr_word;
        w_host <= wr_data;
        w_data <= v[S_OUT] ? res : {(12*LX){wr_data}};
    end

    // ------------------------------------------------------------ x: 2 buffers of 8 banks, then the seven lines in order
    logic [7:0][BW-1:0] ra;
    logic [LW-1:0]      ra_line;
    spinors_t [7:0]     bq;
    spinors_t           at, yp, ym, zp, zm, tp, tm;
    logic [2:0]         rot;
    assign ra_line = busy ? line : rd_site[SW-1:XW];
    always_ff @(posedge clk) begin
        for (int k = 0; k < 8; k++) ra[k] <= BW'(step(ra_line, 3'(k) - bank(ra_line)) >> 3);
    end
    for (genvar k = 0; k < 8; k++) begin : g_bank
        for (genvar i = 0; i < LX; i++) begin : g_x
            for (genvar c = 0; c < 12; c++) begin : g_c
                logic        we;
                logic [63:0] q0, q1;
                assign we = (v[S_WR] || (w_x && w_lane == XW'(i) && w_word == 6'(c))) && w_bank == 3'(k);
                lq_ram #(.D(LINES / 8)) u_0 (.clk(clk), .we(we && !w_buf), .wa(w_line[LW-1:3]), .ra(ra[k]), .d(w_data[i][c]), .q(q0));
                lq_ram #(.D(LINES / 8)) u_1 (.clk(clk), .we(we && w_buf),  .wa(w_line[LW-1:3]), .ra(ra[k]), .d(w_data[i][c]), .q(q1));
                always_ff @(posedge clk) bq[k][i][c] <= cur ? q1 : q0;
            end
        end
    end
    assign rot = bank(ln[S_NB-1]);
    always_ff @(posedge clk) if (v[S_NB-1]) begin
        at <= bq[rot];
        yp <= bq[3'(rot + 3'd1)];
        ym <= bq[3'(rot - 3'd1)];
        zp <= bq[3'(rot + 3'd2)];
        zm <= bq[3'(rot - 3'd2)];
        tp <= bq[3'(rot + 3'd3)];
        tm <= bq[3'(rot - 3'd3)];
    end

    // ------------------------------------------------------------ host reads
    logic [4:1]         r_v;
    logic [4:1][2:0]    r_bank;
    logic [3:1][XW-1:0] r_lane;
    logic [3:1][3:0]    r_word;
    logic [7:0][63:0]   r_pick;
    always_ff @(posedge clk) begin
        r_v    <= {r_v[3:1], rd_valid && rd_ready};
        r_bank <= {r_bank[3:1], bank(rd_site[SW-1:XW])};
        r_lane <= {r_lane[2:1], rd_site[XW-1:0]};
        r_word <= {r_word[2:1], rd_word};
        rd_dvalid <= r_v[4];
        rd_data   <= r_pick[r_bank[4]];
        if (rst) begin
            r_v       <= '0;
            rd_dvalid <= 1'b0;
        end
    end

    for (genvar k = 0; k < 8; k++) begin : g_pick
        spinors_t          sites;
        logic [11:0][63:0] site;
        assign sites = bq[k];
        assign site  = sites[r_lane[3]];
        always_ff @(posedge clk) if (r_v[3]) r_pick[k] <= site[r_word[3]];
    end

    // ------------------------------------------------------------ links and b
    localparam int P1 = 0, P2 = YW, P3 = YW + ZW;   // place of the lowest bit of y, z, t in the line number
    function automatic logic [LW-2:0] squeeze(input logic [LW-1:0] l, input int p);         // line number without bit p
        for (int k = 0; k < LW - 1; k++) squeeze[k] = (k < p) ? l[k] : l[k + 1];
    endfunction
    logic [LW-1:0]           ul, b_ra;
    logic [3:1][1:0][LW-2:0] ua;                    // addresses of the halves with an even and an odd coordinate
    logic [3:1]              odd, odd_q;
    links_t [3:0]            uf, ub;                // U(s), U(s - mu)
    spinors_t                bv;
    assign ul = ln[S_LINK-3];
    always_ff @(posedge clk) begin                  // the half with the parity of s gives U(s), the other one U(s - mu)
        ua[1][0] <= squeeze(ul[P1] ? step(ul, 3'd7) : ul, P1);
        ua[1][1] <= squeeze(ul[P1] ? ul : step(ul, 3'd7), P1);
        ua[2][0] <= squeeze(ul[P2] ? step(ul, 3'd6) : ul, P2);
        ua[2][1] <= squeeze(ul[P2] ? ul : step(ul, 3'd6), P2);
        ua[3][0] <= squeeze(ul[P3] ? step(ul, 3'd5) : ul, P3);
        ua[3][1] <= squeeze(ul[P3] ? ul : step(ul, 3'd5), P3);
        odd      <= {ul[P3], ul[P2], ul[P1]};
        odd_q    <= odd;
        b_ra     <= ln[S_B-3];
    end
    for (genvar i = 0; i < LX; i++) begin : g_mem
        for (genvar c = 0; c < 9; c++) begin : g_u
            logic [63:0] qx;
            lq_ram #(.D(LINES)) u_x (.clk(clk), .we(w_u && w_lane == XW'(i) && w_word == 6'(c)), .wa(w_line), .ra(ln[S_LINK-2]), .d(w_host), .q(qx));
            always_ff @(posedge clk) if (v[S_LINK-1]) uf[0][i][c] <= qx;
            assign ub[0][i][c] = uf[0][(i + LX - 1) % LX][c];
            for (genvar m = 1; m < 4; m++) begin : g_mu
                localparam int P = (m == 1) ? P1 : (m == 2) ? P2 : P3;
                logic [1:0][63:0] q;
                for (genvar h = 0; h < 2; h++) begin : g_half
                    lq_ram #(.D(LINES / 2)) u_m (.clk(clk), .we(w_u && w_lane == XW'(i) && w_word == 6'(9*m + c) && w_line[P] == 1'(h)),
                                                 .wa(squeeze(w_line, P)), .ra(ua[m][h]), .d(w_host), .q(q[h]));
                end
                always_ff @(posedge clk) if (v[S_LINK-1]) begin
                    uf[m][i][c] <= q[odd_q[m]];
                    ub[m][i][c] <= q[!odd_q[m]];
                end
            end
        end
        for (genvar c = 0; c < 12; c++) begin : g_b
            logic [63:0] q;
            lq_ram #(.D(LINES)) u_b (.clk(clk), .we(w_b && w_lane == XW'(i) && w_word == 6'(c)), .wa(w_line), .ra(b_ra), .d(w_host), .q(q));
            always_ff @(posedge clk) if (v[S_B-1]) bv[i][c] <= q;
        end
    end

    // ------------------------------------------------------------ one pipeline for each x
    for (genvar i = 0; i < LX; i++) begin : g_site
        logic [7:0][11:0][63:0] nb;
        logic [7:0][8:0][63:0]  u;
        assign nb = {tm[i], tp[i], zm[i], zp[i], ym[i], yp[i], at[(i + LX - 1) % LX], at[(i + 1) % LX]};
        assign u  = {ub[3][i], uf[3][i], ub[2][i], uf[2][i], ub[1][i], uf[1][i], ub[0][i], uf[0][i]};
        lq_site u_site (.clk(clk), .dagger(dag), .kappa(kap), .nb(nb), .u(u), .b(bv[i]), .y(res[i]));
    end
endmodule
