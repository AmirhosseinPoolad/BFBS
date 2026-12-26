// Digital predistorter for a power amplifier: generalized memory polynomial in table form, LANES complex samples per clock.
//
//   y(n) = D * x(n) + sum over t of en[t] * x(n - i[t]) * F[t](|x(n - j[t])|)
//
// Every term has its own signal lag i, envelope lag j (0..15 samples each) and complex gain table F. With j = i the terms are those of a
// memory polynomial, with j > i or j < i the lagging and leading cross terms of the generalized one. A polynomial in |x| of any order
// becomes one table, so the number of terms is the number of (i, j) pairs, not of coefficients.
//
// Samples
//   in_iq holds LANES samples, lane 0 (the oldest) in the low bits, each {im, re}, 16 bits signed with 15 fraction bits. in_valid may have
//   gaps; lags count samples, not clocks. There is no back pressure. A beat taken at a clock edge is on out_iq, with out_valid high,
//   at the 33 + ceil(log2(TERMS + 1))th edge after it (37 by default). out_sat has one bit per lane: re or im was limited.
//
// Tables and settings: cfg_valid/cfg_ready, one word per clock
//   0_tttt_kkkkkkkk   knot k of term t, cfg_data = {im, re}, 18 bits signed each with 16 fraction bits
//   1_0000_0000tttt   term t, cfg_data[8:0] = {en, j[3:0], i[3:0]}
//   1_0000_00010000   D = cfg_data[0]
//   1_0000_00100000   commit
//   There are two pages of all this. Writes go to the idle page; a commit exchanges the pages, for all lanes between two beats: a beat taken
//   in the clock of the commit still uses the old page, the next one the new page. The page that has become idle keeps its content.
//   cfg_ready is low for 26 clocks after a commit, until no beat inside needs the idle page any more. Terms t >= TERMS are ignored.
//
// Numbers
//   |x| is rounded down to 1/8 of an input step and limited to 32640. Knot k stands for |x| = 128 k; F is interpolated linearly between
//   knots and rounded to 20 fraction bits. Products and their sum are exact; y is rounded once, half up, and limited to 16 bits.
//
// Reset (synchronous, one clock is enough): beats inside are dropped, earlier samples count as zero, page 0 is active, and in both pages D = 1,
//   all terms are off and all lags 0, so y = x. The tables are not cleared; knots written before the reset stay. Nothing is taken in a clock with rst.
//
// Parameters: LANES 1..8, TERMS 1..16.
// Multipliers: 6 per term and lane, 2 per lane. Memories: two banks (even and odd knots) of 256 x 36 per term and lane, one delay line for x.

module dpd_gmp #(
    parameter int LANES = 4,
    parameter int TERMS = 10
) (
    input  logic                clk,
    input  logic                rst,
    input  logic                in_valid,
    input  logic [32*LANES-1:0] in_iq,
    output logic                out_valid,
    output logic [32*LANES-1:0] out_iq,
    output logic [LANES-1:0]    out_sat,
    input  logic                cfg_valid,
    output logic                cfg_ready,
    input  logic [12:0]         cfg_addr,
    input  logic [35:0]         cfg_data
);
    localparam int LV   = $clog2(TERMS + 1);        // levels of the adder tree
    localparam int LAST = 32 + LV;                  // stage of the output register
    localparam int HOLD = 26;
    localparam int HIST = LANES + 15;               // samples within reach of a beat

    // ------------------------------------------------------------------ settings
    // Stage k is the register loaded k clocks after the one that takes the beat. pg[k] is the page of the beat there.
    logic [LAST:0] v;
    logic [27:0]   pg;
    logic          page;
    logic [4:0]    hold;
    logic          wr_knot, wr_term, wr_d, wr_page;
    logic [3:0]    wr_t;
    logic [7:0]    wr_k;
    logic [35:0]   wr_data;
    logic [1:0]    direct;                          // D of the two pages

    wire take = cfg_valid && cfg_ready;
    assign cfg_ready = hold == '0;

    always_ff @(posedge clk) begin
        v  <= {v[LAST-1:0], in_valid};
        pg <= {pg[26:0], page};
        wr_knot <= take && !cfg_addr[12];
        wr_term <= take && cfg_addr[12] && cfg_addr[5:4] == 2'd0;
        wr_d    <= take && cfg_addr[12] && cfg_addr[5:4] == 2'd1;
        wr_page <= !page;
        wr_t    <= cfg_addr[12] ? cfg_addr[3:0] : cfg_addr[11:8];
        wr_k    <= cfg_addr[7:0];
        wr_data <= cfg_data;
        if (hold != '0) hold <= hold - 1'b1;
        if (take && cfg_addr[12] && cfg_addr[5:4] == 2'd2) begin
            page <= !page;
            hold <= 5'(HOLD);
        end
        if (wr_d) direct[wr_page] <= wr_data[0];
        if (rst) begin
            v       <= '0;
            page    <= 1'b0;
            hold    <= '0;
            wr_knot <= 1'b0;
            wr_term <= 1'b0;
            wr_d    <= 1'b0;
            direct  <= '1;
        end
    end

    logic [TERMS-1:0][3:0] sel_m, sel_x;            // lags of the beat in hm, hx
    logic [TERMS-1:0]      en27;
    for (genvar t = 0; t < TERMS; t++) begin : g_set
        logic [1:0][3:0] i, j;                      // of the two pages
        logic [1:0]      en;
        always_ff @(posedge clk) begin
            if (wr_term && wr_t == 4'(t)) begin
                i[wr_page]  <= wr_data[3:0];
                j[wr_page]  <= wr_data[7:4];
                en[wr_page] <= wr_data[8];
            end
            sel_m[t] <= j[pg[21]];
            sel_x[t] <= i[pg[26]];
            if (rst) begin
                i  <= '0;
                j  <= '0;
                en <= '0;
            end
        end
        assign en27[t] = en[pg[27]];
    end

    // ------------------------------------------------------------------ magnitude (stages 0..21), x waits in a memory
    logic [LANES-1:0][31:0] x0, x26;
    logic [LANES-1:0][17:0] m21;
    always_ff @(posedge clk) x0 <= in_iq;
    for (genvar l = 0; l < LANES; l++) begin : g_mag
        dpd_magnitude u_mag (.clk, .x(x0[l]), .m(m21[l]));
    end
    dpd_delay #(.W(32 * LANES), .N(26)) u_dly (.clk, .rst, .d(x0), .q(x26));

    // ------------------------------------------------------------------ histories: entry a is the sample a places before the newest one
    logic [HIST-1:0][17:0] hm;                      // stage 22
    logic [HIST-1:0][31:0] hx;                      // stage 27
    always_ff @(posedge clk) begin
        if (v[21]) begin
            for (int a = HIST - 1; a >= LANES; a--) hm[a] <= hm[a-LANES];
            for (int l = 0; l < LANES; l++) hm[LANES-1-l] <= m21[l];
        end
        if (v[26]) begin
            for (int a = HIST - 1; a >= LANES; a--) hx[a] <= hx[a-LANES];
            for (int l = 0; l < LANES; l++) hx[LANES-1-l] <= x26[l];
        end
        if (rst) begin
            hm <= '0;
            hx <= '0;
        end
    end

    // ------------------------------------------------------------------ terms (stages 23..30) and sum, lane by lane
    wire direct27 = direct[pg[27]];

    for (genvar l = 0; l < LANES; l++) begin : g_lane
        logic [TERMS:0][38:0] re30, im30;
        for (genvar t = 0; t < TERMS; t++) begin : g_term
            logic [15:0][17:0] tap_m;
            logic [15:0][31:0] tap_x;
            assign tap_m = hm[LANES-1-l +: 16];
            assign tap_x = hx[LANES-1-l +: 16];
            dpd_term u_term (.clk, .tap_m, .tap_x, .sel_m(sel_m[t]), .sel_x(sel_x[t]), .page(pg[23]), .en(en27[t]),
                             .we(wr_knot && wr_t == 4'(t)), .wpage(wr_page), .wk(wr_k), .wd(wr_data), .re(re30[t]), .im(im30[t]));
        end
        // D * x, with the 35 fraction bits of the products
        logic [31:0] d28, d29, d30;
        always_ff @(posedge clk) begin
            d28 <= direct27 ? hx[LANES-1-l] : '0;
            d29 <= d28;
            d30 <= d29;
        end
        assign re30[TERMS] = {{3{d30[15]}}, d30[15:0], 20'd0};
        assign im30[TERMS] = {{3{d30[31]}}, d30[31:16], 20'd0};

        logic sat_re, sat_im;
        dpd_sum #(.N(TERMS + 1), .LV(LV)) u_re (.clk, .a(re30), .y(out_iq[32*l +: 16]), .sat(sat_re));
        dpd_sum #(.N(TERMS + 1), .LV(LV)) u_im (.clk, .a(im30), .y(out_iq[32*l+16 +: 16]), .sat(sat_im));
        assign out_sat[l] = sat_re || sat_im;
    end
    assign out_valid = v[LAST];
endmodule

// |x| in 1/8 steps, 21 clocks: squares, sum, limit, then one bit of the root per clock (restoring).
module dpd_magnitude (
    input  logic        clk,
    input  logic [31:0] x,
    output logic [17:0] m
);
    localparam logic [31:0] LIMIT = 32'd1065369600;          // 32640^2
    logic signed [15:0] re, im;
    logic signed [31:0] rr, ii;
    logic [31:0] p;
    assign re = x[15:0];
    assign im = x[31:16];

    logic [35:0] first;
    logic [35:0] rad  [0:18];                                 // digits still to come, left aligned
    logic [18:0] rem  [0:18];                                 // at most twice the root
    logic [17:0] root [0:18];
    always_ff @(posedge clk) begin
        rr    <= re * re;
        ii    <= im * im;
        p     <= 32'(rr) + 32'(ii);
        first <= {p > LIMIT ? LIMIT[29:0] : p[29:0], 6'd0};
    end
    assign rad[0]  = first;
    assign rem[0]  = '0;
    assign root[0] = '0;
    for (genvar i = 0; i < 18; i++) begin : g_root
        dpd_root_step u_step (.clk, .rad(rad[i]), .rem(rem[i]), .root(root[i]), .rad_q(rad[i+1]), .rem_q(rem[i+1]), .root_q(root[i+1]));
    end
    assign m = root[18];
endmodule

// One bit of a square root: the next two digits of the radicand come down, 4 root + 1 is subtracted if it fits.
module dpd_root_step (
    input  logic        clk,
    input  logic [35:0] rad,
    input  logic [18:0] rem,
    input  logic [17:0] root,
    output logic [35:0] rad_q,
    output logic [18:0] rem_q,
    output logic [17:0] root_q
);
    wire [21:0] t = {1'b0, rem, rad[35:34]} - {2'b00, root, 2'b01};
    always_ff @(posedge clk) begin
        rad_q  <= {rad[33:0], 2'b00};
        rem_q  <= t[21] ? {rem[16:0], rad[35:34]} : t[18:0];
        root_q <= {root[16:0], !t[21]};
    end
endmodule

// q is d of N clocks ago, N >= 2, from a ring that is written and read in every clock.
module dpd_delay #(
    parameter int W = 8,
    parameter int N = 4
) (
    input  logic         clk,
    input  logic         rst,
    input  logic [W-1:0] d,
    output logic [W-1:0] q
);
    localparam int AW = $clog2(N);
    logic [W-1:0]  mem [0:N-2];
    logic [AW-1:0] a;
    // the word read is the one written N - 1 clocks before; it is overwritten in the same clock
    always_ff @(posedge clk) begin
        q      <= mem[a];
        mem[a] <= d;
        a      <= (rst || a == AW'(N - 2)) ? '0 : a + 1'b1;
    end
endmodule

// One term of one lane: x(n - i) * F(|x(n - j)|). Stages counted as in the top level.
module dpd_term (
    input  logic              clk,
    input  logic [15:0][17:0] tap_m,                         // stage 22
    input  logic [15:0][31:0] tap_x,                         // stage 27
    input  logic [3:0]        sel_m,
    input  logic [3:0]        sel_x,
    input  logic              page,                          // stage 23
    input  logic              en,                            // stage 27
    input  logic              we,
    input  logic              wpage,
    input  logic [7:0]        wk,
    input  logic [35:0]       wd,
    output logic [38:0]       re,                            // stage 30, 35 fraction bits
    output logic [38:0]       im
);
    logic [35:0] even [0:255];                               // {page, k / 2}
    logic [35:0] odd  [0:255];
    logic [17:0] m23;
    logic [7:0]  ae, ao;
    logic        lsb24, lsb25;
    logic [9:0]  f24, f25, f26;
    logic [35:0] qe, qo;

    always_ff @(posedge clk) begin
        m23   <= tap_m[sel_m];
        // knots k and k + 1: one is even, one odd. At k = 255 the fraction is 0 and the second one does not matter
        ae    <= {page, m23[17:11] + 7'(m23[10])};
        ao    <= {page, m23[17:11]};
        lsb24 <= m23[10];
        f24   <= m23[9:0];
        lsb25 <= lsb24;
        f25   <= f24;
        f26   <= f25;
    end
    always_ff @(posedge clk) begin
        qe <= even[ae];
        if (we && !wk[0]) even[{wpage, wk[7:1]}] <= wd;
    end
    always_ff @(posedge clk) begin
        qo <= odd[ao];
        if (we && wk[0]) odd[{wpage, wk[7:1]}] <= wd;
    end

    wire [35:0] k0 = lsb25 ? qo : qe;
    wire [35:0] k1 = lsb25 ? qe : qo;
    logic [31:0] x28;
    logic signed [21:0] fr, fi;
    dpd_interp u_fr (.clk, .k0(k0[17:0]),  .k1(k1[17:0]),  .f(f26), .en, .y(fr));
    dpd_interp u_fi (.clk, .k0(k0[35:18]), .k1(k1[35:18]), .f(f26), .en, .y(fi));

    logic signed [15:0] xr, xi;
    logic signed [37:0] rr, ii, ri, ir;
    assign xr = x28[15:0];
    assign xi = x28[31:16];
    always_ff @(posedge clk) begin
        x28 <= tap_x[sel_x];
        rr  <= xr * fr;
        ii  <= xi * fi;
        ri  <= xr * fi;
        ir  <= xi * fr;
        re  <= 39'(rr) - 39'(ii);
        im  <= 39'(ri) + 39'(ir);
    end
endmodule

// k0 + (k1 - k0) * f / 1024, rounded half up from 26 to 20 fraction bits; 0 when the term is off. Three clocks; f comes one clock after the
// knots, en two clocks after them.
module dpd_interp (
    input  logic               clk,
    input  logic signed [17:0] k0,
    input  logic signed [17:0] k1,
    input  logic [9:0]         f,
    input  logic               en,
    output logic signed [21:0] y
);
    logic signed [17:0] b26, b27;
    logic signed [18:0] d26;
    logic signed [10:0] fs;
    logic signed [29:0] p27;
    logic signed [29:0] r;
    assign fs = {1'b0, f};
    assign r  = p27 + 30'sd32;
    always_ff @(posedge clk) begin
        b26 <= k0;
        d26 <= 19'(k1) - 19'(k0);
        b27 <= b26;
        p27 <= d26 * fs;
        // between the two knots, so 22 bits hold it
        y   <= en ? {b27, 4'd0} + 22'(r >>> 6) : '0;
    end
endmodule

// Sum of N products in a registered tree of LV levels, then rounding and limiting to 16 bits: LV + 2 clocks.
module dpd_sum #(
    parameter int N  = 4,
    parameter int LV = 2
) (
    input  logic               clk,
    input  logic [N-1:0][38:0] a,
    output logic [15:0]        y,
    output logic               sat
);
    localparam int W = 39 + LV;
    localparam int M = 1 << LV;
    logic [M-1:0][W-1:0] leaf;
    logic [M-1:1][W-1:0] node;                               // node i adds 2 i and 2 i + 1; numbers from M on are leaves
    always_comb begin
        leaf = '0;
        for (int i = 0; i < N; i++) leaf[i] = W'($signed(a[i]));
    end
    for (genvar i = 1; i < M; i++) begin : g_node
        if (2 * i >= M) begin : g_leaf
            always_ff @(posedge clk) node[i] <= leaf[2*i-M] + leaf[2*i+1-M];
        end else begin : g_in
            always_ff @(posedge clk) node[i] <= node[2*i] + node[2*i+1];
        end
    end
    logic signed [W-20:0] r;                                 // 15 fraction bits left
    wire  over  = r > 32767;
    wire  under = r < -32768;
    always_ff @(posedge clk) begin
        r   <= (W-19)'($signed(node[1][W-1:19]) + 1) >>> 1;
        y   <= over ? 16'h7FFF : under ? 16'h8000 : r[15:0];
        sat <= over || under;
    end
endmodule
