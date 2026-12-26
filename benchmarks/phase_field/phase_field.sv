// Phase-field solver for dendritic solidification (Kobayashi's model): a chain of S time steps, P cells per clock in each.
//
// On a square grid, p is the phase (0 liquid, 1 solid) and T the temperature. One explicit step is
//   p' = p + cD div J + cR p (1 - p) (p - 1/2 + m(T))
//   T' = T + cT lap T + cK (p' - p)
//   J  = (A^2 px - A B py, A^2 py + A B px),  A = 1 + ec cos 4a + es sin 4a,  B = dA/da = 4 (es cos 4a - ec sin 4a)
// with a the direction of grad p = (px, py). ec and es set strength and orientation of the crystal axes, m(T) is a table (|m| < 1/2, positive where
// the solid grows). Grad p and J live on the corners between four cells (px is the mean of two differences), div J comes from the four corners of a
// cell, lap T is the five-point sum. The cells on the rim of the grid keep their values. All differences are per cell: time step, mobility,
// interface width and cell size are inside the c constants.
//
// Grid: `words` words of P cells in a row (4..WMAX), `rows` rows (3..RMAX). It lies in a memory inside. One pass reads
//   it once, runs it through all S steps and writes it back in place; the next pass starts as soon as the last word is read and the first one is
//   written. A pass takes max(words * rows, S * (words + 34) + 2) + 1 clocks, the last one words * rows + S * (words + 34) + 1.
//
// Host port: one transfer per clock with cfg_valid and cfg_ready; cfg_ready = !busy. Read data comes with rd_valid two clocks after the transfer.
//   cfg_addr[AW+1:AW]   0 cell {row, column} (column has log2(P) + log2(WMAX) bits), data {T, p}
//                       1 register cfg_addr[3:0]: 0 words, 1 rows, 2 passes, 3 cD, 4 cR, 5 cT, 6 cK, 7 ec, 8 es, 9 start (any write);
//                         read of any register: number of cells with p >= 1/2 written in the last complete pass
//                       2 table m, cfg_addr[8:0] = k: value at T = -1/2 + k / 256, data {difference to the next one (14), value (18)}; write only
//   start with passes = 0 does nothing. busy is high from the clock after the start, one clock before the first pass,
//   until the last word is written.
//
// Numbers: p 24 bits with 22 fraction bits, T 24 bits with 21, constants 18 bits with 16, table 17 fraction bits, all signed. |ec| + |es| <= 1/4,
//   so that J fits its 27 bits (|px| + |py| is at most 4 on a corner). p' and T' are limited to their range; cK sees the change of p after the limit. T is limited to -1/2 .. 3/2 for m.
//   Where both |2 px| and |2 py| are below 2^-17 the direction is taken as unknown: A = 1, B = 0. cos 4a and sin 4a come from the squares and the
//   product of the scaled gradient and a reciprocal (table of 512 with interpolation).
//
// Reset: synchronous, one clock; stops a run, the grid is then a mixture of old and new values. Memories and constants are not cleared.
//
// Parameters: P 2, 4, 8, ... cells per clock, S steps in the chain, WMAX and RMAX (powers of two, at least 4) size of the memory, P * WMAX * RMAX
//   at least 512 (the index of table m has to fit into cfg_addr).
// Multipliers: 25 per cell and step, 18 of them in the corner unit. Rows, delays and the grid are memories with clocked reads.

module phase_field #(
    parameter int P    = 8,
    parameter int S    = 16,
    parameter int WMAX = 64,
    parameter int RMAX = 512,
    localparam int LP  = $clog2(P),
    localparam int LW  = $clog2(WMAX),
    localparam int LR  = $clog2(RMAX),
    localparam int AW  = LP + LW + LR
) (
    input  logic          clk,
    input  logic          rst,
    input  logic          cfg_valid,
    output logic          cfg_ready,
    input  logic          cfg_we,
    input  logic [AW+1:0] cfg_addr,
    input  logic [47:0]   cfg_wdata,
    output logic          rd_valid,
    output logic [47:0]   rd_data,
    output logic          busy
);
    // ------------------------------------------------------------------ host port and constants
    logic [LW:0] words;
    logic [LR:0] rows;
    logic [15:0] passes;
    logic signed [17:0] cd, cr, ct, ck, ec, es;
    wire take   = cfg_valid && cfg_ready && !rst;
    wire h_cell = take && cfg_addr[AW+:2] == 2'd0;
    wire h_reg  = take && cfg_addr[AW+:2] == 2'd1 && cfg_we;
    wire start  = h_reg && cfg_addr[3:0] == 4'd9 && passes != '0;
    assign cfg_ready = !busy;

    logic        tab_we;
    logic [8:0]  tab_a;
    logic [31:0] tab_d;
    always_ff @(posedge clk) begin
        if (h_reg)
            case (cfg_addr[3:0])
                4'd0: words  <= cfg_wdata[LW:0];
                4'd1: rows   <= cfg_wdata[LR:0];
                4'd2: passes <= cfg_wdata[15:0];
                4'd3: cd     <= cfg_wdata[17:0];
                4'd4: cr     <= cfg_wdata[17:0];
                4'd5: ct     <= cfg_wdata[17:0];
                4'd6: ck     <= cfg_wdata[17:0];
                4'd7: ec     <= cfg_wdata[17:0];
                4'd8: es     <= cfg_wdata[17:0];
                default: ;
            endcase
        tab_we <= take && cfg_addr[AW+:2] == 2'd2 && cfg_we;
        tab_a  <= cfg_addr[8:0];
        tab_d  <= cfg_wdata[31:0];
    end

    // ------------------------------------------------------------------ passes: read scan, write scan
    logic              reading, sof, written, writing;
    logic [LW-1:0]     rw, ww;
    logic [LR-1:0]     rr, wr;
    logic [15:0]       left;                        // passes still to be started
    logic              sof_end;
    logic [P-1:0][23:0] p_end, t_end;
    wire rw_last = {1'b0, rw} == words - 1'b1;
    wire rr_last = {1'b0, rr} == rows - 1'b1;
    wire ww_last = {1'b0, ww} == words - 1'b1;
    wire wr_last = {1'b0, wr} == rows - 1'b1;
    wire go      = busy && !reading && left != '0 && written;
    wire put     = sof_end || writing;              // ww, wr are 0 when a frame arrives

    always_ff @(posedge clk) begin
        sof <= reading && rw == '0 && rr == '0;
        if (start) begin
            busy    <= 1'b1;
            left    <= passes;
            written <= 1'b1;
        end
        if (go) begin
            reading <= 1'b1;
            written <= 1'b0;
            left    <= left - 1'b1;
        end
        if (reading) begin
            rw <= rw_last ? '0 : rw + 1'b1;
            if (rw_last) begin
                rr <= rr_last ? '0 : rr + 1'b1;
                if (rr_last) reading <= 1'b0;
            end
        end
        if (sof_end) begin
            written <= 1'b1;
            writing <= 1'b1;
        end
        if (put) begin
            ww <= ww_last ? '0 : ww + 1'b1;
            if (ww_last) begin
                wr <= wr_last ? '0 : wr + 1'b1;
                if (wr_last) begin
                    writing <= 1'b0;
                    if (left == '0 && !reading) busy <= 1'b0;
                end
            end
        end
        if (rst) begin
            busy    <= 1'b0;
            reading <= 1'b0;
            writing <= 1'b0;
            written <= 1'b0;
            sof     <= 1'b0;
            {rr, rw, wr, ww} <= '0;
        end
    end

    // solid cells of a pass
    logic [P-1:0] is_solid;
    logic [LP:0] ones;
    logic [AW:0] sum, solid;
    always_comb begin
        ones = '0;
        for (int l = 0; l < P; l++) ones += (LP+1)'(is_solid[l]);
    end
    for (genvar l = 0; l < P; l++) begin : g_solid
        assign is_solid[l] = !p_end[l][23] && p_end[l][22:21] != 2'b00;
    end
    always_ff @(posedge clk) if (put && !rst) begin
        sum <= (ww == '0 && wr == '0 ? '0 : sum) + (AW+1)'(ones);
        if (ww_last && wr_last) solid <= sum + (AW+1)'(ones);
    end

    // ------------------------------------------------------------------ grid
    logic [48*P-1:0] grid [0:WMAX*RMAX-1];
    logic [P-1:0][47:0] gq, gd;
    logic [P-1:0]    gwe;
    wire [LR+LW-1:0] ga_r = busy ? {rr, rw} : cfg_addr[AW-1:LP];
    wire [LR+LW-1:0] ga_w = busy ? {wr, ww} : cfg_addr[AW-1:LP];
    logic [P-1:0][23:0] p_in, t_in;
    for (genvar l = 0; l < P; l++) begin : g_port
        assign gwe[l] = busy ? put && !rst : h_cell && cfg_we && cfg_addr[LP-1:0] == LP'(l);
        assign gd[l] = busy ? {t_end[l], p_end[l]} : cfg_wdata;
        assign p_in[l] = gq[l][23:0];
        assign t_in[l] = gq[l][47:24];
    end
    always_ff @(posedge clk) begin
        gq <= grid[ga_r];
        for (int l = 0; l < P; l++) if (gwe[l]) grid[ga_w][48*l +: 48] <= gd[l];
    end

    logic          rd1, rd1_reg;
    logic [LP-1:0] rd1_l;
    always_ff @(posedge clk) begin
        rd1      <= take && !cfg_we;
        rd1_reg  <= cfg_addr[AW+:2] != 2'd0;
        rd1_l    <= cfg_addr[LP-1:0];
        rd_valid <= rd1 && !rst;
        rd_data  <= rd1_reg ? 48'(solid) : gq[rd1_l];
    end

    // ------------------------------------------------------------------ the steps
    logic               s_sof [0:S];
    logic [P-1:0][23:0] s_p   [0:S];
    logic [P-1:0][23:0] s_t   [0:S];
    assign s_sof[0] = sof;
    assign s_p[0]   = p_in;
    assign s_t[0]   = t_in;
    assign sof_end  = s_sof[S];
    assign p_end    = s_p[S];
    assign t_end    = s_t[S];
    for (genvar i = 0; i < S; i++) begin : g_step
        pf_step #(.P(P), .WMAX(WMAX), .RMAX(RMAX)) u_step (
            .clk, .rst, .words, .rows, .cd, .cr, .ct, .ck, .ec, .es, .tab_we, .tab_a, .tab_d,
            .sof(s_sof[i]), .p_i(s_p[i]), .t_i(s_t[i]), .sof_o(s_sof[i+1]), .p_o(s_p[i+1]), .t_o(s_t[i+1]));
    end
endmodule

// One time step for a grid that comes in row by row, a word per clock without gaps, the first word together with sof. It leaves in the same form
// words + 34 clocks later. Nothing stops this unit: what arrives outside a frame passes through and is ignored by the last user.
//
// Time k0 is the clock in which pb1, tb1 hold a word of the row to be computed; the first word of a frame is there words + 2 clocks after sof.
module pf_step #(
    parameter int P    = 8,
    parameter int WMAX = 64,
    parameter int RMAX = 512
) (
    input  logic               clk,
    input  logic               rst,
    input  logic [$clog2(WMAX):0] words,
    input  logic [$clog2(RMAX):0] rows,
    input  logic signed [17:0] cd, cr, ct, ck, ec, es,
    input  logic               tab_we,
    input  logic [8:0]         tab_a,
    input  logic [31:0]        tab_d,
    input  logic               sof,
    input  logic [P-1:0][23:0] p_i,
    input  logic [P-1:0][23:0] t_i,
    output logic               sof_o,
    output logic [P-1:0][23:0] p_o,
    output logic [P-1:0][23:0] t_o
);
    localparam int LW = $clog2(WMAX), LR = $clog2(RMAX), CW = $clog2(WMAX + 28);

    // ------------------------------------------------------------------ rows: index 0 is the row below, 1 the row itself, 2 the row above
    logic [LW-1:0] ra;
    always_ff @(posedge clk)
        if (rst || {1'b0, ra} + 2'd2 >= words) ra <= '0;
        else ra <= ra + 1'b1;
    logic [P-1:0][23:0] p1, t1, t2;
    logic [P-1:0][23:0] pa0, pa1, pb0, pb1, ta1, tb0, tb1, tb2, ta0, ta2;
    logic [23:0]        tc1;
    pf_row #(.W(24 * P), .D(WMAX)) u_p1 (.clk, .a(ra), .d(p_i), .q(p1));
    pf_row #(.W(24 * P), .D(WMAX)) u_t1 (.clk, .a(ra), .d(t_i), .q(t1));
    pf_row #(.W(24 * P), .D(WMAX)) u_t2 (.clk, .a(ra), .d(t1),  .q(t2));
    always_ff @(posedge clk) begin
        pa0 <= p_i;
        pa1 <= p1;
        pb0 <= pa0;
        pb1 <= pa1;
        ta0 <= t_i;
        ta1 <= t1;
        ta2 <= t2;
        tb0 <= ta0;
        tb1 <= ta1;
        tb2 <= ta2;
        tc1 <= tb1[P-1];
    end

    // ------------------------------------------------------------------ position of the word whose change is added up (k0 + 26)
    logic [CW-1:0] wait_c;                          // clocks until the first word is there
    logic          first;
    logic [LW-1:0] w;
    logic [LR-1:0] r;
    logic [P-1:0]  inner;
    logic [3:0][P-1:0] inner_d;
    logic [5:0]    sof_d;
    wire           w_last = {1'b0, w} == words - 1'b1;
    always_comb begin
        inner = {P{r != '0 && {1'b0, r} != rows - 1'b1}};
        if (w == '0) inner[0] = 1'b0;
        if (w_last) inner[P-1] = 1'b0;
    end
    always_ff @(posedge clk) begin
        first <= wait_c == CW'(1);
        if (sof) wait_c <= CW'(words) + CW'(27);
        else if (wait_c != '0) wait_c <= wait_c - 1'b1;
        if (wait_c == CW'(1)) begin
            w <= '0;
            r <= '0;
        end else begin
            w <= w_last ? '0 : w + 1'b1;
            if (w_last) r <= r + 1'b1;
        end
        inner_d <= {inner_d[2:0], inner};
        sof_d   <= {sof_d[4:0], first};
        if (rst) begin
            wait_c <= '0;
            first  <= 1'b0;
            sof_d  <= '0;
        end
    end
    assign sof_o = sof_d[5];

    // ------------------------------------------------------------------ J on the corners below right of each cell (k0 + 21) and above right
    logic [P-1:0][26:0] jx0, jy0, jx1, jy1;
    for (genvar l = 0; l < P; l++) begin : g_corner
        wire [23:0] right0, right1;
        if (l == P - 1) begin : g_next
            assign right0 = pa0[0];
            assign right1 = pa1[0];
        end else begin : g_same
            assign right0 = pb0[l+1];
            assign right1 = pb1[l+1];
        end
        pf_corner u_corner (.clk, .rst, .ec, .es, .p00(pb1[l]), .p10(right1), .p01(pb0[l]), .p11(right0), .jx(jx0[l]), .jy(jy0[l]));
    end
    pf_row #(.W(54 * P), .D(WMAX)) u_j1 (.clk, .a(ra), .d({jy0, jx0}), .q({jy1, jx1}));

    // ------------------------------------------------------------------ the cells
    logic [P-1:0][23:0] p18, t18, p27, t31;
    logic [P-1:0][26:0] lap3, lap29;
    pf_delay #(.W(48 * P), .N(18)) u_d18 (.clk, .rst, .d({tb1, pb1}), .q({t18, p18}));
    pf_delay #(.W(24 * P), .N(9))  u_d27 (.clk, .rst, .d(p18), .q(p27));
    pf_delay #(.W(24 * P), .N(13)) u_d31 (.clk, .rst, .d(t18), .q(t31));
    pf_delay #(.W(27 * P), .N(26)) u_lap (.clk, .rst, .d(lap3), .q(lap29));

    logic signed [P-1:0][27:0] sx22, sy22;          // over the two corners on the right
    logic signed [27:0]        sx23l, sy23l;        // the same, last cell of the word before
    always_ff @(posedge clk) begin
        sx23l <= sx22[P-1];
        sy23l <= sy22[P-1];
    end
    for (genvar l = 0; l < P; l++) begin : g_cell
        // lap T
        wire signed [23:0] tl = l == 0 ? tc1 : tb1[(l+P-1)%P];
        wire signed [23:0] tr = l == P - 1 ? ta1[0] : tb1[(l+1)%P];
        wire signed [23:0] tu = tb2[l];
        wire signed [23:0] td = tb0[l];
        logic signed [24:0] h1, v1;
        logic signed [23:0] c1, c2;
        logic signed [25:0] n2;
        always_ff @(posedge clk) begin
            h1 <= tl + tr;
            v1 <= tu + td;
            c1 <= tb1[l];
            n2 <= h1 + v1;
            c2 <= c1;
            lap3[l] <= 27'(n2) - {c2[23], c2, 2'b00};
        end

        // div J, 24 fraction bits as a sum of four corners of doubled gradients
        wire signed [27:0] sxl = l == 0 ? sx23l : sx22[(l+P-1)%P];
        wire signed [27:0] syl = l == 0 ? sy23l : sy22[(l+P-1)%P];
        logic signed [28:0] dx23, dy23;
        logic signed [29:0] dj24;
        logic signed [25:0] dj25;
        logic signed [43:0] pd26;
        always_ff @(posedge clk) begin
            sx22[l] <= $signed(jx0[l]) + $signed(jx1[l]);
            sy22[l] <= $signed(jy0[l]) - $signed(jy1[l]);
            dx23 <= $signed(sx22[l]) - sxl;
            dy23 <= $signed(sy22[l]) + syl;
            dj24 <= dx23 + dy23;
            dj25 <= 26'((dj24 + 30'sd8) >>> 4);
            pd26 <= dj25 * cd;
        end

        // reaction
        logic signed [23:0] p19, p20, p21, p22;
        logic signed [24:0] om19;
        logic [21:0]        ti19;
        logic [12:0]        tf20;
        logic signed [48:0] pp20;
        logic [31:0]        tab [0:511];
        logic [31:0]        tq20;
        logic signed [23:0] q21, q22, q23;
        logic signed [27:0] md21;
        logic signed [17:0] mv21;
        logic signed [23:0] m22;
        logic signed [25:0] g23;
        logic signed [49:0] qg24;
        logic signed [26:0] rc25;
        logic signed [44:0] pr26;
        wire signed [24:0]  tofs = $signed(t18[l]) + 25'sd1048576;
        always_ff @(posedge clk) begin
            if (tab_we) tab[tab_a] <= tab_d;
            tq20 <= tab[ti19[21:13]];
        end
        always_ff @(posedge clk) begin
            p19  <= p18[l];
            om19 <= 25'sd4194304 - $signed(p18[l]);
            ti19 <= tofs < 0 ? '0 : tofs[24:22] != 3'd0 ? '1 : tofs[21:0];
            p20  <= p19;
            pp20 <= p19 * om19;
            tf20 <= ti19[12:0];
            p21  <= p20;
            q21  <= 24'((pp20 + 49'sd8388608) >>> 24);
            md21 <= $signed(tq20[31:18]) * $signed({1'b0, tf20});
            mv21 <= tq20[17:0];
            p22  <= p21;
            q22  <= q21;
            m22  <= {mv21[17], mv21, 5'd0} + 24'(md21 >>> 8);
            q23  <= q22;
            g23  <= 26'(p22) + 26'(m22) - 26'sd2097152;
            qg24 <= q23 * g23;
            rc25 <= 27'((qg24 + 50'sd2097152) >>> 22);
            pr26 <= rc25 * cr;
        end

        // the new values; on the rim both changes are 0
        logic signed [45:0] dp27;
        logic signed [23:0] pn28, p28, pn29, pn30, pn31, pn32;
        logic signed [24:0] ch29;
        logic signed [42:0] kp30;
        logic signed [44:0] tl30;
        logic signed [46:0] dt31;
        logic signed [23:0] tn32;
        wire signed [32:0]  pw = 33'($signed(p27[l])) + 33'(dp27 >>> 14);
        wire signed [30:0]  tw = 31'($signed(t31[l])) + 31'(dt31 >>> 17);
        always_ff @(posedge clk) begin
            dp27 <= inner[l] ? 46'(pr26) + 46'(pd26) + 46'sd8192 : '0;
            pn28 <= pw > 33'sd8388607 ? 24'h7FFFFF : pw < -33'sd8388608 ? 24'h800000 : pw[23:0];
            p28  <= p27[l];
            ch29 <= 25'(pn28) - 25'(p28);
            pn29 <= pn28;
            kp30 <= ch29 * ck;
            tl30 <= $signed(lap29[l]) * ct;
            pn30 <= pn29;
            dt31 <= inner_d[3][l] ? 47'(kp30) + (47'(tl30) <<< 1) + 47'sd65536 : '0;
            pn31 <= pn30;
            tn32 <= tw > 31'sd8388607 ? 24'h7FFFFF : tw < -31'sd8388608 ? 24'h800000 : tw[23:0];
            pn32 <= pn31;
        end
        assign p_o[l] = pn32;
        assign t_o[l] = tn32;
    end
endmodule

// J on the corner between four cells: p00 above left, p10 above right, p01 below left, p11 below right. y grows downwards.
// 21 clocks. J has 23 fraction bits: it is taken with the doubled gradient in the 22 fraction bits of p.
module pf_corner (
    input  logic               clk,
    input  logic               rst,
    input  logic signed [17:0] ec,
    input  logic signed [17:0] es,
    input  logic signed [23:0] p00, p10, p01, p11,
    output logic signed [26:0] jx,
    output logic signed [26:0] jy
);
    // doubled gradient, and both parts shifted together until the larger one fills 18 bits
    logic signed [24:0] u1, d1, l1, r1;
    logic signed [25:0] gx2, gy2, gx3, gy3, gx4, gy4, gx19, gy19;
    logic [24:0] mag3;
    logic [4:0]  sh4;
    logic        flat4;
    logic signed [17:0] x5, y5;
    wire [25:0] ax = gx2[25] ? -gx2 : gx2;
    wire [25:0] ay = gy2[25] ? -gy2 : gy2;
    logic [4:0] lead;
    always_comb begin
        lead = 5'd0;
        for (int i = 0; i < 25; i++) if (mag3[i]) lead = 5'(24 - i);
    end
    pf_delay #(.W(52), .N(17)) u_g (.clk, .rst, .d({gy2, gx2}), .q({gy19, gx19}));

    // squares, sum, and the sum shifted to 2^35 .. 2^36 - 1
    logic signed [35:0] a6, b6, p6, a7, p7;
    logic [35:0] g7;
    wire [1:0] e7 = g7[35] ? 2'd0 : g7[34] ? 2'd1 : g7[33] ? 2'd2 : 2'd3;
    logic [35:0] g8;
    logic signed [25:0] a8, a9, a10, a11, q8, q9, q10, q11;     // 24 fraction bits against g8 = 2^35

    // 1/g: chords over 512 segments, 17 fraction bits
    logic [26:0] rom [0:511];
    initial
        for (int i = 0; i < 512; i++)
            rom[i] = {9'((67108864 + (512 + i) / 2) / (512 + i) - (67108864 + (513 + i) / 2) / (513 + i)),
                      18'((67108864 + (512 + i) / 2) / (512 + i))};
    logic [26:0] rq9;
    logic [11:0] f9;
    logic [20:0] rs10;
    logic [17:0] rv10, r11;

    // t = cos^2 a, s = sin a cos a, 17 fraction bits
    logic signed [44:0] tp12, sp12;
    wire signed [44:0] tp12r = tp12 + 45'sd8388608;
    wire signed [44:0] sp12r = sp12 + 45'sd8388608;
    wire signed [20:0] tw12  = tp12r[44:24];
    wire signed [20:0] sw12  = sp12r[44:24];
    logic signed [18:0] t13, ot13, tm13, s13;
    logic signed [37:0] tt14, st14;
    logic signed [17:0] cos15, sin15;
    logic signed [35:0] cc16, ss16, sc16, cs16;
    logic signed [17:0] a17, b17, aa19, ab19;
    logic signed [35:0] aa18, ab18;
    logic signed [43:0] xa20, yb20, ya20, xb20;
    logic [14:5] flat;                                          // direction unknown
    always_ff @(posedge clk) begin
        u1 <= p10 - p00;
        d1 <= p11 - p01;
        l1 <= p01 - p00;
        r1 <= p11 - p10;
        gx2 <= u1 + d1;
        gy2 <= l1 + r1;
        mag3 <= ax[24:0] | ay[24:0];
        gx3 <= gx2;
        gy3 <= gy2;
        sh4 <= lead;
        flat4 <= mag3[24:5] == '0;
        gx4 <= gx3;
        gy4 <= gy3;
        x5 <= 18'((gx4 <<< sh4) >>> 8);
        y5 <= 18'((gy4 <<< sh4) >>> 8);
        a6 <= x5 * x5;
        b6 <= y5 * y5;
        p6 <= x5 * y5;
        a7 <= a6;
        p7 <= p6;
        g7 <= a6 + b6;
        g8 <= g7 << e7;
        a8 <= 26'({1'b0, a7 << e7} >> 11);
        q8 <= 26'((p7 <<< e7) >>> 11);
        rq9 <= rom[g8[34:26]];
        f9  <= g8[25:14];
        a9  <= a8;
        q9  <= q8;
        rs10 <= rq9[26:18] * f9;
        rv10 <= rq9[17:0];
        a10  <= a9;
        q10  <= q9;
        r11 <= rv10 - 18'((rs10 + 21'd2048) >> 12);
        a11 <= a10;
        q11 <= q10;
        tp12 <= a11 * $signed({1'b0, r11});
        sp12 <= q11 * $signed({1'b0, r11});
        t13  <= tw12 > 21'sd131072 ? 19'sd131072 : tw12[18:0];
        ot13 <= tw12 > 21'sd131072 ? 19'sd0 : 19'sd131072 - tw12[18:0];
        tm13 <= tw12 > 21'sd131072 ? 19'sd131072 : 19'((tw12 <<< 1) - 21'sd131072);
        s13  <= sw12[18:0];
        tt14 <= t13 * ot13;
        st14 <= s13 * tm13;
        cos15 <= flat[14] ? '0 : 18'(38'sd65536 - ((tt14 + 38'sd16384) >>> 15));
        sin15 <= flat[14] ? '0 : 18'((st14 + 38'sd32768) >>> 16);
        flat <= {flat[13:5], flat4};
        cc16 <= ec * cos15;
        ss16 <= es * sin15;
        sc16 <= es * cos15;
        cs16 <= ec * sin15;
        a17  <= 18'(((37'(cc16) + 37'(ss16) + 37'sd32768) >>> 16) + 37'sd65536);
        b17  <= 18'((37'(sc16) - 37'(cs16) + 37'sd8192) >>> 14);
        aa18 <= a17 * a17;
        ab18 <= a17 * b17;
        aa19 <= 18'((aa18 + 36'sd32768) >>> 16);
        ab19 <= 18'((ab18 + 36'sd32768) >>> 16);
        xa20 <= aa19 * gx19;
        yb20 <= ab19 * gy19;
        ya20 <= aa19 * gy19;
        xb20 <= ab19 * gx19;
        jx   <= 27'((45'(xa20) - 45'(yb20) + 45'sd32768) >>> 16);
        jy   <= 27'((45'(ya20) + 45'(xb20) + 45'sd32768) >>> 16);
    end
endmodule

// q is d of `words` clocks ago; a runs from 0 to words - 2 and is shared by the rows of a step.
module pf_row #(
    parameter int W = 8,
    parameter int D = 64
) (
    input  logic                 clk,
    input  logic [$clog2(D)-1:0] a,
    input  logic [W-1:0]         d,
    output logic [W-1:0]         q
);
    logic [W-1:0] mem [0:D-1];
    always_ff @(posedge clk) begin
        q      <= mem[a];
        mem[a] <= d;
    end
endmodule

// q is d of N clocks ago, N >= 3.
module pf_delay #(
    parameter int W = 8,
    parameter int N = 4
) (
    input  logic         clk,
    input  logic         rst,
    input  logic [W-1:0] d,
    output logic [W-1:0] q
);
    localparam int AW = $clog2(N - 1);
    logic [W-1:0]  mem [0:N-2];
    logic [AW-1:0] a;
    always_ff @(posedge clk) begin
        q      <= mem[a];
        mem[a] <= d;
        a      <= (rst || a == AW'(N - 2)) ? '0 : a + 1'b1;
    end
endmodule
