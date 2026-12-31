// dwt97: forward 2-D wavelet transform with the 9/7 filters of JPEG 2000 (ISO/IEC 15444-1, irreversible path),
// 1 to 5 decomposition levels of one image component, computed line by line without a frame memory.
//
//   samples -> row buffer --> row engine --> row-pair buffers --> column engine --> scaling --> coefficients
//                             ^  (2 samples/clk)                  (1 column/clk)     |
//                             +------------- LL row buffers <------------------------+
//
// Transform     Four lifting steps per direction with whole-sample symmetric extension, first along the rows, then
//               along the columns:
//                 d1[n] = x[2n+1] + A (x[2n] + x[2n+2])      s1[n] = x[2n] + B (d1[n-1] + d1[n])
//                 d2[n] = d1[n]   + G (s1[n] + s1[n+1])      s2[n] = s1[n] + D (d2[n-1] + d2[n])
//               low band s2/K, high band K d2. Both scalings are applied once, after the columns: LL / K^2, HH * K^2,
//               HL and LH as they are. LL is the input of the next level.
// Engines       One row engine (4 multipliers) and one column engine (4 + 1) serve all levels in turn. Together the
//               levels need 1/2 (1 + 1/4 + 1/16 + ...) < 2/3 of their time, so one sample per clock is taken without
//               a pause within an image of 16 columns or more, as long as the output is not held up.
// Column pass   Pass n of a level brings in row pair n and advances the steps to d1, s1 [n-1] and d2, s2 [n-2]; five
//               words per column are kept between passes. Two passes after the last pair finish a level.
// Numbers       Samples: signed, DW bits. All others: signed, DW+10 bits with 6 fraction bits; this holds the largest
//               value any sample pattern can produce (10.4 times full scale, of 16). Constants: 16 fraction bits.
//               Products are rounded to the nearest, halves up.
//
// Configuration (valid/ready): size and number of levels of the next image, taken when the previous image has left
//   the column engine. cfg_cols 2..2^LW, cfg_rows 2..2^LH-1, cfg_levels 1..5, and each level must have at least two
//   columns and rows: cols, rows > 2^(levels-1). Anything else is dropped, with cfg_err high in the next clock.
// Input (valid/ready): cfg_rows * cfg_cols samples, row by row.
// Output (valid/ready): one column position of a level per beat, level by level interleaved as they are computed.
//   out_level   1..5; band coordinates out_x, out_y
//   out_hcol    0: out_lo is LL (out_lo_v only at the last level), out_hi is LH (horizontally low, vertically high)
//               1: out_lo is HL,                                   out_hi is HH
//   out_hi_v    low for the last row of a level with an odd number of rows (there is no high row)
//   out_last    last beat of the image
//   Within a level, out_y rises, and for each out_y columns go L0 H0 L1 H1 ...
// Reset (rst): synchronous, active high, one clock is enough at any time. The image in progress is dropped with its
//   output, and a configuration offered in that clock is not taken; the next one may follow in the next clock.
//
// Parameters: DW sample width, LW log2 of the largest number of columns (6 to 16), LH bits of the row count (6 or more).
// Memories: synchronous read, except the output FIFO of 32 beats, a small distributed RAM.

// ------------------------------------------------------------------------- y = x + round(c (a + b)), 3 clocks
module dwt_lift #(
    parameter int W = 22,
    parameter logic signed [17:0] C = 18'sd0
) (
    input  logic                clk,
    input  logic signed [W-1:0] x, a, b,
    output logic signed [W-1:0] y
);
    logic signed [W-1:0]  x1, x2;
    logic signed [W:0]    s;
    logic signed [W+18:0] p;
    always_ff @(posedge clk) begin
        s  <= (W+1)'(a) + (W+1)'(b);
        x1 <= x;
        p  <= s * C;
        x2 <= x1;
        y  <= x2 + W'((p + (W+19)'(32768)) >>> 16);
    end
endmodule


// ------------------------------------------------------------------------- one write port, one read port
module dwt_ram #(
    parameter int W = 22, AW = 12
) (
    input  logic          clk,
    input  logic          we,
    input  logic [AW-1:0] wa, ra,
    input  logic [W-1:0]  d,
    output logic [W-1:0]  q
);
    logic [W-1:0] m [0:(1<<AW)-1];
    always_ff @(posedge clk) begin
        if (we) m[wa] <= d;
        q <= m[ra];
    end
endmodule


// ------------------------------------------------------------------------- top
module dwt97 #(
    parameter int DW = 12,
    parameter int LW = 12,
    parameter int LH = 13,
    localparam int W = DW + 10
) (
    input  logic                 clk,
    input  logic                 rst,
    input  logic                 cfg_valid,
    output logic                 cfg_ready,
    input  logic [LW:0]          cfg_cols,
    input  logic [LH-1:0]        cfg_rows,
    input  logic [2:0]           cfg_levels,
    output logic                 cfg_err,
    input  logic                 in_valid,
    output logic                 in_ready,
    input  logic signed [DW-1:0] in_data,
    output logic                 out_valid,
    input  logic                 out_ready,
    output logic [2:0]           out_level,
    output logic                 out_hcol,
    output logic [LW-2:0]        out_x,
    output logic [LH-2:0]        out_y,
    output logic                 out_lo_v, out_hi_v,
    output logic signed [W-1:0]  out_lo, out_hi,
    output logic                 out_last
);
    localparam int NL = 5;
    // lifting constants and K = 1.230174104914001, 16 fraction bits
    localparam logic signed [17:0] CA  = -18'sd103949;          // A  = -1.586134342059924
    localparam logic signed [17:0] CB  = -18'sd3472;            // B  = -0.052980118572961
    localparam logic signed [17:0] CG  =  18'sd57862;           // G  =  0.882911075530934
    localparam logic signed [17:0] CD  =  18'sd29066;           // D  =  0.443506852043971
    localparam logic signed [17:0] CK2 =  18'sd99177;           // K^2
    localparam logic signed [17:0] CI2 =  18'sd43306;           // 1 / K^2

    // Every level has its own part of a buffer, half as large as that of the level before: the address starts with
    // one 1 per level. AW address bits; idx has AW-1-l bits at level l.
    function automatic logic [LW:0] base(input logic [2:0] l);
        return ~({(LW+1){1'b1}} >> l);
    endfunction

    // ------------------------------------------------------------ image
    logic                    active, setup;
    logic [2:0]              sl, top;               // level being set up; last level
    logic [LW:0]             sw;
    logic [LH-1:0]           sh;
    logic [NL-1:0][LW:0]     w;                     // columns and rows of every level
    logic [NL-1:0][LH-1:0]   h;
    logic                    cfg_ok, image_done;
    logic                    go;                    // clears the state of all levels
    assign cfg_ready = !active;
    assign cfg_ok    = cfg_levels != 0 && cfg_levels <= 3'(NL) && cfg_cols <= (LW+1)'(1 << LW)
                       && cfg_cols > (LW+1)'(9'd1 << (cfg_levels - 1'b1))
                       && cfg_rows > LH'(9'd1 << (cfg_levels - 1'b1));
    assign go        = cfg_valid && cfg_ready && cfg_ok;
    always_ff @(posedge clk) begin
        cfg_err <= cfg_valid && cfg_ready && !cfg_ok && !rst;
        if (go) begin
            active <= 1'b1;
            setup  <= 1'b1;
            sl     <= '0;
            top    <= cfg_levels - 1'b1;
            sw     <= cfg_cols;
            sh     <= cfg_rows;
        end else if (setup) begin
            w[sl] <= sw;
            h[sl] <= sh;
            sw    <= (sw >> 1) + (LW+1)'(sw[0]);
            sh    <= (sh >> 1) + LH'(sh[0]);
            sl    <= sl + 1'b1;
            if (sl == 3'(NL-1)) setup <= 1'b0;
        end else if (image_done) active <= 1'b0;
        if (rst) begin
            active <= 1'b0;
            setup  <= 1'b0;
        end
    end

    // ------------------------------------------------------------ fill of the buffers
    logic [NL-1:0][1:0]      lb_cnt;                // complete rows in the row buffer of a level, 0..2
    logic [NL-1:0][1:0]      lb_used;               // the same with those on their way from the column engine
    logic [NL-1:0]           lb_ws, lb_rs;          // row written, row read
    logic [NL-1:0]           lb_take, lb_inc, lb_dec;
    logic [NL-1:0][1:0]      rb_used, rb_cnt;       // row pairs reserved, row pairs complete
    logic [NL-1:0]           rb_take, rb_inc, rb_dec;
    logic [NL-1:0]           lb_full, rb_full;      // no room for another row, or row pair
    always_comb for (int l = 0; l < NL; l++) begin
        lb_full[l] = (lb_used[l] == 2'd2);
        rb_full[l] = (rb_used[l] == 2'd2);
    end
    always_ff @(posedge clk)
        for (int l = 0; l < NL; l++) begin
            lb_cnt[l]  <= lb_cnt[l] + 2'(lb_inc[l]) - 2'(lb_dec[l]);
            lb_used[l] <= lb_used[l] + 2'(lb_take[l]) - 2'(lb_dec[l]);
            lb_ws[l]   <= lb_ws[l] ^ lb_inc[l];
            lb_rs[l]   <= lb_rs[l] ^ lb_dec[l];
            rb_used[l] <= rb_used[l] + 2'(rb_take[l]) - 2'(rb_dec[l]);
            rb_cnt[l]  <= rb_cnt[l] + 2'(rb_inc[l]) - 2'(rb_dec[l]);
            if (rst || go) begin
                lb_cnt[l]  <= '0;
                lb_used[l] <= '0;
                lb_ws[l]   <= 1'b0;
                lb_rs[l]   <= 1'b0;
                rb_used[l] <= '0;
                rb_cnt[l]  <= '0;
            end
        end

    // ------------------------------------------------------------ input rows
    logic [LW-1:0]           ix;
    logic [LH-1:0]           iy;
    logic                    in_go, in_eol;
    assign in_ready = active && !setup && iy != h[0] && !lb_full[0];
    assign in_go    = in_valid && in_ready;
    assign in_eol   = in_go && (LW+1)'(ix) + 1'b1 == w[0];
    always_ff @(posedge clk) begin
        if (in_go) ix <= in_eol ? '0 : ix + 1'b1;
        if (in_eol) iy <= iy + 1'b1;
        if (rst || go) begin
            ix <= '0;
            iy <= '0;
        end
    end

    // ------------------------------------------------------------ row engine: choice of the next row
    logic                    r_on;
    logic [2:0]              rl, r_pick;
    logic                    r_any;
    logic [NL-1:0][LH-1:0]   ry;                    // next row of every level
    logic [LH-1:0]           yr;                    // row at work
    logic [LW:0]             wr;                    // its length
    logic [NL-1:0]           ry_odd;
    logic [LW-1:0]           rx;                    // pair in the row
    logic                    r_end;
    assign yr    = ry[rl];
    assign wr    = w[rl];
    assign r_end = r_on && (LW+1)'({rx, 1'b0}) + 2'd2 >= wr;
    always_comb begin
        for (int l = 0; l < NL; l++) ry_odd[l] = 1'(ry[l]);
        r_any  = 1'b0;
        r_pick = '0;
        for (int l = 0; l < NL; l++) if (lb_cnt[l] != 0 && (ry_odd[l] || !rb_full[l])) begin
            r_any  = 1'b1;                          // the deepest level that can go
            r_pick = 3'(l);
        end
        rb_take = '0;
        lb_dec  = '0;
        for (int l = 0; l < NL; l++) begin
            rb_take[l] = !r_on && r_any && r_pick == 3'(l) && !ry_odd[l];
            lb_dec[l]  = r_end && rl == 3'(l);
        end
    end
    always_ff @(posedge clk) begin
        if (!r_on) begin
            r_on <= r_any;
            rl   <= r_pick;
            rx   <= '0;
        end else begin
            rx <= rx + 1'b1;
            if (r_end) begin
                r_on   <= 1'b0;
                ry[rl] <= yr + 1'b1;
            end
        end
        if (rst || go) begin
            r_on <= 1'b0;
            ry   <= '0;
        end
    end

    // row buffers: even and odd samples in separate memories
    logic [1:0][DW-1:0]      ib_q;
    logic [1:0][W-1:0]       lb_q;
    logic                    ll_we;                 // LL sample from the column engine
    logic [2:0]              ll_l;                  // level it is an input of
    logic [LW-1:0]           ll_x;
    logic signed [W-1:0]     ll_d;
    logic [LW-1:0]           lb_ra, lb_wa;
    assign lb_ra = LW'(base(rl - 1'b1) >> 1)   | (LW'(lb_rs[rl]) << (4'(LW-1) - 4'(rl))) | rx;
    assign lb_wa = LW'(base(ll_l - 1'b1) >> 1) | (LW'(lb_ws[ll_l]) << (4'(LW-1) - 4'(ll_l))) | (ll_x >> 1);
    for (genvar b = 0; b < 2; b++) begin : g_lb
        dwt_ram #(.W(DW), .AW(LW)) u_in (.clk(clk), .we(in_go && ix[0] == 1'(b)), .wa({lb_ws[0], ix[LW-1:1]}),
                                         .ra({lb_rs[0], rx[LW-2:0]}), .d(in_data), .q(ib_q[b]));
        dwt_ram #(.W(W), .AW(LW)) u_ll (.clk(clk), .we(ll_we && ll_x[0] == 1'(b)), .wa(lb_wa), .ra(lb_ra),
                                        .d(ll_d), .q(lb_q[b]));
    end

    // ------------------------------------------------------------ row engine: pipeline
    // the pairs of a row follow each other without a gap, so the next pair is always one stage behind
    typedef struct packed {
        logic           first, last, odd;           // odd: the last pair has no odd sample
        logic [2:0]     l;
        logic           slot, par;                  // place in the row-pair buffer: pair, row of the pair
        logic           full;                       // completes a pair of rows
        logic [LW-1:0]  x;
    } rtag_t;
    rtag_t                   rt0;
    rtag_t [16:1]            rt;
    logic [16:1]             rv;                    // pair in a stage
    logic signed [W-1:0]     re2, ro2, re3, ro3, re6, rd1, rd1p, rs1, rs1p, rd1x, rs1x, rd2, rd2p, rs2, rd2y;
    logic [2:0][W-1:0]       re_z;
    logic [3:0][W-1:0]       rd1_z;
    logic [2:0][W-1:0]       rs1_z, rd2_z;
    always_comb begin
        rt0.first = (rx == 0);
        rt0.last  = r_end;
        rt0.odd   = r_end && wr[0];
        rt0.l     = rl;
        rt0.slot  = yr[1];
        rt0.par   = yr[0];
        rt0.full  = r_end && (yr[0] || yr + 1'b1 == h[rl]);
        rt0.x     = rx;
    end
    always_ff @(posedge clk) begin
        rt    <= {rt[15:1], rt0};
        rv    <= rst ? '0 : {rv[15:1], r_on};
        re2   <= (rt[1].l == 0) ? W'($signed({ib_q[0], 6'd0})) : lb_q[0];
        ro2   <= (rt[1].l == 0) ? W'($signed({ib_q[1], 6'd0})) : lb_q[1];
        re3   <= re2;
        ro3   <= ro2;
        re_z  <= {re_z[1:0], re3};
        rd1p  <= rd1;
        rd1_z <= {rd1_z[2:0], rd1};
        rs1p  <= rs1;
        rs1_z <= {rs1_z[1:0], rs1p};
        rd2p  <= rd2;
        rd2_z <= {rd2_z[1:0], rd2};
    end
    assign re6  = re_z[2];
    assign rd1x = rd1_z[3];
    assign rs1x = rs1_z[2];
    assign rd2y = rd2_z[2];
    dwt_lift #(.W(W), .C(CA)) u_r1 (.clk(clk), .x(ro3), .a(re3), .b(rt[3].last ? re3 : re2), .y(rd1));
    dwt_lift #(.W(W), .C(CB)) u_r2 (.clk(clk), .x(re6), .a(rt[6].first ? rd1 : rd1p), .b(rt[6].odd ? rd1p : rd1), .y(rs1));
    dwt_lift #(.W(W), .C(CG)) u_r3 (.clk(clk), .x(rd1x), .a(rs1p), .b(rt[10].last ? rs1p : rs1), .y(rd2));
    dwt_lift #(.W(W), .C(CD)) u_r4 (.clk(clk), .x(rs1x), .a(rt[13].first ? rd2 : rd2p), .b(rt[13].odd ? rd2p : rd2), .y(rs2));

    // ------------------------------------------------------------ row pairs: [row of the pair][low, high]
    logic [LW:0]             rb_wa, rb_ra;
    logic [1:0][1:0][W-1:0]  rb_q;
    assign rb_wa = base(rt[16].l) | ((LW+1)'(rt[16].slot) << (4'(LW-1) - 4'(rt[16].l))) | (LW+1)'(rt[16].x);
    for (genvar r = 0; r < 2; r++) begin : g_rb
        dwt_ram #(.W(W), .AW(LW+1)) u_lo (.clk(clk), .we(rv[16] && rt[16].par == 1'(r)), .wa(rb_wa), .ra(rb_ra),
                                          .d(rs2), .q(rb_q[r][0]));
        dwt_ram #(.W(W), .AW(LW+1)) u_hi (.clk(clk), .we(rv[16] && rt[16].par == 1'(r) && !rt[16].odd), .wa(rb_wa),
                                          .ra(rb_ra), .d(rd2y), .q(rb_q[r][1]));
    end
    always_comb for (int l = 0; l < NL; l++) rb_inc[l] = rv[16] && rt[16].full && rt[16].l == 3'(l);

    // ------------------------------------------------------------ column engine: choice of the next pass
    typedef struct packed {
        logic [2:0]     l;
        logic [LW-1:0]  x;                          // column, bit 0: high
        logic           first2, first4;             // no d1 or d2 before this one
        logic           next1, next3;               // there is a row pair behind
        logic           olast2, olast4;             // last pair, without an odd row
        logic           lo, hi, ll, last;           // coefficients that leave, LL for the next level, end of image
        logic           eol;                        // last LL sample of a row
        logic [LH-2:0]  y;
    } ctag_t;
    logic                    c_on, c_any, c_start, c_end, c_go, room;
    logic [2:0]              cl, c_pick;
    logic [NL-1:0][LH-1:0]   cn;                    // next pass of every level, 0..pairs+1
    logic [LW-1:0]           cx;
    logic [LH-1:0]           pairs, n;              // of the level at work
    logic [NL-1:0][LH-1:0]   np;                    // row pairs of every level
    logic [NL-1:0]           fin;                   // level finished
    logic [NL-1:0]           c_out;                 // the next pass gives coefficients
    ctag_t                   ct0;
    ctag_t [17:1]            ct;
    logic [17:1]             cv;                    // column in a stage
    logic [NL-1:0]           h_odd;
    always_comb begin
        for (int l = 0; l < NL; l++) begin
            h_odd[l] = 1'(h[l]);
            np[l]  = (h[l] >> 1) + LH'(h_odd[l]);
            fin[l] = (cn[l] == np[l] + 2'd2);
            c_out[l] = (cn[l] >= 2);
        end
        c_any  = 1'b0;
        c_pick = '0;
        for (int l = 0; l < NL; l++)
            if (3'(l) <= top && !fin[l] && (cn[l] >= np[l] || rb_cnt[l] != 0)
                && (!c_out[l] || 3'(l) == top || !lb_full[(l + 1) % NL])) begin
                c_any  = 1'b1;
                c_pick = 3'(l);
            end
        lb_take = '0;                               // an input row is counted when it is complete
        lb_take[0] = in_eol;
        for (int l = 1; l < NL; l++) lb_take[l] = c_start && c_pick == 3'(l - 1) && l <= int'(top) && c_out[l-1];
        for (int l = 0; l < NL; l++) rb_dec[l] = c_end && n < pairs && cl == 3'(l);
    end
    assign c_start = active && !setup && !c_on && c_any;
    assign n     = cn[cl];
    assign pairs = np[cl];
    assign c_go  = c_on && room;
    assign c_end = c_go && (LW+1)'(cx) + 1'b1 == w[cl];
    assign image_done = active && !setup && !c_on && fin[top];
    always_ff @(posedge clk) begin
        if (!c_on) begin
            c_on <= c_start;
            cl   <= c_pick;
            cx   <= '0;
        end else if (c_go) begin
            cx <= cx + 1'b1;
            if (c_end) begin
                c_on   <= 1'b0;
                cn[cl] <= cn[cl] + 1'b1;
            end
        end
        if (rst || go) begin
            c_on <= 1'b0;
            cn   <= '0;
        end
    end
    always_comb begin
        ct0.l      = cl;
        ct0.x      = cx;
        ct0.first2 = (n == 1);
        ct0.first4 = (n == 2);
        ct0.next1  = (n < pairs);
        ct0.next3  = (n <= pairs);
        ct0.olast2 = h_odd[cl] && n == pairs;
        ct0.olast4 = h_odd[cl] && n > pairs;
        ct0.lo     = (n >= 2) && (cx[0] || cl == top);
        ct0.hi     = (n >= 2) && !ct0.olast4;
        ct0.ll     = (n >= 2) && !cx[0] && cl != top;
        ct0.eol    = (LW+1)'(cx) + 2'd2 >= w[cl];
        ct0.last   = c_end && n > pairs && cl == top;
        ct0.y      = (LH-1)'(n - 2'd2);
    end
    always_ff @(posedge clk) begin
        ct <= {ct[16:1], ct0};
        cv <= rst ? '0 : {cv[16:1], c_go};
    end

    // ------------------------------------------------------------ column engine: pipeline
    // state of a column, one memory per word; each is read just before the step that uses it, and written after it
    logic signed [W-1:0]     ce, co, e1, o1, d1n, d1p, s1n, s1p, d2n, d2p, s2n, e1x, d1x, s1x, d2x;
    logic [2:0][W-1:0]       e1_z, d1_z, s1_z, d2_z;
    assign rb_ra = base(cl) | ((LW+1)'(n[0]) << (4'(LW-1) - 4'(cl))) | (LW+1)'(cx >> 1);
    always_ff @(posedge clk) begin
        ce   <= ct[1].x[0] ? rb_q[0][1] : rb_q[0][0];
        co   <= ct[1].x[0] ? rb_q[1][1] : rb_q[1][0];
        e1_z <= {e1_z[1:0], e1};
        d1_z <= {d1_z[1:0], d1p};
        s1_z <= {s1_z[1:0], s1p};
        d2_z <= {d2_z[1:0], d2n};
    end
    assign e1x = e1_z[2];
    assign d1x = d1_z[2];
    assign s1x = s1_z[2];
    assign d2x = d2_z[2];
    logic [11:1][LW:0]       ca;                    // address of a column in the state memories
    always_ff @(posedge clk) begin
        ca <= {ca[10:1], base(cl) | (LW+1)'(cx)};
    end
    dwt_ram #(.W(W), .AW(LW+1)) u_e  (.clk(clk), .we(cv[2]),  .wa(ca[2]),  .ra(ca[1]),  .d(ce),  .q(e1));
    dwt_ram #(.W(W), .AW(LW+1)) u_o  (.clk(clk), .we(cv[2]),  .wa(ca[2]),  .ra(ca[1]),  .d(co),  .q(o1));
    dwt_ram #(.W(W), .AW(LW+1)) u_d1 (.clk(clk), .we(cv[5]),  .wa(ca[5]),  .ra(ca[4]),  .d(d1n), .q(d1p));
    dwt_ram #(.W(W), .AW(LW+1)) u_s1 (.clk(clk), .we(cv[8]),  .wa(ca[8]),  .ra(ca[7]),  .d(s1n), .q(s1p));
    dwt_ram #(.W(W), .AW(LW+1)) u_d2 (.clk(clk), .we(cv[11]), .wa(ca[11]), .ra(ca[10]), .d(d2n), .q(d2p));
    dwt_lift #(.W(W), .C(CA)) u_c1 (.clk(clk), .x(o1), .a(e1), .b(ct[2].next1 ? ce : e1), .y(d1n));
    dwt_lift #(.W(W), .C(CB)) u_c2 (.clk(clk), .x(e1x), .a(ct[5].first2 ? d1n : d1p), .b(ct[5].olast2 ? d1p : d1n), .y(s1n));
    dwt_lift #(.W(W), .C(CG)) u_c3 (.clk(clk), .x(d1x), .a(s1p), .b(ct[8].next3 ? s1n : s1p), .y(d2n));
    dwt_lift #(.W(W), .C(CD)) u_c4 (.clk(clk), .x(s1x), .a(ct[11].first4 ? d2n : d2p), .b(ct[11].olast4 ? d2p : d2n), .y(s2n));

    // ------------------------------------------------------------ scaling: LL and HH, never in the same clock
    logic signed [W-1:0]     k_x, k_y;
    logic signed [17:0]      k_c;
    logic signed [W+17:0]    k_p;
    logic [2:0][W-1:0]       k_z;                   // the coefficient that needs none
    always_ff @(posedge clk) begin
        k_x <= ct[14].x[0] ? d2x : s2n;
        k_c <= ct[14].x[0] ? CK2 : CI2;
        k_p <= k_x * k_c;
        k_y <= W'((k_p + (W+18)'(32768)) >>> 16);
        k_z <= {k_z[1:0], ct[14].x[0] ? s2n : d2x};
    end
    assign ll_we = cv[17] && ct[17].ll;
    assign ll_l  = ct[17].l + 1'b1;
    assign ll_x  = ct[17].x >> 1;
    assign ll_d  = k_y;
    always_comb begin
        lb_inc    = '0;
        lb_inc[0] = in_eol;
        for (int l = 1; l < NL; l++) lb_inc[l] = ll_we && ct[17].eol && ll_l == 3'(l);
    end

    // ------------------------------------------------------------ output FIFO
    typedef struct packed {
        logic [2:0]     level;
        logic           hcol, lo_v, hi_v, last;
        logic [LW-2:0]  x;
        logic [LH-2:0]  y;
        logic [W-1:0]   lo, hi;
    } beat_t;
    beat_t                   fifo [0:31];
    beat_t                   fd, fq;
    logic [5:0]              wp, rp, held;          // held: beats in the FIFO or on their way to it
    logic                    push, pop;
    always_comb begin
        fd.level = ll_l;
        fd.hcol  = ct[17].x[0];
        fd.lo_v  = ct[17].lo;
        fd.hi_v  = ct[17].hi;
        fd.last  = ct[17].last;
        fd.x     = (LW-1)'(ct[17].x >> 1);
        fd.y     = ct[17].y;
        fd.lo    = !ct[17].lo ? '0 : ct[17].x[0] ? k_z[2] : k_y;
        fd.hi    = !ct[17].hi ? '0 : ct[17].x[0] ? k_y : k_z[2];
    end
    assign push = cv[17] && (ct[17].lo || ct[17].hi);
    assign pop  = out_valid && out_ready;
    assign room = !held[5];
    assign out_valid = (wp != rp);
    assign fq        = fifo[rp[4:0]];
    assign out_level = fq.level;
    assign out_hcol  = fq.hcol;
    assign out_x     = fq.x;
    assign out_y     = fq.y;
    assign out_lo_v  = fq.lo_v;
    assign out_hi_v  = fq.hi_v;
    assign out_lo    = fq.lo;
    assign out_hi    = fq.hi;
    assign out_last  = fq.last;
    always_ff @(posedge clk) begin
        if (push) fifo[wp[4:0]] <= fd;
        wp   <= rst ? '0 : wp + 6'(push);
        rp   <= rst ? '0 : rp + 6'(pop);
        held <= rst ? '0 : held + 6'(c_go && (ct0.lo || ct0.hi)) - 6'(pop);
    end
endmodule
