// Local tone mapping of high dynamic range video: one pixel per clock, linear RGB with 16 bits per colour in,
// sRGB with 10 bits per colour out. The logarithm of the luminance is split by a guided filter (He, Sun, Tang) into
// a base layer, smooth but with the strong edges kept, and a detail layer. Only the base is compressed.
//
// Function, for a frame of width x height pixels; round() is to nearest, halves up:
//   Y      = min(65535, round((wr R + wg G + wb B) / 2^16))
//   L      = min(65535, round(4096 log2(max(Y, 1))))                       Q4.12
//   window = the (2R+1) x (2R+1) pixels around a pixel, without those outside the frame; N = their number
//   S1, S2 = sums of L and of L^2 over the window (exact)
//   V      = N S2 - S1^2 (exact), N^2 times the variance
//   a      = V / (V + eps N^2), 0 if both are 0                            Q1.15
//   b      = (1 - a) S1 / N                                                Q4.12
//   base   = mean(a) L + mean(b), means over the window of a and b         Q4.14
//   G      = target + kbase (base - anchor) + kdetail (L - base) - L       Q.14, held in [-32, 32)
//   out    = sRGB(min(65535, round(2^G colour))) for each colour, 0..1023
// 1/N is a table of floor(2^25 / N). The logarithm, the reciprocal for a, 2^x and the sRGB curve are tables with linear
// interpolation. Their largest errors: 0.06 of a step of L, 4e-7 and 2e-5 of the value, and 0.26 of a step of the output (at
// linear values around 220 of 65535). The largest difference measured between the output and the unrounded result in
// floating point is 0.78 of a step; gen_vectors.py stops above 0.8.
//
// Pixels: a transfer on valid && ready, in raster order, in_data and out_data = {R, G, B}. out_eol marks the last
// pixel of a line, out_eof that of a frame. The output has the size of the input.
// Rate: one pixel per clock within a line. A line takes width + 2R clocks and a frame height + 2R lines, since
// the windows run out over the right and the lower border; in_ready is low in the meantime. The result of a
// pixel follows 2R lines and 2R pixels, and about 55 clocks, later. The next frame starts when the last result
// has left the pipeline (it may still wait at the output) and in_valid is high; in_ready rises one clock later. Within
// a clock in_ready does not depend on in_valid, nor out_valid on out_ready. A blocked output stops the input when 128
// results are under way.
//
// Registers: cfg_we writes cfg_wdata to cfg_addr; cfg_rdata is the register cfg_addr one clock later.
//   0  width, 1..MAXW            5  eps, Q2.14, in squares of a factor of two of luminance
//   1  height, 1..8191           6  kbase, Q2.14           8  anchor, Q4.12
//   2  wr   3  wg   4  wb, Q0.16  7  kdetail, Q2.14         9  target, Q4.12
// The upper 16 bits written to 2..9 are ignored, and so are writes to 10..15; 15 reads 0. A write shows in cfg_rdata
// from the next clock on.
//   read only, of the last frame that was read in completely; they change together, 9 clocks after its last pixel:
//   10 number of such frames, modulo 2^32     11 {largest L, smallest L}     12, 13 sum of L, lower and upper word
//   14 bit 0: a frame is under way, from the start to the transfer of its last result
// A frame uses the settings found in the clock before in_ready rises for its first pixel. No frame starts, and
// in_ready stays low, while width or height is 0; a value outside the range is stored as 0. Reset (synchronous)
// drops everything inside, sets width and height to 0, the weights to BT.709, eps to 0.25, kbase to 0.5, kdetail to 1,
// anchor and target to 65535, and clears 10..13.
//
// Parameters: R 1..16, MAXW a power of two, 16..4096. Memories: histories of (2R+1) MAXW words for each of the two
// window sums, {R, G, B, L} of 2R MAXW + 128 pixels, column sums of MAXW words.

package tm_tables;
    // Functions on 0 <= x < 1 whose tables hold the value at the start of each segment and the step to the next.
    localparam int LOG2 = 0;            // log2(1 + x)
    localparam int RCP  = 1;            // 1 / (1 + x), falling
    localparam int EXP2 = 2;            // 2^x
    localparam int SRGB = 3;            // sRGB transfer curve

    function automatic real fn(input int kind, input real x);
        if (kind == LOG2)      fn = $ln(1.0 + x) / $ln(2.0);
        else if (kind == RCP)  fn = 1.0 / (1.0 + x);
        else if (kind == EXP2) fn = $pow(2.0, x);
        else if (x <= 0.0031308) fn = 12.92 * x;
        else                   fn = 1.055 * $pow(x, 1.0 / 2.4) - 0.055;
    endfunction
endpackage

// Function table of 2^AW segments with linear interpolation over FW further bits, 3 clocks. The value has VW bits
// and is SCALE times the function; the steps have DW bits.
module tm_table #(
    parameter int  KIND  = 0,
    parameter int  AW    = 8,
    parameter int  FW    = 7,
    parameter int  VW    = 18,
    parameter int  DW    = 10,
    parameter real SCALE = 1.0
) (
    input  logic             clk,
    input  logic [AW+FW-1:0] x,
    output logic [VW-1:0]    y
);
    logic [VW+DW-1:0] rom [2**AW];
    initial begin : fill
        int unsigned p, q;
        for (int i = 0; i < 2**AW; i++) begin
            p = $rtoi(SCALE * tm_tables::fn(KIND, real'(i) / real'(2**AW)) + 0.5);
            q = $rtoi(SCALE * tm_tables::fn(KIND, real'(i + 1) / real'(2**AW)) + 0.5);
            rom[i] = {VW'(p), DW'((KIND == tm_tables::RCP) ? p - q : q - p)};
        end
    end

    logic [VW+DW-1:0] e1;
    logic [FW-1:0]    f1;
    logic [VW-1:0]    v2;
    logic [DW+FW:0]   p2;
    wire  [VW-1:0]    step = VW'(p2 >> FW);
    always_ff @(posedge clk) begin
        e1 <= rom[x[AW+FW-1:FW]];
        f1 <= x[FW-1:0];
        v2 <= e1[VW+DW-1:DW];
        p2 <= (DW+FW+1)'($signed({1'b0, e1[DW-1:0]}) * $signed({1'b0, f1}));
        y  <= (KIND == tm_tables::RCP) ? v2 - step : v2 + step;
    end
endmodule

// Shifts two numbers left by 0..3 times S, clocked: as far as the upper bits of d are 0.
module tm_shift #(
    parameter int W = 52,
    parameter int S = 1
) (
    input  logic         clk,
    input  logic [W-1:0] d,
    input  logic [W-1:0] n,
    output logic [W-1:0] qd,
    output logic [W-1:0] qn
);
    wire [W+3*S-1:0] e = {d, (3*S)'(0)};            // W may be less than 3 S
    wire z3 = e[W+3*S-1 -: 3*S] == '0;
    wire z2 = e[W+3*S-1 -: 2*S] == '0;
    wire z1 = e[W+3*S-1 -: S] == '0;
    always_ff @(posedge clk) begin
        qd <= z3 ? d << (3*S) : z2 ? d << (2*S) : z1 ? d << S : d;
        qn <= z3 ? n << (3*S) : z2 ? n << (2*S) : z1 ? n << S : n;
    end
endmodule

module tm_delay #(
    parameter int W = 8,
    parameter int D = 2
) (
    input  logic         clk,
    input  logic [W-1:0] d,
    output logic [W-1:0] q
);
    logic [D*W-1:0] r;
    always_ff @(posedge clk) r <= (D*W)'({r, d});
    assign q = r[D*W-1 -: W];
endmodule

// 1/N for N = 1..(2R+1)^2: floor(2^25 / N), one clock.
module tm_rcp_n #(
    parameter int NW = 11
) (
    input  logic          clk,
    input  logic [NW-1:0] n,
    output logic [25:0]   y
);
    logic [25:0] rom [2**NW];
    initial for (int i = 0; i < 2**NW; i++) rom[i] = (i == 0) ? '0 : 26'((1 << 25) / i);
    always_ff @(posedge clk) y <= rom[n];
endmodule

// Memory that returns words in the order they were written, 2 clocks after re. The user keeps at most DEPTH words
// inside; `restart` empties it, not together with we or re.
module tm_history #(
    parameter int W     = 16,
    parameter int DEPTH = 1024
) (
    input  logic         clk,
    input  logic         restart,
    input  logic         we,
    input  logic [W-1:0] d,
    input  logic         re,
    output logic [W-1:0] q
);
    localparam int AW = $clog2(DEPTH);
    logic [W-1:0]  mem [DEPTH];
    logic [W-1:0]  q1;
    logic [AW-1:0] wp, rp;                          // next address
    always_ff @(posedge clk) begin
        if (we) mem[wp] <= d;
        q1 <= mem[rp];
        q  <= q1;
        if (we) wp <= (wp == AW'(DEPTH - 1)) ? '0 : wp + 1'b1;
        if (re) rp <= (rp == AW'(DEPTH - 1)) ? '0 : rp + 1'b1;
        if (restart) begin
            wp <= '0;
            rp <= '0;
        end
    end
endmodule

// Sum over a window of 2R+1 lines and columns, 4 clocks. For each token that carries a column: the sum of the column
// goes up by the new value and down by the old one, which leaves the window at the top.
module tm_window #(
    parameter int R    = 16,
    parameter int MAXW = 4096,
    parameter int W    = 16,                        // bits of a value
    parameter int CW   = 22,                        // of the sum of a column
    parameter int SW   = 27                         // of the sum of a window
) (
    input  logic                    clk,
    input  logic                    valid,
    input  logic                    start,          // first token of a line: the window is empty
    input  logic                    top,            // first line: the columns are empty
    input  logic                    col,            // the token has a column, number x
    input  logic                    drop,           // the column 2R+1 before it leaves the window
    input  logic [$clog2(MAXW)-1:0] x,
    input  logic [W-1:0]            new_v,
    input  logic [W-1:0]            old_v,
    output logic [SW-1:0]           sum
);
    localparam int XW = $clog2(MAXW);
    localparam int RW = $clog2(2*R + 2);            // the last columns of the line
    logic [CW-1:0] cols [MAXW];
    logic [CW-1:0] last [2**RW];
    logic [CW-1:0] c1, c2, c3, l3;
    logic [W-1:0]  n1, o1;
    logic [XW-1:0] x1, x2;
    logic [RW-1:0] t0, t1, t2;                      // token number in the line
    logic          v1, v2, v3, s1, s2, s3, k1, k2, k3, d1, d2, d3, top1;
    assign t0 = start ? '0 : t1 + RW'(v1);
    always_ff @(posedge clk) begin
        c1   <= cols[x];
        n1   <= new_v;
        o1   <= old_v;
        x1   <= x;
        t1   <= t0;
        top1 <= top;
        {v1, s1, k1, d1} <= {valid, start, col, drop};

        c2 <= (top1 ? '0 : c1) + CW'(n1) - CW'(o1);
        x2 <= x1;
        t2 <= t1;
        {v2, s2, k2, d2} <= {v1, s1, k1, d1};

        if (v2 && k2) cols[x2] <= c2;
        if (v2)       last[t2] <= c2;
        l3 <= last[t2 - RW'(2*R + 1)];
        c3 <= c2;
        {v3, s3, k3, d3} <= {v2, s2, k2, d2};

        if (v3) sum <= (s3 ? '0 : sum) + (k3 ? SW'(c3) : '0) - (d3 ? SW'(l3) : '0);
    end
endmodule

module hdr_tonemap #(
    parameter int R    = 16,
    parameter int MAXW = 4096
) (
    input  logic        clk,
    input  logic        rst,
    input  logic        cfg_we,
    input  logic [3:0]  cfg_addr,
    input  logic [31:0] cfg_wdata,
    output logic [31:0] cfg_rdata,
    input  logic        in_valid,
    output logic        in_ready,
    input  logic [47:0] in_data,
    output logic        out_valid,
    input  logic        out_ready,
    output logic [29:0] out_data,
    output logic        out_eol,
    output logic        out_eof
);
    localparam int D   = 2*R + 1;                   // edge of the window
    localparam int XW  = $clog2(MAXW);
    localparam int CW  = $clog2(MAXW + 2*R);        // token number in a line
    localparam int YW  = 14;                        // line number, with the 2R lines behind the frame
    localparam int KW  = $clog2(D + 1);             // lines or columns in a window
    localparam int NW  = $clog2(D*D + 1);           // pixels in a window
    localparam int S1W = 16 + NW;                   // sum of L, or of b
    localparam int S2W = 32 + NW;                   // sum of L^2
    localparam int VW  = 2*NW + 30;                 // N^2 (variance + eps): (2^16 / 2)^2 N^2 and 1/16 more
    localparam int LAT = 51;                        // clocks from a token to its result

    // ---- registers ----
    logic [XW:0] width;
    logic [12:0] height;
    logic [15:0] wr, wg, wb, eps, kbase, kdetail, anchor, target;
    logic [31:0] frames, extremes;
    logic [40:0] total;                             // 4096 x 8191 x 65535 has 41 bits
    logic        active;
    always_ff @(posedge clk) begin
        if (cfg_we)
            case (cfg_addr)
                4'd0: width   <= (cfg_wdata > MAXW) ? '0 : (XW+1)'(cfg_wdata);
                4'd1: height  <= (cfg_wdata > 8191) ? '0 : cfg_wdata[12:0];
                4'd2: wr      <= cfg_wdata[15:0];
                4'd3: wg      <= cfg_wdata[15:0];
                4'd4: wb      <= cfg_wdata[15:0];
                4'd5: eps     <= cfg_wdata[15:0];
                4'd6: kbase   <= cfg_wdata[15:0];
                4'd7: kdetail <= cfg_wdata[15:0];
                4'd8: anchor  <= cfg_wdata[15:0];
                4'd9: target  <= cfg_wdata[15:0];
                default: ;
            endcase
        if (rst) begin
            width   <= '0;
            height  <= '0;
            wr      <= 16'd13933;
            wg      <= 16'd46871;
            wb      <= 16'd4732;
            eps     <= 16'd4096;
            kbase   <= 16'd8192;
            kdetail <= 16'd16384;
            anchor  <= 16'hFFFF;
            target  <= 16'hFFFF;
        end
        case (cfg_addr)
            4'd0:    cfg_rdata <= 32'(width);
            4'd1:    cfg_rdata <= 32'(height);
            4'd2:    cfg_rdata <= 32'(wr);
            4'd3:    cfg_rdata <= 32'(wg);
            4'd4:    cfg_rdata <= 32'(wb);
            4'd5:    cfg_rdata <= 32'(eps);
            4'd6:    cfg_rdata <= 32'(kbase);
            4'd7:    cfg_rdata <= 32'(kdetail);
            4'd8:    cfg_rdata <= 32'(anchor);
            4'd9:    cfg_rdata <= 32'(target);
            4'd10:   cfg_rdata <= frames;
            4'd11:   cfg_rdata <= extremes;
            4'd12:   cfg_rdata <= total[31:0];
            4'd13:   cfg_rdata <= 32'(total[40:32]);
            4'd14:   cfg_rdata <= 32'(active);
            default: cfg_rdata <= '0;
        endcase
    end

    // ---- sequencer ----
    // A frame is a raster of (width + 2R) x (height + 2R) tokens. Token (c, r) brings pixel (c, r), completes the
    // first window of pixel (c - R, r - R) and the second one of pixel (c - 2R, r - 2R), as far as they exist.
    logic          run;
    logic [LAT:0]  tv;                              // tokens in the pipeline
    logic [CW-1:0] c, c_last;
    logic [YW-1:0] r, r_last;
    logic [XW:0]   w_q;
    logic [12:0]   h_q;
    logic [15:0]   wr_q, wg_q, wb_q, eps_q, kbase_q, kdetail_q, anchor_q, target_q;
    logic [7:0]    room;                            // free places in the output FIFO, less the results under way
    logic          pop;

    wire has_pix = c < CW'(w_q) && r < YW'(h_q);
    wire has_out = c >= CW'(2*R) && r >= YW'(2*R);
    wire go      = run && room != '0 && (in_valid || !has_pix);
    assign in_ready = run && room != '0 && has_pix;

    wire col1  = c < CW'(w_q);
    wire drop1 = c >= CW'(D);
    wire old1  = col1 && r >= YW'(D);
    wire col2  = c >= CW'(R) && c < CW'(w_q) + CW'(R) && r >= YW'(R);
    wire new2  = col2 && r < YW'(h_q) + YW'(R);
    wire drop2 = c >= CW'(R + D);
    wire old2  = col2 && r >= YW'(R + D);

    // lines and columns in the two windows; the counts of the lines are those of line r
    logic [KW-1:0] nx1, nx2, ny1, ny2;
    wire line_end = c == c_last;
    wire begin_frame = !run && tv == '0 && in_valid && width != '0 && height != '0;
    always_ff @(posedge clk) begin
        if (begin_frame) begin
            run    <= 1'b1;
            c      <= '0;
            r      <= '0;
            w_q    <= width;
            h_q    <= height;
            c_last <= CW'(width) + CW'(2*R - 1);
            r_last <= YW'(height) + YW'(2*R - 1);
            ny1    <= KW'(1);
            ny2    <= '0;
            {wr_q, wg_q, wb_q, eps_q}                 <= {wr, wg, wb, eps};
            {kbase_q, kdetail_q, anchor_q, target_q} <= {kbase, kdetail, anchor, target};
        end else if (go) begin
            c <= line_end ? '0 : c + 1'b1;
            if (line_end) begin
                r   <= r + 1'b1;
                ny1 <= ny1 + KW'(r + 1'b1 < YW'(h_q)) - KW'(r + 1'b1 >= YW'(D));
                ny2 <= ny2 + KW'(r + 1'b1 >= YW'(R) && r + 1'b1 < YW'(h_q) + YW'(R)) - KW'(r + 1'b1 >= YW'(R + D));
                if (r == r_last) run <= 1'b0;
            end
        end
        room   <= room - 8'(go && has_out) + 8'(pop);
        tv     <= {tv[LAT-1:0], go};
        active <= run || room != 8'd128;
        if (rst) begin
            run    <= 1'b0;
            room   <= 8'd128;
            tv     <= '0;
            active <= 1'b0;
        end
    end

    // The number at the end of a name is the clock in which the value is valid; clock 0 follows the token.
    logic          start0, top0, col10, drop10, old10, pix0, last0, first0, top20, col20, new20, drop20, old20, out0, eol0, eof0;
    logic [XW-1:0] x10, x20;
    logic [KW-1:0] ny10, ny20;
    logic [47:0]   rgb0;
    always_ff @(posedge clk) begin
        first0 <= c == '0 && r == '0;
        start0 <= c == '0;
        top0   <= r == '0;
        pix0   <= has_pix;
        last0  <= c + 1'b1 == CW'(w_q) && r + 1'b1 == YW'(h_q);
        col10  <= col1;
        drop10 <= drop1;
        old10  <= old1;
        x10    <= XW'(c);
        ny10   <= ny1;
        top20  <= r == YW'(R);
        col20  <= col2;
        new20  <= new2;
        drop20 <= drop2;
        old20  <= old2;
        x20    <= XW'(c - CW'(R));
        ny20   <= ny2;
        out0   <= has_out;
        eol0   <= line_end;
        eof0   <= line_end && r == r_last;
        rgb0   <= in_data;
    end

    // ---- luminance and its logarithm ----
    logic [31:0] pr1, pg1, pb1;
    logic [33:0] y2;
    logic [15:0] y3;
    logic [3:0]  e3, e4, e7;
    logic [14:0] m4;
    logic [16:0] f7;
    logic [15:0] l8;
    wire [16:0] l7 = {1'b0, e7, 12'd0} + 17'((18'(f7) + 18'd16) >> 5);
    always_ff @(posedge clk) begin
        pr1 <= 32'($signed({1'b0, rgb0[47:32]}) * $signed({1'b0, wr_q}));
        pg1 <= 32'($signed({1'b0, rgb0[31:16]}) * $signed({1'b0, wg_q}));
        pb1 <= 32'($signed({1'b0, rgb0[15:0]})  * $signed({1'b0, wb_q}));
        y2  <= 34'(pr1) + 34'(pg1) + 34'(pb1) + 34'h8000;
        y3  <= (y2[33:32] != '0) ? 16'hFFFF : y2[31:16];
        e4  <= e3;
        m4  <= 15'(y3 << (4'd15 - e3));             // without the leading one
        l8  <= l7[16] ? 16'hFFFF : l7[15:0];
    end
    always_comb begin
        e3 = '0;
        for (int i = 1; i < 16; i++) if (y3[i]) e3 = 4'(i);
    end
    tm_table #(.KIND(tm_tables::LOG2), .AW(8), .FW(7), .VW(17), .DW(10), .SCALE(131072.0)) t_log (
        .clk, .x(m4), .y(f7));
    tm_delay #(.W(4), .D(3)) l_e (.clk, .d(e4), .q(e7));

    // ---- statistics ----
    logic        pix8, pix8_d, first8, last8;
    logic [15:0] low, high;
    logic [40:0] acc;
    wire [15:0]  low8  = (first8 || l8 < low)  ? l8 : low;
    wire [15:0]  high8 = (first8 || l8 > high) ? l8 : high;
    wire [40:0]  acc8  = (first8 ? '0 : acc) + 41'(l8);
    tm_delay #(.W(2), .D(8)) l_st (.clk, .d({first0, last0}), .q({first8, last8}));
    assign pix8 = tv[8] && pix8_d;
    tm_delay #(.W(1), .D(8)) l_pix (.clk, .d(pix0), .q(pix8_d));
    always_ff @(posedge clk) begin
        if (pix8) begin
            low  <= low8;
            high <= high8;
            acc  <= acc8;
        end
        if (rst) begin
            frames   <= '0;
            extremes <= '0;
            total    <= '0;
        end else if (pix8 && last8) begin
            frames   <= frames + 1'b1;
            extremes <= {high8, low8};
            total    <= acc8;
        end
    end

    // ---- first window: sums of L and L^2, number of pixels ----
    logic [15:0]    old8, n9, o9;
    logic [31:0]    nn9, oo9;
    logic           old6, start9, top9, col9, drop9, start11, col11, drop11;
    logic [XW-1:0]  x9;
    logic [KW-1:0]  nx12, ny12;
    logic [NW-1:0]  n13;
    logic [S1W-1:0] sum13;
    logic [S2W-1:0] sqs13;
    tm_delay #(.W(1), .D(6)) l_o6 (.clk, .d(old10), .q(old6));
    tm_history #(.W(16), .DEPTH(D * MAXW)) u_hist1 (
        .clk, .restart(begin_frame), .we(pix8), .d(l8), .re(tv[6] && old6), .q(old8));
    logic           o7, o8;
    always_ff @(posedge clk) begin
        o7  <= old6;
        o8  <= o7;
        n9  <= pix8_d ? l8 : '0;
        o9  <= o8 ? old8 : '0;
        nn9 <= pix8_d ? 32'($signed({1'b0, l8}) * $signed({1'b0, l8})) : '0;
        oo9 <= o8 ? 32'($signed({1'b0, old8}) * $signed({1'b0, old8})) : '0;
    end
    tm_delay #(.W(4 + XW), .D(9)) l_t9 (.clk, .d({start0, top0, col10, drop10, x10}), .q({start9, top9, col9, drop9, x9}));
    tm_window #(.R(R), .MAXW(MAXW), .W(16), .CW(16 + KW), .SW(S1W)) u_sum (
        .clk, .valid(tv[9]), .start(start9), .top(top9), .col(col9), .drop(drop9), .x(x9), .new_v(n9), .old_v(o9), .sum(sum13));
    tm_window #(.R(R), .MAXW(MAXW), .W(32), .CW(32 + KW), .SW(S2W)) u_sqs (
        .clk, .valid(tv[9]), .start(start9), .top(top9), .col(col9), .drop(drop9), .x(x9), .new_v(nn9), .old_v(oo9), .sum(sqs13));
    tm_delay #(.W(3), .D(2)) l_t11 (.clk, .d({start9, col9, drop9}), .q({start11, col11, drop11}));
    tm_delay #(.W(KW), .D(12)) l_ny1 (.clk, .d(ny10), .q(ny12));
    always_ff @(posedge clk) begin
        if (tv[11]) nx12 <= (start11 ? '0 : nx12) + KW'(col11) - KW'(drop11);
        n13 <= NW'(nx12 * ny12);
    end

    // ---- a and b ----
    localparam int HW = S2W - 22;                   // upper part of the sum of the squares
    logic [NW+21:0]    pl14;
    logic [NW+HW-1:0]  ph14;
    logic [2*S1W-1:0]  sq14, sq15;
    logic [2*NW-1:0]   nn14;
    logic [25:0]       rn14;
    logic [S1W-1:0]    s14;
    logic [NW+S2W-1:0] v15;
    logic [2*NW+15:0]  ee15, ee16;
    logic [S1W+25:0]   me15;
    logic [VW-1:0]     v16;
    logic [18:0]       mean16, mean26;              // Q4.15
    logic [VW-1:0]     n17, d17, n18, d18, n19, d19, n20, d20;
    logic [24:0]       n23, rcp23;
    logic [49:0]       pa24;
    logic [15:0]       a25, a26, na26, a28, b28;    // Q1.15, Q4.12
    logic [34:0]       pb27;
    always_ff @(posedge clk) begin
        pl14   <= (NW+22)'($signed({1'b0, n13}) * $signed({1'b0, sqs13[21:0]}));
        ph14   <= (NW+HW)'($signed({1'b0, n13}) * $signed({1'b0, sqs13[S2W-1:22]}));
        sq14   <= (2*S1W)'($signed({1'b0, sum13}) * $signed({1'b0, sum13}));
        nn14   <= (2*NW)'($signed({1'b0, n13}) * $signed({1'b0, n13}));
        s14    <= sum13;
        v15    <= {ph14, 22'd0} + (NW+S2W)'(pl14);
        sq15   <= sq14;
        ee15   <= (2*NW+16)'($signed({1'b0, nn14}) * $signed({1'b0, eps_q}));
        me15   <= (S1W+26)'($signed({1'b0, s14}) * $signed({1'b0, rn14}));
        v16    <= VW'(v15 - (NW+S2W)'(sq15));
        ee16   <= ee15;
        mean16 <= 19'((me15 + (S1W+26)'(1 << 21)) >> 22);
        n17    <= v16;
        d17    <= v16 + VW'({ee16, 10'd0});
    end
    tm_rcp_n #(.NW(NW)) u_rn1 (.clk, .n(n13), .y(rn14));
    // shift both until the denominator has its leading one at the top
    tm_shift #(.W(VW), .S(16)) u_n1 (.clk, .d(d17), .n(n17), .qd(d18), .qn(n18));
    tm_shift #(.W(VW), .S(4))  u_n2 (.clk, .d(d18), .n(n18), .qd(d19), .qn(n19));
    tm_shift #(.W(VW), .S(1))  u_n3 (.clk, .d(d19), .n(n19), .qd(d20), .qn(n20));
    tm_table #(.KIND(tm_tables::RCP), .AW(10), .FW(13), .VW(25), .DW(14), .SCALE(16777216.0)) t_rcp (
        .clk, .x(d20[VW-2 -: 23]), .y(rcp23));
    tm_delay #(.W(25), .D(3))  l_n (.clk, .d(n20[VW-1 -: 25]), .q(n23));
    tm_delay #(.W(19), .D(10)) l_m (.clk, .d(mean16), .q(mean26));
    always_ff @(posedge clk) begin
        pa24 <= 50'($signed({1'b0, n23}) * $signed({1'b0, rcp23}));
        a25  <= 16'((pa24 + 50'(34'h1_0000_0000)) >> 33);
        a26  <= a25;
        na26 <= 16'h8000 - a25;
        pb27 <= 35'($signed({1'b0, na26}) * $signed({1'b0, mean26}));
        b28  <= 16'((36'(pb27) + 36'h20000) >> 18);
    end
    tm_delay #(.W(16), .D(2)) l_a (.clk, .d(a26), .q(a28));

    // ---- second window: means of a and b ----
    logic           new28, old26, o27, o28, start28, top28, col28, drop28, start30, col30, drop30, g28;
    logic [XW-1:0]  x28;
    logic [15:0]    ao28, bo28;
    logic [KW-1:0]  nx31, ny31;
    logic [NW-1:0]  n32;
    logic [S1W-1:0] sa32, sb32, sa33, sb33;
    logic [25:0]    rn33;
    logic [S1W+25:0] pa34, pb34;
    logic [17:0]    ma35, mb35;                     // Q1.17, Q4.14
    tm_delay #(.W(1), .D(28)) l_w28 (.clk, .d(new20), .q(g28));
    tm_delay #(.W(1), .D(26)) l_o26 (.clk, .d(old20), .q(old26));
    assign new28 = tv[28] && g28;
    tm_history #(.W(32), .DEPTH(D * MAXW)) u_hist2 (
        .clk, .restart(begin_frame), .we(new28), .d({a28, b28}), .re(tv[26] && old26), .q({ao28, bo28}));
    tm_delay #(.W(4 + XW), .D(28)) l_t28 (
        .clk, .d({start0, top20, col20, drop20, x20}), .q({start28, top28, col28, drop28, x28}));
    tm_window #(.R(R), .MAXW(MAXW), .W(16), .CW(16 + KW), .SW(S1W)) u_a (
        .clk, .valid(tv[28]), .start(start28), .top(top28), .col(col28), .drop(drop28), .x(x28),
        .new_v(g28 ? a28 : 16'd0), .old_v(o28 ? ao28 : 16'd0), .sum(sa32));
    tm_window #(.R(R), .MAXW(MAXW), .W(16), .CW(16 + KW), .SW(S1W)) u_b (
        .clk, .valid(tv[28]), .start(start28), .top(top28), .col(col28), .drop(drop28), .x(x28),
        .new_v(g28 ? b28 : 16'd0), .old_v(o28 ? bo28 : 16'd0), .sum(sb32));
    tm_delay #(.W(3), .D(2)) l_t30 (.clk, .d({start28, col28, drop28}), .q({start30, col30, drop30}));
    tm_delay #(.W(KW), .D(31)) l_ny2 (.clk, .d(ny20), .q(ny31));
    tm_rcp_n #(.NW(NW)) u_rn2 (.clk, .n(n32), .y(rn33));
    always_ff @(posedge clk) begin
        o27 <= old26;
        o28 <= o27;
        if (tv[30]) nx31 <= (start30 ? '0 : nx31) + KW'(col30) - KW'(drop30);
        n32  <= NW'(nx31 * ny31);
        sa33 <= sa32;
        sb33 <= sb32;
        pa34 <= (S1W+26)'($signed({1'b0, sa33}) * $signed({1'b0, rn33}));
        pb34 <= (S1W+26)'($signed({1'b0, sb33}) * $signed({1'b0, rn33}));
        ma35 <= 18'((pa34 + (S1W+26)'(1 << 22)) >> 23);
        mb35 <= 18'((pb34 + (S1W+26)'(1 << 22)) >> 23);
    end

    // ---- pixels wait for their base ----
    logic [47:0] rgb8, rgb35, rgb45;
    logic [15:0] l35;
    logic        out33;
    tm_delay #(.W(48), .D(8)) l_rgb (.clk, .d(rgb0), .q(rgb8));
    tm_delay #(.W(1), .D(33)) l_o33 (.clk, .d(out0), .q(out33));
    tm_history #(.W(64), .DEPTH(2 * R * MAXW + 128)) u_pixels (
        .clk, .restart(begin_frame), .we(pix8), .d({rgb8, l8}), .re(tv[33] && out33), .q({rgb35, l35}));

    // ---- base, detail, gain ----
    logic [33:0]        pl36;
    logic [15:0]        l36;
    logic [17:0]        mb36;
    logic [18:0]        base37;                     // Q5.14
    logic [15:0]        l37;
    logic signed [19:0] bd38, de38;                 // Q5.14
    logic signed [36:0] pk39, pd39;                 // Q9.28
    logic signed [37:0] t40;
    logic [15:0]        l40;
    logic signed [24:0] g41;                        // Q10.14
    logic signed [5:0]  gi42, gi46;
    logic [13:0]        gf42;
    logic [16:0]        m45;
    tm_delay #(.W(16), .D(3)) l_l (.clk, .d(l37), .q(l40));
    always_ff @(posedge clk) begin
        pl36   <= 34'($signed({1'b0, ma35}) * $signed({1'b0, l35}));
        l36    <= l35;
        mb36   <= mb35;
        base37 <= 19'((pl36 + 34'h4000) >> 15) + 19'(mb36);
        l37    <= l36;
        bd38   <= $signed({1'b0, base37}) - $signed({2'b00, anchor_q, 2'b00});
        de38   <= $signed({2'b00, l37, 2'b00}) - $signed({1'b0, base37});
        pk39   <= 37'(bd38 * $signed({1'b0, kbase_q}));
        pd39   <= 37'(de38 * $signed({1'b0, kdetail_q}));
        t40    <= 38'(pk39) + 38'(pd39);
        g41    <= 25'((t40 + 38'sd8192) >>> 14) + $signed({7'd0, target_q, 2'b00}) - $signed({7'd0, l40, 2'b00});
        {gi42, gf42} <= (g41 > 25'sh7FFFF) ? 20'h7FFFF : (g41 < -25'sh80000) ? 20'h80000 : g41[19:0];
    end
    tm_table #(.KIND(tm_tables::EXP2), .AW(8), .FW(6), .VW(17), .DW(9), .SCALE(65536.0)) t_exp (.clk, .x(gf42), .y(m45));
    tm_delay #(.W(6), .D(4))   l_gi  (.clk, .d(gi42), .q(gi46));
    tm_delay #(.W(48), .D(10)) l_c   (.clk, .d(rgb35), .q(rgb45));

    // ---- colours ----
    logic [29:0] pix51;
    for (genvar k = 0; k < 3; k++) begin : g_colour
        logic [32:0] p46;                           // colour * 2^x, 16 fractional bits
        logic [32:0] h47;                           // twice the result, not rounded
        logic        big47;
        logic [15:0] lin48;
        logic [17:0] s51;                           // Q10.8
        wire  [5:0]  sh46 = 6'd15 - 6'(gi46);       // for gi < 16
        always_ff @(posedge clk) begin
            p46   <= 33'($signed({1'b0, rgb45[16*k +: 16]}) * $signed({1'b0, m45}));
            big47 <= gi46 >= 6'sd16 && p46 != '0;
            h47   <= p46 >> sh46;
            lin48 <= (big47 || h47 >= 33'd131069) ? 16'hFFFF : 16'((h47 + 1'b1) >> 1);
        end
        tm_table #(.KIND(tm_tables::SRGB), .AW(10), .FW(6), .VW(18), .DW(12), .SCALE(261888.0)) t_srgb (
            .clk, .x(lin48), .y(s51));
        assign pix51[10*k +: 10] = 10'((19'(s51) + 19'd128) >> 8);
    end

    // ---- output FIFO, 128 entries, clocked read ----
    logic [31:0] fifo [128];
    logic [6:0]  wp, rp;
    logic [7:0]  fill;
    logic        out51, eol51, eof51;
    wire         push = tv[LAT] && out51;
    wire         take = fill != '0 && (!out_valid || out_ready);
    assign pop = out_valid && out_ready;
    tm_delay #(.W(3), .D(LAT)) l_out (.clk, .d({out0, eol0, eof0}), .q({out51, eol51, eof51}));
    always_ff @(posedge clk) begin
        if (push) fifo[wp] <= {eof51, eol51, pix51};
        if (take) {out_eof, out_eol, out_data} <= fifo[rp];
        wp        <= wp + 7'(push);
        rp        <= rp + 7'(take);
        fill      <= fill + 8'(push) - 8'(take);
        out_valid <= take || (out_valid && !out_ready);
        if (rst) begin
            wp        <= '0;
            rp        <= '0;
            fill      <= '0;
            out_valid <= 1'b0;
        end
    end
endmodule
