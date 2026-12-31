// superres_cnn: streaming convolutional network that doubles the width and height of an 8-bit luma image (the FSRCNN structure).
//
// Layers, D = 12, S = 8, M = 1 by default; each is a 16-bit fixed-point convolution over zero-padded images:
//   1 extract  5 x 5, 1 -> D     2 shrink  1 x 1, D -> S     3 map  3 x 3, S -> S (M times)     4 expand  1 x 1, S -> D
//   5 upsample transposed convolution 9 x 9, stride 2, padding 4, output padding 1, D -> 1
// Layers 1 to 4 end in a parametric rectifier with a slope for each channel. All multipliers work in every clock: one pixel goes in
//   and a block of 2 x 2 comes out per clock. The network is given by the coefficients that the host loads; none are built in.
//
// Arithmetic (all numbers two's complement but the pixels)
//   layers 1 to 4   t = sat16((sum of weight * x + bias + half) >> shift)      half = 2^(shift - 1), 0 for shift 0
//                   y = t for t >= 0, else sat16((t * slope + 2^14) >> 15)
//   layer 5         pixel = ((sum + bias + half) >> shift) limited to 0..255
//   Sums are exact. Weights and slopes have 16 bits, biases 32, shifts 5; a shift belongs to a layer.
//   Layers 1, 3: y[o][r][c] = sum of w[o][i][j][k] x[i][r + j - R][c + k - R], R = 2 or 1. Layer 5: x[i][r][c] is added to
//   pixel (2 r + j - 4, 2 c + k - 4) with weight w[i][j][k].
//
// Coefficient port (wr_valid, wr_ready): wr_addr counts through the layers in order; each has its weights, one bias per output channel,
//   one slope per output channel (not layer 5) and the shift. Order of the weights: layer 1 [o][j][k], 2 and 4 [o][i], 3 [o][i][j][k],
//   5 [i][j][k]. Other addresses do nothing. wr_ready is low from the first pixel of a frame until its last result has left the
//   arithmetic. A write taken together with the first pixel counts for that frame. The coefficients have no reset value.
// Input (in_valid, in_ready): the pixels row by row. in_width and in_height are taken with the first pixel of a frame; both must be 8 or
//   more, in_width at most MAXW, in_height at most 2047.
// Output (out_valid, out_ready): one word per input pixel in the same order, out_data = {(1,1), (1,0), (0,1), (0,0)}, 8 bits each, (row,
//   column) in the block of 2 x 2. out_eol marks the last word of a row, out_eof that of the frame.
// Rate: one pixel per clock. After the last pixel of a frame in_ready is low for (M + 4) (W + 1) + LAT + 2 clocks in which the last rows
//   are finished, LAT = 71 by default. The output can be held for any time; the input then stops when the output memory is nearly full.
// Reset (rst): synchronous, active high, one clock is enough. It drops the frame in work and all output; the coefficients stay.
//   Pixels and coefficients offered while rst is high are lost.
//
// Memories: M + 1 sets of 2 or 4 rows for the 3 x 3 and 9 x 9 layers and 4 rows of pixels, one clock to read; the output memory.

// ------------------------------------------------------------------------- shift register
module sr_delay #(parameter int W = 1, N = 1) (
    input  logic         clk,
    input  logic         rst,
    input  logic [W-1:0] d,
    output logic [W-1:0] q
);
    logic [N-1:0][W-1:0] r;
    always_ff @(posedge clk) begin
        r <= (N*W)'({r, d});
        if (rst) r <= '0;
    end
    assign q = r[N-1];
endmodule


// ------------------------------------------------------------------------- row memory, read in one clock
module sr_ram #(parameter int W = 16, D = 1920, AW = $clog2(D)) (
    input  logic          clk,
    input  logic          we,
    input  logic [AW-1:0] wa, ra,
    input  logic [W-1:0]  d,
    output logic [W-1:0]  q
);
    logic [W-1:0] mem [0:D-1];
    always_ff @(posedge clk) begin
        if (we) mem[wa] <= d;
        q <= mem[ra];
    end
endmodule


// ------------------------------------------------------------------------- sum of N products, 2 + L clocks
// x is never the most negative number (the rectifier gives -32767 or more, a pixel is positive), so |x * w| < 2^(AW + 14).
module sr_dot #(
    parameter  int N = 25, AW = 16, L = $clog2(N),      // L: adder stages, at least $clog2(N)
    localparam int PW = AW + 15
) (
    input  logic                  clk,
    input  logic [N-1:0][AW-1:0]  x,
    input  logic [N-1:0][15:0]    w,
    output logic signed [PW+L-1:0] sum
);
    for (genvar l = 0; l <= L; l++) begin : g_l
        localparam int CNT = (N + (1 << l) - 1) >> l;
        logic [CNT-1:0][PW+l-1:0] s;
        if (l == 0) begin : g_p
            logic [N-1:0][AW-1:0] x_q;
            always_ff @(posedge clk) x_q <= x;
            for (genvar i = 0; i < N; i++) begin : g_i
                always_ff @(posedge clk) s[i] <= $signed(x_q[i]) * $signed(w[i]);
            end
        end else begin : g_a
            localparam int LAST = (N + (1 << (l - 1)) - 1) >> (l - 1);
            for (genvar i = 0; i < CNT; i++) begin : g_i
                logic signed [PW+l-2:0] a, b;
                assign a = g_l[l-1].s[2*i];
                if (2*i + 1 < LAST) assign b = g_l[l-1].s[2*i + 1];
                else                assign b = '0;
                always_ff @(posedge clk) s[i] <= (PW+l)'(a) + (PW+l)'(b);
            end
        end
    end
    assign sum = g_l[L].s[0];
endmodule


// ------------------------------------------------------------------------- bias, shift, limits, rectifier: 5 clocks
module sr_act #(
    parameter  int SW = 40,
    localparam int TW = (SW > 33 ? SW : 33) + 1         // room for bias and rounding
) (
    input  logic                 clk,
    input  logic signed [SW-1:0] sum,
    input  logic signed [31:0]   bias,
    input  logic [4:0]           shift,
    input  logic signed [15:0]   slope,
    output logic [15:0]          y
);
    logic signed [TW-1:0] s1, s2;
    logic signed [15:0]   t, t_q;
    logic signed [31:0]   prod;
    logic signed [17:0]   scaled;
    logic [31:0]          half;
    assign half   = (32'd1 << shift) >> 1;
    assign scaled = 18'((33'(prod) + 33'sd16384) >>> 15);
    always_ff @(posedge clk) begin
        s1   <= TW'(sum) + TW'(bias);
        s2   <= (s1 + $signed(TW'(half))) >>> shift;
        t    <= (s2[TW-1:15] == '0 || s2[TW-1:15] == '1) ? s2[15:0] : {s2[TW-1], {15{!s2[TW-1]}}};
        t_q  <= t;
        prod <= t * slope;
        if (!t_q[15])             y <= t_q;
        else if (scaled > 32767)  y <= 16'h7fff;        // both factors -2^15
        else                      y <= scaled[15:0];
    end
endmodule


// ------------------------------------------------------------------------- window of (2 R + 1)^2 pixels around each pixel, 3 clocks
// The items of a frame come in order; the first R W + R fill the memories, every later one gives the window of the next pixel.
module sr_window #(
    parameter  int R = 1, W = 16, MAXW = 1920,
    localparam int K = 2 * R + 1, XW = $clog2(MAXW + 1), AW = $clog2(MAXW)
) (
    input  logic                       clk,
    input  logic                       rst,
    input  logic [XW-1:0]              width,
    input  logic [10:0]                height,
    input  logic                       v,
    input  logic                       first,           // first item of a frame
    input  logic [W-1:0]               d,
    output logic                       ov,
    output logic                       ofirst, oeol, oeof,
    output logic [K-1:0][K-1:0][W-1:0] win              // [row][column]
);
    logic [XW-1:0]               col, col_1;
    logic [AW-1:0]               ra;
    logic                        v_1, first_1;
    logic [W-1:0]                d_1;
    logic [K-1:0][W-1:0]         line;                  // the newest column, row K - 1 is the item itself
    logic [K-1:0][K-1:0][W-1:0]  taps;
    logic [XW+1:0]               fill;                  // items still missing before the first window
    logic                        v_2, start;
    logic [XW-1:0]               x;                     // the pixel in the middle
    logic [11:0]                 y;                     // runs on below the image while the last rows are pushed out
    logic                        begun;
    logic [K-1:0]                row_in, col_in;
    // ---- 0: read the rows above
    assign ra = first ? '0 : col[AW-1:0];
    always_ff @(posedge clk) begin
        if (v) begin
            if (first)                    col <= XW'(1);
            else if (col == width - 1'b1) col <= '0;
            else                          col <= col + 1'b1;
        end
        v_1     <= v;
        first_1 <= first;
        d_1     <= d;
        col_1   <= XW'(ra);
        if (rst) v_1 <= 1'b0;
    end
    // ---- 1: the row memories hand on their content by one row
    assign line[K-1] = d_1;
    for (genvar i = 0; i < K - 1; i++) begin : g_row
        sr_ram #(.W(W), .D(MAXW)) u_ram (.clk(clk), .we(v_1), .wa(col_1[AW-1:0]), .ra(ra), .d(line[i+1]), .q(line[i]));
    end
    for (genvar i = 0; i < K; i++) begin : g_taps
        always_ff @(posedge clk) if (v_1) taps[i] <= {line[i], taps[i][K-1:1]};
    end
    assign start = v_1 && !first_1 && fill == (XW+2)'(1);
    always_ff @(posedge clk) begin
        v_2 <= 1'b0;
        if (v_1) begin
            if (first_1) begin
                fill  <= (XW+2)'(R * width) + (XW+2)'(R);
                begun <= 1'b0;
            end else if (!begun) begin
                fill <= fill - 1'b1;
                if (start) begin
                    begun <= 1'b1;
                    v_2   <= 1'b1;
                    x     <= '0;
                    y     <= '0;
                end
            end else begin
                v_2 <= 1'b1;
                x   <= (x == width - 1'b1) ? '0 : x + 1'b1;
                if (x == width - 1'b1) y <= y + 1'b1;
            end
        end
        if (rst) v_2 <= 1'b0;
    end
    // ---- 2: pixels outside the image are 0
    always_comb begin
        for (int i = 0; i < K; i++) begin
            row_in[i] = (i < R) ? (y >= 12'(R - i)) : (y + 12'(i - R) < 12'(height));
            col_in[i] = (i < R) ? (x >= XW'(R - i)) : ((XW+1)'(x) + (XW+1)'(i - R) < (XW+1)'(width));
        end
    end
    for (genvar i = 0; i < K; i++) begin : g_r
        for (genvar j = 0; j < K; j++) begin : g_c
            always_ff @(posedge clk) win[i][j] <= (row_in[i] && col_in[j]) ? taps[i][j] : '0;
        end
    end
    always_ff @(posedge clk) begin
        ov     <= v_2;
        ofirst <= (x == '0 && y == '0);
        oeol   <= (x == width - 1'b1);
        oeof   <= (x == width - 1'b1) && (y == height - 1'b1);
        if (rst) ov <= 1'b0;
    end
endmodule


// ------------------------------------------------------------------------- output memory: room for DEPTH words, one clock to read
module sr_fifo #(parameter int W = 34, DEPTH = 256, AW = $clog2(DEPTH)) (
    input  logic          clk,
    input  logic          rst,
    input  logic          we,
    input  logic [W-1:0]  d,
    output logic          valid,
    input  logic          ready,
    output logic [W-1:0]  q,
    output logic [AW:0]   used
);
    logic [W-1:0]  mem [0:DEPTH-1];
    logic [AW-1:0] wp, rp;
    logic [AW:0]   stored;                              // words in mem that are not on their way out
    logic [W-1:0]  m_q, hold;
    logic          m_v, hold_v, re, pop;
    assign valid = hold_v || m_v;
    assign q     = hold_v ? hold : m_q;
    assign pop   = valid && ready;
    assign re    = (stored != '0) && (!valid || pop);
    assign used  = stored + (AW+1)'(m_v) + (AW+1)'(hold_v);
    always_ff @(posedge clk) begin
        if (we) mem[wp] <= d;
        m_q <= mem[rp];
    end
    always_ff @(posedge clk) begin
        if (we) wp <= wp + 1'b1;
        if (re) rp <= rp + 1'b1;
        stored <= stored + (AW+1)'(we) - (AW+1)'(re);
        m_v    <= re;
        if (m_v && !pop) begin                          // the word read stays until it is taken
            hold   <= m_q;
            hold_v <= 1'b1;
        end else if (pop) hold_v <= 1'b0;
        if (rst) begin
            wp     <= '0;
            rp     <= '0;
            stored <= '0;
            m_v    <= 1'b0;
            hold_v <= 1'b0;
        end
    end
endmodule


// ------------------------------------------------------------------------- top
module superres_cnn #(
    parameter  int D = 12, S = 8, M = 1, MAXW = 1920,
    localparam int XW = $clog2(MAXW + 1)
) (
    input  logic          clk,
    input  logic          rst,
    input  logic          wr_valid,
    output logic          wr_ready,
    input  logic [12:0]   wr_addr,
    input  logic [31:0]   wr_data,
    input  logic          in_valid,
    output logic          in_ready,
    input  logic [XW-1:0] in_width,
    input  logic [10:0]   in_height,
    input  logic [7:0]    in_pixel,
    output logic          out_valid,
    input  logic          out_ready,
    output logic [31:0]   out_data,
    output logic          out_eol,
    output logic          out_eof
);
    // clocks from an item to its result at the output memory, layer by layer
    localparam int LAT = 1 + 15 + (7 + $clog2(D)) + M * (10 + $clog2(9 * S)) + (7 + $clog2(S)) + (8 + $clog2(25 * D));
    // ------------------------------------------------------------ places of the coefficients
    localparam int A1 = 0,                    B1 = A1 + 25 * D;
    localparam int A2 = B1 + 2 * D + 1,       B2 = A2 + D * S;
    localparam int A3 = B2 + 2 * S + 1,       N3 = 9 * S * S + 2 * S + 1;       // N3: words of one map layer
    localparam int A4 = A3 + M * N3,          B4 = A4 + S * D;
    localparam int A5 = B4 + 2 * D + 1,       B5 = A5 + 81 * D;
    logic        we;
    logic [12:0] wa;
    logic [31:0] wd;
    always_ff @(posedge clk) begin
        we <= wr_valid && wr_ready && !rst;
        wa <= wr_addr;
        wd <= wr_data;
    end

    // ------------------------------------------------------------ frame sequence: pixels, items that push the last rows out (no window shows them), rest
    typedef enum logic [1:0] {IDLE, PIXELS, FLUSH, DRAIN} state_t;
    state_t        state;
    logic [XW-1:0] width, col;
    logic [10:0]   height, row;
    logic [XW+4:0] rest;
    logic          room, take, item_v, item_first;
    logic [8:0]    item;                                // signed
    localparam int DEPTH = 1 << $clog2(2 * LAT + 64);
    logic [$clog2(DEPTH):0] used;
    assign in_ready = room && (state == IDLE || state == PIXELS);
    assign wr_ready = (state == IDLE);
    assign take     = in_valid && in_ready;
    always_ff @(posedge clk) begin
        room       <= (used < ($clog2(DEPTH)+1)'(DEPTH - LAT - 1));      // all that is under way just fits
        item_v     <= 1'b0;
        item_first <= (state == IDLE);
        item       <= {1'b0, in_pixel};
        case (state)
            IDLE: if (take) begin
                width  <= in_width;
                height <= in_height;
                col    <= XW'(1);
                row    <= '0;
                item_v <= 1'b1;
                state  <= PIXELS;
            end
            PIXELS: if (take) begin
                item_v <= 1'b1;
                col    <= col + 1'b1;
                if (col == width - 1'b1) begin
                    col <= '0;
                    row <= row + 1'b1;
                    if (row == height - 1'b1) state <= FLUSH;
                end
                rest <= (XW+5)'((M + 4) * $signed({1'b0, width})) + (XW+5)'(M + 4);
            end
            FLUSH: if (room) begin
                item_v <= 1'b1;
                rest   <= rest - 1'b1;
                if (rest == (XW+5)'(1)) begin
                    state <= DRAIN;
                    rest  <= (XW+5)'(LAT + 1);
                end
            end
            DRAIN: begin
                rest <= rest - 1'b1;
                if (rest == '0) state <= IDLE;
            end
        endcase
        if (rst) begin
            state  <= IDLE;
            item_v <= 1'b0;
        end
    end

    // ------------------------------------------------------------ 1: extract
    logic [24:0][8:0]        win1;
    logic                    v1w, f1w, v2, f2;
    logic [D-1:0][15:0]      x2;
    logic [4:0]              shift1;
    sr_window #(.R(2), .W(9), .MAXW(MAXW)) u_win1 (.clk(clk), .rst(rst), .width(width), .height(height), .v(item_v), .first(item_first), .d(item),
                                                   .ov(v1w), .ofirst(f1w), .oeol(), .oeof(), .win(win1));
    always_ff @(posedge clk) if (we && wa == 13'(B1 + 2*D)) shift1 <= wd[4:0];
    for (genvar o = 0; o < D; o++) begin : g_1
        logic [24:0][15:0]  w;
        logic [31:0]        bias;
        logic [15:0]        slope;
        logic signed [28:0] sum;
        for (genvar i = 0; i < 25; i++) begin : g_w
            always_ff @(posedge clk) if (we && wa == 13'(A1 + 25*o + i)) w[i] <= wd[15:0];
        end
        always_ff @(posedge clk) begin
            if (we && wa == 13'(B1 + o))     bias  <= wd;
            if (we && wa == 13'(B1 + D + o)) slope <= wd[15:0];
        end
        sr_dot #(.N(25), .AW(9)) u_dot (.clk(clk), .x(win1), .w(w), .sum(sum));
        sr_act #(.SW(29)) u_act (.clk(clk), .sum(sum), .bias(bias), .shift(shift1), .slope(slope), .y(x2[o]));
    end
    sr_delay #(.N(12)) u_v2 (.clk(clk), .rst(rst), .d(v1w), .q(v2));
    sr_delay #(.N(12)) u_f2 (.clk(clk), .rst(rst), .d(f1w), .q(f2));

    // ------------------------------------------------------------ 2: shrink
    logic [M:0]               v3, f3;                   // [m]: input of map layer m, [M]: output of the last
    logic [M:0][S-1:0][15:0]  x3;
    logic [4:0]               shift2;
    always_ff @(posedge clk) if (we && wa == 13'(B2 + 2*S)) shift2 <= wd[4:0];
    for (genvar o = 0; o < S; o++) begin : g_2
        logic [D-1:0][15:0] w;
        logic [31:0]        bias;
        logic [15:0]        slope;
        logic signed [31+$clog2(D)-1:0] sum;
        for (genvar i = 0; i < D; i++) begin : g_w
            always_ff @(posedge clk) if (we && wa == 13'(A2 + D*o + i)) w[i] <= wd[15:0];
        end
        always_ff @(posedge clk) begin
            if (we && wa == 13'(B2 + o))     bias  <= wd;
            if (we && wa == 13'(B2 + S + o)) slope <= wd[15:0];
        end
        sr_dot #(.N(D)) u_dot (.clk(clk), .x(x2), .w(w), .sum(sum));
        sr_act #(.SW(31 + $clog2(D))) u_act (.clk(clk), .sum(sum), .bias(bias), .shift(shift2), .slope(slope), .y(x3[0][o]));
    end
    sr_delay #(.N(7 + $clog2(D))) u_v3 (.clk(clk), .rst(rst), .d(v2), .q(v3[0]));
    sr_delay #(.N(7 + $clog2(D))) u_f3 (.clk(clk), .rst(rst), .d(f2), .q(f3[0]));

    // ------------------------------------------------------------ 3: map
    for (genvar m = 0; m < M; m++) begin : g_3
        localparam int BASE = A3 + m * N3, BB = BASE + 9 * S * S;
        logic [8:0][S-1:0][15:0] win;
        logic [9*S-1:0][15:0]    x;                     // [9 * channel + place]
        logic                    vw, fw;
        logic [4:0]              shift;
        sr_window #(.R(1), .W(16 * S), .MAXW(MAXW)) u_win (.clk(clk), .rst(rst), .width(width), .height(height), .v(v3[m]), .first(f3[m]), .d(x3[m]),
                                                           .ov(vw), .ofirst(fw), .oeol(), .oeof(), .win(win));
        for (genvar i = 0; i < S; i++) begin : g_x
            for (genvar k = 0; k < 9; k++) begin : g_k
                assign x[9*i + k] = win[k][i];
            end
        end
        always_ff @(posedge clk) if (we && wa == 13'(BB + 2*S)) shift <= wd[4:0];
        for (genvar o = 0; o < S; o++) begin : g_o
            logic [9*S-1:0][15:0] w;
            logic [31:0]          bias;
            logic [15:0]          slope;
            logic signed [31+$clog2(9*S)-1:0] sum;
            for (genvar i = 0; i < 9 * S; i++) begin : g_w
                always_ff @(posedge clk) if (we && wa == 13'(BASE + 9*S*o + i)) w[i] <= wd[15:0];
            end
            always_ff @(posedge clk) begin
                if (we && wa == 13'(BB + o))     bias  <= wd;
                if (we && wa == 13'(BB + S + o)) slope <= wd[15:0];
            end
            sr_dot #(.N(9 * S)) u_dot (.clk(clk), .x(x), .w(w), .sum(sum));
            sr_act #(.SW(31 + $clog2(9 * S))) u_act (.clk(clk), .sum(sum), .bias(bias), .shift(shift), .slope(slope), .y(x3[m+1][o]));
        end
        sr_delay #(.N(7 + $clog2(9 * S))) u_v (.clk(clk), .rst(rst), .d(vw), .q(v3[m+1]));
        sr_delay #(.N(7 + $clog2(9 * S))) u_f (.clk(clk), .rst(rst), .d(fw), .q(f3[m+1]));
    end

    // ------------------------------------------------------------ 4: expand
    logic                v5, f5;
    logic [D-1:0][15:0]  x5;
    logic [4:0]          shift4;
    always_ff @(posedge clk) if (we && wa == 13'(B4 + 2*D)) shift4 <= wd[4:0];
    for (genvar o = 0; o < D; o++) begin : g_4
        logic [S-1:0][15:0] w;
        logic [31:0]        bias;
        logic [15:0]        slope;
        logic signed [31+$clog2(S)-1:0] sum;
        for (genvar i = 0; i < S; i++) begin : g_w
            always_ff @(posedge clk) if (we && wa == 13'(A4 + S*o + i)) w[i] <= wd[15:0];
        end
        always_ff @(posedge clk) begin
            if (we && wa == 13'(B4 + o))     bias  <= wd;
            if (we && wa == 13'(B4 + D + o)) slope <= wd[15:0];
        end
        sr_dot #(.N(S)) u_dot (.clk(clk), .x(x3[M]), .w(w), .sum(sum));
        sr_act #(.SW(31 + $clog2(S))) u_act (.clk(clk), .sum(sum), .bias(bias), .shift(shift4), .slope(slope), .y(x5[o]));
    end
    sr_delay #(.N(7 + $clog2(S))) u_v5 (.clk(clk), .rst(rst), .d(v3[M]), .q(v5));
    sr_delay #(.N(7 + $clog2(S))) u_f5 (.clk(clk), .rst(rst), .d(f3[M]), .q(f5));

    // ------------------------------------------------------------ 5: upsample; pixel (a, b) of a block takes rows 4 + a - 2 j of the kernel
    localparam int L5 = $clog2(25 * D);
    logic [24:0][D-1:0][15:0] win5;
    logic [D-1:0][80:0][15:0] w5;
    logic                     v5w, eol5, eof5, v6;
    logic [1:0]               e6;
    logic [31:0]              bias5;
    logic [4:0]               shift5;
    logic [31:0]              half5;
    logic [3:0][7:0]          pixels;
    sr_window #(.R(2), .W(16 * D), .MAXW(MAXW)) u_win5 (.clk(clk), .rst(rst), .width(width), .height(height), .v(v5), .first(f5), .d(x5),
                                                        .ov(v5w), .ofirst(), .oeol(eol5), .oeof(eof5), .win(win5));
    assign half5 = (32'd1 << shift5) >> 1;
    always_ff @(posedge clk) begin
        if (we && wa == 13'(B5))     bias5  <= wd;
        if (we && wa == 13'(B5 + 1)) shift5 <= wd[4:0];
    end
    for (genvar i = 0; i < D; i++) begin : g_w5
        for (genvar k = 0; k < 81; k++) begin : g_k
            always_ff @(posedge clk) if (we && wa == 13'(A5 + 81*i + k)) w5[i][k] <= wd[15:0];
        end
    end
    for (genvar a = 0; a < 2; a++) begin : g_a
        for (genvar b = 0; b < 2; b++) begin : g_b
            localparam int NR = 5 - a, NC = 5 - b, N = NR * NC * D;     // rows and columns of the window from a and b on
            logic [N-1:0][15:0]      x, w;
            logic signed [31+L5-1:0] sum;
            logic signed [32+L5-1:0] s1, s2;
            for (genvar i = 0; i < D; i++) begin : g_i
                for (genvar r = 0; r < NR; r++) begin : g_r
                    for (genvar c = 0; c < NC; c++) begin : g_c
                        assign x[(i*NR + r)*NC + c] = win5[5*(r + a) + c + b][i];
                        assign w[(i*NR + r)*NC + c] = w5[i][9*(8 - a - 2*r) + 8 - b - 2*c];
                    end
                end
            end
            sr_dot #(.N(N), .L(L5)) u_dot (.clk(clk), .x(x), .w(w), .sum(sum));
            always_ff @(posedge clk) begin
                s1 <= (32+L5)'(sum) + (32+L5)'($signed(bias5));
                s2 <= (s1 + $signed((32+L5)'(half5))) >>> shift5;
                pixels[2*a + b] <= s2[32+L5-1] ? 8'd0 : (s2[32+L5-1:8] != '0) ? 8'd255 : s2[7:0];
            end
        end
    end
    sr_delay #(.N(5 + L5)) u_v6 (.clk(clk), .rst(rst), .d(v5w), .q(v6));
    sr_delay #(.W(2), .N(5 + L5)) u_e6 (.clk(clk), .rst(rst), .d({eof5, eol5}), .q(e6));

    sr_fifo #(.W(34), .DEPTH(DEPTH)) u_fifo (.clk(clk), .rst(rst), .we(v6), .d({e6, pixels}), .valid(out_valid), .ready(out_ready),
                                             .q({out_eof, out_eol, out_data}), .used(used));
endmodule
