// Streaming binarized convolutional network: 32x32 RGB image in, class out, one pixel per clock.
//
// Weights and activations are +1/-1, stored as 1/0. Every layer has its own hardware and all of
// them work at the same time on successive parts of the image stream:
//
//   layer  function                          input         output       fold
//     0    conv 3x3, 8-bit input             32x32x3       30x30xW       1
//     1    conv 3x3, then 2x2 max pooling    30x30xW       14x14xW       1
//     2    conv 3x3                          14x14xW       12x12x2W     F2
//     3    conv 3x3, then 2x2 max pooling    12x12x2W       5x5x2W      F3
//     4    conv 3x3                           5x5x2W        3x3x4W      F4
//     5    conv 3x3                           3x3x4W        1x1x4W      F5
//     6    fully connected                   4W            FC           FC
//     7    fully connected                   FC            FC           FC
//     8    fully connected, then argmax      FC            CLASSES      CLASSES
//
// Convolutions have stride 1 and no padding. A processing element (PE) evaluates all inputs of
// one neuron per clock; a layer with fold F has (neurons / F) PEs that take F clocks per window.
//
// Arithmetic. Layers 1..7: a neuron outputs 1 when at least T of its inputs equal their weights.
// This is sign(batchnorm(sum of w*a)) with sum = 2*matches - inputs; a negative batchnorm scale
// is absorbed by inverting the weights. Layer 0: a neuron outputs 1 when the sum of +x or -x over
// the 27 input bytes (unsigned, 0..255) is >= T, T signed. Layer 8 has no threshold: the score of
// a class is its number of matches. Max pooling of +1/-1 values is the OR of the stored bits.
//
// Image port (s_valid/s_ready): one pixel per transfer in raster order, s_data = {B, G, R}.
//   Images follow each other without any marker; a reset restarts at the first pixel.
// Result port (m_valid/m_ready): one result per image: class with the highest score (lowest
//   index on a tie), its score, and its margin over the best of the other classes. Results that
//   are not taken eventually stop the image port; nothing is lost.
//
// Configuration port: cfg_valid writes cfg_data to layer cfg_layer.
//   cfg_word = i    weights 64*i .. 64*i+63 (LSB first) of a row register of the layer
//   cfg_word = 127  store the row and the threshold cfg_data (ignored by layer 8) in neuron
//                   cfg_neuron. The row keeps its contents, so that only words which differ
//                   from the neuron written before have to be sent.
//   Weight index: convolution (3*row + column) * channels + channel, row 0 the top row, column 0
//   the left one; layer 0 has channels R, G, B = 0, 1, 2; fully connected: input index.
//   Outputs of a layer are the input channels of the next with the same index.
//   cfg_neuron must exist when it is written; layers 9..15 and unused words are ignored.
//   Weights are undefined after power-up and survive a reset. They may be written only while no
//   image is inside the network; the first pixel may follow the last write directly.
//
// Throughput: one image per 1024 clocks with the default folds. Folds are powers of two and
// divide the number of neurons of their layer. FC = CLASSES = 1024 still keeps up with one pixel
// per clock, and so do F3 = 8 and F4 = 64. Folds that do not keep up are allowed and stop the
// image port from time to time: about 1300 clocks per image with F2 = 8, 1650 with F3 = 16.
// Reset is synchronous.
// W is a multiple of 8, at most 224 (word index of layer 5); FC is a power of two, 16..1024;
// CLASSES 2..1024.

module bnn_convnet #(
    parameter int W       = 192,    // channels of the first two layers
    parameter int FC      = 512,    // neurons of the hidden fully connected layers
    parameter int CLASSES = 10,
    parameter int F2      = 4,      // folds of layers 2..5
    parameter int F3      = 4,
    parameter int F4      = 32,
    parameter int F5      = 256,
    localparam int SCW    = $clog2(FC + 1),
    localparam int CLW    = $clog2(CLASSES)
) (
    input  logic           clk,
    input  logic           rst,

    input  logic           cfg_valid,
    input  logic [3:0]     cfg_layer,
    input  logic [9:0]     cfg_neuron,
    input  logic [6:0]     cfg_word,
    input  logic [63:0]    cfg_data,

    input  logic           s_valid,
    output logic           s_ready,
    input  logic [23:0]    s_data,

    output logic           m_valid,
    input  logic           m_ready,
    output logic [CLW-1:0] m_class,
    output logic [SCW-1:0] m_score,
    output logic [SCW-1:0] m_margin
);
    // ---------------------------------------------------------------- configuration bus
    logic        c_valid;
    logic [3:0]  c_layer;
    logic [9:0]  c_neuron;
    logic [6:0]  c_word;
    logic [63:0] c_data;
    always_ff @(posedge clk) begin
        c_valid  <= cfg_valid;
        c_layer  <= cfg_layer;
        c_neuron <= cfg_neuron;
        c_word   <= cfg_word;
        c_data   <= cfg_data;
    end
    logic [8:0] c_we;
    for (genvar l = 0; l < 9; l++) begin : g_we
        assign c_we[l] = c_valid && (c_layer == l);
    end

    // ---------------------------------------------------------------- layer 0
    logic           go0, v0, full1;
    logic [215:0]   win0;
    logic [W-1:0]   d0;
    bnn_window #(.C(24), .SIZE(32), .F(1)) u_win0 (
        .clk, .rst, .in_valid(s_valid), .in_ready(s_ready), .in_data(s_data),
        .stall(full1), .go(go0), .fold(), .win(win0));
    bnn_pixel_layer #(.OUT(W)) u_layer0 (
        .clk, .rst, .c_we(c_we[0]), .c_neuron, .c_word, .c_data,
        .go(go0), .win(win0), .out_valid(v0), .out(d0));

    // ---------------------------------------------------------------- layer 1
    logic           fv1, fr1, go1, v1, pv1, full2;
    logic [W-1:0]   fd1, d1, pd1;
    logic [9*W-1:0] win1;
    bnn_fifo #(.W(W)) u_fifo1 (.clk, .rst, .in_valid(v0), .in_data(d0), .almost_full(full1),
                               .out_valid(fv1), .out_ready(fr1), .out_data(fd1));
    bnn_window #(.C(W), .SIZE(30), .F(1)) u_win1 (
        .clk, .rst, .in_valid(fv1), .in_ready(fr1), .in_data(fd1),
        .stall(full2), .go(go1), .fold(), .win(win1));
    bnn_layer #(.IN(9*W), .OUT(W), .F(1)) u_layer1 (
        .clk, .rst, .c_we(c_we[1]), .c_neuron, .c_word, .c_data,
        .go(go1), .fold(1'b0), .in(win1), .out_valid(v1), .out(d1));
    bnn_pool #(.C(W), .SIZE(28)) u_pool1 (.clk, .rst, .in_valid(v1), .in_data(d1),
                                          .out_valid(pv1), .out_data(pd1));

    // ---------------------------------------------------------------- layer 2
    localparam int L2F = (F2 > 1) ? $clog2(F2) : 1;
    logic            fv2, fr2, go2, v2, full3;
    logic [L2F-1:0]  fold2;
    logic [W-1:0]    fd2;
    logic [9*W-1:0]  win2;
    logic [2*W-1:0]  d2;
    bnn_fifo #(.W(W)) u_fifo2 (.clk, .rst, .in_valid(pv1), .in_data(pd1), .almost_full(full2),
                               .out_valid(fv2), .out_ready(fr2), .out_data(fd2));
    bnn_window #(.C(W), .SIZE(14), .F(F2)) u_win2 (
        .clk, .rst, .in_valid(fv2), .in_ready(fr2), .in_data(fd2),
        .stall(full3), .go(go2), .fold(fold2), .win(win2));
    bnn_layer #(.IN(9*W), .OUT(2*W), .F(F2)) u_layer2 (
        .clk, .rst, .c_we(c_we[2]), .c_neuron, .c_word, .c_data,
        .go(go2), .fold(fold2), .in(win2), .out_valid(v2), .out(d2));

    // ---------------------------------------------------------------- layer 3
    localparam int L3F = (F3 > 1) ? $clog2(F3) : 1;
    logic            fv3, fr3, go3, v3, pv3, full4;
    logic [L3F-1:0]  fold3;
    logic [2*W-1:0]  fd3, d3, pd3;
    logic [18*W-1:0] win3;
    bnn_fifo #(.W(2*W)) u_fifo3 (.clk, .rst, .in_valid(v2), .in_data(d2), .almost_full(full3),
                                 .out_valid(fv3), .out_ready(fr3), .out_data(fd3));
    bnn_window #(.C(2*W), .SIZE(12), .F(F3)) u_win3 (
        .clk, .rst, .in_valid(fv3), .in_ready(fr3), .in_data(fd3),
        .stall(full4), .go(go3), .fold(fold3), .win(win3));
    bnn_layer #(.IN(18*W), .OUT(2*W), .F(F3)) u_layer3 (
        .clk, .rst, .c_we(c_we[3]), .c_neuron, .c_word, .c_data,
        .go(go3), .fold(fold3), .in(win3), .out_valid(v3), .out(d3));
    bnn_pool #(.C(2*W), .SIZE(10)) u_pool3 (.clk, .rst, .in_valid(v3), .in_data(d3),
                                            .out_valid(pv3), .out_data(pd3));

    // ---------------------------------------------------------------- layer 4
    localparam int L4F = (F4 > 1) ? $clog2(F4) : 1;
    logic            fv4, fr4, go4, v4, full5;
    logic [L4F-1:0]  fold4;
    logic [2*W-1:0]  fd4;
    logic [18*W-1:0] win4;
    logic [4*W-1:0]  d4;
    bnn_fifo #(.W(2*W)) u_fifo4 (.clk, .rst, .in_valid(pv3), .in_data(pd3), .almost_full(full4),
                                 .out_valid(fv4), .out_ready(fr4), .out_data(fd4));
    bnn_window #(.C(2*W), .SIZE(5), .F(F4)) u_win4 (
        .clk, .rst, .in_valid(fv4), .in_ready(fr4), .in_data(fd4),
        .stall(full5), .go(go4), .fold(fold4), .win(win4));
    bnn_layer #(.IN(18*W), .OUT(4*W), .F(F4)) u_layer4 (
        .clk, .rst, .c_we(c_we[4]), .c_neuron, .c_word, .c_data,
        .go(go4), .fold(fold4), .in(win4), .out_valid(v4), .out(d4));

    // ---------------------------------------------------------------- layer 5
    localparam int L5F = (F5 > 1) ? $clog2(F5) : 1;
    logic            fv5, fr5, go5, v5, full6;
    logic [L5F-1:0]  fold5;
    logic [4*W-1:0]  fd5, d5;
    logic [36*W-1:0] win5;
    bnn_fifo #(.W(4*W)) u_fifo5 (.clk, .rst, .in_valid(v4), .in_data(d4), .almost_full(full5),
                                 .out_valid(fv5), .out_ready(fr5), .out_data(fd5));
    bnn_window #(.C(4*W), .SIZE(3), .F(F5)) u_win5 (
        .clk, .rst, .in_valid(fv5), .in_ready(fr5), .in_data(fd5),
        .stall(full6), .go(go5), .fold(fold5), .win(win5));
    bnn_layer #(.IN(36*W), .OUT(4*W), .F(F5)) u_layer5 (
        .clk, .rst, .c_we(c_we[5]), .c_neuron, .c_word, .c_data,
        .go(go5), .fold(fold5), .in(win5), .out_valid(v5), .out(d5));

    // ---------------------------------------------------------------- fully connected layers
    localparam int LFC = $clog2(FC);
    logic            fv6, go6, last6, v6, full7;
    logic [LFC-1:0]  fold6;
    logic [4*W-1:0]  fd6;
    logic [FC-1:0]   d6;
    bnn_fifo #(.W(4*W)) u_fifo6 (.clk, .rst, .in_valid(v5), .in_data(d5), .almost_full(full6),
                                 .out_valid(fv6), .out_ready(last6), .out_data(fd6));
    bnn_fold #(.F(FC)) u_fold6 (.clk, .rst, .valid(fv6), .stall(full7), .go(go6), .fold(fold6), .last(last6));
    bnn_layer #(.IN(4*W), .OUT(FC), .F(FC)) u_layer6 (
        .clk, .rst, .c_we(c_we[6]), .c_neuron, .c_word, .c_data,
        .go(go6), .fold(fold6), .in(fd6), .out_valid(v6), .out(d6));

    logic            fv7, go7, last7, v7, full8;
    logic [LFC-1:0]  fold7;
    logic [FC-1:0]   fd7, d7;
    bnn_fifo #(.W(FC)) u_fifo7 (.clk, .rst, .in_valid(v6), .in_data(d6), .almost_full(full7),
                                .out_valid(fv7), .out_ready(last7), .out_data(fd7));
    bnn_fold #(.F(FC)) u_fold7 (.clk, .rst, .valid(fv7), .stall(full8), .go(go7), .fold(fold7), .last(last7));
    bnn_layer #(.IN(FC), .OUT(FC), .F(FC)) u_layer7 (
        .clk, .rst, .c_we(c_we[7]), .c_neuron, .c_word, .c_data,
        .go(go7), .fold(fold7), .in(fd7), .out_valid(v7), .out(d7));

    logic            fv8, go8, last8, full9;
    logic [CLW-1:0]  fold8;
    logic [FC-1:0]   fd8;
    bnn_fifo #(.W(FC)) u_fifo8 (.clk, .rst, .in_valid(v7), .in_data(d7), .almost_full(full8),
                                .out_valid(fv8), .out_ready(last8), .out_data(fd8));
    bnn_fold #(.F(CLASSES)) u_fold8 (.clk, .rst, .valid(fv8), .stall(full9), .go(go8), .fold(fold8), .last(last8));

    logic                   rv;
    logic [CLW+2*SCW-1:0]   rd;
    bnn_classifier #(.IN(FC), .CLASSES(CLASSES)) u_layer8 (
        .clk, .rst, .c_we(c_we[8]), .c_neuron, .c_word, .c_data,
        .go(go8), .fold(fold8), .in(fd8), .out_valid(rv), .out(rd));
    bnn_fifo #(.W(CLW + 2*SCW)) u_fifo9 (.clk, .rst, .in_valid(rv), .in_data(rd), .almost_full(full9),
                                         .out_valid(m_valid), .out_ready(m_ready),
                                         .out_data({m_class, m_score, m_margin}));
endmodule

// 32-entry FIFO in RAM with a registered output. The writer is not stopped by a full FIFO;
// almost_full rises when 16 entries are left, more than the results that can still be on their
// way from a layer that stops issuing in that clock.
module bnn_fifo #(
    parameter int W = 8
) (
    input  logic         clk,
    input  logic         rst,
    input  logic         in_valid,
    input  logic [W-1:0] in_data,
    output logic         almost_full,
    output logic         out_valid,
    input  logic         out_ready,
    output logic [W-1:0] out_data
);
    logic [W-1:0] mem [0:31];
    logic [4:0]   wp, rp;
    logic [5:0]   cnt;
    logic         rd;
    assign rd = (cnt != '0) && (!out_valid || out_ready);

    always_ff @(posedge clk) begin
        if (in_valid) mem[wp] <= in_data;
        if (rd)       out_data <= mem[rp];
    end
    always_ff @(posedge clk)
        if (rst) begin
            wp          <= '0;
            rp          <= '0;
            cnt         <= '0;
            out_valid   <= 1'b0;
            almost_full <= 1'b0;
        end else begin
            if (in_valid) wp <= wp + 1'b1;
            if (rd)       rp <= rp + 1'b1;
            cnt         <= cnt + 6'(in_valid) - 6'(rd);
            almost_full <= (cnt >= 6'd16);
            if (rd)             out_valid <= 1'b1;
            else if (out_ready) out_valid <= 1'b0;
        end
endmodule

// Steps through the F clocks of a fold for one input vector; last accompanies the final one.
module bnn_fold #(
    parameter int F   = 4,
    localparam int LF = (F > 1) ? $clog2(F) : 1
) (
    input  logic          clk,
    input  logic          rst,
    input  logic          valid,
    input  logic          stall,
    output logic          go,
    output logic [LF-1:0] fold,
    output logic          last
);
    assign go   = valid && !stall;
    assign last = go && (fold == LF'(F - 1));
    always_ff @(posedge clk)
        if (rst || last) fold <= '0;
        else if (go)     fold <= fold + 1'b1;
endmodule

// Sliding 3x3 window over a SIZE x SIZE stream of C-bit pixels, two line buffers in RAM. Every
// position that lies inside the image is presented for F clocks (go, fold).
module bnn_window #(
    parameter int C    = 8,
    parameter int SIZE = 32,
    parameter int F    = 1,
    localparam int LF  = (F > 1) ? $clog2(F) : 1,
    localparam int XW  = $clog2(SIZE)
) (
    input  logic           clk,
    input  logic           rst,
    input  logic           in_valid,
    output logic           in_ready,
    input  logic [C-1:0]   in_data,
    input  logic           stall,
    output logic           go,
    output logic [LF-1:0]  fold,
    output logic [9*C-1:0] win          // {row 2, row 1, row 0}, each {column 2, 1, 0}
);
    // Column stage: the new pixel and the two above it.
    logic           col_valid, shift, take;
    logic [C-1:0]   pix;
    logic [2*C-1:0] above;              // {row - 1, row - 2}
    logic [2*C-1:0] lines [0:SIZE-1];
    logic [XW-1:0]  x_in, x, y;         // next pixel to read; position of the column stage
    assign take     = in_valid && in_ready;
    assign in_ready = !col_valid || shift;

    always_ff @(posedge clk) begin
        if (shift) lines[x] <= {pix, above[2*C-1:C]};
        if (take)  above    <= lines[x_in];
        if (take)  pix      <= in_data;
    end

    // Window stage.
    logic win_valid, last;
    assign shift = col_valid && (!win_valid || last);
    bnn_fold #(.F(F)) u_fold (.clk, .rst, .valid(win_valid), .stall, .go, .fold, .last);

    always_ff @(posedge clk)
        if (shift) win <= {pix,              win[8*C +: C], win[7*C +: C],
                           above[C +: C],    win[5*C +: C], win[4*C +: C],
                           above[0 +: C],    win[2*C +: C], win[1*C +: C]};

    always_ff @(posedge clk)
        if (rst) begin
            col_valid <= 1'b0;
            win_valid <= 1'b0;
            x_in      <= '0;
            x         <= '0;
            y         <= '0;
        end else begin
            if (take) begin
                col_valid <= 1'b1;
                x_in      <= (x_in == XW'(SIZE - 1)) ? '0 : x_in + 1'b1;
            end else if (shift) col_valid <= 1'b0;
            if (shift) begin
                win_valid <= (x >= XW'(2)) && (y >= XW'(2));
                if (x == XW'(SIZE - 1)) begin
                    x <= '0;
                    y <= (y == XW'(SIZE - 1)) ? '0 : y + 1'b1;
                end else x <= x + 1'b1;
            end else if (last) win_valid <= 1'b0;
        end
endmodule

// 2x2 max pooling (OR) with stride 2 over a SIZE x SIZE stream, SIZE even.
module bnn_pool #(
    parameter int C    = 8,
    parameter int SIZE = 28,
    localparam int XW  = $clog2(SIZE)
) (
    input  logic         clk,
    input  logic         rst,
    input  logic         in_valid,
    input  logic [C-1:0] in_data,
    output logic         out_valid,
    output logic [C-1:0] out_data
);
    logic [C-1:0]  pairs [0:SIZE/2-1];  // pairs of the even row
    logic [C-1:0]  left, up;
    logic [XW-1:0] x;
    logic          odd_row;
    always_ff @(posedge clk) begin
        if (in_valid && !x[0]) begin
            left <= in_data;
            up   <= pairs[x[XW-1:1]];
        end
        if (in_valid && x[0] && !odd_row) pairs[x[XW-1:1]] <= left | in_data;
        if (in_valid && x[0])             out_data <= left | in_data | up;
    end
    always_ff @(posedge clk)
        if (rst) begin
            x         <= '0;
            odd_row   <= 1'b0;
            out_valid <= 1'b0;
        end else begin
            out_valid <= in_valid && x[0] && odd_row;
            if (in_valid) begin
                x <= (x == XW'(SIZE - 1)) ? '0 : x + 1'b1;
                if (x == XW'(SIZE - 1)) odd_row <= !odd_row;
            end
        end
endmodule

// Sum of N unsigned B-bit numbers, two adder levels per pipeline stage. Latency (LV + 1) / 2
// clocks with LV = $clog2(N).
module bnn_adder_tree #(
    parameter int N   = 9,
    parameter int B   = 2,
    localparam int LV = $clog2(N)
) (
    input  logic            clk,
    input  logic [N*B-1:0]  in,
    output logic [B+LV-1:0] sum
);
    for (genvar l = 0; l <= LV; l++) begin : g_lvl
        localparam int M = (N + (1 << l) - 1) >> l;     // numbers on this level
        logic [M*(B+l)-1:0] v;
        if (l == 0) begin : g_in
            assign v = in;
        end else begin : g_add
            localparam int P = (N + (1 << (l-1)) - 1) >> (l-1);
            localparam int BP = B + l - 1;
            logic [M*(B+l)-1:0] s;
            logic [2*M*BP-1:0]  p;                          // previous level, padded to even
            integer             n;
            always_comb begin
                p = (2*M*BP)'(g_lvl[l-1].v);
                for (n = 0; n < M; n = n + 1)
                    s[n*(B+l) +: B+l] = {1'b0, p[2*n*BP +: BP]} + {1'b0, p[(2*n+1)*BP +: BP]};
            end
            if (l % 2 == 0 || l == LV) begin : g_reg
                always_ff @(posedge clk) v <= s;
            end else begin : g_comb
                assign v = s;
            end
        end
    end
    assign sum = g_lvl[LV].v;
endmodule

// Second stage of the configuration bus of a layer. Weight words collect in a row register;
// writing word 127 commits the row together with the threshold to the addressed neuron.
module bnn_config #(
    parameter int IN = 72,
    parameter int TW = 7
) (
    input  logic          clk,
    input  logic          c_we,
    input  logic [9:0]    c_neuron,
    input  logic [6:0]    c_word,
    input  logic [63:0]   c_data,
    output logic          we,
    output logic [9:0]    neuron,
    output logic [IN-1:0] w,
    output logic [TW-1:0] t
);
    localparam int NW = (IN + 63) >> 6;
    for (genvar b = 0; b < NW; b++) begin : g_word
        localparam int BW = (b == NW - 1) ? IN - 64*b : 64;
        always_ff @(posedge clk) if (c_we && c_word == 7'(b)) w[64*b +: BW] <= c_data[BW-1:0];
    end
    always_ff @(posedge clk) begin
        we     <= c_we && c_word == 7'd127;
        neuron <= c_neuron;
        t      <= c_data[TW-1:0];
    end
endmodule

// Weight and threshold store of one PE: D neurons with IN weights and a TW-bit threshold.
// Reads take one clock. A single neuron (D = 1) is kept in registers.
module bnn_weights #(
    parameter int IN  = 72,
    parameter int D   = 4,
    parameter int TW  = 7,
    localparam int LF = (D > 1) ? $clog2(D) : 1
) (
    input  logic          clk,
    input  logic          we,
    input  logic [LF-1:0] waddr,
    input  logic [IN-1:0] wd,
    input  logic [TW-1:0] td,
    input  logic          w_rd,
    input  logic [LF-1:0] w_addr,
    output logic [IN-1:0] w,
    input  logic [LF-1:0] t_addr,
    output logic [TW-1:0] t
);
    if (D > 1) begin : g_ram
        logic [IN-1:0] mem [0:D-1];
        logic [TW-1:0] tmem [0:D-1];
        always_ff @(posedge clk) begin
            if (we)   mem[waddr] <= wd;
            if (w_rd) w <= mem[w_addr];
        end
        always_ff @(posedge clk) begin
            if (we) tmem[waddr] <= td;
            t <= tmem[t_addr];
        end
    end else begin : g_reg
        always_ff @(posedge clk)
            if (we) begin
                w <= wd;
                t <= td;
            end
    end
endmodule

// 6:3 compressors, M side by side: {c2, c1, c0}[j] is the number of ones among in[j], in[M+j],
// .. in[5*M+j].
module bnn_compress6 #(
    parameter int M = 12
) (
    input  logic [6*M-1:0] in,
    output logic [M-1:0]   c0,
    output logic [M-1:0]   c1,
    output logic [M-1:0]   c2
);
    logic [M-1:0] a, b, c, d, e, f, x, y, cx, cy, cz;
    assign {f, e, d, c, b, a} = in;
    assign x  = a ^ b ^ c;
    assign cx = (a & b) | (a & c) | (b & c);
    assign y  = d ^ e ^ f;
    assign cy = (d & e) | (d & f) | (e & f);
    assign c0 = x ^ y;
    assign cz = x & y;
    assign c1 = cx ^ cy ^ cz;
    assign c2 = (cx & cy) | (cx & cz) | (cy & cz);
endmodule

// Number of inputs that equal their weights: XNOR, two layers of 6:3 compressors, then an adder
// tree over the counts of 36 inputs each. Latency 3 + LAT clocks, LAT as in bnn_adder_tree with
// N = ceil(ceil(IN / 6) / 6).
module bnn_match_count #(
    parameter int IN  = 72,
    localparam int M1 = (IN + 5) / 6,
    localparam int M2 = (M1 + 5) / 6,
    localparam int CW = 6 + $clog2(M2)
) (
    input  logic          clk,
    input  logic [IN-1:0] a,
    input  logic [IN-1:0] w,
    output logic [CW-1:0] count
);
    logic [IN-1:0]          same;
    logic [2:0][M1-1:0]     c, p;       // bits of weight 1, 2, 4
    logic [2:0][2:0][M2-1:0] d, q;      // [i][k]: weight 2^(i + k)
    logic [6*M2-1:0]        n36, n36_q;
    integer                 j;
    assign same = ~(a ^ w);
    bnn_compress6 #(.M(M1)) u_c (.in((6*M1)'(same)), .c0(c[0]), .c1(c[1]), .c2(c[2]));
    for (genvar i = 0; i < 3; i++) begin : g_second
        bnn_compress6 #(.M(M2)) u_d (.in((6*M2)'(p[i])), .c0(d[i][0]), .c1(d[i][1]), .c2(d[i][2]));
    end
    always_comb
        for (j = 0; j < M2; j = j + 1)
            n36[6*j +: 6] = {3'b0, q[0][2][j], q[0][1][j], q[0][0][j]}
                          + {2'b0, q[1][2][j], q[1][1][j], q[1][0][j], 1'b0}
                          + {1'b0, q[2][2][j], q[2][1][j], q[2][0][j], 2'b0};
    always_ff @(posedge clk) begin
        p     <= c;
        q     <= d;
        n36_q <= n36;
    end
    bnn_adder_tree #(.N(M2), .B(6)) u_tree (.clk, .in(n36_q), .sum(count));
endmodule

// Binary layer: OUT neurons with IN inputs on OUT / F processing elements. PE p evaluates
// neuron p*F + fold in each clock with go. The result appears complete, OUT bits at a time.
module bnn_layer #(
    parameter int IN  = 72,
    parameter int OUT = 16,
    parameter int F   = 4,
    localparam int LF = (F > 1) ? $clog2(F) : 1
) (
    input  logic           clk,
    input  logic           rst,
    input  logic           c_we,
    input  logic [9:0]     c_neuron,
    input  logic [6:0]     c_word,
    input  logic [63:0]    c_data,
    input  logic           go,
    input  logic [LF-1:0]  fold,
    input  logic [IN-1:0]  in,
    output logic           out_valid,
    output logic [OUT-1:0] out
);
    localparam int PES = OUT / F;
    localparam int SH  = $clog2(F);
    localparam int G   = ((IN + 5) / 6 + 5) / 6;
    localparam int CW  = 6 + $clog2(G);
    localparam int TW  = $clog2(IN + 2);            // thresholds 0 (always) .. IN+1 (never)
    localparam int LAT = 4 + (($clog2(G) + 1) >> 1); // from go to the count

    logic          q_we;
    logic [9:0]    q_neuron;
    logic [IN-1:0] q_w;
    logic [TW-1:0] q_t;
    bnn_config #(.IN(IN), .TW(TW)) u_config (
        .clk, .c_we, .c_neuron, .c_word, .c_data, .we(q_we), .neuron(q_neuron), .w(q_w), .t(q_t));

    // valid[k] and folds[k]: k + 1 clocks after go.
    logic [LAT:0]         valid;
    logic [LAT:0][LF-1:0] folds;
    logic [IN-1:0]        act;
    always_ff @(posedge clk) begin
        valid <= rst ? '0 : {valid[LAT-1:0], go};
        folds <= {folds[LAT-1:0], fold};
        if (go) act <= in;
    end

    logic [PES-1:0] fire;
    for (genvar p = 0; p < PES; p++) begin : g_pe
        logic [IN-1:0] w;
        logic [TW-1:0] t;
        logic [CW-1:0] count;
        bnn_weights #(.IN(IN), .D(F), .TW(TW)) u_mem (
            .clk, .we(q_we && (q_neuron >> SH) == 10'(p)), .waddr(q_neuron[LF-1:0]),
            .wd(q_w), .td(q_t),
            .w_rd(go), .w_addr(fold), .w, .t_addr(folds[LAT-2]), .t);
        bnn_match_count #(.IN(IN)) u_count (.clk, .a(act), .w, .count);
        always_ff @(posedge clk) fire[p] <= ((TW+1)'(count) >= (TW+1)'(t));
    end

    if (F == 1) begin : g_parallel
        assign out_valid = valid[LAT];
        assign out       = fire;
    end else begin : g_collect
        for (genvar p = 0; p < PES; p++) begin : g_sr
            always_ff @(posedge clk) if (valid[LAT]) out[p*F +: F] <= {fire[p], out[p*F+1 +: F-1]};
        end
        always_ff @(posedge clk) out_valid <= !rst && valid[LAT] && folds[LAT] == LF'(F - 1);
    end
endmodule

// First layer: 27 unsigned bytes with +1/-1 weights, one PE per neuron.
// sum(+-x) = 2 * (sum of x with weight +1) - (sum of all x); the second term is shared.
module bnn_pixel_layer #(
    parameter int OUT = 8
) (
    input  logic           clk,
    input  logic           rst,
    input  logic           c_we,
    input  logic [9:0]     c_neuron,
    input  logic [6:0]     c_word,
    input  logic [63:0]    c_data,
    input  logic           go,
    input  logic [215:0]   win,
    output logic           out_valid,
    output logic [OUT-1:0] out
);
    localparam int TW = 14;             // -6885 .. 6885 and beyond
    logic [5:0]      valid;             // window, gated terms, tree (3), offset, compare
    logic [215:0]    x_q;
    logic [12:0]     sum_all;
    always_ff @(posedge clk) begin
        valid <= rst ? '0 : {valid[4:0], go};
        x_q   <= win;
    end
    assign out_valid = valid[5];
    bnn_adder_tree #(.N(27), .B(8)) u_all (.clk, .in(x_q), .sum(sum_all));

    logic          q_we;
    logic [9:0]    q_neuron;
    logic [27-1:0] q_w;
    logic [TW-1:0] q_t;
    bnn_config #(.IN(27), .TW(TW)) u_config (
        .clk, .c_we, .c_neuron, .c_word, .c_data, .we(q_we), .neuron(q_neuron), .w(q_w), .t(q_t));

    for (genvar p = 0; p < OUT; p++) begin : g_pe
        logic [26:0]          w;
        logic [TW-1:0]        t;
        logic [215:0]         sel;
        logic [12:0]          pos, pos_q;
        logic signed [TW:0]   limit;    // threshold + sum of all inputs
        bnn_weights #(.IN(27), .D(1), .TW(TW)) u_mem (
            .clk, .we(q_we && q_neuron == 10'(p)), .waddr(1'b0), .wd(q_w), .td(q_t),
            .w_rd(1'b0), .w_addr(1'b0), .w, .t_addr(1'b0), .t);
        logic [215:0]         mask;
        always_comb for (int i = 0; i < 27; i++) mask[8*i +: 8] = {8{w[i]}};
        always_ff @(posedge clk) sel <= win & mask;
        bnn_adder_tree #(.N(27), .B(8)) u_pos (.clk, .in(sel), .sum(pos));
        always_ff @(posedge clk) begin
            limit  <= $signed({t[TW-1], t}) + $signed({2'b00, sum_all});
            pos_q  <= pos;
            out[p] <= ($signed({1'b0, pos_q, 1'b0}) >= limit);
        end
    end
endmodule

// Last layer: one PE scores the classes in turn and keeps the best one and the runner-up score.
module bnn_classifier #(
    parameter int IN      = 32,
    parameter int CLASSES = 10,
    localparam int LF  = $clog2(CLASSES),
    localparam int SCW = $clog2(IN + 1)
) (
    input  logic                clk,
    input  logic                rst,
    input  logic                c_we,
    input  logic [9:0]          c_neuron,
    input  logic [6:0]          c_word,
    input  logic [63:0]         c_data,
    input  logic                go,
    input  logic [LF-1:0]       fold,
    input  logic [IN-1:0]       in,
    output logic                out_valid,
    output logic [LF+2*SCW-1:0] out         // {class, score, margin}
);
    localparam int G   = ((IN + 5) / 6 + 5) / 6;
    localparam int LAT = 4 + (($clog2(G) + 1) >> 1);

    logic [LAT:0]             valid;
    logic [LAT:0][LF-1:0]     folds;
    logic [IN-1:0]            act, w;
    logic [$clog2(G)+5:0]     count;
    always_ff @(posedge clk) begin
        valid <= rst ? '0 : {valid[LAT-1:0], go};
        folds <= {folds[LAT-1:0], fold};
        if (go) act <= in;
    end
    logic          q_we;
    logic [9:0]    q_neuron;
    logic [IN-1:0] q_w;
    logic [IN-1:0] mem [0:CLASSES-1];
    bnn_config #(.IN(IN), .TW(1)) u_config (
        .clk, .c_we, .c_neuron, .c_word, .c_data, .we(q_we), .neuron(q_neuron), .w(q_w), .t());
    always_ff @(posedge clk) begin
        if (q_we) mem[q_neuron[LF-1:0]] <= q_w;
        if (go)   w <= mem[fold];
    end
    bnn_match_count #(.IN(IN)) u_count (.clk, .a(act), .w, .count);

    logic [SCW-1:0] score, best, second;
    logic [LF-1:0]  best_class;
    logic           first, better, done;
    assign score  = SCW'(count);
    assign first  = (folds[LAT-1] == '0);
    assign better = first || (score > best);
    always_ff @(posedge clk) begin
        if (valid[LAT-1]) begin
            if (better) begin
                best       <= score;
                best_class <= folds[LAT-1];
                second     <= first ? '0 : best;
            end else if (score > second)
                second     <= score;
        end
        done      <= !rst && valid[LAT-1] && folds[LAT-1] == LF'(CLASSES - 1);
        out_valid <= !rst && done;
        out       <= {best_class, best, best - second};
    end
endmodule
