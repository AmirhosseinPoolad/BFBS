// 5x5 median filter (salt-and-pepper denoising) for a raster video stream, one 8-bit pixel per
// clock (pixel-clock streaming, no stalls). Four line buffers + window as one free-running
// register shift chain (4*W+5 pixels). The 25 window pixels plus 3 x 0 and 4 x 255 pads form 32
// keys; an unpipelined Batcher odd-even merge network (only the cone of output 15 is kept)
// yields the 13th smallest = median. sof marks the first pixel of a frame; out_valid is high for
// interior output pixels (2-pixel border dropped), in raster order.
module median5x5 #(
    parameter int W = 256          // line width
) (
    input  logic       clk,
    input  logic       rst,
    input  logic       sof,
    input  logic [7:0] pix,
    output logic       out_valid,
    output logic [7:0] out_pix
);
    localparam int L = 4 * W + 5;
    logic [L-1:0][7:0] sr;         // sr[0] = newest pixel
    always_ff @(posedge clk) sr <= {sr[L-2:0], pix};

    // raster position of the newest pixel in sr[0]
    logic [$clog2(W)-1:0] x; logic [11:0] y; logic started;
    always_ff @(posedge clk) begin
        if (rst) begin started <= 1'b0; x <= '0; y <= '0; end
        else if (sof) begin started <= 1'b1; x <= '0; y <= '0; end
        else if (started) begin
            if (x == ($clog2(W))'(W - 1)) begin x <= '0; y <= y + 1'b1; end
            else x <= x + 1'b1;
        end
    end

    // window (row r = 0 newest line, column c = 0 newest pixel) + padding
    logic [31:0][7:0] k;
    always_comb begin
        for (int r = 0; r < 5; r++)
            for (int c = 0; c < 5; c++)
                k[r*5 + c] = sr[r*W + c];
        k[25] = 8'd0; k[26] = 8'd0; k[27] = 8'd0;
        k[28] = 8'd255; k[29] = 8'd255; k[30] = 8'd255; k[31] = 8'd255;
    end

    // Batcher odd-even merge sort of 32 keys (15 layers), combinational
    logic [15:0][31:0][7:0] st;
    assign st[0] = k;
    for (genvar lp = 0; lp < 5; lp++) begin : gp
        for (genvar lk = lp; lk >= 0; lk--) begin : gk
            localparam int P = 1 << lp, K = 1 << lk, S = lp * (lp + 1) / 2 + (lp - lk);
            logic [31:0][7:0] cur, nxt;
            assign cur = st[S];
            always_comb begin
                nxt = cur;
                for (int j = K % P; j <= 31 - K; j += 2 * K)
                    for (int i = 0; i < K; i++)
                        if (i + j + K < 32 && ((i + j) >> (lp + 1)) == ((i + j + K) >> (lp + 1)))
                            if (cur[i + j] > cur[i + j + K]) begin
                                nxt[i + j] = cur[i + j + K]; nxt[i + j + K] = cur[i + j];
                            end
            end
            assign st[S + 1] = nxt;
        end
    end

    always_ff @(posedge clk) begin
        out_pix   <= st[15][15];
        out_valid <= !rst && started && x >= 4 && y >= 4;
    end
endmodule
