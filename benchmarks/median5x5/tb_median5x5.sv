// Self-checking TB for median5x5: two 256 x 24 frames of random pixels with salt-and-pepper
// impulses (and a constant patch) streamed back to back; every interior output pixel, in raster
// order, is compared with the median of its 5x5 neighbourhood computed by sorting in the TB.
`timescale 1ns/1ps
module tb_median5x5;
    localparam int W = 256, H = 24, NF = 2;
    logic clk = 0, rst = 1, sof = 0; logic [7:0] pix = 0;
    logic out_valid; logic [7:0] out_pix;
    always #5 clk = ~clk;
    median5x5 dut(.*);

    logic [7:0] img [NF][H][W];
    int errors = 0, nout = 0, of = 0, ox = 2, oy = 2;

    function automatic logic [7:0] med(int f, int cy, int cx);
        logic [7:0] v [25]; logic [7:0] t; int n = 0;
        for (int dy = -2; dy <= 2; dy++) for (int dx = -2; dx <= 2; dx++) v[n++] = img[f][cy+dy][cx+dx];
        for (int i = 0; i < 25; i++) for (int j = 0; j < 24 - i; j++)
            if (v[j] > v[j+1]) begin t = v[j]; v[j] = v[j+1]; v[j+1] = t; end
        return v[12];
    endfunction

    always @(posedge clk) begin
        #1;
        if (out_valid) begin
            logic [7:0] e; e = med(of, oy, ox);
            if (out_pix !== e) begin errors++; if (errors < 10) $display("f%0d (%0d,%0d): %0d exp %0d", of, ox, oy, out_pix, e); end
            nout++;
            ox++; if (ox == W - 2) begin ox = 2; oy++; if (oy == H - 2) begin oy = 2; of++; end end
        end
    end

    initial begin
        for (int f = 0; f < NF; f++) for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) begin
            int r; r = $urandom % 100;
            img[f][y][x] = (r < 5) ? 8'd0 : (r < 10) ? 8'd255 : 8'(100 + ($urandom % 60));
            if (f == 1 && x > 100 && x < 140) img[f][y][x] = (r < 20) ? 8'd255 : 8'd77;
        end
        repeat (3) @(negedge clk); rst = 0;
        for (int f = 0; f < NF; f++) for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) begin
            @(negedge clk); sof = (x == 0 && y == 0); pix = img[f][y][x];
        end
        @(negedge clk); sof = 0;
        repeat (5) @(negedge clk);
        if (errors == 0 && nout == NF * (H - 4) * (W - 4)) $display("PASS (%0d output pixels)", nout);
        else $display("FAIL %0d errors, %0d outputs (exp %0d)", errors, nout, NF * (H - 4) * (W - 4));
        $finish;
    end
endmodule
