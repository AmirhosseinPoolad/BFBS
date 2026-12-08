// Self-checking TB for census_stereo: synthetic rectified stereo pairs -- a random-texture
// background at disparity 4 and a fronto-parallel textured box at disparity 19, plus right-image
// noise -- two frames; every valid output (disparity, cost) vs a model that computes both census
// transforms, all 32 Hamming costs and the first-minimum WTA; and most box/background pixels
// must recover the true disparity.
`timescale 1ns/1ps
module tb_census_stereo;
    localparam int W = 128, H = 20, D = 32, NF = 2;
    logic clk = 0, rst = 1, sof = 0; logic [7:0] lpix = 0, rpix = 0;
    logic out_valid; logic [4:0] disp, cost;
    always #5 clk = ~clk;
    census_stereo dut(.*);

    logic [7:0] li [NF][H][W], ri [NF][H][W];
    int gt [H][W];
    int errors = 0, nout = 0, ngood = 0, ox, oy, of = 0;

    function automatic logic [23:0] cen(int f, bit right, int cy, int cx);
        logic [23:0] v; int n; logic [7:0] c, p;
        c = right ? ri[f][cy][cx] : li[f][cy][cx]; n = 0;
        for (int dy = -2; dy <= 2; dy++) for (int dx = -2; dx <= 2; dx++) if (dy != 0 || dx != 0) begin
            p = right ? ri[f][cy+dy][cx+dx] : li[f][cy+dy][cx+dx];
            v[n] = p < c; n++;
        end
        return v;
    endfunction

    task automatic wta(input int f, input int cy, input int cx, output int bd, output int bc);
        logic [23:0] lv; int c;
        lv = cen(f, 0, cy, cx); bc = 99; bd = 0;
        for (int d = 0; d < D; d++) begin
            begin logic [23:0] hx; hx = lv ^ cen(f, 1, cy, cx - d); c = 0; for (int b = 0; b < 24; b++) c += hx[b]; end
            if (c < bc) begin bc = c; bd = d; end
        end
    endtask

    // newest-pixel coordinates of each output: x from 4+D-1 .. W-1, y from 4 .. H-1
    initial begin ox = 4 + D - 1; oy = 4; end
    always @(posedge clk) begin
        #1;
        if (out_valid) begin
            int cx, cy, bc, bd;
            cx = ox - 2; cy = oy - 2;
            wta(of, cy, cx, bd, bc);
            if (disp !== bd || cost !== bc) begin errors++; if (errors < 10) $display("f%0d (%0d,%0d): d %0d c %0d exp %0d %0d", of, cx, cy, disp, cost, bd, bc); end
            if (disp == gt[cy][cx]) ngood++;
            nout++;
            ox++; if (ox == W) begin ox = 4 + D - 1; oy++; if (oy == H) begin oy = 4; of++; end end
        end
    end

    initial begin
        for (int f = 0; f < NF; f++) begin
            logic [7:0] tex [H][W + 64];
            for (int y = 0; y < H; y++) for (int x = 0; x < W + 64; x++) tex[y][x] = $urandom;
            for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) begin
                bit box; int dd;
                box = (x >= 60 && x < 100 && y >= 4 && y < 16);
                dd = box ? 19 : 4; gt[y][x] = dd;
                li[f][y][x] = box ? 8'(tex[y][x + 7] ^ 8'h5A) : tex[y][x + 32];
            end
            // right image: pixel x shows the scene point seen at left x + d
            for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) begin
                int xl; xl = x + 4;
                if (x + 19 >= 60 && x + 19 < 100 && y >= 4 && y < 16) xl = x + 19;
                ri[f][y][x] = (xl < W) ? 8'(li[f][y][xl] + ($urandom % 3) - 1) : 8'($urandom);
            end
        end
        repeat (3) @(negedge clk); rst = 0;
        for (int f = 0; f < NF; f++) for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) begin
            @(negedge clk); sof = (x == 0 && y == 0); lpix = li[f][y][x]; rpix = ri[f][y][x];
        end
        @(negedge clk); sof = 0;
        repeat (5) @(negedge clk);
        if (errors == 0 && nout == NF * (H - 4) * (W - 4 - D + 1) && ngood > nout * 2 / 3) $display("PASS (%0d pixels, %0d with true disparity)", nout, ngood);
        else $display("FAIL %0d errors, %0d outputs, %0d correct", errors, nout, ngood);
        $finish;
    end
endmodule
