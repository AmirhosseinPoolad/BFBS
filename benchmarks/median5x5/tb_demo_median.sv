// =============================================================================
// tb_demo_median.sv
// Visualizable demo for median5x5 (256x256 8-bit grayscale raster stream).
// Synthesizes a recognizable 256x256 coastal lighthouse & geometric test scene,
// corrupts it with heavy 25% salt-and-pepper impulse noise, streams it through
// the hardware 32-key Batcher odd-even merge 5x5 median filter, and writes:
//   - median_clean.bmp, median_noisy.bmp, median_denoised.bmp (256x256 BMPs)
//   - median_strip.bmp (3-panel side-by-side: Clean | 25% S&P Noise | RTL Median)
//
// Usage (from repo root):
//   iverilog -g2012 -o /tmp/demo_median.vvp \
//     benchmarks/median5x5/tb_demo_median.sv \
//     benchmarks/median5x5/median5x5.sv
//   mkdir -p demos/median5x5
//   (cd demos/median5x5 && vvp -n /tmp/demo_median.vvp)
// =============================================================================
`timescale 1ns/1ps

module tb_demo_median;
    localparam int W = 256;
    localparam int H = 256;

    logic       clk = 0, rst = 1, sof = 0;
    logic [7:0] pix = 0;
    logic       out_valid;
    logic [7:0] out_pix;

    always #5 clk = ~clk;

    median5x5 #(.W(W)) dut (
        .clk       (clk),
        .rst       (rst),
        .sof       (sof),
        .pix       (pix),
        .out_valid (out_valid),
        .out_pix   (out_pix)
    );

    logic [7:0] img_clean    [0:H-1][0:W-1];
    logic [7:0] img_noisy    [0:H-1][0:W-1];
    logic [7:0] img_denoised [0:H-1][0:W-1];

    int ox = 2, oy = 2, nout = 0;
    int band_id = -1, y_in_start = 0, y_in_end = H - 1;

    always @(posedge clk) begin
        #1;
        if (out_valid) begin
            if (oy < H - 2 && ox < W - 2)
                img_denoised[oy][ox] = out_pix;
            nout++;
            ox++;
            if (ox == W - 2) begin
                ox = 2;
                oy++;
            end
        end
    end

    task automatic write_le16(input int fd_h, input logic [15:0] val);
        $fwrite(fd_h, "%c%c", val[7:0], val[15:8]);
    endtask

    task automatic write_le32(input int fd_h, input logic [31:0] val);
        $fwrite(fd_h, "%c%c%c%c", val[7:0], val[15:8], val[23:16], val[31:24]);
    endtask

    task automatic write_gray_bmp(input string fname, input int which);
        int fd, y, x;
        logic [7:0] v;
        fd = $fopen(fname, "wb");
        $fwrite(fd, "BM");
        write_le32(fd, 54 + W * H * 3);
        write_le16(fd, 16'd0);
        write_le16(fd, 16'd0);
        write_le32(fd, 54);
        write_le32(fd, 40);
        write_le32(fd, W);
        write_le32(fd, H);
        write_le16(fd, 16'd1);
        write_le16(fd, 16'd24);
        write_le32(fd, 0);
        write_le32(fd, W * H * 3);
        write_le32(fd, 2835);
        write_le32(fd, 2835);
        write_le32(fd, 0);
        write_le32(fd, 0);
        for (y = H - 1; y >= 0; y--) begin
            for (x = 0; x < W; x++) begin
                v = (which == 0) ? img_clean[y][x] :
                    (which == 1) ? img_noisy[y][x] : img_denoised[y][x];
                $fwrite(fd, "%c%c%c", v, v, v);
            end
        end
        $fclose(fd);
    endtask

    // 3-panel strip: 3*256 + 4*8 = 800 x 272
    task automatic write_strip_bmp;
        int fd, sy, sx, p, bx, px, py;
        int W_TOT = 3 * W + 4 * 8;
        int H_TOT = H + 2 * 8;
        int img_sz = W_TOT * H_TOT * 3;
        logic [7:0] r, g, b, v;
        fd = $fopen("median_strip.bmp", "wb");
        $fwrite(fd, "BM");
        write_le32(fd, 54 + img_sz);
        write_le16(fd, 16'd0);
        write_le16(fd, 16'd0);
        write_le32(fd, 54);
        write_le32(fd, 40);
        write_le32(fd, W_TOT);
        write_le32(fd, H_TOT);
        write_le16(fd, 16'd1);
        write_le16(fd, 16'd24);
        write_le32(fd, 0);
        write_le32(fd, img_sz);
        write_le32(fd, 2835);
        write_le32(fd, 2835);
        write_le32(fd, 0);
        write_le32(fd, 0);
        for (sy = H_TOT - 1; sy >= 0; sy--) begin
            for (sx = 0; sx < W_TOT; sx++) begin
                r = 8'd26; g = 8'd30; b = 8'd40;
                if (sy >= 8 && sy < 8 + H) begin
                    py = sy - 8;
                    for (p = 0; p < 3; p++) begin
                        bx = 8 + p * (W + 8);
                        if (sx >= bx && sx < bx + W) begin
                            px = sx - bx;
                            v = (p == 0) ? img_clean[py][px] :
                                (p == 1) ? img_noisy[py][px] : img_denoised[py][px];
                            r = v; g = v; b = v;
                        end
                    end
                end
                $fwrite(fd, "%c%c%c", b, g, r);
            end
        end
        $fclose(fd);
    endtask

    initial begin
        int y, x, val, rng, r, cliff_top, stripe;
        real dx, dy, rad_d, dx2, dy2, d2, half_w, wave, beam_y, beam_hw, atten, ref_w, shade, rdx, rdy;
        real mse_n, mse_d, psnr_n, psnr_d, diff;

        // 1. Synthesize 256x256 lighthouse-at-night coastal scene
        for (y = 0; y < H; y++) begin
            for (x = 0; x < W; x++) begin
                // Night sky gradient (top -> horizon at y=176)
                if (y < 176) begin
                    val = 28 + (y * 95) / 176;
                    // Glowing crescent moon at (196, 54)
                    dx = x - 196.0; dy = y - 54.0;
                    rad_d = $sqrt(dx*dx + dy*dy);
                    if (rad_d < 24.0) begin
                        dx2 = x - 206.0; dy2 = y - 48.0;
                        d2  = $sqrt(dx2*dx2 + dy2*dy2);
                        if (d2 > 20.0) val = 238;
                    end else if (rad_d < 44.0) begin
                        val = val + $rtoi(30.0 * (1.0 - (rad_d - 24.0) / 20.0));
                    end
                    // Lighthouse searchlight beam sweeping right from lantern (96, 74)
                    if (x > 96) begin
                        beam_y  = 74.0 + (x - 96.0) * 0.14;
                        beam_hw = 6.0  + (x - 96.0) * 0.15;
                        if ((y > beam_y - beam_hw) && (y < beam_y + beam_hw)) begin
                            atten = (1.0 - ((y - beam_y) * (y - beam_y)) / (beam_hw * beam_hw)) *
                                    (1.0 - (x - 96.0) / 220.0);
                            if (atten > 0.0) val = val + $rtoi(95.0 * atten);
                        end
                    end
                    // Distant mountain silhouette
                    if (y > 148 + $rtoi(16.0 * $sin(x * 0.032) + 8.0 * $cos(x * 0.075)))
                        val = 42;
                end else begin
                    // Ocean with horizontal moonlit ripple bands
                    wave = $sin((y - 176) * 0.55 + $sin(x * 0.06) * 1.6);
                    val  = 45 + (y - 176) / 3 + $rtoi(18.0 * wave);
                    // Shimmering moon reflection column around x=196
                    if (x > 164 && x < 228) begin
                        ref_w = 1.0 - ((x - 196.0) * (x - 196.0)) / (32.0 * 32.0);
                        if (wave > 0.25) val = val + $rtoi(95.0 * ref_w);
                    end
                end

                // Rocky cliff base under lighthouse
                if (y >= 170 && x >= 44 && x <= 148) begin
                    cliff_top = 172 + ((x - 96) * (x - 96)) / 95;
                    if (y >= cliff_top) val = 36 + ((x * 3 + y * 5) & 15);
                end

                // Tapered striped lighthouse tower centered at x=96, y=82..182
                if (y >= 82 && y <= 182) begin
                    half_w = 11.0 + (y - 82.0) * 0.10;
                    if (x >= (96.0 - half_w) && x <= (96.0 + half_w)) begin
                        // Red/white horizontal bands + cylindrical shading
                        shade = 1.0 - 0.35 * ((x - 96.0) / half_w) * ((x - 96.0) / half_w)
                                    - 0.22 * ((x - 96.0) / half_w);
                        stripe = (((y - 82) / 20) & 1);
                        val = $rtoi((stripe ? 235.0 : 88.0) * shade);
                        // Dark arched doorway & two tower windows
                        if ((y >= 162 && y <= 182 && x >= 91 && x <= 101) ||
                            (y >= 112 && y <= 122 && x >= 93 && x <= 99) ||
                            (y >= 138 && y <= 148 && x >= 93 && x <= 99))
                            val = 24;
                    end
                end

                // Lantern room, gallery rail, and dome roof (y=56..82)
                if (y >= 79 && y <= 82 && x >= 80 && x <= 112) val = 55; // balcony
                if (y >= 67 && y <= 78 && x >= 86 && x <= 106) begin
                    val = 248; // bright lantern glass
                    if (x == 86 || x == 92 || x == 100 || x == 106) val = 48; // mullions
                end
                if (y >= 54 && y <= 66) begin
                    rdx = x - 96.0;
                    rdy = (67.0 - y) * 1.1;
                    if (rdx*rdx + rdy*rdy <= 13.0*13.0) val = 58;
                end

                // Keeper's cottage beside lighthouse (x=116..154, y=148..180)
                if (y >= 156 && y <= 180 && x >= 116 && x <= 152) begin
                    val = 195;
                    if (y >= 164 && y <= 173 && x >= 124 && x <= 134) val = 240; // lit window
                    if (y >= 164 && y <= 173 && x >= 140 && x <= 147) val = 45;  // dark window
                end
                if (y >= 144 && y <= 155) begin
                    if (x >= (134 - (y - 144) * 2) && x <= (134 + (y - 144) * 2) && x >= 113 && x <= 155)
                        val = 68;
                end

                if (val < 0) val = 0;
                if (val > 255) val = 255;
                img_clean[y][x]    = val[7:0];
                img_denoised[y][x] = 8'd0; // 2px border dropped by RTL (uncomputed -> black)
            end
        end

        // 2. Corrupt with heavy 25% salt-and-pepper impulse noise
        rng = 32'hCAFEBABE;
        mse_n = 0.0;
        for (y = 0; y < H; y++) begin
            for (x = 0; x < W; x++) begin
                rng = rng * 1103515245 + 12345;
                r   = (rng >> 16) % 100;
                if (r < 12)      img_noisy[y][x] = 8'd0;
                else if (r < 25) img_noisy[y][x] = 8'd255;
                else             img_noisy[y][x] = img_clean[y][x];
                diff  = ($itor(img_noisy[y][x]) - $itor(img_clean[y][x])) / 255.0;
                mse_n = mse_n + diff * diff;
            end
        end
        psnr_n = -10.0 * $log10(mse_n / (W * H));

        // 3. Stream full 256x256 noisy frame (or 20-row band if +BAND=k is set) through median5x5 RTL
        if ($value$plusargs("BAND=%d", band_id)) begin
            // 16 bands of 16 output rows each covering y=2..253 (2-row overlap top & bottom)
            y_in_start = band_id * 16;
            y_in_end   = y_in_start + 19;
            if (y_in_end >= H) y_in_end = H - 1;
            oy = y_in_start + 2;
            ox = 2;
        end else begin
            y_in_start = 0;
            y_in_end   = H - 1;
            oy = 2;
            ox = 2;
        end

        repeat (4) @(negedge clk);
        rst = 0;
        for (y = y_in_start; y <= y_in_end; y++) begin
            for (x = 0; x < W; x++) begin
                @(negedge clk);
                sof = (x == 0 && y == y_in_start);
                pix = img_noisy[y][x];
            end
        end
        @(negedge clk);
        sof = 0;
        repeat (8) @(negedge clk);

        if (band_id >= 0) begin
            int fd_b;
            string bname;
            $sformat(bname, "median_band_%02d.bin", band_id);
            fd_b = $fopen(bname, "wb");
            for (y = y_in_start + 2; y <= y_in_end - 2; y++)
                for (x = 0; x < W; x++)
                    $fwrite(fd_b, "%c", img_denoised[y][x]);
            $fclose(fd_b);
            if (band_id == 0) begin
                write_gray_bmp("median_clean.bmp", 0);
                write_gray_bmp("median_noisy.bmp", 1);
            end
            $display("PASS: Band %02d (rows %0d..%0d): nout=%0d -> %0s",
                     band_id, y_in_start + 2, y_in_end - 2, nout, bname);
            $finish;
        end

        // Compute interior PSNR after hardware 5x5 median filter
        mse_d = 0.0;
        for (y = 2; y < H - 2; y++) begin
            for (x = 2; x < W - 2; x++) begin
                diff  = ($itor(img_denoised[y][x]) - $itor(img_clean[y][x])) / 255.0;
                mse_d = mse_d + diff * diff;
            end
        end
        psnr_d = -10.0 * $log10(mse_d / ((W - 4) * (H - 4)));
        $display("median5x5 (256x256, 25%% S&P noise): nout=%0d Noisy PSNR=%5.2f dB -> RTL Median PSNR=%5.2f dB",
                 nout, psnr_n, psnr_d);

        write_gray_bmp("median_clean.bmp",    0);
        write_gray_bmp("median_noisy.bmp",    1);
        write_gray_bmp("median_denoised.bmp", 2);
        write_strip_bmp();

        $display("PASS: Wrote median_clean/noisy/denoised.bmp and median_strip.bmp");
        $finish;
    end
endmodule
