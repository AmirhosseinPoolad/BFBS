// =============================================================================
// tb_demo_deconv.v
// Visualizable demo for richardson_lucy_deconv (64x64 Q4.12, 9x9 PSF).
// Generates a high-contrast 64x64 astronomical/optical scene (ringed planet,
// binary star pair, crosshairs, resolution test bars), blurs it with an
// elliptical 9x9 Gaussian+defocus PSF, runs the hardware Richardson-Lucy
// deconvolution accelerator for 1, 5, 15, and 30 iterations, and writes:
//   - rl_gt.bmp, rl_blurred.bmp, rl_iter01.bmp, rl_iter05.bmp,
//     rl_iter15.bmp, rl_iter30.bmp (native 64x64 24-bit BMPs)
//   - rl_deconv_strip.bmp (6-panel 4x-upscaled comparison strip:
//     Ground Truth | Blurred | Iter 1 | Iter 5 | Iter 15 | Iter 30)
//
// Usage (from repo root):
//   iverilog -g2005 -o /tmp/demo_rl.vvp \
//     benchmarks/richardson_lucy_deconv/tb_demo_deconv.v \
//     benchmarks/richardson_lucy_deconv/richardson_lucy_deconv.v
//   mkdir -p demos/richardson_lucy_deconv
//   (cd demos/richardson_lucy_deconv && vvp -n /tmp/demo_rl.vvp)
// =============================================================================
`timescale 1ns/1ps

module tb_demo_deconv;
    localparam IMG_W    = 64;
    localparam IMG_H    = 64;
    localparam PAR_PIX  = 16;
    localparam PSF_SZ   = 9;
    localparam HALF     = (PSF_SZ - 1) / 2;
    localparam DATA_W   = 16;
    localparam FRAC_W   = 12;
    localparam NUM_PIX  = IMG_W * IMG_H;
    localparam PSF_TAPS = PSF_SZ * PSF_SZ;

    reg         clk;
    reg         rst_n;
    reg         img_wr_en;
    reg         psf_wr_en;
    reg         cfg_wr_en;
    reg         out_rd_en;
    reg  [11:0] host_addr;
    reg  [15:0] host_wdata;
    reg         start;
    wire        busy;
    wire        done;
    wire        iter_done;
    wire [7:0]  iters_run;
    wire [31:0] final_l1_delta;
    wire [15:0] out_rd_data;
    wire        out_rd_valid;

    richardson_lucy_deconv #(
        .IMG_W  (IMG_W),
        .IMG_H  (IMG_H),
        .PAR_PIX(PAR_PIX),
        .PSF_SZ (PSF_SZ),
        .DATA_W (DATA_W),
        .FRAC_W (FRAC_W)
    ) dut (
        .clk           (clk),
        .rst_n         (rst_n),
        .img_wr_en     (img_wr_en),
        .psf_wr_en     (psf_wr_en),
        .cfg_wr_en     (cfg_wr_en),
        .out_rd_en     (out_rd_en),
        .host_addr     (host_addr),
        .host_wdata    (host_wdata),
        .start         (start),
        .busy          (busy),
        .done          (done),
        .iter_done     (iter_done),
        .iters_run     (iters_run),
        .final_l1_delta(final_l1_delta),
        .out_rd_data   (out_rd_data),
        .out_rd_valid  (out_rd_valid)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // 6 panels: 0=GT, 1=Blurred, 2=Iter1, 3=Iter5, 4=Iter15, 5=Iter30
    real       gt_img    [0:NUM_PIX-1];
    real       obs_real  [0:NUM_PIX-1];
    reg [15:0] obs_q     [0:NUM_PIX-1];
    reg [7:0]  panels    [0:5][0:NUM_PIX-1];
    real       psf_real  [0:PSF_TAPS-1];
    reg [15:0] psf_q     [0:PSF_TAPS-1];

    function integer clamp_idx;
        input integer val, hi;
        begin
            if (val < 0) clamp_idx = 0;
            else if (val > hi) clamp_idx = hi;
            else clamp_idx = val;
        end
    endfunction

    function [15:0] real_to_q412;
        input real x;
        real sc;
        integer iv;
        begin
            if (x <= 0.0) real_to_q412 = 16'd0;
            else begin
                sc = x * 4096.0 + 0.5;
                if (sc >= 65535.0) real_to_q412 = 16'hFFFF;
                else begin
                    iv = $rtoi(sc);
                    real_to_q412 = iv[15:0];
                end
            end
        end
    endfunction

    function [7:0] q412_to_u8;
        input [15:0] q;
        integer iv;
        begin
            // 1.0 in Q4.12 is 4096 -> maps to 255
            iv = ($itor(q) / 4096.0) * 255.0 + 0.5;
            if (iv < 0) iv = 0;
            if (iv > 255) iv = 255;
            q412_to_u8 = iv[7:0];
        end
    endfunction

    task write_le16;
        input integer fd_h;
        input [15:0] val;
        begin
            $fwrite(fd_h, "%c%c", val[7:0], val[15:8]);
        end
    endtask

    task write_le32;
        input integer fd_h;
        input [31:0] val;
        begin
            $fwrite(fd_h, "%c%c%c%c", val[7:0], val[15:8], val[23:16], val[31:24]);
        end
    endtask

    task write_gray_bmp;
        input [8*64-1:0] fname;
        input integer panel_id;
        integer fd, y, x;
        reg [7:0] v;
        begin
            fd = $fopen(fname, "wb");
            $fwrite(fd, "BM");
            write_le32(fd, 32'd54 + 32'd64 * 32'd64 * 32'd3);
            write_le16(fd, 16'd0);
            write_le16(fd, 16'd0);
            write_le32(fd, 32'd54);
            write_le32(fd, 32'd40);
            write_le32(fd, 32'd64);
            write_le32(fd, 32'd64);
            write_le16(fd, 16'd1);
            write_le16(fd, 16'd24);
            write_le32(fd, 32'd0);
            write_le32(fd, 32'd64 * 32'd64 * 32'd3);
            write_le32(fd, 32'd2835);
            write_le32(fd, 32'd2835);
            write_le32(fd, 32'd0);
            write_le32(fd, 32'd0);
            for (y = IMG_H - 1; y >= 0; y = y - 1) begin
                for (x = 0; x < IMG_W; x = x + 1) begin
                    v = panels[panel_id][y * IMG_W + x];
                    $fwrite(fd, "%c%c%c", v, v, v);
                end
            end
            $fclose(fd);
        end
    endtask

    // Write 6-panel strip (each 64x64 upscaled 4x -> 256x256, 8px border)
    // Total width = 6*256 + 7*8 = 1592 (divisible by 4 -> no row padding needed)
    // Total height = 256 + 2*8 = 272
    task write_strip_bmp;
        integer fd, sy, sx, p, bx, by, px, py;
        integer W_TOT, H_TOT, img_sz;
        reg [7:0] r, g, b, v;
        begin
            W_TOT  = 6 * 256 + 7 * 8; // 1592
            H_TOT  = 256 + 2 * 8;     // 272
            img_sz = W_TOT * H_TOT * 3;
            fd = $fopen("rl_deconv_strip.bmp", "wb");
            $fwrite(fd, "BM");
            write_le32(fd, 32'd54 + img_sz);
            write_le16(fd, 16'd0);
            write_le16(fd, 16'd0);
            write_le32(fd, 32'd54);
            write_le32(fd, 32'd40);
            write_le32(fd, W_TOT);
            write_le32(fd, H_TOT);
            write_le16(fd, 16'd1);
            write_le16(fd, 16'd24);
            write_le32(fd, 32'd0);
            write_le32(fd, img_sz);
            write_le32(fd, 32'd2835);
            write_le32(fd, 32'd2835);
            write_le32(fd, 32'd0);
            write_le32(fd, 32'd0);
            for (sy = H_TOT - 1; sy >= 0; sy = sy - 1) begin
                for (sx = 0; sx < W_TOT; sx = sx + 1) begin
                    r = 8'd28; g = 8'd32; b = 8'd42;
                    if (sy >= 8 && sy < 264) begin
                        py = (sy - 8) >> 2;
                        for (p = 0; p < 6; p = p + 1) begin
                            bx = 8 + p * (256 + 8);
                            if (sx >= bx && sx < bx + 256) begin
                                px = (sx - bx) >> 2;
                                v  = panels[p][py * IMG_W + px];
                                r  = v; g = v; b = v;
                            end
                        end
                    end
                    $fwrite(fd, "%c%c%c", b, g, r);
                end
            end
            $fclose(fd);
        end
    endtask

    task run_rl_pass;
        input integer max_iters;
        input integer panel_id;
        integer i, cyc, rd_idx;
        real mse, diff, psnr;
        begin
            // Reset & reload image + PSF + config
            @(negedge clk);
            rst_n      = 1'b0;
            img_wr_en  = 1'b0;
            psf_wr_en  = 1'b0;
            cfg_wr_en  = 1'b0;
            out_rd_en  = 1'b0;
            start      = 1'b0;
            repeat (4) @(posedge clk);
            @(negedge clk);
            rst_n = 1'b1;
            @(posedge clk);

            // Load 64x64 blurred observation image
            for (i = 0; i < NUM_PIX; i = i + 1) begin
                @(negedge clk);
                img_wr_en  = 1'b1;
                host_addr  = i[11:0];
                host_wdata = obs_q[i];
                @(posedge clk);
            end
            @(negedge clk);
            img_wr_en = 1'b0;

            // Load 9x9 PSF
            for (i = 0; i < PSF_TAPS; i = i + 1) begin
                @(negedge clk);
                psf_wr_en  = 1'b1;
                host_addr  = i[11:0];
                host_wdata = psf_q[i];
                @(posedge clk);
            end
            @(negedge clk);
            psf_wr_en = 1'b0;

            // Configure: max_iters, eps = 6 (~0.0015), tol = 0
            @(negedge clk); cfg_wr_en = 1'b1; host_addr = 12'd0; host_wdata = max_iters[15:0]; @(posedge clk);
            @(negedge clk); cfg_wr_en = 1'b1; host_addr = 12'd1; host_wdata = 16'd6;           @(posedge clk);
            @(negedge clk); cfg_wr_en = 1'b1; host_addr = 12'd2; host_wdata = 16'd0;           @(posedge clk);
            @(negedge clk); cfg_wr_en = 1'b1; host_addr = 12'd3; host_wdata = 16'd0;           @(posedge clk);
            @(negedge clk); cfg_wr_en = 1'b0;

            // Start
            @(negedge clk); start = 1'b1; @(posedge clk);
            @(negedge clk); start = 1'b0;

            cyc = 0;
            while (!done && cyc < 200000) begin
                @(posedge clk);
                cyc = cyc + 1;
            end

            // Readback 4096 pixels (2-cycle pipelined read latency)
            mse = 0.0;
            rd_idx = 0;
            for (i = 0; i < NUM_PIX + 2; i = i + 1) begin
                @(negedge clk);
                if (i < NUM_PIX) begin
                    out_rd_en = 1'b1;
                    host_addr = i[11:0];
                end else begin
                    out_rd_en = 1'b0;
                end
                @(posedge clk);
                #1;
                if (out_rd_valid && rd_idx < NUM_PIX) begin
                    panels[panel_id][rd_idx] = q412_to_u8(out_rd_data);
                    diff = ($itor(out_rd_data) / 4096.0) - gt_img[rd_idx];
                    mse  = mse + diff * diff;
                    rd_idx = rd_idx + 1;
                end
            end
            mse  = mse / NUM_PIX;
            psnr = (mse > 1e-12) ? (-10.0 * $log10(mse)) : 99.9;
            $display("RL iter=%2d: cycles=%5d iters_run=%2d final_L1=%8d PSNR=%5.2f dB",
                     max_iters, cyc, iters_run, final_l1_delta, psnr);
        end
    endtask

    integer y, x, r, c, sy, sx, tap, qsum;
    real dx, dy, dist2, rx, ry, ang, ca, sa, val, psf_sum, acc, mse_b, diff_b, psnr_b;

    initial begin
        rst_n = 1'b0; img_wr_en = 1'b0; psf_wr_en = 1'b0; cfg_wr_en = 1'b0;
        out_rd_en = 1'b0; host_addr = 12'd0; host_wdata = 16'd0; start = 1'b0;

        // 1. Build crisp 64x64 astronomical/optical test target (Hubble-style)
        //    - Ringed planet (Saturn) centered at (24, 26)
        //    - Close binary star pair + diffraction spikes at (49, 14) & (53, 18)
        //    - High-contrast 3-bar USAF resolution target at bottom-right (36..59, 40..57)
        //    - Bright calibration crosshair + corner fiducials
        ang = 0.42; // ~24 deg ring tilt
        ca  = $cos(ang);
        sa  = $sin(ang);
        for (y = 0; y < IMG_H; y = y + 1) begin
            for (x = 0; x < IMG_W; x = x + 1) begin
                val = 0.03; // deep space background

                // Saturn tilted ring ellipse (behind & in front of globe)
                dx = x - 24.0;
                dy = y - 26.0;
                rx =  dx * ca + dy * sa;
                ry = -dx * sa + dy * ca;
                dist2 = (rx / 18.0) * (rx / 18.0) + (ry / 5.5) * (ry / 5.5);
                if (dist2 >= 0.58 && dist2 <= 1.05) begin
                    // Cassini division gap in the ring
                    if (dist2 < 0.78 || dist2 > 0.86)
                        val = 0.82;
                    else
                        val = 0.14;
                end

                // Planet globe with Lambertian limb shading + cloud bands
                dist2 = dx * dx + dy * dy;
                if (dist2 <= 9.2 * 9.2) begin
                    // Front half of ring passes in front of globe (ry > 0)
                    if (!((ry > 0.0) && (((rx/18.0)*(rx/18.0) + (ry/5.5)*(ry/5.5)) >= 0.58) &&
                          (((rx/18.0)*(rx/18.0) + (ry/5.5)*(ry/5.5)) <= 1.05))) begin
                        val = 0.92 * (1.0 - 0.45 * (dist2 / 85.0));
                        if (((y - 26) == -2) || ((y - 26) == 2))
                            val = val * 0.72;
                    end
                end

                // Close binary star pair (blurred into one blob by PSF, resolved by RL!)
                if ((x == 48 && y == 14) || (x == 53 && y == 17)) val = 1.00;
                if ((x == 49 && y == 14) || (x == 48 && y == 15)) val = 0.85;
                if ((x == 54 && y == 17) || (x == 53 && y == 18)) val = 0.85;
                // Secondary crisp star with 4-point diffraction cross at (12, 50)
                if (x == 12 && y == 50) val = 1.00;
                if (((x >= 9 && x <= 15 && y == 50) || (y >= 47 && y <= 53 && x == 12)) && val < 0.55)
                    val = 0.55;
                // Faint companion star at (19, 52)
                if ((x == 19 || x == 20) && (y == 52 || y == 53)) val = 0.85;

                // High-contrast 3-bar horizontal & vertical resolution target
                if (y >= 42 && y <= 56 && x >= 34 && x <= 44) begin
                    if ((x == 35 || x == 36) || (x == 39 || x == 40) || (x == 43 || x == 44))
                        val = 0.95;
                end
                if (x >= 48 && x <= 59 && y >= 42 && y <= 56) begin
                    if ((y == 43 || y == 44) || (y == 47 || y == 48) || (y == 51 || y == 52) || (y == 55 || y == 56))
                        val = 0.95;
                end

                // Thin top-left corner bracket & fiducial dots
                if ((y == 5 && x >= 5 && x <= 12) || (x == 5 && y >= 5 && y <= 12))
                    val = 0.88;
                if ((x == 40 && y == 9) || (x == 44 && y == 9))
                    val = 0.95;

                gt_img[y * IMG_W + x] = val;
                panels[0][y * IMG_W + x] = q412_to_u8(real_to_q412(val));
            end
        end

        // 2. Build elliptical Gaussian + slight motion 9x9 PSF (normalized to 4096 in Q4.12)
        psf_sum = 0.0;
        for (r = 0; r < PSF_SZ; r = r + 1) begin
            for (c = 0; c < PSF_SZ; c = c + 1) begin
                dx = c - HALF;
                dy = r - HALF;
                // Elliptical optical blur PSF (sigma_u = 1.55, sigma_v = 1.15, tilted 25 deg)
                rx =  dx * 0.9063 + dy * 0.4226;
                ry = -dx * 0.4226 + dy * 0.9063;
                val = $exp(-0.5 * ((rx * rx) / (1.55 * 1.55) + (ry * ry) / (1.15 * 1.15)));
                psf_real[r * PSF_SZ + c] = val;
                psf_sum = psf_sum + val;
            end
        end
        qsum = 0;
        for (tap = 0; tap < PSF_TAPS; tap = tap + 1) begin
            psf_real[tap] = psf_real[tap] / psf_sum;
            psf_q[tap]    = real_to_q412(psf_real[tap]);
            qsum          = qsum + psf_q[tap];
        end
        // Adjust center tap so Q4.12 kernel sums to exact 4096 (unity DC gain)
        psf_q[HALF * PSF_SZ + HALF] = psf_q[HALF * PSF_SZ + HALF] + (4096 - qsum);
        for (tap = 0; tap < PSF_TAPS; tap = tap + 1)
            psf_real[tap] = $itor(psf_q[tap]) / 4096.0;

        // 3. Forward blur gt_img with the exact 9x9 PSF (replicate edge)
        mse_b = 0.0;
        for (y = 0; y < IMG_H; y = y + 1) begin
            for (x = 0; x < IMG_W; x = x + 1) begin
                acc = 0.0;
                for (r = 0; r < PSF_SZ; r = r + 1) begin
                    sy = clamp_idx(y + r - HALF, IMG_H - 1);
                    for (c = 0; c < PSF_SZ; c = c + 1) begin
                        sx = clamp_idx(x + c - HALF, IMG_W - 1);
                        acc = acc + psf_real[r * PSF_SZ + c] * gt_img[sy * IMG_W + sx];
                    end
                end
                obs_real[y * IMG_W + x] = acc;
                obs_q[y * IMG_W + x]    = real_to_q412(acc);
                panels[1][y * IMG_W + x] = q412_to_u8(obs_q[y * IMG_W + x]);
                diff_b = acc - gt_img[y * IMG_W + x];
                mse_b  = mse_b + diff_b * diff_b;
            end
        end
        mse_b  = mse_b / NUM_PIX;
        psnr_b = -10.0 * $log10(mse_b);
        $display("Blurred observation: PSNR=%5.2f dB", psnr_b);

        // 4. Run hardware Richardson-Lucy deconvolution for 1, 5, 15, and 30 iterations
        run_rl_pass( 1, 2);
        run_rl_pass( 5, 3);
        run_rl_pass(15, 4);
        run_rl_pass(30, 5);

        // 5. Write native 64x64 BMPs + 6-panel 4x-upscaled comparison strip
        write_gray_bmp("rl_gt.bmp",      0);
        write_gray_bmp("rl_blurred.bmp", 1);
        write_gray_bmp("rl_iter01.bmp",  2);
        write_gray_bmp("rl_iter05.bmp",  3);
        write_gray_bmp("rl_iter15.bmp",  4);
        write_gray_bmp("rl_iter30.bmp",  5);
        write_strip_bmp();

        $display("PASS: Wrote rl_gt..rl_iter30.bmp and rl_deconv_strip.bmp");
        $finish;
    end
endmodule
