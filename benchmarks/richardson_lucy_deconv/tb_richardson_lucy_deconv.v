module tb_richardson_lucy_deconv;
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

    // Host image and PSF buffers
    real    gt_img   [0:NUM_PIX-1];
    real    obs_real [0:NUM_PIX-1];
    reg [15:0] obs_q [0:NUM_PIX-1];
    reg [15:0] dut_q [0:NUM_PIX-1];

    real    psf_real [0:PSF_TAPS-1];
    reg [15:0] psf_q [0:PSF_TAPS-1];

    // Golden double-precision RL working buffers
    real    g_est    [0:NUM_PIX-1];
    real    g_blur   [0:NUM_PIX-1];
    real    g_ratio  [0:NUM_PIX-1];
    real    g_corr   [0:NUM_PIX-1];
    real    g_next   [0:NUM_PIX-1];
    real    g_l1;

    integer err_cnt;

    // -------------------------------------------------------------------------
    // Helper functions & tasks
    // -------------------------------------------------------------------------
    function integer clamp_idx;
        input integer val;
        input integer hi;
        begin
            if (val < 0)
                clamp_idx = 0;
            else if (val > hi)
                clamp_idx = hi;
            else
                clamp_idx = val;
        end
    endfunction

    function [15:0] real_to_q412;
        input real x;
        real scaled;
        integer iv;
        begin
            if (x <= 0.0) begin
                real_to_q412 = 16'd0;
            end else begin
                scaled = x * 4096.0 + 0.5;
                if (scaled >= 65535.0)
                    real_to_q412 = 16'hFFFF;
                else begin
                    iv = $rtoi(scaled);
                    real_to_q412 = iv[15:0];
                end
            end
        end
    endfunction

    function real q412_to_real;
        input [15:0] q;
        begin
            q412_to_real = $itor(q) / 4096.0;
        end
    endfunction

    // Independent double-precision 2D convolution (flip=0: H, flip=1: H^T)
    task golden_conv2d;
        input integer flip;
        input integer use_gt_src; // 0: g_est->g_blur, 1: g_ratio->g_corr, 2: gt_img->obs_real
        integer y, x, r, c, sy, sx, tap;
        real acc, w, pv;
        begin
            for (y = 0; y < IMG_H; y = y + 1) begin
                for (x = 0; x < IMG_W; x = x + 1) begin
                    acc = 0.0;
                    for (r = 0; r < PSF_SZ; r = r + 1) begin
                        sy = clamp_idx(y + r - HALF, IMG_H - 1);
                        for (c = 0; c < PSF_SZ; c = c + 1) begin
                            sx = clamp_idx(x + c - HALF, IMG_W - 1);
                            tap = flip ? ((PSF_SZ - 1 - r) * PSF_SZ + (PSF_SZ - 1 - c))
                                       : (r * PSF_SZ + c);
                            w = psf_real[tap];
                            if (use_gt_src == 2)
                                pv = gt_img[sy * IMG_W + sx];
                            else if (use_gt_src == 1)
                                pv = g_ratio[sy * IMG_W + sx];
                            else
                                pv = g_est[sy * IMG_W + sx];
                            acc = acc + w * pv;
                        end
                    end
                    if (use_gt_src == 2)
                        obs_real[y * IMG_W + x] = acc;
                    else if (use_gt_src == 1)
                        g_corr[y * IMG_W + x] = acc;
                    else
                        g_blur[y * IMG_W + x] = acc;
                end
            end
        end
    endtask

    // Independent double-precision Richardson-Lucy reference
    task run_golden_rl;
        input integer n_iters;
        input real    eps_r;
        integer it, i;
        real denom, rat, nv, d, max_q;
        begin
            max_q = 65535.0 / 4096.0;
            // Initialize O^(0) = I (using quantized I and quantized PSF values in real)
            for (i = 0; i < NUM_PIX; i = i + 1)
                g_est[i] = q412_to_real(obs_q[i]);
            for (i = 0; i < PSF_TAPS; i = i + 1)
                psf_real[i] = q412_to_real(psf_q[i]);

            g_l1 = 0.0;
            for (it = 0; it < n_iters; it = it + 1) begin
                golden_conv2d(0, 0); // g_blur = H * g_est
                for (i = 0; i < NUM_PIX; i = i + 1) begin
                    denom = g_blur[i] + eps_r;
                    if (denom < (1.0 / 4096.0))
                        denom = 1.0 / 4096.0;
                    rat = q412_to_real(obs_q[i]) / denom;
                    if (rat > max_q) rat = max_q;
                    if (rat < 0.0)   rat = 0.0;
                    g_ratio[i] = rat;
                end
                golden_conv2d(1, 1); // g_corr = H^T * g_ratio
                g_l1 = 0.0;
                for (i = 0; i < NUM_PIX; i = i + 1) begin
                    nv = g_est[i] * g_corr[i];
                    if (nv > max_q) nv = max_q;
                    if (nv < 0.0)   nv = 0.0;
                    d = nv - g_est[i];
                    if (d < 0.0) d = -d;
                    g_l1 = g_l1 + d;
                    g_next[i] = nv;
                end
                for (i = 0; i < NUM_PIX; i = i + 1)
                    g_est[i] = g_next[i];
            end
        end
    endtask

    // Host bus tasks
    task write_cfg;
        input [7:0]  max_iters;
        input [15:0] eps_q;
        input [31:0] tol_q;
        begin
            @(negedge clk);
            cfg_wr_en  = 1'b1;
            host_addr  = 12'd0;
            host_wdata = {8'd0, max_iters};
            @(negedge clk);
            host_addr  = 12'd1;
            host_wdata = eps_q;
            @(negedge clk);
            host_addr  = 12'd2;
            host_wdata = tol_q[15:0];
            @(negedge clk);
            host_addr  = 12'd3;
            host_wdata = tol_q[31:16];
            @(negedge clk);
            cfg_wr_en  = 1'b0;
            host_addr  = 12'd0;
            host_wdata = 16'd0;
        end
    endtask

    task load_psf;
        integer t;
        begin
            for (t = 0; t < PSF_TAPS; t = t + 1) begin
                @(negedge clk);
                psf_wr_en  = 1'b1;
                host_addr  = t[11:0];
                host_wdata = psf_q[t];
            end
            @(negedge clk);
            psf_wr_en  = 1'b0;
            host_addr  = 12'd0;
            host_wdata = 16'd0;
        end
    endtask

    task load_image;
        integer i;
        begin
            for (i = 0; i < NUM_PIX; i = i + 1) begin
                @(negedge clk);
                img_wr_en  = 1'b1;
                host_addr  = i[11:0];
                host_wdata = obs_q[i];
            end
            @(negedge clk);
            img_wr_en  = 1'b0;
            host_addr  = 12'd0;
            host_wdata = 16'd0;
        end
    endtask

    reg [31:0] iter_l1_hist [0:15];
    integer    iter_hist_cnt;

    task run_dut;
        integer cyc;
        begin
            iter_hist_cnt = 0;
            @(negedge clk);
            start = 1'b1;
            @(negedge clk);
            start = 1'b0;
            cyc = 0;
            while (!done && cyc < 50000) begin
                @(posedge clk);
                #1;
                if (iter_done && iter_hist_cnt < 16) begin
                    iter_l1_hist[iter_hist_cnt] = final_l1_delta;
                    iter_hist_cnt = iter_hist_cnt + 1;
                end
                cyc = cyc + 1;
            end
            if (!done) begin
                $display("FAIL: DUT timed out after %0d cycles", cyc);
                $finish;
            end
            @(negedge clk);
        end
    endtask

    task readout_image;
        integer i, rd_idx;
        begin
            rd_idx = 0;
            for (i = 0; i < NUM_PIX + 2; i = i + 1) begin
                @(negedge clk);
                if (i < NUM_PIX) begin
                    out_rd_en = 1'b1;
                    host_addr = i[11:0];
                end else begin
                    out_rd_en = 1'b0;
                    host_addr = 12'd0;
                end
                @(posedge clk);
                #1;
                if (out_rd_valid) begin
                    dut_q[rd_idx] = out_rd_data;
                    rd_idx = rd_idx + 1;
                end
            end
            @(negedge clk);
            out_rd_en = 1'b0;
            if (rd_idx != NUM_PIX) begin
                $display("FAIL: readout received %0d pixels, expected %0d", rd_idx, NUM_PIX);
                err_cnt = err_cnt + 1;
            end
        end
    endtask

    // Build ground-truth 64x64 test scene with interior + border features
    task build_scene;
        integer y, x;
        real dy, dx, r2, val;
        begin
            for (y = 0; y < IMG_H; y = y + 1) begin
                for (x = 0; x < IMG_W; x = x + 1) begin
                    val = 0.15;
                    // Sharp bright rectangle near top-left border (exercises borders!)
                    if ((y >= 1) && (y <= 9) && (x >= 2) && (x <= 12))
                        val = val + 1.40;
                    // Sharp bright bar near bottom-right corner
                    if ((y >= 54) && (y <= 62) && (x >= 50) && (x <= 61))
                        val = val + 1.25;
                    // Bright circular disk in upper-right quadrant
                    dy = $itor(y - 20);
                    dx = $itor(x - 44);
                    r2 = dy * dy + dx * dx;
                    if (r2 <= 25.0)
                        val = val + 1.60;
                    // Ring / annulus in lower-left quadrant
                    dy = $itor(y - 44);
                    dx = $itor(x - 20);
                    r2 = dy * dy + dx * dx;
                    if ((r2 >= 36.0) && (r2 <= 81.0))
                        val = val + 1.10;
                    // Two closely-spaced point-like Gaussian stars near center
                    dy = $itor(y - 30);
                    dx = $itor(x - 28);
                    val = val + 2.20 * $exp(-(dy*dy + dx*dx) / 4.0);
                    dy = $itor(y - 33);
                    dx = $itor(x - 36);
                    val = val + 1.90 * $exp(-(dy*dy + dx*dx) / 3.5);
                    gt_img[y * IMG_W + x] = val;
                end
            end
        end
    endtask

    // Normalize psf_real -> psf_q with exact sum = 4096 (1.0 in Q4.12)
    task normalize_psf_q412;
        integer t, sum_q, best_t, max_w, w_int, diff_q;
        real sum_r;
        begin
            sum_r = 0.0;
            for (t = 0; t < PSF_TAPS; t = t + 1)
                sum_r = sum_r + psf_real[t];
            sum_q = 0;
            best_t = 0;
            max_w = -1;
            for (t = 0; t < PSF_TAPS; t = t + 1) begin
                psf_real[t] = psf_real[t] / sum_r;
                psf_q[t] = real_to_q412(psf_real[t]);
                w_int = psf_q[t];
                sum_q = sum_q + w_int;
                if (w_int > max_w) begin
                    max_w = w_int;
                    best_t = t;
                end
            end
            diff_q = 4096 - sum_q;
            w_int = psf_q[best_t] + diff_q;
            psf_q[best_t] = w_int[15:0];
            for (t = 0; t < PSF_TAPS; t = t + 1)
                psf_real[t] = q412_to_real(psf_q[t]);
        end
    endtask

    // Test variables
    integer r, c, i;
    real    dr, dc, max_err, sum_sq_err, rms_err, e;
    real    mse_blur, mse_deconv, d_b, d_o;

    initial begin
        err_cnt    = 0;
        rst_n      = 1'b0;
        img_wr_en  = 1'b0;
        psf_wr_en  = 1'b0;
        cfg_wr_en  = 1'b0;
        out_rd_en  = 1'b0;
        host_addr  = 12'd0;
        host_wdata = 16'd0;
        start      = 1'b0;

        repeat (5) @(negedge clk);
        rst_n = 1'b1;
        repeat (2) @(negedge clk);

        // =====================================================================
        // TEST 1: Gaussian 9x9 PSF blur + 6 RL iterations (64x64 full default)
        // =====================================================================
        build_scene();
        for (r = 0; r < PSF_SZ; r = r + 1) begin
            dr = $itor(r - HALF);
            for (c = 0; c < PSF_SZ; c = c + 1) begin
                dc = $itor(c - HALF);
                psf_real[r * PSF_SZ + c] = $exp(-(dr*dr + dc*dc) / (2.0 * 1.6 * 1.6));
            end
        end
        normalize_psf_q412();

        // Generate blurred observed image I = H * gt
        golden_conv2d(0, 2);
        for (i = 0; i < NUM_PIX; i = i + 1)
            obs_q[i] = real_to_q412(obs_real[i]);

        load_psf();
        load_image();

        write_cfg(8'd6, 16'd4, 32'd0);
        run_dut();
        readout_image();

        run_golden_rl(6, 4.0 / 4096.0);

        max_err    = 0.0;
        sum_sq_err = 0.0;
        mse_blur   = 0.0;
        mse_deconv = 0.0;
        for (i = 0; i < NUM_PIX; i = i + 1) begin
            e = q412_to_real(dut_q[i]) - g_est[i];
            if (e < 0.0) e = -e;
            if (e > max_err) max_err = e;
            sum_sq_err = sum_sq_err + e * e;

            d_b = q412_to_real(obs_q[i]) - gt_img[i];
            d_o = q412_to_real(dut_q[i]) - gt_img[i];
            mse_blur   = mse_blur   + d_b * d_b;
            mse_deconv = mse_deconv + d_o * d_o;
        end
        rms_err    = $sqrt(sum_sq_err / $itor(NUM_PIX));
        mse_blur   = mse_blur   / $itor(NUM_PIX);
        mse_deconv = mse_deconv / $itor(NUM_PIX);

        $display("TEST 1 (Gaussian 9x9, 6 iters): iters=%0d L1=[%0d, %0d, %0d, %0d, %0d, %0d] max_err=%0.5f rms_err=%0.5f MSE_blur=%0.5f -> MSE_deconv=%0.5f",
                 iters_run,
                 iter_l1_hist[0], iter_l1_hist[1], iter_l1_hist[2],
                 iter_l1_hist[3], iter_l1_hist[4], iter_l1_hist[5],
                 max_err, rms_err, mse_blur, mse_deconv);

        if (iters_run !== 8'd6 || iter_hist_cnt !== 6) begin
            $display("FAIL TEST 1: expected iters_run=6, got %0d (hist=%0d)", iters_run, iter_hist_cnt);
            err_cnt = err_cnt + 1;
        end
        for (i = 0; i < 5; i = i + 1) begin
            if (!(iter_l1_hist[i] > iter_l1_hist[i+1])) begin
                $display("FAIL TEST 1: L1 delta not monotonically decreasing at iter %0d (%0d -> %0d)",
                         i + 1, iter_l1_hist[i], iter_l1_hist[i+1]);
                err_cnt = err_cnt + 1;
            end
        end
        if (max_err > 0.005 || rms_err > 0.001) begin
            $display("FAIL TEST 1: mismatch vs double-precision golden (max=%0.5f rms=%0.5f)", max_err, rms_err);
            err_cnt = err_cnt + 1;
        end
        if (!(mse_deconv < 0.65 * mse_blur)) begin
            $display("FAIL TEST 1: deconvolution did not significantly improve MSE (%0.5f vs %0.5f)", mse_deconv, mse_blur);
            err_cnt = err_cnt + 1;
        end

        // =====================================================================
        // TEST 2: Asymmetric off-center 9x9 PSF verifying flipped adjoint H^T
        // =====================================================================
        for (r = 0; r < PSF_SZ; r = r + 1) begin
            for (c = 0; c < PSF_SZ; c = c + 1) begin
                // Off-center directional comet/streak exclusively in lower-right quadrant
                if ((r >= 5) && (r <= 8) && (c >= 5) && (c <= 8)) begin
                    dr = $itor(r - 7);
                    dc = $itor(c - 6);
                    psf_real[r * PSF_SZ + c] = $exp(-(dr*dr + dc*dc) / 2.2);
                end else if ((r == 4) && (c == 5)) begin
                    psf_real[r * PSF_SZ + c] = 0.25;
                end else begin
                    psf_real[r * PSF_SZ + c] = 0.0;
                end
            end
        end
        normalize_psf_q412();

        golden_conv2d(0, 2);
        for (i = 0; i < NUM_PIX; i = i + 1)
            obs_q[i] = real_to_q412(obs_real[i]);

        load_psf();
        load_image();
        write_cfg(8'd6, 16'd4, 32'd0);
        run_dut();
        readout_image();

        run_golden_rl(6, 4.0 / 4096.0);

        max_err    = 0.0;
        sum_sq_err = 0.0;
        mse_blur   = 0.0;
        mse_deconv = 0.0;
        for (i = 0; i < NUM_PIX; i = i + 1) begin
            e = q412_to_real(dut_q[i]) - g_est[i];
            if (e < 0.0) e = -e;
            if (e > max_err) max_err = e;
            sum_sq_err = sum_sq_err + e * e;

            d_b = q412_to_real(obs_q[i]) - gt_img[i];
            d_o = q412_to_real(dut_q[i]) - gt_img[i];
            mse_blur   = mse_blur   + d_b * d_b;
            mse_deconv = mse_deconv + d_o * d_o;
        end
        rms_err    = $sqrt(sum_sq_err / $itor(NUM_PIX));
        mse_blur   = mse_blur   / $itor(NUM_PIX);
        mse_deconv = mse_deconv / $itor(NUM_PIX);

        $display("TEST 2 (Asymmetric 9x9, 6 iters): iters=%0d L1=%0d max_err=%0.5f rms_err=%0.5f MSE_blur=%0.5f -> MSE_deconv=%0.5f",
                 iters_run, final_l1_delta, max_err, rms_err, mse_blur, mse_deconv);

        if (iters_run !== 8'd6) begin
            $display("FAIL TEST 2: expected iters_run=6, got %0d", iters_run);
            err_cnt = err_cnt + 1;
        end
        if (max_err > 0.010 || rms_err > 0.002) begin
            $display("FAIL TEST 2: mismatch vs golden flipped-adjoint RL (max=%0.5f rms=%0.5f)", max_err, rms_err);
            err_cnt = err_cnt + 1;
        end
        if (!(mse_deconv < 0.45 * mse_blur)) begin
            $display("FAIL TEST 2: asymmetric deconvolution did not recover shift (%0.5f vs %0.5f)", mse_deconv, mse_blur);
            err_cnt = err_cnt + 1;
        end

        // =====================================================================
        // TEST 3: Delta PSF + early convergence (cfg_tol) + edge/zero pixels
        // =====================================================================
        for (i = 0; i < PSF_TAPS; i = i + 1)
            psf_q[i] = 16'd0;
        psf_q[HALF * PSF_SZ + HALF] = 16'd4096; // Exact 1.0 delta at center (4,4)

        // Include zero pixels, mid-range ramp, high near-saturation values
        for (i = 0; i < NUM_PIX; i = i + 1) begin
            if ((i % 17) == 0)
                obs_q[i] = 16'd0;
            else if ((i % 19) == 0)
                obs_q[i] = 16'd64000;
            else
                obs_q[i] = 16'd100 + ((i * 13) & 16'h3FFF);
        end

        load_psf();
        load_image();

        // Sub-test 3a: eps=0, tol=0, max_iters=10 -> exact bit-for-bit identity in 1 iter!
        write_cfg(8'd10, 16'd0, 32'd0);
        run_dut();
        readout_image();

        $display("TEST 3a (Delta PSF, eps=0, tol=0): iters=%0d final_l1=%0d", iters_run, final_l1_delta);
        if (iters_run !== 8'd1 || final_l1_delta !== 32'd0) begin
            $display("FAIL TEST 3a: expected early stop at iter 1 with L1=0, got iters=%0d L1=%0d",
                     iters_run, final_l1_delta);
            err_cnt = err_cnt + 1;
        end
        for (i = 0; i < NUM_PIX; i = i + 1) begin
            if (dut_q[i] !== obs_q[i]) begin
                $display("FAIL TEST 3a: pixel %0d mismatch got=%0d exp=%0d", i, dut_q[i], obs_q[i]);
                err_cnt = err_cnt + 1;
            end
        end

        // Sub-test 3b: eps=4, tol=32768, max_iters=10 -> non-zero L1 below tol -> early stop iter 1
        write_cfg(8'd10, 16'd4, 32'd32768);
        run_dut();
        $display("TEST 3b (Delta PSF, eps=4, tol=32768): iters=%0d final_l1=%0d", iters_run, final_l1_delta);
        if (iters_run !== 8'd1 || final_l1_delta == 32'd0 || final_l1_delta > 32'd32768) begin
            $display("FAIL TEST 3b: expected early stop at iter 1 with 0 < L1 <= 32768, got iters=%0d L1=%0d",
                     iters_run, final_l1_delta);
            err_cnt = err_cnt + 1;
        end

        if (err_cnt == 0) begin
            $display("PASS");
        end else begin
            $display("FAIL (%0d errors)", err_cnt);
        end
        $finish;
    end
endmodule
