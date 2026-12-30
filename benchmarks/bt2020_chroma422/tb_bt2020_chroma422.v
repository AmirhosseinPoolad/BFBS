`timescale 1ns/1ps

module tb_bt2020_chroma422;

    reg         clk;
    reg         rst_n;
    reg         cfg_wr_en;
    reg  [4:0]  cfg_addr;
    reg  [15:0] cfg_wdata;
    wire [15:0] stat_rdata;
    reg         cfg_full_range;
    reg         cfg_sdi_range;

    reg         in_valid;
    reg         in_sof;
    reg         in_eol;
    reg  [9:0]  in_r;
    reg  [9:0]  in_g;
    reg  [9:0]  in_b;

    wire        out_valid;
    wire        out_sof;
    wire        out_eol;
    wire        out_is_cr;
    wire [9:0]  out_y;
    wire [9:0]  out_c;

    bt2020_chroma422 dut (
        .clk            (clk),
        .rst_n          (rst_n),
        .cfg_wr_en      (cfg_wr_en),
        .cfg_addr       (cfg_addr),
        .cfg_wdata      (cfg_wdata),
        .stat_rdata     (stat_rdata),
        .cfg_full_range (cfg_full_range),
        .cfg_sdi_range  (cfg_sdi_range),
        .in_valid       (in_valid),
        .in_sof         (in_sof),
        .in_eol         (in_eol),
        .in_r           (in_r),
        .in_g           (in_g),
        .in_b           (in_b),
        .out_valid      (out_valid),
        .out_sof        (out_sof),
        .out_eol        (out_eol),
        .out_is_cr      (out_is_cr),
        .out_y          (out_y),
        .out_c          (out_c)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // -------------------------------------------------------------------------
    // Independent Golden Reference Model (Double-Precision Real + Bit-True Int)
    // -------------------------------------------------------------------------
    localparam MAX_PIX = 1024;

    // Frame/line stimulus buffers
    integer line_r   [0:MAX_PIX-1];
    integer line_g   [0:MAX_PIX-1];
    integer line_b   [0:MAX_PIX-1];

    // Expected bit-true integer outputs
    integer exp_y_int [0:MAX_PIX-1];
    integer exp_c_int [0:MAX_PIX-1];
    integer exp_is_cr [0:MAX_PIX-1];
    integer exp_sof   [0:MAX_PIX-1];
    integer exp_eol   [0:MAX_PIX-1];

    // Expected independent double-precision real outputs
    real    exp_y_real [0:MAX_PIX-1];
    real    exp_c_real [0:MAX_PIX-1];

    // Captured DUT outputs
    integer cap_y     [0:MAX_PIX-1];
    integer cap_c     [0:MAX_PIX-1];
    integer cap_is_cr [0:MAX_PIX-1];
    integer cap_sof   [0:MAX_PIX-1];
    integer cap_eol   [0:MAX_PIX-1];
    integer cap_cnt;

    // Shadow config for bit-true integer model
    integer sh_c00, sh_c01, sh_c02;
    integer sh_c10, sh_c11, sh_c12;
    integer sh_c20, sh_c21, sh_c22;
    integer sh_y_off, sh_cb_off, sh_cr_off;
    integer sh_h0, sh_h1, sh_h2, sh_h3;
    integer sh_rscale;

    // Shadow floating-point parameters for independent real ITU model
    real    fp_kr, fp_kg, fp_kb;
    real    fp_h [0:6];

    // Expected telemetry counters
    integer exp_y_clips;
    integer exp_csc_c_clips;
    integer exp_fir_c_clips;
    integer exp_lines;

    integer err_cnt;
    integer total_checked;
    reg [31:0] prng_state;

    function [31:0] xorshift32;
        input [31:0] x;
        reg [31:0] y;
        begin
            y = x;
            y = y ^ (y << 13);
            y = y ^ (y >> 17);
            y = y ^ (y << 5);
            xorshift32 = y;
        end
    endfunction

    function integer round_real;
        input real v;
        begin
            if (v >= 0.0)
                round_real = $rtoi(v + 0.5);
            else
                round_real = -$rtoi(-v + 0.5);
        end
    endfunction

    function integer rshift_arith;
        input integer val;
        input integer sh;
        integer div;
        begin
            div = 1 << sh;
            if (val >= 0)
                rshift_arith = val / div;
            else
                rshift_arith = -((-val + div - 1) / div);
        end
    endfunction

    function integer clamp_int;
        input integer v;
        input integer lo;
        input integer hi;
        begin
            if (v < lo) clamp_int = lo;
            else if (v > hi) clamp_int = hi;
            else clamp_int = v;
        end
    endfunction

    function real clamp_real;
        input real v;
        input real lo;
        input real hi;
        begin
            if (v < lo) clamp_real = lo;
            else if (v > hi) clamp_real = hi;
            else clamp_real = v;
        end
    endfunction

    // Output capture monitor
    always @(posedge clk) begin
        if (rst_n && out_valid) begin
            if (cap_cnt < MAX_PIX) begin
                cap_y[cap_cnt]     = out_y;
                cap_c[cap_cnt]     = out_c;
                cap_is_cr[cap_cnt] = out_is_cr;
                cap_sof[cap_cnt]   = out_sof;
                cap_eol[cap_cnt]   = out_eol;
            end
            cap_cnt = cap_cnt + 1;
        end
    end

    task init_shadow_defaults;
        begin
            sh_c00 = 4304;  sh_c01 = 11108; sh_c02 = 972;
            sh_c10 = -2340; sh_c11 = -6039; sh_c12 = 8379;
            sh_c20 = 8379;  sh_c21 = -7705; sh_c22 = -674;
            sh_y_off = 64; sh_cb_off = 512; sh_cr_off = 512;
            sh_h0 = -437; sh_h1 = 593; sh_h2 = 4504; sh_h3 = 7064;
            sh_rscale = 14030;

            // Independent ITU-R BT.2020 NCL constants
            fp_kr = 0.2627; fp_kg = 0.6780; fp_kb = 0.0593;

            // Independent Kaiser (beta=2.5, fc=0.22) floating-point filter taps
            fp_h[0] = -437.0 / 16384.0;
            fp_h[1] =  593.0 / 16384.0;
            fp_h[2] = 4504.0 / 16384.0;
            fp_h[3] = 7064.0 / 16384.0;
            fp_h[4] = 4504.0 / 16384.0;
            fp_h[5] =  593.0 / 16384.0;
            fp_h[6] = -437.0 / 16384.0;

            exp_y_clips     = 0;
            exp_csc_c_clips = 0;
            exp_fir_c_clips = 0;
            exp_lines       = 0;
        end
    endtask

    task cfg_write;
        input [4:0]  addr;
        input [15:0] data;
        begin
            @(negedge clk);
            cfg_wr_en = 1'b1;
            cfg_addr  = addr;
            cfg_wdata = data;
            @(posedge clk);
            @(negedge clk);
            cfg_wr_en = 1'b0;
        end
    endtask

    task clear_telemetry;
        begin
            cfg_write(5'd17, 16'h0001);
            exp_y_clips     = 0;
            exp_csc_c_clips = 0;
            exp_fir_c_clips = 0;
            exp_lines       = 0;
        end
    endtask

    task read_and_check_stats;
        input [127:0] tag;
        reg [15:0] v0, v1, v2, v3;
        begin
            @(negedge clk); cfg_addr = 5'd0; #1; v0 = stat_rdata;
            @(negedge clk); cfg_addr = 5'd1; #1; v1 = stat_rdata;
            @(negedge clk); cfg_addr = 5'd2; #1; v2 = stat_rdata;
            @(negedge clk); cfg_addr = 5'd3; #1; v3 = stat_rdata;
            if (v0 !== exp_y_clips[15:0]) begin
                $display("FAIL [%0s] y_clip_cnt got %0d exp %0d", tag, v0, exp_y_clips);
                err_cnt = err_cnt + 1;
            end
            if (v1 !== exp_csc_c_clips[15:0]) begin
                $display("FAIL [%0s] csc_c_clip_cnt got %0d exp %0d", tag, v1, exp_csc_c_clips);
                err_cnt = err_cnt + 1;
            end
            if (v2 !== exp_fir_c_clips[15:0]) begin
                $display("FAIL [%0s] fir_c_clip_cnt got %0d exp %0d", tag, v2, exp_fir_c_clips);
                err_cnt = err_cnt + 1;
            end
            if (v3 !== exp_lines[15:0]) begin
                $display("FAIL [%0s] line_cnt got %0d exp %0d", tag, v3, exp_lines);
                err_cnt = err_cnt + 1;
            end
        end
    endtask

    // Compute both independent floating-point and bit-true integer models for one scanline
    integer tmp_y_i  [0:MAX_PIX-1];
    integer tmp_cb_i [0:MAX_PIX-1];
    integer tmp_cr_i [0:MAX_PIX-1];
    real    tmp_y_r  [0:MAX_PIX-1];
    real    tmp_cb_r [0:MAX_PIX-1];
    real    tmp_cr_r [0:MAX_PIX-1];

    task compute_line_models;
        input integer width;
        input integer start_idx;
        input integer is_first_line;
        input integer full_rng;
        input integer sdi_rng;
        integer i, k, idx;
        integer rn, gn, bn;
        integer y_raw, cb_raw, cr_raw;
        integer y_min, y_max, c_min, c_max;
        integer cb_sum_i, cr_sum_i, cb_f_i, cr_f_i;
        integer cr_hold_i, cr_hold_clip;
        integer cb_clip_i, cr_clip_i;
        real    rr, gr, br, ey, ecb, ecr;
        real    yr, cbr, crr, cb_sum_r, cr_sum_r, cr_hold_r;
        begin
            y_min = sdi_rng ? 4    : 64;
            y_max = sdi_rng ? 1019 : 940;
            c_min = sdi_rng ? 4    : 64;
            c_max = sdi_rng ? 1019 : 960;

            // Step 1: CSC + clamping for each pixel in the scanline
            for (i = 0; i < width; i = i + 1) begin
                // Bit-true integer path
                if (full_rng) begin
                    rn = ((line_r[start_idx + i] * sh_rscale) + 2048) / 4096;
                    gn = ((line_g[start_idx + i] * sh_rscale) + 2048) / 4096;
                    bn = ((line_b[start_idx + i] * sh_rscale) + 2048) / 4096;
                end else begin
                    rn = (line_r[start_idx + i] - 64) * 4;
                    gn = (line_g[start_idx + i] - 64) * 4;
                    bn = (line_b[start_idx + i] - 64) * 4;
                end

                y_raw  = rshift_arith(rn*sh_c00 + gn*sh_c01 + bn*sh_c02 + sh_y_off*65536  + 32768, 16);
                cb_raw = rshift_arith(rn*sh_c10 + gn*sh_c11 + bn*sh_c12 + sh_cb_off*65536 + 32768, 16);
                cr_raw = rshift_arith(rn*sh_c20 + gn*sh_c21 + bn*sh_c22 + sh_cr_off*65536 + 32768, 16);

                if ((y_raw < y_min) || (y_raw > y_max))
                    exp_y_clips = exp_y_clips + 1;
                if ((cb_raw < c_min) || (cb_raw > c_max) || (cr_raw < c_min) || (cr_raw > c_max))
                    exp_csc_c_clips = exp_csc_c_clips + 1;

                tmp_y_i[i]  = clamp_int(y_raw,  y_min, y_max);
                tmp_cb_i[i] = clamp_int(cb_raw, c_min, c_max);
                tmp_cr_i[i] = clamp_int(cr_raw, c_min, c_max);

                // Independent double-precision ITU-R equations
                if (full_rng) begin
                    rr = line_r[start_idx + i] / 1023.0;
                    gr = line_g[start_idx + i] / 1023.0;
                    br = line_b[start_idx + i] / 1023.0;
                end else begin
                    rr = (line_r[start_idx + i] - 64.0) / 876.0;
                    gr = (line_g[start_idx + i] - 64.0) / 876.0;
                    br = (line_b[start_idx + i] - 64.0) / 876.0;
                end

                ey  = fp_kr * rr + fp_kg * gr + fp_kb * br;
                ecb = (br - ey) / (2.0 * (1.0 - fp_kb));
                ecr = (rr - ey) / (2.0 * (1.0 - fp_kr));

                yr  = clamp_real(876.0 * ey  + 64.0,  y_min, y_max);
                cbr = clamp_real(896.0 * ecb + 512.0, c_min, c_max);
                crr = clamp_real(896.0 * ecr + 512.0, c_min, c_max);

                tmp_y_r[i]  = yr;
                tmp_cb_r[i] = cbr;
                tmp_cr_r[i] = crr;
            end

            // Step 2: 7-tap horizontal edge-replicated FIR + co-sited 4:2:2 mux
            cr_hold_i = 512;
            cr_hold_clip = 0;
            cr_hold_r = 512.0;
            for (i = 0; i < width; i = i + 1) begin
                // Bit-true integer symmetric FIR
                cb_sum_i = 0;
                cr_sum_i = 0;
                cb_sum_r = 0.0;
                cr_sum_r = 0.0;
                for (k = -3; k <= 3; k = k + 1) begin
                    idx = i + k;
                    if (idx < 0) idx = 0;
                    if (idx >= width) idx = width - 1;
                    case (k)
                        -3, 3: begin
                            cb_sum_i = cb_sum_i + tmp_cb_i[idx] * sh_h0;
                            cr_sum_i = cr_sum_i + tmp_cr_i[idx] * sh_h0;
                        end
                        -2, 2: begin
                            cb_sum_i = cb_sum_i + tmp_cb_i[idx] * sh_h1;
                            cr_sum_i = cr_sum_i + tmp_cr_i[idx] * sh_h1;
                        end
                        -1, 1: begin
                            cb_sum_i = cb_sum_i + tmp_cb_i[idx] * sh_h2;
                            cr_sum_i = cr_sum_i + tmp_cr_i[idx] * sh_h2;
                        end
                        default: begin
                            cb_sum_i = cb_sum_i + tmp_cb_i[idx] * sh_h3;
                            cr_sum_i = cr_sum_i + tmp_cr_i[idx] * sh_h3;
                        end
                    endcase
                    cb_sum_r = cb_sum_r + tmp_cb_r[idx] * fp_h[k + 3];
                    cr_sum_r = cr_sum_r + tmp_cr_r[idx] * fp_h[k + 3];
                end

                cb_f_i = rshift_arith(cb_sum_i + 8192, 14);
                cr_f_i = rshift_arith(cr_sum_i + 8192, 14);
                cb_clip_i = (cb_f_i < c_min) || (cb_f_i > c_max);
                cr_clip_i = (cr_f_i < c_min) || (cr_f_i > c_max);
                cb_f_i = clamp_int(cb_f_i, c_min, c_max);
                cr_f_i = clamp_int(cr_f_i, c_min, c_max);

                cb_sum_r = clamp_real(cb_sum_r, c_min, c_max);
                cr_sum_r = clamp_real(cr_sum_r, c_min, c_max);

                exp_y_int[start_idx + i]  = tmp_y_i[i];
                exp_y_real[start_idx + i] = tmp_y_r[i];
                exp_sof[start_idx + i]    = (is_first_line && (i == 0)) ? 1 : 0;
                exp_eol[start_idx + i]    = (i == width - 1) ? 1 : 0;

                if ((i % 2) == 0) begin
                    exp_is_cr[start_idx + i]  = 0;
                    exp_c_int[start_idx + i]  = cb_f_i;
                    exp_c_real[start_idx + i] = cb_sum_r;
                    cr_hold_i                 = cr_f_i;
                    cr_hold_clip              = cr_clip_i;
                    cr_hold_r                 = cr_sum_r;
                    if (cb_clip_i)
                        exp_fir_c_clips = exp_fir_c_clips + 1;
                end else begin
                    exp_is_cr[start_idx + i]  = 1;
                    exp_c_int[start_idx + i]  = cr_hold_i;
                    exp_c_real[start_idx + i] = cr_hold_r;
                    if (cr_hold_clip)
                        exp_fir_c_clips = exp_fir_c_clips + 1;
                end
            end
            exp_lines = exp_lines + 1;
        end
    endtask

    // Drive a multi-line frame with configurable HBLANK and optional random bubbles
    task run_and_verify_frame;
        input [127:0] tag;
        input integer num_lines;
        input integer width;
        input integer hblank_cycles;
        input integer inject_bubbles;
        input integer check_real_tol;
        integer ln, px, idx, total_pix, b;
        real    dy, dc;
        begin
            total_pix = num_lines * width;
            cap_cnt = 0;

            // Compute golden models for every line
            for (ln = 0; ln < num_lines; ln = ln + 1) begin
                compute_line_models(width, ln * width, (ln == 0), cfg_full_range, cfg_sdi_range);
            end

            // Drive pixels into DUT
            for (ln = 0; ln < num_lines; ln = ln + 1) begin
                for (px = 0; px < width; px = px + 1) begin
                    if (inject_bubbles) begin
                        prng_state = xorshift32(prng_state);
                        if ((prng_state & 32'd3) == 0) begin
                            @(negedge clk);
                            in_valid = 1'b0;
                            in_sof   = 1'b0;
                            in_eol   = 1'b0;
                            @(posedge clk);
                        end
                    end
                    idx = ln * width + px;
                    @(negedge clk);
                    in_valid = 1'b1;
                    in_sof   = (ln == 0) && (px == 0);
                    in_eol   = (px == width - 1);
                    in_r     = line_r[idx][9:0];
                    in_g     = line_g[idx][9:0];
                    in_b     = line_b[idx][9:0];
                    @(posedge clk);
                end
                for (b = 0; b < hblank_cycles; b = b + 1) begin
                    @(negedge clk);
                    in_valid = 1'b0;
                    in_sof   = 1'b0;
                    in_eol   = 1'b0;
                    @(posedge clk);
                end
            end

            // Drain pipeline
            @(negedge clk);
            in_valid = 1'b0;
            in_sof   = 1'b0;
            in_eol   = 1'b0;
            repeat (24) @(posedge clk);

            // Verify count and every single pixel
            if (cap_cnt !== total_pix) begin
                $display("FAIL [%0s] output pixel count got %0d exp %0d", tag, cap_cnt, total_pix);
                err_cnt = err_cnt + 1;
            end else begin
                for (idx = 0; idx < total_pix; idx = idx + 1) begin
                    if (cap_y[idx] !== exp_y_int[idx] ||
                        cap_c[idx] !== exp_c_int[idx] ||
                        cap_is_cr[idx] !== exp_is_cr[idx] ||
                        cap_sof[idx] !== exp_sof[idx] ||
                        cap_eol[idx] !== exp_eol[idx]) begin
                        $display("FAIL [%0s] px=%0d bit-true mismatch: got (Y=%0d C=%0d cr=%0d sof=%0d eol=%0d) exp (Y=%0d C=%0d cr=%0d sof=%0d eol=%0d)",
                                 tag, idx,
                                 cap_y[idx], cap_c[idx], cap_is_cr[idx], cap_sof[idx], cap_eol[idx],
                                 exp_y_int[idx], exp_c_int[idx], exp_is_cr[idx], exp_sof[idx], exp_eol[idx]);
                        err_cnt = err_cnt + 1;
                    end
                    if (check_real_tol) begin
                        dy = cap_y[idx] - exp_y_real[idx];
                        if (dy < 0.0) dy = -dy;
                        dc = cap_c[idx] - exp_c_real[idx];
                        if (dc < 0.0) dc = -dc;
                        if (dy > 1.0 || dc > 1.0) begin
                            $display("FAIL [%0s] px=%0d real-ref error >1 LSB: Y=%0d (ref=%.3f) C=%0d (ref=%.3f)",
                                     tag, idx, cap_y[idx], exp_y_real[idx], cap_c[idx], exp_c_real[idx]);
                            err_cnt = err_cnt + 1;
                        end
                    end
                    total_checked = total_checked + 1;
                end
            end

            read_and_check_stats(tag);
        end
    endtask

    // Fill 8 SMPTE/BT.2020 100% color bars (White, Yellow, Cyan, Green, Magenta, Red, Blue, Black)
    task fill_color_bars;
        input integer bar_w;
        input integer lo;
        input integer hi;
        integer b, x, idx;
        integer r_v, g_v, b_v;
        begin
            for (b = 0; b < 8; b = b + 1) begin
                case (b)
                    0: begin r_v = hi; g_v = hi; b_v = hi; end // White
                    1: begin r_v = hi; g_v = hi; b_v = lo; end // Yellow
                    2: begin r_v = lo; g_v = hi; b_v = hi; end // Cyan
                    3: begin r_v = lo; g_v = hi; b_v = lo; end // Green
                    4: begin r_v = hi; g_v = lo; b_v = hi; end // Magenta
                    5: begin r_v = hi; g_v = lo; b_v = lo; end // Red
                    6: begin r_v = lo; g_v = lo; b_v = hi; end // Blue
                    default: begin r_v = lo; g_v = lo; b_v = lo; end // Black
                endcase
                for (x = 0; x < bar_w; x = x + 1) begin
                    idx = b * bar_w + x;
                    line_r[idx] = r_v;
                    line_g[idx] = g_v;
                    line_b[idx] = b_v;
                end
            end
        end
    endtask

    integer i;
    initial begin
        err_cnt        = 0;
        total_checked  = 0;
        prng_state     = 32'h2020_0422;
        rst_n          = 1'b0;
        cfg_wr_en      = 1'b0;
        cfg_addr       = 5'd0;
        cfg_wdata      = 16'd0;
        cfg_full_range = 1'b0;
        cfg_sdi_range  = 1'b0;
        in_valid       = 1'b0;
        in_sof         = 1'b0;
        in_eol         = 1'b0;
        in_r           = 10'd0;
        in_g           = 10'd0;
        in_b           = 10'd0;
        cap_cnt        = 0;

        init_shadow_defaults();

        repeat (4) @(posedge clk);
        @(negedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);

        // ---------------------------------------------------------------------
        // Test 1: BT.2020 Studio-Range 100% Color Bars (8 bars x 8 px = 64 px)
        //   Exercises exact BT.2020 primaries/secondaries, bar transitions,
        //   and FIR Gibb's overshoot clamping at saturated bar boundaries.
        // ---------------------------------------------------------------------
        cfg_full_range = 1'b0;
        cfg_sdi_range  = 1'b0;
        fill_color_bars(8, 64, 940);
        run_and_verify_frame("BT2020_BARS_STD", 1, 64, 6, 0, 1);
        if (exp_fir_c_clips == 0) begin
            $display("FAIL [BT2020_BARS_STD] expected nonzero FIR chroma overshoot clips on saturated bars");
            err_cnt = err_cnt + 1;
        end

        // ---------------------------------------------------------------------
        // Test 2: BT.2020 Full-Range [0..1023] Color Bars (same 8 bars x 8 px)
        //   Verifies full-to-studio range normalizer + exact <= 1 LSB vs float.
        // ---------------------------------------------------------------------
        clear_telemetry();
        cfg_full_range = 1'b1;
        cfg_sdi_range  = 1'b0;
        fill_color_bars(8, 0, 1023);
        run_and_verify_frame("BT2020_BARS_FULL", 1, 64, 6, 0, 1);

        // ---------------------------------------------------------------------
        // Test 3: Edge-Replication Stress (short lines, 0 HBLANK, 1 HBLANK,
        //   and mid-line valid bubbles) with sharp chroma step at line edges.
        // ---------------------------------------------------------------------
        clear_telemetry();
        cfg_full_range = 1'b0;
        cfg_sdi_range  = 1'b0;
        // 4 lines x 6 pixels = 24 pixels, alternating saturated Blue/Red/Yellow/Cyan
        for (i = 0; i < 24; i = i + 1) begin
            case (i % 4)
                0: begin line_r[i] = 64;  line_g[i] = 64;  line_b[i] = 940; end
                1: begin line_r[i] = 940; line_g[i] = 64;  line_b[i] = 64;  end
                2: begin line_r[i] = 940; line_g[i] = 940; line_b[i] = 64;  end
                3: begin line_r[i] = 64;  line_g[i] = 940; line_b[i] = 940; end
            endcase
        end
        run_and_verify_frame("EDGE_0HBLANK", 4, 6, 0, 0, 1);

        clear_telemetry();
        run_and_verify_frame("EDGE_1HB_BUB", 4, 6, 1, 1, 1);

        // Very short 2-pixel lines (heavy left+right simultaneous edge replication)
        clear_telemetry();
        line_r[0] = 940; line_g[0] = 64;  line_b[0] = 64;
        line_r[1] = 64;  line_g[1] = 64;  line_b[1] = 940;
        line_r[2] = 64;  line_g[2] = 940; line_b[2] = 64;
        line_r[3] = 940; line_g[3] = 64;  line_b[3] = 940;
        run_and_verify_frame("SHORT_2PX", 2, 2, 4, 0, 1);

        // ---------------------------------------------------------------------
        // Test 4: Out-of-Range Clamping & Clip Counter Verification
        //   Studio-range mode fed super-white (1023) & sub-black (0) inputs,
        //   compared against SDI legal range [4..1019] mode!
        // ---------------------------------------------------------------------
        clear_telemetry();
        cfg_full_range = 1'b0;
        cfg_sdi_range  = 1'b0;
        // 16 pixels hitting below-64, above-940, and extreme out-of-gamut chroma
        line_r[0]  = 0;    line_g[0]  = 0;    line_b[0]  = 0;     // Y=0 (lo clip)
        line_r[1]  = 1023; line_g[1]  = 1023; line_b[1]  = 1023;  // Y=1023 (hi clip)
        line_r[2]  = 1023; line_g[2]  = 0;    line_b[2]  = 0;     // Cr hi clip
        line_r[3]  = 0;    line_g[3]  = 0;    line_b[3]  = 1023;  // Cb hi clip
        line_r[4]  = 0;    line_g[4]  = 1023; line_b[4]  = 1023;  // Cr lo clip
        line_r[5]  = 1023; line_g[5]  = 1023; line_b[5]  = 0;     // Cb lo clip
        line_r[6]  = 10;   line_g[6]  = 20;   line_b[6]  = 30;    // Y lo clip
        line_r[7]  = 980;  line_g[7]  = 990;  line_b[7]  = 1000;  // Y hi clip
        for (i = 8; i < 16; i = i + 1) begin
            line_r[i] = 500; line_g[i] = 500; line_b[i] = 500;    // Legal mid-gray
        end
        run_and_verify_frame("CLIP_STUDIO", 1, 16, 4, 0, 1);
        if (exp_y_clips == 0 || exp_csc_c_clips == 0) begin
            $display("FAIL [CLIP_STUDIO] expected nonzero clip counts, got y=%0d csc_c=%0d",
                     exp_y_clips, exp_csc_c_clips);
            err_cnt = err_cnt + 1;
        end

        // Same super-white/sub-black pixels in SDI legal [4..1019] mode
        clear_telemetry();
        cfg_full_range = 1'b0;
        cfg_sdi_range  = 1'b1;
        run_and_verify_frame("CLIP_SDI", 1, 16, 4, 0, 1);

        // ---------------------------------------------------------------------
        // Test 5: Runtime Reconfiguration to ITU-R BT.709 Matrix + Custom FIR
        //   BT.709: KR=0.2126, KG=0.7152, KB=0.0722
        //   Custom 7-tap half-band FIR: [-1, 0, 9, 16, 9, 0, -1] / 32
        //   in Q1.14: [-512, 0, 4608, 8192, 4608, 0, -512] (sum = 16384)
        // ---------------------------------------------------------------------
        cfg_write(5'd0,  16'sd3483);
        cfg_write(5'd1,  16'sd11718);
        cfg_write(5'd2,  16'sd1183);
        cfg_write(5'd3, -16'sd1920);
        cfg_write(5'd4, -16'sd6459);
        cfg_write(5'd5,  16'sd8379);
        cfg_write(5'd6,  16'sd8379);
        cfg_write(5'd7, -16'sd7611);
        cfg_write(5'd8, -16'sd768);
        cfg_write(5'd12, -16'sd512);
        cfg_write(5'd13,  16'sd0);
        cfg_write(5'd14,  16'sd4608);
        cfg_write(5'd15,  16'sd8192);

        sh_c00 = 3483;  sh_c01 = 11718; sh_c02 = 1183;
        sh_c10 = -1920; sh_c11 = -6459; sh_c12 = 8379;
        sh_c20 = 8379;  sh_c21 = -7611; sh_c22 = -768;
        sh_h0  = -512;  sh_h1  = 0;     sh_h2  = 4608; sh_h3 = 8192;

        fp_kr = 0.2126; fp_kg = 0.7152; fp_kb = 0.0722;
        fp_h[0] = -1.0 / 32.0; fp_h[1] = 0.0;       fp_h[2] = 9.0 / 32.0;
        fp_h[3] = 16.0 / 32.0;
        fp_h[4] =  9.0 / 32.0; fp_h[5] = 0.0;       fp_h[6] = -1.0 / 32.0;

        clear_telemetry();
        cfg_full_range = 1'b1;
        cfg_sdi_range  = 1'b0;
        fill_color_bars(8, 0, 1023);
        run_and_verify_frame("BT709_RECFG", 1, 64, 5, 0, 1);

        // ---------------------------------------------------------------------
        // Test 6: Random Multi-Line Full-Range & Studio-Range Frames with Bubbles
        //   8 lines x 32 pixels = 256 random pixels (BT.709), then reload BT.2020
        //   for 8 lines x 32 pixels = 256 random pixels!
        // ---------------------------------------------------------------------
        clear_telemetry();
        cfg_full_range = 1'b1;
        cfg_sdi_range  = 1'b0;
        for (i = 0; i < 256; i = i + 1) begin
            prng_state = xorshift32(prng_state);
            line_r[i] = prng_state[9:0];
            line_g[i] = prng_state[19:10];
            line_b[i] = prng_state[29:20];
        end
        run_and_verify_frame("RAND_BT709_FULL", 8, 32, 3, 1, 1);

        // Reload BT.2020 & Kaiser 7-tap FIR via reset and test studio-range random frame
        @(negedge clk);
        rst_n = 1'b0;
        repeat (2) @(posedge clk);
        @(negedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);
        init_shadow_defaults();

        cfg_full_range = 1'b0;
        cfg_sdi_range  = 1'b0;
        for (i = 0; i < 256; i = i + 1) begin
            prng_state = xorshift32(prng_state);
            line_r[i] = prng_state[9:0];
            line_g[i] = prng_state[19:10];
            line_b[i] = prng_state[29:20];
        end
        run_and_verify_frame("RAND_BT2020_STD", 8, 32, 2, 1, 1);

        if (err_cnt == 0) begin
            $display("PASS: bt2020_chroma422 verified %0d pixels across BT.2020/BT.709, full/studio/SDI modes, edge replication, bubbles, and clip telemetry",
                     total_checked);
        end else begin
            $display("FAIL: %0d errors across %0d checked pixels", err_cnt, total_checked);
        end
        $finish;
    end

endmodule
