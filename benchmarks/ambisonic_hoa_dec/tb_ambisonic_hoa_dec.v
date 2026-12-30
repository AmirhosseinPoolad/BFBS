`timescale 1ns/1ps

module tb_ambisonic_hoa_dec;

    localparam N_HOA       = 16;
    localparam N_SPK       = 12;
    localparam DELAY_DEPTH = 256;
    localparam N_PRESETS   = 8;

    localparam real PI          = 3.14159265358979323846;
    localparam real FS          = 48000.0;
    localparam real FC_XOVER    = 700.0;
    localparam real AUDIO_SCALE = 8388608.0;  // 2^23 (Q1.23)
    localparam real Q22_SCALE   = 4194304.0;  // 2^22 (Q2.22)
    localparam real Q18_SCALE   = 262144.0;   // 2^18 (Q0.18)
    localparam real Q17_SCALE   = 131072.0;   // 2^17 (Q1.17)
    localparam real Q16_SCALE   = 65536.0;    // 2^16 (Q2.16)

    // DUT signals
    reg                   clk;
    reg                   rst_n;
    reg  [3:0]            in_ch;
    reg  signed [23:0]    in_sample;
    reg                   in_valid;
    reg                   in_frame_start;
    reg                   cfg_we;
    reg  [2:0]            cfg_sel;
    reg  [8:0]            cfg_addr;
    reg  [23:0]           cfg_data;

    wire [3:0]            out_spk;
    wire signed [23:0]    out_sample;
    wire                  out_valid;
    wire [N_SPK-1:0]      out_clip_mask;

    ambisonic_hoa_dec #(
        .N_HOA       (N_HOA),
        .N_SPK       (N_SPK),
        .DELAY_DEPTH (DELAY_DEPTH),
        .N_PRESETS   (N_PRESETS)
    ) dut (
        .clk           (clk),
        .rst_n         (rst_n),
        .in_ch         (in_ch),
        .in_sample     (in_sample),
        .in_valid      (in_valid),
        .in_frame_start(in_frame_start),
        .cfg_we        (cfg_we),
        .cfg_sel       (cfg_sel),
        .cfg_addr      (cfg_addr),
        .cfg_data      (cfg_data),
        .out_spk       (out_spk),
        .out_sample    (out_sample),
        .out_valid     (out_valid),
        .out_clip_mask (out_clip_mask)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // -------------------------------------------------------------------------
    // Independent Double-Precision (real) Golden Model State
    // -------------------------------------------------------------------------
    real g_lp_b0, g_lp_b1, g_lp_b2;
    real g_hp_b0, g_hp_b1, g_hp_b2;
    real g_a1, g_a2;

    real g_w1_lp [0:N_HOA-1];
    real g_w2_lp [0:N_HOA-1];
    real g_w1_hp [0:N_HOA-1];
    real g_w2_hp [0:N_HOA-1];

    real spk_az [0:N_SPK-1];
    real spk_el [0:N_SPK-1];

    real g_D_lf [0:1][0:N_SPK-1][0:N_HOA-1]; // Preset 0 (dual-band), Preset 1 (flat all-basic)
    real g_D_hf [0:1][0:N_SPK-1][0:N_HOA-1];
    integer g_act_preset;

    real    g_del_buf  [0:N_SPK-1][0:DELAY_DEPTH-1];
    integer g_del_int  [0:N_SPK-1];
    real    g_del_frac [0:N_SPK-1];
    real    g_trim     [0:N_SPK-1];
    integer g_del_wr;
    integer g_frame_cnt;

    real    g_env      [0:N_SPK-1];
    real    g_lim_thresh;
    real    g_lim_atk;
    real    g_lim_rel;
    integer g_lim_en;
    real    g_gain_lut [0:63];

    // Expected frame queue (FIFO of golden outputs for streaming comparison)
    localparam MAX_Q = 512;
    real    exp_out  [0:MAX_Q-1][0:N_SPK-1];
    integer exp_clip [0:MAX_Q-1][0:N_SPK-1];
    integer exp_wr_ptr;
    integer exp_rd_ptr;

    // Captured outputs for energy/delay/localization diagnostics
    real    cap_out  [0:MAX_Q-1][0:N_SPK-1];
    integer cap_clip [0:MAX_Q-1];
    integer cap_frames;

    integer err_count;
    real    max_abs_err;
    integer total_samples_checked;

    real sh_tmp    [0:15];
    real frame_vec [0:N_HOA-1];
    real x_q_tmp   [0:N_HOA-1];

    // -------------------------------------------------------------------------
    // Real Spherical Harmonics Y_l^m(az, el) in ACN / SN3D Convention (Order 3)
    // Writes result into module-level array sh_tmp[0:15]
    // -------------------------------------------------------------------------
    task automatic eval_sh_sn3d(
        input real az,
        input real el
    );
        real ca, sa, ce, se, c2a, s2a, c3a, s3a, s2e;
        begin
            ca  = $cos(az);
            sa  = $sin(az);
            ce  = $cos(el);
            se  = $sin(el);
            c2a = $cos(2.0 * az);
            s2a = $sin(2.0 * az);
            c3a = $cos(3.0 * az);
            s3a = $sin(3.0 * az);
            s2e = $sin(2.0 * el);

            sh_tmp[0]  = 1.0;
            sh_tmp[1]  = ce * sa;
            sh_tmp[2]  = se;
            sh_tmp[3]  = ce * ca;
            sh_tmp[4]  = ($sqrt(3.0) / 2.0) * (ce * ce) * s2a;
            sh_tmp[5]  = ($sqrt(3.0) / 2.0) * s2e * sa;
            sh_tmp[6]  = 0.5 * (3.0 * se * se - 1.0);
            sh_tmp[7]  = ($sqrt(3.0) / 2.0) * s2e * ca;
            sh_tmp[8]  = ($sqrt(3.0) / 2.0) * (ce * ce) * c2a;
            sh_tmp[9]  = $sqrt(5.0 / 8.0) * (ce * ce * ce) * s3a;
            sh_tmp[10] = ($sqrt(15.0) / 2.0) * se * (ce * ce) * s2a;
            sh_tmp[11] = $sqrt(3.0 / 8.0) * ce * (5.0 * se * se - 1.0) * sa;
            sh_tmp[12] = 0.5 * se * (5.0 * se * se - 3.0);
            sh_tmp[13] = $sqrt(3.0 / 8.0) * ce * (5.0 * se * se - 1.0) * ca;
            sh_tmp[14] = ($sqrt(15.0) / 2.0) * se * (ce * ce) * c2a;
            sh_tmp[15] = $sqrt(5.0 / 8.0) * (ce * ce * ce) * c3a;
        end
    endtask

    function real clamp_audio(input real v);
        begin
            if (v > (8388607.0 / AUDIO_SCALE))
                clamp_audio = 8388607.0 / AUDIO_SCALE;
            else if (v < -1.0)
                clamp_audio = -1.0;
            else
                clamp_audio = v;
        end
    endfunction

    function signed [23:0] real_to_q23(input real v);
        real sc;
        integer iv;
        begin
            sc = v * AUDIO_SCALE;
            if (sc >= 8388607.0)
                iv = 8388607;
            else if (sc <= -8388608.0)
                iv = -8388608;
            else if (sc >= 0.0)
                iv = $rtoi(sc + 0.5);
            else
                iv = $rtoi(sc - 0.5);
            real_to_q23 = iv[23:0];
        end
    endfunction

    function signed [17:0] real_to_q16(input real v);
        real sc;
        integer iv;
        begin
            sc = v * Q16_SCALE;
            if (sc >= 131071.0)
                iv = 131071;
            else if (sc <= -131072.0)
                iv = -131072;
            else if (sc >= 0.0)
                iv = $rtoi(sc + 0.5);
            else
                iv = $rtoi(sc - 0.5);
            real_to_q16 = iv[17:0];
        end
    endfunction

    // -------------------------------------------------------------------------
    // Golden Model Initialization & Per-Frame Evaluation
    // -------------------------------------------------------------------------
    task automatic golden_reset_state;
        integer c, s, d;
        begin
            for (c = 0; c < N_HOA; c = c + 1) begin
                g_w1_lp[c] = 0.0;
                g_w2_lp[c] = 0.0;
                g_w1_hp[c] = 0.0;
                g_w2_hp[c] = 0.0;
            end
            for (s = 0; s < N_SPK; s = s + 1) begin
                g_env[s] = 0.0;
                for (d = 0; d < DELAY_DEPTH; d = d + 1)
                    g_del_buf[s][d] = 0.0;
            end
            g_del_wr    = 0;
            g_frame_cnt = 0;
            exp_wr_ptr  = 0;
            exp_rd_ptr  = 0;
            cap_frames  = 0;
        end
    endtask

    task automatic golden_init_math;
        real K, den, rE, g_re, sum_w2;
        real a_l [0:3];
        real Y   [0:15];
        integer orders [0:15];
        integer s, c, l, k;
        real el_ico, e, gv;
        begin
            // 1. Exact continuous-to-discrete bilinear LR2 crossover @ 700 Hz / 48 kHz
            K       = $tan(PI * FC_XOVER / FS);
            den     = (1.0 + K) * (1.0 + K);
            g_lp_b0 = (K * K) / den;
            g_lp_b1 = (2.0 * K * K) / den;
            g_lp_b2 = (K * K) / den;
            g_hp_b0 = -1.0 / den;
            g_hp_b1 =  2.0 / den;
            g_hp_b2 = -1.0 / den;
            g_a1    = 2.0 * (K * K - 1.0) / den;
            g_a2    = ((1.0 - K) * (1.0 - K)) / den;

            // 2. Regular icosahedron 12-speaker 3D dome coordinates
            el_ico = $atan(0.5); // +26.565 deg
            for (k = 0; k < 5; k = k + 1) begin
                spk_az[k]     = (k * 72.0) * PI / 180.0;
                spk_el[k]     = el_ico;
                spk_az[k + 5] = (k * 72.0 + 36.0) * PI / 180.0;
                spk_el[k + 5] = -el_ico;
            end
            spk_az[10] = 0.0; spk_el[10] =  PI / 2.0; // Zenith
            spk_az[11] = 0.0; spk_el[11] = -PI / 2.0; // Nadir

            // 3. Exact 3rd-order max-rE weights from root of P_4(rE) = 0
            rE     = $sqrt((15.0 + 2.0 * $sqrt(30.0)) / 35.0);
            a_l[0] = 1.0;
            a_l[1] = rE;
            a_l[2] = 0.5 * (3.0 * rE * rE - 1.0);
            a_l[3] = 0.5 * (5.0 * rE * rE * rE - 3.0 * rE);

            sum_w2 = 0.0;
            for (l = 0; l < 4; l = l + 1)
                sum_w2 = sum_w2 + (2 * l + 1) * a_l[l] * a_l[l];
            g_re = $sqrt(16.0 / sum_w2);

            orders[0] = 0;
            orders[1] = 1; orders[2] = 1; orders[3] = 1;
            orders[4] = 2; orders[5] = 2; orders[6] = 2; orders[7] = 2; orders[8] = 2;
            orders[9] = 3; orders[10]= 3; orders[11]= 3; orders[12]= 3;
            orders[13]= 3; orders[14]= 3; orders[15]= 3;

            for (s = 0; s < N_SPK; s = s + 1) begin
                eval_sh_sn3d(spk_az[s], spk_el[s]);
                for (c = 0; c < N_HOA; c = c + 1) begin
                    // Preset 0: True Dual-Band (Basic LF + max-rE HF)
                    g_D_lf[0][s][c] = ((2 * orders[c] + 1) / 16.0) * sh_tmp[c];
                    g_D_hf[0][s][c] = ((2 * orders[c] + 1) / 16.0) * a_l[orders[c]] * g_re * sh_tmp[c];
                    // Preset 1: Identical Basic LF & HF (for exact flat LR2 all-pass check)
                    g_D_lf[1][s][c] = g_D_lf[0][s][c];
                    g_D_hf[1][s][c] = g_D_lf[0][s][c];
                end
                g_del_int[s]  = 0;
                g_del_frac[s] = 0.0;
                g_trim[s]     = 1.0;
            end

            // 4. Smooth C1 soft-knee limiter gain reduction curve
            g_lim_thresh = 24'h5A9DF7 / AUDIO_SCALE;
            g_lim_atk    = 65536.0 / Q18_SCALE;
            g_lim_rel    = 1024.0  / Q18_SCALE;
            g_lim_en     = 1;
            g_act_preset = 0;

            for (k = 0; k < 64; k = k + 1) begin
                e  = k / 64.0;
                gv = 1.0 / (1.0 + (e / 0.5) * (e / (e + 0.05)));
                if (gv > 1.0) gv = 1.0;
                g_gain_lut[k] = gv;
            end
        end
    endtask

    task automatic golden_step_frame;
        real x_lf [0:N_HOA-1];
        real x_hf [0:N_HOA-1];
        real y_lp, y_hp, sum_lf, sum_hf, y_dec;
        real s0, s1, y_del, y_trim, ax, env_n, exc, idx_r, frac, g0, g1, g_app, y_lim;
        integer c, s, i0, i1, lidx, lidx1, clipped;
        begin
            // 1. Dual-Band LR2 Crossover (independent floating-point DF-II-T)
            for (c = 0; c < N_HOA; c = c + 1) begin
                y_lp = clamp_audio(g_lp_b0 * x_q_tmp[c] + g_w1_lp[c]);
                g_w1_lp[c] = g_lp_b1 * x_q_tmp[c] - g_a1 * y_lp + g_w2_lp[c];
                g_w2_lp[c] = g_lp_b2 * x_q_tmp[c] - g_a2 * y_lp;
                x_lf[c] = y_lp;

                y_hp = clamp_audio(g_hp_b0 * x_q_tmp[c] + g_w1_hp[c]);
                g_w1_hp[c] = g_hp_b1 * x_q_tmp[c] - g_a1 * y_hp + g_w2_hp[c];
                g_w2_hp[c] = g_hp_b2 * x_q_tmp[c] - g_a2 * y_hp;
                x_hf[c] = y_hp;
            end

            // 2-4. Decode, Delay+Trim, Envelope+Soft-Knee Limiter per speaker
            for (s = 0; s < N_SPK; s = s + 1) begin
                clipped = 0;
                sum_lf = 0.0;
                sum_hf = 0.0;
                for (c = 0; c < N_HOA; c = c + 1) begin
                    sum_lf = sum_lf + g_D_lf[g_act_preset][s][c] * x_lf[c];
                    sum_hf = sum_hf + g_D_hf[g_act_preset][s][c] * x_hf[c];
                end
                y_dec = sum_lf + sum_hf;
                if (y_dec > (8388607.0 / AUDIO_SCALE) || y_dec < -1.0)
                    clipped = 1;
                y_dec = clamp_audio(y_dec);

                // Circular delay line write & fractional read
                g_del_buf[s][g_del_wr] = y_dec;
                if (g_del_int[s] == 0) begin
                    s0 = y_dec;
                end else if (g_del_int[s] <= g_frame_cnt) begin
                    i0 = (g_del_wr - g_del_int[s] + DELAY_DEPTH) % DELAY_DEPTH;
                    s0 = g_del_buf[s][i0];
                end else begin
                    s0 = 0.0;
                end

                if (g_del_int[s] == (DELAY_DEPTH - 1)) begin
                    s1 = s0;
                end else if ((g_del_int[s] + 1) <= g_frame_cnt) begin
                    i1 = (g_del_wr - g_del_int[s] - 1 + DELAY_DEPTH) % DELAY_DEPTH;
                    s1 = g_del_buf[s][i1];
                end else begin
                    s1 = 0.0;
                end

                y_del = clamp_audio(s0 + g_del_frac[s] * (s1 - s0));

                // Distance trim
                y_trim = y_del * g_trim[s];
                if (y_trim > (8388607.0 / AUDIO_SCALE) || y_trim < -1.0)
                    clipped = 1;
                y_trim = clamp_audio(y_trim);

                // Envelope follower
                ax = (y_trim < 0.0) ? -y_trim : y_trim;
                if (ax > (8388607.0 / AUDIO_SCALE)) ax = 8388607.0 / AUDIO_SCALE;
                if (ax > g_env[s])
                    env_n = g_env[s] + g_lim_atk * (ax - g_env[s]);
                else
                    env_n = g_env[s] + g_lim_rel * (ax - g_env[s]);
                if (env_n < 0.0) env_n = 0.0;
                if (env_n > (8388607.0 / AUDIO_SCALE)) env_n = 8388607.0 / AUDIO_SCALE;
                g_env[s] = env_n;

                // Soft-knee gain lookup + linear interp
                if ((env_n > g_lim_thresh) && (g_lim_en != 0)) begin
                    clipped = 1;
                    exc   = env_n - g_lim_thresh;
                    idx_r = exc * 64.0;
                    lidx  = $rtoi($floor(idx_r));
                    if (lidx > 63) lidx = 63;
                    lidx1 = (lidx == 63) ? 63 : (lidx + 1);
                    frac  = idx_r - lidx;
                    g0    = g_gain_lut[lidx];
                    g1    = g_gain_lut[lidx1];
                    g_app = g0 + frac * (g1 - g0);
                end else begin
                    g_app = 1.0;
                end

                y_lim = clamp_audio(y_trim * g_app);
                exp_out[exp_wr_ptr][s]  = y_lim;
                exp_clip[exp_wr_ptr][s] = clipped;
            end

            g_del_wr = (g_del_wr + 1) % DELAY_DEPTH;
            if (g_frame_cnt < (DELAY_DEPTH - 1))
                g_frame_cnt = g_frame_cnt + 1;
            exp_wr_ptr = exp_wr_ptr + 1;
        end
    endtask

    // -------------------------------------------------------------------------
    // Bus Helper Tasks
    // -------------------------------------------------------------------------
    task automatic cfg_write(input [2:0] sel, input [8:0] addr, input [23:0] data);
        begin
            @(negedge clk);
            cfg_we   = 1'b1;
            cfg_sel  = sel;
            cfg_addr = addr;
            cfg_data = data;
            @(posedge clk);
            @(negedge clk);
            cfg_we   = 1'b0;
        end
    endtask

    task automatic load_all_matrices_and_lut;
        integer p, s, c, k;
        integer iv;
        begin
            // Load Presets 0 and 1 decoding matrices
            for (p = 0; p < 2; p = p + 1) begin
                cfg_write(3'd4, 9'd4, {17'd0, p[2:0], 1'b0, g_act_preset[2:0]});
                for (s = 0; s < N_SPK; s = s + 1) begin
                    for (c = 0; c < N_HOA; c = c + 1) begin
                        cfg_write(3'd1, {1'b0, s[3:0], c[3:0]}, {{6{1'b0}}, real_to_q16(g_D_lf[p][s][c])});
                        cfg_write(3'd2, {1'b0, s[3:0], c[3:0]}, {{6{1'b0}}, real_to_q16(g_D_hf[p][s][c])});
                    end
                end
            end
            // Load 64-entry soft-knee gain LUT
            for (k = 0; k < 64; k = k + 1) begin
                iv = $rtoi(g_gain_lut[k] * Q17_SCALE + 0.5);
                if (iv > 131072) iv = 131072;
                cfg_write(3'd5, k[8:0], {6'd0, iv[17:0]});
            end
        end
    endtask

    task automatic set_preset(input integer p);
        begin
            g_act_preset = p;
            cfg_write(3'd4, 9'd4, {17'd0, 3'd0, 1'b0, p[2:0]});
        end
    endtask

    task automatic set_delay(input integer s, input integer d_int, input integer d_frac_q8);
        begin
            g_del_int[s]  = d_int;
            g_del_frac[s] = d_frac_q8 / 256.0;
            cfg_write(3'd3, s[8:0], {8'd0, d_frac_q8[7:0], d_int[7:0]});
        end
    endtask

    task automatic set_trim(input integer s, input real gain);
        reg signed [17:0] q16;
        begin
            q16       = real_to_q16(gain);
            g_trim[s] = $itor(q16) / Q16_SCALE;
            cfg_write(3'd6, s[8:0], {6'd0, q16});
        end
    endtask

    task automatic send_hoa_frame(input integer gap_cycles);
        integer c, g;
        reg signed [23:0] sq;
        begin
            for (c = 0; c < N_HOA; c = c + 1) begin
                sq         = real_to_q23(frame_vec[c]);
                x_q_tmp[c] = $itor(sq) / AUDIO_SCALE;
                @(negedge clk);
                in_valid       = 1'b1;
                in_ch          = c[3:0];
                in_frame_start = (c == 0) ? 1'b1 : 1'b0;
                in_sample      = sq;
                @(posedge clk);
            end
            golden_step_frame();
            if (gap_cycles > 0) begin
                @(negedge clk);
                in_valid       = 1'b0;
                in_frame_start = 1'b0;
                for (g = 0; g < gap_cycles; g = g + 1)
                    @(posedge clk);
            end
        end
    endtask

    task automatic drain_pipeline(input integer cycles);
        integer g;
        begin
            @(negedge clk);
            in_valid       = 1'b0;
            in_frame_start = 1'b0;
            for (g = 0; g < cycles; g = g + 1)
                @(posedge clk);
        end
    endtask

    task automatic do_reset;
        begin
            @(negedge clk);
            rst_n          = 1'b0;
            in_valid       = 1'b0;
            in_frame_start = 1'b0;
            in_ch          = 4'd0;
            in_sample      = 24'sd0;
            cfg_we         = 1'b0;
            cfg_sel        = 3'd0;
            cfg_addr       = 9'd0;
            cfg_data       = 24'd0;
            repeat (4) @(posedge clk);
            @(negedge clk);
            rst_n = 1'b1;
            @(posedge clk);
            golden_reset_state();
        end
    endtask

    // -------------------------------------------------------------------------
    // Continuous Output Monitor & Golden Checker
    // -------------------------------------------------------------------------
    real active_tol;
    integer spk_seen_mask;

    always @(posedge clk) begin
        if (rst_n && out_valid) begin : mon_blk
            real hw_val, gold_val, diff;
            if (exp_rd_ptr >= exp_wr_ptr) begin
                $display("FAIL: unexpected output frame %0d (spk=%0d)", exp_rd_ptr, out_spk);
                err_count = err_count + 1;
            end else begin
                hw_val   = $itor(out_sample) / AUDIO_SCALE;
                gold_val = exp_out[exp_rd_ptr][out_spk];
                diff     = (hw_val > gold_val) ? (hw_val - gold_val) : (gold_val - hw_val);
                if (diff > max_abs_err)
                    max_abs_err = diff;
                total_samples_checked = total_samples_checked + 1;

                cap_out[exp_rd_ptr][out_spk] = hw_val;
                if (out_spk == 4'd0)
                    cap_clip[exp_rd_ptr] = out_clip_mask;

                if (diff > active_tol) begin
                    $display("FAIL: frame=%0d spk=%0d hw=%f gold=%f diff=%e (tol=%e)",
                             exp_rd_ptr, out_spk, hw_val, gold_val, diff, active_tol);
                    err_count = err_count + 1;
                end

                if (out_spk == (N_SPK - 1)) begin
                    exp_rd_ptr = exp_rd_ptr + 1;
                    cap_frames = cap_frames + 1;
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // Main Test Suite
    // -------------------------------------------------------------------------
    integer n, s, c, test_spk, seed, best_spk;
    real spk_energy [0:N_SPK-1];
    real tot_e, best_e, second_e, sig, az_t, el_t, peak_val;
    integer peak_idx, clip_seen;

    initial begin
        err_count             = 0;
        max_abs_err           = 0.0;
        total_samples_checked = 0;
        active_tol            = 5.0e-5; // tight tolerance vs independent double-precision float model

        golden_init_math();
        do_reset();
        load_all_matrices_and_lut();

        // =====================================================================
        // TEST 1: Impulse Response — Flat LR2 Crossover Sum + Exact Delays
        // =====================================================================
        $display("TEST 1: LR2 crossover all-pass flatness & integer/fractional delay offsets...");
        set_preset(1); // D_LF == D_HF == D_basic so H_total(z) = H_LP(z) + H_HP(z) = H_AP(z)
        g_lim_en = 0;
        cfg_write(3'd4, 9'd3, 24'd0); // disable limiter

        for (s = 0; s < N_SPK; s = s + 1) begin
            set_trim(s, 1.0);
            // Integer delays 0, 2, 4, ..., 22 + fractional offsets 0, 0.25, 0.50, 0.75
            set_delay(s, 2 * s, (s % 4) * 64);
        end

        // Send 0.5-amplitude impulse on W (ch 0 -> equal 1/16 weight to all 12 speakers!)
        // Wait: better yet, send 0.5-amplitude plane wave at spk 0 -> gain 1.0 at spk 0,
        // AND for all-pass check use spk 0 (delay 0, frac 0) plus verify delay peaks on all spks!
        // Use omni W = 0.5 so every speaker gets identical amplitude 0.5/16 = 0.03125 -> easy to check all 12 delays!
        for (n = 0; n < 80; n = n + 1) begin
            for (c = 0; c < N_HOA; c = c + 1)
                frame_vec[c] = (n == 0 && c == 0) ? 0.8 : 0.0;
            send_hoa_frame(0); // back-to-back 16-cycle streaming!
        end
        drain_pipeline(48);

        if (cap_frames != 80) begin
            $display("FAIL: TEST 1 expected 80 output frames, got %0d", cap_frames);
            err_count = err_count + 1;
        end

        // Verify Parseval all-pass energy conservation on speaker 0 (delay=0, frac=0):
        // Input W=0.8 -> D_basic[0,0] = 1/16 = 0.0625 -> expected peak/all-pass energy = (0.8 * 0.0625)^2 = 0.0025
        tot_e = 0.0;
        for (n = 0; n < 80; n = n + 1)
            tot_e = tot_e + cap_out[n][0] * cap_out[n][0];
        if ((tot_e < 0.00245) || (tot_e > 0.00255)) begin
            $display("FAIL: TEST 1 LR2 all-pass energy=%f expected ~0.0025", tot_e);
            err_count = err_count + 1;
        end

        // Verify exact delay offsets for every speaker s = 0..11
        for (s = 0; s < N_SPK; s = s + 1) begin
            // Strictly zero before integer delay 2*s
            for (n = 0; n < 2 * s; n = n + 1) begin
                if (cap_out[n][s] != 0.0) begin
                    $display("FAIL: TEST 1 spk=%0d non-zero before delay (%0d < %0d): %f",
                             s, n, 2 * s, cap_out[n][s]);
                    err_count = err_count + 1;
                end
            end
            // Peak magnitude occurs at 2*s (when frac <= 0.5) or 2*s+1 (when frac == 0.75)
            peak_val = 0.0;
            peak_idx = -1;
            for (n = 0; n < 80; n = n + 1) begin
                if (((cap_out[n][s] < 0.0) ? -cap_out[n][s] : cap_out[n][s]) > peak_val) begin
                    peak_val = (cap_out[n][s] < 0.0) ? -cap_out[n][s] : cap_out[n][s];
                    peak_idx = n;
                end
            end
            if ((s % 4) == 3) begin
                if (peak_idx != (2 * s + 1)) begin
                    $display("FAIL: TEST 1 spk=%0d frac=0.75 expected peak at %0d got %0d", s, 2*s+1, peak_idx);
                    err_count = err_count + 1;
                end
            end else begin
                if (peak_idx != (2 * s)) begin
                    $display("FAIL: TEST 1 spk=%0d expected peak at %0d got %0d", s, 2*s, peak_idx);
                    err_count = err_count + 1;
                end
            end
        end

        // =====================================================================
        // TEST 2: 3D Directional Plane-Wave Localization (Basic LF + max-rE HF)
        // =====================================================================
        $display("TEST 2: 3rd-order HOA 3D directional localization (LF 200Hz & HF 3500Hz)...");
        do_reset();
        set_preset(0); // Dual-Band: Basic LF + max-rE HF
        g_lim_en = 1;
        cfg_write(3'd4, 9'd3, 24'd1);
        for (s = 0; s < N_SPK; s = s + 1) begin
            set_delay(s, 0, 0);
            set_trim(s, 1.0);
        end

        // Test 3 distinct 3D directions: spk 0 (front-upper), spk 6 (rear-lower), spk 10 (zenith)
        for (test_spk = 0; test_spk < 3; test_spk = test_spk + 1) begin : dir_loop
            integer target_s;
            real freq_hz;
            if (test_spk == 0) begin target_s = 0;  freq_hz = 200.0;  end // LF band (Basic)
            else if (test_spk == 1) begin target_s = 6;  freq_hz = 3500.0; end // HF band (max-rE)
            else begin target_s = 10; freq_hz = 4000.0; end // Zenith HF (max-rE)

            do_reset();
            set_preset(0);
            g_lim_en = 1;
            cfg_write(3'd4, 9'd3, 24'd1);
            for (s = 0; s < N_SPK; s = s + 1) begin
                set_delay(s, 0, 0);
                set_trim(s, 1.0);
            end

            eval_sh_sn3d(spk_az[target_s], spk_el[target_s]);
            for (n = 0; n < 48; n = n + 1) begin
                sig = 0.35 * $sin(2.0 * PI * freq_hz * n / FS);
                for (c = 0; c < N_HOA; c = c + 1)
                    frame_vec[c] = sig * sh_tmp[c];
                send_hoa_frame(2); // small inter-frame bubbles
            end
            drain_pipeline(48);

            for (s = 0; s < N_SPK; s = s + 1) begin
                spk_energy[s] = 0.0;
                for (n = 16; n < 48; n = n + 1)
                    spk_energy[s] = spk_energy[s] + cap_out[n][s] * cap_out[n][s];
            end

            best_spk = 0;
            best_e   = -1.0;
            second_e = -1.0;
            for (s = 0; s < N_SPK; s = s + 1) begin
                if (spk_energy[s] > best_e) begin
                    second_e = best_e;
                    best_e   = spk_energy[s];
                    best_spk = s;
                end else if (spk_energy[s] > second_e) begin
                    second_e = spk_energy[s];
                end
            end

            if (best_spk != target_s) begin
                $display("FAIL: TEST 2 target_s=%0d got strongest spk=%0d (best_e=%f)",
                         target_s, best_spk, best_e);
                err_count = err_count + 1;
            end
            // Basic LF (order-3 antipodal sidelobe = -0.25 -> 16x = 12 dB);
            // max-rE HF suppresses negative sidelobes -> > 50x (> 17 dB)!
            if (test_spk == 0) begin
                if (best_e < 14.0 * second_e) begin
                    $display("FAIL: TEST 2 weak LF Basic focus target_s=%0d best_e=%f second_e=%f",
                             target_s, best_e, second_e);
                    err_count = err_count + 1;
                end
            end else begin
                if (best_e < 50.0 * second_e) begin
                    $display("FAIL: TEST 2 weak HF max-rE focus target_s=%0d best_e=%f second_e=%f",
                             target_s, best_e, second_e);
                    err_count = err_count + 1;
                end
            end
        end

        // =====================================================================
        // TEST 3: Broadband Moving 3D Stream + Asymmetric Room Delays & Trim
        //         + Circular BRAM Wraparound (270 frames, 100% continuous!)
        // =====================================================================
        $display("TEST 3: Continuous 270-frame broadband moving 3D audio + delay wraparound...");
        do_reset();
        set_preset(0);
        g_lim_en = 1;
        cfg_write(3'd4, 9'd3, 24'd1);

        // Program asymmetric speaker delays including max boundary (255) and fractional taps
        set_delay(0,  0,   0);   set_trim(0,  1.00);
        set_delay(1,  5,  64);   set_trim(1,  0.92);
        set_delay(2, 11, 128);   set_trim(2,  1.08);
        set_delay(3, 19, 192);   set_trim(3,  0.85);
        set_delay(4, 27,  32);   set_trim(4,  1.12);
        set_delay(5, 35, 160);   set_trim(5,  0.78);
        set_delay(6, 48,  96);   set_trim(6,  0.95);
        set_delay(7, 63, 224);   set_trim(7,  1.05);
        set_delay(8, 99, 128);   set_trim(8,  0.88);
        set_delay(9, 140, 64);   set_trim(9,  0.97);
        set_delay(10, 200, 192); set_trim(10, 0.72); // closer zenith dome speaker
        set_delay(11, 255, 128); set_trim(11, 0.80); // max boundary delay clamp test

        seed = 32'h13579BDF;
        for (n = 0; n < 270; n = n + 1) begin
            // Rotating 3D sound source with dual-band multi-tone + PRNG texture
            az_t = 2.0 * PI * n / 120.0;
            el_t = 0.6 * $sin(2.0 * PI * n / 90.0);
            eval_sh_sn3d(az_t, el_t);
            seed = seed * 1103515245 + 12345;
            sig  = 0.20 * $sin(2.0 * PI * 250.0 * n / FS)
                 + 0.20 * $sin(2.0 * PI * 2400.0 * n / FS)
                 + 0.08 * (($itor($signed(seed[30:15])) / 32768.0));
            for (c = 0; c < N_HOA; c = c + 1)
                frame_vec[c] = sig * sh_tmp[c];
            send_hoa_frame(0); // 100% peak continuous throughput!
        end
        drain_pipeline(48);

        if (cap_frames != 270) begin
            $display("FAIL: TEST 3 expected 270 output frames, got %0d", cap_frames);
            err_count = err_count + 1;
        end

        // =====================================================================
        // TEST 4: High-Amplitude Overdrive & Soft-Knee Peak Limiter
        // =====================================================================
        $display("TEST 4: High-amplitude overdrive & smooth soft-knee peak limiting...");
        do_reset();
        set_preset(1); // unity all-pass basic decode for clean known peak amplitude
        g_lim_en = 1;
        cfg_write(3'd4, 9'd3, 24'd1);
        // Set threshold to -6 dBFS (0.50) and fast attack (0.50) so overdrive engages immediately
        g_lim_thresh = 0.50;
        cfg_write(3'd4, 9'd0, 24'h400000);
        g_lim_atk = 0.50;
        cfg_write(3'd4, 9'd1, {6'd0, 18'd131072});
        g_lim_rel = 0.0625;
        cfg_write(3'd4, 9'd2, {6'd0, 18'd16384});

        for (s = 0; s < N_SPK; s = s + 1) begin
            set_delay(s, 0, 0);
            set_trim(s, (s == 0) ? 1.25 : 1.0); // overdrive spk 0 past 1.0 before limiter
        end

        eval_sh_sn3d(spk_az[0], spk_el[0]);
        // 30 frames loud 1 kHz burst (0.85 amplitude -> * 1.25 trim -> > 1.0!) + 30 frames quiet release
        for (n = 0; n < 60; n = n + 1) begin
            if (n < 30)
                sig = 0.85 * $sin(2.0 * PI * 1000.0 * n / FS + 0.4);
            else
                sig = 0.10 * $sin(2.0 * PI * 1000.0 * n / FS + 0.4);
            for (c = 0; c < N_HOA; c = c + 1)
                frame_vec[c] = sig * sh_tmp[c];
            send_hoa_frame(0);
        end
        drain_pipeline(48);

        if (cap_frames != 60) begin
            $display("FAIL: TEST 4 expected 60 output frames, got %0d", cap_frames);
            err_count = err_count + 1;
        end

        // Verify clip/limit telemetry fired on spk 0 during burst and NO wraparound occurred
        clip_seen = 0;
        for (n = 0; n < 30; n = n + 1) begin
            if (cap_clip[n] & 12'h001)
                clip_seen = clip_seen + 1;
            // Verify sign matches golden (no wraparound) and bounded
            if ((exp_out[n][0] > 0.1 && cap_out[n][0] < 0.0) ||
                (exp_out[n][0] < -0.1 && cap_out[n][0] > 0.0)) begin
                $display("FAIL: TEST 4 sign wraparound at frame=%0d hw=%f gold=%f",
                         n, cap_out[n][0], exp_out[n][0]);
                err_count = err_count + 1;
            end
        end
        if (clip_seen < 15) begin
            $display("FAIL: TEST 4 expected limiter/clip activity on spk 0, saw only %0d frames", clip_seen);
            err_count = err_count + 1;
        end
        // Verify limiter actually reduced peak below 0.90 during sustained overdrive
        peak_val = 0.0;
        for (n = 8; n < 30; n = n + 1) begin
            if (((cap_out[n][0] < 0.0) ? -cap_out[n][0] : cap_out[n][0]) > peak_val)
                peak_val = (cap_out[n][0] < 0.0) ? -cap_out[n][0] : cap_out[n][0];
        end
        if (peak_val > 0.88) begin
            $display("FAIL: TEST 4 soft-knee limiter did not compress overdrive peak (peak=%f)", peak_val);
            err_count = err_count + 1;
        end
        // Verify limiter releases back below threshold by end of quiet tail
        if (cap_clip[59] & 12'h001) begin
            $display("FAIL: TEST 4 limiter clip flag failed to release during quiet tail (mask=%03h)", cap_clip[59]);
            err_count = err_count + 1;
        end

        if (err_count == 0) begin
            $display("Checked %0d speaker samples; max abs error vs real golden = %e",
                     total_samples_checked, max_abs_err);
            $display("PASS");
        end else begin
            $display("FAIL: %0d errors (max abs error = %e)", err_count, max_abs_err);
        end
        $finish;
    end

endmodule
