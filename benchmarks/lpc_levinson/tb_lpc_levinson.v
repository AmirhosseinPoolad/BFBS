`timescale 1ns / 1ps

// Self-checking testbench for lpc_levinson with independent double-precision (real)
// golden autocorrelation, Levinson-Durbin recursion, and 12-stage lattice filter reference.
module tb_lpc_levinson;

    localparam ORDER     = 12;
    localparam FRAME_LEN = 256;
    localparam real PI   = 3.14159265358979323846;

    reg                clk;
    reg                rst;
    reg                cfg_we;
    reg  [8:0]         cfg_addr;
    reg  signed [15:0] in_sample;
    reg                in_valid;
    reg                in_frame_start;
    wire               in_ready;

    wire               coeff_valid;
    wire [3:0]         coeff_idx;
    wire signed [15:0] coeff_k;
    wire signed [15:0] coeff_a;
    wire [23:0]        err_energy;
    wire signed [5:0]  err_exp;
    wire               unstable;
    wire               frame_done;
    wire signed [15:0] res_sample;
    wire               res_valid;

    lpc_levinson #(
        .ORDER     (ORDER),
        .FRAME_LEN (FRAME_LEN),
        .ADDR_W    (8),
        .DATA_W    (16),
        .ACC_W     (44)
    ) dut (
        .clk            (clk),
        .rst            (rst),
        .cfg_we         (cfg_we),
        .cfg_addr       (cfg_addr),
        .in_sample      (in_sample),
        .in_valid       (in_valid),
        .in_frame_start (in_frame_start),
        .in_ready       (in_ready),
        .coeff_valid    (coeff_valid),
        .coeff_idx      (coeff_idx),
        .coeff_k        (coeff_k),
        .coeff_a        (coeff_a),
        .err_energy     (err_energy),
        .err_exp        (err_exp),
        .unstable       (unstable),
        .frame_done     (frame_done),
        .res_sample     (res_sample),
        .res_valid      (res_valid)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Frame stimulus & captured hardware outputs
    reg signed [15:0] frame_pcm [0:FRAME_LEN-1];
    real              win_ref   [0:FRAME_LEN-1];

    real hw_k [1:ORDER];
    real hw_a [1:ORDER];
    integer hw_res [0:FRAME_LEN-1];
    real hw_err_energy;
    reg  hw_unstable;
    integer coeff_cnt;
    integer res_cnt;

    // Independent double-precision golden model outputs
    real ref_k [1:ORDER];
    real ref_a [1:ORDER];
    real ref_E [0:ORDER];
    real ref_res [0:FRAME_LEN-1];
    real ref_in_energy;
    real ref_res_energy;

    integer err_count;
    integer seed;

    // Helper: write config register or window RAM entry
    task write_cfg;
        input [8:0]  addr;
        input [15:0] data;
        begin
            @(negedge clk);
            cfg_we    = 1'b1;
            cfg_addr  = addr;
            in_sample = data;
            @(posedge clk);
            @(negedge clk);
            cfg_we    = 1'b0;
            in_sample = 16'sd0;
        end
    endtask

    // Helper: set reference Hamming window
    task init_hamming_ref;
        integer n;
        begin
            for (n = 0; n < FRAME_LEN; n = n + 1)
                win_ref[n] = 0.54 - 0.46 * $cos(2.0 * PI * n / (FRAME_LEN - 1));
        end
    endtask

    // Helper: load Hann window into DUT and reference
    task load_hann_window;
        integer n;
        real wv;
        integer wi;
        begin
            for (n = 0; n < FRAME_LEN; n = n + 1) begin
                wv = 0.5 - 0.5 * $cos(2.0 * PI * n / (FRAME_LEN - 1));
                win_ref[n] = wv;
                wi = $rtoi(wv * 32767.0 + 0.5);
                if (wi > 32767) wi = 32767;
                if (wi < 0)     wi = 0;
                write_cfg({1'b0, n[7:0]}, wi[15:0]);
            end
        end
    endtask

    // Independent double-precision (real) reference:
    //   Pre-emphasis -> Window -> Autocorrelation -> Lag window -> Levinson-Durbin -> Lattice
    task compute_golden;
        input real    alpha;
        input real    noise_flr;
        input integer bw_en;
        integer n, m, j;
        real pre_x [0:FRAME_LEN-1];
        real win_s [0:FRAME_LEN-1];
        real R     [0:ORDER];
        real a_prev[1:ORDER];
        real a_cur [1:ORDER];
        real f_cur [0:ORDER];
        real b_cur [0:ORDER];
        real b_dly [0:ORDER];
        real num, km, lag_w, prev_val, pv;
        begin
            // 1. Pre-emphasis (clamped to 16-bit PCM range)
            prev_val = 0.0;
            ref_in_energy = 0.0;
            for (n = 0; n < FRAME_LEN; n = n + 1) begin
                pv = $itor(frame_pcm[n]) - alpha * prev_val;
                if (pv >  32767.0) pv =  32767.0;
                if (pv < -32768.0) pv = -32768.0;
                pre_x[n] = pv;
                prev_val = $itor(frame_pcm[n]);
                win_s[n] = pv * win_ref[n];
                ref_in_energy = ref_in_energy + pv * pv;
            end

            // 2. Autocorrelation R[0..ORDER]
            for (m = 0; m <= ORDER; m = m + 1) begin
                R[m] = 0.0;
                for (n = m; n < FRAME_LEN; n = n + 1)
                    R[m] = R[m] + win_s[n] * win_s[n - m];
            end

            // Pure silence check
            if (R[0] == 0.0) begin
                for (m = 0; m <= ORDER; m = m + 1) ref_E[m] = 0.0;
                for (m = 1; m <= ORDER; m = m + 1) begin
                    ref_k[m] = 0.0;
                    ref_a[m] = 0.0;
                end
                for (n = 0; n < FRAME_LEN; n = n + 1) ref_res[n] = 0.0;
                ref_res_energy = 0.0;
            end else begin
                // Lag-0 white noise floor + G.729 60 Hz Gaussian lag-window bandwidth expansion
                R[0] = R[0] + noise_flr;
                if (bw_en) begin
                    R[0] = R[0] + R[0] / 4096.0;
                    for (m = 1; m <= ORDER; m = m + 1) begin
                        lag_w = $exp(-0.5 * ((2.0 * PI * 60.0 * m) / 8000.0)
                                          * ((2.0 * PI * 60.0 * m) / 8000.0));
                        R[m] = R[m] * lag_w;
                    end
                end

                // 3. Levinson-Durbin recursion
                ref_E[0] = R[0];
                for (j = 1; j <= ORDER; j = j + 1) begin
                    a_prev[j] = 0.0;
                    a_cur[j]  = 0.0;
                    ref_k[j]  = 0.0;
                    ref_a[j]  = 0.0;
                end

                for (m = 1; m <= ORDER; m = m + 1) begin
                    num = R[m];
                    for (j = 1; j < m; j = j + 1)
                        num = num - a_prev[j] * R[m - j];
                    km = num / ref_E[m - 1];
                    ref_k[m] = km;
                    for (j = 1; j < m; j = j + 1)
                        a_cur[j] = a_prev[j] - km * a_prev[m - j];
                    a_cur[m] = km;
                    ref_E[m] = ref_E[m - 1] * (1.0 - km * km);
                    for (j = 1; j <= m; j = j + 1)
                        a_prev[j] = a_cur[j];
                end
                for (j = 1; j <= ORDER; j = j + 1)
                    ref_a[j] = a_cur[j];

                // 4. 12-stage Lattice Analysis (Inverse) Filter
                for (m = 0; m <= ORDER; m = m + 1)
                    b_dly[m] = 0.0;
                ref_res_energy = 0.0;
                for (n = 0; n < FRAME_LEN; n = n + 1) begin
                    f_cur[0] = pre_x[n];
                    b_cur[0] = pre_x[n];
                    for (m = 1; m <= ORDER; m = m + 1) begin
                        f_cur[m] = f_cur[m - 1] - ref_k[m] * b_dly[m - 1];
                        b_cur[m] = b_dly[m - 1] - ref_k[m] * f_cur[m - 1];
                    end
                    for (m = 0; m <= ORDER; m = m + 1)
                        b_dly[m] = b_cur[m];
                    if (f_cur[ORDER] >  32767.0) ref_res[n] =  32767.0;
                    else if (f_cur[ORDER] < -32768.0) ref_res[n] = -32768.0;
                    else ref_res[n] = f_cur[ORDER];
                    ref_res_energy = ref_res_energy + ref_res[n] * ref_res[n];
                end
            end
        end
    endtask

    // Helper: run one 256-sample frame through DUT (with optional valid bubbles)
    task run_dut_frame;
        input integer use_bubbles;
        integer n, cyc, exp_val;
        real scale;
        begin
            coeff_cnt = 0;
            res_cnt   = 0;

            // Wait for in_ready
            while (!in_ready) @(posedge clk);

            // Stream 256 samples
            n = 0;
            while (n < FRAME_LEN) begin
                @(negedge clk);
                if (use_bubbles && ((n % 5) == 2)) begin
                    // Insert a 1-cycle valid bubble
                    in_valid       = 1'b0;
                    in_frame_start = 1'b0;
                    @(posedge clk);
                    @(negedge clk);
                end
                in_sample      = frame_pcm[n];
                in_valid       = 1'b1;
                in_frame_start = (n == 0) ? 1'b1 : 1'b0;
                @(posedge clk);
                n = n + 1;
            end

            @(negedge clk);
            in_valid       = 1'b0;
            in_frame_start = 1'b0;
            in_sample      = 16'sd0;

            // Wait for coeff_valid, res_valid, and frame_done
            cyc = 0;
            while (!frame_done && cyc < 5000) begin
                @(posedge clk);
                #1;
                if (coeff_valid) begin
                    if (coeff_idx >= 1 && coeff_idx <= ORDER) begin
                        hw_k[coeff_idx] = $itor(coeff_k) / 32768.0;
                        hw_a[coeff_idx] = $itor(coeff_a) / 4096.0;
                        coeff_cnt = coeff_cnt + 1;
                    end else begin
                        $display("FAIL: invalid coeff_idx=%0d", coeff_idx);
                        err_count = err_count + 1;
                    end
                end
                if (res_valid) begin
                    if (res_cnt < FRAME_LEN)
                        hw_res[res_cnt] = res_sample;
                    res_cnt = res_cnt + 1;
                end
                cyc = cyc + 1;
            end

            if (cyc >= 5000) begin
                $display("FAIL: timeout waiting for frame_done");
                err_count = err_count + 1;
            end

            // Check no X/Z on outputs
            if (^err_energy === 1'bx || ^err_exp === 1'bx || unstable === 1'bx) begin
                $display("FAIL: X detected on status outputs!");
                err_count = err_count + 1;
            end

            // Reconstruct E_12 = err_energy * 2^(err_exp)
            exp_val = err_exp;
            scale   = 1.0;
            if (exp_val >= 0) begin
                for (n = 0; n < exp_val; n = n + 1) scale = scale * 2.0;
            end else begin
                for (n = 0; n < -exp_val; n = n + 1) scale = scale * 0.5;
            end
            hw_err_energy = $itor(err_energy) * scale;
            hw_unstable   = unstable;

            if (coeff_cnt != ORDER) begin
                $display("FAIL: expected %0d coefficients, got %0d", ORDER, coeff_cnt);
                err_count = err_count + 1;
            end
            if (res_cnt != FRAME_LEN) begin
                $display("FAIL: expected %0d residual samples, got %0d", FRAME_LEN, res_cnt);
                err_count = err_count + 1;
            end
        end
    endtask

    // Helper: compare DUT outputs against double-precision golden reference
    task check_against_golden;
        input [255:0] label;
        input real    k_tol;
        input real    a_tol;
        input real    e_rel_tol;
        input real    res_rmse_tol;
        input real    min_pred_gain;
        integer m, n;
        real max_k_err, max_a_err, dk, da, e_rel_err;
        real sse, rmse, hw_res_e, pred_gain;
        begin
            // Verify monotonic error energy decrease in golden recursion
            for (m = 1; m <= ORDER; m = m + 1) begin
                if (ref_E[m] > ref_E[m - 1] * (1.0 + 1e-9)) begin
                    $display("FAIL [%0s]: non-monotonic E[%0d]=%e > E[%0d]=%e",
                             label, m, ref_E[m], m-1, ref_E[m-1]);
                    err_count = err_count + 1;
                end
            end

            if (hw_unstable !== 1'b0) begin
                $display("FAIL [%0s]: unexpected unstable flag asserted", label);
                err_count = err_count + 1;
            end

            max_k_err = 0.0;
            max_a_err = 0.0;
            for (m = 1; m <= ORDER; m = m + 1) begin
                dk = hw_k[m] - ref_k[m];
                if (dk < 0.0) dk = -dk;
                if (dk > max_k_err) max_k_err = dk;

                da = hw_a[m] - ref_a[m];
                if (da < 0.0) da = -da;
                if (da > max_a_err) max_a_err = da;
            end

            if (ref_E[ORDER] > 1.0) begin
                e_rel_err = (hw_err_energy - ref_E[ORDER]) / ref_E[ORDER];
                if (e_rel_err < 0.0) e_rel_err = -e_rel_err;
            end else begin
                e_rel_err = (hw_err_energy - ref_E[ORDER]);
                if (e_rel_err < 0.0) e_rel_err = -e_rel_err;
            end

            sse = 0.0;
            hw_res_e = 0.0;
            for (n = 0; n < FRAME_LEN; n = n + 1) begin
                sse = sse + ($itor(hw_res[n]) - ref_res[n]) * ($itor(hw_res[n]) - ref_res[n]);
                hw_res_e = hw_res_e + $itor(hw_res[n]) * $itor(hw_res[n]);
            end
            rmse = $sqrt(sse / FRAME_LEN);
            pred_gain = (hw_res_e > 1.0) ? (ref_in_energy / hw_res_e) : 1.0;

            $display("[%0s] max|dk|=%.5f max|da|=%.5f E12_rel=%.5f res_RMSE=%.2f pred_gain=%.2fx",
                     label, max_k_err, max_a_err, e_rel_err, rmse, pred_gain);

            if (max_k_err > k_tol) begin
                $display("FAIL [%0s]: max|dk|=%.6f > tol=%.6f", label, max_k_err, k_tol);
                for (m = 1; m <= ORDER; m = m + 1)
                    $display("   k[%2d]: hw=%.6f ref=%.6f", m, hw_k[m], ref_k[m]);
                err_count = err_count + 1;
            end
            if (max_a_err > a_tol) begin
                $display("FAIL [%0s]: max|da|=%.6f > tol=%.6f", label, max_a_err, a_tol);
                for (m = 1; m <= ORDER; m = m + 1)
                    $display("   a[%2d]: hw=%.6f ref=%.6f", m, hw_a[m], ref_a[m]);
                err_count = err_count + 1;
            end
            if (e_rel_err > e_rel_tol) begin
                $display("FAIL [%0s]: E12 rel err=%.6f > tol=%.6f (hw=%e ref=%e)",
                         label, e_rel_err, e_rel_tol, hw_err_energy, ref_E[ORDER]);
                err_count = err_count + 1;
            end
            if (rmse > res_rmse_tol) begin
                $display("FAIL [%0s]: residual RMSE=%.3f > tol=%.3f", label, rmse, res_rmse_tol);
                err_count = err_count + 1;
            end
            if (min_pred_gain > 0.0 && pred_gain < min_pred_gain) begin
                $display("FAIL [%0s]: prediction gain=%.2fx < min=%.2fx",
                         label, pred_gain, min_pred_gain);
                err_count = err_count + 1;
            end
        end
    endtask

    // Helper: synthesize an AR(p) all-pole vocal-tract signal from true poles
    // Uses a deterministic pseudo-random + glottal pulse excitation, discarding 512 warm-up samples.
    task gen_ar_signal;
        input integer order_p;
        input real    a1, a2, a3, a4, a5, a6, a7, a8, a9, a10, a11, a12;
        input real    exc_gain;
        input integer glottal_period;
        real coef [1:12];
        real hist [0:12];
        real y, exc, r_u;
        integer n, j, iv;
        begin
            coef[1]  = a1;  coef[2]  = a2;  coef[3]  = a3;  coef[4]  = a4;
            coef[5]  = a5;  coef[6]  = a6;  coef[7]  = a7;  coef[8]  = a8;
            coef[9]  = a9;  coef[10] = a10; coef[11] = a11; coef[12] = a12;
            for (j = 0; j <= 12; j = j + 1) hist[j] = 0.0;

            for (n = -512; n < FRAME_LEN; n = n + 1) begin
                // Deterministic uniform noise in [-1, 1] via LCG
                seed = (seed * 1103515245 + 12345) & 32'h7fffffff;
                r_u  = ($itor(seed) / 1073741824.0) - 1.0;
                exc  = exc_gain * r_u;
                if (glottal_period > 0 && (((n + 512) % glottal_period) == 0))
                    exc = exc + exc_gain * 3.5;

                y = exc;
                for (j = 1; j <= order_p; j = j + 1)
                    y = y + coef[j] * hist[j];

                for (j = 12; j >= 2; j = j - 1)
                    hist[j] = hist[j - 1];
                hist[1] = y;

                if (n >= 0) begin
                    iv = $rtoi(y);
                    if (iv >  32000) iv =  32000;
                    if (iv < -32000) iv = -32000;
                    frame_pcm[n] = iv[15:0];
                end
            end
        end
    endtask

    // Multiply two polynomials C = A * B (for building exact AR(12) from 6 formant pole pairs)
    real poly_cur [0:12];
    real poly_nxt [0:12];
    integer poly_deg;

    task poly_reset;
        integer i;
        begin
            poly_deg = 0;
            poly_cur[0] = 1.0;
            for (i = 1; i <= 12; i = i + 1) poly_cur[i] = 0.0;
        end
    endtask

    task poly_mul_biquad;
        input real r;
        input real freq_hz;
        input real fs_hz;
        real theta, c1, c2;
        integer i;
        begin
            theta = 2.0 * PI * freq_hz / fs_hz;
            c1 = -2.0 * r * $cos(theta);
            c2 = r * r;
            for (i = 0; i <= 12; i = i + 1) poly_nxt[i] = 0.0;
            for (i = 0; i <= poly_deg; i = i + 1) begin
                poly_nxt[i]     = poly_nxt[i]     + poly_cur[i];
                poly_nxt[i + 1] = poly_nxt[i + 1] + poly_cur[i] * c1;
                poly_nxt[i + 2] = poly_nxt[i + 2] + poly_cur[i] * c2;
            end
            poly_deg = poly_deg + 2;
            for (i = 0; i <= 12; i = i + 1) poly_cur[i] = poly_nxt[i];
        end
    endtask

    integer i;
    real s_val;
    integer s_int;

    initial begin
        err_count      = 0;
        seed           = 32'h13579BDF;
        rst            = 1'b1;
        cfg_we         = 1'b0;
        cfg_addr       = 9'd0;
        in_sample      = 16'sd0;
        in_valid       = 1'b0;
        in_frame_start = 1'b0;

        init_hamming_ref();

        repeat (4) @(posedge clk);
        @(negedge clk);
        rst = 1'b0;
        repeat (2) @(posedge clk);

        // =====================================================================
        // Test 1: Pure Silence (all-zero frame) — zero-energy guard, no X's
        // =====================================================================
        for (i = 0; i < FRAME_LEN; i = i + 1) frame_pcm[i] = 16'sd0;
        compute_golden(30720.0 / 32768.0, 16.0, 1);
        run_dut_frame(0);
        if (hw_err_energy != 0.0 || hw_unstable !== 1'b0) begin
            $display("FAIL [SILENCE]: E12=%e unstable=%b", hw_err_energy, hw_unstable);
            err_count = err_count + 1;
        end
        for (i = 1; i <= ORDER; i = i + 1) begin
            if (hw_k[i] != 0.0 || hw_a[i] != 0.0) begin
                $display("FAIL [SILENCE]: non-zero coeff m=%0d k=%f a=%f", i, hw_k[i], hw_a[i]);
                err_count = err_count + 1;
            end
        end
        for (i = 0; i < FRAME_LEN; i = i + 1) begin
            if (hw_res[i] != 0) begin
                $display("FAIL [SILENCE]: non-zero residual[%0d]=%0d", i, hw_res[i]);
                err_count = err_count + 1;
            end
        end
        $display("[SILENCE] verified clean zero-energy guard (all k=a=E12=res=0, unstable=0)");

        // =====================================================================
        // Test 2: Synthetic AR(4) 2-Formant Signal (pre-emphasis OFF, bw_exp OFF)
        //         Verify exact Levinson-Durbin recovery & whitening gain
        // =====================================================================
        write_cfg(9'h100, 16'd0); // preemph_alpha = 0
        write_cfg(9'h101, 16'd0); // noise_floor   = 0
        write_cfg(9'h102, 16'd0); // bw_exp_en     = 0 (exact unperturbed Yule-Walker)

        // Two complex pole pairs: F1 = 700 Hz (r=0.88), F2 = 1800 Hz (r=0.84) at fs = 8000 Hz
        poly_reset();
        poly_mul_biquad(0.88,  700.0, 8000.0);
        poly_mul_biquad(0.84, 1800.0, 8000.0);
        // Note: A(z) = 1 + poly_cur[1]*z^-1 + ... => prediction a_j = -poly_cur[j]
        gen_ar_signal(4,
            -poly_cur[1], -poly_cur[2], -poly_cur[3], -poly_cur[4],
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
            1800.0, 0);

        compute_golden(0.0, 0.0, 0);
        run_dut_frame(0);
        check_against_golden("AR4_EXACT", 0.002, 0.005, 0.005, 5.0, 5.0);

        // =====================================================================
        // Test 3: Synthetic AR(12) Vowel-Formant Speech (/a/ 6-formant vocal tract)
        //         with real speech pre-emphasis (alpha = 0.9375) + G.729 BW expansion
        // =====================================================================
        write_cfg(9'h100, 16'd30720); // preemph_alpha = 0.9375
        write_cfg(9'h101, 16'd16);    // noise_floor   = 16
        write_cfg(9'h102, 16'd1);     // bw_exp_en     = 1 (G.729 60 Hz lag window)

        // Six vocal-tract pole pairs (fs = 8000 Hz)
        poly_reset();
        poly_mul_biquad(0.86,  730.0, 8000.0);
        poly_mul_biquad(0.84, 1090.0, 8000.0);
        poly_mul_biquad(0.80, 2440.0, 8000.0);
        poly_mul_biquad(0.76, 3100.0, 8000.0);
        poly_mul_biquad(0.72, 3550.0, 8000.0);
        poly_mul_biquad(0.68, 3820.0, 8000.0);

        gen_ar_signal(12,
            -poly_cur[1], -poly_cur[2], -poly_cur[3],  -poly_cur[4],
            -poly_cur[5], -poly_cur[6], -poly_cur[7],  -poly_cur[8],
            -poly_cur[9], -poly_cur[10], -poly_cur[11], -poly_cur[12],
            500.0, 48); // voiced glottal excitation period = 48 samples (~166 Hz pitch)

        compute_golden(30720.0 / 32768.0, 16.0, 1);
        run_dut_frame(0);
        check_against_golden("AR12_VOWEL_G729", 0.010, 0.035, 0.020, 10.0, 10.0);

        // =====================================================================
        // Test 4: High-Amplitude Resonant Sinusoid (near full-scale 16-bit PCM)
        //         Verify stability, zero accumulator overflow, massive prediction gain
        // =====================================================================
        for (i = 0; i < FRAME_LEN; i = i + 1) begin
            s_val = 28000.0 * $sin(2.0 * PI * 1000.0 * i / 8000.0)
                  +  4000.0 * $sin(2.0 * PI * 2350.0 * i / 8000.0);
            s_int = $rtoi(s_val);
            frame_pcm[i] = s_int[15:0];
        end
        compute_golden(30720.0 / 32768.0, 16.0, 1);
        run_dut_frame(0);
        check_against_golden("HIGH_AMP_SINUSOID", 0.025, 0.050, 0.030, 120.0, 15.0);

        // =====================================================================
        // Test 5: High-Amplitude Resonant Damped Impulse Response
        // =====================================================================
        for (i = 0; i < FRAME_LEN; i = i + 1) begin
            if (i < 8)
                s_val = 0.0;
            else
                s_val = 30000.0 * $exp(-0.025 * (i - 8)) * $cos(2.0 * PI * 900.0 * (i - 8) / 8000.0);
            s_int = $rtoi(s_val);
            frame_pcm[i] = s_int[15:0];
        end
        compute_golden(30720.0 / 32768.0, 16.0, 1);
        run_dut_frame(0);
        check_against_golden("RESONANT_IMPULSE", 0.005, 0.010, 0.010, 15.0, 3.5);

        // =====================================================================
        // Test 6: Programmable Hann Window ROM Load + Streaming in_valid Bubbles
        // =====================================================================
        load_hann_window();
        write_cfg(9'h100, 16'd16384); // preemph_alpha = 0.5
        write_cfg(9'h101, 16'd16);    // noise_floor   = 16
        write_cfg(9'h102, 16'd0);     // bw_exp_en     = 0

        poly_reset();
        poly_mul_biquad(0.85,  600.0, 8000.0);
        poly_mul_biquad(0.82, 1650.0, 8000.0);
        gen_ar_signal(4,
            -poly_cur[1], -poly_cur[2], -poly_cur[3], -poly_cur[4],
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
            1600.0, 56);

        compute_golden(0.5, 16.0, 0);
        run_dut_frame(1); // enable streaming in_valid bubbles
        check_against_golden("HANN_BUBBLES", 0.002, 0.005, 0.005, 5.0, 3.0);

        // =====================================================================
        // Test 7: Quiet Low-Amplitude Speech (exercises left-shift normalization
        //         branch with negative err_exp)
        // =====================================================================
        write_cfg(9'h100, 16'd0);  // preemph_alpha = 0
        write_cfg(9'h101, 16'd0);  // noise_floor   = 0
        write_cfg(9'h102, 16'd0);  // bw_exp_en     = 0

        poly_reset();
        poly_mul_biquad(0.84,  800.0, 8000.0);
        poly_mul_biquad(0.80, 1900.0, 8000.0);
        gen_ar_signal(4,
            -poly_cur[1], -poly_cur[2], -poly_cur[3], -poly_cur[4],
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
            30.0, 0);

        compute_golden(0.0, 0.0, 0);
        run_dut_frame(0);
        if (err_exp >= 0) begin
            $display("FAIL [QUIET_LEFT_SHIFT]: expected negative err_exp, got %0d", err_exp);
            err_count = err_count + 1;
        end
        check_against_golden("QUIET_LEFT_SHIFT", 0.015, 0.030, 0.025, 2.0, 4.0);

        if (err_count == 0) begin
            $display("PASS");
        end else begin
            $display("FAIL: %0d errors", err_count);
        end
        $finish;
    end

endmodule
