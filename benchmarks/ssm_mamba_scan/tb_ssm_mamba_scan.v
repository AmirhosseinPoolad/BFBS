// =============================================================================
// tb_ssm_mamba_scan.v
// Self-checking testbench for ssm_mamba_scan parameterized at SEQ_LEN=16,
// D_MODEL=4, N_STATE=4 (exercising 4-stage Kogge-Stone prefix scan, 2-pass
// channel scheduling gen_y_lo/hi & gen_hc_lo/hi, and all 5 subsystems).
//
// Independent double-precision (real) SEQUENTIAL Mamba recurrence golden model
// (no prefix-scan tree, exact floating-point exp & SiLU) verifying:
//   1. Multi-Chunk Streaming Equivalence (2 x 16 = 32 continuous tokens across
//      conv-history and hidden-state checkpoint boundary).
//   2. Impulse & Exponential Decay-Rate Physics Test (exact exp(-t * dt * A)).
//   3. reset_state Isolation Test (bit-exact match after dirty state).
// =============================================================================

`timescale 1ns/1ps

module tb_ssm_mamba_scan;

    localparam SEQ_LEN = 16;
    localparam LOG_L   = 4;
    localparam D_MODEL = 4;
    localparam LOG_D   = 2;
    localparam N_STATE = 4;
    localparam LOG_N   = 2;
    localparam DATA_W  = 16;
    localparam FRAC_W  = 12;
    localparam ADDR_W  = LOG_L + LOG_D;

    localparam real SCALE = 4096.0;

    reg                     clk;
    reg                     rst_n;
    reg                     start;
    reg                     reset_state;
    wire                    busy;
    wire                    done;

    reg                     wr_en;
    reg  [2:0]              wr_sel;
    reg  [ADDR_W-1:0]       wr_addr;
    reg  signed [DATA_W-1:0] wr_data;

    reg                     rd_sel;
    reg  [ADDR_W-1:0]       rd_addr;
    wire signed [DATA_W-1:0] rd_data;

    ssm_mamba_scan #(
        .SEQ_LEN(SEQ_LEN),
        .LOG_L  (LOG_L),
        .D_MODEL(D_MODEL),
        .LOG_D  (LOG_D),
        .N_STATE(N_STATE),
        .LOG_N  (LOG_N),
        .DATA_W (DATA_W),
        .FRAC_W (FRAC_W)
    ) dut (
        .clk        (clk),
        .rst_n      (rst_n),
        .start      (start),
        .reset_state(reset_state),
        .busy       (busy),
        .done       (done),
        .wr_en      (wr_en),
        .wr_sel     (wr_sel),
        .wr_addr    (wr_addr),
        .wr_data    (wr_data),
        .rd_sel     (rd_sel),
        .rd_addr    (rd_addr),
        .rd_data    (rd_data)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // -------------------------------------------------------------------------
    // Independent pure-Verilog double-precision math helpers
    // -------------------------------------------------------------------------
    function real real_exp;
        input real x;
        real y, term, sum, r;
        integer k, halvings;
        begin
            // Range reduction: exp(x) = (exp(x / 2^halvings))^(2^halvings)
            y = x;
            halvings = 0;
            while (y > 0.5 || y < -0.5) begin
                y = y * 0.5;
                halvings = halvings + 1;
            end
            sum  = 1.0;
            term = 1.0;
            for (k = 1; k <= 20; k = k + 1) begin
                term = term * y / k;
                sum  = sum + term;
            end
            r = sum;
            for (k = 0; k < halvings; k = k + 1) begin
                r = r * r;
            end
            real_exp = r;
        end
    endfunction

    function real real_silu;
        input real x;
        begin
            real_silu = x / (1.0 + real_exp(-x));
        end
    endfunction

    function real real_abs;
        input real x;
        begin
            real_abs = (x < 0.0) ? -x : x;
        end
    endfunction

    function signed [DATA_W-1:0] real_to_q412;
        input real x;
        integer iv;
        begin
            if (x >= 0.0)
                iv = $rtoi(x * SCALE + 0.5);
            else
                iv = $rtoi(x * SCALE - 0.5);
            if (iv > 32767)       iv = 32767;
            else if (iv < -32768) iv = -32768;
            real_to_q412 = iv[DATA_W-1:0];
        end
    endfunction

    function real q412_to_real;
        input signed [DATA_W-1:0] v;
        begin
            q412_to_real = $itor(v) / SCALE;
        end
    endfunction

    // Deterministic LCG PRNG returning real in [-1.0, +1.0)
    integer rng_state;
    function real rng_unit;
        input integer dummy;
        integer v;
        begin
            rng_state = (rng_state * 1103515245 + 12345) & 32'h7fffffff;
            v = (rng_state >> 15) & 32'hffff;
            rng_unit = ($itor(v) / 32768.0) - 1.0;
        end
    endfunction

    // -------------------------------------------------------------------------
    // Host BFM tasks
    // -------------------------------------------------------------------------
    task host_write;
        input [2:0]              sel;
        input [ADDR_W-1:0]       addr;
        input signed [DATA_W-1:0] data;
        begin
            @(negedge clk);
            wr_en   = 1'b1;
            wr_sel  = sel;
            wr_addr = addr;
            wr_data = data;
            @(posedge clk);
            #1;
            wr_en   = 1'b0;
        end
    endtask

    task host_read;
        input                    sel;
        input [ADDR_W-1:0]       addr;
        output signed [DATA_W-1:0] data;
        begin
            @(negedge clk);
            rd_sel  = sel;
            rd_addr = addr;
            @(posedge clk);
            #1;
            data = rd_data;
        end
    endtask

    task run_chunk;
        input use_reset;
        integer wait_cyc;
        begin
            @(negedge clk);
            start       = 1'b1;
            reset_state = use_reset;
            @(posedge clk);
            #1;
            start       = 1'b0;
            reset_state = 1'b0;
            wait_cyc    = 0;
            while (!done) begin
                @(posedge clk);
                #1;
                wait_cyc = wait_cyc + 1;
                if (wait_cyc > 2000) begin
                    $display("FAIL: timeout waiting for done");
                    $finish;
                end
            end
        end
    endtask

    // -------------------------------------------------------------------------
    // Testbench arrays (64-token 2-chunk sequence)
    // -------------------------------------------------------------------------
    localparam TOT_T = 2 * SEQ_LEN;

    reg signed [DATA_W-1:0] tb_x  [0:TOT_T-1][0:D_MODEL-1];
    reg signed [DATA_W-1:0] tb_z  [0:TOT_T-1][0:D_MODEL-1];
    reg signed [DATA_W-1:0] tb_dt [0:TOT_T-1][0:D_MODEL-1];
    reg signed [DATA_W-1:0] tb_b  [0:TOT_T-1][0:N_STATE-1];
    reg signed [DATA_W-1:0] tb_c  [0:TOT_T-1][0:N_STATE-1];

    reg signed [DATA_W-1:0] tb_cw [0:D_MODEL-1][0:3];
    reg signed [DATA_W-1:0] tb_an [0:D_MODEL-1][0:N_STATE-1];
    reg signed [DATA_W-1:0] tb_ds [0:D_MODEL-1];

    // Golden double-precision sequential model outputs & states
    real gold_y [0:TOT_T-1][0:D_MODEL-1];
    real gold_h_c0 [0:D_MODEL-1][0:N_STATE-1];
    real gold_h_c1 [0:D_MODEL-1][0:N_STATE-1];

    // Saved chunk-0 hardware results for Test 3 (reset_state isolation)
    reg signed [DATA_W-1:0] saved_c0_y [0:SEQ_LEN-1][0:D_MODEL-1];
    reg signed [DATA_W-1:0] saved_c0_h [0:D_MODEL-1][0:N_STATE-1];

    // Load a chunk (base_t = 0 or 32) into DUT BRAMs
    task load_chunk_inputs;
        input integer base_t;
        integer t, d, n;
        begin
            for (t = 0; t < SEQ_LEN; t = t + 1) begin
                for (d = 0; d < D_MODEL; d = d + 1) begin
                    host_write(3'd0, (t << LOG_D) | d, tb_x[base_t + t][d]);
                    host_write(3'd1, (t << LOG_D) | d, tb_z[base_t + t][d]);
                    host_write(3'd2, (t << LOG_D) | d, tb_dt[base_t + t][d]);
                end
                for (n = 0; n < N_STATE; n = n + 1) begin
                    host_write(3'd3, (t << LOG_N) | n, tb_b[base_t + t][n]);
                    host_write(3'd4, (t << LOG_N) | n, tb_c[base_t + t][n]);
                end
            end
        end
    endtask

    task load_model_params;
        integer d, k, n;
        begin
            for (d = 0; d < D_MODEL; d = d + 1) begin
                for (k = 0; k < 4; k = k + 1)
                    host_write(3'd5, (d << 2) | k, tb_cw[d][k]);
                for (n = 0; n < N_STATE; n = n + 1)
                    host_write(3'd6, (d << LOG_N) | n, tb_an[d][n]);
                host_write(3'd7, d[ADDR_W-1:0], tb_ds[d]);
            end
        end
    endtask

    // -------------------------------------------------------------------------
    // Independent Sequential Double-Precision Mamba Golden Recurrence
    // -------------------------------------------------------------------------
    task compute_golden_seq;
        input integer n_tokens;
        integer t, d, n, k;
        real x_hist [0:D_MODEL-1][0:3];
        real h_seq  [0:D_MODEL-1][0:N_STATE-1];
        real c_acc, u_val, dt_val, a_val, b_val, c_val, z_val, ds_val;
        real a_bar, y_ssm, y_val;
        begin
            for (d = 0; d < D_MODEL; d = d + 1) begin
                for (k = 0; k < 4; k = k + 1)
                    x_hist[d][k] = 0.0;
                for (n = 0; n < N_STATE; n = n + 1)
                    h_seq[d][n] = 0.0;
            end

            for (t = 0; t < n_tokens; t = t + 1) begin
                for (d = 0; d < D_MODEL; d = d + 1) begin
                    // Causal depthwise 1D conv (d_conv = 4)
                    x_hist[d][3] = x_hist[d][2];
                    x_hist[d][2] = x_hist[d][1];
                    x_hist[d][1] = x_hist[d][0];
                    x_hist[d][0] = q412_to_real(tb_x[t][d]);

                    c_acc = 0.0;
                    for (k = 0; k < 4; k = k + 1)
                        c_acc = c_acc + x_hist[d][k] * q412_to_real(tb_cw[d][k]);

                    u_val  = real_silu(c_acc);
                    dt_val = q412_to_real(tb_dt[t][d]);
                    if (dt_val < 0.0) dt_val = 0.0;

                    y_ssm = 0.0;
                    for (n = 0; n < N_STATE; n = n + 1) begin
                        a_val = q412_to_real(tb_an[d][n]);
                        if (a_val < 0.0) a_val = 0.0;
                        b_val = q412_to_real(tb_b[t][n]);
                        c_val = q412_to_real(tb_c[t][n]);

                        a_bar = real_exp(-dt_val * a_val);
                        h_seq[d][n] = a_bar * h_seq[d][n] + (dt_val * b_val) * u_val;
                        y_ssm = y_ssm + c_val * h_seq[d][n];
                    end

                    ds_val = q412_to_real(tb_ds[d]);
                    z_val  = q412_to_real(tb_z[t][d]);
                    y_val  = (y_ssm + ds_val * u_val) * real_silu(z_val);
                    gold_y[t][d] = y_val;

                    if (t == SEQ_LEN - 1) begin
                        for (n = 0; n < N_STATE; n = n + 1)
                            gold_h_c0[d][n] = h_seq[d][n];
                    end
                    if (t == TOT_T - 1) begin
                        for (n = 0; n < N_STATE; n = n + 1)
                            gold_h_c1[d][n] = h_seq[d][n];
                    end
                end
            end
        end
    endtask

    // -------------------------------------------------------------------------
    // Main test sequence
    // -------------------------------------------------------------------------
    integer t, d, n, k, fail_cnt;
    reg signed [DATA_W-1:0] got_q;
    real got_r, err, max_err_y_c0, max_err_y_c1, max_err_h_c0, max_err_h_c1;
    real max_err_imp_y, max_err_imp_h;
    real dt_const, x0_silu, z_silu, exp_h, exp_y;

    initial begin
        rst_n       = 1'b0;
        start       = 1'b0;
        reset_state = 1'b0;
        wr_en       = 1'b0;
        wr_sel      = 3'd0;
        wr_addr     = {ADDR_W{1'b0}};
        wr_data     = {DATA_W{1'b0}};
        rd_sel      = 1'b0;
        rd_addr     = {ADDR_W{1'b0}};
        fail_cnt    = 0;
        rng_state   = 32'h1357_2468;

        repeat (5) @(posedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);

        // =====================================================================
        // TEST 1: Multi-Chunk Streaming Equivalence (64 tokens = 2 x 32 chunks)
        // =====================================================================
        for (d = 0; d < D_MODEL; d = d + 1) begin
            for (k = 0; k < 4; k = k + 1)
                tb_cw[d][k] = real_to_q412(0.45 * rng_unit(0));
            for (n = 0; n < N_STATE; n = n + 1)
                // Positive decay rates A_neg in [0.35, 2.35]
                tb_an[d][n] = real_to_q412(1.35 + 1.0 * rng_unit(0));
            tb_ds[d] = real_to_q412(0.5 * rng_unit(0));
        end

        for (t = 0; t < TOT_T; t = t + 1) begin
            for (d = 0; d < D_MODEL; d = d + 1) begin
                tb_x[t][d]  = real_to_q412(1.4 * rng_unit(0));
                tb_z[t][d]  = real_to_q412(1.6 * rng_unit(0));
                // Positive selective step sizes DT in [0.06, 0.46]
                tb_dt[t][d] = real_to_q412(0.26 + 0.20 * rng_unit(0));
            end
            for (n = 0; n < N_STATE; n = n + 1) begin
                tb_b[t][n] = real_to_q412(0.9 * rng_unit(0));
                tb_c[t][n] = real_to_q412(0.9 * rng_unit(0));
            end
        end

        // Compute independent 64-token double-precision sequential golden reference
        compute_golden_seq(TOT_T);

        // Load params & Chunk 0 (t = 0..31)
        load_model_params();
        load_chunk_inputs(0);
        run_chunk(1'b1); // reset_state = 1 (new sequence)

        max_err_y_c0 = 0.0;
        for (t = 0; t < SEQ_LEN; t = t + 1) begin
            for (d = 0; d < D_MODEL; d = d + 1) begin
                host_read(1'b0, (t << LOG_D) | d, got_q);
                saved_c0_y[t][d] = got_q;
                got_r = q412_to_real(got_q);
                err   = real_abs(got_r - gold_y[t][d]);
                if (err > max_err_y_c0) max_err_y_c0 = err;
                if (err > 0.012) begin
                    $display("FAIL T1-C0 Y[t=%0d][d=%0d]: got=%f gold=%f err=%f",
                             t, d, got_r, gold_y[t][d], err);
                    fail_cnt = fail_cnt + 1;
                end
            end
        end

        max_err_h_c0 = 0.0;
        for (d = 0; d < D_MODEL; d = d + 1) begin
            for (n = 0; n < N_STATE; n = n + 1) begin
                host_read(1'b1, (d << LOG_N) | n, got_q);
                saved_c0_h[d][n] = got_q;
                got_r = q412_to_real(got_q);
                err   = real_abs(got_r - gold_h_c0[d][n]);
                if (err > max_err_h_c0) max_err_h_c0 = err;
                if (err > 0.008) begin
                    $display("FAIL T1-C0 H[d=%0d][n=%0d]: got=%f gold=%f err=%f",
                             d, n, got_r, gold_h_c0[d][n], err);
                    fail_cnt = fail_cnt + 1;
                end
            end
        end

        // Load Chunk 1 (t = 32..63) and continue seamlessly (reset_state = 0!)
        load_chunk_inputs(SEQ_LEN);
        run_chunk(1'b0); // continue from saved conv history & H_ckpt

        max_err_y_c1 = 0.0;
        for (t = 0; t < SEQ_LEN; t = t + 1) begin
            for (d = 0; d < D_MODEL; d = d + 1) begin
                host_read(1'b0, (t << LOG_D) | d, got_q);
                got_r = q412_to_real(got_q);
                err   = real_abs(got_r - gold_y[SEQ_LEN + t][d]);
                if (err > max_err_y_c1) max_err_y_c1 = err;
                if (err > 0.012) begin
                    $display("FAIL T1-C1 Y[t=%0d][d=%0d]: got=%f gold=%f err=%f",
                             SEQ_LEN + t, d, got_r, gold_y[SEQ_LEN + t][d], err);
                    fail_cnt = fail_cnt + 1;
                end
            end
        end

        max_err_h_c1 = 0.0;
        for (d = 0; d < D_MODEL; d = d + 1) begin
            for (n = 0; n < N_STATE; n = n + 1) begin
                host_read(1'b1, (d << LOG_N) | n, got_q);
                got_r = q412_to_real(got_q);
                err   = real_abs(got_r - gold_h_c1[d][n]);
                if (err > max_err_h_c1) max_err_h_c1 = err;
                if (err > 0.008) begin
                    $display("FAIL T1-C1 H[d=%0d][n=%0d]: got=%f gold=%f err=%f",
                             d, n, got_r, gold_h_c1[d][n], err);
                    fail_cnt = fail_cnt + 1;
                end
            end
        end

        $display("Test 1 (%0d-tok 2-chunk streaming): max_err Y_c0=%0.5f H_c0=%0.5f Y_c1=%0.5f H_c1=%0.5f",
                 TOT_T, max_err_y_c0, max_err_h_c0, max_err_y_c1, max_err_h_c1);

        // =====================================================================
        // TEST 2: Impulse & Exponential Decay-Rate Physics Test
        //   conv_w = [1, 0, 0, 0], D_skip = 0, DT = 0.25, B = 1, C = 0.5, Z = 2.0
        //   x[0] = 2.0, x[1..SEQ_LEN-1] = 0.0
        //   Exact physics: h[t][d][n] = exp(-t * dt * A[d][n]) * (dt * SiLU(2.0))
        // =====================================================================
        dt_const = 0.25;
        x0_silu  = real_silu(2.0);
        z_silu   = real_silu(2.0);

        for (d = 0; d < D_MODEL; d = d + 1) begin
            host_write(3'd5, (d << 2) | 0, real_to_q412(1.0));
            host_write(3'd5, (d << 2) | 1, real_to_q412(0.0));
            host_write(3'd5, (d << 2) | 2, real_to_q412(0.0));
            host_write(3'd5, (d << 2) | 3, real_to_q412(0.0));
            host_write(3'd7, d[ADDR_W-1:0], real_to_q412(0.0));
            for (n = 0; n < N_STATE; n = n + 1) begin
                // Distinct decay rates spanning [0.25, 3.25] across (d, n)
                host_write(3'd6, (d << LOG_N) | n,
                           real_to_q412(0.25 + 0.5 * d + 0.5 * n));
            end
        end

        for (t = 0; t < SEQ_LEN; t = t + 1) begin
            for (d = 0; d < D_MODEL; d = d + 1) begin
                host_write(3'd0, (t << LOG_D) | d, (t == 0) ? real_to_q412(2.0) : 16'sd0);
                host_write(3'd1, (t << LOG_D) | d, real_to_q412(2.0));
                host_write(3'd2, (t << LOG_D) | d, real_to_q412(dt_const));
            end
            for (n = 0; n < N_STATE; n = n + 1) begin
                host_write(3'd3, (t << LOG_N) | n, real_to_q412(1.0));
                host_write(3'd4, (t << LOG_N) | n, real_to_q412(0.5));
            end
        end

        run_chunk(1'b1);

        max_err_imp_y = 0.0;
        for (t = 0; t < SEQ_LEN; t = t + 1) begin
            for (d = 0; d < D_MODEL; d = d + 1) begin
                exp_y = 0.0;
                for (n = 0; n < N_STATE; n = n + 1) begin
                    exp_h = real_exp(-$itor(t) * dt_const * (0.25 + 0.5 * d + 0.5 * n))
                            * (dt_const * x0_silu);
                    exp_y = exp_y + 0.5 * exp_h;
                end
                exp_y = exp_y * z_silu;
                host_read(1'b0, (t << LOG_D) | d, got_q);
                got_r = q412_to_real(got_q);
                err   = real_abs(got_r - exp_y);
                if (err > max_err_imp_y) max_err_imp_y = err;
                if (err > 0.012) begin
                    $display("FAIL T2-Impulse Y[t=%0d][d=%0d]: got=%f exp=%f err=%f",
                             t, d, got_r, exp_y, err);
                    fail_cnt = fail_cnt + 1;
                end
            end
        end

        max_err_imp_h = 0.0;
        for (d = 0; d < D_MODEL; d = d + 1) begin
            for (n = 0; n < N_STATE; n = n + 1) begin
                exp_h = real_exp(-$itor(SEQ_LEN - 1) * dt_const * (0.25 + 0.5 * d + 0.5 * n))
                        * (dt_const * x0_silu);
                host_read(1'b1, (d << LOG_N) | n, got_q);
                got_r = q412_to_real(got_q);
                err   = real_abs(got_r - exp_h);
                if (err > max_err_imp_h) max_err_imp_h = err;
                if (err > 0.008) begin
                    $display("FAIL T2-Impulse Hlast[d=%0d][n=%0d]: got=%f exp=%f err=%f",
                             d, n, got_r, exp_h, err);
                    fail_cnt = fail_cnt + 1;
                end
            end
        end

        $display("Test 2 (Impulse & exp(-t*dt*A) physics): max_err Y=%0.5f Hlast=%0.5f",
                 max_err_imp_y, max_err_imp_h);

        // =====================================================================
        // TEST 3: reset_state Isolation Test
        //   Immediately after dirty Test 2 state, reload Test 1 params & Chunk 0
        //   and run with reset_state = 1 -> must match Test 1 Chunk 0 BIT-EXACT!
        // =====================================================================
        load_model_params();
        load_chunk_inputs(0);
        run_chunk(1'b1);

        for (t = 0; t < SEQ_LEN; t = t + 1) begin
            for (d = 0; d < D_MODEL; d = d + 1) begin
                host_read(1'b0, (t << LOG_D) | d, got_q);
                if (got_q !== saved_c0_y[t][d]) begin
                    $display("FAIL T3-Reset Y[t=%0d][d=%0d]: got=%0d saved=%0d",
                             t, d, got_q, saved_c0_y[t][d]);
                    fail_cnt = fail_cnt + 1;
                end
            end
        end
        for (d = 0; d < D_MODEL; d = d + 1) begin
            for (n = 0; n < N_STATE; n = n + 1) begin
                host_read(1'b1, (d << LOG_N) | n, got_q);
                if (got_q !== saved_c0_h[d][n]) begin
                    $display("FAIL T3-Reset H[d=%0d][n=%0d]: got=%0d saved=%0d",
                             d, n, got_q, saved_c0_h[d][n]);
                    fail_cnt = fail_cnt + 1;
                end
            end
        end

        $display("Test 3 (reset_state isolation): bit-exact check complete");

        if (fail_cnt == 0)
            $display("PASS");
        else
            $display("FAIL (%0d errors)", fail_cnt);

        $finish;
    end

endmodule
