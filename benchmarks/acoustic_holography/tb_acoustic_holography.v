`timescale 1ns/1ps

module tb_acoustic_holography;
    localparam N_GRID     = 4;
    localparam GRID_W     = 2;
    localparam N_MIC      = 4;
    localparam MIC_W      = 2;
    localparam W          = 6;
    localparam FREQ_DEPTH = 16;
    localparam FADDR_W    = 4;
    localparam OUT_W      = 2 * W + 1 + MIC_W; // 15 bits for W=6, N_MIC=4
    localparam TOTAL_LAT  = MIC_W + 4;         // 6 cycles from eval_en to out_valid

    reg                      clk;
    reg                      rst;
    reg                      h_shift_en;
    reg  [W-1:0]             h_mic_i;
    reg  [W-1:0]             h_mic_q;
    reg                      h_commit;
    reg  [GRID_W-1:0]        h_grid;
    reg  [FADDR_W-1:0]       h_freq;
    reg                      mic_we;
    reg  [MIC_W-1:0]         mic_idx;
    reg  [W-1:0]             mic_i;
    reg  [W-1:0]             mic_q;
    reg                      eval_en;
    reg  [FADDR_W-1:0]       freq_bin;
    wire                     out_valid;
    reg  [GRID_W-1:0]        rd_grid;
    wire signed [OUT_W-1:0]  out_p_i;
    wire signed [OUT_W-1:0]  out_p_q;
    wire [OUT_W-1:0]         energy_xor;

    acoustic_holography #(
        .N_GRID     (N_GRID),
        .GRID_W     (GRID_W),
        .N_MIC      (N_MIC),
        .MIC_W      (MIC_W),
        .W          (W),
        .FREQ_DEPTH (FREQ_DEPTH),
        .FADDR_W    (FADDR_W)
    ) dut (
        .clk        (clk),
        .rst        (rst),
        .h_shift_en (h_shift_en),
        .h_mic_i    (h_mic_i),
        .h_mic_q    (h_mic_q),
        .h_commit   (h_commit),
        .h_grid     (h_grid),
        .h_freq     (h_freq),
        .mic_we     (mic_we),
        .mic_idx    (mic_idx),
        .mic_i      (mic_i),
        .mic_q      (mic_q),
        .eval_en    (eval_en),
        .freq_bin   (freq_bin),
        .out_valid  (out_valid),
        .rd_grid    (rd_grid),
        .out_p_i    (out_p_i),
        .out_p_q    (out_p_q),
        .energy_xor (energy_xor)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Golden model storage: signed 6-bit values
    integer h_tbl_i [0:N_GRID-1][0:FREQ_DEPTH-1][0:N_MIC-1];
    integer h_tbl_q [0:N_GRID-1][0:FREQ_DEPTH-1][0:N_MIC-1];
    integer s_tbl_i [0:N_MIC-1];
    integer s_tbl_q [0:N_MIC-1];
    integer exp_p_i [0:N_GRID-1];
    integer exp_p_q [0:N_GRID-1];
    reg [OUT_W-1:0] exp_xor;

    integer seed;
    integer errors;

    // Helper: signed 6-bit wrap (-32..+31)
    function integer to_s6;
        input integer val;
        reg signed [5:0] tmp;
        begin
            tmp = val[5:0];
            to_s6 = tmp;
        end
    endfunction

    task load_h_row;
        input integer g;
        input integer f;
        integer m;
        begin
            for (m = 0; m < N_MIC; m = m + 1) begin
                @(negedge clk);
                h_shift_en = 1'b1;
                h_mic_i    = h_tbl_i[g][f][m][W-1:0];
                h_mic_q    = h_tbl_q[g][f][m][W-1:0];
            end
            @(negedge clk);
            h_shift_en = 1'b0;
            h_commit   = 1'b1;
            h_grid     = g[GRID_W-1:0];
            h_freq     = f[FADDR_W-1:0];
            @(negedge clk);
            h_commit   = 1'b0;
        end
    endtask

    task load_mic_snapshot;
        integer m;
        begin
            for (m = 0; m < N_MIC; m = m + 1) begin
                @(negedge clk);
                mic_we  = 1'b1;
                mic_idx = m[MIC_W-1:0];
                mic_i   = s_tbl_i[m][W-1:0];
                mic_q   = s_tbl_q[m][W-1:0];
            end
            @(negedge clk);
            mic_we = 1'b0;
        end
    endtask

    task compute_golden;
        input integer f;
        integer g, m, acc_i, acc_q;
        reg [OUT_W-1:0] pi_bits, pq_bits;
        begin
            exp_xor = {OUT_W{1'b0}};
            for (g = 0; g < N_GRID; g = g + 1) begin
                acc_i = 0;
                acc_q = 0;
                for (m = 0; m < N_MIC; m = m + 1) begin
                    acc_i = acc_i + h_tbl_i[g][f][m] * s_tbl_i[m] - h_tbl_q[g][f][m] * s_tbl_q[m];
                    acc_q = acc_q + h_tbl_i[g][f][m] * s_tbl_q[m] + h_tbl_q[g][f][m] * s_tbl_i[m];
                end
                exp_p_i[g] = acc_i;
                exp_p_q[g] = acc_q;
                pi_bits = acc_i[OUT_W-1:0];
                pq_bits = acc_q[OUT_W-1:0];
                exp_xor = exp_xor ^ pi_bits ^ pq_bits;
            end
        end
    endtask

    task eval_and_check;
        input integer f;
        input [255:0] label;
        integer cyc, g;
        begin
            compute_golden(f);

            // Launch single-cycle eval_en on bin f
            @(negedge clk);
            eval_en  = 1'b1;
            freq_bin = f[FADDR_W-1:0];
            rd_grid  = {GRID_W{1'b0}};
            @(negedge clk);
            eval_en  = 1'b0;

            // Wait remaining cycles until out_valid is high (TOTAL_LAT cycles after T0)
            // After the 2nd negedge above, 1 posedge (T0) has elapsed.
            // Wait (TOTAL_LAT - 1) more posedges so T0..T(TOTAL_LAT-1) have elapsed.
            for (cyc = 1; cyc < TOTAL_LAT; cyc = cyc + 1) begin
                @(negedge clk);
            end

            if (out_valid !== 1'b1) begin
                $display("FAIL [%0s] f=%0d: expected out_valid=1, got %b", label, f, out_valid);
                errors = errors + 1;
            end
            if (energy_xor !== exp_xor) begin
                $display("FAIL [%0s] f=%0d: energy_xor got %h exp %h", label, f, energy_xor, exp_xor);
                errors = errors + 1;
            end
            if ($signed(out_p_i) !== exp_p_i[0] || $signed(out_p_q) !== exp_p_q[0]) begin
                $display("FAIL [%0s] f=%0d g=0: got (%0d,%0d) exp (%0d,%0d)",
                         label, f, $signed(out_p_i), $signed(out_p_q), exp_p_i[0], exp_p_q[0]);
                errors = errors + 1;
            end

            // Sweep all remaining grid points through the 2-stage readout mux
            for (g = 1; g < N_GRID; g = g + 1) begin
                @(negedge clk);
                rd_grid = g[GRID_W-1:0];
                @(negedge clk);
                @(negedge clk);
                if ($signed(out_p_i) !== exp_p_i[g] || $signed(out_p_q) !== exp_p_q[g]) begin
                    $display("FAIL [%0s] f=%0d g=%0d: got (%0d,%0d) exp (%0d,%0d)",
                             label, f, g, $signed(out_p_i), $signed(out_p_q), exp_p_i[g], exp_p_q[g]);
                    errors = errors + 1;
                end
                if (energy_xor !== exp_xor) begin
                    $display("FAIL [%0s] f=%0d g=%0d: energy_xor changed got %h exp %h",
                             label, f, g, energy_xor, exp_xor);
                    errors = errors + 1;
                end
            end
        end
    endtask

    // Back-to-back streaming multi-frequency scan test
    task test_streaming_scan;
        integer f, cyc, g_sel;
        integer pipe_exp_i [0:FREQ_DEPTH-1];
        integer pipe_exp_q [0:FREQ_DEPTH-1];
        reg [OUT_W-1:0] pipe_exp_xor [0:FREQ_DEPTH-1];
        begin
            g_sel = 2;
            for (f = 0; f < 8; f = f + 1) begin
                compute_golden(f);
                pipe_exp_i[f]   = exp_p_i[g_sel];
                pipe_exp_q[f]   = exp_p_q[g_sel];
                pipe_exp_xor[f] = exp_xor;
            end

            @(negedge clk);
            rd_grid = g_sel[GRID_W-1:0];
            for (cyc = 0; cyc < 8 + TOTAL_LAT; cyc = cyc + 1) begin
                if (cyc < 8) begin
                    eval_en  = 1'b1;
                    freq_bin = cyc[FADDR_W-1:0];
                end else begin
                    eval_en  = 1'b0;
                end
                @(negedge clk);
                if (cyc >= TOTAL_LAT - 1 && cyc < 8 + TOTAL_LAT - 1) begin
                    f = cyc - (TOTAL_LAT - 1);
                    if (out_valid !== 1'b1) begin
                        $display("FAIL [stream] f=%0d: out_valid=%b", f, out_valid);
                        errors = errors + 1;
                    end
                    if ($signed(out_p_i) !== pipe_exp_i[f] || $signed(out_p_q) !== pipe_exp_q[f]) begin
                        $display("FAIL [stream] f=%0d g=%0d: got (%0d,%0d) exp (%0d,%0d)",
                                 f, g_sel, $signed(out_p_i), $signed(out_p_q), pipe_exp_i[f], pipe_exp_q[f]);
                        errors = errors + 1;
                    end
                    if (energy_xor !== pipe_exp_xor[f]) begin
                        $display("FAIL [stream] f=%0d: energy_xor got %h exp %h",
                                 f, energy_xor, pipe_exp_xor[f]);
                        errors = errors + 1;
                    end
                end
            end
        end
    endtask

    integer g, f, m, frame;

    initial begin
        errors     = 0;
        seed       = 32'h1A2B_3C4D;
        rst        = 1'b1;
        h_shift_en = 1'b0;
        h_mic_i    = {W{1'b0}};
        h_mic_q    = {W{1'b0}};
        h_commit   = 1'b0;
        h_grid     = {GRID_W{1'b0}};
        h_freq     = {FADDR_W{1'b0}};
        mic_we     = 1'b0;
        mic_idx    = {MIC_W{1'b0}};
        mic_i      = {W{1'b0}};
        mic_q      = {W{1'b0}};
        eval_en    = 1'b0;
        freq_bin   = {FADDR_W{1'b0}};
        rd_grid    = {GRID_W{1'b0}};

        for (g = 0; g < N_GRID; g = g + 1)
            for (f = 0; f < FREQ_DEPTH; f = f + 1)
                for (m = 0; m < N_MIC; m = m + 1) begin
                    h_tbl_i[g][f][m] = 0;
                    h_tbl_q[g][f][m] = 0;
                end

        repeat (4) @(negedge clk);
        rst = 1'b0;
        @(negedge clk);

        // ---------------------------------------------------------------------
        // Test 1: Zero microphone input with non-zero propagator weights
        // ---------------------------------------------------------------------
        for (g = 0; g < N_GRID; g = g + 1) begin
            for (m = 0; m < N_MIC; m = m + 1) begin
                h_tbl_i[g][0][m] = to_s6(g * 5 + m - 7);
                h_tbl_q[g][0][m] = to_s6(m * 3 - g * 4 + 2);
            end
            load_h_row(g, 0);
        end
        for (m = 0; m < N_MIC; m = m + 1) begin
            s_tbl_i[m] = 0;
            s_tbl_q[m] = 0;
        end
        load_mic_snapshot();
        eval_and_check(0, "zero_mic");

        // ---------------------------------------------------------------------
        // Test 2: Single-microphone impulse response (S[m] = 1+0j for each m)
        // ---------------------------------------------------------------------
        for (m = 0; m < N_MIC; m = m + 1) begin
            for (g = 0; g < N_MIC; g = g + 1) begin
                s_tbl_i[g] = (g == m) ? 1 : 0;
                s_tbl_q[g] = 0;
            end
            load_mic_snapshot();
            eval_and_check(0, "impulse");
        end

        // ---------------------------------------------------------------------
        // Test 3: Pure real & pure imaginary propagation (j * j = -1 check)
        // ---------------------------------------------------------------------
        for (g = 0; g < N_GRID; g = g + 1) begin
            for (m = 0; m < N_MIC; m = m + 1) begin
                h_tbl_i[g][1][m] = to_s6(3 * (g + 1) + m);
                h_tbl_q[g][1][m] = 0;
                h_tbl_i[g][2][m] = 0;
                h_tbl_q[g][2][m] = to_s6(-2 * (g + 1) - m);
            end
            load_h_row(g, 1);
            load_h_row(g, 2);
        end
        // Pure real S
        for (m = 0; m < N_MIC; m = m + 1) begin
            s_tbl_i[m] = m + 2;
            s_tbl_q[m] = 0;
        end
        load_mic_snapshot();
        eval_and_check(1, "pure_real");
        eval_and_check(2, "imag_h_real_s");

        // Pure imaginary S
        for (m = 0; m < N_MIC; m = m + 1) begin
            s_tbl_i[m] = 0;
            s_tbl_q[m] = -(m + 3);
        end
        load_mic_snapshot();
        eval_and_check(1, "real_h_imag_s");
        eval_and_check(2, "pure_imag_jj");

        // ---------------------------------------------------------------------
        // Test 4: Extreme signed corner (-32 * -32 = +1024, max sum)
        // ---------------------------------------------------------------------
        for (g = 0; g < N_GRID; g = g + 1) begin
            for (m = 0; m < N_MIC; m = m + 1) begin
                h_tbl_i[g][3][m] = -32;
                h_tbl_q[g][3][m] = (g[0]) ? 31 : -32;
            end
            load_h_row(g, 3);
        end
        for (m = 0; m < N_MIC; m = m + 1) begin
            s_tbl_i[m] = -32;
            s_tbl_q[m] = -32;
        end
        load_mic_snapshot();
        eval_and_check(3, "extreme_neg32");

        // Opposite sign corner (+31, -32)
        for (m = 0; m < N_MIC; m = m + 1) begin
            s_tbl_i[m] = 31;
            s_tbl_q[m] = -32;
        end
        load_mic_snapshot();
        eval_and_check(3, "extreme_mix");

        // ---------------------------------------------------------------------
        // Test 5: Populate all frequency bins & run back-to-back streaming scan
        // ---------------------------------------------------------------------
        for (f = 0; f < FREQ_DEPTH; f = f + 1) begin
            for (g = 0; g < N_GRID; g = g + 1) begin
                for (m = 0; m < N_MIC; m = m + 1) begin
                    h_tbl_i[g][f][m] = to_s6($random(seed));
                    h_tbl_q[g][f][m] = to_s6($random(seed));
                end
                load_h_row(g, f);
            end
        end
        for (m = 0; m < N_MIC; m = m + 1) begin
            s_tbl_i[m] = to_s6($random(seed));
            s_tbl_q[m] = to_s6($random(seed));
        end
        load_mic_snapshot();
        test_streaming_scan();

        // ---------------------------------------------------------------------
        // Test 6: 20 random frames across random frequency bins
        // ---------------------------------------------------------------------
        for (frame = 0; frame < 20; frame = frame + 1) begin
            f = frame % FREQ_DEPTH;
            for (m = 0; m < N_MIC; m = m + 1) begin
                s_tbl_i[m] = to_s6($random(seed));
                s_tbl_q[m] = to_s6($random(seed));
            end
            load_mic_snapshot();
            eval_and_check(f, "rand_frame");
        end

        if (errors == 0) begin
            $display("PASS");
        end else begin
            $display("FAIL: %0d errors", errors);
        end
        $finish;
    end
endmodule
