`timescale 1ns/1ps

module tb_weather_radar_vol;
    localparam integer N_AZ      = 4;
    localparam integer AZ_W      = 10;
    localparam integer N_GATES   = 8;
    localparam integer LOG_GATES = 3;
    localparam integer W         = 8;
    localparam integer VOL_DEPTH = 16;
    localparam integer ADDR_W    = 4;
    localparam integer SCORE_W   = 2 * W + LOG_GATES; // 19 bits signed

    reg                             clk;
    reg                             rst;
    reg  [W-1:0]                    gate_data;
    reg                             vol_shift_en;
    reg                             vol_commit;
    reg  [AZ_W-1:0]                 vol_az;
    reg  [ADDR_W-1:0]               vol_addr;
    reg                             q_we;
    reg  [LOG_GATES-1:0]            q_gate;
    reg                             sev_thresh_we;
    reg                             start;
    reg  [ADDR_W:0]                 n_cells;
    wire                            busy;
    wire                            done;
    reg  [AZ_W-1:0]                 rd_az;
    wire signed [SCORE_W-1:0]       rd_best_score;
    wire [ADDR_W-1:0]               rd_best_cell;
    wire [1:0]                      rd_hyd_class;
    wire                            severe_any;

    weather_radar_vol #(
        .N_AZ      (N_AZ),
        .AZ_W      (AZ_W),
        .N_GATES   (N_GATES),
        .LOG_GATES (LOG_GATES),
        .W         (W),
        .VOL_DEPTH (VOL_DEPTH),
        .ADDR_W    (ADDR_W)
    ) dut (
        .clk           (clk),
        .rst           (rst),
        .gate_data     (gate_data),
        .vol_shift_en  (vol_shift_en),
        .vol_commit    (vol_commit),
        .vol_az        (vol_az),
        .vol_addr      (vol_addr),
        .q_we          (q_we),
        .q_gate        (q_gate),
        .sev_thresh_we (sev_thresh_we),
        .start         (start),
        .n_cells       (n_cells),
        .busy          (busy),
        .done          (done),
        .rd_az         (rd_az),
        .rd_best_score (rd_best_score),
        .rd_best_cell  (rd_best_cell),
        .rd_hyd_class  (rd_hyd_class),
        .severe_any    (severe_any)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Golden shadow memory
    integer vol_ref [0:N_AZ-1][0:VOL_DEPTH-1][0:N_GATES-1];
    integer q_ref   [0:N_GATES-1];
    integer cur_thresh;
    integer errors;
    integer rng_seed;

    // Helper: signed 8-bit random in [-128, +127]
    function integer rand_s8;
        input integer dummy;
        integer r;
        begin
            rng_seed = rng_seed * 1103515245 + 12345;
            r = (rng_seed >> 16) & 8'hFF;
            if (r >= 128)
                rand_s8 = r - 256;
            else
                rand_s8 = r;
        end
    endfunction

    // Helper: unsigned random in [0, max_v-1]
    function integer rand_u;
        input integer max_v;
        integer r;
        begin
            rng_seed = rng_seed * 1103515245 + 12345;
            r = (rng_seed >> 16) & 16'h7FFF;
            rand_u = r % max_v;
        end
    endfunction

    // Helper: arithmetic right shift for golden threshold matching RTL
    function integer ashr;
        input integer val;
        input integer sh;
        integer res;
        begin
            if (val >= 0) begin
                res = val >> sh;
            end else begin
                // Floor division by 2^sh matches two's-complement sign-extending shift
                res = -(((-val) + ((1 << sh) - 1)) >> sh);
            end
            ashr = res;
        end
    endfunction

    function [1:0] golden_class;
        input integer score;
        input integer thresh;
        input integer valid;
        integer t_hail, t_rain;
        begin
            t_hail = ashr(thresh, 1);
            t_rain = ashr(thresh, 2);
            if (!valid)
                golden_class = 2'd0;
            else if (score >= thresh)
                golden_class = 2'd3;
            else if (score >= t_hail)
                golden_class = 2'd2;
            else if (score >= t_rain)
                golden_class = 2'd1;
            else
                golden_class = 2'd0;
        end
    endfunction

    task tick;
        begin
            @(posedge clk);
            #1;
        end
    endtask

    task do_reset;
        integer a, c, g;
        begin
            rst           = 1'b1;
            gate_data     = 8'd0;
            vol_shift_en  = 1'b0;
            vol_commit    = 1'b0;
            vol_az        = {AZ_W{1'b0}};
            vol_addr      = {ADDR_W{1'b0}};
            q_we          = 1'b0;
            q_gate        = {LOG_GATES{1'b0}};
            sev_thresh_we = 1'b0;
            start         = 1'b0;
            n_cells       = {(ADDR_W+1){1'b0}};
            rd_az         = {AZ_W{1'b0}};
            cur_thresh    = 16384;
            for (g = 0; g < N_GATES; g = g + 1)
                q_ref[g] = 0;
            for (a = 0; a < N_AZ; a = a + 1)
                for (c = 0; c < VOL_DEPTH; c = c + 1)
                    for (g = 0; g < N_GATES; g = g + 1)
                        vol_ref[a][c][g] = 0;
            tick;
            tick;
            rst = 1'b0;
            tick;
        end
    endtask

    task load_thresh;
        input integer val;
        reg [SCORE_W-1:0] bits;
        begin
            cur_thresh = val;
            bits = val[SCORE_W-1:0];
            // Shift 3 bytes MSB-first for SCORE_W=19 (bits[18:16], bits[15:8], bits[7:0])
            sev_thresh_we = 1'b1;
            gate_data     = {{(24-SCORE_W){bits[SCORE_W-1]}}, bits[SCORE_W-1:16]};
            tick;
            gate_data     = bits[15:8];
            tick;
            gate_data     = bits[7:0];
            tick;
            sev_thresh_we = 1'b0;
            gate_data     = 8'd0;
        end
    endtask

    task load_query_gate;
        input integer g;
        input integer val;
        begin
            q_ref[g]  = val;
            q_we      = 1'b1;
            q_gate    = g[LOG_GATES-1:0];
            gate_data = val[W-1:0];
            tick;
            q_we      = 1'b0;
            gate_data = 8'd0;
        end
    endtask

    task load_vol_cell;
        input integer az;
        input integer cell_id;
        input integer g0, g1, g2, g3, g4, g5, g6, g7;
        integer vals [0:N_GATES-1];
        integer g;
        begin
            vals[0] = g0; vals[1] = g1; vals[2] = g2; vals[3] = g3;
            vals[4] = g4; vals[5] = g5; vals[6] = g6; vals[7] = g7;
            vol_shift_en = 1'b1;
            for (g = 0; g < N_GATES; g = g + 1) begin
                if (az < N_AZ)
                    vol_ref[az][cell_id][g] = vals[g];
                gate_data = vals[g][W-1:0];
                tick;
            end
            vol_shift_en = 1'b0;
            gate_data    = 8'd0;

            vol_commit = 1'b1;
            vol_az     = az[AZ_W-1:0];
            vol_addr   = cell_id[ADDR_W-1:0];
            tick;
            vol_commit = 1'b0;
        end
    endtask

    task run_scan_and_check;
        input integer num_cells;
        input [255:0] label;
        integer a, c, g;
        integer eff_cells;
        integer score;
        integer exp_score [0:N_AZ-1];
        integer exp_cell  [0:N_AZ-1];
        integer exp_valid [0:N_AZ-1];
        reg [1:0] exp_cls;
        reg       exp_sev_any;
        integer   timeout_cnt;
        begin
            // Compute golden reference
            eff_cells = (num_cells > VOL_DEPTH) ? VOL_DEPTH : num_cells;
            exp_sev_any = 1'b0;
            for (a = 0; a < N_AZ; a = a + 1) begin
                exp_score[a] = 0;
                exp_cell[a]  = 0;
                exp_valid[a] = (eff_cells > 0) ? 1 : 0;
                for (c = 0; c < eff_cells; c = c + 1) begin
                    score = 0;
                    for (g = 0; g < N_GATES; g = g + 1)
                        score = score + vol_ref[a][c][g] * q_ref[g];
                    if (c == 0 || score > exp_score[a]) begin
                        exp_score[a] = score;
                        exp_cell[a]  = c;
                    end
                end
                if (exp_valid[a] && (exp_score[a] >= cur_thresh))
                    exp_sev_any = 1'b1;
            end

            // Launch scan
            rd_az   = {AZ_W{1'b0}};
            n_cells = num_cells[ADDR_W:0];
            start   = 1'b1;
            tick;
            start   = 1'b0;

            timeout_cnt = 0;
            while (!done && timeout_cnt < 500) begin
                tick;
                timeout_cnt = timeout_cnt + 1;
            end
            if (!done || busy) begin
                $display("FAIL [%0s]: scan did not finish cleanly (done=%b busy=%b)",
                         label, done, busy);
                errors = errors + 1;
            end

            // Check global severe_any immediately upon done
            if (severe_any !== exp_sev_any) begin
                $display("FAIL [%0s]: severe_any got %b expected %b (thresh=%0d)",
                         label, severe_any, exp_sev_any, cur_thresh);
                errors = errors + 1;
            end

            // Check every beam via 2-cycle pipelined readout
            for (a = 0; a < N_AZ; a = a + 1) begin
                rd_az = a[AZ_W-1:0];
                tick;
                tick;
                exp_cls = golden_class(exp_score[a], cur_thresh, exp_valid[a]);
                if ($signed(rd_best_score) !== exp_score[a] ||
                    rd_best_cell !== exp_cell[a][ADDR_W-1:0] ||
                    rd_hyd_class !== exp_cls) begin
                    $display("FAIL [%0s] az=%0d: got score=%0d cell=%0d class=%0d, exp score=%0d cell=%0d class=%0d (thresh=%0d)",
                             label, a, $signed(rd_best_score), rd_best_cell, rd_hyd_class,
                             exp_score[a], exp_cell[a], exp_cls, cur_thresh);
                    errors = errors + 1;
                end
            end
        end
    endtask

    integer trial, a, c, g;
    integer v0, v1, v2, v3, v4, v5, v6, v7;
    integer rand_ncells, rand_thresh;

    initial begin
        errors   = 0;
        rng_seed = 32'h1357_2468;
        do_reset;

        // -----------------------------------------------------------------
        // Test 1: All 4 hydrometeor severity classes (light/rain/hail/severe)
        //         thresh = 400 -> rain >= 100, hail >= 200, severe >= 400
        // -----------------------------------------------------------------
        load_thresh(400);
        // Query = [10, 0, 0, 0, 0, 0, 0, 0] -> score = 10 * g0
        for (g = 0; g < N_GATES; g = g + 1)
            load_query_gate(g, (g == 0) ? 10 : 0);

        // Beam 0 -> best 90 (light=0); Beam 1 -> best 100 (rain=1)
        // Beam 2 -> best 200 (hail=2); Beam 3 -> best 400 (severe=3)
        load_vol_cell(0, 0,   5, 0, 0, 0, 0, 0, 0, 0); // 50
        load_vol_cell(0, 1,   9, 0, 0, 0, 0, 0, 0, 0); // 90 -> light
        load_vol_cell(1, 0,  10, 0, 0, 0, 0, 0, 0, 0); // 100 -> rain
        load_vol_cell(1, 1,   8, 0, 0, 0, 0, 0, 0, 0); // 80
        load_vol_cell(2, 0,  19, 0, 0, 0, 0, 0, 0, 0); // 190
        load_vol_cell(2, 1,  20, 0, 0, 0, 0, 0, 0, 0); // 200 -> hail
        load_vol_cell(3, 0,  39, 0, 0, 0, 0, 0, 0, 0); // 390
        load_vol_cell(3, 1,  40, 0, 0, 0, 0, 0, 0, 0); // 400 -> severe
        run_scan_and_check(2, "4_classes_severe_any_1");

        // Raise threshold to 401 -> beam 3 drops to hail (2), severe_any drops to 0!
        load_thresh(401);
        run_scan_and_check(2, "threshold_401_severe_any_0");

        // -----------------------------------------------------------------
        // Test 2: Empty scan (n_cells = 0) clears previous severe state
        // -----------------------------------------------------------------
        load_thresh(100);
        run_scan_and_check(0, "empty_scan");

        // -----------------------------------------------------------------
        // Test 3: 1-cell scan (n_cells = 1)
        // -----------------------------------------------------------------
        load_thresh(200);
        run_scan_and_check(1, "single_cell_scan");

        // -----------------------------------------------------------------
        // Test 4: All-negative correlation profiles (verifies first-valid capture)
        // -----------------------------------------------------------------
        load_thresh(50);
        for (g = 0; g < N_GATES; g = g + 1)
            load_query_gate(g, 10);

        for (a = 0; a < N_AZ; a = a + 1) begin
            load_vol_cell(a, 0, -50, -50, -50, -50, -50, -50, -50, -50); // -4000
            load_vol_cell(a, 1, -(10 + a), -1, -1, -1, -1, -1, -1, -1);  // -(170 + 10*a)
            load_vol_cell(a, 2, -20, -20, -20, -20, -20, -20, -20, -20); // -1600
            load_vol_cell(a, 3, -(5 + a),  -1, -1, -1, -1, -1, -1, -1);  // -(120 + 10*a) <- max!
        end
        run_scan_and_check(4, "all_negative");

        // -----------------------------------------------------------------
        // Test 5: Tie-breaking (lowest cell ID must win)
        // -----------------------------------------------------------------
        load_thresh(500);
        for (g = 0; g < N_GATES; g = g + 1)
            load_query_gate(g, 5);

        for (a = 0; a < N_AZ; a = a + 1) begin
            load_vol_cell(a, 0,  1,  1,  1,  1,  1,  1,  1,  1); // 40
            load_vol_cell(a, 1, 20, 20, 20, 20, 20, 20, 20, 20); // 800 (tie winner!)
            load_vol_cell(a, 2, 20, 20, 20, 20, 20, 20, 20, 20); // 800 (tie loser)
            load_vol_cell(a, 3, 20, 20, 20, 20, 20, 20, 20, 20); // 800 (tie loser)
            load_vol_cell(a, 4, 10, 10, 10, 10, 10, 10, 10, 10); // 400
        end
        run_scan_and_check(5, "tie_breaking");

        // -----------------------------------------------------------------
        // Test 6: Extreme signed corners: -128 * -128 = +16384 per gate (+131072)
        //         and -128 * +127 = -16256 per gate (-130048)
        // -----------------------------------------------------------------
        load_thresh(131072);
        for (g = 0; g < N_GATES; g = g + 1)
            load_query_gate(g, -128);

        // Beam 0: max possible positive (+131072) at cell 2
        load_vol_cell(0, 0,  127,  127,  127,  127,  127,  127,  127,  127); // -130048
        load_vol_cell(0, 1, -127, -127, -127, -127, -127, -127, -127, -127); // +130048
        load_vol_cell(0, 2, -128, -128, -128, -128, -128, -128, -128, -128); // +131072
        // Beam 1: all min possible negative (-130048)
        load_vol_cell(1, 0,  127,  127,  127,  127,  127,  127,  127,  127); // -130048
        load_vol_cell(1, 1,  127,  127,  127,  127,  127,  127,  127,  127); // -130048
        load_vol_cell(1, 2,  127,  127,  127,  127,  127,  127,  127,  127); // -130048
        // Beam 2: exact half-max (+65536 = hail)
        load_vol_cell(2, 0, -128, -128, -128, -128,    0,    0,    0,    0); // +65536
        load_vol_cell(2, 1,    0,    0,    0,    0,    0,    0,    0,    0); // 0
        load_vol_cell(2, 2,  127,  127,    0,    0,    0,    0,    0,    0); // -32512
        // Beam 3: exact quarter-max (+32768 = rain)
        load_vol_cell(3, 0, -128, -128,    0,    0,    0,    0,    0,    0); // +32768
        load_vol_cell(3, 1, -128,    0,    0,    0,    0,    0,    0,    0); // +16384
        load_vol_cell(3, 2,  127,  127,  127,  127,  127,  127,  127,  127); // -130048
        run_scan_and_check(3, "extreme_m128_corners");

        // -----------------------------------------------------------------
        // Test 7: 15 randomized trials across all 4 beams
        // -----------------------------------------------------------------
        for (trial = 0; trial < 15; trial = trial + 1) begin
            rand_ncells = 1 + rand_u(VOL_DEPTH);
            // Pick threshold spanning negative, moderate, and high positive values
            rand_thresh = (rand_u(40000) - 5000);
            load_thresh(rand_thresh);

            for (g = 0; g < N_GATES; g = g + 1)
                load_query_gate(g, rand_s8(0));

            for (a = 0; a < N_AZ; a = a + 1) begin
                for (c = 0; c < rand_ncells; c = c + 1) begin
                    v0 = rand_s8(0); v1 = rand_s8(0); v2 = rand_s8(0); v3 = rand_s8(0);
                    v4 = rand_s8(0); v5 = rand_s8(0); v6 = rand_s8(0); v7 = rand_s8(0);
                    load_vol_cell(a, c, v0, v1, v2, v3, v4, v5, v6, v7);
                end
            end
            run_scan_and_check(rand_ncells, "random_trial");
        end

        if (errors == 0) begin
            $display("PASS: weather_radar_vol (all directed tests + 15 random trials)");
        end else begin
            $display("FAIL: weather_radar_vol (%0d errors)", errors);
            $fatal(1);
        end
        $finish;
    end
endmodule
