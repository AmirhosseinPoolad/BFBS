`timescale 1ns/1ps

module tb_kriging_interp;

    localparam N_TARGETS  = 24;
    localparam N_STATIONS = 32;
    localparam COORD_W    = 6;
    localparam VAL_W      = 6;
    localparam WT_W       = 6;
    localparam SUM_W_W    = WT_W + 5;
    localparam SUM_WV_W   = WT_W + VAL_W + 5;

    reg                   clk;
    reg                   rst;
    reg                   ld_we;
    reg  [1:0]            ld_mode;
    reg  [4:0]            ld_idx;
    reg  [COORD_W-1:0]    ld_x;
    reg  [COORD_W-1:0]    ld_y;
    reg  [VAL_W-1:0]      ld_val;
    reg                   eval_en;
    wire                  out_valid;
    reg  [4:0]            rd_target;
    wire [SUM_W_W-1:0]    rd_sum_w;
    wire [SUM_WV_W-1:0]   rd_sum_wv;
    wire [4:0]            best_target;
    wire [SUM_WV_W-1:0]   best_sum_wv;
    wire [SUM_WV_W-1:0]   field_xor;

    kriging_interp #(
        .N_TARGETS  (N_TARGETS),
        .N_STATIONS (N_STATIONS),
        .COORD_W    (COORD_W),
        .VAL_W      (VAL_W),
        .WT_W       (WT_W)
    ) dut (
        .clk         (clk),
        .rst         (rst),
        .ld_we       (ld_we),
        .ld_mode     (ld_mode),
        .ld_idx      (ld_idx),
        .ld_x        (ld_x),
        .ld_y        (ld_y),
        .ld_val      (ld_val),
        .eval_en     (eval_en),
        .out_valid   (out_valid),
        .rd_target   (rd_target),
        .rd_sum_w    (rd_sum_w),
        .rd_sum_wv   (rd_sum_wv),
        .best_target (best_target),
        .best_sum_wv (best_sum_wv),
        .field_xor   (field_xor)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Golden reference state
    integer g_tx [0:N_TARGETS-1];
    integer g_ty [0:N_TARGETS-1];
    integer g_sx [0:N_STATIONS-1];
    integer g_sy [0:N_STATIONS-1];
    integer g_sv [0:N_STATIONS-1];
    integer g_range2;
    integer g_sill;

    integer exp_sum_w  [0:N_TARGETS-1];
    integer exp_sum_wv [0:N_TARGETS-1];
    integer exp_best_idx;
    integer exp_best_val;
    integer exp_field_xor;

    integer errors;
    integer seed;

    task compute_golden;
        integer t, s;
        integer dx, dy, h2, h2_q, w;
        integer sw, swv;
        begin
            exp_best_idx  = 0;
            exp_best_val  = -1;
            exp_field_xor = 0;
            for (t = 0; t < N_TARGETS; t = t + 1) begin
                sw  = 0;
                swv = 0;
                for (s = 0; s < N_STATIONS; s = s + 1) begin
                    // 6-bit signed periodic displacement in [-32, +31]
                    dx = (g_tx[t] - g_sx[s]) & 63;
                    if (dx >= 32) dx = dx - 64;
                    dy = (g_ty[t] - g_sy[s]) & 63;
                    if (dy >= 32) dy = dy - 64;

                    h2   = dx * dx + dy * dy;
                    h2_q = h2 / 16;

                    if (h2 == 0)
                        w = g_sill;
                    else if (h2_q < g_range2)
                        w = g_range2 - h2_q;
                    else
                        w = 0;

                    sw  = sw  + w;
                    swv = swv + w * g_sv[s];
                end
                exp_sum_w[t]  = sw;
                exp_sum_wv[t] = swv;
                exp_field_xor = exp_field_xor ^ swv ^ sw;
                if (swv > exp_best_val) begin
                    exp_best_val = swv;
                    exp_best_idx = t;
                end
            end
        end
    endtask

    task do_reset;
        integer i;
        begin
            rst       = 1'b1;
            ld_we     = 1'b0;
            ld_mode   = 2'd0;
            ld_idx    = 5'd0;
            ld_x      = 6'd0;
            ld_y      = 6'd0;
            ld_val    = 6'd0;
            eval_en   = 1'b0;
            rd_target = 5'd0;
            for (i = 0; i < N_TARGETS; i = i + 1) begin
                g_tx[i] = 0;
                g_ty[i] = 0;
            end
            for (i = 0; i < N_STATIONS; i = i + 1) begin
                g_sx[i] = 0;
                g_sy[i] = 0;
                g_sv[i] = 0;
            end
            g_range2 = 0;
            g_sill   = 0;
            repeat (3) @(posedge clk);
            #1;
            rst = 1'b0;
        end
    endtask

    task load_target;
        input integer idx;
        input integer x;
        input integer y;
        begin
            @(negedge clk);
            ld_we   = 1'b1;
            ld_mode = 2'd0;
            ld_idx  = idx[4:0];
            ld_x    = x[5:0];
            ld_y    = y[5:0];
            ld_val  = 6'd0;
            @(posedge clk);
            #1;
            ld_we = 1'b0;
            if (idx < N_TARGETS) begin
                g_tx[idx] = x & 63;
                g_ty[idx] = y & 63;
            end
        end
    endtask

    task load_station;
        input integer idx;
        input integer x;
        input integer y;
        input integer val;
        begin
            @(negedge clk);
            ld_we   = 1'b1;
            ld_mode = 2'd1;
            ld_idx  = idx[4:0];
            ld_x    = x[5:0];
            ld_y    = y[5:0];
            ld_val  = val[5:0];
            @(posedge clk);
            #1;
            ld_we = 1'b0;
            if (idx < N_STATIONS) begin
                g_sx[idx] = x & 63;
                g_sy[idx] = y & 63;
                g_sv[idx] = val & 63;
            end
        end
    endtask

    task update_station_val;
        input integer idx;
        input integer val;
        begin
            @(negedge clk);
            ld_we   = 1'b1;
            ld_mode = 2'd2;
            ld_idx  = idx[4:0];
            ld_x    = 6'd63; // junk coords to verify mode 2 preserves sx/sy
            ld_y    = 6'd63;
            ld_val  = val[5:0];
            @(posedge clk);
            #1;
            ld_we = 1'b0;
            if (idx < N_STATIONS) begin
                g_sv[idx] = val & 63;
            end
        end
    endtask

    task load_cfg;
        input integer r2;
        input integer sill;
        begin
            @(negedge clk);
            ld_we   = 1'b1;
            ld_mode = 2'd3;
            ld_idx  = 5'd0;
            ld_x    = r2[5:0];
            ld_y    = sill[5:0];
            ld_val  = 6'd0;
            @(posedge clk);
            #1;
            ld_we    = 1'b0;
            g_range2 = r2 & 63;
            g_sill   = sill & 63;
        end
    endtask

    task run_eval_and_check;
        input [8*32-1:0] label;
        integer t;
        begin
            compute_golden();

            // Pulse eval_en for 1 cycle
            @(negedge clk);
            eval_en = 1'b1;
            @(posedge clk);
            #1;
            eval_en = 1'b0;

            // Latency is 3 cycles from eval_en rising edge:
            // posedge 0: s1_valid <= 1 (w_reg & sval_d1 captured)
            // posedge 1: s2_valid <= 1 (w_l3 & wv_l3 captured)
            // posedge 2: out_valid <= 1 (sum_w, sum_wv, best_*, field_xor captured)
            @(posedge clk); #1;
            if (out_valid !== 1'b0) begin
                $display("FAIL [%0s]: early out_valid at cycle +1", label);
                errors = errors + 1;
            end
            @(posedge clk); #1;
            if (out_valid !== 1'b1) begin
                $display("FAIL [%0s]: expected out_valid=1 at cycle +2, got %b", label, out_valid);
                errors = errors + 1;
            end

            if (best_target !== exp_best_idx[4:0] || best_sum_wv !== exp_best_val[SUM_WV_W-1:0]) begin
                $display("FAIL [%0s]: best got (idx=%0d, val=%0d) exp (idx=%0d, val=%0d)",
                         label, best_target, best_sum_wv, exp_best_idx, exp_best_val);
                errors = errors + 1;
            end

            if (field_xor !== exp_field_xor[SUM_WV_W-1:0]) begin
                $display("FAIL [%0s]: field_xor got 0x%05x exp 0x%05x",
                         label, field_xor, exp_field_xor[SUM_WV_W-1:0]);
                errors = errors + 1;
            end

            for (t = 0; t < N_TARGETS; t = t + 1) begin
                rd_target = t[4:0];
                #1;
                if (rd_sum_w !== exp_sum_w[t][SUM_W_W-1:0] ||
                    rd_sum_wv !== exp_sum_wv[t][SUM_WV_W-1:0]) begin
                    $display("FAIL [%0s] target %0d: got (w=%0d, wv=%0d) exp (w=%0d, wv=%0d)",
                             label, t, rd_sum_w, rd_sum_wv, exp_sum_w[t], exp_sum_wv[t]);
                    errors = errors + 1;
                end
            end

            // Next cycle out_valid drops and outputs hold steady
            @(posedge clk); #1;
            if (out_valid !== 1'b0) begin
                $display("FAIL [%0s]: out_valid did not deassert", label);
                errors = errors + 1;
            end
        end
    endtask

    integer i, j, trial;
    integer stream_exp_xor  [0:3];
    integer stream_exp_best [0:3];
    integer stream_exp_bidx [0:3];
    integer stream_exp_w0   [0:3];
    integer stream_exp_wv0  [0:3];

    initial begin
        errors = 0;
        seed   = 32'h51A7_BEEF;

        // ---------------------------------------------------------------------
        // Test 1: Reset state & out-of-bounds readout check
        // ---------------------------------------------------------------------
        do_reset();
        if (out_valid !== 1'b0 || best_target !== 5'd0 ||
            best_sum_wv !== {SUM_WV_W{1'b0}} || field_xor !== {SUM_WV_W{1'b0}}) begin
            $display("FAIL [reset]: nonzero output after reset");
            errors = errors + 1;
        end
        for (i = 0; i < 32; i = i + 1) begin
            rd_target = i[4:0];
            #1;
            if (rd_sum_w !== {SUM_W_W{1'b0}} || rd_sum_wv !== {SUM_WV_W{1'b0}}) begin
                $display("FAIL [reset]: target %0d nonzero after reset", i);
                errors = errors + 1;
            end
        end

        // ---------------------------------------------------------------------
        // Test 2: Zero-lag nugget/sill discontinuity & quadratic falloff
        // ---------------------------------------------------------------------
        load_cfg(25, 50); // range2_q=25 (R=20), sill_w=50 (nugget boost +25 at h=0)
        for (i = 0; i < N_TARGETS; i = i + 1)
            load_target(i, i * 2, i);
        for (j = 0; j < N_STATIONS; j = j + 1)
            load_station(j, (j * 2) & 63, j & 63, (j * 3 + 5) & 63);
        // Out-of-bounds target write should be ignored
        load_target(24, 63, 63);
        load_target(31, 63, 63);
        run_eval_and_check("nugget_sill");

        // Out-of-bounds rd_target must return 0 even when targets hold nonzero sums
        for (i = N_TARGETS; i < 32; i = i + 1) begin
            rd_target = i[4:0];
            #1;
            if (rd_sum_w !== {SUM_W_W{1'b0}} || rd_sum_wv !== {SUM_WV_W{1'b0}}) begin
                $display("FAIL [oob_read]: rd_target=%0d returned nonzero", i);
                errors = errors + 1;
            end
        end

        // ---------------------------------------------------------------------
        // Test 3: Periodic wrap-around & antipodal (-32, -32) extreme corner
        // ---------------------------------------------------------------------
        load_cfg(63, 63);
        for (i = 0; i < N_TARGETS; i = i + 1) begin
            if (i < 8)       load_target(i, 0, 0);
            else if (i < 16) load_target(i, 63, 63);
            else             load_target(i, 32, 32);
        end
        for (j = 0; j < N_STATIONS; j = j + 1) begin
            case (j % 4)
                0: load_station(j, 63, 1, 40);   // wrap dx=+1, dy=-1 from (0,0)
                1: load_station(j, 32, 32, 63);  // antipodal dx=-32, dy=-32 -> h2=2048 -> w=0
                2: load_station(j, 0, 32, 55);   // dx=0, dy=-32 -> h2=1024 -> h2_q=64 -> w=0
                3: load_station(j, 1, 63, 27);   // wrap dx=-1, dy=+1 from (0,0)
            endcase
        end
        run_eval_and_check("periodic_antipodal");

        // ---------------------------------------------------------------------
        // Test 4: Maximum accumulation corner (all 32 stations at target, max val/sill)
        // Verifies no overflow: sum_w = 32*63 = 2016, sum_wv = 32*63*63 = 127008
        // ---------------------------------------------------------------------
        load_cfg(63, 63);
        for (i = 0; i < N_TARGETS; i = i + 1)
            load_target(i, 17, 42);
        for (j = 0; j < N_STATIONS; j = j + 1)
            load_station(j, 17, 42, 63);
        run_eval_and_check("max_saturation");
        if (best_target !== 5'd0 || best_sum_wv !== 17'd127008) begin
            $display("FAIL [max_saturation]: tie-break/max got (idx=%0d, val=%0d)",
                     best_target, best_sum_wv);
            errors = errors + 1;
        end

        // ---------------------------------------------------------------------
        // Test 5: Exact range cutoff boundary (range2_q = 0, range2_q = 1)
        // ---------------------------------------------------------------------
        load_cfg(0, 0);
        run_eval_and_check("zero_range_sill");

        load_cfg(1, 10);
        for (i = 0; i < N_TARGETS; i = i + 1)
            load_target(i, 10, 10);
        for (j = 0; j < N_STATIONS; j = j + 1) begin
            // h2 = 0 (at origin -> sill=10), h2=15 (h2_q=0 -> w=1), h2=16 (h2_q=1 -> w=0)
            if (j < 8)       load_station(j, 10, 10, 20);
            else if (j < 16) load_station(j, 13, 12, 30); // dx=3, dy=2 -> h2=13 -> h2_q=0 -> w=1
            else if (j < 24) load_station(j, 14, 10, 40); // dx=4, dy=0 -> h2=16 -> h2_q=1 -> w=0
            else             load_station(j, 13, 13, 50); // dx=3, dy=3 -> h2=18 -> h2_q=1 -> w=0
        end
        run_eval_and_check("cutoff_boundary");

        // ---------------------------------------------------------------------
        // Test 6: Fast station-value-only update (ld_mode == 2) + hold check
        // ---------------------------------------------------------------------
        load_cfg(40, 60);
        for (j = 0; j < N_STATIONS; j = j + 1)
            update_station_val(j, (j * 5 + 1) & 63);
        run_eval_and_check("fast_val_update");

        // Wait 4 idle cycles and verify outputs hold unchanged
        rd_target = 5'd0;
        repeat (4) @(posedge clk);
        #1;
        if (rd_sum_w !== exp_sum_w[0][SUM_W_W-1:0] ||
            rd_sum_wv !== exp_sum_wv[0][SUM_WV_W-1:0] ||
            field_xor !== exp_field_xor[SUM_WV_W-1:0]) begin
            $display("FAIL [hold]: outputs changed while idle");
            errors = errors + 1;
        end

        // ---------------------------------------------------------------------
        // Test 7: Back-to-back streaming pipeline (4 consecutive eval_en cycles
        // with station 0 value updated every cycle -> tests sval_d1 alignment)
        // ---------------------------------------------------------------------
        load_cfg(36, 48);
        for (i = 0; i < N_TARGETS; i = i + 1)
            load_target(i, (i * 5) & 63, (i * 3) & 63);
        for (j = 0; j < N_STATIONS; j = j + 1)
            load_station(j, (j * 2) & 63, (j * 7) & 63, (j + 10) & 63);

        // Precompute expected outputs for 4 consecutive cycles:
        // Note: on cycle c, ld_we updates sval_r at posedge c, so sval_r captured into
        // sval_d1_r on posedge c is the value from BEFORE cycle c's write; let's drive
        // update_station_val BEFORE eval_en cycle 0, and during cycles 0..3 update for next cycle.
        for (i = 0; i < 4; i = i + 1) begin
            compute_golden();
            stream_exp_xor[i]  = exp_field_xor;
            stream_exp_best[i] = exp_best_val;
            stream_exp_bidx[i] = exp_best_idx;
            stream_exp_w0[i]   = exp_sum_w[0];
            stream_exp_wv0[i]  = exp_sum_wv[0];

            @(negedge clk);
            eval_en = 1'b1;
            // Simultaneously write new value to station 0 for NEXT cycle
            ld_we   = 1'b1;
            ld_mode = 2'd2;
            ld_idx  = 5'd0;
            ld_val  = (6'd15 + i * 12) & 63;
            @(posedge clk);
            #1;
            g_sv[0] = (15 + i * 12) & 63;

            // Check outputs once pipeline fills (after cycle 2 -> result of i=0, cycle 3 -> i=1)
            if (i >= 2) begin
                rd_target = 5'd0;
                #1;
                if (out_valid !== 1'b1 ||
                    field_xor !== stream_exp_xor[i-2][SUM_WV_W-1:0] ||
                    best_target !== stream_exp_bidx[i-2][4:0] ||
                    best_sum_wv !== stream_exp_best[i-2][SUM_WV_W-1:0] ||
                    rd_sum_w !== stream_exp_w0[i-2][SUM_W_W-1:0] ||
                    rd_sum_wv !== stream_exp_wv0[i-2][SUM_WV_W-1:0]) begin
                    $display("FAIL [stream %0d]: valid=%b xor=0x%05x(exp 0x%05x) best=(%0d,%0d) exp=(%0d,%0d)",
                             i-2, out_valid, field_xor, stream_exp_xor[i-2][SUM_WV_W-1:0],
                             best_target, best_sum_wv, stream_exp_bidx[i-2], stream_exp_best[i-2]);
                    errors = errors + 1;
                end
            end
        end

        @(negedge clk);
        eval_en = 1'b0;
        ld_we   = 1'b0;

        // Drain final 2 streaming results (i=2 and i=3)
        for (i = 2; i < 4; i = i + 1) begin
            @(posedge clk);
            #1;
            rd_target = 5'd0;
            #1;
            if (out_valid !== 1'b1 ||
                field_xor !== stream_exp_xor[i][SUM_WV_W-1:0] ||
                best_target !== stream_exp_bidx[i][4:0] ||
                best_sum_wv !== stream_exp_best[i][SUM_WV_W-1:0] ||
                rd_sum_w !== stream_exp_w0[i][SUM_W_W-1:0] ||
                rd_sum_wv !== stream_exp_wv0[i][SUM_WV_W-1:0]) begin
                $display("FAIL [stream_drain %0d]: valid=%b xor=0x%05x(exp 0x%05x)",
                         i, out_valid, field_xor, stream_exp_xor[i][SUM_WV_W-1:0]);
                errors = errors + 1;
            end
        end

        @(posedge clk);
        #1;
        if (out_valid !== 1'b0) begin
            $display("FAIL [stream_end]: out_valid stuck high");
            errors = errors + 1;
        end

        // ---------------------------------------------------------------------
        // Test 8: 25 randomized geostatistical spatial fields
        // ---------------------------------------------------------------------
        for (trial = 0; trial < 25; trial = trial + 1) begin
            load_cfg($random(seed) & 63, $random(seed) & 63);
            for (i = 0; i < N_TARGETS; i = i + 1)
                load_target(i, $random(seed) & 63, $random(seed) & 63);
            for (j = 0; j < N_STATIONS; j = j + 1)
                load_station(j, $random(seed) & 63, $random(seed) & 63, $random(seed) & 63);
            run_eval_and_check("rand_trial");
        end

        if (errors == 0)
            $display("PASS");
        else
            $display("FAIL: %0d errors", errors);

        $finish;
    end

endmodule
