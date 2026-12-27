`timescale 1ns/1ps

module tb_fmri_glm_map;
    localparam integer N_SLICES  = 4;
    localparam integer SLICE_W   = 2;
    localparam integer N_TR      = 8;
    localparam integer LOG_TR    = 3;
    localparam integer N_REG     = 4;
    localparam integer REG_W     = 2;
    localparam integer W         = 8;
    localparam integer ACT_W     = 8;
    localparam integer VOX_DEPTH = 16;
    localparam integer ADDR_W    = 4;
    localparam integer CONT_W    = 2*W + LOG_TR + 3; // 22 bits signed

    reg                        clk = 1'b0;
    reg                        rst = 1'b1;

    reg  [W-1:0]               data_in = 8'd0;
    reg                        bold_shift_en = 1'b0;
    reg                        bold_commit   = 1'b0;
    reg  [SLICE_W-1:0]         wr_slice      = {SLICE_W{1'b0}};
    reg  [ADDR_W-1:0]          wr_addr       = {ADDR_W{1'b0}};

    reg                        reg_we        = 1'b0;
    reg  [REG_W-1:0]           reg_sel       = {REG_W{1'b0}};
    reg  [LOG_TR-1:0]          reg_tr        = {LOG_TR{1'b0}};

    reg                        cfg_we        = 1'b0;
    reg  [1:0]                 cfg_addr      = 2'd0;

    reg                        start         = 1'b0;
    reg  [ADDR_W:0]            n_voxels      = {(ADDR_W+1){1'b0}};
    wire                       busy;
    wire                       done;

    reg  [SLICE_W-1:0]         rd_slice      = {SLICE_W{1'b0}};
    reg  [ADDR_W-1:0]          rd_addr       = {ADDR_W{1'b0}};
    wire signed [ACT_W-1:0]    rd_act_val;
    wire signed [CONT_W-1:0]   rd_peak_val;
    wire [ADDR_W-1:0]          rd_peak_voxel;
    wire [ADDR_W:0]            rd_active_cnt;
    wire                       any_active;

    fmri_glm_map #(
        .N_SLICES  (N_SLICES),
        .SLICE_W   (SLICE_W),
        .N_TR      (N_TR),
        .LOG_TR    (LOG_TR),
        .N_REG     (N_REG),
        .REG_W     (REG_W),
        .W         (W),
        .ACT_W     (ACT_W),
        .VOX_DEPTH (VOX_DEPTH),
        .ADDR_W    (ADDR_W)
    ) dut (
        .clk           (clk),
        .rst           (rst),
        .data_in       (data_in),
        .bold_shift_en (bold_shift_en),
        .bold_commit   (bold_commit),
        .wr_slice      (wr_slice),
        .wr_addr       (wr_addr),
        .reg_we        (reg_we),
        .reg_sel       (reg_sel),
        .reg_tr        (reg_tr),
        .cfg_we        (cfg_we),
        .cfg_addr      (cfg_addr),
        .start         (start),
        .n_voxels      (n_voxels),
        .busy          (busy),
        .done          (done),
        .rd_slice      (rd_slice),
        .rd_addr       (rd_addr),
        .rd_act_val    (rd_act_val),
        .rd_peak_val   (rd_peak_val),
        .rd_peak_voxel (rd_peak_voxel),
        .rd_active_cnt (rd_active_cnt),
        .any_active    (any_active)
    );

    always #5 clk = ~clk;

    // Golden software model state
    integer bold_ref   [0:N_SLICES-1][0:VOX_DEPTH-1][0:N_TR-1];
    integer hrf_ref    [0:N_REG-1][0:N_TR-1];
    reg [2:0] c_ref    [0:N_REG-1];
    integer qshift_ref;
    integer thresh_ref;

    integer exp_act    [0:N_SLICES-1][0:VOX_DEPTH-1];
    integer exp_pval   [0:N_SLICES-1];
    integer exp_pvox   [0:N_SLICES-1];
    integer exp_acnt   [0:N_SLICES-1];
    integer exp_any;

    integer errors = 0;
    integer seed   = 32'h1357_9BDF;

    // Helper: floor-divide by 2 (matches two's complement >>> 1)
    function integer asr1;
        input integer x;
        begin
            if (x >= 0)
                asr1 = x / 2;
            else
                asr1 = -((-x + 1) / 2);
        end
    endfunction

    // Helper: arithmetic right shift by k (matches two's complement >>> k)
    function integer asr_k;
        input integer x;
        input integer k;
        integer i;
        integer v;
        begin
            v = x;
            for (i = 0; i < k; i = i + 1)
                v = asr1(v);
            asr_k = v;
        end
    endfunction

    // Helper: signed 8-bit conversion from integer
    function integer to_s8;
        input integer x;
        integer m;
        begin
            m = x & 8'hFF;
            if (m >= 128)
                to_s8 = m - 256;
            else
                to_s8 = m;
        end
    endfunction

    // Helper: apply 3-bit contrast code to beta
    function integer apply_cweight;
        input integer beta;
        input [2:0] cw;
        integer mag;
        begin
            case (cw[1:0])
                2'd0: mag = 0;
                2'd1: mag = beta;
                2'd2: mag = beta * 2;
                2'd3: mag = asr1(beta);
            endcase
            if (cw[2])
                apply_cweight = -mag;
            else
                apply_cweight = mag;
        end
    endfunction

    // Task: load one voxel BOLD time series from bold_ref[sl][vx][0..N_TR-1]
    task load_voxel;
        input integer sl;
        input integer vx;
        integer t;
        begin
            for (t = 0; t < N_TR; t = t + 1) begin
                @(negedge clk);
                bold_shift_en = 1'b1;
                bold_commit   = 1'b0;
                data_in       = bold_ref[sl][vx][t][7:0];
            end
            @(negedge clk);
            bold_shift_en = 1'b0;
            bold_commit   = 1'b1;
            wr_slice      = sl[SLICE_W-1:0];
            wr_addr       = vx[ADDR_W-1:0];
            @(negedge clk);
            bold_commit   = 1'b0;
        end
    endtask

    // Task: load all HRF regressors from hrf_ref
    task load_hrf_all;
        integer r, t;
        begin
            for (r = 0; r < N_REG; r = r + 1) begin
                for (t = 0; t < N_TR; t = t + 1) begin
                    @(negedge clk);
                    reg_we  = 1'b1;
                    reg_sel = r[REG_W-1:0];
                    reg_tr  = t[LOG_TR-1:0];
                    data_in = hrf_ref[r][t][7:0];
                end
            end
            @(negedge clk);
            reg_we = 1'b0;
        end
    endtask

    // Task: program contrast weights, shift, and threshold
    task load_cfg;
        input [2:0] c0;
        input [2:0] c1;
        input [2:0] c2;
        input [2:0] c3;
        input [2:0] qsh;
        input integer th;
        begin
            c_ref[0]   = c0;
            c_ref[1]   = c1;
            c_ref[2]   = c2;
            c_ref[3]   = c3;
            qshift_ref = qsh;
            thresh_ref = to_s8(th);

            @(negedge clk);
            cfg_we   = 1'b1;
            cfg_addr = 2'd0;
            data_in  = {2'b00, c1, c0};
            @(negedge clk);
            cfg_addr = 2'd1;
            data_in  = {2'b00, c3, c2};
            @(negedge clk);
            cfg_addr = 2'd2;
            data_in  = {5'b00000, qsh};
            @(negedge clk);
            cfg_addr = 2'd3;
            data_in  = thresh_ref[7:0];
            @(negedge clk);
            cfg_we   = 1'b0;
        end
    endtask

    // Task: compute golden expected outputs for a scan of nv voxels
    task compute_golden;
        input integer nv;
        integer sl, vx, r, t;
        integer n_eff;
        integer beta, cont, shv, actv;
        integer best_v, best_id, acnt;
        begin
            n_eff = (nv > VOX_DEPTH) ? VOX_DEPTH : nv;
            exp_any = 0;

            for (sl = 0; sl < N_SLICES; sl = sl + 1) begin
                best_v  = 0;
                best_id = 0;
                acnt    = 0;

                for (vx = 0; vx < n_eff; vx = vx + 1) begin
                    cont = 0;
                    for (r = 0; r < N_REG; r = r + 1) begin
                        beta = 0;
                        for (t = 0; t < N_TR; t = t + 1) begin
                            beta = beta + bold_ref[sl][vx][t] * hrf_ref[r][t];
                        end
                        cont = cont + apply_cweight(beta, c_ref[r]);
                    end

                    if (vx == 0 || cont > best_v) begin
                        best_v  = cont;
                        best_id = vx;
                    end

                    shv = asr_k(cont, qshift_ref * 2);
                    if (shv > 127)
                        actv = 127;
                    else if (shv < -128)
                        actv = -128;
                    else
                        actv = shv;

                    exp_act[sl][vx] = actv;
                    if (actv >= thresh_ref) begin
                        acnt    = acnt + 1;
                        exp_any = 1;
                    end
                end

                exp_pval[sl] = best_v;
                exp_pvox[sl] = best_id;
                exp_acnt[sl] = acnt;
            end
        end
    endtask

    // Task: run a scan and verify every voxel activation, peak, active_cnt, any_active
    task run_and_check;
        input integer nv;
        input [8*32-1:0] label;
        integer sl, vx, n_eff, timeout_cnt;
        begin
            compute_golden(nv);
            n_eff = (nv > VOX_DEPTH) ? VOX_DEPTH : nv;

            @(negedge clk);
            n_voxels = nv[ADDR_W:0];
            start    = 1'b1;
            @(negedge clk);
            start    = 1'b0;

            timeout_cnt = 0;
            while (!done && timeout_cnt < 500) begin
                @(posedge clk);
                timeout_cnt = timeout_cnt + 1;
            end
            if (!done || busy) begin
                $display("FAIL [%0s]: scan timeout or busy still set (done=%b busy=%b)",
                         label, done, busy);
                errors = errors + 1;
            end

            // Check global any_active
            if (any_active !== exp_any[0]) begin
                $display("FAIL [%0s]: any_active got=%b exp=%0d", label, any_active, exp_any);
                errors = errors + 1;
            end

            // Verify per-slice stats and every scanned voxel's activation map entry
            for (sl = 0; sl < N_SLICES; sl = sl + 1) begin
                if (n_eff == 0) begin
                    @(negedge clk);
                    rd_slice = sl[SLICE_W-1:0];
                    rd_addr  = {ADDR_W{1'b0}};
                    repeat (3) @(posedge clk);
                    #1;
                    if (rd_peak_val !== exp_pval[sl] ||
                        rd_peak_voxel !== exp_pvox[sl] ||
                        rd_active_cnt !== exp_acnt[sl]) begin
                        $display("FAIL [%0s] slice=%0d empty scan: pval=%0d(exp %0d) pvox=%0d(exp %0d) acnt=%0d(exp %0d)",
                                 label, sl, rd_peak_val, exp_pval[sl],
                                 rd_peak_voxel, exp_pvox[sl], rd_active_cnt, exp_acnt[sl]);
                        errors = errors + 1;
                    end
                end else begin
                    for (vx = 0; vx < n_eff; vx = vx + 1) begin
                        @(negedge clk);
                        rd_slice = sl[SLICE_W-1:0];
                        rd_addr  = vx[ADDR_W-1:0];
                        repeat (3) @(posedge clk);
                        #1;
                        if (rd_act_val !== exp_act[sl][vx]) begin
                            $display("FAIL [%0s] sl=%0d vx=%0d: rd_act_val=%0d exp=%0d",
                                     label, sl, vx, rd_act_val, exp_act[sl][vx]);
                            errors = errors + 1;
                        end
                        if (vx == 0) begin
                            if (rd_peak_val !== exp_pval[sl]) begin
                                $display("FAIL [%0s] sl=%0d: rd_peak_val=%0d exp=%0d",
                                         label, sl, rd_peak_val, exp_pval[sl]);
                                errors = errors + 1;
                            end
                            if (rd_peak_voxel !== exp_pvox[sl]) begin
                                $display("FAIL [%0s] sl=%0d: rd_peak_voxel=%0d exp=%0d",
                                         label, sl, rd_peak_voxel, exp_pvox[sl]);
                                errors = errors + 1;
                            end
                            if (rd_active_cnt !== exp_acnt[sl]) begin
                                $display("FAIL [%0s] sl=%0d: rd_active_cnt=%0d exp=%0d",
                                         label, sl, rd_active_cnt, exp_acnt[sl]);
                                errors = errors + 1;
                            end
                        end
                    end
                end
            end
        end
    endtask

    integer sl, vx, r, t, trial;
    reg [2:0] rc0, rc1, rc2, rc3, rqsh;
    integer rth, rnv;

    initial begin
        // Reset
        rst = 1'b1;
        repeat (4) @(posedge clk);
        @(negedge clk);
        rst = 1'b0;

        // ---------------------------------------------------------------------
        // Test 1: Empty scan (n_voxels = 0)
        // ---------------------------------------------------------------------
        c_ref[0]   = 3'b001; // reset defaults: [+1, -1, +1, -1]
        c_ref[1]   = 3'b101;
        c_ref[2]   = 3'b001;
        c_ref[3]   = 3'b101;
        qshift_ref = 4;
        thresh_ref = 32;
        run_and_check(0, "empty_scan");

        // ---------------------------------------------------------------------
        // Test 2: Canonical HRF activation, tie-breaking (lowest voxel ID wins),
        //         positive/negative saturation, and reset-default config
        // ---------------------------------------------------------------------
        for (t = 0; t < N_TR; t = t + 1) begin
            // Synthetic canonical HRF shapes across 4 regressors
            hrf_ref[0][t] = (t >= 2 && t <= 5) ? 64 : -16;   // Task A HRF
            hrf_ref[1][t] = (t >= 4 && t <= 7) ? 48 : -12;   // Task B HRF
            hrf_ref[2][t] = (t == 2 || t == 3) ? 32 : -8;    // Temporal deriv
            hrf_ref[3][t] = 16;                              // Baseline drift
        end
        load_hrf_all();

        for (sl = 0; sl < N_SLICES; sl = sl + 1) begin
            for (vx = 0; vx < VOX_DEPTH; vx = vx + 1) begin
                for (t = 0; t < N_TR; t = t + 1) begin
                    if (sl == 0 && (vx == 3 || vx == 7))
                        // Exact tie on slice 0 at voxels 3 and 7 -> voxel 3 must win
                        bold_ref[sl][vx][t] = (t >= 2 && t <= 5) ? 80 : -20;
                    else if (sl == 1 && vx == 5)
                        // Huge positive saturation (+127)
                        bold_ref[sl][vx][t] = (t >= 2 && t <= 5) ? 127 : -128;
                    else if (sl == 2)
                        // All-negative slice (tests negative peak tracking)
                        bold_ref[sl][vx][t] = (t >= 2 && t <= 5) ? -(20 + vx * 5) : 15;
                    else
                        bold_ref[sl][vx][t] = to_s8((sl * 19 + vx * 7 + t * 13) - 64);
                end
                load_voxel(sl, vx);
            end
        end
        run_and_check(VOX_DEPTH, "hrf_default_tie_sat");

        // ---------------------------------------------------------------------
        // Test 3: Extreme -128 * -128 signed corner & 2x / -2x / 0.5x / -0.5x
        //         contrast weights + 1-voxel scan
        // ---------------------------------------------------------------------
        for (r = 0; r < N_REG; r = r + 1) begin
            for (t = 0; t < N_TR; t = t + 1) begin
                hrf_ref[r][t] = (r == 0 || r == 2) ? -128 : 127;
            end
        end
        load_hrf_all();
        for (sl = 0; sl < N_SLICES; sl = sl + 1) begin
            for (t = 0; t < N_TR; t = t + 1) begin
                bold_ref[sl][0][t] = (sl[0]) ? 127 : -128;
            end
            load_voxel(sl, 0);
        end
        // c = [+2, -2, +0.5, -0.5], shift = 10 (qsh=5), thresh = -10
        load_cfg(3'b010, 3'b110, 3'b011, 3'b111, 3'd5, -10);
        run_and_check(1, "extreme_corner_1vox");

        // ---------------------------------------------------------------------
        // Test 4: High threshold (no active voxels -> any_active must be 0)
        //         and clamped n_voxels > VOX_DEPTH
        // ---------------------------------------------------------------------
        // c = [0, -1, 0, -1], shift = 14 (qsh=7), thresh = +127
        load_cfg(3'b000, 3'b101, 3'b000, 3'b101, 3'd7, 127);
        run_and_check(VOX_DEPTH + 5, "no_active_clamped_nv");

        // ---------------------------------------------------------------------
        // Test 5: 15 randomized full-volume trials covering all contrast codes,
        //         all quantization shifts (0..7), thresholds, and voxel counts
        // ---------------------------------------------------------------------
        for (trial = 0; trial < 15; trial = trial + 1) begin
            for (r = 0; r < N_REG; r = r + 1) begin
                for (t = 0; t < N_TR; t = t + 1) begin
                    hrf_ref[r][t] = to_s8($random(seed));
                end
            end
            load_hrf_all();

            rnv = 1 + ($unsigned($random(seed)) % VOX_DEPTH);
            for (sl = 0; sl < N_SLICES; sl = sl + 1) begin
                for (vx = 0; vx < rnv; vx = vx + 1) begin
                    for (t = 0; t < N_TR; t = t + 1) begin
                        bold_ref[sl][vx][t] = to_s8($random(seed));
                    end
                    load_voxel(sl, vx);
                end
            end

            rc0  = $random(seed);
            rc1  = $random(seed);
            rc2  = $random(seed);
            rc3  = $random(seed);
            rqsh = trial[2:0]; // cycle through all 8 shift settings
            rth  = to_s8($random(seed));
            load_cfg(rc0, rc1, rc2, rc3, rqsh, rth);

            run_and_check(rnv, "random_trial");
        end

        if (errors == 0) begin
            $display("PASS");
        end else begin
            $display("FAIL: %0d errors", errors);
        end
        $finish;
    end
endmodule
