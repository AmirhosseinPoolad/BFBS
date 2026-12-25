`timescale 1ns/1ps

module tb_ocean_acoust_tomo;
    localparam N_RAY      = 4;
    localparam RAY_W      = 2;
    localparam N_TAPS     = 8;
    localparam LOG_TAPS   = 3;
    localparam W          = 6;
    localparam PROF_DEPTH = 16;
    localparam ADDR_W     = 4;
    localparam CORR_W     = 2 * W + LOG_TAPS;

    reg                        clk;
    reg                        rst;
    reg                        gf_shift_en;
    reg  [W-1:0]               gf_tap_data;
    reg                        gf_commit;
    reg  [RAY_W-1:0]           gf_ray;
    reg  [ADDR_W-1:0]          gf_addr;
    reg                        hyd_we;
    reg  [LOG_TAPS-1:0]        hyd_tap;
    reg  [W-1:0]               hyd_data;
    reg                        start;
    reg  [ADDR_W:0]            n_prof;
    wire                       busy;
    wire                       done;
    reg  [RAY_W-1:0]           rd_ray;
    wire signed [CORR_W-1:0]   rd_best_corr;
    wire [ADDR_W-1:0]          rd_best_prof;

    ocean_acoust_tomo #(
        .N_RAY      (N_RAY),
        .N_TAPS     (N_TAPS),
        .LOG_TAPS   (LOG_TAPS),
        .W          (W),
        .PROF_DEPTH (PROF_DEPTH),
        .ADDR_W     (ADDR_W)
    ) dut (
        .clk          (clk),
        .rst          (rst),
        .gf_shift_en  (gf_shift_en),
        .gf_tap_data  (gf_tap_data),
        .gf_commit    (gf_commit),
        .gf_ray       (gf_ray),
        .gf_addr      (gf_addr),
        .hyd_we       (hyd_we),
        .hyd_tap      (hyd_tap),
        .hyd_data     (hyd_data),
        .start        (start),
        .n_prof       (n_prof),
        .busy         (busy),
        .done         (done),
        .rd_ray       (rd_ray),
        .rd_best_corr (rd_best_corr),
        .rd_best_prof (rd_best_prof)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Golden reference storage: signed 6-bit waveform taps (-32..+31)
    reg signed [W-1:0] ref_gf  [0:N_RAY-1][0:PROF_DEPTH-1][0:N_TAPS-1];
    reg signed [W-1:0] ref_hyd [0:N_TAPS-1];

    integer errors;
    integer seed;

    task load_gf_profile;
        input integer ray;
        input integer addr;
        integer t;
        begin
            for (t = 0; t < N_TAPS; t = t + 1) begin
                @(negedge clk);
                gf_shift_en = 1'b1;
                gf_tap_data = ref_gf[ray][addr][t];
            end
            @(negedge clk);
            gf_shift_en = 1'b0;
            gf_commit   = 1'b1;
            gf_ray      = ray[RAY_W-1:0];
            gf_addr     = addr[ADDR_W-1:0];
            @(negedge clk);
            gf_commit   = 1'b0;
        end
    endtask

    task load_hydrophone;
        integer t;
        begin
            for (t = 0; t < N_TAPS; t = t + 1) begin
                @(negedge clk);
                hyd_we   = 1'b1;
                hyd_tap  = t[LOG_TAPS-1:0];
                hyd_data = ref_hyd[t];
            end
            @(negedge clk);
            hyd_we = 1'b0;
        end
    endtask

    task run_scan_and_check;
        input integer count;
        input [8*32-1:0] label;
        integer r, a, t;
        integer dot, best_c, best_p;
        integer guard;
        begin
            @(negedge clk);
            n_prof = count[ADDR_W:0];
            start  = 1'b1;
            @(negedge clk);
            start  = 1'b0;

            guard = 0;
            while (!done && guard < 1000) begin
                @(posedge clk);
                #1;
                guard = guard + 1;
            end
            if (!done) begin
                $display("FAIL [%0s]: timeout waiting for done", label);
                errors = errors + 1;
            end
            if (busy !== 1'b0) begin
                $display("FAIL [%0s]: busy still high when done asserted", label);
                errors = errors + 1;
            end

            for (r = 0; r < N_RAY; r = r + 1) begin
                if (count == 0) begin
                    best_c = -(1 << (CORR_W - 1));
                    best_p = 0;
                end else begin
                    best_c = 0;
                    best_p = 0;
                    for (a = 0; a < count; a = a + 1) begin
                        dot = 0;
                        for (t = 0; t < N_TAPS; t = t + 1) begin
                            dot = dot + ($signed(ref_hyd[t]) * $signed(ref_gf[r][a][t]));
                        end
                        if (a == 0 || dot > best_c) begin
                            best_c = dot;
                            best_p = a;
                        end
                    end
                end

                // Drive rd_ray and wait 2 clock edges for 2-stage pipelined readout
                @(negedge clk);
                rd_ray = r[RAY_W-1:0];
                @(posedge clk);
                @(posedge clk);
                #1;

                if ($signed(rd_best_corr) !== best_c || rd_best_prof !== best_p[ADDR_W-1:0]) begin
                    $display("FAIL [%0s] ray=%0d: got corr=%0d prof=%0d, expected corr=%0d prof=%0d",
                             label, r, $signed(rd_best_corr), rd_best_prof, best_c, best_p);
                    errors = errors + 1;
                end
            end
        end
    endtask

    integer r, a, t, trial;
    integer rval;
    integer scan_cnt;

    initial begin
        errors      = 0;
        seed        = 32'h2468ACE1;
        rst         = 1'b1;
        gf_shift_en = 1'b0;
        gf_tap_data = 6'd0;
        gf_commit   = 1'b0;
        gf_ray      = 0;
        gf_addr     = 0;
        hyd_we      = 1'b0;
        hyd_tap     = 0;
        hyd_data    = 6'd0;
        start       = 1'b0;
        n_prof      = 0;
        rd_ray      = 0;

        repeat (3) @(posedge clk);
        @(negedge clk);
        rst = 1'b0;

        // -----------------------------------------------------------------
        // Test 1: Directed cases across all 4 ray engines (n_prof = 16):
        //   Ray 0: exact-match profile at addr 9 (all +25 * +25 = +5000)
        //   Ray 1: anti-correlated all-negative profiles (best least-negative at addr 12)
        //   Ray 2: tie-breaking across addrs 4, 8, 13 -> must pick lowest ID = 4
        //   Ray 3: mixed extreme negative vs positive peak at addr 15
        // -----------------------------------------------------------------
        for (t = 0; t < N_TAPS; t = t + 1)
            ref_hyd[t] = 6'sd25;

        // Ray 0: exact match at addr 9
        for (a = 0; a < PROF_DEPTH; a = a + 1) begin
            for (t = 0; t < N_TAPS; t = t + 1) begin
                if (a == 9)
                    ref_gf[0][a][t] = 6'sd25;
                else
                    ref_gf[0][a][t] = ((a * 5 + t * 3) % 35) - 18;
            end
        end

        // Ray 1: strictly negative Green's functions -> all correlations negative
        // Best should be addr 12 with -1 per tap (-200 total)
        for (a = 0; a < PROF_DEPTH; a = a + 1) begin
            for (t = 0; t < N_TAPS; t = t + 1) begin
                if (a == 12)
                    ref_gf[1][a][t] = -6'sd1;
                else
                    ref_gf[1][a][t] = -6'sd5 - ((a + t) % 20);
            end
        end

        // Ray 2: exact ties at addrs 4, 8, 13 -> must pick prof 4
        for (a = 0; a < PROF_DEPTH; a = a + 1) begin
            for (t = 0; t < N_TAPS; t = t + 1) begin
                if (a == 4 || a == 8 || a == 13)
                    ref_gf[2][a][t] = 6'sd19;
                else
                    ref_gf[2][a][t] = 6'sd3;
            end
        end

        // Ray 3: all -32 except addr 15 with +31
        for (a = 0; a < PROF_DEPTH; a = a + 1) begin
            for (t = 0; t < N_TAPS; t = t + 1) begin
                if (a == 15)
                    ref_gf[3][a][t] = 6'sd31;
                else
                    ref_gf[3][a][t] = -6'sd32;
            end
        end

        for (r = 0; r < N_RAY; r = r + 1)
            for (a = 0; a < PROF_DEPTH; a = a + 1)
                load_gf_profile(r, a);

        load_hydrophone();
        run_scan_and_check(PROF_DEPTH, "directed_full_16");

        // -----------------------------------------------------------------
        // Test 2: Extreme -32 * -32 corner (+1024 per tap = +8192) and
        //         -32 * +31 (-992 per tap = -7936) with tie-breaking
        // -----------------------------------------------------------------
        for (t = 0; t < N_TAPS; t = t + 1)
            ref_hyd[t] = -6'sd32;

        for (t = 0; t < N_TAPS; t = t + 1) begin
            ref_gf[0][0][t] =  6'sd31;  // -7936
            ref_gf[0][1][t] = -6'sd32;  // +8192 (max possible 8-tap 6x6 signed dot)
            ref_gf[1][0][t] =  6'sd31;  // -7936
            ref_gf[1][1][t] =  6'sd31;  // tie at -7936 -> must pick prof 0
            ref_gf[2][0][t] = -6'sd32;  // +8192
            ref_gf[2][1][t] = -6'sd32;  // tie at +8192 -> must pick prof 0
            ref_gf[3][0][t] =  6'sd0;   // 0
            ref_gf[3][1][t] =  6'sd31;  // -7936 -> must pick prof 0 (0 > -7936)
        end
        for (r = 0; r < N_RAY; r = r + 1) begin
            load_gf_profile(r, 0);
            load_gf_profile(r, 1);
        end
        load_hydrophone();
        run_scan_and_check(2, "extreme_32x32_n2");

        // -----------------------------------------------------------------
        // Test 3: Partial / boundary scan counts (n_prof = 1, 0, 16)
        // -----------------------------------------------------------------
        run_scan_and_check(1, "partial_n1");
        run_scan_and_check(0, "empty_n0");
        run_scan_and_check(PROF_DEPTH, "extreme_full_16");

        // -----------------------------------------------------------------
        // Test 4: 15 random trials across all 4 ray engines
        // -----------------------------------------------------------------
        for (trial = 0; trial < 15; trial = trial + 1) begin
            for (r = 0; r < N_RAY; r = r + 1) begin
                for (a = 0; a < PROF_DEPTH; a = a + 1) begin
                    for (t = 0; t < N_TAPS; t = t + 1) begin
                        rval = $random(seed);
                        ref_gf[r][a][t] = rval[W-1:0];
                    end
                    load_gf_profile(r, a);
                end
            end
            for (t = 0; t < N_TAPS; t = t + 1) begin
                rval = $random(seed);
                ref_hyd[t] = rval[W-1:0];
            end
            load_hydrophone();

            if (trial % 3 == 0)
                scan_cnt = PROF_DEPTH;
            else if (trial % 3 == 1)
                scan_cnt = 1 + (trial % (PROF_DEPTH - 1));
            else
                scan_cnt = PROF_DEPTH - (trial % 5);

            run_scan_and_check(scan_cnt, "random_trial");
        end

        if (errors == 0)
            $display("PASS");
        else
            $display("FAIL: %0d errors", errors);

        $finish;
    end
endmodule
