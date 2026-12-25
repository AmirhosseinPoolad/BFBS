`timescale 1ns/1ps

module tb_drug_dock_score;
    localparam integer N_POCK     = 4;
    localparam integer POCK_W     = 9;
    localparam integer N_FEAT     = 8;
    localparam integer LOG_FEAT   = 3;
    localparam integer W          = 8;
    localparam integer POSE_DEPTH = 16;
    localparam integer ADDR_W     = 4;
    localparam integer SCORE_W    = 2 * W + LOG_FEAT; // 19

    reg                        clk;
    reg                        rst;
    reg  [W-1:0]               feat_data;
    reg                        grid_shift_en;
    reg                        grid_commit;
    reg  [POCK_W-1:0]          grid_pock;
    reg  [ADDR_W-1:0]          grid_addr;
    reg                        lig_we;
    reg  [LOG_FEAT-1:0]        lig_feat;
    reg                        start;
    reg  [ADDR_W:0]            n_poses;
    wire                       busy;
    wire                       done;
    reg  [POCK_W-1:0]          rd_pock;
    wire signed [SCORE_W-1:0]  rd_best_score;
    wire [ADDR_W-1:0]          rd_best_id;
    wire                       rd_has_valid;

    drug_dock_score #(
        .N_POCK     (N_POCK),
        .POCK_W     (POCK_W),
        .N_FEAT     (N_FEAT),
        .LOG_FEAT   (LOG_FEAT),
        .W          (W),
        .POSE_DEPTH (POSE_DEPTH),
        .ADDR_W     (ADDR_W)
    ) dut (
        .clk           (clk),
        .rst           (rst),
        .feat_data     (feat_data),
        .grid_shift_en (grid_shift_en),
        .grid_commit   (grid_commit),
        .grid_pock     (grid_pock),
        .grid_addr     (grid_addr),
        .lig_we        (lig_we),
        .lig_feat      (lig_feat),
        .start         (start),
        .n_poses       (n_poses),
        .busy          (busy),
        .done          (done),
        .rd_pock       (rd_pock),
        .rd_best_score (rd_best_score),
        .rd_best_id    (rd_best_id),
        .rd_has_valid  (rd_has_valid)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Golden reference storage
    reg signed [W-1:0] ref_grid [0:N_POCK-1][0:POSE_DEPTH-1][0:N_FEAT-1];
    reg signed [W-1:0] ref_lig  [0:N_FEAT-1];

    integer errors;
    integer seed;

    task automatic load_pose;
        input integer pock;
        input integer addr;
        integer f;
        begin
            for (f = 0; f < N_FEAT; f = f + 1) begin
                @(negedge clk);
                feat_data     = ref_grid[pock][addr][f];
                grid_shift_en = 1'b1;
                grid_commit   = 1'b0;
            end
            @(negedge clk);
            grid_shift_en = 1'b0;
            grid_commit   = 1'b1;
            grid_pock     = pock[POCK_W-1:0];
            grid_addr     = addr[ADDR_W-1:0];
            @(negedge clk);
            grid_commit   = 1'b0;
        end
    endtask

    task automatic load_ligand;
        integer f;
        begin
            for (f = 0; f < N_FEAT; f = f + 1) begin
                @(negedge clk);
                lig_we    = 1'b1;
                lig_feat  = f[LOG_FEAT-1:0];
                feat_data = ref_lig[f];
            end
            @(negedge clk);
            lig_we = 1'b0;
        end
    endtask

    task automatic run_and_check;
        input integer num_poses;
        input [8*32-1:0] tag;
        integer p, a, f;
        integer exp_valid;
        integer exp_score;
        integer exp_id;
        integer pose_sum;
        integer pose_clash;
        integer timeout;
        begin
            @(negedge clk);
            n_poses = num_poses[ADDR_W:0];
            start   = 1'b1;
            @(negedge clk);
            start   = 1'b0;

            timeout = 0;
            while (!done && timeout < 500) begin
                @(posedge clk);
                #1;
                timeout = timeout + 1;
            end
            if (!done) begin
                $display("FAIL [%0s]: timeout waiting for done (n_poses=%0d)", tag, num_poses);
                $finish;
            end
            if (busy !== 1'b0) begin
                $display("FAIL [%0s]: busy still high when done asserted", tag);
                errors = errors + 1;
            end

            // Verify every pocket against golden model (2-cycle readout latency)
            for (p = 0; p < N_POCK; p = p + 1) begin
                exp_valid = 0;
                exp_score = -(1 << (SCORE_W - 1));
                exp_id    = 0;

                for (a = 0; a < num_poses; a = a + 1) begin
                    pose_sum   = 0;
                    pose_clash = 0;
                    for (f = 0; f < N_FEAT; f = f + 1) begin
                        if ((ref_grid[p][a][f] == -128) && (ref_lig[f] != 0))
                            pose_clash = 1;
                        pose_sum = pose_sum + ($signed(ref_grid[p][a][f]) * $signed(ref_lig[f]));
                    end
                    if (!pose_clash) begin
                        if (!exp_valid || (pose_sum > exp_score)) begin
                            exp_valid = 1;
                            exp_score = pose_sum;
                            exp_id    = a;
                        end
                    end
                end

                @(negedge clk);
                rd_pock = p[POCK_W-1:0];
                @(posedge clk); // Stage 1 latch
                @(posedge clk); // Stage 2 latch
                #1;

                if (rd_has_valid !== exp_valid[0]) begin
                    $display("FAIL [%0s] pock=%0d: valid got=%0b exp=%0b",
                             tag, p, rd_has_valid, exp_valid[0]);
                    errors = errors + 1;
                end else if (exp_valid) begin
                    if ($signed(rd_best_score) !== exp_score || rd_best_id !== exp_id[ADDR_W-1:0]) begin
                        $display("FAIL [%0s] pock=%0d: got (score=%0d, id=%0d) exp (score=%0d, id=%0d)",
                                 tag, p, $signed(rd_best_score), rd_best_id, exp_score, exp_id);
                        errors = errors + 1;
                    end
                end
            end
        end
    endtask

    integer p, a, f, t, rval;

    initial begin
        errors        = 0;
        seed          = 32'h1357_2468;
        rst           = 1'b1;
        feat_data     = 8'd0;
        grid_shift_en = 1'b0;
        grid_commit   = 1'b0;
        grid_pock     = 0;
        grid_addr     = 0;
        lig_we        = 1'b0;
        lig_feat      = 0;
        start         = 1'b0;
        n_poses       = 0;
        rd_pock       = 0;

        for (p = 0; p < N_POCK; p = p + 1)
            for (a = 0; a < POSE_DEPTH; a = a + 1)
                for (f = 0; f < N_FEAT; f = f + 1)
                    ref_grid[p][a][f] = 8'sd0;
        for (f = 0; f < N_FEAT; f = f + 1)
            ref_lig[f] = 8'sd0;

        repeat (3) @(posedge clk);
        @(negedge clk);
        rst = 1'b0;
        @(posedge clk);

        // -----------------------------------------------------------------
        // Test 1: Directed tests covering all edge cases
        // Ligand: [10, -20, 30, 40, -50, 60, -70, 0] (note lig[7] == 0!)
        // -----------------------------------------------------------------
        ref_lig[0] =  8'sd10;
        ref_lig[1] = -8'sd20;
        ref_lig[2] =  8'sd30;
        ref_lig[3] =  8'sd40;
        ref_lig[4] = -8'sd50;
        ref_lig[5] =  8'sd60;
        ref_lig[6] = -8'sd70;
        ref_lig[7] =  8'sd0;
        load_ligand();

        // Pocket 0: normal + huge clashing pose + tie-breaking
        // Pose 0: score = 10*10 = 100
        ref_grid[0][0][0] = 8'sd10;
        // Pose 1: huge score EXCEPT feature 3 = -128 (clash with lig[3]=40) -> disqualified!
        ref_grid[0][1][0] =  8'sd127;
        ref_grid[0][1][1] = -8'sd127;
        ref_grid[0][1][2] =  8'sd127;
        ref_grid[0][1][3] = -8'sd128; // steric clash!
        ref_grid[0][1][4] = -8'sd127;
        ref_grid[0][1][5] =  8'sd127;
        ref_grid[0][1][6] = -8'sd127;
        // Pose 2: valid score = 10*5 + (-20)*(-15) = 350 -> winner
        ref_grid[0][2][0] =  8'sd5;
        ref_grid[0][2][1] = -8'sd15;
        // Pose 3: exact tie with Pose 2 (30*10 + 10*5 = 350) -> must keep Pose 2!
        ref_grid[0][3][0] =  8'sd5;
        ref_grid[0][3][2] =  8'sd10;
        // Pose 4: lower score = 200
        ref_grid[0][4][0] =  8'sd20;
        // Pose 5..7: lower or clashing
        ref_grid[0][5][5] = -8'sd128; // clash on feature 5
        ref_grid[0][6][0] = -8'sd10;
        ref_grid[0][7][6] = -8'sd128; // clash on feature 6

        // Pocket 1: ALL 8 poses clash (testing features 0..6, wrapping around)
        for (a = 0; a < 8; a = a + 1) begin
            ref_grid[1][a][0] = 8'sd100;
            ref_grid[1][a][a % 7] = -8'sd128;
        end

        // Pocket 2: ALL valid poses have NEGATIVE scores, with tie on best negative
        ref_grid[2][0][0] = -8'sd100; // -1000
        ref_grid[2][1][0] = -8'sd50;  // -500
        ref_grid[2][2][0] = -8'sd12;  // -120 -> winner (tie with pose 5)
        ref_grid[2][3][0] = -8'sd90;  // -900
        ref_grid[2][4][2] = -8'sd40;  // -1200
        ref_grid[2][5][1] =  8'sd6;   // -120 -> tie, keep pose 2
        ref_grid[2][6][5] = -8'sd127; // -7620
        ref_grid[2][7][0] = -8'sd13;  // -130

        // Pocket 3: grid[7] == -128 with lig[7] == 0 MUST NOT clash!
        ref_grid[3][0][0] =  8'sd1;
        ref_grid[3][1][2] =  8'sd100; // +3000
        ref_grid[3][1][7] = -8'sd128; // lig[7]==0 -> NOT a clash!
        ref_grid[3][2][0] =  8'sd50;  // +500
        for (a = 3; a < 8; a = a + 1)
            ref_grid[3][a][0] = -8'sd128; // clashes with lig[0]=10

        for (p = 0; p < N_POCK; p = p + 1)
            for (a = 0; a < 8; a = a + 1)
                load_pose(p, a);

        run_and_check(8, "directed_1");

        // -----------------------------------------------------------------
        // Test 2: Set lig[7] = 1 -> Pocket 3 Pose 1 now clashes!
        // -----------------------------------------------------------------
        ref_lig[7] = 8'sd1;
        load_ligand();
        run_and_check(8, "directed_clash_toggle");

        // -----------------------------------------------------------------
        // Test 3: All-zero ligand -> zero clashes even with -128 grid values
        // -----------------------------------------------------------------
        for (f = 0; f < N_FEAT; f = f + 1)
            ref_lig[f] = 8'sd0;
        load_ligand();
        run_and_check(8, "all_zero_ligand");

        // -----------------------------------------------------------------
        // Test 4: Edge-case scan lengths: n_poses = 0 and n_poses = 1
        // -----------------------------------------------------------------
        ref_lig[0] = 8'sd127;
        ref_lig[1] = -8'sd128;
        load_ligand();
        run_and_check(0, "n_poses_0");
        run_and_check(1, "n_poses_1");

        // -----------------------------------------------------------------
        // Test 5: Full POSE_DEPTH=16 randomized multi-pocket scans
        // -----------------------------------------------------------------
        for (t = 0; t < 20; t = t + 1) begin
            for (f = 0; f < N_FEAT; f = f + 1) begin
                rval = $random(seed);
                if ((rval & 7) == 0)
                    ref_lig[f] = 8'sd0; // ~12.5% zero ligand features
                else
                    ref_lig[f] = rval[7:0];
            end
            load_ligand();

            // Reload all grids every 4 trials
            if ((t % 4) == 0) begin
                for (p = 0; p < N_POCK; p = p + 1) begin
                    for (a = 0; a < POSE_DEPTH; a = a + 1) begin
                        for (f = 0; f < N_FEAT; f = f + 1) begin
                            rval = $random(seed);
                            if ((rval & 31) == 0)
                                ref_grid[p][a][f] = -8'sd128; // inject steric clashes
                            else
                                ref_grid[p][a][f] = rval[7:0];
                        end
                        load_pose(p, a);
                    end
                end
            end

            run_and_check((t == 0) ? POSE_DEPTH : ((t % POSE_DEPTH) + 1), "rand_scan");
        end

        if (errors == 0)
            $display("PASS");
        else
            $display("FAIL: %0d errors", errors);
        $finish;
    end
endmodule
