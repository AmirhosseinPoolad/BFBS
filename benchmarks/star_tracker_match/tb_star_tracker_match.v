`timescale 1ns/1ps

module tb_star_tracker_match;
    localparam N_SEC     = 4;
    localparam SEC_W     = 2;
    localparam N_FEAT    = 8;
    localparam LOG_FEAT  = 3;
    localparam W         = 6;
    localparam CAT_DEPTH = 16;
    localparam ADDR_W    = 4;
    localparam SCORE_W   = 2 * W + LOG_FEAT;
    localparam signed [SCORE_W-1:0] MIN_SCORE = {1'b1, {(SCORE_W-1){1'b0}}};

    reg                        clk;
    reg                        rst;
    reg                        cat_shift_en;
    reg  [W-1:0]               cat_feat_data;
    reg                        cat_commit;
    reg  [SEC_W-1:0]           cat_sec;
    reg  [ADDR_W-1:0]          cat_addr;
    reg                        cam_we;
    reg                        cam_sel;
    reg  [LOG_FEAT-1:0]        cam_feat;
    reg  [W-1:0]               cam_data;
    reg                        start;
    reg  [ADDR_W:0]            n_entries;
    wire                       busy;
    wire                       done;
    reg  [SEC_W-1:0]           rd_sec;
    reg                        rd_cam_sel;
    wire signed [SCORE_W-1:0]  rd_best_score;
    wire [ADDR_W-1:0]          rd_best_id;

    star_tracker_match #(
        .N_SEC     (N_SEC),
        .SEC_W     (SEC_W),
        .N_FEAT    (N_FEAT),
        .LOG_FEAT  (LOG_FEAT),
        .W         (W),
        .CAT_DEPTH (CAT_DEPTH),
        .ADDR_W    (ADDR_W)
    ) dut (
        .clk           (clk),
        .rst           (rst),
        .cat_shift_en  (cat_shift_en),
        .cat_feat_data (cat_feat_data),
        .cat_commit    (cat_commit),
        .cat_sec       (cat_sec),
        .cat_addr      (cat_addr),
        .cam_we        (cam_we),
        .cam_sel       (cam_sel),
        .cam_feat      (cam_feat),
        .cam_data      (cam_data),
        .start         (start),
        .n_entries     (n_entries),
        .busy          (busy),
        .done          (done),
        .rd_sec        (rd_sec),
        .rd_cam_sel    (rd_cam_sel),
        .rd_best_score (rd_best_score),
        .rd_best_id    (rd_best_id)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Golden reference storage
    reg signed [W-1:0] cat_ref [0:N_SEC-1][0:CAT_DEPTH-1][0:N_FEAT-1];
    reg signed [W-1:0] camA_ref [0:N_FEAT-1];
    reg signed [W-1:0] camB_ref [0:N_FEAT-1];
    reg signed [W-1:0] entry_buf [0:N_FEAT-1];

    integer errors;
    integer rng_seed;

    function signed [W-1:0] rand_w;
        input integer dummy;
        integer r;
        begin
            rng_seed = rng_seed * 1103515245 + 12345;
            r = (rng_seed >> 16) & 63; // 0..63 -> signed 6-bit -32..+31
            rand_w = r[W-1:0];
        end
    endfunction

    task load_catalog_entry;
        input integer sec;
        input integer addr;
        integer f;
        begin
            for (f = 0; f < N_FEAT; f = f + 1) begin
                cat_ref[sec][addr][f] = entry_buf[f];
                @(negedge clk);
                cat_shift_en  = 1'b1;
                cat_feat_data = entry_buf[f];
            end
            @(negedge clk);
            cat_shift_en = 1'b0;
            cat_commit   = 1'b1;
            cat_sec      = sec[SEC_W-1:0];
            cat_addr     = addr[ADDR_W-1:0];
            @(negedge clk);
            cat_commit   = 1'b0;
        end
    endtask

    task load_camera;
        input integer sel;
        integer f;
        begin
            for (f = 0; f < N_FEAT; f = f + 1) begin
                if (sel == 0)
                    camA_ref[f] = entry_buf[f];
                else
                    camB_ref[f] = entry_buf[f];
                @(negedge clk);
                cam_we   = 1'b1;
                cam_sel  = sel[0];
                cam_feat = f[LOG_FEAT-1:0];
                cam_data = entry_buf[f];
            end
            @(negedge clk);
            cam_we = 1'b0;
        end
    endtask

    task run_scan_and_check;
        input integer n_ent;
        input [255:0] label;
        integer sec, cam, e, f;
        integer dot, best_sc, best_i;
        integer timeout_cnt;
        begin
            @(negedge clk);
            n_entries = n_ent[ADDR_W:0];
            start     = 1'b1;
            @(negedge clk);
            start     = 1'b0;

            timeout_cnt = 0;
            while (!done && timeout_cnt < 500) begin
                @(posedge clk);
                #1;
                timeout_cnt = timeout_cnt + 1;
            end
            if (!done || busy) begin
                $display("FAIL [%0s]: timeout or busy=%b done=%b", label, busy, done);
                errors = errors + 1;
            end

            // Check both cameras across all sectors
            for (sec = 0; sec < N_SEC; sec = sec + 1) begin
                for (cam = 0; cam < 2; cam = cam + 1) begin
                    if (n_ent == 0) begin
                        best_sc = MIN_SCORE;
                        best_i  = 0;
                    end else begin
                        best_sc = -1000000;
                        best_i  = 0;
                        for (e = 0; e < n_ent; e = e + 1) begin
                            dot = 0;
                            for (f = 0; f < N_FEAT; f = f + 1) begin
                                if (cam == 0)
                                    dot = dot + $signed(cat_ref[sec][e][f]) * $signed(camA_ref[f]);
                                else
                                    dot = dot + $signed(cat_ref[sec][e][f]) * $signed(camB_ref[f]);
                            end
                            if (e == 0 || dot > best_sc) begin
                                best_sc = dot;
                                best_i  = e;
                            end
                        end
                    end

                    // 2-stage pipelined readout
                    @(negedge clk);
                    rd_sec     = sec[SEC_W-1:0];
                    rd_cam_sel = cam[0];
                    @(posedge clk); // Stage 1 capture
                    @(posedge clk); // Stage 2 capture
                    #1;

                    if ($signed(rd_best_score) !== best_sc || rd_best_id !== best_i[ADDR_W-1:0]) begin
                        $display("FAIL [%0s] sec=%0d cam=%0d: got (score=%0d, id=%0d), exp (score=%0d, id=%0d)",
                                 label, sec, cam, $signed(rd_best_score), rd_best_id, best_sc, best_i);
                        errors = errors + 1;
                    end
                end
            end
        end
    endtask

    integer s, a, k, trial;

    initial begin
        errors        = 0;
        rng_seed      = 32'h1357_2468;
        rst           = 1'b1;
        cat_shift_en  = 1'b0;
        cat_feat_data = {W{1'b0}};
        cat_commit    = 1'b0;
        cat_sec       = {SEC_W{1'b0}};
        cat_addr      = {ADDR_W{1'b0}};
        cam_we        = 1'b0;
        cam_sel       = 1'b0;
        cam_feat      = {LOG_FEAT{1'b0}};
        cam_data      = {W{1'b0}};
        start         = 1'b0;
        n_entries     = {(ADDR_W+1){1'b0}};
        rd_sec        = {SEC_W{1'b0}};
        rd_cam_sel    = 1'b0;

        repeat (4) @(posedge clk);
        @(negedge clk);
        rst = 1'b0;

        // ---------------------------------------------------------------------
        // Test 1: Independent Cam A & Cam B matches, lowest-ID tie-breaking,
        //         all-negative scores, and extreme (-32 * -32) corners
        // ---------------------------------------------------------------------
        for (s = 0; s < N_SEC; s = s + 1) begin
            for (a = 0; a < CAT_DEPTH; a = a + 1) begin
                for (k = 0; k < N_FEAT; k = k + 1) begin
                    if (s == 0) begin
                        // Sector 0: Extreme (-32 * -32) at entry 5 for Cam A,
                        //           positive (+31 * +31) at entry 11 for Cam B
                        if (a == 5)       entry_buf[k] = -6'sd32;
                        else if (a == 11) entry_buf[k] =  6'sd31;
                        else              entry_buf[k] =  6'sd0;
                    end else if (s == 1) begin
                        // Sector 1: Tie-breaking test (entries 3, 7, 12 tie for Cam A;
                        //           entries 2 and 9 tie for Cam B)
                        if (a == 3 || a == 7 || a == 12)
                            entry_buf[k] = -6'sd16;
                        else if (a == 2 || a == 9)
                            entry_buf[k] =  6'sd20;
                        else
                            entry_buf[k] =  6'sd1;
                    end else if (s == 2) begin
                        // Sector 2: All-negative scores for Cam A (Cam A is all -32,
                        //           all catalog entries are positive: smallest +1 at a=14 wins)
                        entry_buf[k] = (a == 14) ? 6'sd1 : 6'sd10;
                    end else begin
                        // Sector 3: Mixed extreme corners (-32, +31 alternating)
                        entry_buf[k] = ((a + k) & 1) ? -6'sd32 : 6'sd31;
                    end
                end
                load_catalog_entry(s, a);
            end
        end

        // Cam A = all -32; Cam B = all +31
        for (k = 0; k < N_FEAT; k = k + 1) entry_buf[k] = -6'sd32;
        load_camera(0);
        for (k = 0; k < N_FEAT; k = k + 1) entry_buf[k] =  6'sd31;
        load_camera(1);

        // Check empty, single-entry, partial, and full scans
        run_scan_and_check(0,  "empty_scan_0");
        run_scan_and_check(1,  "single_scan_1");
        run_scan_and_check(6,  "partial_scan_6");
        run_scan_and_check(16, "full_corners_16");

        // ---------------------------------------------------------------------
        // Test 2: All-negative scores for BOTH cameras simultaneously
        // ---------------------------------------------------------------------
        for (s = 0; s < N_SEC; s = s + 1) begin
            for (a = 0; a < CAT_DEPTH; a = a + 1) begin
                for (k = 0; k < N_FEAT; k = k + 1) begin
                    // All catalog entries strictly negative (-1..-20)
                    entry_buf[k] = -((a + s) % 15 + 2);
                end
                load_catalog_entry(s, a);
            end
        end
        for (k = 0; k < N_FEAT; k = k + 1) entry_buf[k] = 6'sd25;
        load_camera(0);
        for (k = 0; k < N_FEAT; k = k + 1) entry_buf[k] = 6'sd31;
        load_camera(1);

        run_scan_and_check(16, "all_negative_both");

        // ---------------------------------------------------------------------
        // Test 3: 15 random dual-camera trials across all 4 sectors
        // ---------------------------------------------------------------------
        for (trial = 0; trial < 15; trial = trial + 1) begin
            // Refresh catalog on even trials and first trial
            if (trial == 0 || (trial % 3 == 0)) begin
                for (s = 0; s < N_SEC; s = s + 1) begin
                    for (a = 0; a < CAT_DEPTH; a = a + 1) begin
                        for (k = 0; k < N_FEAT; k = k + 1)
                            entry_buf[k] = rand_w(0);
                        load_catalog_entry(s, a);
                    end
                end
            end
            for (k = 0; k < N_FEAT; k = k + 1) entry_buf[k] = rand_w(0);
            load_camera(0);
            for (k = 0; k < N_FEAT; k = k + 1) entry_buf[k] = rand_w(0);
            load_camera(1);

            if (trial == 5)
                run_scan_and_check(1, "rand_trial_n1");
            else if (trial == 10)
                run_scan_and_check(9, "rand_trial_n9");
            else
                run_scan_and_check(16, "rand_trial_n16");
        end

        if (errors == 0)
            $display("PASS");
        else
            $display("FAIL (%0d errors)", errors);

        $finish;
    end
endmodule
