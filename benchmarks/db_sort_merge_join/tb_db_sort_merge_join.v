`timescale 1ns/1ps

module tb_db_sort_merge_join;
    localparam N_RUNS       = 64;
    localparam RUN_AW       = 6;
    localparam RUN_DEPTH    = 512;
    localparam IDX_AW       = 9;
    localparam REPLAY_DEPTH = 1024;
    localparam REPLAY_AW    = 10;

    reg              clk;
    reg              rst_n;
    reg              load_we;
    reg              load_len_we;
    reg              load_rel;
    reg [RUN_AW-1:0] load_run;
    reg [IDX_AW-1:0] load_idx;
    reg [IDX_AW:0]   load_len;
    reg [31:0]       load_key;
    reg [31:0]       load_val;
    reg              cfg_left_outer;
    reg [4:0]        cfg_win_size;
    reg              start;
    wire             busy;
    wire             done;
    wire             replay_overflow;
    wire [19:0]      join_emit_cnt;
    wire             out_valid;
    reg              out_ready;
    wire [1:0]       out_beat;
    wire [63:0]      out_word;

    db_sort_merge_join #(
        .N_RUNS       (N_RUNS),
        .RUN_AW       (RUN_AW),
        .RUN_DEPTH    (RUN_DEPTH),
        .IDX_AW       (IDX_AW),
        .REPLAY_DEPTH (REPLAY_DEPTH),
        .REPLAY_AW    (REPLAY_AW)
    ) dut (
        .clk            (clk),
        .rst_n          (rst_n),
        .load_we        (load_we),
        .load_len_we    (load_len_we),
        .load_rel       (load_rel),
        .load_run       (load_run),
        .load_idx       (load_idx),
        .load_len       (load_len),
        .load_key       (load_key),
        .load_val       (load_val),
        .cfg_left_outer (cfg_left_outer),
        .cfg_win_size   (cfg_win_size),
        .start          (start),
        .busy            (busy),
        .done            (done),
        .replay_overflow (replay_overflow),
        .join_emit_cnt   (join_emit_cnt),
        .out_valid      (out_valid),
        .out_ready      (out_ready),
        .out_beat       (out_beat),
        .out_word       (out_word)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Independent golden model storage
    localparam MAX_TUPLES = 2048;
    localparam MAX_OUT    = 4096;

    // Raw tuples collected across all 64 runs (with run_id and idx for stable sort reference)
    reg [31:0] r_raw_key [0:MAX_TUPLES-1];
    reg [31:0] r_raw_val [0:MAX_TUPLES-1];
    integer    r_raw_run [0:MAX_TUPLES-1];
    integer    r_raw_idx [0:MAX_TUPLES-1];
    integer    r_total;

    reg [31:0] s_raw_key [0:MAX_TUPLES-1];
    reg [31:0] s_raw_val [0:MAX_TUPLES-1];
    integer    s_raw_run [0:MAX_TUPLES-1];
    integer    s_raw_idx [0:MAX_TUPLES-1];
    integer    s_total;

    // Sorted tuples (independent golden sort)
    reg [31:0] r_srt_key [0:MAX_TUPLES-1];
    reg [31:0] r_srt_val [0:MAX_TUPLES-1];
    integer    r_srt_run [0:MAX_TUPLES-1];
    integer    r_srt_idx [0:MAX_TUPLES-1];

    reg [31:0] s_srt_key [0:MAX_TUPLES-1];
    reg [31:0] s_srt_val [0:MAX_TUPLES-1];
    integer    s_srt_run [0:MAX_TUPLES-1];
    integer    s_srt_idx [0:MAX_TUPLES-1];

    // Golden joined + sliding-window output
    reg [31:0] exp_key     [0:MAX_OUT-1];
    reg [31:0] exp_val_r   [0:MAX_OUT-1];
    reg [31:0] exp_val_s   [0:MAX_OUT-1];
    reg        exp_s_null  [0:MAX_OUT-1];
    reg [15:0] exp_win_cnt [0:MAX_OUT-1];
    reg [39:0] exp_win_sum [0:MAX_OUT-1];
    reg [32:0] exp_win_min [0:MAX_OUT-1];
    reg [32:0] exp_win_max [0:MAX_OUT-1];
    integer    exp_total;

    // Per-run counters while building sorted runs
    integer r_run_len [0:N_RUNS-1];
    integer s_run_len [0:N_RUNS-1];
    reg [31:0] r_run_last_key [0:N_RUNS-1];
    reg [31:0] s_run_last_key [0:N_RUNS-1];

    // Helper: write one tuple to DUT run BRAM and record in golden raw list
    task push_tuple;
        input        rel;
        input [5:0]  run_id;
        input [31:0] k;
        input [31:0] v;
        integer idx;
        begin
            if (!rel) begin
                idx = r_run_len[run_id];
                if (idx > 0 && k < r_run_last_key[run_id]) begin
                    $display("FAIL: testbench attempted unsorted R run %0d", run_id);
                    $finish;
                end
                r_run_last_key[run_id] = k;
                r_run_len[run_id]      = idx + 1;
                r_raw_key[r_total]     = k;
                r_raw_val[r_total]     = v;
                r_raw_run[r_total]     = run_id;
                r_raw_idx[r_total]     = idx;
                r_total                = r_total + 1;
            end else begin
                idx = s_run_len[run_id];
                if (idx > 0 && k < s_run_last_key[run_id]) begin
                    $display("FAIL: testbench attempted unsorted S run %0d", run_id);
                    $finish;
                end
                s_run_last_key[run_id] = k;
                s_run_len[run_id]      = idx + 1;
                s_raw_key[s_total]     = k;
                s_raw_val[s_total]     = v;
                s_raw_run[s_total]     = run_id;
                s_raw_idx[s_total]     = idx;
                s_total                = s_total + 1;
            end

            @(negedge clk);
            load_we  = 1'b1;
            load_rel = rel;
            load_run = run_id;
            load_idx = idx[IDX_AW-1:0];
            load_key = k;
            load_val = v;
            @(posedge clk);
            @(negedge clk);
            load_we  = 1'b0;
        end
    endtask

    task commit_run_lengths;
        integer r;
        begin
            for (r = 0; r < N_RUNS; r = r + 1) begin
                @(negedge clk);
                load_len_we = 1'b1;
                load_rel    = 1'b0;
                load_run    = r[RUN_AW-1:0];
                load_len    = r_run_len[r][IDX_AW:0];
                @(posedge clk);

                @(negedge clk);
                load_len_we = 1'b1;
                load_rel    = 1'b1;
                load_run    = r[RUN_AW-1:0];
                load_len    = s_run_len[r][IDX_AW:0];
                @(posedge clk);
            end
            @(negedge clk);
            load_len_we = 1'b0;
        end
    endtask

    // Independent golden reference: sort R & S, nested-loop join, sliding-window analytics
    task compute_golden;
        input        left_outer;
        input [4:0]  win_w;
        integer i, j, p, w_lim, w_start, matched;
        reg [31:0] tk, tv;
        integer    tr, ti;
        reg [32:0] m_val, w_mn, w_mx;
        reg [39:0] w_sm;
        reg [15:0] w_ct;
        begin
            // Copy & insertion-sort R by (key, run_id, idx)
            for (i = 0; i < r_total; i = i + 1) begin
                r_srt_key[i] = r_raw_key[i];
                r_srt_val[i] = r_raw_val[i];
                r_srt_run[i] = r_raw_run[i];
                r_srt_idx[i] = r_raw_idx[i];
            end
            for (i = 1; i < r_total; i = i + 1) begin
                tk = r_srt_key[i];
                tv = r_srt_val[i];
                tr = r_srt_run[i];
                ti = r_srt_idx[i];
                j  = i - 1;
                while (j >= 0 && (
                       (r_srt_key[j] > tk) ||
                       (r_srt_key[j] == tk && r_srt_run[j] > tr) ||
                       (r_srt_key[j] == tk && r_srt_run[j] == tr && r_srt_idx[j] > ti))) begin
                    r_srt_key[j+1] = r_srt_key[j];
                    r_srt_val[j+1] = r_srt_val[j];
                    r_srt_run[j+1] = r_srt_run[j];
                    r_srt_idx[j+1] = r_srt_idx[j];
                    j = j - 1;
                end
                r_srt_key[j+1] = tk;
                r_srt_val[j+1] = tv;
                r_srt_run[j+1] = tr;
                r_srt_idx[j+1] = ti;
            end

            // Copy & insertion-sort S by (key, run_id, idx)
            for (i = 0; i < s_total; i = i + 1) begin
                s_srt_key[i] = s_raw_key[i];
                s_srt_val[i] = s_raw_val[i];
                s_srt_run[i] = s_raw_run[i];
                s_srt_idx[i] = s_raw_idx[i];
            end
            for (i = 1; i < s_total; i = i + 1) begin
                tk = s_srt_key[i];
                tv = s_srt_val[i];
                tr = s_srt_run[i];
                ti = s_srt_idx[i];
                j  = i - 1;
                while (j >= 0 && (
                       (s_srt_key[j] > tk) ||
                       (s_srt_key[j] == tk && s_srt_run[j] > tr) ||
                       (s_srt_key[j] == tk && s_srt_run[j] == tr && s_srt_idx[j] > ti))) begin
                    s_srt_key[j+1] = s_srt_key[j];
                    s_srt_val[j+1] = s_srt_val[j];
                    s_srt_run[j+1] = s_srt_run[j];
                    s_srt_idx[j+1] = s_srt_idx[j];
                    j = j - 1;
                end
                s_srt_key[j+1] = tk;
                s_srt_val[j+1] = tv;
                s_srt_run[j+1] = tr;
                s_srt_idx[j+1] = ti;
            end

            // Independent nested-loop join (INNER or LEFT OUTER)
            exp_total = 0;
            for (i = 0; i < r_total; i = i + 1) begin
                matched = 0;
                for (j = 0; j < s_total; j = j + 1) begin
                    if (r_srt_key[i] == s_srt_key[j]) begin
                        exp_key[exp_total]    = r_srt_key[i];
                        exp_val_r[exp_total]  = r_srt_val[i];
                        exp_val_s[exp_total]  = s_srt_val[j];
                        exp_s_null[exp_total] = 1'b0;
                        exp_total             = exp_total + 1;
                        matched               = 1;
                    end
                end
                if (!matched && left_outer) begin
                    exp_key[exp_total]    = r_srt_key[i];
                    exp_val_r[exp_total]  = r_srt_val[i];
                    exp_val_s[exp_total]  = 32'd0;
                    exp_s_null[exp_total] = 1'b1;
                    exp_total             = exp_total + 1;
                end
            end

            // Direct SQL sliding-window definition:
            // OVER (PARTITION BY key ROWS BETWEEN W-1 PRECEDING AND CURRENT ROW)
            w_lim = (win_w == 0) ? 1 : ((win_w > 16) ? 16 : win_w);
            for (i = 0; i < exp_total; i = i + 1) begin
                w_sm = 40'd0;
                w_ct = 16'd0;
                w_mn = 33'h1_FFFF_FFFF;
                w_mx = 33'd0;
                w_start = (i >= (w_lim - 1)) ? (i - (w_lim - 1)) : 0;
                for (p = i; p >= w_start; p = p - 1) begin
                    if (exp_key[p] == exp_key[i]) begin
                        m_val = {1'b0, exp_val_r[p]} + {1'b0, exp_val_s[p]};
                        w_sm  = w_sm + {7'd0, m_val};
                        w_ct  = w_ct + 16'd1;
                        if (m_val < w_mn) w_mn = m_val;
                        if (m_val > w_mx) w_mx = m_val;
                    end else begin
                        p = w_start; // partition boundary reached
                    end
                end
                exp_win_cnt[i] = w_ct;
                exp_win_sum[i] = w_sm;
                exp_win_min[i] = w_mn;
                exp_win_max[i] = w_mx;
            end
        end
    endtask

    // Execute one query and verify every single beat & field against golden
    task run_and_check;
        input        left_outer;
        input [4:0]  win_w;
        input        use_backpressure;
        input [31:0] bp_seed;
        integer      got_cnt;
        integer      cycles;
        reg [31:0]   lfsr;
        reg [63:0]   b0, b1, b2, b3;
        reg [31:0]   g_key, g_vr, g_vs;
        reg          g_null;
        reg [15:0]   g_cnt;
        reg [39:0]   g_sum;
        reg [32:0]   g_min, g_max;
        begin
            compute_golden(left_outer, win_w);

            @(negedge clk);
            cfg_left_outer = left_outer;
            cfg_win_size   = win_w;
            out_ready      = 1'b1;
            start          = 1'b1;
            @(posedge clk);
            @(negedge clk);
            start          = 1'b0;

            got_cnt = 0;
            cycles  = 0;
            lfsr    = bp_seed;
            b0 = 64'd0; b1 = 64'd0; b2 = 64'd0; b3 = 64'd0;

            while (!done) begin
                if (use_backpressure) begin
                    lfsr = {lfsr[30:0], lfsr[31] ^ lfsr[21] ^ lfsr[1] ^ lfsr[0]};
                    // ~50% stall probability with bursts
                    out_ready = (lfsr[2:0] >= 3'd3);
                end else begin
                    out_ready = 1'b1;
                end

                @(posedge clk);
                cycles = cycles + 1;
                if (cycles > 200000) begin
                    $display("FAIL: timeout waiting for done (got=%0d exp=%0d)", got_cnt, exp_total);
                    $finish;
                end

                if (out_valid && out_ready) begin
                    case (out_beat)
                        2'd0: b0 = out_word;
                        2'd1: b1 = out_word;
                        2'd2: b2 = out_word;
                        2'd3: begin
                            b3     = out_word;
                            g_key  = b0[63:32];
                            g_vr   = b0[31:0];
                            g_vs   = b1[63:32];
                            g_null = b1[16];
                            g_cnt  = b1[15:0];
                            g_sum  = b2[39:0];
                            g_min  = {b2[40], b3[31:0]};
                            g_max  = {b2[41], b3[63:32]};

                            if (got_cnt >= exp_total) begin
                                $display("FAIL: extra tuple #%0d key=%0h (expected %0d)", got_cnt, g_key, exp_total);
                                $finish;
                            end

                            if (g_key  !== exp_key[got_cnt]     ||
                                g_vr   !== exp_val_r[got_cnt]   ||
                                g_vs   !== exp_val_s[got_cnt]   ||
                                g_null !== exp_s_null[got_cnt]  ||
                                g_cnt  !== exp_win_cnt[got_cnt] ||
                                g_sum  !== exp_win_sum[got_cnt] ||
                                g_min  !== exp_win_min[got_cnt] ||
                                g_max  !== exp_win_max[got_cnt]) begin
                                $display("FAIL: mismatch at tuple #%0d (left_outer=%0d W=%0d)", got_cnt, left_outer, win_w);
                                $display("  GOT: key=%0d vr=%0h vs=%0h null=%0b cnt=%0d sum=%0h min=%0h max=%0h",
                                         g_key, g_vr, g_vs, g_null, g_cnt, g_sum, g_min, g_max);
                                $display("  EXP: key=%0d vr=%0h vs=%0h null=%0b cnt=%0d sum=%0h min=%0h max=%0h",
                                         exp_key[got_cnt], exp_val_r[got_cnt], exp_val_s[got_cnt],
                                         exp_s_null[got_cnt], exp_win_cnt[got_cnt], exp_win_sum[got_cnt],
                                         exp_win_min[got_cnt], exp_win_max[got_cnt]);
                                $finish;
                            end
                            got_cnt = got_cnt + 1;
                        end
                    endcase
                end
                @(negedge clk);
            end

            if (got_cnt !== exp_total) begin
                $display("FAIL: tuple count mismatch got=%0d exp=%0d", got_cnt, exp_total);
                $finish;
            end
            if (join_emit_cnt !== exp_total[19:0]) begin
                $display("FAIL: join_emit_cnt=%0d != exp=%0d", join_emit_cnt, exp_total);
                $finish;
            end
            if (replay_overflow !== 1'b0) begin
                $display("FAIL: unexpected replay_overflow=1 (got=%0d exp=%0d)", got_cnt, exp_total);
                $finish;
            end
            $display("  OK: left_outer=%0d W=%0d bp=%0d verified %0d tuples in %0d cycles",
                     left_outer, win_w, use_backpressure, got_cnt, cycles);
        end
    endtask

    task clear_dataset;
        integer ri;
        begin
            r_total = 0;
            s_total = 0;
            for (ri = 0; ri < N_RUNS; ri = ri + 1) begin
                r_run_len[ri]      = 0;
                s_run_len[ri]      = 0;
                r_run_last_key[ri] = 32'd0;
                s_run_last_key[ri] = 32'd0;
            end
        end
    endtask

    // Run a query expected to trigger replay_overflow (m >= 2 R rows, n > REPLAY_DEPTH S rows)
    task run_and_expect_overflow;
        input [4:0]   win_w;
        input integer exp_trunc_tuples;
        integer       got_cnt;
        integer       cycles;
        begin
            @(negedge clk);
            cfg_left_outer = 1'b0;
            cfg_win_size   = win_w;
            out_ready      = 1'b1;
            start          = 1'b1;
            @(posedge clk);
            @(negedge clk);
            start          = 1'b0;

            got_cnt = 0;
            cycles  = 0;
            while (!done) begin
                @(posedge clk);
                cycles = cycles + 1;
                if (cycles > 200000) begin
                    $display("FAIL: timeout in overflow test (got=%0d)", got_cnt);
                    $finish;
                end
                if (out_valid && out_ready && (out_beat == 2'd3))
                    got_cnt = got_cnt + 1;
                @(negedge clk);
            end

            if (replay_overflow !== 1'b1) begin
                $display("FAIL: expected replay_overflow=1 for >REPLAY_DEPTH replay, got 0");
                $finish;
            end
            if (got_cnt !== exp_trunc_tuples || join_emit_cnt !== exp_trunc_tuples[19:0]) begin
                $display("FAIL: overflow tuple count got=%0d emit_cnt=%0d exp=%0d",
                         got_cnt, join_emit_cnt, exp_trunc_tuples);
                $finish;
            end
            $display("  OK: replay_overflow=1 asserted cleanly (%0d truncated tuples in %0d cycles)",
                     got_cnt, cycles);
        end
    endtask

    integer r, k_idx;
    reg [31:0] base_k;

    initial begin
        rst_n          = 1'b0;
        load_we        = 1'b0;
        load_len_we    = 1'b0;
        load_rel       = 1'b0;
        load_run       = 6'd0;
        load_idx       = 9'd0;
        load_len       = 10'd0;
        load_key       = 32'd0;
        load_val       = 32'd0;
        cfg_left_outer = 1'b0;
        cfg_win_size   = 5'd4;
        start          = 1'b0;
        out_ready      = 1'b1;

        r_total = 0;
        s_total = 0;
        for (r = 0; r < N_RUNS; r = r + 1) begin
            r_run_len[r]      = 0;
            s_run_len[r]      = 0;
            r_run_last_key[r] = 32'd0;
            s_run_last_key[r] = 32'd0;
        end

        repeat (5) @(posedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);

        // Populate all 64 runs of R and S (with empty runs mixed in: runs 0, 17, 33, 63 empty in R;
        // runs 5, 19, 44, 62 empty in S), unique keys, unmatched R keys, unmatched S keys,
        // large 32-bit values exercising 33-bit metric & 40-bit win_sum carry,
        // a 5x7 = 35-tuple many-to-many duplicate burst at key=5000 (spanning multiple runs),
        // AND a tail 3x4 duplicate burst at the maximum key=999999 (tests replay after S hits EOS!).
        for (r = 0; r < N_RUNS; r = r + 1) begin
            // --- Relation R ---
            if (r != 0 && r != 17 && r != 33 && r != 63) begin
                // Early unique / matching / unmatched keys
                for (k_idx = 0; k_idx < 3; k_idx = k_idx + 1) begin
                    base_k = 32'd100 + k_idx * 32'd200 + (r * 32'd3);
                    push_tuple(1'b0, r[5:0], base_k, 32'h8000_0000 + r * 32'd131 + k_idx * 32'd17);
                end
                // Unmatched R key (odd offset not in S)
                if ((r % 4) == 1)
                    push_tuple(1'b0, r[5:0], 32'd2000 + r * 32'd2 + 32'd1, 32'hFFFF_FF00 - r);
            end

            // 5 R tuples with key=5000 spread across runs 2, 14, 28, 41, 59
            if (r == 2 || r == 14 || r == 28 || r == 41 || r == 59) begin
                push_tuple(1'b0, r[5:0], 32'd5000, 32'h7000_0000 + r * 32'd1009);
            end

            // Post-burst keys
            if (r != 0 && r != 17 && r != 33 && r != 63) begin
                push_tuple(1'b0, r[5:0], 32'd10000 + r * 32'd5, 32'd1000 + r * 32'd29);
            end

            // Tail 3x4 burst at key=999999 (exercises replay when S is already at EOS)
            if (r == 7 || r == 31 || r == 55) begin
                push_tuple(1'b0, r[5:0], 32'd999999, 32'hF000_0000 + r * 32'd77);
            end

            // --- Relation S ---
            if (r != 5 && r != 19 && r != 44 && r != 62) begin
                for (k_idx = 0; k_idx < 3; k_idx = k_idx + 1) begin
                    base_k = 32'd100 + k_idx * 32'd200 + (r * 32'd3);
                    // Match subset of R keys and also introduce unmatched S keys
                    if ((r % 3) != 2)
                        push_tuple(1'b1, r[5:0], base_k, 32'h9000_0000 + r * 32'd97 + k_idx * 32'd41);
                    else
                        push_tuple(1'b1, r[5:0], base_k + 32'd1, 32'h1234_0000 + r * 32'd19);
                end
            end

            // 7 S tuples with key=5000 spread across runs 1, 8, 22, 30, 45, 51, 60 (5x7 = 35 matches!)
            if (r == 1 || r == 8 || r == 22 || r == 30 || r == 45 || r == 51 || r == 60) begin
                push_tuple(1'b1, r[5:0], 32'd5000, 32'hA000_0000 + r * 32'd503);
            end

            // Post-burst keys (partial overlap with R)
            if (r != 5 && r != 19 && r != 44 && r != 62 && ((r % 2) == 0)) begin
                push_tuple(1'b1, r[5:0], 32'd10000 + r * 32'd5, 32'd500 + r * 32'd13);
            end

            // Tail 4 S tuples at key=999999 (max key in S -> S hits EOS right after this group!)
            if (r == 3 || r == 16 || r == 40 || r == 58) begin
                push_tuple(1'b1, r[5:0], 32'd999999, 32'hE000_0000 + r * 32'd61);
            end
        end

        commit_run_lengths();

        $display("Loaded R=%0d tuples, S=%0d tuples across %0d runs", r_total, s_total, N_RUNS);

        // Test 1: INNER join, W=4, no stalls
        run_and_check(1'b0, 5'd4, 1'b0, 32'hACE1_1234);

        // Test 2: LEFT OUTER join, W=8, pseudo-random out_ready backpressure stalls
        run_and_check(1'b1, 5'd8, 1'b1, 32'hDEAF_BEEF);

        // Test 3: INNER join, W=1 (boundary min window) with heavy backpressure
        run_and_check(1'b0, 5'd1, 1'b1, 32'h5A5A_C3C3);

        // Test 4: LEFT OUTER join, W=16 (boundary max window) with backpressure
        run_and_check(1'b1, 5'd16, 1'b1, 32'h1357_9BDF);

        // Test 5: 1 R x 1030 S (> REPLAY_DEPTH) — no replay needed, all 1030 tuples exact, replay_overflow == 0
        // Load 1030 S tuples in ascending run order (256 each in runs 0..3, 6 in run 4) for fast O(N) golden sort
        clear_dataset();
        push_tuple(1'b0, 6'd0, 32'd7777, 32'd100);
        for (k_idx = 0; k_idx < 1030; k_idx = k_idx + 1) begin
            r = k_idx / 256;
            push_tuple(1'b1, r[5:0], 32'd7777, 32'd1000 + k_idx);
        end
        commit_run_lengths();
        run_and_check(1'b0, 5'd4, 1'b0, 32'h0000_0001);

        // Test 6: 3 R x 1030 S (> REPLAY_DEPTH with replay) — reuses loaded S BRAMs, adds 2 R rows;
        //         must assert replay_overflow == 1 and emit 1030 + 1024 + 1024 = 3078 tuples cleanly
        push_tuple(1'b0, 6'd1, 32'd7777, 32'd200);
        push_tuple(1'b0, 6'd2, 32'd7777, 32'd300);
        commit_run_lengths();
        run_and_expect_overflow(5'd4, 1030 + REPLAY_DEPTH + REPLAY_DEPTH);

        // Test 7: Exact boundary 2 R x 1024 S (== REPLAY_DEPTH) — trims S run 4 (6 rows) and R run 2 (1 row);
        //         verifies replay_overflow clears to 0 and all 2048 tuples match golden bit-exact
        s_run_len[4] = 0;
        s_total      = REPLAY_DEPTH;
        r_run_len[2] = 0;
        r_total      = 2;
        commit_run_lengths();
        run_and_check(1'b0, 5'd4, 1'b0, 32'h0000_0002);

        $display("PASS");
        $finish;
    end
endmodule
