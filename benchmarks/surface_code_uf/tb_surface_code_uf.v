module tb_surface_code_uf;
    // Parameterized at D=13 (N_ROWS=25 > 24) so all default generate branches
    // (gen_pad, gen_s2_pad, gen_lbdy/rbdy/hint, multi-group uf_row_prio, and
    // both Stage-3 u_s3_lo and u_s3_hi reduction trees) are exercised!
    localparam integer D     = 13;
    localparam integer R     = D;
    localparam integer C     = D - 1;
    localparam integer ROW_W = 4;
    localparam integer ID_W  = 8;
    localparam integer N_V   = R * C;       // 156
    localparam integer N_H   = D * D;       // 169
    localparam integer N_VE  = (D-1)*(D-1); // 144
    localparam integer N_E   = N_H + N_VE;  // 313
    localparam integer V_BDY = N_V;         // virtual boundary vertex ID = 156

    reg              clk;
    reg              rst_n;
    reg              syn_we;
    reg  [ROW_W-1:0] syn_row;
    reg  [D-2:0]     syn_wdata;
    reg              start;
    wire             done;
    wire             syndrome_clean;
    wire             logical_flip;
    wire [7:0]       grow_rounds;
    wire [9:0]       merges_done;
    wire [7:0]       peel_cycles;
    reg              corr_is_v;
    reg  [ROW_W-1:0] corr_row;
    wire [D-1:0]     corr_rdata;

    surface_code_uf #(
        .D    (D),
        .ROW_W(ROW_W),
        .ID_W (ID_W)
    ) dut (
        .clk           (clk),
        .rst_n         (rst_n),
        .syn_we        (syn_we),
        .syn_row       (syn_row),
        .syn_wdata     (syn_wdata),
        .start         (start),
        .done          (done),
        .syndrome_clean(syndrome_clean),
        .logical_flip  (logical_flip),
        .grow_rounds   (grow_rounds),
        .merges_done   (merges_done),
        .peel_cycles   (peel_cycles),
        .corr_is_v     (corr_is_v),
        .corr_row      (corr_row),
        .corr_rdata    (corr_rdata)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Error, syndrome, DUT correction, and golden software UF correction arrays
    reg [D-1:0] h_err      [0:D-1];
    reg [C-1:0] v_err      [0:D-2];
    reg [C-1:0] syn_grid   [0:D-1];
    reg [D-1:0] dut_h_corr [0:D-1];
    reg [C-1:0] dut_v_corr [0:D-2];
    reg [D-1:0] gld_h_corr [0:D-1];
    reg [C-1:0] gld_v_corr [0:D-2];

    // Golden software Union-Find (DSU + Spanning Forest + Peeling) state
    integer dsu_parent [0:N_V];
    integer dsu_parity [0:N_V];
    integer dsu_bdy    [0:N_V];
    integer e_growth   [0:N_E-1];
    integer e_tree     [0:N_E-1];
    integer e_alive    [0:N_E-1];
    integer e_corr     [0:N_E-1];
    integer e_u        [0:N_E-1];
    integer e_v        [0:N_E-1];
    integer v_deg      [0:N_V-1];
    integer v_def      [0:N_V-1];

    integer fail_cnt;
    integer total_cycles;
    integer gld_lflip;
    reg [31:0] rng_state;

    // PRNG (xorshift32)
    task next_rng;
        reg [31:0] x;
        begin
            x = rng_state;
            x = x ^ (x << 13);
            x = x ^ (x >> 17);
            x = x ^ (x << 5);
            rng_state = x;
        end
    endtask

    // Build edge endpoint tables for golden software UF
    task init_golden_graph;
        integer r, c, idx;
        begin
            for (r = 0; r < D; r = r + 1) begin
                for (c = 0; c < D; c = c + 1) begin
                    idx = r * D + c;
                    if (c == 0) begin
                        e_u[idx] = r * C;
                        e_v[idx] = V_BDY;
                    end else if (c == D - 1) begin
                        e_u[idx] = r * C + (C - 1);
                        e_v[idx] = V_BDY;
                    end else begin
                        e_u[idx] = r * C + (c - 1);
                        e_v[idx] = r * C + c;
                    end
                end
            end
            for (r = 0; r < D - 1; r = r + 1) begin
                for (c = 0; c < C; c = c + 1) begin
                    idx = N_H + r * C + c;
                    e_u[idx] = r * C + c;
                    e_v[idx] = (r + 1) * C + c;
                end
            end
        end
    endtask

    function integer dsu_find;
        input integer x;
        integer cur;
        begin
            cur = x;
            while (dsu_parent[cur] != cur) begin
                cur = dsu_parent[cur];
            end
            dsu_find = cur;
        end
    endfunction

    // Independent golden software Delfosse-Nickerson Union-Find + Peeling decoder
    task run_golden_uf;
        integer i, r, c, u, v, ru, rv, active_cnt, grown, peeled, p_iter, any_alive;
        integer inc, deg_u, deg_v, peel_from_u, peel_from_v;
        integer next_def [0:N_V-1];
        integer next_alive [0:N_E-1];
        begin
            for (i = 0; i < N_V; i = i + 1) begin
                r = i / C;
                c = i % C;
                dsu_parent[i] = i;
                dsu_parity[i] = syn_grid[r][c] ? 1 : 0;
                dsu_bdy[i]    = 0;
            end
            dsu_parent[V_BDY] = V_BDY;
            dsu_parity[V_BDY] = 0;
            dsu_bdy[V_BDY]    = 1;

            for (i = 0; i < N_E; i = i + 1) begin
                e_growth[i] = 0;
                e_tree[i]   = 0;
                e_corr[i]   = 0;
            end

            // Growth + Kruskal Union-Find loop
            grown = 0;
            active_cnt = 1;
            while (active_cnt > 0 && grown < 100) begin
                active_cnt = 0;
                for (i = 0; i < N_V; i = i + 1) begin
                    ru = dsu_find(i);
                    if (dsu_parity[ru] == 1 && dsu_bdy[ru] == 0) begin
                        active_cnt = active_cnt + 1;
                    end
                end
                if (active_cnt > 0) begin
                    grown = grown + 1;
                    // Half-edge synchronous growth
                    for (i = 0; i < N_E; i = i + 1) begin
                        u  = e_u[i];
                        v  = e_v[i];
                        ru = dsu_find(u);
                        inc = (dsu_parity[ru] == 1 && dsu_bdy[ru] == 0) ? 1 : 0;
                        if (v != V_BDY) begin
                            rv = dsu_find(v);
                            if (dsu_parity[rv] == 1 && dsu_bdy[rv] == 0) begin
                                inc = inc + 1;
                            end
                        end
                        e_growth[i] = e_growth[i] + inc;
                        if (e_growth[i] > 2) e_growth[i] = 2;
                    end
                    // Kruskal cycle-free fusion into spanning forest
                    for (i = 0; i < N_E; i = i + 1) begin
                        if (e_growth[i] == 2 && e_tree[i] == 0) begin
                            u  = e_u[i];
                            v  = e_v[i];
                            ru = dsu_find(u);
                            rv = dsu_find(v);
                            if (ru != rv && !(dsu_bdy[ru] == 1 && dsu_bdy[rv] == 1)) begin
                                e_tree[i] = 1;
                                if (ru < rv) begin
                                    dsu_parent[rv] = ru;
                                    dsu_parity[ru] = dsu_parity[ru] ^ dsu_parity[rv];
                                    dsu_bdy[ru]    = dsu_bdy[ru] | dsu_bdy[rv];
                                end else begin
                                    dsu_parent[ru] = rv;
                                    dsu_parity[rv] = dsu_parity[ru] ^ dsu_parity[rv];
                                    dsu_bdy[rv]    = dsu_bdy[ru] | dsu_bdy[rv];
                                end
                            end
                        end
                    end
                end
            end

            // Spanning-forest leaf peeling
            for (i = 0; i < N_V; i = i + 1) begin
                r = i / C;
                c = i % C;
                v_def[i] = syn_grid[r][c] ? 1 : 0;
            end
            for (i = 0; i < N_E; i = i + 1) begin
                e_alive[i] = e_tree[i];
            end

            any_alive = 1;
            p_iter = 0;
            while (any_alive > 0 && p_iter < 500) begin
                p_iter = p_iter + 1;
                any_alive = 0;
                for (i = 0; i < N_V; i = i + 1) begin
                    v_deg[i]    = 0;
                    next_def[i] = v_def[i];
                end
                for (i = 0; i < N_E; i = i + 1) begin
                    next_alive[i] = e_alive[i];
                    if (e_alive[i]) begin
                        any_alive = 1;
                        v_deg[e_u[i]] = v_deg[e_u[i]] + 1;
                        if (e_v[i] != V_BDY) v_deg[e_v[i]] = v_deg[e_v[i]] + 1;
                    end
                end
                if (any_alive > 0) begin
                    peeled = 0;
                    for (i = 0; i < N_E; i = i + 1) begin
                        if (e_alive[i]) begin
                            u = e_u[i];
                            v = e_v[i];
                            deg_u = v_deg[u];
                            deg_v = (v == V_BDY) ? 99 : v_deg[v];
                            peel_from_u = (deg_u == 1 && deg_v != 1);
                            peel_from_v = (v != V_BDY && deg_v == 1);
                            if (peel_from_u) begin
                                peeled = 1;
                                next_alive[i] = 0;
                                if (v_def[u]) begin
                                    e_corr[i] = 1;
                                    next_def[u] = 0;
                                    if (v != V_BDY) next_def[v] = next_def[v] ^ 1;
                                end
                            end else if (peel_from_v) begin
                                peeled = 1;
                                next_alive[i] = 0;
                                if (v_def[v]) begin
                                    e_corr[i] = 1;
                                    next_def[v] = 0;
                                    next_def[u] = next_def[u] ^ 1;
                                end
                            end
                        end
                    end
                    for (i = 0; i < N_V; i = i + 1) v_def[i]   = next_def[i];
                    for (i = 0; i < N_E; i = i + 1) e_alive[i] = next_alive[i];
                    if (peeled == 0) begin
                        $display("FAIL: golden software UF peel stalled!");
                        fail_cnt = fail_cnt + 1;
                        any_alive = 0;
                    end
                end
            end

            gld_lflip = 0;
            for (r = 0; r < D; r = r + 1) begin
                for (c = 0; c < D; c = c + 1) begin
                    gld_h_corr[r][c] = e_corr[r * D + c] ? 1'b1 : 1'b0;
                end
                gld_lflip = gld_lflip ^ (gld_h_corr[r][0] ? 1 : 0);
            end
            for (r = 0; r < D - 1; r = r + 1) begin
                for (c = 0; c < C; c = c + 1) begin
                    gld_v_corr[r][c] = e_corr[N_H + r * C + c] ? 1'b1 : 1'b0;
                end
            end
        end
    endtask

    // Clear error arrays
    task clear_errors;
        integer r;
        begin
            for (r = 0; r < D; r = r + 1) h_err[r] = {D{1'b0}};
            for (r = 0; r < D - 1; r = r + 1) v_err[r] = {C{1'b0}};
        end
    endtask

    // Compute exact 420-bit syndrome from (h_err, v_err)
    task compute_syndrome;
        integer r, c;
        reg vn, vs;
        begin
            for (r = 0; r < D; r = r + 1) begin
                for (c = 0; c < C; c = c + 1) begin
                    vn = (r > 0)     ? v_err[r-1][c] : 1'b0;
                    vs = (r < D - 1) ? v_err[r][c]   : 1'b0;
                    syn_grid[r][c] = h_err[r][c] ^ h_err[r][c+1] ^ vn ^ vs;
                end
            end
        end
    endtask

    // Load syndrome into DUT, run decode, read out all 841 correction bits
    task run_dut_decode;
        integer r, cyc;
        begin
            for (r = 0; r < D; r = r + 1) begin
                @(negedge clk);
                syn_we    = 1'b1;
                syn_row   = r[ROW_W-1:0];
                syn_wdata = syn_grid[r];
            end
            @(negedge clk);
            syn_we = 1'b0;
            start  = 1'b1;
            @(negedge clk);
            start  = 1'b0;

            cyc = 0;
            while (!done && cyc < 50000) begin
                @(posedge clk);
                cyc = cyc + 1;
            end
            total_cycles = cyc;
            if (!done) begin
                $display("FAIL: DUT decode timed out after %0d cycles!", cyc);
                fail_cnt = fail_cnt + 1;
            end

            // Read horizontal corrections
            corr_is_v = 1'b0;
            for (r = 0; r < D; r = r + 1) begin
                corr_row = r[ROW_W-1:0];
                #1;
                dut_h_corr[r] = corr_rdata;
            end
            // Read vertical corrections
            corr_is_v = 1'b1;
            for (r = 0; r < D - 1; r = r + 1) begin
                corr_row = r[ROW_W-1:0];
                #1;
                dut_v_corr[r] = corr_rdata[C-1:0];
            end
        end
    endtask

    // Verify DUT correction against residual syndrome, logical parity, and golden UF
    task verify_case;
        input [255:0] label;
        input         require_exact_match;
        input         require_zero_logical_err;
        integer r, c, err_lflip, dut_lflip_sw, res_bad, exact_diff, gld_res_bad;
        reg vn, vs, res_s, gvn, gvs, gres_s;
        begin
            compute_syndrome;
            run_golden_uf;
            run_dut_decode;

            // Independent software residual syndrome check on E ^ C_dut and E ^ C_gld
            res_bad     = 0;
            gld_res_bad = 0;
            for (r = 0; r < D; r = r + 1) begin
                for (c = 0; c < C; c = c + 1) begin
                    vn = (r > 0)     ? (v_err[r-1][c] ^ dut_v_corr[r-1][c]) : 1'b0;
                    vs = (r < D - 1) ? (v_err[r][c]   ^ dut_v_corr[r][c])   : 1'b0;
                    res_s = (h_err[r][c] ^ dut_h_corr[r][c])
                          ^ (h_err[r][c+1] ^ dut_h_corr[r][c+1]) ^ vn ^ vs;
                    if (res_s !== 1'b0) res_bad = res_bad + 1;

                    gvn = (r > 0)     ? (v_err[r-1][c] ^ gld_v_corr[r-1][c]) : 1'b0;
                    gvs = (r < D - 1) ? (v_err[r][c]   ^ gld_v_corr[r][c])   : 1'b0;
                    gres_s = (h_err[r][c] ^ gld_h_corr[r][c])
                           ^ (h_err[r][c+1] ^ gld_h_corr[r][c+1]) ^ gvn ^ gvs;
                    if (gres_s !== 1'b0) gld_res_bad = gld_res_bad + 1;
                end
            end

            err_lflip    = 0;
            dut_lflip_sw = 0;
            for (r = 0; r < D; r = r + 1) begin
                err_lflip    = err_lflip    ^ (h_err[r][0] ? 1 : 0);
                dut_lflip_sw = dut_lflip_sw ^ (dut_h_corr[r][0] ? 1 : 0);
            end

            exact_diff = 0;
            for (r = 0; r < D; r = r + 1) begin
                if (dut_h_corr[r] !== h_err[r]) exact_diff = exact_diff + 1;
            end
            for (r = 0; r < D - 1; r = r + 1) begin
                if (dut_v_corr[r] !== v_err[r]) exact_diff = exact_diff + 1;
            end

            if (syndrome_clean !== 1'b1 || res_bad != 0 || gld_res_bad != 0) begin
                $display("FAIL [%0s]: syndrome_clean=%b res_bad=%0d gld_res_bad=%0d",
                         label, syndrome_clean, res_bad, gld_res_bad);
                fail_cnt = fail_cnt + 1;
            end
            if (logical_flip !== dut_lflip_sw[0]) begin
                $display("FAIL [%0s]: logical_flip=%b != sw_lflip=%0d",
                         label, logical_flip, dut_lflip_sw);
                fail_cnt = fail_cnt + 1;
            end
            if (logical_flip !== gld_lflip[0]) begin
                $display("FAIL [%0s]: DUT logical_flip=%b != golden UF lflip=%0d",
                         label, logical_flip, gld_lflip);
                fail_cnt = fail_cnt + 1;
            end
            if (require_zero_logical_err && (dut_lflip_sw != err_lflip)) begin
                $display("FAIL [%0s]: logical error! err_lflip=%0d dut_lflip=%0d",
                         label, err_lflip, dut_lflip_sw);
                fail_cnt = fail_cnt + 1;
            end
            if (require_exact_match && exact_diff != 0) begin
                $display("FAIL [%0s]: expected exact 1-edge recovery, row diffs=%0d",
                         label, exact_diff);
                fail_cnt = fail_cnt + 1;
            end
        end
    endtask

    integer trial, r, c, err_wt;
    reg [31:0] rval;

    initial begin
        fail_cnt  = 0;
        rng_state = 32'h1357_9BDF;
        syn_we    = 1'b0;
        syn_row   = {ROW_W{1'b0}};
        syn_wdata = {C{1'b0}};
        start     = 1'b0;
        corr_is_v = 1'b0;
        corr_row  = {ROW_W{1'b0}};

        init_golden_graph;

        rst_n = 1'b0;
        repeat (4) @(posedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);

        // ---------------------------------------------------------------------
        // Test 1: Zero-syndrome fast path
        // ---------------------------------------------------------------------
        clear_errors;
        verify_case("zero_syndrome", 1'b1, 1'b1);
        if (grow_rounds !== 8'd0 || merges_done !== 10'd0 || peel_cycles !== 8'd0) begin
            $display("FAIL [zero_syndrome]: expected 0 grow/merge/peel, got %0d/%0d/%0d",
                     grow_rounds, merges_done, peel_cycles);
            fail_cnt = fail_cnt + 1;
        end
        $display("Test 1 (zero_syndrome): OK (cycles=%0d)", total_cycles);

        // ---------------------------------------------------------------------
        // Test 2: Single-qubit interior & rough-boundary errors (weight 1)
        // ---------------------------------------------------------------------
        clear_errors; h_err[6][6] = 1'b1;
        verify_case("wt1_int_h", 1'b1, 1'b1);

        // Bottom vertical row (v_row = D-2 = 11 -> s1 index 24 -> exercises u_s3_hi!)
        clear_errors; v_err[D-2][6] = 1'b1;
        verify_case("wt1_int_v_hi", 1'b1, 1'b1);

        clear_errors; h_err[3][0] = 1'b1;
        verify_case("wt1_lbdy", 1'b1, 1'b1);
        if (logical_flip !== 1'b1) begin
            $display("FAIL [wt1_lbdy]: expected logical_flip=1");
            fail_cnt = fail_cnt + 1;
        end

        clear_errors; h_err[D-2][D-1] = 1'b1;
        verify_case("wt1_rbdy", 1'b1, 1'b1);
        if (logical_flip !== 1'b0) begin
            $display("FAIL [wt1_rbdy]: expected logical_flip=0");
            fail_cnt = fail_cnt + 1;
        end

        clear_errors; h_err[0][0] = 1'b1;
        verify_case("wt1_corner_tl", 1'b1, 1'b1);

        clear_errors; h_err[D-1][D-1] = 1'b1;
        verify_case("wt1_corner_br", 1'b1, 1'b1);
        $display("Test 2 (single-qubit interior & boundary): OK");

        // ---------------------------------------------------------------------
        // Test 3: Multi-qubit chains, boundary chains & closed-loop cycle test
        // ---------------------------------------------------------------------
        // Weight-3 interior L-chain
        clear_errors;
        h_err[3][4] = 1'b1; h_err[3][5] = 1'b1; v_err[3][5] = 1'b1;
        verify_case("wt3_lchain", 1'b0, 1'b1);

        // Weight-4 chain touching Left Rough Boundary
        clear_errors;
        h_err[6][0] = 1'b1; h_err[6][1] = 1'b1;
        v_err[6][1] = 1'b1; h_err[7][2] = 1'b1;
        verify_case("wt4_lbdy_chain", 1'b0, 1'b1);

        // Weight-4 chain touching Right Rough Boundary
        clear_errors;
        h_err[9][D-1] = 1'b1; h_err[9][D-2] = 1'b1;
        v_err[8][D-3] = 1'b1; h_err[8][D-3] = 1'b1;
        verify_case("wt4_rbdy_chain", 1'b0, 1'b1);

        // Weight-8 crossing clusters + closed-loop cycle candidate
        // 4 defects forming a 2x2 square + adjacent defects to force loop formation
        clear_errors;
        h_err[4][5] = 1'b1; h_err[4][6] = 1'b1; // defects (4,4) and (4,6)
        h_err[6][5] = 1'b1; h_err[6][6] = 1'b1; // defects (6,4) and (6,6)
        v_err[4][4] = 1'b1; v_err[5][6] = 1'b1; // creates tight 4-cycle fusion candidate
        h_err[5][7] = 1'b1; v_err[4][7] = 1'b1; // adjacent cluster merging into same cycle
        verify_case("wt8_cycle_cluster", 1'b0, 1'b1);

        // Dual rough-boundary cluster collision near Left & Right boundaries
        clear_errors;
        h_err[8][0]   = 1'b1; h_err[9][0]   = 1'b1; // two adjacent L_BDY defects
        h_err[8][D-1] = 1'b1; h_err[8][D-2] = 1'b1; // R_BDY weight-2 chain
        verify_case("dual_bdy_collision", 1'b0, 1'b1);
        $display("Test 3 (multi-qubit chains & cycle-free clusters): OK (grow=%0d merges=%0d peel=%0d)",
                 grow_rounds, merges_done, peel_cycles);

        // ---------------------------------------------------------------------
        // Test 4: 8-Trial Sub-Threshold Random Pauli Monte Carlo (p = 3%)
        // ---------------------------------------------------------------------
        for (trial = 0; trial < 8; trial = trial + 1) begin
            clear_errors;
            err_wt = 0;
            for (r = 0; r < D; r = r + 1) begin
                for (c = 0; c < D; c = c + 1) begin
                    next_rng;
                    rval = rng_state % 1000;
                    if (rval < 30) begin
                        h_err[r][c] = 1'b1;
                        err_wt = err_wt + 1;
                    end
                end
            end
            for (r = 0; r < D - 1; r = r + 1) begin
                for (c = 0; c < C; c = c + 1) begin
                    next_rng;
                    rval = rng_state % 1000;
                    if (rval < 30) begin
                        v_err[r][c] = 1'b1;
                        err_wt = err_wt + 1;
                    end
                end
            end
            verify_case("mc_p3pct", 1'b0, 1'b1);
            $display("  MC trial %02d: wt=%02d grow=%0d merges=%0d peel=%0d cycles=%0d clean=%b lflip=%b",
                     trial, err_wt, grow_rounds, merges_done, peel_cycles, total_cycles,
                     syndrome_clean, logical_flip);
        end

        if (fail_cnt == 0) begin
            $display("PASS");
        end else begin
            $display("FAIL: %0d errors detected", fail_cnt);
        end
        $finish;
    end
endmodule
