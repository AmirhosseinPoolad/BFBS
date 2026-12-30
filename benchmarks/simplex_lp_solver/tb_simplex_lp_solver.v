`timescale 1ns/1ps

module tb_simplex_lp_solver;
    localparam N_ROWS      = 16;
    localparam N_COLS      = 32;
    localparam PAR_COLS    = 4;
    localparam DATA_W      = 32;
    localparam FRAC_W      = 16;
    localparam ROW_W       = 5;
    localparam ROW_IDX_W   = 4;
    localparam COL_W       = 5;
    localparam PAR_W       = 2;
    localparam GRP_W       = 3;
    localparam TREE_STAGES = 4;

    localparam [1:0] STATUS_OPTIMAL   = 2'd0;
    localparam [1:0] STATUS_UNBOUNDED = 2'd1;
    localparam [1:0] STATUS_MAX_ITER  = 2'd2;

    reg                     clk;
    reg                     rst_n;
    reg                     start;
    reg                     cfg_bland_rule;
    reg  [ROW_W-1:0]        n_rows_cfg;
    reg  [COL_W:0]          n_cols_cfg;
    reg  [11:0]             max_iters;
    reg                     tab_we;
    reg                     basis_we;
    reg  [ROW_W-1:0]        tab_row;
    reg  [COL_W-1:0]        tab_col;
    reg  signed [DATA_W-1:0] tab_wdata;
    reg  [1:0]              rd_sel;

    wire                    done;
    wire [1:0]              status;
    wire [15:0]             iter_cnt;
    wire signed [DATA_W-1:0] obj_val;
    wire [15:0]             rd_data;

    simplex_lp_solver #(
        .N_ROWS      (N_ROWS),
        .N_COLS      (N_COLS),
        .PAR_COLS    (PAR_COLS),
        .DATA_W      (DATA_W),
        .FRAC_W      (FRAC_W),
        .ROW_W       (ROW_W),
        .ROW_IDX_W   (ROW_IDX_W),
        .COL_W       (COL_W),
        .PAR_W       (PAR_W),
        .GRP_W       (GRP_W),
        .TREE_STAGES (TREE_STAGES)
    ) dut (
        .clk            (clk),
        .rst_n          (rst_n),
        .start          (start),
        .cfg_bland_rule (cfg_bland_rule),
        .n_rows_cfg     (n_rows_cfg),
        .n_cols_cfg     (n_cols_cfg),
        .max_iters      (max_iters),
        .tab_we         (tab_we),
        .basis_we       (basis_we),
        .tab_row        (tab_row),
        .tab_col        (tab_col),
        .tab_wdata      (tab_wdata),
        .rd_sel         (rd_sel),
        .done           (done),
        .status         (status),
        .iter_cnt       (iter_cnt),
        .obj_val        (obj_val),
        .rd_data        (rd_data)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // -------------------------------------------------------------------------
    // Independent Double-Precision Reference Tableau & Golden Simplex Solver
    // -------------------------------------------------------------------------
    real    lp_A   [0:N_ROWS-1][0:N_COLS-1];
    real    lp_b   [0:N_ROWS-1];
    real    lp_c   [0:N_COLS-1];
    real    ref_T  [0:N_ROWS][0:N_COLS-1];
    integer ref_bas [0:N_ROWS-1];
    integer ref_status;
    integer ref_iters;
    real    ref_obj;
    real    hw_x   [0:N_COLS-1];

    integer fail_cnt;
    integer rng_state;

    function signed [31:0] real_to_q16;
        input real v;
        real scaled;
        begin
            scaled = v * 65536.0;
            if (scaled >= 0.0)
                real_to_q16 = $rtoi(scaled + 0.5);
            else
                real_to_q16 = -$rtoi(-scaled + 0.5);
        end
    endfunction

    function real q16_to_real;
        input signed [31:0] x;
        begin
            q16_to_real = $itor(x) / 65536.0;
        end
    endfunction

    function real fabs_r;
        input real x;
        begin
            fabs_r = (x < 0.0) ? -x : x;
        end
    endfunction

    function integer next_rand;
        input integer dummy;
        begin
            rng_state = (rng_state * 1103515245 + 12345) & 32'h7FFFFFFF;
            next_rand = rng_state;
        end
    endfunction

    // Independent double-precision canonical tableau Simplex solver
    task run_golden_simplex;
        input integer m;          // constraint rows
        input integer n_vars;     // decision variables
        input integer use_bland;
        input integer it_limit;
        integer n_cols, r, c, iter, pcol, prow;
        real best_rc, best_ratio, ratio, piv, fac, eps_rc, eps_piv;
        integer found, done_flag;
        begin
            n_cols  = n_vars + m + 1;
            eps_rc  = 1.0e-9;
            eps_piv = 1.0e-9;

            // Build canonical tableau
            for (c = 0; c < n_cols; c = c + 1) begin
                ref_T[0][c] = 0.0;
            end
            for (c = 0; c < n_vars; c = c + 1) begin
                ref_T[0][c] = -lp_c[c];
            end
            for (r = 0; r < m; r = r + 1) begin
                for (c = 0; c < n_cols; c = c + 1) begin
                    ref_T[r+1][c] = 0.0;
                end
                for (c = 0; c < n_vars; c = c + 1) begin
                    ref_T[r+1][c] = lp_A[r][c];
                end
                ref_T[r+1][n_vars + r] = 1.0;
                ref_T[r+1][n_cols - 1] = lp_b[r];
                ref_bas[r] = n_vars + r;
            end

            ref_status = STATUS_OPTIMAL;
            ref_iters  = 0;
            done_flag  = 0;

            for (iter = 0; iter <= it_limit && !done_flag; iter = iter + 1) begin
                // Phase 1: Pricing
                pcol    = -1;
                best_rc = 0.0;
                for (c = 0; c < n_cols - 1; c = c + 1) begin
                    if (ref_T[0][c] < -eps_rc) begin
                        if (use_bland) begin
                            if (pcol < 0) begin
                                pcol    = c;
                                best_rc = ref_T[0][c];
                            end
                        end else begin
                            if (pcol < 0 || ref_T[0][c] < best_rc) begin
                                pcol    = c;
                                best_rc = ref_T[0][c];
                            end
                        end
                    end
                end

                if (pcol < 0) begin
                    ref_status = STATUS_OPTIMAL;
                    ref_iters  = iter;
                    done_flag  = 1;
                end else if (iter >= it_limit) begin
                    ref_status = STATUS_MAX_ITER;
                    ref_iters  = iter;
                    done_flag  = 1;
                end else begin
                    // Phase 2: Ratio test
                    prow       = -1;
                    best_ratio = 1.0e30;
                    found      = 0;
                    for (r = 0; r < m; r = r + 1) begin
                        if (ref_T[r+1][pcol] > eps_piv) begin
                            ratio = ref_T[r+1][n_cols-1] / ref_T[r+1][pcol];
                            if (ratio < 0.0) ratio = 0.0;
                            if (!found) begin
                                found      = 1;
                                prow       = r;
                                best_ratio = ratio;
                            end else if (ratio < best_ratio - 1.0e-12) begin
                                prow       = r;
                                best_ratio = ratio;
                            end else if (fabs_r(ratio - best_ratio) <= 1.0e-12) begin
                                if (use_bland) begin
                                    if (ref_bas[r] < ref_bas[prow]) begin
                                        prow = r;
                                    end
                                end
                            end
                        end
                    end

                    if (!found) begin
                        ref_status = STATUS_UNBOUNDED;
                        ref_iters  = iter;
                        done_flag  = 1;
                    end else begin
                        // Phase 3 & 4: Gauss-Jordan Pivot
                        piv = ref_T[prow+1][pcol];
                        for (c = 0; c < n_cols; c = c + 1) begin
                            ref_T[prow+1][c] = ref_T[prow+1][c] / piv;
                        end
                        for (r = 0; r <= m; r = r + 1) begin
                            if (r != prow + 1) begin
                                fac = ref_T[r][pcol];
                                for (c = 0; c < n_cols; c = c + 1) begin
                                    ref_T[r][c] = ref_T[r][c] - fac * ref_T[prow+1][c];
                                end
                            end
                        end
                        ref_bas[prow] = pcol;
                    end
                end
            end

            ref_obj = ref_T[0][n_cols - 1];
        end
    endtask

    // -------------------------------------------------------------------------
    // DUT Bus Helper Tasks
    // -------------------------------------------------------------------------
    task dut_read_tab;
        input  integer r;
        input  integer c;
        output signed [31:0] val;
        reg [15:0] lo_half;
        reg [15:0] hi_half;
        begin
            @(negedge clk);
            tab_row = r[ROW_W-1:0];
            tab_col = c[COL_W-1:0];
            rd_sel  = 2'd0;
            @(posedge clk);
            @(posedge clk);
            #1;
            lo_half = rd_data;

            @(negedge clk);
            rd_sel  = 2'd1;
            @(posedge clk);
            @(posedge clk);
            #1;
            hi_half = rd_data;

            val = $signed({hi_half, lo_half});
        end
    endtask

    task dut_read_basis;
        input  integer r_idx;
        output integer col_idx;
        begin
            @(negedge clk);
            tab_row = r_idx[ROW_W-1:0];
            tab_col = {COL_W{1'b0}};
            rd_sel  = 2'd2;
            @(posedge clk);
            @(posedge clk);
            #1;
            col_idx = rd_data[COL_W-1:0];
        end
    endtask

    // Load canonical LP (A, b, c) into DUT BRAMs and basis registers (1 cycle/entry)
    task load_lp_to_dut;
        input integer m;
        input integer n_vars;
        integer n_cols, r, c;
        begin
            n_cols = n_vars + m + 1;
            // Objective row 0
            for (c = 0; c < n_cols; c = c + 1) begin
                @(negedge clk);
                tab_we    = 1'b1;
                basis_we  = 1'b0;
                tab_row   = {ROW_W{1'b0}};
                tab_col   = c[COL_W-1:0];
                tab_wdata = (c < n_vars) ? real_to_q16(-lp_c[c]) : 32'sd0;
            end
            // Constraint rows 1..m
            for (r = 0; r < m; r = r + 1) begin
                for (c = 0; c < n_cols; c = c + 1) begin
                    @(negedge clk);
                    tab_we   = 1'b1;
                    basis_we = 1'b0;
                    tab_row  = (r + 1);
                    tab_col  = c[COL_W-1:0];
                    if (c < n_vars)
                        tab_wdata = real_to_q16(lp_A[r][c]);
                    else if (c == n_vars + r)
                        tab_wdata = 32'sd65536;
                    else if (c == n_cols - 1)
                        tab_wdata = real_to_q16(lp_b[r]);
                    else
                        tab_wdata = 32'sd0;
                end
            end
            // Initial slack basis
            for (r = 0; r < m; r = r + 1) begin
                @(negedge clk);
                tab_we    = 1'b0;
                basis_we  = 1'b1;
                tab_row   = r[ROW_W-1:0];
                tab_col   = {COL_W{1'b0}};
                tab_wdata = n_vars + r;
            end
            @(negedge clk);
            tab_we   = 1'b0;
            basis_we = 1'b0;
        end
    endtask

    task run_dut_solve;
        input integer m;
        input integer n_vars;
        input integer use_bland;
        input integer it_limit;
        integer n_cols, cyc;
        begin
            n_cols = n_vars + m + 1;
            @(negedge clk);
            n_rows_cfg     = m[ROW_W-1:0];
            n_cols_cfg     = n_cols[COL_W:0];
            max_iters      = it_limit[11:0];
            cfg_bland_rule = use_bland[0];
            start          = 1'b1;
            @(posedge clk);
            @(negedge clk);
            start          = 1'b0;

            cyc = 0;
            while (!done && cyc < 500000) begin
                @(posedge clk);
                cyc = cyc + 1;
            end
            if (!done) begin
                $display("FAIL: DUT timed out after %0d cycles", cyc);
                fail_cnt = fail_cnt + 1;
            end
            @(posedge clk);
        end
    endtask

    // Read primal solution x[0..n_vars-1] from DUT and verify feasibility + c^T x
    task check_primal_solution;
        input integer m;
        input integer n_vars;
        input real    tol_feas;
        input real    tol_obj;
        integer n_cols, r, j, bcol;
        reg signed [31:0] rhs_fx;
        real lhs, cx, hw_obj_r, err_feas, err_obj;
        begin
            n_cols = n_vars + m + 1;
            for (j = 0; j < n_vars; j = j + 1) begin
                hw_x[j] = 0.0;
            end
            for (r = 0; r < m; r = r + 1) begin
                dut_read_basis(r, bcol);
                dut_read_tab(r + 1, n_cols - 1, rhs_fx);
                if (bcol < n_vars) begin
                    hw_x[bcol] = q16_to_real(rhs_fx);
                end
                if (q16_to_real(rhs_fx) < -tol_feas) begin
                    $display("FAIL: negative basic var row %0d (col %0d) = %f",
                             r, bcol, q16_to_real(rhs_fx));
                    fail_cnt = fail_cnt + 1;
                end
            end

            // Check A x <= b
            for (r = 0; r < m; r = r + 1) begin
                lhs = 0.0;
                for (j = 0; j < n_vars; j = j + 1) begin
                    lhs = lhs + lp_A[r][j] * hw_x[j];
                end
                err_feas = lhs - lp_b[r];
                if (err_feas > tol_feas) begin
                    $display("FAIL: constraint %0d violated: Ax=%f > b=%f (err=%f)",
                             r, lhs, lp_b[r], err_feas);
                    fail_cnt = fail_cnt + 1;
                end
            end

            // Check c^T x matches obj_val
            cx = 0.0;
            for (j = 0; j < n_vars; j = j + 1) begin
                cx = cx + lp_c[j] * hw_x[j];
            end
            hw_obj_r = q16_to_real(obj_val);
            err_obj  = fabs_r(cx - hw_obj_r);
            if (err_obj > tol_obj) begin
                $display("FAIL: c^T x (%f) != obj_val (%f), err=%f", cx, hw_obj_r, err_obj);
                fail_cnt = fail_cnt + 1;
            end
        end
    endtask

    task clear_lp;
        integer r, c;
        begin
            for (r = 0; r < N_ROWS; r = r + 1) begin
                lp_b[r] = 0.0;
                for (c = 0; c < N_COLS; c = c + 1) begin
                    lp_A[r][c] = 0.0;
                end
            end
            for (c = 0; c < N_COLS; c = c + 1) begin
                lp_c[c] = 0.0;
            end
        end
    endtask

    // -------------------------------------------------------------------------
    // Main Test Sequence
    // -------------------------------------------------------------------------
    integer r_i, c_j, rnd_v;
    real hw_obj_r, rel_err, row_sum;

    initial begin
        fail_cnt       = 0;
        rng_state      = 32'h1357_2468;
        rst_n          = 1'b0;
        start          = 1'b0;
        cfg_bland_rule = 1'b0;
        n_rows_cfg     = 5'd1;
        n_cols_cfg     = 6'd2;
        max_iters      = 12'd100;
        tab_we         = 1'b0;
        basis_we       = 1'b0;
        tab_row        = 5'd0;
        tab_col        = 5'd0;
        tab_wdata      = 32'sd0;
        rd_sel         = 2'd0;

        repeat (5) @(posedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);

        // =====================================================================
        // TEST 1: Textbook 2-variable, 3-constraint LP
        //   max 3*x1 + 5*x2
        //   s.t. x1 <= 4, 2*x2 <= 12, 3*x1 + 2*x2 <= 18, x1,x2 >= 0
        //   Exact optimum: x1 = 2, x2 = 6, z = 36
        // =====================================================================
        clear_lp();
        lp_c[0] = 3.0; lp_c[1] = 5.0;
        lp_A[0][0] = 1.0; lp_A[0][1] = 0.0; lp_b[0] = 4.0;
        lp_A[1][0] = 0.0; lp_A[1][1] = 2.0; lp_b[1] = 12.0;
        lp_A[2][0] = 3.0; lp_A[2][1] = 2.0; lp_b[2] = 18.0;

        run_golden_simplex(3, 2, 0, 100);
        load_lp_to_dut(3, 2);
        run_dut_solve(3, 2, 0, 100);

        hw_obj_r = q16_to_real(obj_val);
        $display("[Test 1] Textbook 2x3: status=%0d iters=%0d hw_obj=%f ref_obj=%f",
                 status, iter_cnt, hw_obj_r, ref_obj);
        if (status !== STATUS_OPTIMAL || fabs_r(hw_obj_r - ref_obj) > 1.0e-3 || fabs_r(hw_obj_r - 36.0) > 1.0e-3) begin
            $display("FAIL: Test 1 mismatch (hw=%f ref=%f)", hw_obj_r, ref_obj);
            fail_cnt = fail_cnt + 1;
        end
        check_primal_solution(3, 2, 1.0e-3, 1.0e-3);
        if (fabs_r(hw_x[0] - 2.0) > 1.0e-3 || fabs_r(hw_x[1] - 6.0) > 1.0e-3) begin
            $display("FAIL: Test 1 primal x=(%f, %f) expected (2, 6)", hw_x[0], hw_x[1]);
            fail_cnt = fail_cnt + 1;
        end

        // =====================================================================
        // TEST 2: Beale's 1955 Degenerate Cycling LP (Dantzig vs Bland)
        //   max 0.75*x1 - 20*x2 + 0.5*x3 - 6*x4
        //   s.t. 0.25*x1 - 8*x2 - x3 + 9*x4 <= 0
        //        0.5*x1 - 12*x2 - 0.5*x3 + 3*x4 <= 0
        //        x3 <= 1, x >= 0
        //   Dantzig cycles (period 6 -> STATUS_MAX_ITER); Bland solves to z=1.25
        // =====================================================================
        clear_lp();
        lp_c[0] =  0.75; lp_c[1] = -20.0; lp_c[2] =  0.5; lp_c[3] = -6.0;
        lp_A[0][0] = 0.25; lp_A[0][1] =  -8.0; lp_A[0][2] = -1.0; lp_A[0][3] = 9.0; lp_b[0] = 0.0;
        lp_A[1][0] = 0.5;  lp_A[1][1] = -12.0; lp_A[1][2] = -0.5; lp_A[1][3] = 3.0; lp_b[1] = 0.0;
        lp_A[2][0] = 0.0;  lp_A[2][1] =   0.0; lp_A[2][2] =  1.0; lp_A[2][3] = 0.0; lp_b[2] = 1.0;

        // 2A: Dantzig cycles -> hits max_iters=24
        run_golden_simplex(3, 4, 0, 24);
        load_lp_to_dut(3, 4);
        run_dut_solve(3, 4, 0, 24);
        $display("[Test 2A] Beale LP (Dantzig): status=%0d iters=%0d (ref_status=%0d)",
                 status, iter_cnt, ref_status);
        if (status !== STATUS_MAX_ITER || iter_cnt !== 16'd24 || ref_status !== STATUS_MAX_ITER) begin
            $display("FAIL: Test 2A expected Dantzig cycling STATUS_MAX_ITER");
            fail_cnt = fail_cnt + 1;
        end

        // 2B: Bland breaks cycling -> STATUS_OPTIMAL, z = 1.25
        run_golden_simplex(3, 4, 1, 50);
        load_lp_to_dut(3, 4);
        run_dut_solve(3, 4, 1, 50);
        hw_obj_r = q16_to_real(obj_val);
        $display("[Test 2B] Beale LP (Bland):   status=%0d iters=%0d hw_obj=%f ref_obj=%f",
                 status, iter_cnt, hw_obj_r, ref_obj);
        if (status !== STATUS_OPTIMAL || fabs_r(hw_obj_r - ref_obj) > 1.0e-3 || fabs_r(hw_obj_r - 1.25) > 1.0e-3) begin
            $display("FAIL: Test 2B Bland anti-cycling mismatch (hw=%f ref=%f)", hw_obj_r, ref_obj);
            fail_cnt = fail_cnt + 1;
        end
        check_primal_solution(3, 4, 1.0e-3, 1.0e-3);

        // =====================================================================
        // TEST 3: Unbounded LP
        //   max 2*x1 + x2
        //   s.t. -x1 + x2 <= 1, x1 - 2*x2 <= 2, x1,x2 >= 0
        // =====================================================================
        clear_lp();
        lp_c[0] = 2.0; lp_c[1] = 1.0;
        lp_A[0][0] = -1.0; lp_A[0][1] =  1.0; lp_b[0] = 1.0;
        lp_A[1][0] =  1.0; lp_A[1][1] = -2.0; lp_b[1] = 2.0;

        run_golden_simplex(2, 2, 0, 100);
        load_lp_to_dut(2, 2);
        run_dut_solve(2, 2, 0, 100);
        $display("[Test 3] Unbounded LP: status=%0d iters=%0d (ref_status=%0d)",
                 status, iter_cnt, ref_status);
        if (status !== STATUS_UNBOUNDED || ref_status !== STATUS_UNBOUNDED) begin
            $display("FAIL: Test 3 expected STATUS_UNBOUNDED");
            fail_cnt = fail_cnt + 1;
        end

        // =====================================================================
        // TEST 4: 10-constraint x 16-variable Random Feasible LP
        //   n_rows_cfg = 10, n_cols_cfg = 16 + 10 + 1 = 27 (7 column groups)
        //   Verified against double-precision Simplex + primal feasibility Ax<=b
        // =====================================================================
        clear_lp();
        for (c_j = 0; c_j < 16; c_j = c_j + 1) begin
            rnd_v = next_rand(0);
            lp_c[c_j] = $itor(1 + ((rnd_v >> 8) % 16)) * 0.25;
        end
        for (r_i = 0; r_i < 10; r_i = r_i + 1) begin
            row_sum = 0.0;
            for (c_j = 0; c_j < 16; c_j = c_j + 1) begin
                rnd_v = next_rand(0);
                // Well-conditioned positive matrix (sparse + diagonal dominance)
                if (c_j == r_i || c_j == ((r_i + 6) % 16)) begin
                    lp_A[r_i][c_j] = 1.0 + $itor((rnd_v >> 10) % 4) * 0.25;
                end else if (((rnd_v >> 16) % 5) == 0) begin
                    lp_A[r_i][c_j] = $itor(1 + ((rnd_v >> 6) % 6)) * 0.25;
                end else begin
                    lp_A[r_i][c_j] = 0.0;
                end
                row_sum = row_sum + lp_A[r_i][c_j];
            end
            rnd_v = next_rand(0);
            lp_b[r_i] = 2.0 + $itor((rnd_v >> 10) % 12) * 0.5;
        end

        run_golden_simplex(10, 16, 0, 200);
        load_lp_to_dut(10, 16);
        run_dut_solve(10, 16, 0, 200);

        hw_obj_r = q16_to_real(obj_val);
        rel_err  = fabs_r(hw_obj_r - ref_obj) / (fabs_r(ref_obj) > 1.0 ? fabs_r(ref_obj) : 1.0);
        $display("[Test 4] 10x16 Random LP: status=%0d iters=%0d (ref=%0d) hw_obj=%f ref_obj=%f rel_err=%e",
                 status, iter_cnt, ref_iters, hw_obj_r, ref_obj, rel_err);
        if (status !== STATUS_OPTIMAL || ref_status !== STATUS_OPTIMAL) begin
            $display("FAIL: Test 4 expected STATUS_OPTIMAL (hw=%0d ref=%0d)", status, ref_status);
            fail_cnt = fail_cnt + 1;
        end
        if (rel_err > 2.0e-3) begin
            $display("FAIL: Test 4 objective relative error too large: %e", rel_err);
            fail_cnt = fail_cnt + 1;
        end
        check_primal_solution(10, 16, 5.0e-3, 5.0e-3);

        // =====================================================================
        // TEST 5: STATUS_MAX_ITER Stop on Full 16-Row x 32-Col Capacity LP
        //   n_rows_cfg = 16, n_vars = 15, n_cols_cfg = 15 + 16 + 1 = 32
        //   max_iters = 5 -> verifies full-width/full-depth hardware + MAX_ITER
        // =====================================================================
        clear_lp();
        for (c_j = 0; c_j < 15; c_j = c_j + 1) begin
            rnd_v = next_rand(0);
            lp_c[c_j] = 1.0 + $itor((rnd_v >> 8) % 8) * 0.25;
        end
        for (r_i = 0; r_i < 16; r_i = r_i + 1) begin
            for (c_j = 0; c_j < 15; c_j = c_j + 1) begin
                rnd_v = next_rand(0);
                if (c_j == r_i || (r_i == 15 && c_j == 14)) begin
                    lp_A[r_i][c_j] = 1.5;
                end else if (((rnd_v >> 16) % 6) == 0) begin
                    lp_A[r_i][c_j] = 0.5;
                end else begin
                    lp_A[r_i][c_j] = 0.0;
                end
            end
            lp_b[r_i] = 4.0;
        end

        run_golden_simplex(16, 15, 0, 5);
        load_lp_to_dut(16, 15);
        run_dut_solve(16, 15, 0, 5);

        hw_obj_r = q16_to_real(obj_val);
        $display("[Test 5] 16x32 MAX_ITER=5: status=%0d iters=%0d hw_obj=%f ref_obj=%f",
                 status, iter_cnt, hw_obj_r, ref_obj);
        if (status !== STATUS_MAX_ITER || iter_cnt !== 16'd5 || ref_status !== STATUS_MAX_ITER) begin
            $display("FAIL: Test 5 expected STATUS_MAX_ITER at iter=5");
            fail_cnt = fail_cnt + 1;
        end
        if (fabs_r(hw_obj_r - ref_obj) > 5.0e-3) begin
            $display("FAIL: Test 5 partial objective mismatch (hw=%f ref=%f)", hw_obj_r, ref_obj);
            fail_cnt = fail_cnt + 1;
        end

        if (fail_cnt == 0) begin
            $display("PASS");
        end else begin
            $display("FAIL: %0d errors", fail_cnt);
        end
        $finish;
    end
endmodule
