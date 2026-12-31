// =============================================================================
// tb_demo_sudoku.v
// Cycle-by-cycle RTL demo for sudoku_solver (9x9, BS=3) solving famous
// ultra-hard Sudoku puzzles via hardware constraint propagation (naked +
// hidden singles) and MRV depth-first backtracking.
//
// Captures the full 81-cell 9-bit candidate mask state (dut.B) on every clock
// cycle during the solve, verifies the final board via the hardware readout
// port (rd_cell -> rd_val), and writes:
//   - sudoku_trace.csv : cycle,event,guesses,sp,cell,mask_hex,fixed_val
//
// Usage (from repo root):
//   iverilog -g2005 -o /tmp/demo_sudoku.vvp \
//     benchmarks/sudoku_solver/tb_demo_sudoku.v \
//     benchmarks/sudoku_solver/sudoku_solver.v
//   mkdir -p demos/sudoku_solver
//   (cd demos/sudoku_solver && vvp -n /tmp/demo_sudoku.vvp)
// =============================================================================
`timescale 1ns/1ps

module tb_demo_sudoku;
    localparam BS    = 3;
    localparam N     = BS * BS;   // 9
    localparam NC    = N * N;     // 81
    localparam CW    = 7;
    localparam VW    = 4;
    localparam DEPTH = 64;
    localparam SW    = 6;

    // Must match sudoku_solver internal FSM encoding
    localparam S_IDLE = 2'd0, S_RUN = 2'd1, S_POP = 2'd2, S_POP2 = 2'd3;

    reg           clk = 0;
    reg           rst = 1;
    reg           ld_we = 0;
    reg  [CW-1:0] ld_cell = 0;
    reg  [VW-1:0] ld_val = 0;
    reg           start = 0;
    wire          done, solved, unsat;
    wire [15:0]   guesses;
    reg  [CW-1:0] rd_cell = 0;
    wire [VW-1:0] rd_val;

    always #5 clk = ~clk;

    sudoku_solver #(
        .BS    (BS),
        .CW    (CW),
        .VW    (VW),
        .DEPTH (DEPTH),
        .SW    (SW)
    ) dut (
        .clk     (clk),
        .rst     (rst),
        .ld_we   (ld_we),
        .ld_cell (ld_cell),
        .ld_val  (ld_val),
        .start   (start),
        .done    (done),
        .solved  (solved),
        .unsat   (unsat),
        .guesses (guesses),
        .rd_cell (rd_cell),
        .rd_val  (rd_val)
    );

    // Puzzle storage (0 = empty, 1..9 = given)
    integer givens [0:NC-1];
    integer hw_sol [0:NC-1];
    integer exp_sol [0:NC-1];

    integer fd;
    integer cyc, i, r, c, u, v, seen, errors;
    integer n_prop, n_guess, n_bt, max_sp;

    // Load Arto Inkala's 2012 "World's Hardest Sudoku" (21 givens)
    //   8 . . | . . . | . . .
    //   . . 3 | 6 . . | . . .
    //   . 7 . | . 9 . | 2 . .
    //   ------+-------+------
    //   . 5 . | . . 7 | . . .
    //   . . . | . 4 5 | 7 . .
    //   . . . | 1 . . | . 3 .
    //   ------+-------+------
    //   . . 1 | . . . | . 6 8
    //   . . 8 | 5 . . | . 1 .
    //   . 9 . | . . . | 4 . .
    task set_row_given;
        input integer row;
        input integer c0, c1, c2, c3, c4, c5, c6, c7, c8;
        begin
            givens[row*9 + 0] = c0; givens[row*9 + 1] = c1; givens[row*9 + 2] = c2;
            givens[row*9 + 3] = c3; givens[row*9 + 4] = c4; givens[row*9 + 5] = c5;
            givens[row*9 + 6] = c6; givens[row*9 + 7] = c7; givens[row*9 + 8] = c8;
        end
    endtask

    task set_row_exp;
        input integer row;
        input integer c0, c1, c2, c3, c4, c5, c6, c7, c8;
        begin
            exp_sol[row*9 + 0] = c0; exp_sol[row*9 + 1] = c1; exp_sol[row*9 + 2] = c2;
            exp_sol[row*9 + 3] = c3; exp_sol[row*9 + 4] = c4; exp_sol[row*9 + 5] = c5;
            exp_sol[row*9 + 6] = c6; exp_sol[row*9 + 7] = c7; exp_sol[row*9 + 8] = c8;
        end
    endtask

    task load_inkala_2012;
        begin
            set_row_given(0, 8,0,0, 0,0,0, 0,0,0);
            set_row_given(1, 0,0,3, 6,0,0, 0,0,0);
            set_row_given(2, 0,7,0, 0,9,0, 2,0,0);
            set_row_given(3, 0,5,0, 0,0,7, 0,0,0);
            set_row_given(4, 0,0,0, 0,4,5, 7,0,0);
            set_row_given(5, 0,0,0, 1,0,0, 0,3,0);
            set_row_given(6, 0,0,1, 0,0,0, 0,6,8);
            set_row_given(7, 0,0,8, 5,0,0, 0,1,0);
            set_row_given(8, 0,9,0, 0,0,0, 4,0,0);

            // Known unique solution for Inkala 2012
            set_row_exp(0, 8,1,2, 7,5,3, 6,4,9);
            set_row_exp(1, 9,4,3, 6,8,2, 1,7,5);
            set_row_exp(2, 6,7,5, 4,9,1, 2,8,3);
            set_row_exp(3, 1,5,4, 2,3,7, 8,9,6);
            set_row_exp(4, 3,6,9, 8,4,5, 7,2,1);
            set_row_exp(5, 2,8,7, 1,6,9, 5,3,4);
            set_row_exp(6, 5,2,1, 9,7,4, 3,6,8);
            set_row_exp(7, 4,3,8, 5,2,6, 9,1,7);
            set_row_exp(8, 7,9,6, 3,1,8, 4,5,2);
        end
    endtask

    // AI Escargot (Arto Inkala, 2006, 23 givens)
    task load_ai_escargot;
        begin
            set_row_given(0, 1,0,0, 0,0,7, 0,9,0);
            set_row_given(1, 0,3,0, 0,2,0, 0,0,8);
            set_row_given(2, 0,0,9, 6,0,0, 5,0,0);
            set_row_given(3, 0,0,5, 3,0,0, 9,0,0);
            set_row_given(4, 0,1,0, 0,8,0, 0,0,2);
            set_row_given(5, 6,0,0, 0,0,4, 0,0,0);
            set_row_given(6, 3,0,0, 0,0,0, 0,1,0);
            set_row_given(7, 0,4,0, 0,0,0, 0,0,7);
            set_row_given(8, 0,0,7, 0,0,0, 3,0,0);

            // Known unique solution for AI Escargot
            set_row_exp(0, 1,6,2, 8,5,7, 4,9,3);
            set_row_exp(1, 5,3,4, 1,2,9, 6,7,8);
            set_row_exp(2, 7,8,9, 6,4,3, 5,2,1);
            set_row_exp(3, 4,7,5, 3,1,2, 9,8,6);
            set_row_exp(4, 9,1,3, 5,8,6, 7,4,2);
            set_row_exp(5, 6,2,8, 7,9,4, 1,3,5);
            set_row_exp(6, 3,5,6, 4,7,8, 2,1,9);
            set_row_exp(7, 2,4,1, 9,3,5, 8,6,7);
            set_row_exp(8, 8,9,7, 2,6,1, 3,5,4);
        end
    endtask

    function integer decode_fixed;
        input [N-1:0] mask;
        integer d, cnt, val;
        begin
            cnt = 0;
            val = 0;
            for (d = 0; d < N; d = d + 1) begin
                if (mask[d]) begin
                    cnt = cnt + 1;
                    val = d + 1;
                end
            end
            decode_fixed = (cnt == 1) ? val : 0;
        end
    endfunction

    task dump_snapshot;
        input integer cyc_num;
        input [8*16-1:0] ev_str;
        integer ci, fv;
        reg [N-1:0] m;
        begin
            for (ci = 0; ci < NC; ci = ci + 1) begin
                m  = dut.B[N*ci +: N];
                fv = decode_fixed(m);
                $fwrite(fd, "%0d,%0s,%0d,%0d,%0d,%03x,%0d\n",
                        cyc_num, ev_str, dut.guesses, dut.sp, ci, m, fv);
            end
        end
    endtask

    reg [1:0] pre_st;
    reg       pre_contra, pre_all_fixed, pre_progress;
    reg [SW:0] pre_sp;
    reg [8*16-1:0] ev;
    integer which_puzzle;

    initial begin
        which_puzzle = 0;
        if ($value$plusargs("PUZZLE=%d", which_puzzle)) ;

        if (which_puzzle == 1) begin
            $display("=== sudoku_solver Demo: Arto Inkala's World's Hardest Sudoku (2012, 9x9) ===");
            load_inkala_2012;
        end else begin
            $display("=== sudoku_solver Demo: AI Escargot (Arto Inkala 2006, 9x9) ===");
            load_ai_escargot;
        end

        fd = $fopen("sudoku_trace.csv", "w");
        if (fd == 0) begin
            $display("FAIL: could not open sudoku_trace.csv");
            $finish;
        end
        $fwrite(fd, "cycle,event,guesses,sp,cell,mask_hex,fixed_val\n");

        // Reset DUT
        rst = 1;
        repeat (3) @(negedge clk);
        rst = 0;

        // Load all 81 cells via host interface
        for (i = 0; i < NC; i = i + 1) begin
            @(negedge clk);
            ld_we   = 1'b1;
            ld_cell = i[CW-1:0];
            ld_val  = givens[i][VW-1:0];
        end
        @(negedge clk);
        ld_we = 1'b0;

        // Pulse start (clears guesses=0, sp=0, enters S_RUN with initial givens in B)
        start = 1'b1;
        @(negedge clk);
        start = 1'b0;

        // Cycle 0 snapshot (initial givens loaded, guesses=0, sp=0)
        dump_snapshot(0, "INIT");

        cyc = 0;
        n_prop = 0;
        n_guess = 0;
        n_bt = 0;
        max_sp = 0;

        // Trace every single hardware clock cycle during solve
        while (!done && cyc < 5000) begin
            // Sample pre-posedge combinational decision signals
            pre_st        = dut.st;
            pre_contra    = dut.contra;
            pre_all_fixed = dut.all_fixed;
            pre_progress  = dut.progress;
            pre_sp        = dut.sp;

            @(posedge clk);
            #1;
            cyc = cyc + 1;

            if (dut.sp > max_sp) max_sp = dut.sp;

            if (pre_st == S_RUN) begin
                if (pre_contra) begin
                    ev = "BACKTRACK";
                    n_bt = n_bt + 1;
                end else if (pre_all_fixed) begin
                    ev = "SOLVED";
                end else if (pre_progress) begin
                    ev = "PROPAGATE";
                    n_prop = n_prop + 1;
                end else begin
                    ev = "GUESS";
                    n_guess = n_guess + 1;
                end
            end else begin
                // S_POP or S_POP2 stack-pop recovery cycle
                ev = "BACKTRACK";
            end

            dump_snapshot(cyc, ev);
            @(negedge clk);
        end

        $fclose(fd);

        $display("Solve finished: done=%0d solved=%0d unsat=%0d cycles=%0d guesses=%0d",
                 done, solved, unsat, cyc, guesses);
        $display("Event counts: PROPAGATE=%0d GUESS=%0d BACKTRACK_HITS=%0d MAX_STACK_DEPTH=%0d",
                 n_prop, n_guess, n_bt, max_sp);

        // Read back full board via hardware rd_cell / rd_val port and verify
        errors = 0;
        if (!(done && solved)) begin
            $display("FAIL: puzzle not solved!");
            errors = errors + 1;
        end

        for (i = 0; i < NC; i = i + 1) begin
            rd_cell = i[CW-1:0];
            @(negedge clk);
            hw_sol[i] = rd_val;
            if (givens[i] != 0 && hw_sol[i] != givens[i]) begin
                $display("FAIL cell %0d: given=%0d got=%0d", i, givens[i], hw_sol[i]);
                errors = errors + 1;
            end
            if (hw_sol[i] != exp_sol[i]) begin
                $display("FAIL cell %0d: expected=%0d got=%0d", i, exp_sol[i], hw_sol[i]);
                errors = errors + 1;
            end
        end

        // Independent Sudoku constraint verification (all 9 rows, 9 cols, 9 boxes)
        for (u = 0; u < 3 * N; u = u + 1) begin
            seen = 0;
            for (i = 0; i < N; i = i + 1) begin
                if (u < N) begin
                    r = u; c = i;
                end else if (u < 2 * N) begin
                    r = i; c = u - N;
                end else begin
                    r = ((u - 2*N) / BS) * BS + (i / BS);
                    c = ((u - 2*N) % BS) * BS + (i % BS);
                end
                v = hw_sol[r * N + c];
                if (v >= 1 && v <= N) seen = seen | (1 << (v - 1));
            end
            if (seen != ((1 << N) - 1)) begin
                $display("FAIL: unit %0d invalid (mask=%03x)", u, seen);
                errors = errors + 1;
            end
        end

        // Print solved grid nicely
        $display("Hardware solution:");
        for (r = 0; r < N; r = r + 1) begin
            $display("  %0d %0d %0d | %0d %0d %0d | %0d %0d %0d",
                     hw_sol[r*9+0], hw_sol[r*9+1], hw_sol[r*9+2],
                     hw_sol[r*9+3], hw_sol[r*9+4], hw_sol[r*9+5],
                     hw_sol[r*9+6], hw_sol[r*9+7], hw_sol[r*9+8]);
        end

        if (errors == 0)
            $display("PASS: Verified 9x9 Sudoku solution in %0d cycles (%0d guesses, %0d backtracks)",
                     cyc, guesses, n_bt);
        else
            $display("FAIL: %0d errors", errors);

        $finish;
    end
endmodule
