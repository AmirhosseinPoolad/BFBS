// Self-checking TB for sudoku_solver: 9x9 puzzles (BS = 3; -DTB_BS=4 for 16x16) from
// gen_puzzles.py: solvable puzzles from 60% givens down to an empty grid (solutions need not
// be unique) and puzzles proven unsat by an exhaustive DFS. Solved grids are checked for
// validity (every row/column/box a permutation) and agreement with the givens; unsat puzzles
// must report unsat.
`timescale 1ns/1ps
`ifndef TB_BS
`define TB_BS 3
`endif
module tb_sudoku_solver;
    localparam BS = `TB_BS, N = BS * BS, NC = N * N;
    localparam CW = (BS == 3) ? 7 : (BS == 4) ? 8 : 10, VW = (BS == 3) ? 4 : 5;
    reg clk = 0, rst = 1;
    always #5 clk = ~clk;
    reg ld_we = 0, start = 0;
    reg [CW-1:0] ld_cell = 0, rd_cell = 0; reg [VW-1:0] ld_val = 0;
    wire done, solved, unsat; wire [15:0] guesses; wire [VW-1:0] rd_val;
    sudoku_solver #(.BS(BS), .CW(CW), .VW(VW), .DEPTH(64), .SW(6)) dut(.clk(clk), .rst(rst), .ld_we(ld_we),
        .ld_cell(ld_cell), .ld_val(ld_val), .start(start), .done(done), .solved(solved), .unsat(unsat),
        .guesses(guesses), .rd_cell(rd_cell), .rd_val(rd_val));
    reg [7:0] pz [0:200000];
    integer g [0:NC-1];
    integer np, k, i, base, st, errors, cyc, r, c, v, seen, u;
    initial begin
        if (BS == 3) $readmemh("puzzles_3.hex", pz); else if (BS == 4) $readmemh("puzzles_4.hex", pz); else $readmemh("puzzles_5.hex", pz);
        np = pz[0]; errors = 0;
        repeat (3) @(negedge clk); rst = 0;
        for (k = 0; k < np; k = k + 1) begin
            base = 1 + k * (NC + 1); st = pz[base];
            for (i = 0; i < NC; i = i + 1) begin
                @(negedge clk); ld_we = 1; ld_cell = i; ld_val = pz[base + 1 + i];
            end
            @(negedge clk); ld_we = 0; start = 1; @(negedge clk); start = 0;
            cyc = 0;
            while (!done && cyc < 200000) begin @(negedge clk); cyc = cyc + 1; end
            if (st == 0) begin
                if (!(done && unsat)) begin errors = errors + 1; $display("FAIL puzzle %0d: expected unsat", k); end
            end else if (!(done && solved)) begin
                errors = errors + 1; $display("FAIL puzzle %0d: not solved (done %0d unsat %0d)", k, done, unsat);
            end else begin
                for (i = 0; i < NC; i = i + 1) begin
                    rd_cell = i; @(negedge clk); g[i] = rd_val;
                    if (pz[base + 1 + i] != 0 && g[i] != pz[base + 1 + i]) begin
                        errors = errors + 1; $display("FAIL puzzle %0d cell %0d: given %0d got %0d", k, i, pz[base + 1 + i], g[i]);
                    end
                end
                for (u = 0; u < 3 * N; u = u + 1) begin
                    seen = 0;
                    for (i = 0; i < N; i = i + 1) begin
                        if (u < N) begin r = u; c = i; end
                        else if (u < 2 * N) begin r = i; c = u - N; end
                        else begin r = ((u - 2*N) / BS) * BS + i / BS; c = ((u - 2*N) % BS) * BS + i % BS; end
                        v = g[r * N + c];
                        if (v >= 1 && v <= N) seen = seen | (1 << (v - 1));
                    end
                    if (seen != (1 << N) - 1) begin errors = errors + 1; $display("FAIL puzzle %0d: unit %0d invalid", k, u); end
                end
            end
            $display("puzzle %0d: %s after %0d clocks, %0d guesses", k, solved ? "solved" : unsat ? "unsat" : "timeout", cyc, guesses);
        end
        if (errors == 0) $display("PASS (%0d %0dx%0d puzzles)", np, N, N);
        else $display("FAIL: %0d errors", errors);
        $finish;
    end
endmodule
