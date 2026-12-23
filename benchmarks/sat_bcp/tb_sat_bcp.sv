// Self-checking testbench for sat_bcp: a small solver (NV=16, NC=64) and the default one
// (NV=256, NC=1024) run the programs of gen_cnf.py (small.hex, full.hex; word format there).
//  - sat/unsat, decision and conflict counts and every solution, in order, against the software DPLL
//  - implied-assignment and clock statistics against counters on the bus and on busy
//  - every model against the clauses kept by the testbench
//  - enumeration: number of solutions, pairwise disjoint, together exactly the brute-force count
//  - inside the solver: the array is truly quiescent whenever it decides or reports sat
//  - directed: errors, command gating, ABORT and rst at random points of a search
`timescale 1ns/1ps

module sat_run #(
    parameter int NV = 16,
    parameter int NC = 64,
    parameter string FILE = "small.hex",
    parameter int DIRECTED = 1
) (input logic clk, input logic go, output logic done, output int errors, output int checks);
    localparam int VW = $clog2(NV), CW = $clog2(NC), K = 4;
    localparam int NI = (NC - 1) / 3;

    logic          rst = 1, cl_valid = 0, cl_ready, cl_end = 0, cl_neg = 0, cmd_valid = 0;
    logic [VW-1:0] cl_var = 0, rd_var = 0;
    logic [1:0]    cmd_op = 0, stat_sel = 0;
    logic          busy, sat, unsat, err, rd_assigned, rd_value;
    logic [CW:0]   num_clauses;
    logic [31:0]   stat;

    generate if (NV == 256 && NC == 1024) begin : g_d
        sat_bcp dut (.*);                               // default parameters
    end else begin : g_d
        sat_bcp #(.NV(NV), .NC(NC), .K(K)) dut (.*);
    end endgenerate

    // ---------------------------------------------------------------- stimulus on negedge
    logic [31:0] prog [0:65535];
    logic [8:0]  cls [0:4*NC-1];                        // {neg, var}
    integer      len [0:NC-1];
    integer      ncl, pc, seed, fd;
    logic [NV-1:0] m_a, m_v;
    logic [NV-1:0] cube_a [0:4095], cube_v [0:4095];

    task fail(input [8*40-1:0] what, input integer got, input integer want);
        begin
            errors = errors + 1;
            if (errors < 20) $display("FAIL NC=%0d pc=%0d %0s: got %0d, expected %0d", NC, pc, what, got, want);
            $fflush;
        end
    endtask
    task check(input [8*40-1:0] what, input integer got, input integer want);
        begin checks = checks + 1; if (got !== want) fail(what, got, want); end
    endtask

    task beat(input e, input [8:0] lit);
        begin
            while ($urandom(seed) % 4 == 0) @(negedge clk);
            cl_valid = 1; cl_end = e; cl_neg = lit[8]; cl_var = lit[VW-1:0];
            #1 while (!cl_ready) begin @(negedge clk); #1; end
            @(negedge clk);
            cl_valid = 0; cl_neg = $urandom(seed); cl_var = $urandom(seed);
        end
    endtask
    task cmd(input [1:0] op);
        begin cmd_valid = 1; cmd_op = op; @(negedge clk); cmd_valid = 0; end
    endtask
    task finish_search;
        integer t;
        begin
            t = 0;
            while (busy && t < 2000000) begin @(negedge clk); t = t + 1; end
            check("search ends", busy, 0);
        end
    endtask
    task read_model;                                    // and compare with the clauses
        integer i, j, bad; logic ok; logic [8:0] x;
        begin
            for (i = 0; i <= NV; i = i + 1) begin
                rd_var = i;
                @(negedge clk);
                if (i < NV) begin m_a[i] = rd_assigned; m_v[i] = rd_value; end
            end
            bad = 0;
            for (i = 0; i < ncl; i = i + 1) begin
                ok = 0;
                for (j = 0; j < len[i]; j = j + 1) begin
                    x = cls[4*i+j];
                    if (m_a[x[VW-1:0]] === 1'b1 && m_v[x[VW-1:0]] === !x[8]) ok = 1;
                end
                if (!ok) bad = bad + 1;
            end
            check("clauses not satisfied by the model", bad, 0);
        end
    endtask
    // expected solution at prog[at], see gen_cnf.py
    localparam int NW = (NV + 31) / 32;
    logic [32*NW-1:0] x_a, x_v;
    task check_cube(input integer at);
        integer i;
        begin
            for (i = 0; i < NW; i = i + 1) begin x_a[32*i +: 32] = prog[at+i]; x_v[32*i +: 32] = prog[at+NW+i]; end
            check("solution, assigned variables", m_a === x_a[NV-1:0], 1);
            check("solution, values", m_v === x_v[NV-1:0], 1);
        end
    endtask
    // Every assignment on the bus is a decision, an implied one or a flip. Each conflict and each
    // NEXT is followed by one flip, except the last one before unsat.
    task check_stats(input integer dec, input integer conf, input integer nexts);
        begin
            stat_sel = 2; #1 check("implied", stat, n_set - dec - (conf + nexts - unsat));
            stat_sel = 3; #1 check("busy clocks", stat, t_busy);
            @(negedge clk);                             // realign the stimulus after the delays
        end
    endtask
    task check_counts(input integer dec, input integer conf);
        begin
            stat_sel = 0; #1 check("decisions", stat, dec);
            stat_sel = 1; #1 check("conflicts", stat, conf);
        end
    endtask
    function integer weight(input [NV-1:0] a);          // 2^(free variables)
        integer i;
        begin weight = 1; for (i = 0; i < NV; i = i + 1) if (!a[i]) weight = weight * 2; end
    endfunction

    task enumerate(input integer at, input integer total, input integer cubes, input integer dec, input integer conf);
        integer n, sum, i, overlap;
        begin
            n = 0; sum = 0; overlap = 0;
            cmd(1); finish_search;
            while (sat === 1'b1 && n < 4096) begin
                check("unsat with sat", unsat, 0);
                read_model;
                if (n < cubes) check_cube(at + 2*NW*n);
                for (i = 0; i < n; i = i + 1)
                    if ((m_a & cube_a[i] & (m_v ^ cube_v[i])) == 0) overlap = overlap + 1;
                cube_a[n] = m_a; cube_v[n] = m_v;
                n = n + 1; sum = sum + weight(m_a);
                cmd(2); finish_search;
            end
            check("unsat at the end", unsat, 1);
            check("solutions", n, cubes);
            check("satisfying assignments", sum, total);
            check("overlapping solutions", overlap, 0);
            check_counts(dec, conf);
            check_stats(dec, conf, n);
        end
    endtask

    integer nexts;
    task run_program(input integer stop);               // stop: words to execute
        logic [31:0] w;
        begin
            w = prog[pc];
            while (w[31:28] != 0 && pc < stop) begin
                case (w[31:28])
                    1: begin beat(0, w[8:0]); cls[4*ncl+len[ncl]] = w[8:0]; len[ncl] = len[ncl] + 1; end
                    2: begin beat(1, 0); ncl = ncl + 1; if (ncl < NC) len[ncl] = 0; end
                    3: begin cmd(0); ncl = 0; len[0] = 0; end
                    4, 5: begin
                        #1 check("clauses stored", num_clauses, ncl);
                        cmd(w[31:28] == 4 ? 1 : 2); finish_search;
                        check("sat", sat, w[0]); check("unsat", unsat, !w[0]);
                        check_counts(prog[pc+1], prog[pc+2]);
                        nexts = w[31:28] == 4 ? 0 : nexts + 1;
                        check_stats(prog[pc+1], prog[pc+2], nexts);
                        if (sat) begin read_model; check_cube(pc + 3); end
                        stat_sel = 2; #1
                        if (NC > 64) $display("  sat=%0d decisions=%0d conflicts=%0d implied=%0d", w[0],
                                              prog[pc+1], prog[pc+2], stat);
                        stat_sel = 3; #1 if (NC > 64) begin $display("  clocks=%0d", stat); $fflush; end
                        pc = pc + 2 + (w[0] ? 2*NW : 0);
                    end
                    6: begin
                        #1 check("clauses stored", num_clauses, ncl);
                        enumerate(pc + 5, prog[pc+1], prog[pc+2], prog[pc+3], prog[pc+4]);
                        pc = pc + 4 + 2*NW*prog[pc+2];
                    end
                    default: fail("program word", w, 0);
                endcase
                pc = pc + 1;
                w = prog[pc];
            end
        end
    endtask

    // ------------------------------------------------- quiescence and state invariants
    logic [NC-1:0] st_bad;                              // unit or falsified by the clause list
    integer        qi, qj, qfree; logic qsat;
    logic [8:0]    ql;
    wire [3:0]     st = g_d.dut.state;
    wire           at_decision = (st == g_d.dut.S_FETCH) || (st == g_d.dut.S_SAT);
    logic          was = 0;
    integer        n_quiet = 0;
    always @(negedge clk) begin
        if (at_decision && !was && !rst) begin
            n_quiet = n_quiet + 1;
            st_bad = 0;
            for (qi = 0; qi < ncl; qi = qi + 1) begin
                qsat = 0; qfree = 0;
                for (qj = 0; qj < len[qi]; qj = qj + 1) begin
                    ql = cls[4*qi+qj];
                    if (!g_d.dut.asgd[ql[VW-1:0]]) qfree = qfree + 1;
                    else if (g_d.dut.aval[ql[VW-1:0]] == !ql[8]) qsat = 1;
                end
                if (!qsat && (qfree < 2 || st == g_d.dut.S_SAT)) st_bad[qi] = 1;
            end
            if (st_bad != 0) fail("decision before propagation is complete", 1, 0);
        end
        was = at_decision;
    end

    // ---------------------------------------- independent clock and assignment counters
    integer t_busy = 0, t_now = 0, n_set = 0;
    integer t_set [0:63];                               // clock of each assignment on the bus
    always @(negedge clk) begin
        t_now = t_now + 1;
        if (g_d.dut.state == g_d.dut.S_INIT) begin t_busy = 0; n_set = 0; end
        else if (busy) t_busy = t_busy + 1;
        if (g_d.dut.ev_set) begin if (n_set < 64) t_set[n_set] = t_now; n_set = n_set + 1; end
    end

    // ---------------------------------------------------------------- directed tests
    task do_reset; begin rst = 1; @(negedge clk); @(negedge clk); rst = 0; ncl = 0; len[0] = 0; end endtask
    task pigeons;                                       // 4 pigeons, 3 holes
        integer i, j, h;
        begin
            for (i = 0; i < 4; i = i + 1) begin
                for (h = 0; h < 3; h = h + 1) beat(0, i*3+h);
                beat(1, 0);
            end
            for (h = 0; h < 3; h = h + 1) for (i = 0; i < 4; i = i + 1) for (j = 0; j < i; j = j + 1) begin
                beat(0, 256+i*3+h); beat(0, 256+j*3+h); beat(1, 0);
            end
        end
    endtask
    integer d, e, dec0, conf0, clk0;
    task directed;
        begin
            do_reset;
            #1 check("idle after reset", {busy, sat, unsat, err}, 0);
            check("no clauses after reset", num_clauses, 0);
            // five literals
            for (d = 0; d < 4; d = d + 1) beat(0, d);
            #1 check("four literals are fine", err, 0);
            beat(0, 4);
            #1 check("fifth literal", err, 1);
            beat(1, 0);
            cmd(1);
            #1 check("SOLVE refused with err", busy, 0);
            cmd(0);
            #1 check("CLEAR removes err", err, 0);
            check("CLEAR removes clauses", num_clauses, 0);
            // too many clauses; the last one that fits must still count
            for (d = 0; d < NC-1; d = d + 1) begin beat(0, 0); beat(0, 1); beat(1, 0); end
            beat(1, 0);
            #1 check("array full", num_clauses, NC); check("full is no error", err, 0);
            cmd(1); finish_search;
            check("empty clause in the last slot", {sat, unsat}, 1);
            beat(0, 2); beat(1, 0);
            #1 check("one clause too many", err, 1);
            check("count saturates", num_clauses, NC);
            check("load returns to idle", {busy, sat, unsat}, 0);
            cmd(0);
            // unfinished clause is not part of the formula, and CLEAR drops it
            beat(0, 3); cmd(1); finish_search;
            #1 check("unfinished clause ignored", {sat, unsat}, 2);
            cmd(0); beat(0, 5); beat(1, 0); cmd(1); finish_search;
            rd_var = 5; @(negedge clk);
            #1 check("unit x5", {rd_assigned, rd_value}, 3);
            rd_var = 3; @(negedge clk);
            #1 check("x3 forgotten", rd_assigned, 0);
            // implication chain x0, x0->x1, ...: 16 implied, no decision, L+3 clocks apart
            cmd(0); beat(0, 0); beat(1, 0);
            for (d = 0; d < 15; d = d + 1) begin beat(0, 256+d); beat(0, d+1); beat(1, 0); end
            cmd(1); finish_search;
            check_counts(0, 0);
            stat_sel = 2; #1 check("implied in chain", stat, 16);
            stat_sel = 3; #1 check("busy clocks", stat, t_busy);
            check("assignments in chain", n_set, 16);
            for (d = 1; d < 16; d = d + 1) check("chain latency", t_set[d] - t_set[d-1], CW/2 + 3);
            // (x0+x1)(x2+x3)...: 8 decisions 2L+K+9 clocks apart, nothing implied
            cmd(0);
            for (d = 0; d < 16; d = d + 2) begin beat(0, d); beat(0, d+1); beat(1, 0); end
            cmd(1); finish_search;
            check_counts(8, 0);
            stat_sel = 2; #1 check("nothing implied", stat, 0);
            stat_sel = 3; #1 check("busy clocks", stat, t_busy);
            for (d = 1; d < 8; d = d + 1) check("decision latency", t_set[d] - t_set[d-1], CW + K + 9);
            // 16 unit clauses, one literal per clock
            cmd(0);
            for (d = 0; d < 16; d = d + 1) begin beat(0, d); beat(1, 0); end
            cmd(1); finish_search;
            stat_sel = 2; #1 check("implied units", stat, 16);
            check("units at one per clock", t_set[15] - t_set[0], 15);
            // commands that must be ignored
            cmd(0); cmd(2);
            #1 check("NEXT without a solution", busy, 0);
            pigeons;
            cmd(1); finish_search;
            #1 check("pigeonhole", {sat, unsat}, 1);
            stat_sel = 0; #1 dec0 = stat; stat_sel = 1; #1 conf0 = stat; stat_sel = 3; #1 clk0 = stat;
            cmd(2);
            #1 check("NEXT after unsat", {busy, unsat}, 1);
            cmd(1); repeat (20) @(negedge clk);
            #1 check("busy", busy, 1);
            check("not ready while busy", cl_ready, 0);
            cl_valid = 1; cl_end = 1; cmd(0); cmd(1); cmd(2); cl_valid = 0;
            finish_search;
            check("commands and beats ignored while busy", {sat, unsat, num_clauses == 22}, 3);
            check_counts(dec0, conf0);
            stat_sel = 3; #1 check("clocks repeat", stat, clk0);
            // ABORT anywhere in the search, then the full search again
            for (e = 1; e < clk0; e = e + 1 + $urandom(seed) % 7) begin
                cmd(1); repeat (e - 1) @(negedge clk);
                cmd(3);
                #1 check("aborted", {busy, sat, unsat}, 0);
                if (e % 3 == 0) begin
                    cmd(1); finish_search;
                    check("after abort", {sat, unsat}, 1); check_counts(dec0, conf0);
                end
            end
            // rst in the middle of a search and of a clause
            for (e = 0; e < 12; e = e + 1) begin
                cmd(1); repeat ($urandom(seed) % clk0) @(negedge clk);
                rst = 1; #1 check("no beat during rst", cl_ready, 0);
                @(negedge clk); rst = 0;
                #1 check("reset state", {busy, sat, unsat, err, num_clauses != 0}, 0);
                beat(0, 7); rst = 1; @(negedge clk); rst = 0;
                cmd(1); finish_search; check("empty after reset", {sat, unsat}, 2);
                read_model; check("nothing assigned", m_a != 0, 0);
                pigeons; cmd(1); finish_search;
                check("after reset", {sat, unsat}, 1); check_counts(dec0, conf0);
            end
        end
    endtask

    initial begin
        done = 0; errors = 0; checks = 0; seed = 32'h5a7; pc = 0; ncl = 0; len[0] = 0;
        for (d = 0; d < 65536; d = d + 1) prog[d] = 0;
        fd = $fopen(FILE, "r"); d = 0;
        if (fd != 0) while (d < 65535 && $fscanf(fd, "%h", prog[d]) == 1) d = d + 1;
        wait (go);
        if (DIRECTED) begin
            directed;
            $display("directed tests done at %0t, %0d errors", $time, errors); $fflush;
        end
        do_reset;
        run_program(65536);
        if (pc < 100) fail("program missing", pc, 100);
        if (n_quiet < 10) fail("quiescence checks", n_quiet, 10);
        $display("NV=%0d NC=%0d: %0d program words, %0d checks, %0d quiescent states, %0d errors",
                 NV, NC, pc, checks, n_quiet, errors);
        $fflush;
        done = 1;
    end
endmodule

module tb_sat_bcp;
    logic clk = 0, d0, d1;
    int e0, e1, c0, c1;
    always #5 clk = ~clk;
    wire clk_full = clk && d0;                          // the large array sleeps during the small runs
    sat_run #(.NV(16),  .NC(64),   .FILE("small.hex"), .DIRECTED(1)) u_small (clk, 1'b1, d0, e0, c0);
    sat_run #(.NV(256), .NC(1024), .FILE("full.hex"),  .DIRECTED(0)) u_full  (clk_full, d0,   d1, e1, c1);
    initial begin
        wait (d0 === 1'b1); wait (d1 === 1'b1);
        if (e0 == 0 && e1 == 0 && c0 > 1000 && c1 > 20) $display("PASS (%0d checks)", c0 + c1);
        else $display("FAIL: %0d errors", e0 + e1);
        $finish;
    end
    initial begin #200000000; $display("FAIL: timeout"); $finish; end
endmodule
