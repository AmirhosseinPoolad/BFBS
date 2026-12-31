// Self-checking testbench for sat_bcp. Programs and expected values come from gen_cnf.py (word format there):
//   small.hex   NV=16, NC=64, K=4, with all directed tests; the default run stops at a mark in the file
//   k2.hex, k5.hex   the same size with K=2 and K=5, also with a mark
//   corner.hex  NV=256, NC=1024, K=4 (the default): clauses of 1 to 4 literals over all variables. Formulas positioned
//               so that each bit of the weight sums, of the partial sums, of the clause index and of the variables in
//               each literal slot decides a branch, and each pair of keys at each level of the minimum tree; every
//               conflict group alone; the weight of 4 free literals decides; conflicts and NEXT with 2^k entries on the
//               trail, k = 0 to 8, each NEXT run to its end: sat or unsat, every decision, decision and conflict counts and
//               statistics compared; after the one with 256 entries the solution as well, one goes on to unsat
//   full.hex    default size, longer problems; extended run only (parameter FULL=1, see meta.json)
// Checks
//  - sat/unsat, decision and conflict counts and every solution, in order, against the software DPLL
//  - variable and value of every single decision on the assignment bus against the software DPLL
//  - implied-assignment and clock statistics against counters on the bus and on busy
//  - every model against the clauses kept by the testbench
//  - enumeration: number of solutions, pairwise disjoint, together exactly the brute-force count
//  - inside the solver: the array is truly quiescent whenever it decides or reports sat, and the trail then has as many
//    entries as variables are assigned
//  - directed: errors, command gating, ABORT and rst in every state of a search, statistics counters
//    over every power of two (preset by force), latencies
// To save simulation time most clauses of corner.hex are stored through the load registers behind the
// clause port (ld_*, by force, one per clock). About 120 clauses of 1 to 4 literals use the port, among them those
// around each carry of the clause counter; they hold both values of every variable bit in every literal slot.
`timescale 1ns/1ps

module sat_run #(
    parameter int NV = 16,
    parameter int NC = 64,
    parameter int K  = 4,
    parameter string FILE  = "small.hex",
    parameter int FULL = 0,                             // 1: full.hex as well
    parameter int DIRECTED = 1
) (input logic clk, input logic go, output logic done, output int errors, output int checks);
    localparam int VW = $clog2(NV), CW = $clog2(NC);
    localparam int NI = (NC - 1) / 3;

    logic          rst = 1, cl_valid = 0, cl_ready, cl_end = 0, cl_neg = 0, cmd_valid = 0;
    logic [VW-1:0] cl_var = 0, rd_var = 0;
    logic [1:0]    cmd_op = 0, stat_sel = 0;
    logic          busy, sat, unsat, err, rd_assigned, rd_value;
    logic [CW:0]   num_clauses;
    logic [31:0]   stat;

    generate if (NV == 256 && NC == 1024 && K == 4) begin : g_d
        sat_bcp dut (.*);                               // default parameters
    end else begin : g_d
        sat_bcp #(.NV(NV), .NC(NC), .K(K)) dut (.*);
    end endgenerate

    // ---------------------------------------------------------------- stimulus on negedge
    logic [31:0] prog [0:65535];
    logic [8:0]  cls [0:K*NC-1];                        // {neg, var}
    integer      len [0:NC-1];
    integer      ncl, pc, seed, fd;
    logic [NV-1:0] m_a, m_v;
    logic [NV-1:0] cube_a [0:4095], cube_v [0:4095];

    task fail(input [8*40-1:0] what, input integer got, input integer want);
        begin
            errors = errors + 1;
            if (errors < 20) $display("FAIL NC=%0d pc=%0d %0s: got %0d, expected %0d", NC, pc, what, got, want);
            $fflush;
            if (errors == 20) begin $display("FAIL: stopped after 20 errors"); $finish; end
        end
    endtask
    task check(input [8*40-1:0] what, input integer got, input integer want);
        begin checks = checks + 1; if (got !== want) fail(what, got, want); end
    endtask

    integer wait_n;
    task beat(input e, input [8:0] lit);
        begin
            while ($urandom(seed) % (NC > 64 ? 16 : 4) == 0) @(negedge clk);
            cl_valid = 1; cl_end = e; cl_neg = lit[8]; cl_var = lit[VW-1:0];
            if (e) begin cl_neg = $urandom(seed); cl_var = $urandom(seed); end      // ignored
            wait_n = 0;
            #1 while (!cl_ready && wait_n < 1000) begin @(negedge clk); #1; wait_n = wait_n + 1; end
            if (wait_n == 1000) begin $display("FAIL NC=%0d pc=%0d clause port stays closed", NC, pc); $finish; end
            @(negedge clk);
            cl_valid = 0; cl_end = $urandom(seed); cl_neg = $urandom(seed); cl_var = $urandom(seed);
        end
    endtask
    task cmd(input [1:0] op);
        begin cmd_valid = 1; cmd_op = op; @(negedge clk); cmd_valid = 0; cmd_op = $urandom(seed); end
    endtask
    task finish_search;
        integer t;
        begin
            t = 0;
            while (busy && t < (NC > 64 && !FULL ? 8000 : 30000)) begin @(negedge clk); t = t + 1; end
            check("search ends", busy, 0);
            if (busy !== 1'b0) begin $display("FAIL: stopped, a search does not end"); $finish; end
        end
    endtask
    task read_model;                                    // and compare with the clauses
        integer i, j, bad, p, q; logic ok; logic [8:0] x;
        begin                                           // a new address in a scrambled order every clock
            p = $urandom(seed); q = 2 * ($urandom(seed) % NV) + 1; m_a = 'x; m_v = 'x;
            for (i = 0; i < NV; i = i + 1) begin
                rd_var = p + q * i;
                @(negedge clk);
                m_a[rd_var] = rd_assigned; m_v[rd_var] = rd_value;
            end
            bad = 0;
            for (i = 0; i < ncl; i = i + 1) begin
                ok = 0;
                for (j = 0; j < len[i]; j = j + 1) begin
                    x = cls[K*i+j];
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

    // ---------------------------------------------------------------- clauses by the load registers
    logic                 f_en = 0;
    logic [CW-1:0]        f_idx = 0;
    logic [CW:0]          f_num = 0;
    logic [K-1:0]         f_lv = 0, f_neg = 0;
    logic [K-1:0][VW-1:0] f_var = 0;
    logic                 fast = 0;
    integer               n_fast = 0;
    task set_fast(input on);
        begin
            if (on) begin
                @(negedge clk);                         // the last clause of the port is on its way
                f_en = 0; f_lv = 0;
                force g_d.dut.ld_en  = f_en;  force g_d.dut.ld_idx = f_idx; force g_d.dut.ld_lv = f_lv;
                force g_d.dut.ld_neg = f_neg; force g_d.dut.ld_var = f_var;
            end else begin
                f_num = ncl;
                force g_d.dut.num_clauses = f_num;
                @(negedge clk);
                release g_d.dut.ld_en;  release g_d.dut.ld_idx; release g_d.dut.ld_lv;
                release g_d.dut.ld_neg; release g_d.dut.ld_var; release g_d.dut.num_clauses;
            end
            fast = on;
        end
    endtask

    // expected decisions of the running program
    logic [8:0] exp_dec [0:8191];
    integer     n_exp = 0, n_seen = 0;
    logic       chk_dec = 0, dec_pend = 0;
    always @(negedge clk) begin
        if (g_d.dut.state == g_d.dut.S_INIT) begin n_seen = 0; dec_pend = 0; end
        if (dec_pend && chk_dec) begin
            check("decision within the expected list", n_seen < n_exp, 1);
            check("decision {value, variable}", {g_d.dut.ev_set, g_d.dut.ev_val, 8'(g_d.dut.ev_var)},
                  {1'b1, exp_dec[n_seen]});
        end
        if (dec_pend) n_seen = n_seen + 1;
        dec_pend = (g_d.dut.state == g_d.dut.S_DECIDE);
    end

    // the same search again: SOLVE straight from unsat and from the first clock of sat, NEXT in the
    // first clock of sat
    task again(input integer cubes, input integer dec, input integer conf);
        integer n;
        begin
            n = 0;
            cmd(1); finish_search;
            if (sat) begin cmd(1); finish_search; end
            while (sat === 1'b1 && n < 4096) begin n = n + 1; cmd(2); finish_search; end
            check("solutions, NEXT at once", n, cubes);
            check("unsat at the end", {sat, unsat}, 1);
            check_counts(dec, conf);
            check_stats(dec, conf, n);
        end
    endtask

    logic [NV:0] next_tp = 0, conf_tp = 0;              // trail lengths seen at NEXT and at a conflict
    always @(negedge clk) if (chk_dec && g_d.dut.conflict) conf_tp[g_d.dut.tp] = 1;
    integer nexts, n_enum = 0;
    task run_program;
        logic [31:0] w; integer stop;
        begin
            stop = 65536;
            w = prog[pc];
            while (w[31:28] != 0 && pc < stop) begin
                case (w[31:28])
                    1: begin
                        if (fast) begin f_lv[len[ncl]] = 1; f_neg[len[ncl]] = w[8]; f_var[len[ncl]] = w[VW-1:0]; end
                        else beat(0, w[8:0]);
                        cls[K*ncl+len[ncl]] = w[8:0]; len[ncl] = len[ncl] + 1; n_exp = 0;
                    end
                    2: begin
                        if (fast) begin
                            f_en = 1; f_idx = ncl; @(negedge clk); f_en = 0; f_lv = 0; n_fast = n_fast + 1;
                        end else beat(1, 0);
                        n_exp = 0; ncl = ncl + 1; if (ncl < NC) len[ncl] = 0; end
                    3: begin cmd(0); ncl = 0; len[0] = 0; n_exp = 0; end
                    7: begin exp_dec[n_exp] = w[8:0]; n_exp = n_exp + 1; end
                    8: set_fast(w[0]);
                    9: if (!FULL) stop = 0;
                    4, 5: begin
                        #1 check("clauses stored", num_clauses, ncl);
                        if (w[31:28] == 5) next_tp[g_d.dut.tp] = 1;
                        cmd(w[31:28] == 4 ? 1 : 2); finish_search;
                        check("number of decisions seen", n_seen, n_exp);
                        check("sat", sat, w[0]); check("unsat", unsat, !w[0]);
                        check_counts(prog[pc+1], prog[pc+2]);
                        nexts = w[31:28] == 4 ? 0 : nexts + 1;
                        check_stats(prog[pc+1], prog[pc+2], nexts);
                        if (sat && !w[1]) begin read_model; check_cube(pc + 3); end
                        stat_sel = 2; #1
                        if (NC > 64) $display("  sat=%0d decisions=%0d conflicts=%0d implied=%0d", w[0],
                                              prog[pc+1], prog[pc+2], stat);
                        stat_sel = 3; #1 if (NC > 64) begin $display("  clocks=%0d", stat); $fflush; end
                        pc = pc + 2 + (w[1:0] == 1 ? 2*NW : 0);
                    end
                    6: begin
                        #1 check("clauses stored", num_clauses, ncl);
                        enumerate(pc + 5, prog[pc+1], prog[pc+2], prog[pc+3], prog[pc+4]);
                        check("number of decisions seen", n_seen, n_exp);
                        n_enum = n_enum + 1;
                        if (n_enum % 3 == 1) again(prog[pc+2], prog[pc+3], prog[pc+4]);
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
                    ql = cls[K*qi+qj];
                    if (!g_d.dut.asgd[ql[VW-1:0]]) qfree = qfree + 1;
                    else if (g_d.dut.aval[ql[VW-1:0]] == !ql[8]) qsat = 1;
                end
                if (!qsat && (qfree < 2 || st == g_d.dut.S_SAT)) st_bad[qi] = 1;
            end
            if (st_bad != 0) fail("decision before propagation is complete", 1, 0);
            qfree = 0;
            for (qi = 0; qi < NV; qi = qi + 1) if (g_d.dut.asgd[qi]) qfree = qfree + 1;
            if (g_d.dut.tp !== qfree) fail("trail length", g_d.dut.tp, qfree);
        end
        was = at_decision;
    end

    // ---------------------------------------- independent clock and assignment counters
    integer t_busy = 0, t_now = 0, n_set = 0;
    integer t_set [0:63];                               // clock of each assignment on the bus
    always @(negedge clk) begin
        t_now = t_now + 1;
        if (g_d.dut.state == g_d.dut.S_INIT) begin
            t_busy = 0; n_set = 0;
            for (int i = 0; i < 64; i = i + 1) t_set[i] = 0;
        end
        else if (busy) t_busy = t_busy + 1;
        if (g_d.dut.ev_set) begin if (n_set < 64) t_set[n_set] = t_now; n_set = n_set + 1; end
    end

    // ---------------------------------------------------------------- directed tests
    task do_reset; begin rst = 1; @(negedge clk); @(negedge clk); rst = 0; ncl = 0; len[0] = 0; end endtask
    task all_stats(input integer dec, input integer conf, input integer impl, input integer clks);
        begin
            check_counts(dec, conf);
            stat_sel = 2; #1 check("implied", stat, impl);
            stat_sel = 3; #1 check("busy clocks", stat, clks);
            @(negedge clk);                             // realign the stimulus after the delays
        end
    endtask
    task pulse_rst; begin rst = 1; #1 check("no beat during rst", cl_ready, 0); @(negedge clk); rst = 0; end endtask         // one clock is enough
    // after rst or CLEAR: no clause, no literal of an unfinished clause, no error is left. Ends with clauses held.
    task check_empty(input integer how);
        begin
            #1 check("status after reset", {busy, sat, unsat, err}, 0);
            check("no clauses after reset", num_clauses, 0);
            if (how % 3 == 0) begin                     // K literals fit: the literal count is back to 0
                for (int i = 0; i < K; i = i + 1) beat(0, 8 + i);
                #1 check("K literals after reset", err, 0);
                beat(1, 0); cmd(1); finish_search;
                check("one open clause after reset", {sat, unsat}, 2); all_stats(1, 0, 0, t_busy);
            end else if (how % 3 == 1) begin            // a unit clause stays one: no old literal in it
                beat(0, 256 + 9); beat(1, 0); cmd(1); finish_search;
                check("one unit clause after reset", {sat, unsat}, 2); all_stats(0, 0, 1, t_busy);
                read_model; check("only x9 assigned", m_a == (1 << 9), 1); check("x9 false", m_v == 0, 1);
            end else begin                              // no old clause
                cmd(1); finish_search;
                check("empty formula after reset", {sat, unsat}, 2); all_stats(0, 0, 0, t_busy);
                read_model; check("nothing assigned", m_a == 0, 1);
            end
        end
    endtask
    logic [3:0] st_w;
    task reach(input [3:0] target, input integer visit);    // SOLVE and stop in the given visit of a state
        integer t, v;
        begin
            cmd(1); t = 0; v = 0;
            while (t < 30000 && !(g_d.dut.state == target && v == visit)) begin
                st_w = g_d.dut.state; @(negedge clk); t = t + 1;
                if (g_d.dut.state != st_w && st_w == target) v = v + 1;
            end
            check("state reached", g_d.dut.state, target);
        end
    endtask
    task pigeonhole(input integer m, input integer w);  // m pigeons, w holes
        integer i, j, h;
        begin
            for (i = 0; i < m; i = i + 1) begin
                for (h = 0; h < w; h = h + 1) beat(0, i*w+h);
                beat(1, 0);
            end
            for (h = 0; h < w; h = h + 1) for (i = 0; i < m; i = i + 1) for (j = 0; j < i; j = j + 1) begin
                beat(0, 256+i*w+h); beat(0, 256+j*w+h); beat(1, 0);
            end
        end
    endtask
    task pigeons; pigeonhole(4, 3); endtask
    integer d, e, dec0, conf0, clk0, impl0, dec1, conf1, clk1, impl1;
    logic [31:0] pre;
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
            // x6 and not x6: settling 4, tree CW/2, x6 and its contradiction one clock each, back over one entry 2,
            // one clock from S_PROP to the first entry of the tree
            cmd(0); beat(0, 6); beat(1, 0); beat(0, 256 + 6); beat(1, 0);
            cmd(1); finish_search;
            check("contradicting units", {sat, unsat}, 1); all_stats(0, 1, 1, CW/2 + 8);
            // commands that must be ignored
            cmd(0); cmd(2);
            #1 check("NEXT without a solution", busy, 0);
            pigeons;
            cmd(1); finish_search;
            #1 check("pigeonhole", {sat, unsat}, 1);
            stat_sel = 0; #1 dec0 = stat; stat_sel = 1; #1 conf0 = stat; stat_sel = 2; #1 impl0 = stat; stat_sel = 3; #1 clk0 = stat;
            cmd(2);
            #1 check("NEXT after unsat", {busy, unsat}, 1);
            cmd(1); repeat (20) @(negedge clk);
            #1 check("busy", busy, 1);
            check("not ready while busy", cl_ready, 0);
            cl_valid = 1; cl_end = 1; cmd(0); cmd(1); cmd(2); cl_valid = 0;
            finish_search;
            check("commands and beats ignored while busy", {sat, unsat, num_clauses == 22}, 3);
            check_counts(dec0, conf0);
            all_stats(dec0, conf0, impl0, clk0);
            // the same with ignored commands and beats at random in every busy clock (S_INIT and clk0 more)
            cmd(1);
            for (e = 0; e <= clk0; e = e + 1) begin
                if (e == clk0) check("still busy", busy, 1);
                cl_valid = $urandom(seed); cl_end = $urandom(seed); cl_var = $urandom(seed);
                cmd_valid = $urandom(seed); cmd_op = $urandom(seed) % 3;
                @(negedge clk);
            end
            cl_valid = 0; cmd_valid = 0;
            #1 check("result unchanged", {busy, sat, unsat, err, num_clauses == 22}, 5'b00101);
            all_stats(dec0, conf0, impl0, clk0);
            // ABORT is ignored after a result, and in the last clock of the search it wins
            cmd(3); #1 check("ABORT after unsat", {busy, sat, unsat}, 1);
            cmd(1); repeat (clk0) @(negedge clk);
            #1 check("last clock", busy, 1);
            cmd(3); #1 check("ABORT in the last clock", {busy, sat, unsat}, 0);
            // statistics over every power of two: moved to 2^e - 1 before the first event
            cmd(0); pigeonhole(3, 2); cmd(1); finish_search;
            check("pigeonhole 3 into 2", {sat, unsat}, 1);
            stat_sel = 0; #1 dec1 = stat; stat_sel = 1; #1 conf1 = stat; stat_sel = 2; #1 impl1 = stat; stat_sel = 3; #1 clk1 = stat;
            check("each statistic counts", dec1 > 0 && conf1 > 0 && impl1 > 0 && clk1 == t_busy, 1);
            for (e = 1; e <= 32; e = e + 1) begin
                pre = (33'd1 << e) - 1;
                cmd(1); @(negedge clk);                 // S_INIT has cleared them
                force g_d.dut.n_dec = pre; force g_d.dut.n_conf = pre; force g_d.dut.n_impl = pre; force g_d.dut.n_clk = pre;
                #1 release g_d.dut.n_dec; release g_d.dut.n_conf; release g_d.dut.n_impl; release g_d.dut.n_clk;
                finish_search;
                all_stats(pre + dec1, pre + conf1, pre + impl1, pre + clk1);
            end
            cmd(0); pigeons;
            // ABORT anywhere in the search, then the full search again
            for (e = 1; e < clk0; e = e + 1 + $urandom(seed) % (FULL ? 15 : 27)) begin
                cmd(1); repeat (e - 1) @(negedge clk);
                cmd(3);
                #1 check("aborted", {busy, sat, unsat}, 0);
                if (e % 3 == 0) begin
                    cmd(2); #1 check("NEXT after ABORT", busy, 0);
                    cmd(1); finish_search;
                    check("after abort", {sat, unsat}, 1); all_stats(dec0, conf0, impl0, clk0);
                end
            end
            // ABORT and rst in each busy state (S_INIT to S_FLIP), first and third visit (FULL: second as well)
            for (e = 1; e <= 9; e = e + 1) for (d = 0; d < 3; d = d + (FULL ? 1 : 2)) if (e > 1 || d == 0) begin
                reach(e, d); cmd(3);
                #1 check("aborted in a state", {busy, sat, unsat}, 0);
                cmd(1); finish_search;
                check("after abort", {sat, unsat}, 1); all_stats(dec0, conf0, impl0, clk0);
                reach(e, d); rst = 1;
                #1 check("no beat during rst", cl_ready, 0);
                @(negedge clk); rst = 0;
                all_stats(0, 0, 0, 0);
                check_empty(e + d);
                cmd(0); pigeons; cmd(1); finish_search;
                check("after reset", {sat, unsat}, 1); all_stats(dec0, conf0, impl0, clk0);
            end
            // rst and CLEAR while err, an unfinished clause, a clause on its way to the array or a result is held;
            // d: 0 to 2 rst, 3 to 5 CLEAR
            for (d = 0; d < 6; d = d + 1) for (e = 0; e < 7; e = e + 1) begin
                case (e)
                    0: begin for (int i = 0; i <= K; i = i + 1) beat(0, i); #1 check("err set", err, 1); end
                    1: for (int i = 0; i < K-1; i = i + 1) beat(0, i);
                    2: beat(1, 0);                      // empty clause, stored in the next clock
                    3: begin beat(1, 0); @(negedge clk); end
                    4: begin cmd(0); pigeons; cmd(1); finish_search; check("unsat held", unsat, 1); end
                    5: begin cmd(0); beat(0, 3); beat(0, 4); beat(1, 0); cmd(1); finish_search; check("sat held", sat, 1); end
                    6: begin                            // with a SOLVE and a beat in the same clock
                        cmd(0); beat(0, 3); beat(1, 0);
                        cl_valid = 1; cl_end = 1; cmd_valid = d < 3; cmd_op = 1;
                    end
                endcase
                if (d < 3) begin
                    pulse_rst; cmd_valid = 0; cl_valid = 0;
                    all_stats(0, 0, 0, 0);
                end else begin cmd(0); cl_valid = 0; end
                check_empty(d);
            end
            // err stays until CLEAR, whatever else happens
            for (int i = 0; i <= K; i = i + 1) beat(0, i);
            beat(1, 0); beat(0, 1); beat(1, 0); cmd(1); cmd(2); cmd(3); repeat (3) @(negedge clk);
            #1 check("err stays", {busy, sat, unsat, err}, 1);
            cmd(0); #1 check("CLEAR removes err", err, 0);
            // a beat waits while a command is present, also one that is ignored
            cl_valid = 1; cl_end = 1; cmd_valid = 1; cmd_op = 2;
            #1 check("not ready beside a command", cl_ready, 0);
            repeat (3) @(negedge clk);
            #1 check("beat has waited", num_clauses, 0);
            cmd_op = 0; @(negedge clk); cmd_valid = 0;
            #1 check("ready again", cl_ready, 1);
            @(negedge clk); cl_valid = 0;
            #1 check("beat accepted after the command", num_clauses, 1);
            cmd(1); finish_search; check("it was the empty clause", {sat, unsat}, 1);
            // a clause added to a result, an unfinished clause completed after a search
            cmd(0); beat(0, 3); beat(0, 4); beat(1, 0); cmd(1); finish_search;
            check("sat", {sat, unsat}, 2); read_model; check("x3 true, x4 open", {m_a == 8, m_v == 8}, 3);
            cmd(3); #1 check("ABORT after sat", {busy, sat, unsat}, 2);
            beat(0, 256 + 3); #1 check("beat ends the result", {busy, sat, unsat}, 0);
            cmd(1); finish_search; read_model; check("unfinished clause has no effect", {m_a == 8, m_v == 8}, 3);
            beat(1, 0); cmd(1); finish_search;
            read_model; check("finished: x3 false, x4 true", {m_a == 24, m_v == 16}, 3);
            check("two clauses", num_clauses, 2); all_stats(0, 0, 2, t_busy);
        end
    endtask

    // default size, entered with all NC clauses held (after corner.hex)
    task directed_big;
        begin
            check("array full", {num_clauses == NC, err}, 2);
            ncl = 0;                                    // the directed formulas are not kept in cls
            beat(1, 0);
            #1 check("one clause too many", {num_clauses == NC, err}, 3);
            cmd(1); #1 check("SOLVE refused with err", busy, 0);
            pulse_rst;
            all_stats(0, 0, 0, 0); check_empty(0);      // one clause then costs one decision: none of the NC is left
            // latencies of the header: a chain of implications, then decisions; first stopped by ABORT, then to its end,
            // then stopped by rst
            cmd(0); beat(0, 255); beat(1, 0);
            for (d = 0; d < 4; d = d + 1) begin beat(0, 256 + 255 - 64*d); beat(0, 255 - 64*(d+1) + (d == 3)); beat(1, 0); end
            for (d = 0; d < 3; d = d + 1) begin beat(0, 100 + d); beat(0, 228 + d); beat(1, 0); end
            cmd(1); repeat (60) @(negedge clk);
            cmd(3); #1 check("aborted", {busy, sat, unsat}, 0);
            cmd(1); finish_search;
            check("sat", {sat, unsat}, 2); all_stats(3, 0, 5, t_busy);
            for (d = 1; d < 5; d = d + 1) check("chain latency", t_set[d] - t_set[d-1], CW/2 + 3);
            for (d = 5; d < 8; d = d + 1) check("decision latency", t_set[d] - t_set[d-1], CW + K + 9);
            cmd(1); repeat (67) @(negedge clk);
            #1 check("busy", busy, 1);
            pulse_rst; all_stats(0, 0, 0, 0); check_empty(0);
            // contradicting units, to the clock (see the same test in directed)
            cmd(0); beat(0, 170); beat(1, 0); beat(0, 256 + 170); beat(1, 0);
            cmd(1); finish_search;
            check("contradicting units", {sat, unsat}, 1); all_stats(0, 1, 1, CW/2 + 8);
            // one open clause: settling 4, quiet L + 5, then 2L + K + 9 for the decision and until all is quiet again
            cmd(0); beat(0, 85); beat(0, 170); beat(1, 0);
            cmd(1); finish_search;
            check("one decision", {sat, unsat}, 2); all_stats(1, 0, 0, 4 + (CW/2 + 5) + (CW + K + 9));
            // NEXT: back over the decision 2, flip 1, settling 4, tree L, the implied literal 1, quiet L + 5
            cmd(2); finish_search;
            check("the other solution", {sat, unsat}, 2);
            all_stats(1, 0, 1, 4 + (CW/2 + 5) + (CW + K + 9) + 7 + CW/2 + 1 + (CW/2 + 5));
            cmd(2); finish_search;                      // back over two entries 3
            check("no more solutions", {sat, unsat}, 1);
            all_stats(1, 0, 1, 4 + (CW/2 + 5) + (CW + K + 9) + 7 + CW/2 + 1 + (CW/2 + 5) + 3);
        end
    endtask

    task load_file(input string f);
        begin
            for (d = 0; d < 65536; d = d + 1) prog[d] = 0;
            fd = $fopen(f, "r"); d = 0;
            if (fd != 0) begin
                while (d < 65535 && $fscanf(fd, "%h", prog[d]) == 1) d = d + 1;
                $fclose(fd);
            end
            pc = 0;
        end
    endtask

    integer max_tp = 0;
    always @(negedge clk) if (sat && g_d.dut.tp > max_tp) max_tp = g_d.dut.tp;
    initial begin
        done = 0; errors = 0; checks = 0; seed = 32'h5a7; pc = 0; ncl = 0; len[0] = 0;
        load_file(FILE);
        wait (go);
        if (DIRECTED) begin
            directed;
            $display("directed tests done at %0t, %0d errors", $time, errors); $fflush;
        end
        do_reset;
        chk_dec = 1; run_program; chk_dec = 0;
        if (pc < 100) fail("program missing", pc, 100);
        if (DIRECTED || NC > 64) check("largest trail", max_tp, NV);
        if (NC > 64) begin
            for (d = 1; d <= NV; d = d * 2) begin
                check("conflict with 2^k entries seen", conf_tp[d], 1);
                check("NEXT with 2^k entries run", next_tp[d], 1);
            end
            directed_big;
        end
        if (FULL && NC > 64) begin
            load_file("full.hex"); do_reset;
            chk_dec = 1; run_program; chk_dec = 0;
            if (pc < 100) fail("program missing", pc, 100);
        end
        if (n_quiet < 10) fail("quiescence checks", n_quiet, 10);
        $display("NV=%0d NC=%0d K=%0d: %0d program words, %0d checks, %0d quiescent states, %0d errors",
                 NV, NC, K, pc, checks, n_quiet, errors);
        $fflush;
        done = 1;
    end
endmodule

module tb_sat_bcp;
    parameter int FULL = 0;                             // 1: also the long problems at the default size
    logic clk = 0;
    logic [3:0] d;                                      // one after the other; the others get no clock
    int e [0:3], c [0:3];
    always @(d) $display("instances done: %b at %0t", d, $time);
    always #5 clk = ~clk;
    wire clk_s = clk && !d[0], clk_2 = clk && d[0] && !d[1], clk_5 = clk && d[1] && !d[2], clk_f = clk && d[2];
    sat_run #(.NV(16), .NC(64), .K(4), .FILE("small.hex"), .FULL(FULL), .DIRECTED(1)) u_small (clk_s, 1'b1, d[0], e[0], c[0]);
    sat_run #(.NV(16), .NC(64), .K(2), .FILE("k2.hex"), .FULL(FULL), .DIRECTED(0)) u_k2    (clk_2, d[0], d[1], e[1], c[1]);
    sat_run #(.NV(16), .NC(64), .K(5), .FILE("k5.hex"), .FULL(FULL), .DIRECTED(0)) u_k5    (clk_5, d[1], d[2], e[2], c[2]);
    sat_run #(.NV(256), .NC(1024), .K(4), .FILE("corner.hex"), .FULL(FULL), .DIRECTED(0))
                                                                          u_full  (clk_f, d[2], d[3], e[3], c[3]);
    initial begin
        wait (d === 4'hf);
        if (e[0] + e[1] + e[2] + e[3] == 0 && c[0] > 1000 && c[1] > 100 && c[2] > 100 && c[3] > 100)
            $display("PASS (%0d checks)", c[0] + c[1] + c[2] + c[3]);
        else $display("FAIL: %0d errors", e[0] + e[1] + e[2] + e[3]);
        $finish;
    end
    initial begin #200000000; $display("FAIL: timeout"); $finish; end
endmodule
