// Self-checking testbench for msm_bn254. Expected results come from gen_msm.py (affine arithmetic).
//   adder       msm_padd alone: 200 additions of curve points (equal, opposite, identity operands, both
//               representatives of a coordinate), 200 at the ends of the number range and 40 that take
//               the intermediate sums to their extremes, 88 with products that are single bits, one per clock
//   divider     msm_div alone: quotients for reduced and unreduced operands, Z = 0 in both representations
//   rtl_small   the complete design, small
//   rtl_default the complete design with the default parameters, only with +full
//   four        four lanes, one job per lane whose terms conflict in this lane only, until it holds up the input;
//               the job must also wait for this lane alone at its end. Before each job, a reset in the same situation
//   others      the design with the adder pipelines held (they cost most of the simulation time) and
//               their results supplied by tb_addmodel with the same latency: many jobs, scalar and digit
//               limits, input errors, gaps, output stalls, bucket conflicts, one-clock resets.
//               default has the default parameters. There pairs of buckets that differ in one address bit are in use
//               at the same time, for every bit. The pipelines run in three phases of one job, and
//               their sums are compared with the model; use of all bucket address bits, of all copies of the
//               top window and of the retry FIFOs is required, and three resets come before the first job.
//               tiny is the smallest configuration: after a reset its next result comes before an addition or
//               division that was under way at the reset would have ended. In short, the last addition started
//               before the reset would be written to the registers after they are cleared and before they are read.
// The environments run one after the other. The default run has fewer jobs and resets in each; +full (vvp) runs all.
`timescale 1ns/1ps

// Projective addition by plain modular arithmetic, 97 clocks
module tb_addmodel (
    input  logic         clk,
    input  logic         v,                    // operands belong to an operation
    input  logic         exact,                // same representative as the pipeline, also for the sum with the identity
    input  logic [761:0] p1,
    input  logic [761:0] p2,
    output logic [761:0] r
);
    localparam logic [255:0] P = 256'h30644e72e131a029b85045b68181585d97816a916871ca8d3c208c16d87cfd47;
    localparam logic [519:0] P2 = 520'(P) * 520'(P);
    logic [255:0] pv = P;                      // variables, because the simulator is slow with long constants
    logic [519:0] ppv = P2;
    logic [539:0] muv = 540'((521'd1 << 520) / 521'(P));
    // x mod P with the precomputed inverse muv, several times faster in simulation than the operator %
    function automatic logic [255:0] red(input logic [519:0] x);
        logic [539:0] m;
        logic [255:0] y;
        m = 540'(x >> 252) * muv;
        y = 256'(x) - 256'(m >> 268) * pv;      // below 3 P, so the low 256 bits are enough
        if (y >= pv) y = y - pv;
        if (y >= pv) y = y - pv;
        red = y;
    endfunction
    // results of the pipeline are not always reduced, so small ones are given as their second representative
    function automatic logic [253:0] rep(input logic [255:0] x);
        rep = (x < (pv >> 3)) ? 254'(x + pv) : 254'(x);
    endfunction
    // Only changes are stored, with the clock in which they come out, so a pause costs no simulation time.
    // Where there is no operation, the result is all ones, no valid coordinate; the design must not use it.
    logic [761:0]  ring [0:127];
    logic [31:0]   due  [0:127];
    logic [6:0]    wp = '0, rp = '0;
    logic [31:0]   n = '0;
    logic          changed = 1'b1, vq = 1'b1;
    logic [265:0]  x1, y1, z1, x2, y2, z2;
    logic [255:0]  a, b, c, d, e, g, t, x, y, z;
    logic [761:0]  res;
    always @(posedge clk) begin
        if (v === 1'b1 && changed) begin
            changed = 1'b0;
            {x1, y1, z1} = {266'(p1[761:508]), 266'(p1[507:254]), 266'(p1[253:0])};
            {x2, y2, z2} = {266'(p2[761:508]), 266'(p2[507:254]), 266'(p2[253:0])};
            if (!exact && (x1 | z1) == 0)      res = p2;
            else if (!exact && (x2 | z2) == 0) res = p1;
            else begin
                // x2 = z2 = 0 or x1 = z1 = 0: the same formula with the terms left out that are 0 then
                if ((x1 | z1) == 0) {x1, y1, z1, x2, y2, z2} = {x2, y2, z2, x1, y1, z1};
                t = red(520'(y1) * 520'(y2));
                if ((x2 | z2) == 0) begin
                    a = '0;
                    b = '0;
                    if ((x1 | z1) != 0) begin
                        a = red(520'(x1) * 520'(y2));
                        b = red(520'(z1) * 520'(y2));
                        a = red(520'(a) * 520'(t));
                        b = red(520'(b) * 520'(t));
                    end
                    x = a;
                    y = red(520'(t) * 520'(t));
                    z = b;
                end else begin
                    a = red(520'(x1) * 520'(y2) + 520'(x2) * 520'(y1));
                    b = red(520'(y1) * 520'(z2) + 520'(y2) * 520'(z1));
                    c = red((520'(x1) * 520'(z2) + 520'(x2) * 520'(z1)) * 520'd9);
                    d = red(520'(x1) * 520'(x2) * 520'd3);
                    g = red(520'(z1) * 520'(z2) * 520'd9);
                    e = t + g;
                    g = t + pv - g;
                    x = red(520'(a) * 520'(g) + ppv - 520'(b) * 520'(c));
                    y = red(520'(g) * 520'(e) + 520'(c) * 520'(d));
                    z = red(520'(e) * 520'(b) + 520'(d) * 520'(a));
                end
                res = {rep(x), rep(y), rep(z)};
            end
            vq  = 1'b0;                        // a new result to store
        end
        if ((v === 1'b1) != vq) begin
            ring[wp] = v === 1'b1 ? res : '1;
            due[wp]  = n + 32'd96;
            wp       = wp + 1'b1;
            vq       = v === 1'b1;
        end
        if (rp != wp && due[rp] == n) begin
            r  <= ring[rp];
            rp  = rp + 1'b1;
        end
        n = n + 1'b1;
    end
    always @(p1, p2) changed = 1'b1;
endmodule


module tb_adder (
    input  logic start,
    output logic done
);
    localparam int LAT = 97;
    localparam int N   = 528;
    localparam logic [255:0] P = 256'h30644e72e131a029b85045b68181585d97816a916871ca8d3c208c16d87cfd47;
    logic         clk = 1'b0;
    logic [255:0] v [0:N*12-1];
    logic [253:0] x1, y1, z1, x2, y2, z2, x3, y3, z3;
    integer       i, b, errs, checks, inf;
    msm_padd dut (.*);
    always #5 clk = (start === 1'b1 && done === 1'b0) ? !clk : 1'b0;

    function automatic logic [255:0] mm(input logic [255:0] a, input logic [255:0] c);
        logic [511:0] t;
        t  = 512'(a) * 512'(c);
        t  = t % 512'(P);
        mm = t[255:0];
    endfunction

    initial begin
        done = 1'b0; errs = 0; checks = 0; inf = 0;
        $readmemh("adder.hex", v);
        wait (start === 1'b1);
        for (i = 0; i < N + LAT; i = i + 1) begin
            @(negedge clk);
            if (i >= LAT) begin
                b = (i - LAT) * 12;
                checks = checks + 1;
                if (256'(x3) % P !== v[b+6] || 256'(y3) % P !== v[b+7] || 256'(z3) % P !== v[b+8]) begin
                    errs = errs + 1;
                    if (errs < 10) $display("adder: case %0d wrong: %h %h %h, expected %h %h %h modulo P", i - LAT, x3, y3, z3, v[b+6], v[b+7], v[b+8]);
                end
                // the affine sum is a second reference, it does not use the formula
                if (v[b+11] == 1) begin
                    inf = inf + 1;
                    if (256'(z3) % P !== 0 || 256'(y3) % P === 0) errs = errs + 1;
                end
                if (v[b+11] == 0 && (256'(z3) % P === 0 || mm(v[b+9], z3) !== 256'(x3) % P || mm(v[b+10], z3) !== 256'(y3) % P))
                    errs = errs + 1;
            end
            if (i < N) begin
                x1 = v[12*i];
                y1 = v[12*i+1];
                z1 = v[12*i+2];
                x2 = v[12*i+3];
                y2 = v[12*i+4];
                z2 = v[12*i+5];
            end
        end
        if (checks != N || inf < 20) errs = errs + 1;
        $display("adder: %0d additions, %0d with sum at infinity, %0d errors", checks, inf, errs);
        done = 1'b1;
    end
endmodule


module tb_div (
    input  logic start,
    output logic done
);
    localparam int N = 160;
    logic         clk = 1'b0;
    logic         rst, go, d_done, inf;
    logic [255:0] v [0:N*6-1];
    logic [253:0] xi, yi, zi, xo, yo;
    integer       i, t, longest, errs, checks, zeros;
    msm_div dut (.clk(clk), .rst(rst), .start(go), .xi(xi), .yi(yi), .zi(zi), .done(d_done), .inf(inf), .xo(xo), .yo(yo));
    always #5 clk = (start === 1'b1 && done === 1'b0) ? !clk : 1'b0;

    initial begin
        done = 1'b0; errs = 0; checks = 0; zeros = 0; longest = 0;
        rst = 1'b0; go = 1'b0;
        $readmemh("divider.hex", v);
        wait (start === 1'b1);
        @(negedge clk) rst = 1'b1;
        @(negedge clk) rst = 1'b0;
        for (i = 0; i < N; i = i + 1) begin
            xi = v[6*i][253:0];
            yi = v[6*i+1][253:0];
            zi = v[6*i+2][253:0];
            go = 1'b1;
            @(negedge clk);
            go = 1'b0;
            {xi, yi, zi} = '1;                 // operands are taken in the clock of start
            t = 1;
            while (d_done !== 1'b1 && t < 3000) begin
                @(negedge clk);
                t = t + 1;
            end
            checks = checks + 1;
            if (t > longest) longest = t;
            if (inf === 1'b1) zeros = zeros + 1;
            if (d_done !== 1'b1 || 256'(xo) !== v[6*i+3] || 256'(yo) !== v[6*i+4] || inf !== v[6*i+5][0]) begin
                errs = errs + 1;
                if (errs < 10) $display("divider: case %0d wrong: done %b inf %b %h %h, expected 1 %b %h %h", i, d_done, inf, xo, yo, v[6*i+5][0], v[6*i+3], v[6*i+4]);
            end
            @(negedge clk);
            if (d_done !== 1'b0) errs = errs + 1;                // a pulse of one clock
        end
        if (checks != N || zeros < 10 || longest > 2550) errs = errs + 1;
        $display("divider: %0d divisions, %0d with Z = 0, longest %0d clocks, %0d errors", checks, zeros, longest, errs);
        done = 1'b1;
    end
endmodule


module tb_env #(
    parameter     FILE     = "small.hex",
    parameter int C        = 4,
    parameter int LANES    = 2,
    parameter int SEG_LOG  = 1,
    parameter int SCALAR_W = 14,
    parameter bit MODEL    = 1'b1,             // adders replaced by tb_addmodel
    parameter int JOBS     = 1,                // results expected in the default run
    parameter int JOBS_X   = JOBS,             // and in the full run
    parameter int TAIL     = 5000,             // limit for the clocks from the last beat to the result
    parameter int RATE     = 0,                // limit for the input clocks of job RJOB, 0: not checked
    parameter int RJOB     = 0,                // this job also has the comparison of PADD
    parameter int CONFL    = 0,                // the retry FIFO has to reach its threshold
    parameter int RESETS   = 0,                // reset test instead of a plain run; 2: only during the reduction
    parameter int NRST     = 0,                // resets expected, default and full run
    parameter int NRST_X   = NRST,
    parameter bit PADD     = 1'b0              // the held adders run for a while and are compared with the model
) (
    input  logic start,
    input  logic full,                         // full run
    output logic done
);
    localparam int W    = (SCALAR_W + 2 + C - 1) / C;
    localparam int WL   = (W + LANES - 1) / LANES;
    localparam int BD   = WL << (C-1);
    localparam int MAXW = 8192;
    localparam logic [255:0] P = 256'h30644e72e131a029b85045b68181585d97816a916871ca8d3c208c16d87cfd47;
    localparam logic [255:0] RM3 = 256'h304d9c4ebea2d06e08a6e7c40f2e9549ce0653f3eda62b4d0fd0457c214f7f9b;

    logic         clk = 1'b0;
    logic         rst, in_valid, in_ready, in_last, res_valid, res_ready, res_last, res_inf, res_err;
    logic [127:0] in_data, res_data;
    msm_bn254 #(.C(C), .LANES(LANES), .SEG_LOG(SEG_LOG), .SCALAR_W(SCALAR_W)) dut (.*);
    always #5 clk = (start === 1'b1 && done === 1'b0) ? !clk : 1'b0;

    integer seed = 1;                          // random numbers do not depend on the other environments
    integer errs, checks, cyc;
    logic [6:0] fifo_max [0:LANES-1];
    logic [LANES-1:0][5:0] fifo_cnt;
    genvar g;
    generate for (g = 0; g < LANES; g = g + 1) begin : g_mon
        assign fifo_cnt[g] = dut.g_lane[g].u.rq_cnt;
        // use of the bucket memory and of the retry FIFO
        logic [31:0]  bk_or, bk_and;
        integer       n_push, n_add;
        logic [255:0] segs;                    // segments used by the top window
        initial begin
            bk_or = '0; bk_and = '1; n_push = 0; n_add = 0; segs = '0;
        end
        always @(negedge clk) if (rst === 1'b0) begin
            if (dut.g_lane[g].u.rq_push === 1'b1) n_push = n_push + 1;
            if (dut.g_lane[g].u.issue === 1'b1) begin
                n_add  = n_add + 1;
                bk_or  = bk_or | 32'(dut.g_lane[g].u.s1_bk);
                bk_and = bk_and & 32'(dut.g_lane[g].u.s1_bk);
                if (g == (W-1) % LANES && 32'(dut.g_lane[g].u.s1_bk) >> (C-1) == (W-1) / LANES)
                    segs[(32'(dut.g_lane[g].u.s1_bk) >> (C-1-SEG_LOG)) & ((1 << SEG_LOG) - 1)] = 1'b1;
            end
        end
        if (MODEL) begin : g_model
            wire [761:0] r;
            // With PADD the pipeline gets its clock in three phases: first additions of points to buckets,
            // last round of the bucket sums, and (lane 0) the end of the reduction with operands from other lanes.
            logic         run = 1'b0;
            integer       age = 0, left = 0, phase = 0, seen = 0, c;
            wire          padd_clk;
            wire  [761:0] q;
            assign padd_clk = clk && run;
            assign q = {dut.g_lane[g].u.u_add.u_rx.t_out, dut.g_lane[g].u.u_add.u_yz.q};
            if (PADD) begin : g_padd
                always @(posedge clk) age <= run ? age + 1 : 0;
                always @(negedge clk) if (rst === 1'b0) begin
                    if (left > 0) left = left - 1;
                    else if (phase == 0 && got == RJOB && sent == RJOB && dut.g_lane[g].u.issue) begin
                        left = 140; phase = 1;
                    end else if (phase == 1 && dut.st == 3 && dut.j == 0) begin
                        left = 140; phase = 2;
                    end else if (phase == 2 && g == 0 && dut.st == 9) begin
                        left = 330; phase = 3;
                    end
                    run = left > 0;
                    if (age > 100 && dut.g_lane[g].u.wb_v) begin
                        seen = seen + 1;
                        // the pipeline leaves the factor RM3 = 2^(-3*264) mod P on each coordinate
                        for (c = 0; c < 3; c = c + 1)
                            if (256'(q[254*c +: 254]) % P !== 256'((512'(r[254*c +: 254]) * 512'(RM3)) % 512'(P))) begin
                                $display("  lane %0d, sum of the pipeline %h, of the model %h", g, q[254*c +: 254], r[254*c +: 254]);
                                fail(16);
                            end
                    end
                end
            end
            tb_addmodel u_model (.clk(clk), .v(dut.g_lane[g].u.v_sr[2]), .exact(run), .p1(dut.g_lane[g].u.pa), .p2(dut.g_lane[g].u.pb), .r(r));
            initial begin
                force dut.g_lane[g].u.add_clk = padd_clk;
                force dut.g_lane[g].u.res     = r;
            end
        end else begin : g_rtl                 // default run: no clock for the adder while the divider works
            wire a_clk;
            assign a_clk = clk && (full || dut.st != 14);
            initial force dut.g_lane[g].u.add_clk = a_clk;
        end
    end endgenerate

    logic [135:0] s [0:MAXW-1];
    integer       n_words, sent, got;          // jobs completely sent, results completely taken
    integer       t_last, t_rate, t_tail, t_beg, t_lim;

    task automatic fail(input integer code);
        errs = errs + 1;
        if (errs <= 20) $display("%s (C=%0d LANES=%0d): error %0d at clock %0d, job %0d", FILE, C, LANES, code, cyc, got);
        if (errs == 8) begin
            $display("FAIL: stopped after 8 errors in %s", FILE);
            $finish;
        end
    endtask

    // ---- checks in every clock ----
    logic         pv;
    logic [130:0] pd;
    integer       m;
    always @(negedge clk) if (start === 1'b1) begin
        cyc = cyc + 1;
        if (rst === 1'b0) begin
            if ((^{in_ready, res_valid}) === 1'bx) fail(1);
            if (sent > got && in_ready !== 1'b0) fail(2);           // closed until the result is taken
            if (sent == got && res_valid !== 1'b0) fail(3);
            if (pv && (res_valid !== 1'b1 || {res_last, res_inf, res_err, res_data} !== pd)) fail(4);
            for (m = 0; m < LANES; m = m + 1) if (fifo_cnt[m] > fifo_max[m]) fifo_max[m] = 7'(fifo_cnt[m]);
        end
        pv = rst === 1'b0 && res_valid === 1'b1 && !res_ready;
        pd = {res_last, res_inf, res_err, res_data};
    end

    always @(posedge clk) if (rst === 1'b1) pv = 1'b0;          // a reset may withdraw a result

    // Inputs change just after the rising edge, so that the checks above see settled values.
    integer sd;
    // ---- one input beat, at most lim clocks ----
    task automatic beat(input logic [127:0] d, input logic l, input integer lim);
        integer t;
        logic   ok;
        in_valid = 1'b1;
        in_data  = d;
        in_last  = l;
        ok = 1'b0;
        for (t = 0; t < lim && !ok; t = t + 1) begin
            @(negedge clk);
            ok = in_ready;
            @(posedge clk);
            #1;
        end
        if (!ok) begin
            fail(5);
            $display("FAIL: input blocked in %s", FILE);
            $finish;
        end
        in_valid = 1'b0;
        in_data  = {4{$urandom(seed)}};
        in_last  = 1'b1;                       // must not count without in_valid
    endtask

    // ---- one output beat ----
    task automatic word(input logic [135:0] e, input logic l, input integer lim);
        integer t;
        logic   ok;
        res_ready = 1'b1;
        ok = 1'b0;
        for (t = 0; t < lim && !ok; t = t + 1) begin
            @(negedge clk);
            ok = res_valid;
            if (ok) begin
                checks = checks + 1;
                if ({res_err, res_inf, res_data} !== {e[129], e[128], e[127:0]}) begin
                    fail(6);
                    if (errs <= 4) $display("  err %b inf %b data %h, expected %b %b %h", res_err, res_inf, res_data, e[129], e[128], e[127:0]);
                end
                if (res_last !== l) fail(7);
            end
            @(posedge clk);
            #1;
        end
        if (!ok) fail(8);
        res_ready = 1'b0;
    endtask

    // after a reset the input stays closed for exactly the time that clears the buckets
    task automatic sweep;
        integer t;
        t = 0;
        @(negedge clk);
        while (!in_ready && t < 2*BD) begin
            t = t + 1;
            @(negedge clk);
        end
        checks = checks + 1;
        n_swp  = n_swp + 1;
        if (t != BD) fail(10);
    endtask

    logic   early;
    integer st_cnt [0:15];                     // resets in each state of the sequencer
    integer i_in, i_out, gap, stall, nb, new_job;
    logic   in_end, out_end;

    task automatic run_input;
        gap = 0; new_job = 1;
        for (i_in = 0; s[i_in][135:128] != 8'hff; i_in = i_in + 1) begin
            if (s[i_in][135:128] == 8'h20) gap = s[i_in][7:0];
            if (s[i_in][135:129] == 7'd0) begin
                while (($urandom(seed) & 255) < gap) begin
                    @(posedge clk);
                    #1;
                end
                beat(s[i_in][127:0], s[i_in][128], 4*TAIL);
                if (new_job) t_beg = cyc;
                new_job = s[i_in][128];
                if (s[i_in][128]) begin
                    t_last = cyc;
                    if (sent == RJOB) t_rate = cyc - t_beg;
                    sent = sent + 1;
                end
            end
            if (s[i_in][135:129] == 7'd1) beat(s[i_in][127:0], s[i_in][128], 4*TAIL);     // job without a result
            if (s[i_in][135:128] == 8'h04) begin                                          // its end by a reset
                for (sd = 0; dut.st !== s[i_in][19:16] && sd < 4*TAIL; sd = sd + 1) @(posedge clk) #1;
                repeat (s[i_in][15:0]) @(posedge clk);
                @(negedge clk);
                #1 rst = 1'b1;
                st_cnt[dut.st] = st_cnt[dut.st] + 1;
                if (fifo_cnt[0] != 0) seen_fifo = seen_fifo + 1;
                // a term on every stage, all waiting for a bucket that is cleared in the last 100 clocks
                if (dut.t_v && dut.nx_v[0] && dut.g_lane[0].u.cur_v && dut.g_lane[0].u.rq_v &&
                    32'(dut.g_lane[0].u.rq_q >> 509) >= BD - 100 && 32'(dut.g_lane[0].u.rq_q >> 509) < BD) seen_path = seen_path + 1;
                @(posedge clk);
                #1 rst = 1'b0;
                n_rst = n_rst + 1;
                if (s[i_in][35:20] != 0) begin                 // and a second one while the buckets are cleared
                    repeat (s[i_in][35:20]) @(posedge clk);
                    @(negedge clk);
                    #1 rst = 1'b1;
                    st_cnt[dut.st] = st_cnt[dut.st] + 1;
                    @(posedge clk);
                    #1 rst = 1'b0;
                    n_rst = n_rst + 1;
                end
                sweep;
                @(posedge clk);
                #1;
            end
        end
        in_end = 1'b1;
    endtask

    task automatic run_output;
        stall = 0; nb = 0; t_lim = 0;
        for (i_out = 0; s[i_out][135:128] != 8'hff; i_out = i_out + 1) begin
            if (s[i_out][135:128] == 8'h20) stall = s[i_out][15:8];
            early = !got[0];                               // ready also without a result to take
            if (s[i_out][135:128] == 8'h30) t_lim = s[i_out][31:0];
            if (s[i_out][135:132] == 4'd1) begin
                if (nb == 0) res_ready = early;
                while (sent == got) begin                  // bounded by the limits of the input side
                    @(posedge clk);
                    #1;
                end
                if (nb == 0) begin
                    while (!res_valid && cyc - t_last < TAIL) begin
                        @(posedge clk);
                        #1;
                    end
                    if (cyc - t_last > t_tail) t_tail = cyc - t_last;
                    if (t_lim != 0 && cyc - t_beg > t_lim) begin
                        fail(15);
                        $display("%0d clocks from the first beat to the result, limit %0d", cyc - t_beg, t_lim);
                    end
                    t_lim = 0;
                end
                res_ready = 1'b0;                          // no clock edge since res_valid came up
                while (($urandom(seed) & 255) < stall) begin
                    @(posedge clk);
                    #1;
                end
                word(s[i_out], nb == 3, 4);
                nb = (nb + 1) & 3;
                if (nb == 0) got = got + 1;
            end
        end
        out_end = 1'b1;
    endtask

    // ---- resets of one clock ----
    // Job 0 of the script is interrupted, job 1 follows without a pause and is checked.
    integer n_swp;                             // checked sweeps
    integer jb [0:2], je [0:1];                // first input beat of jobs, first expected word of jobs
    integer t_ready, n_rst, seen_err, seen_fifo, seen_path;

    task automatic scan;
        integer q, k;
        k = 0;
        for (q = 0; s[q][135:128] != 8'hff; q = q + 1) begin
            if (s[q][135:129] == 7'd0 && (q == 0 || s[q-1][135:129] != 7'd0)) jb[k] = q;
            if (s[q][135:132] == 4'd1 && s[q-1][135:132] != 4'd1) begin
                je[k] = q;
                k = k + 1;
            end
        end
    endtask

    // mode 0: reset arg clocks after the first beat is offered
    // mode 1: reset arg2 clocks after the sequencer enters state arg
    // mode 2: reset after arg output beats, output blocked for arg2 clocks
    // mode 3: reset arg2 clocks after the divider is done
    // mode 4: as mode 0, and a second reset arg2 clocks later
    task automatic interrupt(input integer mode, input integer arg, input integer arg2);
        integer q, t, cnt, o;
        logic   hit, acc;
        q = jb[0]; cnt = 0; o = 0; hit = 1'b0;
        for (t = 0; !hit; t = t + 1) begin
            in_valid  = q < je[0];
            in_data   = s[q][127:0];
            in_last   = s[q][128];
            res_ready = mode == 2 && o < arg;
            @(negedge clk);
            acc = in_valid && in_ready;
            if (res_valid && res_ready) o = o + 1;
            case (mode)
                0, 4:    hit = t >= arg;
                1:       begin if (cnt != 0 || dut.st == arg) cnt = cnt + 1; hit = cnt > arg2; end
                2:       begin if (res_valid && o >= arg) cnt = cnt + 1; hit = cnt > arg2; end
                default: begin if (cnt != 0 || dut.d_done) cnt = cnt + 1; hit = cnt > arg2; end
            endcase
            if (t > 4*TAIL) begin
                fail(9);
                hit = 1'b1;
            end
            if (hit) begin
                #1 rst = 1'b1;                 // sampled by the next rising edge only
                st_cnt[dut.st] = st_cnt[dut.st] + 1;
                if (dut.err) seen_err = seen_err + 1;
                if (fifo_cnt[0] != 0) seen_fifo = seen_fifo + 1;
            end
            @(posedge clk);
            #1;
            if (acc) q = q + 1;
            if (q == je[0]) sent = 1;
        end
        rst = 1'b0;
        res_ready = 1'b0;
        sent = 0;
        n_rst = n_rst + 1;
        // the next job is offered at once; the bucket memory has to be cleared first
        in_valid = 1'b1;
        in_data  = s[jb[1]][127:0];
        in_last  = s[jb[1]][128];
        if (mode == 4) begin                   // second reset while the buckets are being cleared
            repeat (arg2) @(posedge clk);
            @(negedge clk);
            #1 rst = 1'b1;
            st_cnt[dut.st] = st_cnt[dut.st] + 1;
            @(posedge clk);
            #1 rst = 1'b0;
            n_rst = n_rst + 1;
        end
        sweep;
        @(posedge clk);
        #1;
        for (q = jb[1] + 1; q < je[1]; q = q + 1) beat(s[q][127:0], s[q][128], TAIL);
        sent = 1;
        word(s[je[1]], 1'b0, TAIL);
        for (q = 1; q < 4; q = q + 1) word(s[je[1]+q], q == 3, 4);
        got  = 0;
        sent = 0;
        // nothing else may come out
        repeat (4) begin
            @(posedge clk);
            #1;
        end
    endtask

    // default size: every address bit of the buckets, all copies of the top window, both ends of the
    // retry FIFO pointers and enough results of the real adders
    logic [LANES-1:0][31:0] c_or, c_and, c_push, c_seen;
    logic [255:0]           c_segs;
    generate for (g = 0; g < LANES; g = g + 1) begin : g_cov
        assign c_or[g]   = g_mon[g].bk_or;
        assign c_and[g]  = g_mon[g].bk_and;
        assign c_push[g] = g_mon[g].n_push;
        if (MODEL) assign c_seen[g] = g_mon[g].g_model.seen;
        else       assign c_seen[g] = '0;
    end endgenerate
    assign c_segs = g_mon[(W-1) % LANES].segs;
    task automatic cover_default;
        integer q;
        for (q = 0; q < LANES; q = q + 1) begin
            if (c_or[q] != (1 << $clog2(BD)) - 1 || c_and[q] != 0) fail(17);
            if (c_push[q] < 32) fail(18);
            if (c_seen[q] < 60) fail(19);
            $display("  lane %0d: bucket address bits %h, retries %0d, longest retry FIFO %0d, %0d sums of the adder pipeline compared",
                     q, c_or[q], c_push[q], fifo_max[q], c_seen[q]);
        end
        if (c_segs != (256'd1 << (1 << SEG_LOG)) - 1) fail(20);
        if (seen_path == 0) fail(21);
    endtask

    integer a1, a2;
    logic   keep;
    initial begin
        done = 1'b0; errs = 0; checks = 0; cyc = 0; sent = 0; got = 0; pv = 1'b0;
        t_tail = 0; t_rate = 0; t_last = 0; in_end = 1'b0; out_end = 1'b0;
        n_rst = 0; n_swp = 0; seen_err = 0; seen_fifo = 0; seen_path = 0;
        rst = 1'b0; in_valid = 1'b0; in_data = '0; in_last = 1'b1; res_ready = 1'b0;
        for (sd = 0; sd < 16; sd = sd + 1) st_cnt[sd] = 0;
        for (sd = 0; sd < LANES; sd = sd + 1) fifo_max[sd] = '0;
        wait (start === 1'b1);
        @(posedge clk);
        for (sd = 0; sd < MAXW; sd = sd + 1) s[sd] = {8'hff, 128'd0};
        $readmemh(FILE, s);
        a2 = 0; keep = 1'b1;                   // leave out what is marked for the full run
        for (sd = 0; sd < MAXW; sd = sd + 1) begin
            if (s[sd][135:128] == 8'h40) keep = full || !s[sd][0];
            else if (keep) begin
                s[a2] = s[sd];
                a2 = a2 + 1;
            end
        end
        for (sd = a2; sd < MAXW; sd = sd + 1) s[sd] = {8'hff, 128'd0};
        @(posedge clk);
        #1 rst = 1'b1;                         // the first reset lasts one clock as well
        @(posedge clk);
        #1 rst = 1'b0;
        if (RESETS == 0) begin
            fork
                run_input;
                run_output;
            join
            if (got != (full ? JOBS_X : JOBS) || checks != 4*got + n_swp || n_rst != (full ? NRST_X : NRST)) fail(11);
            if (RATE != 0 && t_rate > RATE) fail(12);
            if (CONFL != 0) for (a1 = 0; a1 < LANES; a1 = a1 + 1) if (fifo_max[a1] < 7'd24) fail(13);
            if (PADD) cover_default;
            $display("%s (C=%0d LANES=%0d SEG_LOG=%0d SCALAR_W=%0d%s): %0d jobs, %0d clocks, job input %0d, longest tail %0d, retry FIFO %0d, %0d errors",
                     FILE, C, LANES, SEG_LOG, SCALAR_W, MODEL ? "" : ", complete RTL", got, cyc, t_rate, t_tail, fifo_max[0], errs);
        end else begin
            scan;
            if (RESETS == 2) begin
                for (a1 = 3; a1 <= 12; a1 = a1 + 1)
                    if (a1 != 10 && (a1 != 5 && a1 != 6 || SEG_LOG > 1))
                        for (a2 = 0; a2 < 36; a2 = a2 + (full ? 4 : 12)) interrupt(1, a1, a2);
            end else begin
                // a step of 17 clocks meets four phases of a term before the last beat, clocks 19 and 20 the other two:
                // the third term moves to the lanes, and is taken by them
                for (a1 = 0; a1 < 130; a1 = a1 + (full ? 1 : 17))         interrupt(0, a1, 0);
                if (!full) for (a1 = 19; a1 < 21; a1 = a1 + 1)            interrupt(0, a1, 0);
                for (a1 = 130; a1 < 1000; a1 = a1 + (full ? 23 : 330))    interrupt(0, a1, 0);
                for (a1 = 1; a1 <= 15; a1 = a1 + 1)                      // every state of the sequencer
                    if ((a1 != 5 && a1 != 6 || SEG_LOG > 1) && (a1 != 12 || W > 1))
                        for (a2 = full || a1 == 10 ? 0 : a1 == 13 ? 4 : a1 % 6; a2 < 6; a2 = a2 + (full ? 1 : 6)) interrupt(1, a1, a2);
                for (a1 = 2; a1 <= 12; a1 = a1 + 1)
                    if ((a1 != 5 && a1 != 6 || SEG_LOG > 1) && a1 != 10 && (a1 != 12 || W > 1))
                        for (a2 = full ? 40 : 40 + 6*a1; a2 < 110; a2 = a2 + (full ? 30 : 70)) interrupt(1, a1, a2);
                for (a1 = 0; a1 < 4; a1 = a1 + 1)
                    for (a2 = 0; a2 < (full ? 2 : 1); a2 = a2 + 1)       interrupt(2, a1, a2);
                for (a2 = 0; a2 < 3; a2 = a2 + 1)                        interrupt(3, 0, a2);
                for (a2 = 0; a2 < BD; a2 = a2 + (full ? 1 : 5))          interrupt(4, 20, a2);
                for (a1 = 0; a1 < 16; a1 = a1 + 1)
                    if (st_cnt[a1] == 0 && (a1 != 5 && a1 != 6 || SEG_LOG > 1) && (a1 != 12 || W > 1)) fail(14);
            end
            if (n_rst != (full ? NRST_X : NRST)) fail(11);
            if (RESETS == 1 && (seen_err < 20 || seen_fifo < 5)) fail(14);
            $display("%s (C=%0d LANES=%0d SEG_LOG=%0d SCALAR_W=%0d): %0d resets (error flag set at %0d, retry FIFO in use at %0d), %0d clocks, %0d errors",
                     FILE, C, LANES, SEG_LOG, SCALAR_W, n_rst, seen_err, seen_fifo, cyc, errs);
        end
        done = 1'b1;
    end
endmodule


module tb_msm_bn254;
    localparam int NE = 12;
    logic [NE:0]   go;
    logic [NE-1:0] fin;
    integer        errs, checks;
    logic          full;
    initial full = $test$plusargs("full");
    assign go[0] = 1'b1;
    assign go[NE:1] = fin & go[NE-1:0];

    tb_adder u_add (.start(go[0]), .done(fin[0]));
    tb_div u_div (.start(go[1]), .done(fin[1]));
    tb_env #(.FILE("small.hex"), .JOBS(36), .JOBS_X(61), .TAIL(8000), .CONFL(1))
        u_small (.start(go[2]), .full(full), .done(fin[2]));
    tb_env #(.FILE("three.hex"), .C(5), .LANES(3), .SEG_LOG(2), .SCALAR_W(30), .JOBS(7), .JOBS_X(30), .TAIL(12000), .CONFL(1))
        u_three (.start(go[3]), .full(full), .done(fin[3]));
    tb_env #(.FILE("wide.hex"), .C(7), .LANES(1), .SEG_LOG(3), .SCALAR_W(256), .JOBS(2), .JOBS_X(4), .TAIL(60000), .CONFL(1))
        u_wide (.start(go[4]), .full(full), .done(fin[4]));
    tb_env #(.FILE("default.hex"), .C(11), .LANES(4), .SEG_LOG(4), .SCALAR_W(256), .JOBS(2), .JOBS_X(3), .TAIL(49000), .RATE(2600), .RJOB(1),
             .CONFL(1), .NRST(3), .PADD(1))
        u_default (.start(go[5]), .full(full), .done(fin[5]));
    tb_env #(.FILE("reset.hex"), .C(4), .LANES(2), .SEG_LOG(2), .SCALAR_W(9), .TAIL(8000), .RESETS(1), .NRST(52), .NRST_X(331))
        u_reset (.start(go[6]), .full(full), .done(fin[6]));
    tb_env #(.FILE("tiny.hex"), .C(3), .LANES(1), .SEG_LOG(1), .SCALAR_W(1), .TAIL(4000), .RESETS(1), .NRST(41), .NRST_X(280))
        u_tiny (.start(go[7]), .full(full), .done(fin[7]));
    tb_env #(.FILE("short.hex"), .C(3), .LANES(1), .SEG_LOG(1), .SCALAR_W(25), .TAIL(9000), .RESETS(2), .NRST(21), .NRST_X(63))
        u_short (.start(go[8]), .full(full), .done(fin[8]));
    tb_env #(.FILE("rtl_small.hex"), .C(3), .LANES(1), .SCALAR_W(4), .MODEL(0), .JOBS(1), .JOBS_X(4), .TAIL(8000))
        u_rtl_small (.start(go[9]), .full(full), .done(fin[9]));
    tb_env #(.FILE("four.hex"), .C(4), .LANES(4), .SCALAR_W(26), .JOBS(4), .TAIL(8000), .NRST(4))
        u_four (.start(go[10]), .full(full), .done(fin[10]));
    // only in the full run
    tb_env #(.FILE("rtl_default.hex"), .C(11), .LANES(4), .SEG_LOG(4), .SCALAR_W(256), .MODEL(0), .JOBS(1), .TAIL(49000))
        u_rtl_default (.start(go[11] && full), .full(full), .done(fin[11]));

    initial begin
        #1;
        wait (go[NE-1] === 1'b1 && (!full || fin[NE-1] === 1'b1));
        #1;
        errs   = u_add.errs + u_div.errs + u_small.errs + u_three.errs + u_wide.errs + u_default.errs + u_reset.errs
               + u_tiny.errs + u_short.errs + u_rtl_small.errs + u_four.errs;
        checks = u_add.checks + u_div.checks + u_small.checks + u_three.checks + u_wide.checks + u_default.checks
               + u_reset.checks + u_tiny.checks + u_short.checks + u_rtl_small.checks + u_four.checks;
        if (full) begin
            errs   = errs + u_rtl_default.errs;
            checks = checks + u_rtl_default.checks;
        end
        if (errs == 0) $display("PASS: %0d checks%s", checks, full ? ", full run" : "");
        else $display("FAIL: %0d errors, %0d checks", errs, checks);
        $finish;
    end
    initial begin
        #100_000_000;                          // 10 million clocks
        $display("FAIL: timeout, environments done %b", fin);
        $finish;
    end
endmodule
