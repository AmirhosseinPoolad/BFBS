// Self-checking TB for edf_sched: random periodic task sets (16 tasks, offsets, harmonic and
// non-harmonic periods, one overloaded set causing deadline misses) driven by a TB "CPU" that
// executes the selected job for its WCET in ticks and then raises done; a cycle-level model of
// the EDF rules (releases, deadline = release + period, misses, earliest-deadline selection with
// lowest-index ties, wrap-safe compare) is checked every cycle, and the BRAM completed-job and
// miss counters are read back per task.
`timescale 1ns/1ps
module tb_edf_sched;
    localparam NT = 16, W = 24;
    reg clk = 0, rst = 1, cfg_we = 0, cfg_enable = 0, tick = 0, done = 0;
    reg [3:0] cfg_task = 0, st_task = 0; reg [W-1:0] cfg_period = 0, cfg_offset = 0;
    wire run_valid; wire [3:0] run_task; wire [W-1:0] now; wire [15:0] st_done, st_miss;
    always #5 clk = ~clk;
    edf_sched dut(.clk(clk), .rst(rst), .cfg_we(cfg_we), .cfg_task(cfg_task), .cfg_period(cfg_period), .cfg_offset(cfg_offset),
                  .cfg_enable(cfg_enable), .tick(tick), .done(done), .run_valid(run_valid), .run_task(run_task), .now(now),
                  .st_task(st_task), .st_done(st_done), .st_miss(st_miss));

    integer per [0:NT-1], rel [0:NT-1], dl [0:NT-1], pend [0:NT-1], en [0:NT-1], wcet [0:NT-1], ndone [0:NT-1], nmiss [0:NT-1];
    integer mnow, i, cyc, errors = 0, best, found, rv, rt, exec_left, exec_task, set, relnow, dok, totaldone, totalmiss;
    reg [W-1:0] df;

    task cfg_task_set(input integer t, input integer p, input integer o, input integer e);
        begin
            @(negedge clk); cfg_we = 1; cfg_task = t; cfg_period = p; cfg_offset = o; cfg_enable = e;
            @(posedge clk); #1;
            per[t] = p; en[t] = e; pend[t] = 0; rel[t] = (mnow + o) % (1 << W);
            if (tick) mnow = (mnow + 1) % (1 << W);
            @(negedge clk); cfg_we = 0;
        end
    endtask

    initial begin
        for (i = 0; i < NT; i = i + 1) begin en[i] = 0; pend[i] = 0; ndone[i] = 0; nmiss[i] = 0; dl[i] = 0; rel[i] = 0; per[i] = 1; end
        mnow = 0; rv = 0; rt = 0; exec_left = 0; exec_task = -1;
        repeat (3) @(negedge clk); rst = 0;
        for (set = 0; set < 3; set = set + 1) begin
            for (i = 0; i < NT; i = i + 1) begin
                wcet[i] = 1 + $urandom % 3;
                cfg_task_set(i, (set == 0) ? (8 << (i % 4)) : (set == 1) ? 10 + $urandom % 60 : 6 + $urandom % 20, $urandom % 10, (set == 2) ? 1 : (i % 5 != 4));
            end
            for (cyc = 0; cyc < 20000; cyc = cyc + 1) begin
                @(negedge clk);
                tick = (cyc % 4 == 0);
                // CPU: execute the selected job; one tick of work per tick
                done = 0;
                if (rv) begin
                    if (exec_task != rt) begin exec_task = rt; exec_left = wcet[rt]; end
                end
                if (rv && tick) begin exec_left = exec_left - 1; if (exec_left <= 0) done = 1; end
                @(posedge clk); #1;
                // model update with pre-edge state
                dok = done && rv && pend[rt];
                for (i = 0; i < NT; i = i + 1) begin
                    relnow = tick && en[i] && rel[i] == mnow;
                    if (relnow && pend[i] && !(dok && rt == i)) nmiss[i] = nmiss[i] + 1;
                    if (dok && rt == i) begin pend[i] = 0; ndone[i] = ndone[i] + 1; end
                    if (relnow) begin pend[i] = 1; dl[i] = (mnow + per[i]) % (1 << W); rel[i] = dl[i]; end
                end
                if (dok) exec_task = -1;
                // selection uses state before the edge -> compute from state before update: recompute below
                if (tick) mnow = (mnow + 1) % (1 << W);
                if (run_valid !== rv || (rv && run_task !== rt)) begin
                    errors = errors + 1; if (errors < 10) $display("set %0d cyc %0d: run %b/%0d exp %0d/%0d", set, cyc, run_valid, run_task, rv, rt);
                end
                // next selection = EDF over current (post-edge) state, registered at the next edge
                found = 0; best = 0;
                for (i = 0; i < NT; i = i + 1) begin
                    df = dl[i] - dl[best];
                    if (pend[i] && (!found || df[W-1])) begin found = 1; best = i; end
                end
                // DUT registers selection of the pre-edge state; our rv/rt must lag by one cycle
                rv = found; rt = best;
                if (now !== mnow[W-1:0]) begin errors = errors + 1; $display("now"); end
            end
            tick = 0; done = 0;
            totaldone = 0; totalmiss = 0;
            for (i = 0; i < NT; i = i + 1) begin
                @(negedge clk); st_task = i; @(negedge clk); @(negedge clk);
                if (st_done !== ndone[i][15:0] || st_miss !== nmiss[i][15:0]) begin
                    errors = errors + 1; $display("set %0d task %0d: done %0d miss %0d exp %0d %0d", set, i, st_done, st_miss, ndone[i], nmiss[i]);
                end
                totaldone = totaldone + ndone[i]; totalmiss = totalmiss + nmiss[i];
            end
            $display("set %0d: %0d jobs completed, %0d deadline misses so far", set, totaldone, totalmiss);
            rv = 0;
            for (i = 0; i < NT; i = i + 1) cfg_task_set(i, 100, 0, 0);
            repeat (3) @(negedge clk);
            rv = run_valid; rt = run_task;
        end
        if (errors == 0) $display("PASS");
        else $display("FAIL %0d errors", errors);
        $finish;
    end
endmodule
