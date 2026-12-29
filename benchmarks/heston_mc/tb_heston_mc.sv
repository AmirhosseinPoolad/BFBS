// Default: check the single-group and padded three-group trees. Define HESTON_EXTENDED to run
// the full four-size regression, including the 160-lane default and the reset sweep.
// The settings and expected sums of all runs come from gen_heston.py. The ports are compared in every clock with a model of the documented protocol,
// which also predicts the number of clocks of every run.
`timescale 1ns/1ps

module hm_env #(
    parameter int ID = 1, NG = 1, GL = 2, L = 32, O = 4,
    parameter int WORDS = 4096,
    parameter FILE = "heston_a.hex"
) (input logic clk);
    logic        rst = 0, cfg_valid = 0, cfg_ready, cfg_we = 0, cfg_rvalid, busy;
    logic [7:0]  cfg_addr = 0;
    logic [31:0] cfg_wdata = 0, cfg_rdata;
    heston_mc #(.NG(NG), .GL(GL), .L(L), .O(O)) dut (.*);

    int errors = 0, checks = 0;
    task automatic err(input string s);
        errors++;
        if (errors <= 20) $display("env %0d @%0t ERROR %s", ID, $time, s);
    endtask

    // ---------------------------------------------------------------- monitor: registers, busy time, read answers
    logic        up = 0;                            // reset seen
    longint      now = 0, tend = 0;                 // busy until tend
    logic        run = 0;
    logic [31:0] reg_m [0:127];
    logic        have = 0;                          // results of a run are there
    logic [1:0]  rv = 0;
    logic [31:0] rd [0:1];
    logic [31:0] res [0:8*O-1];                     // results of the last run, set by the test when it starts the next one
    logic [31:0] resn [0:8*O-1];
    longint      pend [0:4095];                     // clocks in which the payoffs of a batch end
    int          n_wait = 0, n_run = 0, n_brd = 0;
    int          n_offer = 0, n_held = 0;           // clocks with a start at the port of a running run that has finished batches; such starts taken
    logic        offer = 0;                         // one was at the port in the clock before

    // clocks from the start command to the end of the run
    function automatic longint duration(input int m, input int b);
        longint t, s, e;
        t = 8*NG*GL + 8;
        e = 0;
        for (int i = 0; i < b; i++) begin
            s = t + longint'(m - 1)*L;
            if (s < e) begin s = e; n_wait++; end
            e = s + 39 + longint'(GL)*O*L;
            if (i < 4096) pend[i] = e;
            t = s + L;
        end
        return e + 1 + 20 + O + 17 + $clog2(NG) + 3;
    endfunction
    function automatic logic [31:0] mask(input int a);
        case (a)
            1:          return 32'h1fff;
            2:          return 32'h7ffffff;
            7, 10, 11:  return 32'h3ffffff;
            8, 9, 13, 15: return 32'h1ffffff;
            14:         return 32'hf;
            default:    return (a >= 64 && a < 64 + 4*O) ? ((a % 4 == 3) ? 0 : (a % 4 == 2) ? 32'h7f : '1) : (a >= 3 && a < 14) ? '1 : 0;
        endcase
    endfunction

    logic        e_busy;
    logic [26:0] e_done;
    longint      t0;
    int          nb = 0;
    always @(posedge clk) begin
        if (run && now >= tend) begin
            run = 0;
            have = 1;
            for (int i = 0; i < 8*O; i++) res[i] = resn[i];
        end
        e_busy = run;
        e_done = nb;
        if (run) begin
            e_done = 0;
            for (int i = 0; i < nb && i < 4096; i++) if (now > t0 + pend[i]) e_done = i + 1;
        end
        if (up) begin
            checks++;
            if (busy !== e_busy) err($sformatf("busy %b", busy));
            if (cfg_ready !== !(cfg_we && e_busy)) err($sformatf("cfg_ready %b", cfg_ready));
            if (cfg_rvalid !== rv[1]) err($sformatf("cfg_rvalid %b", cfg_rvalid));
            if (rv[1]) begin
                checks++;
                if (cfg_rdata !== rd[1]) err($sformatf("read %h expected %h", cfg_rdata, rd[1]));
            end
        end
        rv = {rv[0], 1'b0};
        rd[1] = rd[0];
        if (cfg_valid && !cfg_we) begin
            rv[0] = 1;
            if (cfg_addr == 0) rd[0] = {4'd0, e_done + 27'(skip), e_busy};
            else if (cfg_addr < 128) rd[0] = reg_m[cfg_addr[6:0]];
            else begin
                rd[0] = (int'(cfg_addr) - 128 >= 8*O || !have) ? 0 : res[int'(cfg_addr) - 128];
                if (e_busy && cfg_addr < 128 + 8*O) n_brd++;
            end
        end
        if (cfg_valid && cfg_we && !e_busy && !rst) begin
            if (cfg_addr == 0 && cfg_wdata[0]) begin
                if (offer) n_held++;
                run = 1;
                n_run++;
                t0 = now;
                nb = reg_m[2] - skipn;
                tend = now + 1 + duration(reg_m[1], nb);
            end else if (cfg_addr < 128) reg_m[cfg_addr[6:0]] = cfg_wdata & mask(cfg_addr);
        end
        offer = cfg_valid && cfg_we && cfg_addr == 0 && cfg_wdata[0] && e_busy && e_done != 0 && !rst;
        if (offer) n_offer++;
        if (rst) begin
            up = 1; run = 0; rv = 0; have = 0; nb = 0;
            for (int i = 0; i < 128; i++) reg_m[i] = 0;
        end
        now++;
    end

    // ---------------------------------------------------------------- host accesses, inputs change at the falling edge
    int gap = 0;                                    // percent
    logic abort = 0;
    task automatic host(input logic we, input int a, input logic [31:0] d);
        while (($urandom % 100) < gap) @(negedge clk);
        if (!abort) begin
            cfg_valid = 1; cfg_we = we; cfg_addr = 8'(a); cfg_wdata = d;
            do @(posedge clk); while (cfg_ready !== 1'b1 && !abort);
            @(negedge clk) cfg_valid = 0;
            cfg_we = $urandom; cfg_addr = $urandom; cfg_wdata = $urandom;
        end
    endtask

    logic [31:0] f [0:WORDS-1];
    int          runs, stride;
    initial begin
        for (int i = 0; i < WORDS; i++) f[i] = 'x;
        $readmemh(FILE, f, 0, WORDS - 1);
        runs = f[0];
        stride = 15 + 11*O;
        if (f[1 + runs*stride] !== 32'h600dc0de) err({FILE, " is damaged"});
    end
    // settings of run r in random order of the registers, unused bits at random
    task automatic settings(input int r);
        int b, k;
        b = 1 + r*stride;
        k = $urandom % 15;
        for (int i = 0; i < 15; i++) host(1, 1 + (i + k) % 15, f[b + (i + k) % 15] | ($urandom & ~mask(1 + (i + k) % 15)));
        k = $urandom % (3*O);
        for (int i = 0; i < 3*O; i++) begin
            int j;
            j = (i + k) % (3*O);
            host(1, 64 + 4*(j / 3) + j % 3, f[b + 15 + j] | ($urandom & ~mask(64 + 4*(j / 3) + j % 3)));
        end
    endtask
    task automatic start(input int r);
        for (int i = 0; i < 8*O; i++) resn[i] = f[1 + r*stride + 15 + 3*O + i];
        host(1, 0, $urandom | 1);
    endtask
    task automatic finish();
        do @(negedge clk); while (busy !== 1'b0);
    endtask
    task automatic results();
        for (int i = 0; i < 8*O; i++) host(0, 128 + i, 0);
    endtask

    // With gap zero, read option 0 on every edge across publication, then check all options.
    task automatic read_across_completion(input int r);
        settings(r);
        start(r);
        while (now < tend - O - 4) @(negedge clk);
        repeat (O + 6) host(0, 128, 0);
        results();
    endtask

    task automatic one_run(input int r);
        settings(r);
        if ($urandom % 2) for (int i = 0; i < 128; i++) host(0, i, 0);
        start(r);
        if (r % 3 != 0) begin                       // reads during the run, and writes that are given up or wait for its end
            for (int i = 0; i < 60; i++) host(0, ($urandom % 3) ? 0 : $urandom, 0);
            cfg_valid = 1; cfg_we = 1; cfg_addr = 8'($urandom % 80); cfg_wdata = $urandom;
            repeat (1 + $urandom % 20) @(negedge clk);
            if (busy) cfg_valid = 0;
        end
        if (r % 3 == 2) begin host(1, 3, f[1 + r*stride + 2]); end else finish();
        results();
        host(0, 0, 0);
    endtask

    task automatic start_up();
        repeat (3) @(negedge clk);
        rst = 1;
        @(negedge clk) rst = 0;
        for (int i = 0; i < 256; i++) host(0, i, 0);
    endtask

    // a second start straight behind the end of a run, without new settings
    task automatic again(input int r);
        settings(r);
        start(r); finish(); start(r); finish(); results();
        host(1, 0, 32'hfffffffe);                   // bit 0 clear: no start
        repeat (5) @(negedge clk);
        results();
    endtask

    // starts offered while run r (two or more batches) goes on, d clocks after its first batch has ended: one is given up after n clocks and changes
    // nothing; one is held until it is taken, and the second run begins in the clock after busy has fallen
    task automatic busy_starts(input int r, input int d, input int n);
        settings(r);
        for (int h = 0; h < 2; h++) begin
            start(r);
            do @(negedge clk); while (e_done == 0);
            repeat (d) @(negedge clk);
            if (h == 0) begin
                cfg_valid = 1; cfg_we = 1; cfg_addr = 0; cfg_wdata = $urandom | 1;
                for (int i = 0; i < n && busy; i++) @(negedge clk);
                cfg_valid = 0;
                host(0, 0, 0);
            end else start(r);
            finish();
            results();
            host(0, 0, 0);
        end
    endtask

    // the upper bits of the sums and of the batch counters: after the first batch of run r (it has two or more) all sums get an offset, and n
    // batches are skipped; the offsets have to come out in the results. With n = 2^k - 1 and two batches the first batch ends at a count that differs
    // from BATCHES in bit k only
    logic [223:0] offs;
    logic         poke = 0;
    int           skip = 0, skipn = 0;
    genvar g;
    generate for (g = 0; g < NG; g = g + 1) begin : g_poke
        always @(posedge poke) for (int o = 0; o < O; o++)
            dut.g_leaf[g].g_group.group.payoff.amem[o] = dut.g_leaf[g].g_group.group.payoff.amem[o] + offs;
    end endgenerate
    task automatic long_run(input int r, input logic [79:0] a, input logic [79:0] b, input logic [63:0] c, input int n);
        logic [223:0] w;
        skipn = n;
        settings(r);
        host(1, 2, n + f[1 + r*stride + 1]);
        start(r);
        while (dut.done == 0) @(negedge clk);
        repeat (25) @(negedge clk);                 // the sums of the first batch are complete, those of the second have not begun
        offs = {a, b, c};
        poke = 1;
        skip = n;
        dut.batch = dut.batch + 27'(skip);
        dut.done  = dut.done + 27'(skip);
        #1 poke = 0;
        for (int o = 0; o < O; o++) begin
            w = {resn[8*o+7][15:0], resn[8*o+6], resn[8*o+5], resn[8*o+4][15:0], resn[8*o+3], resn[8*o+2], resn[8*o+1], resn[8*o]};
            w = {w[223:144] + 80'(NG*a), w[143:64] + 80'(NG*b), w[63:0] + 64'(NG*c)};
            for (int i = 0; i < 2; i++) resn[8*o+i] = w[32*i +: 32];
            for (int i = 0; i < 3; i++) resn[8*o+2+i] = 32'(w[143:64] >> 32*i);
            for (int i = 0; i < 3; i++) resn[8*o+5+i] = 32'(w[223:144] >> 32*i);
        end
        host(0, 0, 0);
        finish();
        results();
        host(0, 0, 0);
        skip = 0;
        skipn = 0;
    endtask

    // one-clock reset d clocks after a start, d = first, first + inc ..; then the run again
    int sweep_busy = 0, sweep_idle = 0;
    task automatic reset_sweep(input int r, input int first, input int len, input int inc);
        for (int d = first; d < len; d += inc) begin
            settings(r);
            start(r);
            repeat (d) @(negedge clk);
            rst = 1;
            case (d % 4)                            // an access offered in the clock of the reset
                0: begin cfg_valid = 1; cfg_we = 0; cfg_addr = 8'(d); end
                1: begin cfg_valid = 1; cfg_we = 1; cfg_addr = 8'(d / 4 % 16); cfg_wdata = '1; end
                2: begin cfg_valid = 1; cfg_we = 1; cfg_addr = 8'(64 + d / 4 % (4*O)); cfg_wdata = '1; end
                default: ;
            endcase
            @(posedge clk);
            case (busy)
                1'b1: sweep_busy++;
                1'b0: sweep_idle++;
                default: err("busy unknown at sweep reset");
            endcase
            @(negedge clk) rst = 0;
            cfg_valid = 0;
            if (d % 8 < 4) for (int i = 0; i < 16 + d % 8; i++) host(0, (i < 16) ? i : 128 + i, 0);
            settings(r);
            if (d % 16 == 5) for (int i = 0; i < 128; i++) host(0, i, 0);
            start(r);
            finish();
            results();
        end
    endtask

    // accesses offered together with a reset while idle, after registers and results hold something
    task automatic idle_resets(input int r);
        for (int i = 0; i < 40; i++) begin
            settings(r);
            if (i % 4 == 0) begin start(r); finish(); end
            if (i % 5 == 0) host(0, 128, 0);        // its answer is one clock (i even) or two clocks away from the reset
            if (i % 10 == 5) @(negedge clk);
            rst = 1; cfg_valid = 1; cfg_we = (i % 8 != 0); cfg_addr = (i < 32) ? 8'(i / 2) : 8'(64 + i % 3); cfg_wdata = '1;
            @(negedge clk);
            if (i % 3 == 0) @(negedge clk);
            rst = 0; cfg_valid = 0;
            for (int k = 0; k < 16 + 4*O; k++) host(0, (k < 16) ? k : 48 + k, 0);
            host(0, 128 + i % (8*O), 0);
        end
    endtask

    task automatic report();
        repeat (4) @(negedge clk);
        if (ID == 1 && (n_offer == 0 || n_held == 0)) err("no start was offered during a run with finished batches");
        $display("env %0d: NG=%0d GL=%0d L=%0d O=%0d: %0d checks %0d errors; %0d runs, %0d waits of a last step, %0d reads of results during a run, %0d sweep resets while busy, %0d while idle, %0d clocks with a start offered after a batch, %0d held until taken",
                 ID, NG, GL, L, O, checks, errors, n_run, n_wait, n_brd, sweep_busy, sweep_idle, n_offer, n_held);
    endtask
endmodule

module tb_heston_mc;
    logic clk = 0;
    logic [3:0] on = 4'b0001;                   // one instance is clocked at a time
    always #5 clk = !clk;
    wire clk1 = clk & on[0], clk2 = clk & on[1], clk3 = clk & on[2], clk4 = clk & on[3];
    hm_env #(.ID(1), .NG(1),  .GL(2), .L(32),  .O(4),  .WORDS(3247), .FILE("heston_a.hex")) e1 (.clk(clk1));      // smallest GL, L and O
    hm_env #(.ID(2), .NG(3),  .GL(4), .L(64),  .O(16), .WORDS(2103), .FILE("heston_b.hex")) e2 (.clk(clk2));
`ifdef HESTON_EXTENDED
    hm_env #(.ID(3), .NG(2),  .GL(8), .L(256), .O(8),  .WORDS(620), .FILE("heston_c.hex")) e3 (.clk(clk3));      // largest L
    hm_env #(.ID(4), .NG(20), .GL(8), .L(64),  .O(8),  .WORDS(208), .FILE("heston_d.hex")) e4 (.clk(clk4));      // the defaults of the design
`endif

    task automatic sw(input logic [3:0] n);
        @(negedge clk);
        #1 on = n;
        @(negedge clk);
    endtask
    int errors, checks;
    initial begin
        e1.start_up();
        e1.read_across_completion(0);
        e1.read_across_completion(32);
        e1.start_up();                           // previously populated banks, no valid result
        e1.read_across_completion(32);
`ifdef HESTON_EXTENDED
        for (int r = 0; r < e1.runs; r++) begin e1.gap = (r % 2) ? 40 : 0; e1.one_run(r); end
        e1.gap = 0;
        e1.again(4);
        e1.long_run(0, {80{1'b1}} >> 1, 80'h5a5a_00000000_ffffffff, 64'h7fff_ffff_ffff_0000, (1 << 26) - 1);
        e1.long_run(0, 80'h1234_ffffffff_00000000, {80{1'b1}} >> 1, 64'h0123_ffff_ffff_ffff, (1 << 25) - 1);
        e1.idle_resets(1);
        e1.reset_sweep(32, 0, 720, 1);             // two batches of two steps: every clock of the run
        for (int d = 0; d < 260; d += 9) e1.busy_starts(32, d, 1 + d % 4);
        for (int r = 0; r < e1.runs; r++) if (e1.f[2 + r*e1.stride] >= 3 && e1.f[1 + r*e1.stride] < 100) e1.busy_starts(r, 5*r, 3);
        if (e1.sweep_busy != 691 || e1.sweep_idle != 29) e1.err("incomplete full reset sweep");
`else
        e1.one_run(2);                           // ties around strikes and barriers
        e1.one_run(42);                          // saturated price
        e1.one_run(44);                          // extreme Gaussian input
        e1.one_run(50);                          // barriers at path extrema
        e1.one_run(3);                           // x and v saturated
        e1.one_run(34);                          // digital put with the strike equal to the price
        e1.reset_sweep(32, 70, 71, 1);            // paths under way, the first results on their way
        e1.reset_sweep(32, 200, 201, 1);          // payoffs of the first batch beside the next paths
        e1.reset_sweep(32, 689, 692, 1);          // two final busy edges and the first idle edge
        if (e1.sweep_busy != 4 || e1.sweep_idle != 1) e1.err("missed reset offset");
        e1.busy_starts(32, 0, 3);
`endif
        e1.report();

        sw(4'b0010);
        e2.start_up();
`ifdef HESTON_EXTENDED
        for (int r = 0; r < e2.runs; r++) begin e2.gap = (r % 2) ? 40 : 0; e2.one_run(r); end
        e2.gap = 0;
        e2.long_run(0, 80'h2aaa_ffffffff_ffffffff, 80'h2bcd_ffffffff_ffffffff, 64'h2fff_ffff_ffff_0000, 1 << 26);
        e2.reset_sweep(0, 100, 9000, 977);
`else
        e2.one_run(0);                           // stochastic payoffs across three groups, all 16 options
`endif
        e2.report();
        checks = e1.checks + e2.checks;
        errors = e1.errors + e2.errors;
`ifdef HESTON_EXTENDED

        sw(4'b0100);
        e3.start_up();
        for (int r = 0; r < e3.runs; r++) e3.one_run(r);
        e3.report();

        sw(4'b1000);
        e4.start_up();
        for (int r = 0; r < e4.runs; r++) e4.one_run(r);
        e4.reset_sweep(1, 2000, 2001, 1);
        e4.report();

        errors += e3.errors + e4.errors;
        checks += e3.checks + e4.checks;
`endif
        if (errors == 0) $display("PASS (%0d checks)", checks);
        else             $display("FAIL: %0d errors in %0d checks", errors, checks);
        $finish;
    end
    initial begin
`ifdef HESTON_EXTENDED
        #1000ms;
`else
        #2ms;
`endif
        $display("FAIL: timeout");
        $finish;
    end
endmodule
