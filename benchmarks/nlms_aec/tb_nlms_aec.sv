// Self-checking bench for nlms_aec.
// Every result (channel, e, y, held flag) is compared with vec_<TAPS>_<P>.hex, written by gen_vectors.py from the integer
// model in aec_model.py. Independent of the model:
//   - the clock of every output, whenever nothing is stalled, from the timing in the header of nlms_aec.sv;
//   - a channel that has not adapted since its restart gives e = d, y = 0;
//   - after convergence on an echo without near-end speech the error energy is at least DB below the echo;
//   - with the outputs stalled exactly five samples are taken; outputs hold while stalled.
// Passes: single samples; full load; random idle clocks and stalls; long stalls; one-clock resets at every offset of a
// loaded pipeline, each followed at once by a stream that is checked completely, its clocks included.
// FULL_SUITE = 0: all four sizes; the default size with the short file vec_2048_16_short.hex, the others with 800 samples in the pass of idle
// clocks and stalls, and resets at every 13th offset (32/16: every 5th; default size: three offsets). FULL_SUITE = 1: all samples in
// every pass, resets at every offset, and at the default size also the filter sums and powers of full-scale histories.
`timescale 1ns/1ps
module tb_core #(parameter int TAPS = 64, P = 4, CHANNELS = 5, HANG = 12, SWEEP = 0, STEP = 1, LIM = 100000, DB = 0, SHORT = 0) (
    input  logic go,
    output logic done,
    output int   errs, checks
);
    localparam int CW = $clog2(CHANNELS), R = TAPS / P, L = $clog2(P), MAXV = 8192, HEAD = 12;
    localparam int TSAME = R + L + 15, TOUT = R + L + 11;       // start to next start of the channel, start to output
    logic clk = 0, rst = 1;
    logic in_valid = 0, in_ready, in_restart = 0, out_valid, out_ready = 1, out_held;
    logic [CW-1:0] in_chan = 0, out_chan;
    logic signed [15:0] in_far = 0, in_mic = 0, out_err, out_echo;
    logic [7:0] in_mu = 0;
    logic [1:0] in_dt = 0;
    nlms_aec #(.TAPS(TAPS), .P(P), .CHANNELS(CHANNELS), .HANG(HANG)) dut (.*);

    typedef struct packed {
        logic [3:0] mark; logic [2:0] zero; logic tail, held, restart; logic [1:0] dt; logic [7:0] chan, mu;
        logic signed [15:0] far, mic, err, echo;
    } vec_t;
    logic [91:0] mem [0:MAXV-1];
    int n = 0;                                          // number of vectors
    string file;
    always begin #5; if (go && !done) clk = !clk; end
    int cyc = 0;
    always @(posedge clk) cyc <= cyc + 1;

    task automatic fail(input string s);
        errs = errs + 1;
        if (errs <= 10) $display("TAPS=%0d P=%0d clock %0d result %0d: %s", TAPS, P, cyc, ne, s);
    endtask
    task automatic stuck(input string s);
        $display("FAIL TAPS=%0d P=%0d clock %0d result %0d: %s, %0d errors before", TAPS, P, cyc, ne, s, errs);
        $finish;
    endtask
    localparam int LONG = 40 * R + 2000;

    // --- monitor, samples everything before the clock edge ---
    int na = 0, ne = 0;                                 // samples accepted, results taken since reset
    int nclean = 0, ntail = 0, nheld = 0, ntimed = 0;
    logic timed = 0;                                    // outputs always ready: every output clock can be predicted
    int tst [0:MAXV-1], tpop [0:MAXV-1];
    int last [0:255];                                   // last sample of the channel, -1: none
    logic clean [0:255], cl [0:MAXV-1];                 // no adaptation since the restart
    real ein = 0, eout = 0;
    logic held = 0;
    logic [CW+33:0] hv;
    wire  [CW+33:0] ov = {out_valid, out_chan, out_err, out_echo, out_held};
    vec_t x, a;
    int t, c;
    always @(posedge clk) begin
        if (rst) begin
            na = 0; ne = 0; held = 0;
            for (int i = 0; i < 256; i++) begin last[i] = -1; clean[i] = 1; end
        end else begin
            if (held) begin
                checks = checks + 1;
                if (ov !== hv) fail("output changed while stalled");
            end
            held = out_valid && !out_ready; hv = ov;
            if (out_valid === 1'bx || in_ready === 1'bx) fail("unknown handshake");
            if (out_valid && out_ready) begin
                x = mem[ne]; checks = checks + 1;
                if (ne >= na) fail("result without sample");
                else if ({out_chan, out_err, out_echo, out_held} !== {x.chan[CW-1:0], x.err, x.echo, x.held})
                    fail($sformatf("got channel %0d err %0d echo %0d held %b, expected %0d %0d %0d %b", out_chan, out_err, out_echo,
                         out_held, x.chan, x.err, x.echo, x.held));
                if (cl[ne]) begin
                    nclean = nclean + 1; checks = checks + 1;
                    if (out_err !== x.mic || out_echo !== 0) fail("not adapted, but the error is not the microphone sample");
                end
                if (timed) begin
                    ntimed = ntimed + 1; checks = checks + 1;
                    if (cyc != tst[ne] + TOUT) fail($sformatf("output at clock %0d, expected %0d", cyc, tst[ne] + TOUT));
                end
                if (x.tail) begin
                    ntail = ntail + 1; ein = ein + real'(x.mic) * real'(x.mic); eout = eout + real'(out_err) * real'(out_err);
                end
                if (out_held) nheld = nheld + 1;
                tpop[ne] = cyc; ne = ne + 1;
            end
            if (in_valid && in_ready) begin
                a = mem[na]; c = int'(a.chan);
                t = cyc + 1;                            // clock of the start of its pass, if nothing stalls
                if (na > 0 && tst[na-1] + R > t) t = tst[na-1] + R;
                if (last[c] >= 0 && tst[last[c]] + TSAME > t) t = tst[last[c]] + TSAME;
                if (na >= 4 && tst[na-4] + TOUT + 1 > t) t = tst[na-4] + TOUT + 1;
                tst[na] = t; last[c] = na;
                if (a.restart) clean[c] = 1;
                cl[na] = clean[c];
                if (a.mu != 0) clean[c] = 0;
                na = na + 1;
            end
        end
    end

    // --- stimulus ---
    int pgap = 0, pstall = 0;
    logic hold_out = 0;
    always @(posedge clk) out_ready <= #1 !hold_out && (pstall == 0 || int'($urandom_range(99)) >= pstall);

    task automatic send(input int i);                   // returns after the clock that took the sample
        int w;
        vec_t s;
        s = mem[i];
        while (int'($urandom_range(99)) < pgap) begin
            in_valid = 0; in_far = 16'($urandom); in_mic = 16'($urandom); in_chan = CW'($urandom); in_restart = 1'($urandom);
            @(posedge clk); #1;
        end
        in_valid = 1; in_chan = s.chan[CW-1:0]; in_far = s.far; in_mic = s.mic; in_mu = s.mu; in_dt = s.dt; in_restart = s.restart;
        w = 0;
        @(posedge clk);
        while (!in_ready) begin
            w++;
            if (w == LONG) stuck("in_ready stays low");
            @(posedge clk);
        end
        #1 in_valid = 0;
    endtask

    task automatic reset();                             // one clock; an interrupted stream keeps in_valid high
        rst = 1; @(posedge clk); #1 rst = 0;
    endtask

    task automatic drain(input int upto);
        int w;
        w = 0;
        while (ne < upto && w < LONG) begin @(posedge clk); #1 w++; end
        checks = checks + 1;
        if (ne != upto) stuck($sformatf("output stops, %0d results expected", upto));
        repeat (2 * R + 40) @(posedge clk);             // nothing may follow
        #1 timed = 0;
    endtask

    int nb, nstall, off;
    initial begin
        done = 0; errs = 0; checks = 0;
        for (int i = 0; i < MAXV; i++) mem[i] = '0;
        wait (go);
        file = $sformatf("vec_%0d_%0d%s.hex", TAPS, P, SHORT ? "_short" : "");
        $readmemh(file, mem);
        while (n < MAXV && mem[n][91:88] === 4'hF) n++;
        if (n < 1000 || n == MAXV || mem[n] !== {4'hE, 88'(n)}) stuck("vector file damaged");      // ends with E and the count
        // single samples
        reset(); timed = 1;
        for (int i = 0; i < 3 * HEAD; i++) begin
            send(i);
            while (ne <= i) begin @(posedge clk); #1; if (cyc > tst[i] + LONG) stuck("no result"); end
            repeat ($urandom_range(12)) @(posedge clk);
            #1;
        end
        drain(3 * HEAD);
        // full load
        reset(); timed = 1;
        for (int i = 0; i < n; i++) send(i);
        drain(n);
        if (DB != 0) begin
            checks = checks + 1;
            $display("TAPS=%0d P=%0d: echo reduced by %0.1f dB over %0d samples", TAPS, P, 10.0 * $log10(ein / (eout + 1.0)), ntail);
            if (ntail < 128 || 10.0 * $log10(ein / (eout + 1.0)) < DB) fail("echo not cancelled");
        end
        // idle clocks and stalls
        reset();
        nb = (n < LIM) ? n : LIM;
        for (int i = 0; i < nb; i++) begin
            if (i % 32 == 0) begin
                case ((i / 32) % 4)
                    0: begin pgap = 0;  pstall = 90; end
                    1: begin pgap = 95; pstall = 0;  end
                    2: begin pgap = 60; pstall = 60; end
                    default: begin pgap = 0; pstall = 98; end
                endcase
            end
            send(i);
        end
        pgap = 0; pstall = 0;
        drain(nb);
        // long stalls: four samples started, one waiting
        reset(); nstall = 0;
        nb = (n < 200) ? n : (LIM < 60) ? 60 : 200;
        fork
            for (int i = 0; i < nb; i++) send(i);
            while (na < nb - 20) begin
                @(posedge clk); #1 hold_out = 1;
                repeat (6 * (R + L + 16)) @(posedge clk);
                #1 checks = checks + 1; nstall++;
                if (in_ready || na - ne != 5) fail($sformatf("stalled with %0d samples inside, expected 5", na - ne));
                hold_out = 0; repeat (1 + $urandom_range(5 * R)) @(posedge clk);
            end
        join
        drain(nb);
        if (nstall < 5) fail("too few long stalls");
        // one-clock reset at every offset (every STEP clocks), then the head at full speed
        for (off = 0; off < SWEEP * STEP; off += STEP) begin
            reset();
            fork
                begin : feeder
                    for (int i = 0; i < 2 * HEAD; i++) send(i);
                end
                begin
                    repeat (off) @(posedge clk);
                    #1 disable feeder;
                end
            join
            reset(); timed = 1;
            for (int i = 0; i < HEAD; i++) send(i);
            drain(HEAD);
        end
        if (ntimed < n || nclean < 10 || nheld < 10) fail("coverage");
        $display("TAPS=%0d P=%0d CHANNELS=%0d: %0d samples, %0d checks, %0d errors, %0d timed, %0d not adapted, %0d held, %0d stalls, clock %0d",
                 TAPS, P, CHANNELS, n, checks, errs, ntimed, nclean, nheld, nstall, cyc);
        done = 1;
    end
endmodule

module tb_nlms_aec #(parameter bit FULL_SUITE = 0);
    localparam int K = 4;
    logic [K:0] go = 1;
    logic [K-1:0] done;
    int errs [K], checks [K];
    int e, c;
    tb_core #(.TAPS(64), .P(4), .CHANNELS(5), .HANG(12), .SWEEP(FULL_SUITE ? 300 : 24), .STEP(FULL_SUITE ? 1 : 13), .LIM(FULL_SUITE ? 100000 : 800), .DB(40)) a (.go(go[0]), .done(done[0]), .errs(errs[0]), .checks(checks[0]));
    tb_core #(.TAPS(32), .P(16), .CHANNELS(2), .HANG(1), .SWEEP(FULL_SUITE ? 100 : 20), .STEP(FULL_SUITE ? 1 : 5), .LIM(FULL_SUITE ? 100000 : 800), .DB(40)) b (.go(go[1]), .done(done[1]), .errs(errs[1]), .checks(checks[1]));
    tb_core #(.TAPS(32), .P(2), .CHANNELS(3), .HANG(7), .SWEEP(FULL_SUITE ? 300 : 24), .STEP(FULL_SUITE ? 1 : 13), .LIM(FULL_SUITE ? 100000 : 800), .DB(40)) d (.go(go[2]), .done(done[2]), .errs(errs[2]), .checks(checks[2]));
    tb_core #(.TAPS(2048), .P(16), .CHANNELS(64), .HANG(240), .SWEEP(FULL_SUITE ? 6 : 3), .STEP(FULL_SUITE ? 331 : 751), .LIM(100), .DB(25), .SHORT(!FULL_SUITE)) f (.go(go[3]), .done(done[3]), .errs(errs[3]), .checks(checks[3]));
    always @(done) for (int i = 0; i < K; i++) if (done[i]) go[i+1] = 1;
    initial begin
        wait (&done);
        e = 0; c = 0;
        for (int i = 0; i < K; i++) begin e += errs[i]; c += checks[i]; end
        if (e == 0) $display("PASS %0d checks", c); else $display("FAIL %0d errors in %0d checks", e, c);
        $finish;
    end
    initial begin #500000000; $display("FAIL timeout"); $finish; end
endmodule
