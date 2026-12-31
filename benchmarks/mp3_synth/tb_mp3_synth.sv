// Self-checking bench for mp3_synth.
// vectors.hex (gen_vectors.py, mp3_model.py) holds voices: sequences of granules of one channel with the expected samples. The
// bench plays voices on channels of its choice, granules of different channels mixed at random, and expects for every granule
// taken 576 samples with the right channel, value and last flag, in the order of the input.
// Parts: full speed with all voices, clocks checked; random idle clocks and stalls; one-clock resets at many offsets, each
// followed at once by checked granules on the channels that were in use. Values of the first beat are wrong in all other beats.
// FULL_SUITE = 0 (default): 5 channels with every voice once, shorter voices in the runs with stalls, resets at places 21, 28, 29 and 32 (with
// and without a beat taken in the clock of the reset, output free and stalled, subband 31 in the transform at 28, a full page at 29, a sample in the
// last stages at 32); 128 channels with a reset while a sample waits at the output and three
// granules on channels 0, 13, 64, 77 and 127 in turn, so that channels whose addresses differ in one upper bit alternate.
// FULL_SUITE = 1: 5, 2 and 128 channels, every channel, all resets.
`timescale 1ns/1ps
module tb_core #(parameter int CHANNELS = 4, SHARE = 1, R0 = 0, R1 = 0, LEN = 99, SL = LEN, SKIP = 1, ONCE = 0, BLOCK = 60000, ALIGN = 0,
                 bit [63:0] PLACES = '1) (
    input  logic go,
    output logic done,
    output int   errs, checks
);
    localparam int CW = $clog2(CHANNELS), MAXW = 1 << 17, MAXG = 256, MAXV = 32, QN = 4096;
    logic          clk = 0, rst = 1, in_valid = 0, in_ready, in_mixed = 0, in_restart = 0, out_valid, out_ready = 1, out_last;
    logic [23:0]   in_data = 0, out_data;
    logic [CW-1:0] in_chan = 0, out_chan;
    logic [1:0]    in_type = 0;
    mp3_synth #(.CHANNELS(CHANNELS)) dut (.*);
    always begin #5; if (go && !done) clk = !clk; end
    int cyc = 0;
    always @(posedge clk) cyc <= cyc + 1;

    // --- vectors: start of every granule and of its expected samples, first granule of every voice ---
    logic [31:0] mem [0:MAXW-1];
    int gpos [0:MAXG-1], epos [0:MAXG-1], vfirst [0:MAXV];
    int nw = 0, ng = 0, nv = 0;

    task automatic fail(input string s);
        errs = errs + 1;
        if (errs <= 10) $display("CHANNELS=%0d clock %0d: %s", CHANNELS, cyc, s);
    endtask
    task automatic stop(input string s);
        $display("FAIL CHANNELS=%0d clock %0d: %s, %0d errors before", CHANNELS, cyc, s, errs);
        $finish;
    endtask

    // --- expected granules, a ring ---
    int qg [0:QN-1], qc [0:QN-1], qt [0:QN-1];               // granule, channel, clock in which its last value was taken
    int qw = 0, qr = 0, n = 0;                               // written, read; sample of the granule under way
    int t_out = 0, t_gran = 0, nheld = 0, speed = 0;         // speed: neither gaps nor stalls
    int lat_min = 1 << 30, isolated = 0;
    logic held = 0;
    logic [CW+25:0] hv;
    wire  [CW+25:0] ov = {out_valid, out_chan, out_data, out_last};
    always @(posedge clk) begin
        if (rst) begin held = 0; qr = qw; n = 0; end
        else begin
            if (out_valid === 1'bx || in_ready === 1'bx) fail("unknown handshake");
            if (held) begin
                checks = checks + 1; nheld = nheld + 1;
                if (ov !== hv) fail("output changed while stalled");
            end
            held = out_valid && !out_ready; hv = ov;
            if (out_valid && out_ready) begin
                checks = checks + 1;
                if (qr == qw) fail("sample without granule");
                else begin
                    if (out_data !== mem[epos[qg[qr % QN]] + n][23:0] || int'(out_chan) !== qc[qr % QN] || out_last !== (n == 575))
                        fail($sformatf("granule %0d (vector %0d) sample %0d: channel %0d last %b value %h, expected %0d %h", qr, qg[qr % QN], n,
                                       out_chan, out_last, out_data, qc[qr % QN], mem[epos[qg[qr % QN]] + n][23:0]));
                    if (speed != 0) begin
                        if (n != 0 && cyc - t_out != 8) fail($sformatf("%0d clocks between samples", cyc - t_out));
                        if (n == 0) begin
                            // the first of a run after the documented time, the others at the documented rate
                            if (isolated != 0) begin
                                if (cyc - qt[qr % QN] != 5983) fail($sformatf("first sample after %0d clocks", cyc - qt[qr % QN]));
                                isolated = 0;
                            end else if (cyc - t_gran != 5376) fail($sformatf("%0d clocks between granules", cyc - t_gran));
                            t_gran = cyc;
                        end
                    end
                    t_out = cyc;
                    n = n + 1;
                    if (n == 576) begin n = 0; qr = qr + 1; end
                end
            end
        end
    end

    int pgap = 0, pstall = 0;                                // percent
    always @(posedge clk) out_ready <= #1 pstall == 0 || int'($urandom_range(99)) >= pstall;

    // --- one granule; values from the vectors or from the generator the vectors were made with ---
    logic abort = 0;
    logic first_of [0:CHANNELS-1];                           // nothing sent on the channel since the reset
    int   shown = 0, autos = 0;
    task automatic send(input int gi, input int ch, input logic newvoice, input int beats);
        logic [31:0] h, s;
        int sh, w;
        logic signed [23:0] v;
        h = mem[gpos[gi]]; s = {4'h8, 28'd0} | mem[gpos[gi]+1][27:0];
        for (int k = 0; k < beats && !abort; k++) begin
            if (h[22]) v = mem[gpos[gi]+1+k][23:0];
            else begin
                s = s ^ (s << 13); s = s ^ (s >> 17); s = s ^ (s << 5);
                sh = int'(h[21:17]) + ((k * int'(h[16:12])) >> 9); if (sh > 23) sh = 23;
                v = s[31:8]; v = v >>> sh;
            end
            while (!abort && int'($urandom_range(99)) < pgap) begin @(posedge clk); #1; end
            if (!abort) begin
                in_valid = 1; in_data = v;
                if (k == 0) begin
                    in_chan = CW'(ch); in_type = h[25:24]; in_mixed = h[26];
                    // a new voice needs a restart; on the first use after a reset it is left to the design every second time
                    in_restart = h[27] || newvoice;
                    if (newvoice && first_of[ch]) begin autos++; if (autos % 2 == 1) in_restart = h[27]; end
                    first_of[ch] = 0;
                end else begin
                    in_chan = CW'(ch + 1); in_type = ~h[25:24]; in_mixed = !h[26]; in_restart = 1;
                end
                w = 0;
                while (!abort && !in_ready) begin @(posedge clk); #1; w++; if (w > 400000) stop("input stays blocked"); end
                if (!abort) begin
                    if (k == 575) begin qg[qw % QN] = gi; qc[qw % QN] = ch; qt[qw % QN] = cyc; qw = qw + 1; end
                    @(posedge clk); #1;
                end
                in_valid = 0;
            end
        end
    endtask
    task automatic drain;
        int w; w = 0;
        while (qr != qw) begin @(posedge clk); #1; w++; if (w > 2000000) stop("samples missing"); end
        repeat (300) begin @(posedge clk); #1; if (out_valid) fail("sample too much"); end
    endtask

    // --- voices on channels: every channel gets `share` voices, at most LEN granules of each; the next granule comes from a random channel ---
    // ONCE: no voice twice in one call. SKIP > 1: only channels 0, SKIP, 64, 64 + SKIP and the last one, one granule on each in turn
    int cv [0:CHANNELS-1], cg [0:CHANNELS-1], cl [0:CHANNELS-1];
    int nextv = 0, startv, left, pick = 0;
    task automatic play(input int share, input int len);
        left = 0; startv = nextv;
        for (int i = 0; i < CHANNELS; i++) begin
            cl[i] = (SKIP == 1 || i % 64 == 0 || i % 64 == SKIP || i == CHANNELS - 1) ? share : 0;
            cg[i] = 0; cv[i] = nextv % nv; nextv++; left += cl[i];
        end
        while (left > 0) begin
            if (SKIP == 1) pick = $urandom_range(CHANNELS - 1); else pick = (pick + 1) % CHANNELS;
            // now and then the same channel again, so that neighbouring granules belong together
            while (cl[pick] == 0) pick = (pick + 1) % CHANNELS;
            repeat (SKIP == 1 ? $urandom_range(1, 3) : 1) if (cl[pick] != 0) begin
                send(vfirst[cv[pick]] + cg[pick], pick, cg[pick] == 0, 576);
                cg[pick]++;
                if (cg[pick] == len || vfirst[cv[pick]] + cg[pick] == vfirst[cv[pick]+1]) begin
                    cg[pick] = 0; cl[pick]--; left--;
                    if (ONCE != 0 && nextv - startv >= nv) begin left -= cl[pick]; cl[pick] = 0; end
                    else begin cv[pick] = nextv % nv; nextv++; end
                end
            end
        end
    endtask

    int p, t0, off;
    initial begin
        done = 0; errs = 0; checks = 0;
        for (int i = 0; i < CHANNELS; i++) first_of[i] = 1;
        wait (go);
        for (int i = 0; i < MAXW; i++) mem[i] = '0;
        $readmemh("vectors.hex", mem);
        p = 0;
        while (mem[p][31:28] == 4'h1) begin
            if (ng == 0 || mem[gpos[ng-1]][23]) begin vfirst[nv] = ng; nv++; end
            gpos[ng] = p; epos[ng] = p + (mem[p][22] ? 577 : 2);
            for (int i = 0; i < 576; i++) if (mem[epos[ng]+i][31:28] != 4'h4) stop("vector file damaged");
            p = epos[ng] + 576; ng++;
        end
        vfirst[nv] = ng;
        if (mem[p] !== {4'hF, 28'(p)} || ng < 20 || !mem[gpos[ng-1]][23]) stop("vector file damaged");
        @(posedge clk); #1 rst = 0;
        // full speed, first granule alone in the design, then as fast as they are taken
        speed = 1; isolated = 1;
        play(SHARE, LEN);
        drain();
        speed = 0;
        // idle clocks, stalls
        if (SHARE > 1 || CHANNELS < 16) begin
            pgap = 40; pstall = 60; play(1, SL);
            pgap = 92; pstall = 5;  play(1, SL);
            pgap = 0;  pstall = 92; play(1, SL);
            pstall = 0; pgap = 0;
            drain();
        end
        // the output blocked until nothing moves any more
        pstall = 100;
        fork
            for (int i = 0; i < 9; i++) send(vfirst[i], i % CHANNELS, 1'b1, 576);
            begin repeat (BLOCK) @(posedge clk); #1 if (in_ready) fail("input open although all pages are full");
                  checks = checks + 1; if (!out_valid) fail("out_valid waits for out_ready"); pstall = 0; end
        join
        drain();
        // one-clock resets R0 .. R1-1, those in PLACES: granules under way on all channels, reset, new voices at once. The first 22 come while
        // the first granule is loaded, the next 12 in one subband slot each, from the 26th of the first granule until its last
        // one is through, the others anywhere
        for (int r = R0; r < R1; r++) if (PLACES[r]) begin
            off = r < 22 ? 27 * r + $urandom_range(26) : r < 34 ? 577 + 168 * (r + 4) + $urandom_range(5, 160) : $urandom_range(1, 45000);
            pstall = r % 3 == 0 ? 95 : 0;
            abort = 0;
            fork
                for (int i = 0; !abort; i++) send(vfirst[$urandom_range(nv - 1)], i % CHANNELS, 1'b1, 576);
                begin
                    repeat (off) @(posedge clk);
                    // ALIGN: the late resets come at a chosen place between two samples, which are 8 clocks apart: with the output
                    // stalled while a sample waits, else 5 clocks after a sample was taken, when the next one is in the last stages
                    if (ALIGN != 0 && r > 29) begin
                        if (pstall != 0) do begin @(posedge clk); #2; end while (!out_valid || out_ready);
                        else begin do @(posedge clk); while (!(out_valid && out_ready)); repeat (4) @(posedge clk); end
                    end
                    #1 rst = 1; abort = 1; in_valid = r % 2; pstall = 0;       // a beat offered in the clock of the reset is lost
                    for (int i = 0; i < CHANNELS; i++) first_of[i] = 1;
                    @(posedge clk); #1 rst = 0; in_valid = 0;
                end
            join
            abort = 0;
            autos = 0;
            if (r % 2 == 0) begin speed = 1; isolated = 1; end
            // many channels: the upper half first, so that the restart of 0 .. 2, which hold old values, is not lost to a neighbour
            if (CHANNELS >= 16) for (int i = 0; i < 3; i++) send(vfirst[i], CHANNELS / 2 + i, 1'b1, 576);
            for (int i = 0; i < 3; i++) begin
                off = $urandom_range(nv - 1);
                send(vfirst[off], i % CHANNELS, 1'b1, 576);
                send(vfirst[off] + 1, i % CHANNELS, 1'b0, 576);
            end
            drain();
            speed = 0;
        end
        if (nheld < 100) fail("coverage: output hardly ever stalled");
        $display("CHANNELS=%0d: %0d granules, %0d checks, %0d errors, clock %0d", CHANNELS, qr, checks, errs, cyc);
        done = 1;
    end
endmodule

module tb_mp3_synth #(parameter bit FULL_SUITE = 0);
    localparam int K = FULL_SUITE ? 3 : 2;
    logic [K:0] go = 1;
    logic [K-1:0] done;
    int errs [K], checks [K];
    int e, c;
    if (FULL_SUITE) begin : extended
        tb_core #(.CHANNELS(5), .SHARE(2), .R1(60)) a (.go(go[0]), .done(done[0]), .errs(errs[0]), .checks(checks[0]));
        tb_core #(.CHANNELS(2), .SHARE(4), .R0(20), .R1(37)) b (.go(go[1]), .done(done[1]), .errs(errs[1]), .checks(checks[1]));
        tb_core #(.CHANNELS(128), .SHARE(1), .R0(31), .R1(35), .LEN(3)) d (.go(go[2]), .done(done[2]), .errs(errs[2]), .checks(checks[2]));
    end else begin : quick
        tb_core #(.CHANNELS(5), .SHARE(13), .R0(21), .R1(43), .SL(2), .ONCE(1), .BLOCK(35000), .ALIGN(1),
                  .PLACES(64'd1 << 21 | 64'd1 << 28 | 64'd1 << 29 | 64'd1 << 32)) a (.go(go[0]), .done(done[0]), .errs(errs[0]), .checks(checks[0]));
        tb_core #(.CHANNELS(128), .SHARE(1), .R0(33), .R1(34), .LEN(3), .SKIP(13), .BLOCK(35000), .ALIGN(1)) d (.go(go[1]), .done(done[1]), .errs(errs[1]), .checks(checks[1]));
    end
    always @(done) for (int i = 0; i < K; i++) if (done[i]) go[i+1] = 1;
    initial begin
        #2000ms;
        $display("FAIL timeout");
        $finish;
    end
    initial begin
        wait (&done);
        e = 0; c = 0;
        for (int i = 0; i < K; i++) begin e += errs[i]; c += checks[i]; end
        if (e == 0) $display("PASS %0d checks", c); else $display("FAIL %0d errors in %0d checks", e, c);
        $finish;
    end
endmodule
