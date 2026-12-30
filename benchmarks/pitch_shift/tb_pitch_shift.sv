// Self-checking bench for pitch_shift.
// Every output sample, its voice, last and clip flags are compared with vec_<N>_<OSAMP>.hex, written by gen_vectors.py
// from the integer model in vocoder.py. Independent of the model: blocks of type 1 (ratio 1.0 since the restart) must
// come out as the input N-HOP samples earlier. Also checked: the clock of the first output of single blocks, the
// frame period under full load, the length of the busy time after every reset, outputs held while stalled.
// Passes: single blocks; full load; random idle clocks and stalls; long stalls that fill every buffer; one-clock resets at every
// offset of a loaded pipeline, each followed at once by a full-speed stream that is checked completely, its clocks included.
`timescale 1ns/1ps
// FULL_SUITE = 0 (default): the default size and two small ones, the first BLK blocks of each file and resets at every STEP-th offset.
// The default size goes on with the next SOLON blocks of voice SOLO alone (ratio 1, until its output is no longer zero), then with PAIRN
// blocks from PAIR1 and from PAIR2 and TAILN blocks from TAIL. At each of the three both voices restart; from TAIL on come the largest
// overlap-add sums and clipped outputs. For each of the 7 bits of the voice index two interleaved voices differ in this bit alone.
// FULL_SUITE = 1: five sizes, all blocks, resets at every offset.
module tb_core #(parameter int N = 64, OSAMP = 4, VOICES = 3, SWEEP = 0, LIM = 1000, TOL = 2, STEP = 1, BLK = 1000,
    TAIL = 0, TAILN = 0, HOLDS = 4, SOLO = 0, SOLON = 0, PAIR1 = 0, PAIR2 = 0, PAIRN = 0, SINGLES = 10, REAL = 0) (
    input  logic go,
    output logic done,
    output int   errs, checks
);
    localparam int HOP = N / OSAMP, VW = $clog2(VOICES), MAXW = 40000, S = $clog2(N) / 2;
    localparam int HEAD = 10;                           // blocks that need no earlier history
    localparam int TFFT = S * (N / 4) + (S - 1) * 9;
    localparam int TTWO = N + TFFT + N / 2 + 60;            // two frames under full load
    localparam int RUN = 6;                             // blocks sent after each reset of the sweep
    localparam int LSINGLE = N + 2 * TFFT + N / 2 + 87;    // last input sample to first output sample
    logic clk = 0, rst = 1;
    logic in_valid = 0, in_ready, in_restart = 0, out_valid, out_ready = 1, out_last, out_clip;
    logic signed [15:0] in_data = 0, out_data;
    logic [VW-1:0] in_voice = 0, out_voice;
    logic [15:0] in_ratio = 0;
    pitch_shift #(.N(N), .OSAMP(OSAMP), .VOICES(VOICES)) dut (.*);

    logic [39:0] mem [0:MAXW-1];
    int blocks;
    string file;
    always begin #5; if (go && !done) clk = !clk; end
    int cyc = 0;
    always @(posedge clk) cyc <= cyc + 1;

    task automatic fail(input string s);
        errs++;
        if (errs <= 10) $display("N=%0d OSAMP=%0d clock %0d block %0d sample %0d: %s", N, OSAMP, cyc, eb, es, s);
    endtask

    // nothing moves any more: no point in going on
    task automatic stuck(input string s);
        $display("FAIL N=%0d OSAMP=%0d clock %0d block %0d sample %0d: %s, %0d errors before", N, OSAMP, cyc, eb, es, s, errs);
        $finish;
    endtask
    // --- in_ready stays low for the clearing of the voice state or of the inverse FFT buffers, whichever is longer ---
    localparam int BUSY = (VOICES > N / 4) ? VOICES : N / 4;
    int nbusy = 0, nrst = 0;
    logic ready_seen = 0;
    always @(posedge clk)
        if (rst) begin nbusy <= 0; ready_seen <= 0; end
        else if (!ready_seen) begin
            if (in_ready) begin
                ready_seen <= 1; nrst <= nrst + 1;
                if (nbusy != BUSY) fail($sformatf("busy for %0d clocks after reset, expected %0d", nbusy, BUSY));
            end else nbusy <= nbusy + 1;
        end

    localparam int LONG = 40 * N + 2000;                // longer than any stall the bench makes

    // --- monitor ---
    int eb = 0, es = 0;                                 // expected block, sample
    int stop_eb = 0;                                    // blocks sent so far
    int tfirst = 0, nclip = 0, nident = 0, nreal = 0;
    int tout [0:1023];                                  // clock of the first sample of each output block
    logic held = 0;
    logic [16+VW+2:0] hv;
    wire  [16+VW+2:0] ov = {out_valid, out_last, out_clip, out_voice, out_data};
    int hist [0:255][0:1023];                           // last N samples of every voice, for type 1
    wire [39:0] hdr = mem[eb * (HOP + 1)], ex = mem[eb * (HOP + 1) + 1 + es];
    int want, diff;
    always @(posedge clk) if (!rst) begin
        if (held) begin
            checks <= checks + 1;
            if (ov !== hv) fail("output changed while stalled");
        end
        held <= out_valid && !out_ready; hv <= ov;
        if (out_valid === 1'bx) fail("out_valid unknown");
        if (out_valid && out_ready) begin
            checks <= checks + 1;
            if (eb >= stop_eb) fail("output without input");
            else if ({out_voice, out_last, out_clip, out_data} !==
                     {hdr[16 +: VW], es == HOP - 1, ex[34], ex[31:16]})
                fail($sformatf("got voice %0d last %b clip %b data %0d, expected %0d %b %b %0d", out_voice, out_last,
                     out_clip, out_data, hdr[16 +: VW], es == HOP - 1, ex[34], $signed(ex[31:16])));
            if (out_clip) nclip <= nclip + 1;
            if (hdr[35:32] == 4'd1) begin               // the input N-HOP samples earlier
                want = hist[int'(hdr[23:16])][es];
                diff = int'(out_data) - want;
                nident <= nident + 1; nreal <= nreal + int'(want != 0); checks <= checks + 1;
                if (diff > TOL || diff < -TOL) fail($sformatf("ratio 1: got %0d, input was %0d", out_data, want));
            end
            if (es == 0) begin tfirst <= cyc; tout[eb] = cyc; end
            if (es == HOP - 1) begin
                es = 0; eb = eb + 1;
                if (eb * (HOP + 1) < MAXW && eb < blocks) shift_in(eb);
            end else es = es + 1;
        end
    end else begin held <= 0; end

    // history of the voice of block b including block b
    task automatic shift_in(input int b);
        int v, a;
        a = b * (HOP + 1); v = int'(mem[a][23:16]);
        for (int i = 0; i < N; i++) begin
            if (mem[a][28]) hist[v][i] = 0;
            if (i >= HOP) hist[v][i-HOP] = hist[v][i];
        end
        for (int i = 0; i < HOP; i++) hist[v][N-HOP+i] = int'($signed(mem[a+1+i][15:0]));
    endtask

    // --- stimulus ---
    int pgap = 0, pstall = 0;                           // percent of idle clocks, of stalled clocks
    logic hold_out = 0;
    always @(posedge clk) out_ready <= #1 !hold_out && (int'($urandom_range(99)) >= pstall);

    task automatic send(input int b);                   // returns after the clock that took the last sample
        int a, t;
        a = b * (HOP + 1);
        stop_eb = b + 1;
        for (int i = 0; i < HOP; i++) begin
            while (int'($urandom_range(99)) < pgap) begin
                in_valid = 0; in_data = 16'($urandom); in_voice = VW'($urandom); in_restart = 1'($urandom);
                @(posedge clk); #1;
            end
            in_valid = 1; in_data = mem[a+1+i][15:0];
            // the side inputs count with the first sample only
            in_voice = (i == 0) ? mem[a][16 +: VW] : VW'($urandom);
            in_ratio = (i == 0) ? mem[a][15:0] : 16'($urandom);
            in_restart = (i == 0) ? mem[a][28] : 1'($urandom);
            t = 0;
            @(posedge clk);
            while (!in_ready) begin
                t++;
                if (t == LONG) stuck("in_ready stays low");
                @(posedge clk);
            end
            #1;
        end
        in_valid = 0;
    endtask

    task automatic reset(input int len);
        rst = 1;                                    // an interrupted stream keeps in_valid high in this clock
        repeat (len) @(posedge clk);
        #1 rst = 0; trst = cyc; es = 0; eb = 0; stop_eb = 0;
        for (int v = 0; v < 256; v++) for (int i = 0; i < N; i++) hist[v][i] = 0;
        shift_in(0);
    endtask

    task automatic drain(input int upto);
        int t;
        t = 0;
        while (eb < upto && t < LONG) begin @(posedge clk); #1 t++; if (hold_out || pstall > 90) t = 0; end
        checks++;
        if (t == LONG) stuck($sformatf("output stops, %0d blocks expected", upto));
        repeat (8) @(posedge clk);
        #1;
    endtask

    // the selection of the default run: moves cnt blocks down to the end of the stream; the first two start their voices
    task automatic append(input int from, cnt);
        if (from < blocks || !mem[from * (HOP + 1)][28]) fail("no vectors");
        for (int i = 0; i < cnt * (HOP + 1); i++) mem[blocks * (HOP + 1) + i] = mem[from * (HOP + 1) + i];
        blocks += cnt;
    endtask

    int t0, n, nper, off, nb, nfull;
    int trst, tclean;                                   // clock of the last reset; from a clean one to block RUN-1
    logic aborted;
    initial begin
        done = 0; errs = 0; checks = 0;
        for (int i = 0; i < MAXW; i++) mem[i] = '0;
        wait (go);
        file = $sformatf("vec_%0d_%0d.hex", N, OSAMP);
        $readmemh(file, mem);
        blocks = 0;
        while (mem[blocks * (HOP + 1)][39:36] === 4'hF) blocks++;
        if (blocks < 50) fail("no vectors");
        if (TAILN > 0) begin
            if (blocks < TAIL + TAILN || TAIL < BLK || !mem[TAIL * (HOP + 1)][28]) fail("no vectors");
            blocks = BLK;
            for (int b = BLK; b < TAIL && blocks < BLK + SOLON; b++) if (mem[b * (HOP + 1)][23:16] == 8'(SOLO)) begin
                for (int i = 0; i <= HOP; i++) mem[blocks * (HOP + 1) + i] = mem[b * (HOP + 1) + i];
                blocks++;
            end
            if (blocks != BLK + SOLON) fail("no vectors");
            append(PAIR1, PAIRN);
            append(PAIR2, PAIRN);
            append(TAIL, TAILN);
        end else if (blocks > BLK) blocks = BLK;
        // single blocks: exact clock of the first output sample
        reset(1);
        for (int b = 0; b < SINGLES; b++) begin
            send(b); t0 = cyc;
            drain(b + 1);
            // blocks 0 and 1 start their voices, which adds the clearing of N/2 phases
            n = tfirst - t0 - (b < 2 ? N / 2 : 0);
            checks++;
            if (n != LSINGLE) fail($sformatf("first output after %0d clocks, expected %0d", n, LSINGLE));
        end
        // full load
        reset(1);
        nper = 0;
        for (int b = 0; b < blocks; b++) send(b);
        drain(blocks);
        tclean = tout[RUN-1] - trst;
        for (int b = 10; b < blocks; b++) begin             // two buffers: pairs of frames have a fixed period
            n = 0;
            for (int i = b - 7; i <= b; i++) if (mem[i * (HOP + 1)][28]) n++;
            if (n == 0) begin
                nper++; checks++;
                if (tout[b] - tout[b-2] != TTWO)
                    fail($sformatf("block %0d: %0d clocks for two frames, expected %0d", b, tout[b] - tout[b-2], TTWO));
            end
        end
        if (nper < 5) fail("frame period not checked");
        // idle clocks and stalls
        reset(1);
        pgap = 40; pstall = 45;
        nb = (blocks < LIM) ? blocks : LIM;
        for (int b = 0; b < nb; b++) begin
            if (b % 16 == 0) begin pgap = (b % 48 == 16) ? 85 : (b % 48 == 32) ? 0 : 40; pstall = (b % 32 == 0) ? 45 : 5; end
            send(b);
        end
        drain(nb);
        // long stalls: everything fills up, then runs out at full speed
        reset(1);
        pgap = 0; pstall = 0; nb = (LIM < 80) ? LIM : 80; nfull = 0;
        fork
            for (int b = 0; b < nb; b++) send(b);
            repeat (HOLDS) begin
                hold_out = 1; repeat (16 * N + 1500) @(posedge clk);
                #1;
                if (stop_eb < nb) begin                     // blocks are still waiting to go in
                    nfull++; checks++;
                    if (in_ready) fail("in_ready high although all buffers must be full");
                end
                hold_out = 0; repeat (9 * N) @(posedge clk);
            end
        join
        drain(nb);
        if (nfull < 2) fail("buffers never seen full");
        // one-clock reset at every offset, then the head blocks at full speed
        for (off = 0; off < SWEEP; off += STEP) begin
            reset(1);
            aborted = 0;
            fork
                begin : feeder
                    for (int b = 0; b < HEAD; b++) send(b);
                end
                begin
                    repeat (off) @(posedge clk);
                    #1 disable feeder;
                end
            join
            reset(1);
            for (int b = 0; b < RUN; b++) send(b);
            drain(RUN);
            checks++;                                       // nothing left over that costs time either
            if (tout[RUN-1] - trst != tclean)
                fail($sformatf("reset at %0d: block %0d after %0d clocks, expected %0d", off, RUN - 1, tout[RUN-1] - trst, tclean));
        end
        if (nreal < REAL) fail($sformatf("ratio 1 compared with %0d samples other than zero only", nreal));
        checks += nrst;                                     // four resets above and at least one per offset
        if (nrst < 4 + (SWEEP + STEP - 1) / STEP) fail($sformatf("busy time measured after %0d resets only", nrst));
        $display("N=%0d OSAMP=%0d VOICES=%0d: %0d blocks, %0d checks, %0d errors, %0d clipped, %0d ratio-1 samples (%0d not zero), %0d periods, clock %0d",
                 N, OSAMP, VOICES, blocks, checks, errs, nclip, nident, nreal, nper, cyc);
        done = 1;
    end
endmodule

module tb_pitch_shift #(parameter bit FULL_SUITE = 0);
    localparam int K = FULL_SUITE ? 5 : 3;
    logic [K:0] go = 1;
    logic [K-1:0] done;
    int errs [K], checks [K];
    int e, c;
    if (FULL_SUITE) begin : extended
        tb_core #(.N(64), .OSAMP(4), .VOICES(3), .SWEEP(640), .REAL(64)) a (.go(go[0]), .done(done[0]), .errs(errs[0]), .checks(checks[0]));
        tb_core #(.N(64), .OSAMP(16), .VOICES(2), .SWEEP(40)) b (.go(go[1]), .done(done[1]), .errs(errs[1]), .checks(checks[1]));
        tb_core #(.N(256), .OSAMP(8), .VOICES(5), .SWEEP(3)) d (.go(go[2]), .done(done[2]), .errs(errs[2]), .checks(checks[2]));
        tb_core #(.N(1024), .OSAMP(16), .VOICES(128), .LIM(40), .REAL(500)) f (.go(go[3]), .done(done[3]), .errs(errs[3]), .checks(checks[3]));
        // more voices than N/4: the clearing of the voice state decides the busy time
        tb_core #(.N(64), .OSAMP(8), .VOICES(20), .SWEEP(80)) h (.go(go[4]), .done(done[4]), .errs(errs[4]), .checks(checks[4]));
    end else begin : quick
        tb_core #(.N(64), .OSAMP(4), .VOICES(3), .SWEEP(640), .STEP(41), .LIM(100), .REAL(64)) a (.go(go[0]), .done(done[0]), .errs(errs[0]), .checks(checks[0]));
        tb_core #(.N(1024), .OSAMP(16), .VOICES(128), .LIM(24), .BLK(36), .TAIL(256), .TAILN(56), .HOLDS(2),
            .SOLO(111), .SOLON(15), .PAIR1(178), .PAIR2(224), .PAIRN(20), .SINGLES(4), .REAL(128)) f (.go(go[1]), .done(done[1]), .errs(errs[1]), .checks(checks[1]));
        // more voices than N/4: the clearing of the voice state decides the busy time
        tb_core #(.N(64), .OSAMP(8), .VOICES(20), .SWEEP(80), .STEP(53), .LIM(60), .BLK(150)) h (.go(go[2]), .done(done[2]), .errs(errs[2]), .checks(checks[2]));
    end
    always @(done) for (int i = 0; i < K; i++) if (done[i]) go[i+1] = 1;
    initial begin
        wait (&done);
        e = 0; c = 0;
        for (int i = 0; i < K; i++) begin e += errs[i]; c += checks[i]; end
        if (e == 0) $display("PASS %0d checks", c); else $display("FAIL %0d errors in %0d checks", e, c);
        $finish;
    end
    initial begin #2000000000; $display("FAIL timeout"); $finish; end
endmodule
