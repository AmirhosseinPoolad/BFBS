`timescale 1ns/1ps
// Plays the scripts of gen_vectors.py (format there) into the predistorter at five sizes, the ends of both parameter ranges among them. Checked in every clock: out_valid is in_valid delayed by
// exactly the documented latency, cfg_ready is low for 26 clocks after a commit and high otherwise. Checked for every beat: samples and limit flags.
module tb_core #(parameter int LANES = 1, TERMS = 3, parameter FILE = "") (
    input  logic go,
    output logic done,
    output int   errs, checks
);
    localparam int LAT = 33 + $clog2(TERMS + 1), MAXW = 1 << 16;
    logic                clk = 0, rst = 1, in_valid = 0, out_valid, cfg_valid = 0, cfg_ready;
    logic [32*LANES-1:0] in_iq = '0, out_iq;
    logic [LANES-1:0]    out_sat;
    logic [12:0]         cfg_addr = '0;
    logic [35:0]         cfg_data = '0;
    dpd_gmp #(.LANES(LANES), .TERMS(TERMS)) dut (.*);
    always begin #5; if (go && !done) clk = !clk; end

    logic [71:0] mem [0:MAXW-1];
    int cyc = 0, epochs = 0, beats = 0, nsat = 0, nsame = 0, nwait = 0, nrst = 0;

    task automatic fail(input string s);
        errs = errs + 1;
        if (errs <= 10) $display("LANES=%0d TERMS=%0d clock %0d epoch %0d: %s", LANES, TERMS, cyc, epochs, s);
    endtask

    // --- outputs, looked at before each clock edge ---
    logic [LAT-1:0]      due = '0;                           // beats on their way
    logic [33*LANES-1:0] exp [0:63];                         // their results: {limited, y} of every lane, a ring
    int                  ew = 0, er = 0, hold = 0;
    logic [33*LANES-1:0] want, got;
    always @(posedge clk) begin
        if (cyc == 0) ;                                      // the first reset ends with this edge
        else if (out_valid !== due[LAT-1]) fail($sformatf("out_valid is %b", out_valid));
        if (cyc != 0 && cfg_ready !== (hold == 0)) fail($sformatf("cfg_ready is %b, %0d clocks to wait", cfg_ready, hold));
        checks = checks + 1;
        if (due[LAT-1]) begin
            want = exp[er % 64]; er = er + 1; beats = beats + 1;
            for (int l = 0; l < LANES; l++) got[33*l +: 33] = {out_sat[l], out_iq[32*l +: 32]};
            checks = checks + LANES;
            for (int l = 0; l < LANES; l++) if (want[33*l+32]) nsat = nsat + 1;
            if (got !== want) fail($sformatf("beat %h, expected %h", got, want));
        end
        if (rst) begin due = '0; er = ew; hold = 0; end
        else begin
            due = {due[LAT-2:0], in_valid};
            if (hold > 0) hold = hold - 1;
            else if (cfg_valid && cfg_addr[12] && cfg_addr[5:4] == 2'd2) hold = 26;
        end
        cyc = cyc + 1;
    end

    // --- one epoch: samples and configuration words side by side, tied together at the commits ---
    int p, ns, nc, gap, cgap, stop, ps, si, ci, c, bar, k;
    logic [71:0] w;
    logic beat, word;
    task automatic epoch;
        w = mem[p];
        ns = int'(w[59:44]); nc = int'(w[43:28]); gap = int'(w[27:20]); cgap = int'(w[19:12]); stop = int'(w[11:0]);
        ps = p + 1 + nc; si = 0; ci = 0; c = 0; k = 0;
        while (stop != 0 ? c < stop : (si < ns || ci < nc)) begin
            // sample number of the next commit: no beat passes it
            bar = ns;
            if (k < ci) k = ci;
            while (k < nc && !mem[p+1+k][57]) k = k + 1;
            if (k < nc) bar = int'(mem[p+1+k][55:36]);
            w = mem[p+1+ci];
            beat = si < bar && int'($urandom_range(99)) >= gap;
            word = ci < nc && (cfg_valid || int'($urandom_range(99)) >= cgap);
            // a commit in the clock of a beat: that beat waits until the commit is the next word and the port is open
            if (k < nc && mem[p+1+k][56] && si + LANES == bar && !(word && ci == k && cfg_ready)) begin
                if (beat && !cfg_ready) nwait = nwait + 1;
                beat = 0;
            end
            if (word && w[57]) word = w[56] ? beat && si + LANES == bar : si == bar;
            in_valid = beat;
            for (int l = 0; l < LANES; l++) begin
                in_iq[32*l +: 32] = beat ? mem[ps+si+l][31:0] : $urandom;
                if (beat) exp[ew % 64][33*l +: 33] = mem[ps+si+l][64:32];
            end
            if (beat) begin ew = ew + 1; si = si + LANES; end
            cfg_valid = word;
            cfg_addr = word ? (w[57] ? 13'h1020 : w[48:36]) : 13'($urandom);
            cfg_data = word ? w[35:0] : {4'($urandom), $urandom};
            if (word && w[57] && beat) nsame = nsame + 1;
            // the port keeps a refused word
            if (word && cfg_ready) ci = ci + 1;
            @(posedge clk); #1;
            c = c + 1;
            if (word && !w[57] && ci < nc && mem[p+1+ci] === w) cfg_valid = 1; else cfg_valid = 0;
        end
        in_valid = 0; cfg_valid = 0;
        p = ps + ns;
        if (stop != 0) begin
            w = mem[p]; p = p + 1;
            if (w[71:68] != 4'd4) damaged;
            rst = 1; in_valid = w[64]; in_iq = {LANES{w[31:0]}};
            cfg_valid = w[64]; cfg_addr = w[63:51]; cfg_data = {17'd0, w[50:32]};
            @(posedge clk); #1;
            rst = 0; in_valid = 0; cfg_valid = 0; nrst = nrst + 1;
        end else repeat (LAT + 3) begin @(posedge clk); #1; end
        epochs = epochs + 1;
    endtask
    task automatic damaged;
        $display("FAIL %s damaged at line %0d", FILE, p);
        $finish;
    endtask

    int q, n;
    initial begin
        done = 0; errs = 0; checks = 0;
        wait (go);
        for (int i = 0; i < MAXW; i++) mem[i] = '0;
        $readmemh(FILE, mem);
        // the whole file first: kinds of the lines in place, and as many as the last one says
        p = 0;
        while (mem[p][71:68] == 4'd1) begin
            n = int'(mem[p][43:28]); q = int'(mem[p][59:44]); w = mem[p];
            for (int i = 1; i <= n + q; i++) if (mem[p+i][71:68] !== (i <= n ? 4'd2 : 4'd3)) damaged;
            p = p + n + q + 1;
            if (w[11:0] != 0) begin if (mem[p][71:68] !== 4'd4) damaged; p = p + 1; end
        end
        if (mem[p] !== {4'hF, 68'(p)} || p < 1000) damaged;
        @(posedge clk); #1 rst = 0;
        p = 0;
        while (mem[p][71:68] == 4'd1) epoch;
        repeat (3) @(posedge clk);
        if (er != ew) fail("beats missing");
        if (nsat < 50 || nsame < 10 || nwait < 1) fail("coverage");
        $display("LANES=%0d TERMS=%0d: %0d epochs, %0d resets, %0d beats, %0d limited samples, %0d commits in the clock of a beat, %0d checks, %0d errors, clock %0d",
                 LANES, TERMS, epochs, nrst, beats, nsat, nsame, checks, errs, cyc);
        done = 1;
    end
endmodule

module tb_dpd_gmp;
    localparam int K = 5;
    logic [K:0] go = 1;
    logic [K-1:0] done;
    int errs [K], checks [K];
    int e, c;
    tb_core #(.LANES(1), .TERMS(3),  .FILE("vec_3.hex"))  a (.go(go[0]), .done(done[0]), .errs(errs[0]), .checks(checks[0]));
    tb_core #(.LANES(2), .TERMS(5),  .FILE("vec_5.hex"))  b (.go(go[1]), .done(done[1]), .errs(errs[1]), .checks(checks[1]));
    tb_core #(.LANES(4), .TERMS(10), .FILE("vec_10.hex")) d (.go(go[2]), .done(done[2]), .errs(errs[2]), .checks(checks[2]));
    tb_core #(.LANES(3), .TERMS(1),  .FILE("vec_1.hex"))  f (.go(go[3]), .done(done[3]), .errs(errs[3]), .checks(checks[3]));
    tb_core #(.LANES(8), .TERMS(16), .FILE("vec_16.hex")) g (.go(go[4]), .done(done[4]), .errs(errs[4]), .checks(checks[4]));
    always @(done) for (int i = 0; i < K; i++) if (done[i]) go[i+1] = 1;
    initial begin
        #20ms;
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
