// Self-checking bench. The files of gen_vectors.py hold sectors for the encoder and the decoder and the words that have to come out; both
// directions run at the same time. Every output word with its flags is compared, in every clock the handshake rules. Per size:
//   full speed (with the clocks between sectors checked), idle clocks and stalls at random, output blocked until the input stops,
//   one-clock resets at every clock of a run, each followed at once by checked sectors, and inside a long encoder sector before the longest legal one.
`timescale 1ns/1ps
module tb_core #(
    parameter int T    = 8,
    parameter     FILE = "vec_a.hex",
    parameter int SAME = 9,                 // sectors of equal length at the start of the file, four more follow
    parameter int LEN  = 16,                // that length in words
    parameter int R1   = 0,                 // resets at the clocks 0 .. R1-1 of a run with the output open
    parameter int R2   = 0,                 // and with the output blocked
    parameter int RS   = 1,                 // step between two of them
    parameter int RN   = 6,                 // sectors checked after each
    parameter int SD   = 1024,              // at most so many decoder sectors in the runs with stalls
    parameter int SE   = 1024,              // and encoder sectors
    parameter int KM   = 5                  // factor between the clocks of the resets inside the long encoder sector
) (
    input  logic go,
    output logic done,
    output int   errs,
    output int   checks
);
    localparam int MAXW = 1 << 17, MAXS = 1024;
    localparam int PW   = (14 * T + 31) / 32;
    localparam int FULL = PW < 7 ? 4*T + 11 - PW : 4*T + 4;             // shortest sectors at full speed

    logic clk = 0, rst = 1;
    always #5 clk = ~clk;

    logic        enc_in_valid = 0, enc_in_ready, enc_in_last = 0, enc_out_valid, enc_out_ready = 0, enc_out_last, enc_out_err;
    logic        dec_in_valid = 0, dec_in_ready, dec_in_last = 0, dec_out_valid, dec_out_ready = 0, dec_out_last;
    logic [31:0] enc_in_data = 0, enc_out_data, dec_in_data = 0, dec_out_data;
    logic [1:0]  dec_out_status;
    logic [6:0]  dec_out_nerr;
    bch_flash #(.T(T)) dut (.*);

    logic [43:0] mem  [0:MAXW-1];
    logic [32:0] di   [0:MAXW-1];           // {last, data}
    logic [41:0] dx   [0:MAXW-1];           // {nerr, status, last, data}
    logic [32:0] ei   [0:MAXW-1];
    logic [33:0] ex   [0:MAXW-1];           // {err, last, data}
    int di_s [0:MAXS], dx_s [0:MAXS], ei_s [0:MAXS], ex_s [0:MAXS];     // first word of every sector
    int nd, ne;                             // sectors

    int cyc = 0;
    task automatic fail(input string s);
        errs = errs + 1;
        if (errs <= 12) $display("T=%0d clock %0d: %s", T, cyc, s);
    endtask

    // stream positions and ends
    int a, a1, b, b1, c, c1, d, d1;         // decoder in, decoder out, encoder in, encoder out
    int pgap, pstall;                       // percent
    int ready_low, dec_first, enc_first;    // clocks with a refused decoder word; clock of the last first word out
    int dn, en;                             // sectors out so far in this run
    logic rate;                             // check the clocks between sectors
    logic dheld = 0, eheld = 0, dstart = 1, estart = 1;
    logic [41:0] dhv, dov;
    logic [33:0] ehv, eov;
    logic fa, fb, fc, fd;

    function automatic logic chance(input int percent);
        chance = $urandom_range(99) < percent;
    endfunction

    task automatic drive;
        if (!dec_in_valid) begin
            dec_in_valid = a < a1 && !chance(pgap);
            {dec_in_last, dec_in_data} = dec_in_valid ? di[a] : {1'($urandom), $urandom};
        end
        if (!enc_in_valid) begin
            enc_in_valid = c < c1 && !chance(pgap);
            {enc_in_last, enc_in_data} = enc_in_valid ? ei[c] : {1'($urandom), $urandom};
        end
        dec_out_ready = !chance(pstall);
        enc_out_ready = !chance(pstall);
    endtask

    // one clock: outputs are looked at in its second half, inputs change just after its end
    task automatic clock;
        @(negedge clk);
        dov = {dec_out_nerr, dec_out_status, dec_out_last, dec_out_data};
        eov = {enc_out_err, enc_out_last, enc_out_data};
        if ((^{dec_in_ready, dec_out_valid}) === 1'bx || (^{enc_in_ready, enc_out_valid}) === 1'bx) fail("unknown handshake");
        if (dheld) begin
            checks = checks + 1;
            if (!dec_out_valid || dov !== dhv) fail("decoder output changed while stalled");
        end
        if (eheld) begin
            checks = checks + 1;
            if (!enc_out_valid || eov !== ehv) fail("encoder output changed while stalled");
        end
        dheld = dec_out_valid && !dec_out_ready;  dhv = dov;
        eheld = enc_out_valid && !enc_out_ready;  ehv = eov;
        fa = dec_in_valid && dec_in_ready;   fb = dec_out_valid && dec_out_ready;
        fc = enc_in_valid && enc_in_ready;   fd = enc_out_valid && enc_out_ready;
        if (dec_in_valid && !dec_in_ready) ready_low = ready_low + 1;
        if (fb) begin
            checks = checks + 1;
            if (b >= b1) fail("decoder word too many");
            else if (dov !== dx[b]) fail($sformatf("decoder word %0d: nerr %0d status %0d last %0d data %h, expected %0d %0d %0d %h", b,
                                                    dov[41:35], dov[34:33], dov[32], dov[31:0], dx[b][41:35], dx[b][34:33], dx[b][32], dx[b][31:0]));
            if (dstart) begin
                if (rate && dn > 0 && dn < SAME) begin
                    checks = checks + 1;
                    if (cyc - dec_first != (LEN > 4*T + 4 ? LEN : 4*T + 4)) fail($sformatf("%0d clocks from sector to sector", cyc - dec_first));
                end
                if (rate && dn == 0) begin
                    checks = checks + 1;
                    if (cyc != 2*LEN + 4*T + 13) fail($sformatf("first decoded word in clock %0d", cyc));
                end
                dec_first = cyc;
                dn = dn + 1;
            end
            dstart = dec_out_last;
            b = b + 1;
        end
        if (fd) begin
            checks = checks + 1;
            if (d >= d1) fail("encoder word too many");
            else if (eov !== ex[d]) fail($sformatf("encoder word %0d: err %0d last %0d data %h, expected %0d %0d %h", d, eov[33], eov[32], eov[31:0],
                                                    ex[d][33], ex[d][32], ex[d][31:0]));
            if (estart) begin
                if (rate && en > 0) begin
                    checks = checks + 1;
                    if (cyc - enc_first != ex_s[en] - ex_s[en-1]) fail("encoder lost clocks between sectors");
                end
                enc_first = cyc;
                en = en + 1;
            end
            estart = enc_out_last;
            d = d + 1;
        end
        @(posedge clk); #1;
        cyc = cyc + 1;
        if (fa) begin a = a + 1; dec_in_valid = 0; end
        if (fc) begin c = c + 1; enc_in_valid = 0; end
        drive;
    endtask

    // sectors d0 .. d2-1 through the decoder and e0 .. e2-1 through the encoder from now on
    task automatic load(input int d0, input int d2, input int e0, input int e2);
        a = di_s[d0]; a1 = di_s[d2]; b = dx_s[d0]; b1 = dx_s[d2];
        c = ei_s[e0]; c1 = ei_s[e2]; d = ex_s[e0]; d1 = ex_s[e2];
        cyc = 0; dn = 0; en = 0; ready_low = 0;
        drive;
    endtask

    task automatic drain;
        int quiet, bb, dd;
        quiet = 0;
        while ((b < b1 || d < d1) && quiet < 20000 && errs < 13) begin
            bb = b; dd = d;
            clock;
            quiet = (b == bb && d == dd) ? quiet + 1 : 0;
        end
        checks = checks + 2;
        if (b != b1 || a != a1) fail("decoder words missing");
        if (d != d1 || c != c1) fail("encoder words missing");
    endtask

    // one clock with words offered on both inputs and the outputs open: nothing of it may count
    task automatic reset;
        rst = 1;
        dec_in_valid = 1; dec_in_last = 1'($urandom); dec_in_data = $urandom;
        enc_in_valid = 1; enc_in_last = 1'($urandom); enc_in_data = $urandom;
        dec_out_ready = 1'($urandom); enc_out_ready = 1'($urandom);
        @(posedge clk); #1;
        rst = 0; dec_in_valid = 0; enc_in_valid = 0;
        dheld = 0; eheld = 0; dstart = 1; estart = 1;
    endtask

    function automatic int least(input int x, input int y);
        least = x < y ? x : y;
    endfunction

    int n, k, resets;
    initial begin
        done = 0; errs = 0; checks = 0; resets = 0; rate = 0;
        a = 0; a1 = 0; b = 0; b1 = 0; c = 0; c1 = 0; d = 0; d1 = 0; nd = 0; ne = 0; pgap = 0; pstall = 0;
        wait (go);
        for (int i = 0; i < MAXW; i++) mem[i] = '0;
        $readmemh(FILE, mem);
        n = 0;
        di_s[0] = 0; dx_s[0] = 0; ei_s[0] = 0; ex_s[0] = 0;
        begin : split
            logic [8:0] head;
            while (mem[n][43:40] >= 4'd1 && mem[n][43:40] <= 4'd5) begin
                case (mem[n][43:40])
                    4'd1: begin di[a1] = mem[n][32:0]; a1 = a1 + 1; end
                    4'd2: begin
                        dx[b1] = {head, mem[n][32:0]}; b1 = b1 + 1;
                        if (mem[n][32]) begin nd = nd + 1; di_s[nd] = a1; dx_s[nd] = b1; end
                    end
                    4'd3: head = mem[n][8:0];
                    4'd4: begin ei[c1] = mem[n][32:0]; c1 = c1 + 1; end
                    default: begin
                        ex[d1] = mem[n][33:0]; d1 = d1 + 1;
                        if (mem[n][32]) begin ne = ne + 1; ei_s[ne] = c1; ex_s[ne] = d1; end
                    end
                endcase
                n = n + 1;
            end
        end
        if (mem[n] !== {4'hF, 40'(n)} || nd < 20 || ne < 10) begin
            $display("FAIL %s damaged at word %0d", FILE, n);
            $finish;
        end
        @(posedge clk); #1;
        reset;

        rate = 1;
        load(0, nd, 0, ne);
        while (dn < SAME && cyc < 100000 && errs < 13) clock;
        checks = checks + 1;
        if (LEN >= FULL && ready_low != 0) fail("input stopped at full speed");
        drain;
        rate = 0;

        pgap = 30; pstall = 40;
        load(0, least(nd, SD), 0, least(ne, SE));
        drain;
        pgap = 0; pstall = 75;
        load(0, least(T > 32 ? 12 : nd / 3, SD), 0, least(ne, SE));
        drain;

        pgap = 0; pstall = 100;                                 // blocked: four sectors inside, then no input
        load(0, least(8, SD), 0, 3);
        for (k = 0; k < 6*LEN + 20*T + 100; k = k + 1) clock;
        checks = checks + 4;
        if (dec_in_ready || enc_in_ready) fail("input open behind a blocked output");
        if (!dec_out_valid || !enc_out_valid) fail("valid waits for ready");
        if (a != di_s[4]) fail($sformatf("%0d words taken while blocked", a));
        if (b != 0 || d != 0) fail("words out while blocked");
        pstall = 0;
        drain;

        for (int m = 0; m < 2; m++)
            for (int off = 0; off < (m == 0 ? R1 : R2); off += RS) begin
                pgap = 0; pstall = m == 0 ? 0 : 100;
                load(1, nd, 1, ne);
                for (k = 0; k < off; k = k + 1) clock;
                reset;
                resets = resets + 1;
                pstall = 0;
                load(SAME - 2 - off % 2, SAME - 2 - off % 2 + RN, 0, 3);
                drain;
            end
        for (k = 1; k < 700; k = k * KM) begin                   // reset inside a long encoder sector, then the longest legal one (sector 4)
            load(0, 0, 5, 6);
            repeat (k) clock;
            reset;
            resets = resets + 1;
            load(0, 3, 4, 5);
            drain;
        end
        repeat (8*T + 100) clock;
        $display("T=%0d: %0d + %0d sectors in the file, %0d resets, %0d checks, %0d errors", T, nd, ne, resets, checks, errs);
        done = 1;
    end
endmodule

// FULL_SUITE = 0: the synthesized size T = 40 on a short set of sectors, then T = 4 with a reset sweep. FULL_SUITE = 1: five sizes, all sectors.
module tb_bch_flash #(parameter bit FULL_SUITE = 0);
    localparam int K = FULL_SUITE ? 5 : 2;
    logic [K:0] go = 1;
    logic [K-1:0] done;
    int errs [K], checks [K];
    int e, c;
    if (FULL_SUITE) begin : extended
        tb_core #(.T(8),  .FILE("vec_a.hex"), .SAME(9),  .LEN(16),  .R1(170), .R2(190), .RN(5)) i8 (.go(go[0]), .done(done[0]), .errs(errs[0]), .checks(checks[0]));
        tb_core #(.T(16), .FILE("vec_b.hex"), .SAME(17), .LEN(68)) i16 (.go(go[1]), .done(done[1]), .errs(errs[1]), .checks(checks[1]));
        tb_core #(.T(40), .FILE("vec_c.hex"), .SAME(41), .LEN(278), .R1(1800), .RS(311), .RN(5)) i40 (.go(go[2]), .done(done[2]), .errs(errs[2]), .checks(checks[2]));
        tb_core #(.T(64), .FILE("vec_d.hex"), .SAME(65), .LEN(68)) i64 (.go(go[3]), .done(done[3]), .errs(errs[3]), .checks(checks[3]));
        tb_core #(.T(4),  .FILE("vec_e.hex"), .SAME(20), .LEN(25),  .R1(120), .R2(130), .RN(4)) i4 (.go(go[4]), .done(done[4]), .errs(errs[4]), .checks(checks[4]));
    end else begin : quick
        tb_core #(.T(40), .FILE("vec_quick.hex"), .SAME(4), .LEN(164), .R1(600), .RS(499), .RN(2), .SD(5), .SE(4), .KM(125))
            i40 (.go(go[0]), .done(done[0]), .errs(errs[0]), .checks(checks[0]));
        tb_core #(.T(4),  .FILE("vec_quick4.hex"), .SAME(4), .LEN(25), .R1(120), .R2(130), .RS(5), .RN(3)) i4 (.go(go[1]), .done(done[1]), .errs(errs[1]), .checks(checks[1]));
    end
    always @(done) for (int i = 0; i < K; i++) if (done[i]) go[i+1] = 1;
    initial begin
        #200ms;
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
