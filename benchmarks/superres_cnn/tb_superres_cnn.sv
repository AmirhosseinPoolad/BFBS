// Bench for superres_cnn: plays the frames of gen_frames.py and compares every output word with the whole-image model.
// Standard run. Small network (D 3, S 2, M 2): every frame at full speed, one of them 8 x 2047; eight again with gaps and a blocked output;
//   a frame whose last rows meet a full output memory; one-clock resets at every 13th clock of a frame and at each of the last seven clocks
//   before the next one. Default network: frames with random coefficients, an interpolation and the widest sums of each layer, two frames
//   of one set in a row for the time between them; one with the output blocked until its memory is full; a reset. There the coefficients
//   are put into the registers directly, one in 15 of them wrong; the port corrects these. (This writes variables of always_ff blocks from
//   outside: Icarus allows it, other simulators may refuse. The extended run does not do it.) Last, a network of D 2, S 2, M 1 with
//   row memories of the default width: one frame of 1920 x 8.
// Define SUPERRES_CNN_FULL for the extended run: every frame, in the small network twice (the highest once), resets at every clock, all
//   coefficients through the port, and in the default network a frame as wide as the row memories.
`timescale 1ns/1ps
module sr_env #(
    parameter int D = 3, S = 2, M = 2, MAXW = 40, SMALL = 1, ALL = 1, WIDE = 0,     // WIDE: only the frames of the file, once
    parameter     COEFS = "coefs_s.hex", FRAMES = "frames_s.hex"
) (
    input  logic clk,
    input  logic go,
    output logic finished,
    output int   errors, checks
);
    localparam int XW = $clog2(MAXW + 1), MAXC = 32768, MAXF = 40000;
    localparam int WORDS = 25*D + 2*D + 1 + D*S + 2*S + 1 + M*(9*S*S + 2*S + 1) + S*D + 2*D + 1 + 81*D + 2;
    localparam int LAT = WIDE ? 16 + 8 + 15 + 8 + 14 : SMALL ? 16 + 9 + 2*15 + 8 + 15 : 71;       // from the header's list of stages
    logic          rst = 1, wr_valid = 0, wr_ready, in_valid = 0, in_ready, out_valid, out_ready = 0, out_eol, out_eof;
    logic [12:0]   wr_addr = 0;
    logic [31:0]   wr_data = 0, out_data;
    logic [XW-1:0] in_width = 0;
    logic [10:0]   in_height = 0;
    logic [7:0]    in_pixel = 0;
    superres_cnn #(.D(D), .S(S), .M(M), .MAXW(MAXW)) dut (.*);

    logic [31:0] coef [0:MAXC-1];
    logic [55:0] vec [0:MAXF-1];
    int now = 0;
    initial begin errors = 0; checks = 0; finished = 0; end
    task automatic fail(input string what);
        errors++;
        if (errors <= 10) $display("FAIL (D=%0d) %s, clock %0d", D, what, now);
        if (errors == 1 && $test$plusargs("stop")) $finish;
    endtask

    // ------------------------------------------------------------ output
    logic [33:0] due [0:32767];
    int          head = 0, tail = 0, slow = 0, blocked = 0, full = 0, hold_until = 0;
    bit          held = 0;
    logic [33:0] shown;
    always @(posedge clk) begin
        now <= now + 1;
        out_ready <= (now >= hold_until) && ($urandom_range(99) >= slow);
        if (rst) begin
            head <= tail;
            held <= 0;
        end else begin
            if (held && (out_valid !== 1'b1 || {out_eof, out_eol, out_data} !== shown)) fail("output changed while blocked");
            held  <= out_valid && !out_ready;
            shown <= {out_eof, out_eol, out_data};
            if (out_valid && !out_ready) blocked++;
            if (out_valid !== 1'b0 && head == tail) fail("output without a pixel");
            else if (out_valid && out_ready) begin
                checks++;
                if ({out_eof, out_eol, out_data} !== due[head % 32768])
                    fail($sformatf("word %0d: %h, expected %h", head, {out_eof, out_eol, out_data}, due[head % 32768]));
                head <= head + 1;
            end
        end
    end

    // ------------------------------------------------------------ input
    task automatic quiet();
        in_valid  <= 0;
        in_pixel  <= 8'($urandom);
        in_width  <= XW'($urandom);
        in_height <= 11'($urandom);
        wr_valid  <= 0;
        wr_addr   <= 13'($urandom);
        wr_data   <= $urandom;
    endtask
    // the first n words, or each step-th from one on; other addresses in between must not matter
    // old: the set in the registers, words that are the same in it are left out; -1: none are
    task automatic load(input int set, input int n, input int from, input int step, input int old);
        for (int i = from; i < n; i += step) if (old < 0 || coef[old * WORDS + i] !== coef[set * WORDS + i]) begin
            wr_valid <= 1;
            wr_addr  <= 13'(i);
            wr_data  <= coef[set * WORDS + i];
            @(posedge clk);
            while (wr_ready !== 1'b1) @(posedge clk);
            if (i % 97 == 0) begin
                wr_addr <= 13'($urandom_range(8191, WORDS));
                wr_data <= $urandom;
                @(posedge clk);
            end
        end
        wr_valid <= 0;
    endtask
    int  t_last = 0, lag = 0, w, h;
    int  stall_at = -1;                                         // the output is blocked for 1500 clocks from this pixel on
    bit  timed = 0, relax = 0;                                  // relax: the input may stop, as the output is blocked
    // one frame starting at vec[at]; gaps: percent of clocks without a pixel; stop: leave after this many pixels
    task automatic frame(input int at, input int gaps, input int last_coef);
        w = int'(vec[at][31:16]);
        h = int'(vec[at][15:0]);
        for (int i = 0; i < w * h; i++) begin
            while (gaps > 0 && $urandom_range(99) < gaps) begin
                quiet();
                @(posedge clk);
            end
            in_valid <= 1;
            in_pixel <= vec[at + 1 + i][39:32];
            if (i == stall_at) hold_until <= now + 1500;
            if (i == 0) begin
                in_width  <= XW'(w);
                in_height <= 11'(h);
                if (last_coef >= 0) begin                       // the last coefficient together with the first pixel
                    wr_valid <= 1;
                    wr_addr  <= 13'(WORDS - 1);
                    wr_data  <= coef[last_coef * WORDS + WORDS - 1];
                end
            end else begin                                      // width, height and writes do not matter now
                in_width  <= XW'($urandom);
                in_height <= 11'($urandom);
                wr_valid  <= 1'($urandom);
                wr_addr   <= 13'($urandom_range(WORDS - 1));
                wr_data   <= $urandom;
            end
            @(posedge clk);
            lag = 1;
            while (in_ready !== 1'b1) begin
                if ((i > 0 || slow == 0) && wr_ready !== 1'b0) fail("wr_ready in a frame");
                lag++;
                if (lag > 60000) begin
                    $display("FAIL (D=%0d) input stuck at clock %0d", D, now);
                    $finish;
                end
                @(posedge clk);
            end
            if (timed && gaps == 0 && slow == 0 && !relax) begin
                if (i > 0 && now - t_last != 1) fail("a pixel not taken at once");
                if (i == 0 && last_coef < 0 && now - t_last != spacing) fail($sformatf("%0d clocks between frames, not %0d", now - t_last, spacing));
            end
            timed   = 1;
            t_last  = now;
            due[tail % 32768] = {i == w * h - 1, i % w == w - 1, vec[at + 1 + i][31:0]};
            tail    = tail + 1;
        end
        spacing = (M + 4) * (w + 1) + LAT + 3;
        quiet();
    endtask
    int spacing = 0;
    task automatic drain();
        lag = 0;
        while (head != tail) begin
            @(posedge clk) #1;
            lag++;
            if (lag > 60000) begin
                $display("FAIL (D=%0d) output missing at clock %0d", D, now);
                $finish;
            end
        end
    endtask

    // direct access to the coefficients of the default network
    localparam bit QUICK = (SMALL == 0) && (ALL == 0);
    event preload;
    int   set_p = 0, from_p = 0;
    function automatic logic [31:0] cw(input int i);            // word i as it is put in: each 15th and the last one wrong
        cw = coef[set_p * WORDS + i] ^ ((i % 15 == from_p || i == WORDS - 1) ? 32'h5a5a_5a5a : 32'd0);
    endfunction
    if (QUICK) begin : g_preload                                // only for M = 1
        localparam int A2 = 25*D + 2*D + 1, A3 = A2 + D*S + 2*S + 1, A4 = A3 + 9*S*S + 2*S + 1, A5 = A4 + S*D + 2*D + 1;
        always @(preload) begin
            dut.shift1       = 5'(cw(A2 - 1));
            dut.shift2       = 5'(cw(A3 - 1));
            dut.g_3[0].shift = 5'(cw(A4 - 1));
            dut.shift4       = 5'(cw(A5 - 1));
            dut.bias5        = cw(A5 + 81*D);
            dut.shift5       = 5'(cw(A5 + 81*D + 1));
        end
        for (genvar o = 0; o < D; o++) begin : g_d
            logic [24:0][15:0]  v1;                             // whole vectors, so that every reader sees the change
            logic [S-1:0][15:0] v4;
            logic [80:0][15:0]  v5;
            always @(preload) begin
                for (int i = 0; i < 25; i++) v1[i] = 16'(cw(25*o + i));
                dut.g_1[o].w     = v1;
                dut.g_1[o].bias  = cw(25*D + o);
                dut.g_1[o].slope = 16'(cw(25*D + D + o));
                for (int i = 0; i < S; i++) v4[i] = 16'(cw(A4 + S*o + i));
                dut.g_4[o].w     = v4;
                dut.g_4[o].bias  = cw(A4 + S*D + o);
                dut.g_4[o].slope = 16'(cw(A4 + S*D + D + o));
                for (int k = 0; k < 81; k++) v5[k] = 16'(cw(A5 + 81*o + k));
                dut.w5[o]        = v5;
            end
        end
        for (genvar o = 0; o < S; o++) begin : g_s
            logic [D-1:0][15:0]   v2;
            logic [9*S-1:0][15:0] v3;
            always @(preload) begin
                for (int i = 0; i < D; i++) v2[i] = 16'(cw(A2 + D*o + i));
                dut.g_2[o].w     = v2;
                dut.g_2[o].bias  = cw(A2 + D*S + o);
                dut.g_2[o].slope = 16'(cw(A2 + D*S + S + o));
                for (int i = 0; i < 9*S; i++) v3[i] = 16'(cw(A3 + 9*S*o + i));
                dut.g_3[0].g_o[o].w     = v3;
                dut.g_3[0].g_o[o].bias  = cw(A3 + 9*S*S + o);
                dut.g_3[0].g_o[o].slope = 16'(cw(A3 + 9*S*S + S + o));
            end
        end
    end
    // frame n of the file is left out in the standard run
    function automatic bit left_out(input int n, input int pass);
        if (ALL != 0 || WIDE != 0) left_out = 0;
        else if (SMALL != 0) left_out = pass == 1 && n >= 7 && n < 28;
        else                 left_out = !(n == 1 || n == 2 || n == 3 || (n >= 8 && n <= 13) || n == 20);
    endfunction

    // clocks to wait for words that must not come: all that is under way comes out within LAT
    localparam int WAIT1 = ALL ? LAT + 100 : LAT + 20, WAIT2 = ALL ? LAT + 300 : LAT + 20, WAIT3 = ALL ? 300 : 20;
    int early = 0, first_out;                                  // words that leave before a reset
    int words = 0, set, now_set, at, n_frames, n_file, resets = 0, total, last_at, long_at, played = 0;
    initial begin
        $readmemh(COEFS, coef);
        $readmemh(FRAMES, vec);
        wait (go);
        while (words < MAXF - 1 && vec[words][55:48] !== 8'hff && ^vec[words] !== 1'bx) words++;
        if (vec[words] !== {8'hff, 48'(words)} || words == 0) begin
            $display("FAIL: %s incomplete", FRAMES);
            $finish;
        end
        quiet();
        @(posedge clk);
        rst <= 0;
        for (int pass = 0; pass < ((SMALL != 0 && WIDE == 0) ? 2 : 1); pass++) begin
            now_set  = -1;
            at       = 0;
            n_frames = 0;
            n_file   = 0;
            while (at < words) begin
                if (vec[at][31:16] * vec[at][15:0] == (SMALL ? 800 : 768)) long_at = at;
                if (left_out(n_file, pass)) begin
                    at     = at + 1 + int'(vec[at][31:16]) * int'(vec[at][15:0]);
                    n_file = n_file + 1;
                end else begin
                n_file = n_file + 1;
                if (pass == 1 && vec[at][15:0] > 1000) at = at + 1 + int'(vec[at][31:16]) * int'(vec[at][15:0]);
                set  = int'(vec[at][47:40]);
                slow = (pass == 0) ? 0 : (n_frames % 3 == 0) ? 60 : 20;
                if (set != now_set) begin
                    if (^coef[(set + 1) * WORDS - 1] === 1'bx) begin
                        $display("FAIL: %s incomplete", COEFS);
                        $finish;
                    end
                    if (QUICK) begin
                        while (wr_ready !== 1'b1) @(posedge clk);  // the last frame has left the arithmetic
                        set_p  = set;
                        from_p = n_frames % 15;
                        -> preload;
                        #1 load(set, WORDS - 1, from_p, 15, -1);       // 15: every value of the low address bits
                    end else load(set, WORDS - 1, 0, 1, (ALL == 0 && set > 2) ? now_set : -1);
                    frame(at, 0, set);
                end else begin
                    if (pass == 1) hold_until <= now + 500 + LAT * 4;   // long enough to fill the output memory
                    frame(at, (pass == 0 || vec[at][31:16] == 16'(MAXW)) ? 0 : 30, -1);  // rows of full width: the memory fills up
                end
                now_set = set;
                played += w * h;
                last_at = at;
                at      = at + 1 + int'(vec[at][31:16]) * int'(vec[at][15:0]);
                n_frames++;
                end
            end
            drain();
            timed = 0;
            if (pass == 0 && used_max > 2) fail("results not taken from the output memory at once");
            repeat (WAIT1) @(posedge clk);
            $display("D=%0d pass %0d: %0d frames, clock %0d", D, pass + 1, n_frames, now);
            $fflush;
        end
        if (!QUICK && WIDE == 0) begin
        // set 0 is loaded: the output blocked from 100 pixels before the end of a frame, so the last rows have to wait for room
        slow     = 0;
        relax    = 1;
        stall_at = int'(vec[long_at][31:16]) * int'(vec[long_at][15:0]) - 100;
        waits_0  = waits;
        frame(long_at, 0, -1);
        drain();
        played  += w * h;
        stall_at = -1;
        relax    = 0;
        timed    = 0;
        if (waits - waits_0 < 1000) fail("the last rows hardly waited for room");
        repeat (WAIT2) @(posedge clk);
        $display("D=%0d: last rows held back for %0d clocks, clock %0d", D, waits - waits_0, now);
        end
        if (WIDE != 0) repeat (LAT) @(posedge clk);
        else if (SMALL) begin                                   // the last frame again and again, set 0 stays loaded
            w     = int'(vec[last_at][31:16]);
            h     = int'(vec[last_at][15:0]);
            total = w * h + (M + 4) * (w + 1) + LAT + 6;
            first_out = (M + 4) * (w + 1) + LAT + 2;            // clocks from the first pixel to the first result
            for (int k = 0; k < total; k += (ALL != 0 || k >= total - 7) ? 1 : 13) begin               // k: clocks from the first pixel to the reset
                hold_until <= (k % 4 == 3) ? now + 10000 : 0;           // sometimes with results waiting
                if (k % 4 != 3 && k >= first_out) early += (k - first_out + 1 < w * h) ? k - first_out + 1 : w * h;
                fork : series
                    begin
                        frame(last_at, 0, -1);
                        forever @(posedge clk);
                    end
                    repeat (k + 1) @(posedge clk);
                join_any
                disable series;
                quiet();
                if (k % 2 == 1) begin                           // both offers are lost
                    in_valid  <= 1;
                    in_width  <= XW'(9);
                    in_height <= 11'd9;
                    wr_valid  <= 1;
                    wr_addr   <= 13'(k * 31 % WORDS);
                end
                rst <= 1;
                @(posedge clk);
                rst <= 0;
                hold_until <= 0;
                quiet();
                timed = 0;
                resets++;
                #1 frame(last_at, 0, -1);
                drain();
                timed = 0;
                while (in_ready !== 1'b1) @(posedge clk);
            end
            $display("D=%0d: %0d resets, clock %0d", D, resets, now);
        end else begin                                          // set 0 is loaded: 32 x 24 pixels (standard run 32 x 16) with the output blocked
            if (QUICK) begin
                long_at = 30000;
                $readmemh("frames_b.hex", vec, 30000, 30512);
            end
            relax      = 1;
            hold_until <= now + (M + 4) * 33 + LAT + (ALL ? 600 : 300);
            frame(long_at, 0, -1);
            drain();
            played += w * h;
            relax = 0;
            timed = 0;
            repeat (WAIT2) @(posedge clk);
            for (int k = (ALL != 0) ? 0 : 5; k < 6; k++) begin                   // resets among the pixels, the last rows and the results waiting
                hold_until <= now + 10000;
                fork : some
                    begin
                        frame(last_at, 0, -1);
                        forever @(posedge clk);
                    end
                    repeat (25 + 41 * k) @(posedge clk);
                join_any
                disable some;
                quiet();
                rst <= 1;
                @(posedge clk);
                rst <= 0;
                hold_until <= 0;
                timed = 0;
                resets++;
                #1 frame(last_at, 0, -1);
                drain();
                timed = 0;
                while (in_ready !== 1'b1) @(posedge clk);
            end
        end
        repeat (WAIT3) @(posedge clk);
        $display("D=%0d: %0d words of %0d frames, %0d words compared, %0d clocks with a blocked output, output memory up to %0d words", D, words,
                 n_frames, checks, blocked, used_max);
        full = used_max;
        if (checks != played + resets * w * h + early) fail("number of results");
        if (WIDE == 0 && full != DEPTH) fail("the output memory was not filled to the last word");
        finished = 1;
    end
    // the input stops when LAT + 1 or fewer words are free; what is under way then fills the memory
    int used_max = 0, waits = 0, waits_0 = 0;               // waits: clocks in which the last rows wait for room
    always @(posedge clk) if (!rst && dut.state == 2'd2 && !dut.room) waits <= waits + 1;
    localparam int DEPTH = 256;
    always @(posedge clk) if (int'(dut.used) > used_max) used_max <= int'(dut.used);
endmodule


module tb_superres_cnn;
`ifdef SUPERRES_CNN_FULL
    localparam int ALL = 1;
`else
    localparam int ALL = 0;
`endif
    logic clk_s = 0, clk_f = 0, clk_w = 0, done_s, done_f, done_w;
    int   e [0:2], c [0:2];
    always #5 if (done_s !== 1'b1) clk_s = ~clk_s; else if (done_f !== 1'b1) clk_f = ~clk_f; else clk_w = ~clk_w;     // one after the other, for speed
    sr_env #(.ALL(ALL)) u_small (.clk(clk_s), .go(1'b1), .finished(done_s), .errors(e[0]), .checks(c[0]));
    sr_env #(.D(12), .S(8), .M(1), .MAXW(1920), .SMALL(0), .ALL(ALL), .COEFS("coefs_f.hex"), .FRAMES("frames_f.hex")) u_full
        (.clk(clk_f), .go(done_s), .finished(done_f), .errors(e[1]), .checks(c[1]));
    if (ALL == 0) begin : g_wide
        sr_env #(.D(2), .S(2), .M(1), .MAXW(1920), .WIDE(1), .COEFS("coefs_w.hex"), .FRAMES("frames_w.hex")) u_wide
            (.clk(clk_w), .go(done_f), .finished(done_w), .errors(e[2]), .checks(c[2]));
    end else begin : g_none                                     // the default network gets a frame of this width
        assign done_w = done_f;
        assign e[2]   = 0;
        assign c[2]   = 15360;
    end
    initial begin
        wait (done_s === 1'b1 && done_f === 1'b1 && done_w === 1'b1);
        if (e[0] + e[1] + e[2] == 0 && c[2] == 15360 && c[0] > 20000 && c[1] > (ALL != 0 ? 19000 : 1300)) $display("PASS %0d checks", c[0] + c[1] + (ALL == 0 ? c[2] : 0));
        else $display("FAIL: %0d errors in %0d checks", e[0] + e[1] + e[2], c[0] + c[1]);
        $finish;
    end
endmodule
