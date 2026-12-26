// Bench for superres_cnn: plays the frames of gen_frames.py and compares every output word with the whole-image model. A small network (D 3,
// S 2, M 2) gets every frame twice, at full speed and with gaps and a blocked output (the one of the greatest height only at full
// speed), a frame whose last rows meet a full output memory, and one-clock resets at every clock of a frame; the default network gets every frame once at full speed, one of them as
// wide as the row memories, then a frame with the output blocked until the output memory is full, and a few resets.
`timescale 1ns/1ps
module sr_env #(
    parameter int D = 3, S = 2, M = 2, MAXW = 40, SMALL = 1,
    parameter     COEFS = "coefs_s.hex", FRAMES = "frames_s.hex"
) (
    input  logic clk,
    input  logic go,
    output logic finished,
    output int   errors, checks
);
    localparam int XW = $clog2(MAXW + 1), MAXC = 32768, MAXF = 40000;
    localparam int WORDS = 25*D + 2*D + 1 + D*S + 2*S + 1 + M*(9*S*S + 2*S + 1) + S*D + 2*D + 1 + 81*D + 2;
    localparam int LAT = SMALL ? 16 + 9 + 2*15 + 8 + 15 : 71;       // from the header's list of stages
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
    task automatic load(input int set, input int n);            // the first n words; other addresses in between must not matter
        for (int i = 0; i < n; i++) begin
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

    int early = 0, first_out;                                  // words that leave before a reset
    int words = 0, set, now_set, at, n_frames, resets = 0, total, last_at, long_at, played = 0;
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
        for (int pass = 0; pass < (SMALL ? 2 : 1); pass++) begin
            now_set  = -1;
            at       = 0;
            n_frames = 0;
            while (at < words) begin
                if (pass == 1 && vec[at][15:0] > 1000) at = at + 1 + int'(vec[at][31:16]) * int'(vec[at][15:0]);
                set  = int'(vec[at][47:40]);
                slow = (pass == 0) ? 0 : (n_frames % 3 == 0) ? 60 : 20;
                if (set != now_set) begin
                    if (^coef[(set + 1) * WORDS - 1] === 1'bx) begin
                        $display("FAIL: %s incomplete", COEFS);
                        $finish;
                    end
                    load(set, WORDS - 1);
                    frame(at, 0, set);
                end else begin
                    if (pass == 1) hold_until <= now + 500 + LAT * 4;   // long enough to fill the output memory
                    frame(at, (pass == 0 || vec[at][31:16] == 16'(MAXW)) ? 0 : 30, -1);  // rows of full width: the memory fills up
                end
                now_set = set;
                played += w * h;
                if (w * h == (SMALL ? 800 : 768)) long_at = at;
                last_at = at;
                at      = at + 1 + int'(vec[at][31:16]) * int'(vec[at][15:0]);
                n_frames++;
            end
            drain();
            timed = 0;
            if (pass == 0 && used_max > 2) fail("results not taken from the output memory at once");
            repeat (LAT + 100) @(posedge clk);
            $display("D=%0d pass %0d: %0d frames, clock %0d", D, pass + 1, n_frames, now);
            $fflush;
        end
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
        repeat (LAT + 300) @(posedge clk);
        $display("D=%0d: last rows held back for %0d clocks, clock %0d", D, waits - waits_0, now);
        if (SMALL) begin                                        // the last frame again and again, set 0 stays loaded
            w     = int'(vec[last_at][31:16]);
            h     = int'(vec[last_at][15:0]);
            total = w * h + (M + 4) * (w + 1) + LAT + 6;
            first_out = (M + 4) * (w + 1) + LAT + 2;            // clocks from the first pixel to the first result
            for (int k = 0; k < total; k++) begin               // k: clocks from the first pixel to the reset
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
        end else begin                                          // set 0 is loaded: 32 x 24 pixels with the output blocked
            relax      = 1;
            hold_until <= now + (M + 4) * 33 + LAT + 600;
            frame(long_at, 0, -1);
            drain();
            played += 768;
            relax = 0;
            timed = 0;
            repeat (LAT + 300) @(posedge clk);
            for (int k = 0; k < 6; k++) begin                   // resets among the pixels, the last rows and the results waiting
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
        repeat (300) @(posedge clk);
        $display("D=%0d: %0d words of %0d frames, %0d words compared, %0d clocks with a blocked output, output memory up to %0d words", D, words,
                 n_frames, checks, blocked, used_max);
        full = used_max;
        if (checks != played + resets * w * h + early) fail("number of results");
        if (full != DEPTH) fail("the output memory was not filled to the last word");
        finished = 1;
    end
    // the input stops when LAT + 1 or fewer words are free; what is under way then fills the memory
    int used_max = 0, waits = 0, waits_0 = 0;               // waits: clocks in which the last rows wait for room
    always @(posedge clk) if (!rst && dut.state == 2'd2 && !dut.room) waits <= waits + 1;
    localparam int DEPTH = 256;
    always @(posedge clk) if (int'(dut.used) > used_max) used_max <= int'(dut.used);
endmodule


module tb_superres_cnn;
    logic clk_s = 0, clk_f = 0, done_s, done_f;
    int   e [0:1], c [0:1];
    always #5 if (done_s !== 1'b1) clk_s = ~clk_s; else clk_f = ~clk_f;     // one after the other, for speed
    sr_env u_small (.clk(clk_s), .go(1'b1), .finished(done_s), .errors(e[0]), .checks(c[0]));
    sr_env #(.D(12), .S(8), .M(1), .MAXW(1920), .SMALL(0), .COEFS("coefs_f.hex"), .FRAMES("frames_f.hex")) u_full
        (.clk(clk_f), .go(done_s), .finished(done_f), .errors(e[1]), .checks(c[1]));
    initial begin
        wait (done_s === 1'b1 && done_f === 1'b1);
        if (e[0] + e[1] == 0 && c[0] > 20000 && c[1] > 19000) $display("PASS %0d checks", c[0] + c[1]);
        else $display("FAIL: %0d errors in %0d checks", e[0] + e[1], c[0] + c[1]);
        $finish;
    end
endmodule
