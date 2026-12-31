// Bench for inflate_dec: every stream of streams.hex (see gen_streams.py) is sent back to back with random
// stalls on both sides, and each output word is compared with the expected bytes, count, end mark and error
// code. Then one-clock resets swept over the run of a few streams, each followed at once by a checked stream.
// Before the sweep, directed resets in every state of the parser and of the output, at every fill of the command queue
// and with every pipeline flag set, followed by a zlib stream or by a gzip stream (each has checksum registers of its own that
// the reset must clear), and in the clock in which a stream is done; they do not depend on random numbers, and each case must have been hit.
// The standard run (EXT = 0) takes 3 to 6 minutes, depending on the host and its load: all directed resets, one in 11 of the streams with random damage, one in
// 41 of the reset sweep, and all other streams but 37 long ones, for which there are short ones with the same purpose (last part
// of gen_streams.py). The extended run has all of them:
//   iverilog -g2012 -s tb_inflate_dec -Ptb_inflate_dec.EXT=1 -o /tmp/inf.vvp tb_inflate_dec.sv inflate_dec.sv
//   vvp -n /tmp/inf.vvp
`timescale 1ns/1ps
module tb_inflate_dec;
    parameter int EXT = 0;
    localparam int WORDS = 1 << 20, STREAMS = 8192;
    logic        clk = 0, rst = 1;
    logic        in_valid = 0, in_ready, in_last = 0, out_valid, out_ready = 0, out_last;
    logic [31:0] in_data = 0;
    logic [1:0]  in_bytes = 0, in_mode = 0;
    logic [63:0] out_data;
    logic [3:0]  out_bytes;
    logic [2:0]  out_err;
    always #5 clk = ~clk;
    inflate_dec dut (.*);

    logic [31:0] mem [0:WORDS-1];
    int          base [0:STREAMS-1];                // first word of every stream
    int          n_str = 0, n_used = 0, errors = 0, checks = 0, now = 0;
    int          seed = 1;
    int          t_first [0:STREAMS-1];

    task automatic fail(input string what);
        errors++;
        if (errors <= 10) $display("FAIL %s: stream %0d word %0d at clock %0d", what, exp_s, exp_w, now);
        if (errors == 1 && $test$plusargs("stop")) $finish;
    endtask

    // -------------------------------------------------------------- output side
    int          order [0:3*STREAMS-1];             // streams in the order they are sent
    int          n_sent = 0;                        // streams whose first word has been offered
    int          n_seen = 0;                        // streams completed
    int          exp_s = 0, exp_w = 0;
    int          out_pct = 100;                     // chance of out_ready
    int          errs_seen [0:7];
    int          n_done = 0;                        // streams compared to the end
    logic        held = 0;
    logic [71:0] was;
    wire  [71:0] is = {out_data, out_bytes, out_last, out_err};
    int          b, left, nb;
    logic [63:0] want;
    always @(posedge clk) begin
        now <= now + 1;
        out_ready <= ($urandom_range(99) < out_pct);
        if (rst) held <= 0;
        else begin
            if (out_valid !== 1'b0 && out_valid !== 1'b1) fail("out_valid unknown");
            if (in_ready !== 1'b0 && in_ready !== 1'b1) fail("in_ready unknown");
            if (held && (!out_valid || is !== was)) fail("output changed while stalled");
            held <= out_valid && !out_ready;
            was  <= is;
            if (out_valid && n_seen >= n_sent) fail("output without a stream");
            else if (out_valid && out_ready) begin
                exp_s = order[n_seen];
                b     = base[exp_s];
                left  = mem[b+2] - 8 * exp_w;
                nb    = (left > 8) ? 8 : left;
                want  = '0;
                for (int k = 0; k < nb; k++)
                    want[8*k +: 8] = mem[b + 5 + (mem[b+1] + 3) / 4 + 2 * exp_w + k / 4][8*(k%4) +: 8];
                checks++;
                if (out_data !== want) fail($sformatf("data %h, expected %h", out_data, want));
                if (out_bytes !== 4'(nb)) fail($sformatf("out_bytes %0d, expected %0d", out_bytes, nb));
                if (out_last !== (left <= 8)) fail("out_last");
                if (out_last && out_err !== mem[b+3][2:0]) fail($sformatf("out_err %0d, expected %0d", out_err, mem[b+3]));
                exp_w = exp_w + 1;
                if (left <= 8 || out_last) begin
                    errs_seen[mem[b+3][2:0]]++;
                    if (out_pct == 100 && mem[b+4] != 0 && mem[b+4] < 32'hfffffffb) begin
                        $display("speed: stream %0d, %0d bytes in %0d clocks, limit %0d", exp_s, mem[b+2],
                                 now - t_first[exp_s], mem[b+4]);
                        checks++;
                        if (now - t_first[exp_s] > mem[b+4]) fail("too slow");
                    end
                    n_seen <= n_seen + 1;
                    n_done = n_done + 1;
                    exp_w = 0;
                end
            end
        end
    end

    // nothing taken and nothing delivered for this long: the design hangs
    int idle = 0;
    always @(posedge clk) begin
        idle <= ((in_valid && in_ready === 1'b1) || (out_valid === 1'b1 && out_ready)) ? 0 : idle + 1;
        if (idle == 50000) begin
            $display("FAIL timeout: stream %0d word %0d at clock %0d", exp_s, exp_w, now);
            $finish;
        end
    end

    // -------------------------------------------------------------- input side
    logic abort = 0;
    task automatic idle_in();
        in_valid <= 0;
        in_data  <= $urandom;
        in_bytes <= 2'($urandom);
        in_last  <= 1'($urandom);
        in_mode  <= 2'($urandom);
    endtask
    task automatic send(input int s, input int gap_pct);        // starts and ends just after a clock edge
        int n, w;
        logic [31:0] junk;
        n = mem[base[s]+1];
        w = (n + 3) / 4;
        for (int k = 0; k < w && !abort; k++) begin
            while (!abort && $urandom_range(99) < gap_pct) begin
                idle_in();
                @(posedge clk);
            end
            junk = (k == w - 1 && n % 4 != 0) ? 32'hffffffff << (8 * (n % 4)) : 0;      // unused bytes
            in_valid <= !abort;
            in_data  <= mem[base[s]+5+k] | (junk & $urandom);
            in_last  <= (k == w - 1);
            in_bytes <= (k == w - 1) ? 2'(n % 4) : 2'd0;
            in_mode  <= (k == 0) ? mem[base[s]][1:0] : 2'($urandom);
            if (k == 0 && !abort) begin
                order[n_sent] = s;
                n_sent = n_sent + 1;
            end
            do @(posedge clk); while (!in_ready && !abort);
            if (k == 0) t_first[s] = now;
        end
        idle_in();
    endtask
    task automatic drain();
        int quiet, last;
        quiet = 0;
        last = -1;
        while (n_seen < n_sent && quiet < 20000) begin
            quiet = (last == n_seen * 100000 + exp_w) ? quiet + 1 : 0;
            last  = n_seen * 100000 + exp_w;
            @(posedge clk);
        end
        if (n_seen < n_sent) begin
            fail("no more output");
            $display("FAIL: %0d errors", errors);
            $finish;
        end
    endtask

    // -------------------------------------------------------------- directed resets
    localparam int CASES = 64;
    int   clocks [0:15][0:CASES-1];                 // clocks a stream spends in each case
    int   hits [0:CASES-1];                         // resets in each case
    logic learn = 0;
    int   learn_r = 0;
    function automatic logic here(input int x);
        logic y;
        if (x < 29) y = (dut.st === 5'(x));                                             // parser state
        else if (x >= 32 && x < 37) y = (dut.u_copy.fs === 3'(x - 32));                 // output state
        else if (x >= 40 && x < 45) y = (dut.q_n === 3'(x - 40));                       // commands waiting
        else case (x)
            48: y = dut.done_q;
            49: y = dut.lit_v;
            50: y = dut.i1_v;
            51: y = dut.u_copy.v;
            52: y = dut.u_copy.e_v;
            53: y = dut.u_copy.e_go && dut.u_copy.crosses;                              // a word is completed
            54: y = dut.u_copy.s_v;
            55: y = dut.u_copy.h_v;
            56: y = out_valid;
            57: y = out_valid && !out_ready;
            58: y = dut.u_copy.u_check.t_v;
            59: y = dut.u_copy.u_check.t2_v;
            60: y = dut.fixed_ok;
            61: y = dut.got_last;
            62: y = dut.push;
            63: y = dut.done;
            default: y = 1'b0;
        endcase
        return y === 1'b1;
    endfunction
    function automatic logic is_case(input int x);
        return x < 29 || (x >= 32 && x < 37) || (x >= 40 && x < 45) || x >= 48;
    endfunction
    always @(negedge clk) if (learn) for (int x = 0; x < CASES; x++) if (here(x)) clocks[learn_r][x]++;

    // one clock of reset in the nth clock of case x of stream r, then checked streams at once. after = 0: a zlib stream;
    // 1: a zlib stream with copies from the window (a stale window address shows only in the first stream), then a gzip stream;
    // 2: a gzip stream with such copies (a stale CRC or byte count shows only in the first stream, if it is gzip);
    // 3: two streams with different trailers while the output is blocked (the second one must wait for the first)
    task automatic reset_in(input int r, input int x, input int nth, input logic blocked, input int after);
        int   c;
        logic hit;
        c   = 0;
        hit = 0;
        out_pct = blocked ? 0 : 100;
        fork
            send(rst_s[r], 0);
            begin
                for (int g = 0; g < (blocked ? 3000 : 20000) && !hit; g++) begin
                    @(negedge clk);
                    if (here(x)) c++;
                    if (c == nth) begin
                        rst   = 1;
                        abort = 1;
                        hit   = 1;
                    end
                end
                out_pct = 100;
                @(posedge clk);
            end
        join
        if (hit) begin
            rst   <= 0;
            abort = 0;
            n_seen <= n_sent;
            exp_w = 0;
            n_reset++;
            hits[x]++;
        end else begin
            if (!blocked) fail($sformatf("case %0d not reached again", x));
            drain();
        end
        n_prev = n_done;
        if (after == 3) out_pct = 0;
        fork
            begin
                send((after == 1) ? far_s[0] : (after == 2) ? far_s[1] : rst_s[1], 0);
                if (after[0]) send(rst_s[3], 0);
            end
            if (after == 3) begin
                repeat (2500) @(posedge clk);
                out_pct = 100;
            end
        join
        drain();
        if (n_done != n_prev + 1 + 32'(after[0])) fail("streams after a directed reset not compared");
    endtask

    int p, taken, n_reset = 0, len, first_len, step, n_prev, n_rst = 0, n_dir = 0;
    int rst_s [0:15];                               // streams of the reset test
    int far_s [0:1];                                // the streams whose copies read the window: zlib, gzip
    int n_far = 0;
    initial begin
        void'($value$plusargs("seed=%d", seed));
        void'($urandom(seed));
        $readmemh("streams.hex", mem);
        p = 0;
        while (mem[p] !== 32'hffffffff) begin
            if (mem[p] === 32'bx || n_str == STREAMS) begin
                $display("FAIL: streams.hex incomplete");
                $finish;
            end
            base[n_str] = p;
            if (mem[p+4] == 32'hffffffff) begin
                rst_s[n_rst] = n_str;
                n_rst = n_rst + 1;
                n_dir = n_rst;
            end
            if (mem[p+4] == 32'hfffffffe) begin                 // these come after the others in the file
                rst_s[n_dir] = n_str;
                n_dir = n_dir + 1;
            end
            if (mem[p+4] == 32'hfffffffd) begin
                far_s[n_far] = n_str;
                n_far = n_far + 1;
            end
            n_str = n_str + 1;
            p = p + 5 + (mem[p+1] + 3) / 4 + (mem[p+2] + 3) / 4;
        end
        idle_in();
        @(posedge clk);
        rst <= 0;
        // all streams; those with a clock limit run without stalls, the others with one of four stall patterns
        for (int s = 0; s < n_str; s++) if (EXT || !mem[base[s]][8]) begin
            n_used = n_used + 1;
            if (mem[base[s]+4] != 0 && mem[base[s]+4] < 32'hfffffffb) begin
                drain();
                out_pct = 100;
                repeat (3) @(posedge clk);
                send(s, 0);
                drain();
            end else begin
                case ($urandom_range(3))
                    0: out_pct = 100;
                    1: out_pct = 70;
                    2: out_pct = 100;
                    3: out_pct = 15;
                endcase
                if (s % 16 == 0) begin
                    drain();
                    repeat ($urandom_range(20)) @(posedge clk);
                end
                if (mem[base[s]][10:9] != 0) begin          // see PRESET in gen_streams.py
                    drain();
                    repeat (3) @(posedge clk);
                    dut.u_copy.total = mem[base[s]][9] ? 32'hffffffe8 : 32'h7fffffe8;
                end
                p = (out_pct == 100) ? $urandom_range(1) * 60 : $urandom_range(1) * 20;
                if (mem[base[s]+4] == 32'hfffffffc || mem[base[s]+4] == 32'hfffffffb) begin           // the parser waits for input, not for the output
                    out_pct = 100;
                    p = mem[base[s]+4] == 32'hfffffffc ? 85 : 99;
                end
                send(s, p);
            end
        end
        drain();
        $display("%0d streams, %0d output words compared", n_done, checks);
        if (n_done != n_used || n_used < (EXT ? 2530 : 1130)) fail("streams missing");

        for (int r = 0; r < n_dir; r++) begin
            out_pct = 100;
            repeat (3) @(posedge clk);
            learn_r = r;
            learn   = 1;
            send(rst_s[r], 0);
            drain();
            learn   = 0;
        end
        for (int x = 0; x < CASES; x++) begin
            taken = 0;                              // two streams per case, all of them for the last states and done
            for (int k = 0; k < n_dir; k++) begin
                p = (x + k) % n_dir;
                if (clocks[p][x] > 0 && (taken < 2 || x == 27 || x == 28 || x == 63)) begin
                    reset_in(p, x, 1, 0, (x == 63) ? 3 : 0);
                    if (taken == 0) reset_in(p, x, clocks[p][x], 0, 2);
                    if (clocks[p][x] > 1) reset_in(p, x, clocks[p][x], 0, 1);
                    taken++;
                end
            end
        end
        for (int r = 0; r < 4; r++) begin           // the output is blocked from the start
            reset_in(r, 33, 10, 1, 1);              // F_TAIL
            reset_in(r, 36, 10, 1, 1);              // F_OUT
            reset_in(r, 43, 1, 1, 1);               // queue filling, and full
            reset_in(r, 44, 10, 1, 1);
            reset_in(r, 57, 10, 1, 1);
        end
        p = 0;
        for (int x = 0; x < CASES; x++) if (is_case(x)) begin
            if (hits[x] == 0) fail($sformatf("no reset in case %0d", x));
            else p++;
        end
        $display("%0d directed resets, %0d cases", n_reset, p);

        // one clock of reset at every clock (every third or fifth in the longer runs) of a stream, then a whole stream from the next clock on
        for (int r = 0; r < n_rst; r++) begin
            for (int stall = 0; stall < 2; stall++) begin
                step = stall ? 5 : (r == 0 || r == n_rst - 1) ? 1 : 3;
                if (!EXT) step = 41 * step;
                out_pct = stall ? 3 : 100;
                len = now;
                send(rst_s[r], 0);
                drain();
                first_len = stall ? (first_len + 30) : now - len;
                for (int t = 1; t <= first_len; t = t + step) begin
                    out_pct = stall ? 3 : 100;
                    fork
                        send(rst_s[r], 0);
                        begin
                            repeat (t) @(posedge clk);
                            rst   <= 1;
                            abort <= 1;
                            out_pct = 100;
                        end
                    join
                    if (!abort) @(posedge clk);
                    rst   <= 0;
                    abort = 0;                              // at once: send() reads it in this time step
                    n_seen <= n_sent;
                    exp_w = 0;
                    n_reset++;
                    out_pct = (t % 4 == 3) ? 50 : 100;
                    n_prev = n_done;
                    send(rst_s[n_reset % n_rst], 0);        // checked in full
                    drain();
                    if (n_done != n_prev + 1) fail("stream after a reset not compared");
                end
            end
        end
        // reset around the clock in which a stream ends, then two streams with different trailers while the
        // output is blocked: the second one must not get in before the first is finished
        for (int r = 0; r < n_rst; r++) begin
            out_pct = 100;
            len = now;
            send(rst_s[r], 0);
            drain();
            first_len = now - len;
            for (int t = first_len - 7; t <= first_len + 2; t++) begin
                out_pct = 100;
                fork
                    send(rst_s[r], 0);
                    begin
                        repeat (t) @(posedge clk);
                        rst   <= 1;
                        abort <= 1;
                    end
                join
                if (!abort) @(posedge clk);
                rst   <= 0;
                abort = 0;
                n_seen <= n_sent;
                exp_w = 0;
                n_reset++;
                n_prev = n_done;
                out_pct = 0;
                fork
                    begin
                        send(rst_s[1], 0);
                        send(rst_s[3], 0);
                    end
                    begin
                        repeat (2500) @(posedge clk);
                        out_pct = 100;
                    end
                join
                drain();
                if (n_done != n_prev + 2) fail("streams after a reset not compared");
            end
        end
        drain();
        $display("%0d resets, %0d streams and %0d output words compared in all", n_reset, n_done, checks);
        for (int e = 0; e < 8; e++) if (errs_seen[e] < 10) begin
            fail($sformatf("error code %0d seen only %0d times", e, errs_seen[e]));
        end
        if (errors == 0) $display("PASS %0d checks", checks);
        else $display("FAIL: %0d errors", errors);
        $finish;
    end
endmodule
