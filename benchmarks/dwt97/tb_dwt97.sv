// Bench for dwt97. The images of small.hex go through an instance for up to 64 columns, those of full.hex through one of
// the default size (see gen_images.py). Every coefficient is compared bit by bit, with its level, band and place.
`timescale 1ns/1ps

module dwt_env #(
    parameter int LW = 12, LH = 13, WORDS = 1 << 19, FULL = 0
) (
    input  logic clk,
    input  logic start,
    output logic finished,
    output int   errors, checks
);
    localparam int W = 22, IMAGES = 1024;
    logic                rst = 1, cfg_valid = 0, cfg_ready, cfg_err, in_valid = 0, in_ready, out_valid, out_ready = 0;
    logic [LW:0]         cfg_cols = 0;
    logic [LH-1:0]       cfg_rows = 0;
    logic [2:0]          cfg_levels = 0, out_level;
    logic signed [11:0]  in_data = 0;
    logic                out_hcol, out_lo_v, out_hi_v, out_last;
    logic [LW-2:0]       out_x;
    logic [LH-2:0]       out_y;
    logic signed [W-1:0] out_lo, out_hi;
    dwt97 #(.LW(LW), .LH(LH)) dut (.*);

    logic [47:0] mem [0:WORDS-1];
    int          base [0:IMAGES-1];
    int          n_img = 0, now = 0;
    initial begin errors = 0; checks = 0; finished = 0; end

    // ------------------------------------------------------------ expected images, in the order they are sent
    int          order [0:65535];
    int          n_sent = 0, n_seen = 0;
    int          out_pct = 100;
    logic        bursts = 0;
    int          burst_left = 0;
    int          cur, cols, rows, levels, lx [1:5], ly [1:5], lw [1:5], lh [1:5], lp [1:5], beats, left;
    logic        open = 0, held = 0, saw_last = 0;
    int          level_beats [1:5];
    localparam int OW = 3 + 4 + (LW - 1) + (LH - 1) + 2 * W;
    logic [OW-1:0] was;
    wire  [OW-1:0] is = {out_level, out_hcol, out_lo_v, out_hi_v, out_last, out_x, out_y, out_lo, out_hi};
    int          l;
    logic [47:0] e;

    task automatic fail(input string what);
        errors++;
        if (errors <= 10) $display("FAIL (LW=%0d) %s: image %0d (%0d x %0d, %0d levels), level %0d x %0d y %0d, clock %0d", LW, what,
                                   cur, cols, rows, levels, out_level, out_x, out_y, now);
        if (errors == 1 && $test$plusargs("stop")) $finish;
    endtask
    task automatic open_image();
        int p, a, b;
        cur    = order[n_seen];
        cols   = int'(mem[base[cur]]);
        rows   = int'(mem[base[cur]+1]);
        levels = int'(mem[base[cur]+2]);
        p = base[cur] + 5 + cols * rows;
        a = cols;
        b = rows;
        left = 0;
        for (int k = 1; k <= levels; k++) begin
            lx[k] = 0;
            ly[k] = 0;
            lw[k] = a;
            lh[k] = b;
            lp[k] = p;
            p = p + a * ((b + 1) / 2);
            left = left + a * ((b + 1) / 2);
            if (k < levels && b % 2 == 1) left = left - (a + 1) / 2;    // columns L of a last row without H
            a = (a + 1) / 2;
            b = (b + 1) / 2;
        end
        open = 1;
    endtask

    always @(posedge clk) begin
        now <= now + 1;
        if (!bursts) out_ready <= ($urandom_range(99) < out_pct);
        else begin                                      // blocked until everything is full, then open for a while
            if (burst_left == 0) out_ready <= !out_ready;
            burst_left <= (burst_left != 0) ? burst_left - 1 : out_ready ? $urandom_range(300, 20) : $urandom_range(80, 1);
        end
        if (rst) begin
            held <= 0;
            open = 0;
        end else begin
            if (out_valid !== 1'b0 && out_valid !== 1'b1) fail("out_valid unknown");
            if (held && (!out_valid || is !== was)) fail("output changed while stalled");
            held <= out_valid && !out_ready;
            was  <= is;
            if (out_valid === 1'b1 && n_seen >= n_sent) fail("output without an image");
            else if (out_valid === 1'b1 && out_ready) begin
                if (!open) open_image();
                l = int'(out_level);
                checks++;
                if (l < 1 || l > levels) fail("level");
                else begin
                    // columns L of a last row without H carry nothing below the last level
                    if (l < levels && lh[l] % 2 == 1 && 2 * ly[l] + 1 == lh[l] && lx[l] % 2 == 0) lx[l] = lx[l] + 1;
                    e = mem[lp[l] + ly[l] * lw[l] + lx[l]];
                    if (int'(out_x) != lx[l] / 2 || out_hcol !== 1'(lx[l]) || int'(out_y) != ly[l] || lx[l] >= lw[l])
                        fail($sformatf("place, expected x %0d y %0d high %0d", lx[l] / 2, ly[l], lx[l] % 2));
                    if ({out_lo_v, out_hi_v} !== e[45:44]) fail("coefficients present");
                    if ({out_lo, out_hi} !== e[43:0]) fail($sformatf("value %h %h, expected %h %h", out_lo, out_hi, e[43:22], e[21:0]));
                    level_beats[l]++;
                    lx[l] = lx[l] + 1;
                    if (lx[l] >= lw[l] || (l < levels && lh[l] % 2 == 1 && 2 * ly[l] + 1 == lh[l] && lx[l] + 1 >= lw[l] && lw[l] % 2 == 1)) begin
                        lx[l] = 0;
                        ly[l] = ly[l] + 1;
                    end
                end
                left = left - 1;
                if (out_last !== (left == 0)) fail("out_last");
                if (left == 0) begin
                    n_seen <= n_seen + 1;
                    open = 0;
                end
            end
        end
    end

    // ------------------------------------------------------------ cfg_err: one clock after a refused size, never else
    function automatic bit size_ok(input int c, input int r, input int v);
        size_ok = (v >= 1 && v <= 5 && c <= (1 << LW));
        for (int k = 1; k <= v; k++) begin
            if (c < 2 || r < 2) size_ok = 0;
            c = (c + 1) / 2;
            r = (r + 1) / 2;
        end
    endfunction
    logic err_due = 0;
    always @(posedge clk) begin
        if (now > 0 && cfg_err !== err_due) fail("cfg_err at the wrong time");
        err_due <= !rst && cfg_valid && cfg_ready === 1'b1 && !size_ok(int'(cfg_cols), int'(cfg_rows), int'(cfg_levels));
    end

    // ------------------------------------------------------------ input side
    logic abort = 0;
    int   busy_clocks, in_first, in_stop;           // clocks in which the design refused a sample
    task automatic idle_in();
        in_valid <= 0;
        in_data  <= 12'($urandom);
    endtask
    task automatic configure(input int c, input int r, input int v, input bit good);
        cfg_valid  <= !abort;
        cfg_cols   <= (LW+1)'(c);
        cfg_rows   <= LH'(r);
        cfg_levels <= 3'(v);
        do @(posedge clk); while (!cfg_ready && !abort);
        cfg_valid  <= 0;
        cfg_cols   <= (LW+1)'($urandom);
        cfg_rows   <= LH'($urandom);
        cfg_levels <= 3'($urandom);
        if (!abort) begin
            #1;
            checks++;
            if (cfg_err !== !good) fail($sformatf("cfg_err for %0d x %0d, %0d levels", c, r, v));
            if (cfg_ready !== !good) fail("cfg_ready after a configuration");
            if (!good) begin
                @(posedge clk);
                #1 if (cfg_err !== 1'b0) fail("cfg_err longer than a clock");
            end
        end
    endtask
    task automatic send(input int s, input int gap_pct);
        int n, b;
        b = base[s];
        if (!abort) begin
            order[n_sent] = s;
            n_sent = n_sent + 1;
        end
        configure(int'(mem[b]), int'(mem[b+1]), int'(mem[b+2]), 1);
        n = int'(mem[b]) * int'(mem[b+1]);
        busy_clocks = 0;
        for (int k = 0; k < n && !abort; k++) begin
            while (!abort && $urandom_range(99) < gap_pct) begin
                idle_in();
                @(posedge clk);
            end
            in_valid <= !abort;
            in_data  <= mem[b+5+k][11:0];
            do begin
                @(posedge clk);
                if (!in_ready) busy_clocks++;
            end while (!in_ready && !abort);
            if (k == 0) begin
                in_first = now;
                busy_clocks = 0;
            end
        end
        in_stop = now;
        idle_in();
    endtask
    int quiet;
    task automatic drain();
        int was_checks;
        quiet = 0;
        was_checks = checks;
        while (n_seen < n_sent && quiet < 20000) begin
            quiet = (was_checks == checks) ? quiet + 1 : 0;
            was_checks = checks;
            @(posedge clk);
        end
        if (n_seen < n_sent) begin
            fail("no more output");
            $display("FAIL: hang");
            $finish;
        end
    endtask
    int idle = 0;                                   // nothing taken and nothing delivered for this long: hang
    always @(posedge clk) begin
        idle <= (!start || finished || (in_valid && in_ready === 1'b1) || (out_valid === 1'b1 && out_ready)) ? 0 : idle + 1;
        if (idle == 100000) begin
            $display("FAIL timeout (LW=%0d) at clock %0d", LW, now);
            $finish;
        end
    end

    // the resets of the sweep: length, and what they meet in their clock
    logic sweep = 0, was_rst = 0;
    int   rst_seen = 0, rst_long = 0, rst_taken = 0, rst_out = 0;
    always @(posedge clk) begin
        was_rst <= rst;
        if (sweep && rst) begin
            if (was_rst) rst_long++;
            else rst_seen++;
            if (in_valid && in_ready === 1'b1) rst_taken++;
            if (out_valid === 1'b1) rst_out++;
        end
    end

    int p, flags, t0, len, n_reset = 0, n_bad = 0, n_burst = 0;
    initial begin
        for (int k = 1; k <= 5; k++) level_beats[k] = 0;
        wait (start);
        if (FULL != 0) $readmemh("full.hex", mem);
        else $readmemh("small.hex", mem);
        p = 0;
        while (mem[p] !== 48'hffffffff) begin
            if (mem[p] === 48'bx) begin
                $display("FAIL: vector file incomplete");
                $finish;
            end
            base[n_img] = p;
            n_img = n_img + 1;
            p = p + 5 + int'(mem[p]) * int'(mem[p+1]) + int'(mem[p+4]);
        end
        idle_in();
        @(posedge clk);
        rst <= 0;
        // every image, back to back, with different rates on both sides
        for (int s = 0; s < n_img; s++) begin
            flags = int'(mem[base[s]+3]);
            if (flags == 1) begin                       // speed: nothing stalls
                drain();
                out_pct = 100;
                repeat (3) @(posedge clk);
                send(s, 0);
                t0 = in_stop;
                len = busy_clocks;
                drain();
                $display("speed (LW=%0d): %0d x %0d, %0d levels: %0d clocks for the samples, input refused in %0d, last coefficient %0d clocks later",
                         LW, mem[base[s]], mem[base[s]+1], mem[base[s]+2], in_stop - in_first + 1, len, now - t0);
                checks++;
                if (len != 0) fail("input held up");
            end else begin
                case (FULL != 0 ? 1 : $urandom_range(4))
                    0: out_pct = 100;
                    1: out_pct = 80;
                    2: out_pct = 50;
                    3: out_pct = 10;
                    4: out_pct = 100;
                endcase
                if (s % 8 == 0) drain();
                send(s, $urandom_range(1) * 30);
                if (FULL == 0 && s % 4 == 1) begin      // refused sizes, one bound at a time
                    n_bad = n_bad + 1;
                    case (n_bad % 9)
                        0: configure(16, 17, 5, 0);
                        1: configure(17, 16, 5, 0);
                        2: configure(1, 9, 1, 0);
                        3: configure(9, 1, 1, 0);
                        4: configure(20, 20, 0, 0);
                        5: configure(40, 40, 6, 0);
                        6: configure((1 << LW) + 1, 20, 2, 0);
                        7: configure(4, 60, 3, 0);
                        8: configure(0, 0, 1, 0);
                    endcase
                end
            end
        end
        drain();
        if (n_seen != n_img) fail("images missing");
        // one clock of reset after every number of clocks, then a whole image, the same or another one,
        // at once or after 1, 2 or 37 idle clocks
        sweep = 1;
        for (int s = 0; s < n_img; s++) if (mem[base[s]+3] == 2)
            for (int slow = 0; slow < 2; slow++) begin
                out_pct = slow ? 20 : 100;
                t0 = now;
                send(s, 0);
                drain();
                len = now - t0;
                for (int t = 1; t <= len + 3; t = t + 1 + int'(slow) * 2) begin
                    out_pct = slow ? 20 : 100;
                    fork
                        begin
                            send(s, 0);
                            if (!abort) wait (abort);
                        end
                        begin
                            repeat (t) @(posedge clk);
                            rst   <= 1;
                            abort <= 1;
                            @(posedge clk);
                            rst   <= 0;
                        end
                    join
                    cfg_valid <= 0;
                    abort = 0;
                    n_seen <= n_sent;
                    n_reset++;
                    out_pct = 100;
                    case (n_reset / 4 % 4)
                        1: @(posedge clk);
                        2: repeat (2) @(posedge clk);
                        3: repeat (37) @(posedge clk);
                        default: ;
                    endcase
                    send(n_reset % 4, 0);
                    drain();
                end
            end
        sweep = 0;
        // the output blocked for a while, then open: the column engine runs several passes of a narrow level in a row
        bursts = 1;
        if (FULL == 0) for (int s = 0; s < n_img; s++) if (mem[base[s]+3] != 1 && mem[base[s]+2] > 1) begin
            send(s, 0);
            n_burst++;
        end
        drain();
        bursts = 0;
        out_pct = 100;
        if (FULL != 0) begin                            // refused sizes that a small instance cannot be given
            configure(300, 300, 0, 0);
            configure(300, 300, 6, 0);
            configure(300, 300, 7, 0);
            configure((1 << LW) + 1, 300, 1, 0);
            configure((2 << LW) - 1, 300, 5, 0);
            configure(300, 16, 5, 0);
            configure(16, 300, 5, 0);
        end
        for (int k = 0; k < 2; k++) begin               // a size, refused or good, in the clock of a reset is not taken
            repeat (5) @(posedge clk);
            rst        <= 1;
            cfg_valid  <= 1;
            cfg_cols   <= (LW+1)'(20);
            cfg_rows   <= LH'(20);
            cfg_levels <= k ? 3'd2 : 3'd6;
            @(posedge clk);
            rst        <= 0;
            cfg_valid  <= 0;
            repeat (3) @(posedge clk) #1 if (!cfg_ready || cfg_err) fail("size taken during a reset");
            checks++;
        end
        send(FULL != 0 ? 2 : 0, 0);
        drain();
        repeat (200) @(posedge clk);
        $display("LW=%0d: %0d images, %0d of them again in bursts, %0d resets, %0d refused sizes, beats per level %0d %0d %0d %0d %0d", LW, n_img, n_burst, n_reset, n_bad,
                 level_beats[1], level_beats[2], level_beats[3], level_beats[4], level_beats[5]);
        for (int k = 1; k <= 5; k++) if (level_beats[k] < 100) fail("level not covered");
        if (FULL == 0) begin
            $display("LW=%0d: %0d resets in the sweep, %0d longer than a clock, %0d with a sample taken, %0d with a beat at the output", LW,
                     rst_seen, rst_long, rst_taken, rst_out);
            if (n_bad < 9 || n_reset < 500) fail("coverage");
            if (rst_seen != n_reset || rst_long != 0 || rst_taken < 300 || rst_out < 100) fail("resets of the sweep");
        end
        finished = 1;
    end
endmodule

module tb_dwt97;
    logic clk = 0, done_s, done_f;
    int   err_s, err_f, chk_s, chk_f;
    always #5 clk = ~clk;
    dwt_env #(.LW(6), .LH(9), .WORDS(1 << 18), .FULL(0)) u_small (.clk(clk), .start(1'b1), .finished(done_s), .errors(err_s), .checks(chk_s));
    dwt_env #(.LW(12), .LH(13), .WORDS(1 << 19), .FULL(1)) u_full (.clk(clk), .start(done_s), .finished(done_f), .errors(err_f), .checks(chk_f));
    initial begin
        wait (done_s === 1'b1 && done_f === 1'b1);
        if (err_s + err_f == 0 && chk_s > 50000 && chk_f > 100000) $display("PASS %0d checks", chk_s + chk_f);
        else $display("FAIL: %0d errors in %0d checks", err_s + err_f, chk_s + chk_f);
        $finish;
    end
endmodule
