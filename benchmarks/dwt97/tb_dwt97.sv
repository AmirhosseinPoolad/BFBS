// Bench for dwt97: one instance of the default size, then one for up to 64 columns. Every coefficient is compared bit by bit,
// with its level, band and place. The images come from small.hex and full.hex (gen_images.py, checked there against a
// convolution with the 9/7 filters); longer ones for the default size are random and get their coefficients from a
// whole-image model in this file, which has to reproduce every image of the two files first.
// Each instance has its own clock, stopped while the other one works, and its own random numbers.
`timescale 1ns/1ps

module dwt_env #(
    parameter int LW = 12, LH = 13, WORDS = 1 << 19, FULL = 0, SEED = 1
) (
    input  logic start,
    output logic finished,
    output int   errors, checks
);
    localparam int W = 22, IMAGES = 1024;
    logic                clk = 0;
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
    always #5 if (start && !finished) clk = !clk;

    logic [47:0] mem [0:WORDS-1];
    int          base [0:IMAGES-1];
    int          n_img = 0, n_file = 0, now = 0;
    initial begin errors = 0; checks = 0; finished = 0; end

    // random numbers: one sequence for the output side, one for the input side
    int unsigned so = 32'h1234567 + SEED * 32'h9e3779b9, si = 32'h89abcde ^ (SEED * 32'h7f4a7c15), sm = 32'h2468ace + SEED;
    function automatic int unsigned xs(input int unsigned s);
        s = s ^ (s << 13);
        s = s ^ (s >> 17);
        return s ^ (s << 5);
    endfunction
    function int orand(input int lo, input int hi);
        so = xs(so);
        return lo + int'((so >> 4) % (hi - lo + 1));
    endfunction
    function int irand(input int lo, input int hi);
        si = xs(si);
        return lo + int'((si >> 4) % (hi - lo + 1));
    endfunction

    // The memories hold random words from the start: a value that was never written, or was left by another image, then
    // shows as a wrong number and not as an unknown one.
    initial for (int k = 0; k < (2 << LW); k++) begin
        sm = xs(sm);
        if (k < (1 << LW)) begin
            dut.g_lb[0].u_in.m[k] = sm[31:20];
            dut.g_lb[1].u_in.m[k] = sm[23:12];
            dut.g_lb[0].u_ll.m[k] = sm[31:10];
            dut.g_lb[1].u_ll.m[k] = sm[29:8];
        end
        dut.g_rb[0].u_lo.m[k] = sm[31:10] ^ 22'h12345;
        dut.g_rb[0].u_hi.m[k] = sm[31:10] ^ 22'h2b3c1;
        dut.g_rb[1].u_lo.m[k] = sm[31:10] ^ 22'h0f0a5;
        dut.g_rb[1].u_hi.m[k] = sm[31:10] ^ 22'h35a9e;
        dut.u_e.m[k]  = sm[27:6];
        dut.u_o.m[k]  = sm[27:6] ^ 22'h11111;
        dut.u_d1.m[k] = sm[27:6] ^ 22'h2c84d;
        dut.u_s1.m[k] = sm[27:6] ^ 22'h3d2b7;
        dut.u_d2.m[k] = sm[27:6] ^ 22'h07e93;
        if (k < 32) dut.fifo[k] = {3{sm ^ 32'h5b1d2c3a}};
    end

    // ------------------------------------------------------------ whole-image model: every row, then every column
    int img [0:(1 << 18)-1];
    int ln [0:(1 << LH)-1];
    function automatic void lift(input int n);
        longint c;
        for (int k = 0; k < 4; k++) begin
            c = (k == 0) ? -103949 : (k == 1) ? -3472 : (k == 2) ? 57862 : 29066;
            for (int i = 1 - k % 2; i < n; i += 2)
                ln[i] += int'((c * (ln[i == 0 ? 1 : i - 1] + ln[i == n - 1 ? n - 2 : i + 1]) + 32768) >>> 16);
        end
    endfunction
    // coefficients of the image whose head is at mem[p], written to mem[q] and up, or compared with what is there
    function automatic void model(input int p, input int q, input bit compare);
        int c, r, st, lv, lo, hi;
        logic [47:0] b;
        c  = int'(mem[p]);
        r  = int'(mem[p+1]);
        lv = int'(mem[p+2]);
        st = c;
        for (int k = 0; k < c * r; k++) img[k] = int'($signed(mem[p+5+k][11:0])) * 64;
        for (int l = 1; l <= lv; l++) begin
            for (int y = 0; y < r; y++) begin
                for (int x = 0; x < c; x++) ln[x] = img[y*st+x];
                lift(c);
                for (int x = 0; x < c; x++) img[y*st+x] = ln[x];
            end
            for (int x = 0; x < c; x++) begin
                for (int y = 0; y < r; y++) ln[y] = img[y*st+x];
                lift(r);
                for (int y = 0; y < r; y++) img[y*st+x] = ln[y];
            end
            for (int y = 0; y < r; y += 2)
                for (int x = 0; x < c; x++) begin
                    b  = '0;
                    lo = img[y*st+x];
                    if (x % 2 == 0) begin
                        lo = int'((longint'(lo) * 43306 + 32768) >>> 16);
                        img[(y/2)*st+x/2] = lo;
                    end
                    if (x % 2 == 1 || l == lv) begin
                        b[45]    = 1'b1;
                        b[43:22] = lo[21:0];
                    end
                    if (y + 1 < r) begin
                        hi = img[(y+1)*st+x];
                        if (x % 2 == 1) hi = int'((longint'(hi) * 99177 + 32768) >>> 16);
                        b[44]   = 1'b1;
                        b[21:0] = hi[21:0];
                    end
                    if (!compare) mem[q] = b;
                    else if (mem[q] !== b) begin
                        if (errors < 10) $display("FAIL: model of the bench: %0d x %0d, level %0d x %0d y %0d: %h, file %h", st, mem[p+1], l, x, y / 2, b, mem[q]);
                        errors++;
                    end
                    q++;
                end
            c = (c + 1) / 2;
            r = (r + 1) / 2;
        end
        if (!compare) begin
            mem[p+4] = q - (p + 5 + int'(mem[p]) * int'(mem[p+1]));
            mem[q]   = '1;
        end
    endfunction
    int unsigned sg = 32'h5a17 + SEED;
    function automatic int make(input int c, input int r, input int v, input int fl);     // one more image, of random samples
        int p;
        p = (n_img == 0) ? 0 : base[n_img-1] + 5 + int'(mem[base[n_img-1]]) * int'(mem[base[n_img-1]+1]) + int'(mem[base[n_img-1]+4]);
        base[n_img] = p;
        n_img++;
        mem[p]   = c;
        mem[p+1] = r;
        mem[p+2] = v;
        mem[p+3] = fl;
        for (int k = 0; k < c * r; k++) begin
            sg = xs(sg);
            mem[p+5+k] = sg[19:8];
        end
        model(p, p + 5 + c * r, 0);
        return n_img - 1;
    endfunction

    // ------------------------------------------------------------ expected images, in the order they are sent
    int          order [0:65535];
    int          n_sent = 0, n_seen = 0;
    int          out_pct = 100;
    logic        bursts = 0, tide = 0, blocked = 0;
    int          burst_left = 0, open_max = 80, shut_min = 20, shut_max = 300;
    int          cur = 0, cols = 0, rows = 0, levels = 0, lx [1:5], ly [1:5], lw [1:5], lh [1:5], lp [1:5], left;
    logic        open = 0, held = 0;
    int          level_beats [1:5];
    localparam int OW = 3 + 4 + (LW - 1) + (LH - 1) + 2 * W;
    logic [OW-1:0] was;
    logic [OW-1:0] is;
    int          l;
    logic [47:0] e;

    task automatic fail(input string what);
        errors++;
        $display("FAIL (LW=%0d) %s: image %0d (%0d x %0d, %0d levels), level %0d x %0d y %0d, clock %0d", LW, what,
                 cur, cols, rows, levels, out_level, out_x, out_y, now);
        if (errors == 10) begin
            $display("FAIL: stopped after 10 errors");
            $finish;
        end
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

    // tide: the output blocked until nothing moves any more, then the input paused and the output open until all is out,
    // then the input goes on, with the output blocked again
    logic hold = 0;
    int   still = 0, n_tide_full = 0;
    always @(posedge clk) begin
        if (!tide || rst) begin
            if (hold || still != 0) begin
                hold  <= 0;
                still <= 0;
            end
        end else if (!hold) begin
            still <= (in_valid && in_ready) ? 0 : still + 1;
            if (still == 60) begin
                hold  <= 1;
                still <= 0;
                if (in_valid) n_tide_full++;            // an input refused for 60 clocks: every buffer is full
            end
        end else begin
            still <= out_valid ? 0 : still + 1;
            if (still == 60) begin
                hold  <= 0;
                still <= 0;
            end
        end
    end

    always @(posedge clk) begin
        now <= now + 1;
        if (blocked) out_ready <= 0;
        else if (tide) out_ready <= hold;
        else if (!bursts) out_ready <= (out_pct == 100) || (orand(0, 99) < out_pct);
        else begin                                      // blocked until everything is full, then open for a while
            if (burst_left == 0) out_ready <= !out_ready;
            burst_left <= (burst_left != 0) ? burst_left - 1 : out_ready ? orand(shut_min, shut_max) : orand(1, open_max);
        end
        if (rst) begin
            held = 0;
            open = 0;
        end else begin
            if (out_valid !== 1'b0 && out_valid !== 1'b1) fail("out_valid unknown");
            if (held || out_valid) is = {out_level, out_hcol, out_lo_v, out_hi_v, out_last, out_x, out_y, out_lo, out_hi};
            if (held && (!out_valid || is !== was)) fail("output changed while stalled");
            held = out_valid && !out_ready;
            was  = is;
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

    // ------------------------------------------------------------ handshakes of the input side, in every clock
    function automatic bit size_ok(input int c, input int r, input int v);
        size_ok = (v >= 1 && v <= 5 && c <= (1 << LW));
        for (int k = 1; k <= v; k++) begin
            if (c < 2 || r < 2) size_ok = 0;
            c = (c + 1) / 2;
            r = (r + 1) / 2;
        end
    endfunction
    logic err_due = 0, was_rst = 0;
    int   todo = 0;                                     // samples of the present image that are still to come
    int   n_eager = 0;                                  // clocks with a sample on offer before its image is configured
    always @(posedge clk) begin
        was_rst <= rst;
        if (now > 0) begin
            if (cfg_err !== err_due) fail("cfg_err at the wrong time");
            if (cfg_ready !== 1'b0 && cfg_ready !== 1'b1 || in_ready !== 1'b0 && in_ready !== 1'b1) fail("ready unknown");
            if (in_ready && todo == 0) fail("in_ready without an image");
            if (cfg_ready && todo != 0) fail("cfg_ready within an image");
            if (was_rst && (!cfg_ready || in_ready || out_valid)) fail("not idle after a reset");
            if (in_valid && cfg_ready) n_eager++;
        end
        err_due <= 0;
        if (rst) todo = 0;
        else if (cfg_valid && cfg_ready) begin
            if (size_ok(int'(cfg_cols), int'(cfg_rows), int'(cfg_levels))) todo = int'(cfg_cols) * int'(cfg_rows);
            else err_due <= 1;
        end else if (in_valid && in_ready) todo = todo - 1;
    end

    // ------------------------------------------------------------ input side
    logic abort = 0;
    int   busy_clocks, in_first, in_stop;               // clocks in which the design refused a sample
    task automatic idle_in();
        in_valid <= 0;
        in_data  <= 12'(irand(0, 4095));
    endtask
    task automatic configure(input int c, input int r, input int v, input bit good);
        cfg_valid  <= !abort;
        cfg_cols   <= (LW+1)'(c);
        cfg_rows   <= LH'(r);
        cfg_levels <= 3'(v);
        do @(posedge clk); while (!cfg_ready && !abort);
        cfg_valid  <= 0;
        cfg_cols   <= (LW+1)'(irand(0, 65535));
        cfg_rows   <= LH'(irand(0, 65535));
        cfg_levels <= 3'(irand(0, 7));
        if (!abort) begin
            #1;
            checks++;
            if (cfg_err !== !good) fail($sformatf("cfg_err for %0d x %0d, %0d levels", c, r, v));
            if (cfg_ready !== !good) fail("cfg_ready after a configuration");
            if (!good) @(posedge clk);
        end
    endtask
    // gap_pct: share of clocks without a sample; long_1_in: a pause of 100 to 400 clocks before one sample in so many
    task automatic send(input int s, input int gap_pct, input int long_1_in = 0, input bit eager = 0);
        int n, b;
        b = base[s];
        if (!abort) begin
            order[n_sent] = s;
            n_sent = n_sent + 1;
        end
        if (eager && !abort) begin
            in_valid <= 1;
            in_data  <= mem[b+5][11:0];
        end
        configure(int'(mem[b]), int'(mem[b+1]), int'(mem[b+2]), 1);
        n = int'(mem[b]) * int'(mem[b+1]);
        busy_clocks = 0;
        for (int k = 0; k < n && !abort; k++) begin
            if (k != 0 || !eager) begin
                if (long_1_in != 0 && irand(1, long_1_in) == 1) begin
                    idle_in();
                    repeat (irand(100, 400)) @(posedge clk);
                end
                while (!abort && (hold || (gap_pct != 0 && irand(0, 99) < gap_pct))) begin
                    idle_in();
                    @(posedge clk);
                end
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
        while (n_seen < n_sent && quiet < 60000) begin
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
    int idle = 0;                                       // nothing taken and nothing delivered for this long: hang
    always @(posedge clk) begin
        idle <= ((in_valid && in_ready === 1'b1) || (out_valid === 1'b1 && out_ready)) ? 0 : idle + 1;
        if (idle == 60000) begin
            $display("FAIL timeout (LW=%0d) at clock %0d", LW, now);
            $finish;
        end
    end

    int since = 0;                                      // the run ends soon after a failure, whatever the design goes on to do
    always @(posedge clk) if (errors != 0) begin
        since <= since + 1;
        if (since == 2000) begin
            $display("FAIL: stopped 2000 clocks after the first of %0d errors", errors);
            $finish;
        end
    end

    // One image of random size and noise with stalls on both sides in the first rows and none in the others. Everything
    // follows from the number k, so that each of these images meets the same events wherever it is sent. The counters of
    // the buffers get both of their events in one clock in some of them; a count that is wrong then costs data or, if it
    // only makes a buffer smaller, the full rate: that has to be back 4 rows after the last stall (16 columns or more).
    int n_rate = 0, n_stress = 0;
    task automatic stress(input int k);
        int lv, m, c, r, stall, gap, pause, s, b, busy;
        drain();
        out_pct = 100;
        repeat (40) @(posedge clk);
        si = 32'h13579b * k + 32'h77;
        so = 32'h2468ad * k + 32'h99;
        sg = 32'h1b873593 * k + 32'h55;
        for (int i = 0; i < 4; i++) void'(irand(0, 1));
        lv    = irand(1, 5);
        m     = (1 << (lv - 1)) + 1;
        c     = irand(m, (m > 20) ? m + 4 : (irand(0, 2) == 0) ? 40 : 24);
        r     = irand((m > 30) ? m : 30, 64);
        stall = r * irand(4, 7) / 8;
        gap   = irand(0, 2) * irand(0, 35);
        pause = irand(0, 1);
        out_pct   = irand(20, 95);
        open_max  = 2 * out_pct;
        shut_min  = 1;
        shut_max  = 3 * out_pct;
        burst_left = 0;
        case (irand(0, 2))
            0: bursts = 1;
            1: out_pct = 100;
            default: ;
        endcase
        s = make(c, r, lv, 0);
        b = base[s];
        order[n_sent] = s;
        n_sent++;
        n_stress++;
        configure(c, r, lv, 1);
        busy = 0;
        for (int i = 0; i < c * r; i++) begin
            if (i < stall * c) begin
                if (pause && irand(0, 3 * c) == 0) begin
                    idle_in();
                    repeat (irand(1, 3 * c)) @(posedge clk);
                end
                while (irand(0, 99) < gap) begin
                    idle_in();
                    @(posedge clk);
                end
            end else if (i == stall * c) begin
                bursts  = 0;
                out_pct = 100;
            end
            in_valid <= 1;
            in_data  <= mem[b+5+i][11:0];
            do begin
                @(posedge clk);
                if (!in_ready && i > (stall + 4) * c) busy++;
            end while (!in_ready);
        end
        idle_in();
        bursts  = 0;
        out_pct = 100;
        if (c >= 16 && r > stall + 4) begin
            n_rate++;
            checks++;
            if (busy != 0) fail($sformatf("input refused in %0d clocks after the last stall", busy));
        end
        drain();
        n_img--;                                        // its place in the memory is free again
    endtask

    // the resets of the sweeps: length, and what they meet in their clock
    logic sweep = 0;
    int   rst_seen = 0, rst_long = 0, rst_taken = 0, rst_out = 0;
    always @(posedge clk) if (sweep && rst) begin
        if (was_rst) rst_long++;
        else rst_seen++;
        if (in_valid && in_ready === 1'b1) rst_taken++;
        if (out_valid === 1'b1) rst_out++;
    end

    // the late resets at the end of the small instance: clocks after the size of a 17 x 17 image with 5 levels in which the
    // counters of levels 2 to 5 are at work; met: which of them were not 0 in the clock of a reset
    localparam int LATES = 24;
    localparam logic [0:10*LATES-1] LATE = {10'd389, 10'd409, 10'd429, 10'd441, 10'd450, 10'd488, 10'd508, 10'd531,
        10'd537, 10'd545, 10'd557, 10'd576, 10'd577, 10'd582, 10'd590, 10'd600, 10'd601, 10'd604, 10'd605, 10'd612,
        10'd618, 10'd622, 10'd623, 10'd628};
    logic            late = 0;
    logic [1:4][7:0] met = 0;
    always @(posedge clk) if (late && rst) for (int k = 1; k <= 4; k++)
        met[k] <= met[k] | {dut.lb_cnt[k] != 0, dut.lb_used[k] != 0, dut.lb_ws[k] != 0, dut.lb_rs[k] != 0,
                            dut.rb_used[k] != 0, dut.rb_cnt[k] != 0, dut.ry[k] != 0, dut.cn[k] != 0};

    // one clock of reset, t clocks after image s is offered, with image s2 behind it; then a whole image, at once or
    // after 1, 2 or 37 more clocks (two clocks after the reset at the earliest; with at_once, which leaves out s2 and has to
    // meet image s, in the clock after it). fit: an image of 32 beats that is sent first, with the output blocked. The queue must
    // take all of it, so that the next size can be taken
    int n_reset = 0, n_bad = 0, n_speed = 0;
    task automatic reset_at(input int s, input int s2, input int t, input int pct, input int next, input int fit = -1, input bit at_once = 0);
        out_pct = pct;
        fork
            begin
                send(s, 0);
                if (!at_once) send(s2, 0);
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
        out_pct = 100;
        blocked = 0;
        case (at_once ? 0 : n_reset % 4)
            1: @(posedge clk);
            2: repeat (2) @(posedge clk);
            3: repeat (37) @(posedge clk);
            default: ;
        endcase
        n_reset++;
        if (fit >= 0) begin
            blocked = 1;
            send(fit, 0);
            for (int k = 0; k < 300 && !cfg_ready; k++) @(posedge clk);
            if (!cfg_ready) fail("no room for 32 beats");
            checks++;
            blocked = 0;
        end
        send(next, 0);
        drain();
    endtask

    // one image, with rates that depend on its flags and on chance; refused sizes between the images of the small instance
    task automatic play(input int s);
        int flags, t0, len;
        flags = int'(mem[base[s]+3]);
        if (flags == 1) begin                       // speed: nothing stalls
            drain();
            out_pct = 100;
            repeat (3) @(posedge clk);
            send(s, 0);
            t0 = in_stop;
            len = busy_clocks;
            drain();
            n_speed++;
            if (FULL != 0) $display("speed (LW=%0d): %0d x %0d, %0d levels: %0d clocks for the samples, input refused in %0d, last coefficient %0d clocks later",
                                    LW, mem[base[s]], mem[base[s]+1], mem[base[s]+2], in_stop - in_first + 1, len, now - t0);
            checks++;
            if (len != 0) fail("input held up");
        end else if (flags == 4) begin              // default size: both sides stall
            out_pct = 80;
            send(s, 10, 2000);
        end else begin
            len = int'(mem[base[s]]) * int'(mem[base[s]+1]);
            case (FULL != 0 ? 0 : len < 150 ? irand(0, 4) : irand(0, 2))
                0: out_pct = 100;
                1: out_pct = 80;
                2: out_pct = 50;
                3: out_pct = 10;
                4: out_pct = 100;
            endcase
            if (s % 8 == 0) drain();
            send(s, (FULL == 0) ? irand(0, 1) * 30 : 0, 0, s % 3 == 0);
            if (FULL == 0 && s % 4 == 1) begin      // refused sizes between images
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
    endtask

    int p, c, r, n_burst = 0, n_probe = 0, deep, fit, other;
    bit ext;
    initial begin
        for (int k = 1; k <= 5; k++) level_beats[k] = 0;
        wait (start);
        ext = $test$plusargs("FULL");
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
        n_file = n_img;
        for (int s = 0; s < n_file; s++) model(base[s], base[s] + 5 + int'(mem[base[s]]) * int'(mem[base[s]+1]), 1);
        if (errors != 0) $finish;
        // the first images are those of the reset sweeps
        deep = FULL ? 0 : 3;                            // 17 x 17, 5 levels
        idle_in();
        @(posedge clk);
        rst <= 0;
        // every image, back to back, with different rates on both sides
        for (int s = 0; s < n_file; s++) play(s);
        drain();
        if (n_seen != n_img) fail("images missing");
        // sizes at every bound and with every single bit; one that is taken is dropped by a reset in the next clock
        for (int v = 0; v < 8; v++)
            for (int k = 0; k < 5 * LW + 5 * LH; k++) begin
                c = (1 << LW) - 7;
                r = (1 << LH) - 5;
                if (k < 5 * LW) case (k % 5)
                    0: c = 1 << (k / 5);
                    1: c = (1 << (k / 5)) + 1;
                    2: c = (1 << LW) + (1 << (k / 5));
                    3: c = (k / 5 == 0) ? 1 << LW : (k / 5 == 1) ? (2 << LW) - 1 : irand(0, (2 << LW) - 1);
                    4: c = irand(0, 40);
                endcase else case (k % 5)
                    0: r = 1 << (k / 5 - LW);
                    1: r = (1 << (k / 5 - LW)) + 1;
                    2: r = irand(0, 40);
                    3: r = irand(0, (1 << LH) - 1);
                    4: begin
                        c = irand(0, 40);
                        r = irand(0, 40);
                    end
                endcase
                r = r % (1 << LH);
                n_probe++;
                configure(c, r, v, size_ok(c, r, v));
                if (size_ok(c, r, v)) begin
                    rst <= 1;
                    @(posedge clk);
                    rst <= 0;
                    @(posedge clk);
                end
            end
        // resets
        fit = make(8, 8, 1, 0);
        sweep = 1;
        if (FULL == 0) begin
            for (int t = 1; t < 700; t += ext ? 1 : 13) reset_at(3, 1, t, 100, 3);
            for (int t = 2; t < 900; t += ext ? 3 : 53) reset_at(3, 0, t, 20, 3);
            for (int t = 1; t < 200; t += ext ? 1 : 4) reset_at(0, 2, t, 100, t % 16 == 5 ? t % 3 : 3);
            for (int t = 1; t < 60; t += ext ? 1 : 3) reset_at(2, 1, t, 100, 3);
        end else for (int t = 5; t < 700; t += 41) reset_at(0, 4, t, t % 2 ? 100 : 30, 0);
        for (int t = 300; t < 316; t += 5) begin        // everything full
            blocked = 1;
            reset_at(deep, deep, t, 100, deep);
        end
        for (int t = 181; t < 188; t++) begin           // output blocked, 28 to 32 beats waiting; all 32 places are free again
            blocked = 1;
            reset_at(deep, deep, t, 100, deep, fit);
        end
        sweep = 0;
        // the output blocked for a while, then open: the column engine runs several passes of a narrow level in a row
        bursts = 1;
        for (int s = 0; s < n_img; s++) if (int'(mem[base[s]]) * int'(mem[base[s]+1]) < (ext ? 1500 : FULL != 0 ? 700 : 300) && mem[base[s]+2] > 1 && mem[base[s]+3] != 8) begin
            send(s, 0);
            n_burst++;
        end
        drain();
        bursts = 0;
        // everything full, then empty with the input paused, then on; long pauses of the input alone
        for (int s = 0; s < n_img; s++) if (int'(mem[base[s]]) * int'(mem[base[s]+1]) < 3500 && mem[base[s]+2] > 2 && mem[base[s]+3] != 8 && (FULL != 0 || ext || s % 5 < 2)) begin
            tide = (s % 5 != 1 || FULL != 0);
            out_pct = 100;
            send(s, 0, tide ? 0 : 60);
            tide = 0;
            drain();
        end
        // stalls that let two events of a buffer counter meet (chosen from 4900 such images by what they meet)
        if (ext) for (int k = 1; k <= 200; k++) stress(k);
        if (FULL == 0) begin
            stress(5);
            stress(7);
            stress(11);
            stress(32);
            stress(33);
            stress(117);
            stress(195);
            stress(626);
            stress(746);
            stress(755);
            stress(760);
            stress(828);
            stress(1033);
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
        // the default size: long and wide images
        if (FULL != 0) begin
            for (int k = 1; k <= LW; k++) play(make(1 << k, 2, 1, 0));      // every bit of the columns and rows alone
            for (int k = 1; k < LH - 3; k++) play(make(2, 1 << k, 1, 0));
            play(make(2, 8191, 1, 0));                                      // the most rows
            play(make(4096, 5, 3, 4));
            play(make(4081, 17, 5, 1));                                     // columns 4081, 2041, 1021, 511, 256
            play(make(17, 8161, 5, 0));                                     // rows 8161, 4081, 2041, 1021, 511
            if (ext) begin
                play(make(4096, 24, 5, 1));
                play(make(4080, 33, 5, 4));                                 // columns 4080, 2040, 1020, 510, 255
                play(make(17, 8096, 5, 0));                                 // rows 8096, 4048, 2024, 1012, 506
            end
        end
        send(deep, 0);
        drain();
        repeat (200) @(posedge clk);
        // a reset at every clock of two rows, with the next size in the clock after it: the end of a pair of rows
        // is met in every stage of the row engine, and nothing of it may be counted for the next image
        if (FULL == 0) begin
            sweep = 1;
            for (int t = 150; t < 186; t++) reset_at(deep, 1, t, 100, deep, -1, 1);
            sweep = 0;
        end else begin                                  // the largest size of every level
            play(make(4096, 9, 4, 0));                  // columns 4096, 2048, 1024, 512
            if (ext) play(make(17, 8191, 5, 0));        // rows 8191, 4096, 2048, 1024, 512
        end
        drain();
        repeat (200) @(posedge clk);
        // resets while the lower levels are at work, again with the next size in the clock after: whatever a reset leaves in
        // a counter of levels 2 to 5 meets an image that uses all of them. It has the size of the dropped one, but other samples:
        // rows of the dropped image that are taken for its own then show
        if (FULL == 0) begin
            sweep = 1;
            late  = 1;
            other = make(17, 17, 5, 0);
            for (int k = 0; k < LATES; k++) reset_at(deep, 1, int'(LATE[10*k+:10]), 100, other, -1, 1);
            late  = 0;
            sweep = 0;
            repeat (200) @(posedge clk);
            if (met !== '1) fail($sformatf("coverage of the late resets %h", met));
        end
        $display("LW=%0d: %0d clocks, %0d images, %0d timed, %0d again in bursts, %0d times full and emptied, %0d refused sizes between images, %0d sizes tried, %0d images with stalls (rate after them checked in %0d), beats per level %0d %0d %0d %0d %0d",
                 LW, now, n_img, n_speed, n_burst, n_tide_full, n_bad, n_probe, n_stress, n_rate, level_beats[1], level_beats[2], level_beats[3], level_beats[4], level_beats[5]);
        $display("LW=%0d: %0d resets in the sweeps, %0d longer than a clock, %0d with a sample taken, %0d with a beat at the output", LW,
                 rst_seen, rst_long, rst_taken, rst_out);
        for (int k = 1; k <= 5; k++) if (level_beats[k] < 400) fail("level not covered");
        if (rst_seen != n_reset || rst_long != 0 || rst_taken < (FULL ? 5 : 40) || rst_out < (FULL ? 5 : 40)) fail("coverage of the resets");
        if (n_tide_full < (FULL ? 5 : 10) || n_eager < 10 || n_burst < (FULL ? 2 : 40) || (FULL == 0 && n_bad < 9) || (FULL == 0 && n_rate < 7)) fail("coverage");
        finished = 1;
    end
endmodule

module tb_dwt97;
    logic done_s, done_f;
    int   err_s, err_f, chk_s, chk_f;
    dwt_env #(.LW(12), .LH(13), .WORDS(3 << 19), .FULL(1), .SEED(2)) u_full (.start(1'b1), .finished(done_f), .errors(err_f), .checks(chk_f));
    dwt_env #(.LW(6), .LH(9), .WORDS(1 << 18), .FULL(0), .SEED(1)) u_small (.start(done_f), .finished(done_s), .errors(err_s), .checks(chk_s));
    initial begin
        wait (done_s === 1'b1 && done_f === 1'b1);
        if (err_s + err_f == 0 && chk_s > 50000 && chk_f > 100000) $display("PASS %0d checks", chk_s + chk_f);
        else $display("FAIL: %0d errors in %0d checks", err_s + err_f, chk_s + chk_f);
        $finish;
    end
endmodule
