// Self-checking bench for optical_flow. Expected results come from gen_flow.py (whole pictures, formulas of the header).
//
// The default run takes a few minutes. The 16x16 size with one iteration runs all its pictures at full speed, the other small
// sizes a part of them each (FIRST, LAST, MORE); fewer pictures run with gaps and stalls at the two 16x16 sizes, all small sizes
// with a blocked output, and the reset sweeps take every 11th or 41st step. At the default size the first lines of a picture are
// written into the frame store by the bench, so that the results of the next picture begin after 41 lines; twelve lines are
// compared. The store starts 20 lines before its end there, holds known values everywhere, and is compared as a whole at the end.
// EXTENDED = 1 runs everything below in full (about 100 minutes):
//   iverilog -g2012 -s tb_optical_flow -Ptb_optical_flow.EXTENDED=1 -o /tmp/of.vvp tb_optical_flow.sv optical_flow.sv && vvp -n /tmp/of.vvp
//
// Six sizes, and 16x16 again with the smallest OUT_DEPTH. The small ones run all pictures of their vector file at full speed, with random gaps and stalls, and with the
// output blocked until the core stops; two of them also get a one-clock reset at every step of a frame, each followed at once by
// two checked frames. The default size runs three pictures made here, results compared by one checksum per line.
// The last 26 pictures of the 16x16 files have thresholds with one bit each, 2^0 to 2^25; every bit decides the results of many pixels.
// The solver of one iteration also runs alone, with window sums and thresholds over their whole range (solver_bench).
// In every clock: s_ready against a model of the raster and of the room for results, every result at its exact clock while
// the output is never stalled, results held under stall, nothing unknown on the handshake signals.
`timescale 1ns/1ps

module flow_bench #(
    parameter int W = 16, parameter int H = 16, parameter int R = 1, parameter int ITERS = 1, parameter int OUT_DEPTH = 256,
    parameter int ID = 0, parameter bit SWEEP = 0, parameter bit BIG = 0, parameter bit FAST = 0, parameter int FIRST = 0, parameter int LAST = 0,
    parameter int MORE = 0, parameter int MORE_N = 10, parameter int STEP = 1, parameter int WORDS = 1000, parameter string FILE = ""
) (
    output logic done,
    output int   errs,
    output int   checks
);
    localparam int XS = 2 + ITERS * R;
    localparam int YS = XS + 9 * (ITERS - 1);
    localparam int XT = W + XS;
    localparam int YT = H + YS;
    localparam int SLOW = 1 + 37 * ITERS / OUT_DEPTH;                // clocks per step if the room for results limits the rate
    localparam bit BRIEF = FAST && (W > 20 || ITERS == 4);           // slow to simulate: full speed and one blocked output only

    logic clk = 0;
    always #5 if (done !== 1'b1) clk = !clk;                         // a finished instance costs no more time

    logic              rst = 1, s_valid = 0, m_ready = 0;
    logic [7:0]        s_pix = 0;
    logic [25:0]       cfg = 0;
    logic              s_ready, m_valid, m_ok, m_sof, m_eol;
    logic signed [9:0] m_u, m_v;

    optical_flow #(.W(W), .H(H), .R(R), .ITERS(ITERS), .OUT_DEPTH(OUT_DEPTH)) dut (
        .clk, .rst, .cfg_eig_min(cfg), .s_valid, .s_ready, .s_pix, .m_valid, .m_ready, .m_u, .m_v, .m_ok, .m_sof, .m_eol);

    localparam int BIG_LINES = 12;                                   // lines of results in the short run of the default size
    localparam int SUMS = FAST ? 2 + 2 * H : 2;                      // its checksums follow those of the three pictures
    logic [31:0] mem [WORDS];
    int          frames;

    task automatic fail(input string what);
        errs++;
        if (errs <= 20) $display("[%0d] ERROR t=%0t %s", ID, $time, what);
    endtask

    // ---- stimulus and expected values by frame number ----
    function automatic int start_of(input int f);                    // word with cfg_eig_min of frame f
        start_of = (f == 0) ? 1 : 2 + W * H + (f - 1) * (1 + 2 * W * H);
    endfunction
    function automatic int tri9(input int p);
        tri9 = ((p & 256) != 0) ? 511 - (p & 511) : (p & 511);
    endfunction
    function automatic logic [7:0] pixel(input int f, input int n);
        int x, y, a, b, c, p;
        if (BIG) begin                                               // big_picture() of gen_flow.py
            x = n % W;
            y = n / W;
            if (FAST && x >= W / 2 && (x < W - 120 || y < 12)) f = 1 - f;   // short run: parts of pictures 0 and 1 exchanged
            a = x * 23 + y * 9 + f * 31;
            b = x * 65536 - y * 17 + x * 5 + f * 22;
            c = x * 7 + y * 29 + 65536 - f * 40;
            p = (tri9(a) + tri9(b) + 2 * tri9(c)) >> 2;
            if (((y >> 6) & 3) == 3) p = ((a & 256) != 0) ? 255 : 0;
            p = p + ((x * y + x * 7 + f * 3) & 3);
            pixel = (p > 255) ? 8'd255 : p[7:0];
        end else pixel = mem[start_of(f) + 1 + n][7:0];
    endfunction
    function automatic logic [25:0] eig(input int f);
        eig = BIG ? mem[1][25:0] : mem[start_of(f)][25:0];
    endfunction

    // ---- one clocked process: sender, receiver, model of the raster ----
    int gap = 0, stall = 0;                                          // percent
    int sf = 0, sn = 0, s_end = 0;                                   // next pixel; frames up to s_end - 1 are sent
    int rf = 0, rn = 0;                                              // next result
    int mx = 0, my = 0, used = 0, cyc = 0, n_blocked = 0, n_live = 0, results = 0, n_rst_offer = 0;
    bit live = 0, never_stalled = 1, held = 0;
    int due [1024];
    int due_w = 0, due_r = 0;
    logic [22:0] got, was;
    logic [31:0] sum = 0;
    bit   in_img, room, stp;

    always @(posedge clk) begin
        cyc++;
        got = {m_eol, m_sof, m_ok, m_v, m_u};
        if (rst) begin
            mx = 0; my = 0; used = 0; live = 0; due_w = 0; due_r = 0; held = 0; sn = 0; rn = 0; sum = 0;
            never_stalled = 1;
        end else begin
            in_img = (mx < W) && (my < H);
            room   = used < OUT_DEPTH;
            checks++;
            if (s_ready !== (in_img && room)) fail($sformatf("s_ready %b, expected %b at step %0d,%0d with %0d results", s_ready, in_img && room, mx, my, used));
            if (m_valid !== 1'b0 && m_valid !== 1'b1) fail("m_valid unknown");
            if (!room) n_blocked++;
            if (held && (m_valid !== 1'b1 || got !== was)) fail("result not held");
            held = m_valid && !m_ready;
            was  = got;
            if (never_stalled && m_valid !== (due_w != due_r && due[due_r % 1024] == cyc)) fail("result not in its clock");
            stp = room && (s_valid || !in_img);
            if (stp && live && mx >= XS && my >= YS) begin
                due[due_w % 1024] = cyc + 37 * ITERS;
                due_w++;
                used++;
            end
            if (stp) begin
                mx++;
                if (mx == XT) begin
                    mx = 0;
                    my++;
                    if (my == YT) begin my = 0; live = 1; end
                end
            end
            if (s_valid && s_ready) begin
                sn++;
                if (sn == W * H) begin sn = 0; sf++; end
            end
            if (m_valid && m_ready) begin
                used--;
                due_r++;
                results++;
                checks++;
                if (rf >= s_end) fail("result without a frame");
                else if (BIG) begin
                    if (m_eol !== (rn % W == W - 1) || m_sof !== (rn == 0)) fail("m_sof or m_eol");
                    sum = (sum * 32'd16777619) ^ {9'd0, got};
                    if (rn % W == W - 1) begin
                        if (sum !== mem[SUMS + (rf - 1) * H + rn / W]) fail($sformatf("frame %0d line %0d: checksum %h, expected %h", rf, rn / W, sum, mem[SUMS + (rf - 1) * H + rn / W]));
                        sum = 0;
                    end
                end else if (got !== mem[start_of(rf) + 1 + W * H + rn][22:0])
                    fail($sformatf("frame %0d pixel %0d,%0d: eol sof ok %b v %0d u %0d, expected %b %0d %0d", rf, rn % W, rn / W, got[22:20], m_v, m_u,
                                   mem[start_of(rf) + 1 + W * H + rn][22:20], $signed(mem[start_of(rf) + 1 + W * H + rn][19:10]), $signed(mem[start_of(rf) + 1 + W * H + rn][9:0])));
                rn++;
                if (rn == W * H) begin rn = 0; rf++; end
            end
        end
        // drive the next clock
        if (sf < s_end && (rst || !s_valid || s_ready)) s_valid <= ($urandom % 100) >= gap;
        else if (sf >= s_end)                           s_valid <= 1'b0;
        s_pix <= (sf < s_end) ? pixel(sf, sn) : 8'($urandom);
        cfg   <= (sf < s_end && sn == 0) ? eig(sf) : 26'($urandom);  // only the clock of the first pixel counts
        m_ready <= ($urandom % 100) >= stall;
        if (stall != 0) never_stalled = 0;
    end

    // ---- sequences ----
    // One clock of reset with a pixel on offer, then frames first .. last-1 from the next clock on.
    task automatic restart(input int first, input int last);
        rst <= 1'b1;
        @(negedge clk);
        if (s_valid) n_rst_offer++;
        sf = first; sn = 0; s_end = last; rf = first + 1;
        @(posedge clk);
        rst <= 1'b0;
    endtask
    // default size: frame 1 right behind a reset, with frame 0 already in the store; BIG_LINES lines of results. The first pixel
    // is at address START, so that the lines used lie at both ends of the store.
    localparam int START  = (H - 20) * W;
    localparam int LOADED = (YS + BIG_LINES + 3) * W;                // no later pixel is read
    function automatic logic [7:0] filler(input int i);
        filler = 8'(i ^ (i >> 7) ^ (i >> 14));                        // every address bit changes it
    endfunction
    task automatic start_with_second;
        int rel, bad;
        logic [7:0] want;
        restart(1, 2);
        #1;                                                          // the reset edge is over
        live = 1; rf = 1;
        for (int i = 0; i < W * H; i++)  dut.frame[i] = filler(i);
        for (int i = 0; i < LOADED; i++) dut.frame[(START + i) % (W * H)] = pixel(0, i);
        dut.fa        = START;
        dut.have_prev = 1'b1;
        dut.o_live    = 1'b1;
        while (rn < BIG_LINES * W && cyc < (YS + BIG_LINES + 3) * XT) @(posedge clk);
        @(negedge clk);
        if (rn < BIG_LINES * W) fail($sformatf("default size: only %0d results", rn));
        bad = 0;                                                     // the pixels taken have replaced the old ones, nothing else has changed
        for (int i = 0; i < W * H; i++) begin
            rel  = (i >= START) ? i - START : i + W * H - START;
            want = (rel < sn) ? pixel(1, rel) : (rel < LOADED) ? pixel(0, rel) : filler(i);
            if (dut.frame[i] !== want) begin
                bad++;
                if (bad <= 3) fail($sformatf("frame store word %0d: %h, expected %h", i, dut.frame[i], want));
            end
            if (i % W == 0) checks++;
        end
    endtask
    task automatic finish_frames(input int limit);
        int n;
        n = 0;
        while (rf < s_end && n < limit * SLOW) begin
            @(posedge clk);
            n++;
        end
        @(negedge clk);
        if (rf < s_end) fail($sformatf("timeout, frame %0d pixel %0d", rf, rn));
    endtask

    initial begin
        int n, len;
        errs = 0; checks = 0; done = 0;
        for (int i = 0; i < WORDS; i++) mem[i] = 'x;
        $readmemh(FILE, mem);
        frames = mem[0];
        len = BIG ? 2 + (frames - 1) * H + BIG_LINES : start_of(frames);
        if (^mem[0] === 1'bx || len + 1 != WORDS || mem[len] !== (len ^ 32'hE0F0E0F0)) begin
            fail("vector file incomplete");
            frames = 2;
        end
        repeat (3) @(posedge clk);

        if (BIG && FAST) start_with_second;
        else begin
            restart(FIRST, FAST && LAST != 0 ? LAST : frames);       // full speed
            finish_frames(frames * XT * YT * 4 + 1000);
            if (results != (s_end - FIRST - 1) * W * H) fail("number of results at full speed");
            repeat (300) @(posedge clk);                             // nothing may follow
        end
        if (FAST && MORE != 0) begin                                 // a second part, MORE_N pictures from MORE on
            n = results;
            restart(MORE, MORE + MORE_N);
            finish_frames(MORE_N * XT * YT * 4);
            if (results - n != (MORE_N - 1) * W * H) fail("number of results in the second part");
            repeat (300) @(posedge clk);
        end
        if (!BIG && !BRIEF) begin
            gap = 30; stall = 30;
            restart(0, FAST ? 4 : frames);
            finish_frames(frames * XT * YT * 8);
            gap = 70; stall = 0;
            restart(0, FAST ? 3 : 8);
            finish_frames(8 * XT * YT * 8);
            gap = 0; stall = 65;
            restart(5, FAST ? 8 : 13);
            finish_frames(8 * XT * YT * 8);
        end
        if (!BIG) begin
            for (int k = 0; k < 6; k += BRIEF ? 6 : FAST ? 3 : 1) begin   // blocked in different places, then released
                stall = 0;
                restart(6 + k, 9 + k);
                repeat (XT * YT + YS * XT + 3 + k * 37 * XT / 7 + 40 * ITERS) @(posedge clk);
                stall = 100;
                repeat (4 * XT * (OUT_DEPTH / W + 2) + 200) @(posedge clk);
                @(negedge clk);
                checks++;
                if (used != OUT_DEPTH && rf * W * H + rn + used < (rf + 1) * W * H) fail("blocked output: core did not fill up");
                stall = 0;
                finish_frames(4 * XT * YT);
            end
        end
        if (SWEEP) begin
            for (int d = 0; d < XT * YT + 40 * ITERS; d += STEP) begin
                stall = (d % 3 == 2) ? 50 : 0;
                n = (d * 7) % (frames - 1);
                restart((d * 5) % (frames - 2), (d * 5) % (frames - 2) + 3);
                repeat (XT * YT + d) @(posedge clk);
                if (used != 0) n_live++;
                stall = (d % 4 == 1) ? 40 : 0;
                restart(n, n + 2);
                finish_frames(8 * XT * YT);
            end
            if (n_live < W * H / (2 * STEP)) fail("too few resets with results under way");
            if (n_rst_offer < XT * YT / (3 * STEP)) fail("too few resets with a pixel on offer");
        end
        repeat (300) @(posedge clk);
        if (results < (BIG && FAST ? BIG_LINES * W : FAST ? 0 : (frames - 1) * W * H)) fail("results missing");
        if (!BIG && n_blocked < 100) fail("output never full");
        $display("[%0d] %0dx%0d R=%0d ITERS=%0d: checks=%0d errors=%0d results=%0d full=%0d resets with results=%0d with pixel=%0d clocks=%0d",
                 ID, W, H, R, ITERS, checks, errs, results, n_blocked, n_live, n_rst_offer, cyc);
        done = 1'b1;
    end
endmodule

// Solver of of_iteration alone. The window sums and the threshold are forced, new ones in every clock, up to sums and quotients
// that pictures hardly give; expected values are computed here with 128-bit integers from the formulas of the header.
module solver_bench #(
    parameter int COUNT = 60000
) (
    output logic done,
    output int   errs,
    output int   checks
);
    localparam int LAT = 15;                                         // from the clock that takes the sums to nu_q, nv_q, good_q
    logic clk = 0;
    always #5 if (done !== 1'b1) clk = !clk;

    logic [4:0][30:0] sums = '0;
    logic [25:0]      tau = '0;
    of_iteration #(.W(16), .H(16), .XT(19), .YT(19), .R(1), .SX(2), .SY(2), .WARP(0), .LAST(1)) dut (
        .clk, .rst(1'b0), .eig_min(26'd0), .in_v(1'b0), .in_ok(1'b0), .in_i(9'd0), .in_j(9'd0), .in_gx(10'sd0), .in_gy(10'sd0),
        .in_fu(10'sd0), .in_fv(10'sd0), .out_v(), .out_ok(), .out_i(), .out_j(), .out_gx(), .out_gy(), .out_fu(), .out_fv());
    initial begin
        force dut.s   = sums;
        force dut.eig = tau;
    end

    logic [20:0] want [LAT+1];                                       // {good, v, u}
    int n_good = 0, n_far = 0, n_clip = 0, n_edge = 0;
    int n_bit [2][26];                                               // sets that one bit of the threshold decides, in A - t and in C - t

    function automatic int part(input int bits);                     // random size, then random value
        part = int'($urandom & ((32'd1 << ($urandom % (bits + 1))) - 1));
    endfunction
    function automatic logic signed [9:0] quot(input logic signed [127:0] num, input logic signed [127:0] det);
        logic signed [127:0] m;
        m = (num < 0) ? -num : num;
        m = (4096 * m + det) / (2 * det);                            // 32 * num / det in 64ths, half up
        if (m > 511) m = 511;
        quot = 10'((num < 0) ? -m : m);
    endfunction

    function automatic logic solvable(input logic signed [127:0] a, input logic signed [127:0] b, input logic signed [127:0] c,
                                      input logic signed [127:0] ta, input logic signed [127:0] tc);
        solvable = (a >= ta) && (c >= tc) && ((a - ta) * (c - tc) >= b * b) && (a * c != b * b);
    endfunction

    initial begin
        logic signed [127:0] a, b, c, p, q, th, det, nu, nv, lim, low;
        int   kind, i, side;
        logic good;
        errs = 0; checks = 0; done = 0;
        for (int k = 0; k < 26; k++) begin n_bit[0][k] = 0; n_bit[1][k] = 0; end
        for (int n = 0; n < COUNT + LAT; n++) begin
            kind = $urandom % 8;
            a = part(25); c = part(25); p = part(24); q = part(24);
            if (kind < 3) begin a = 33554431 - part(20); c = 33554431 - part(20); end
            if (kind == 3) begin p = 16777215 - part(12); q = 16777215 - part(12); end
            b = $urandom & 32'h1FFFFFF;
            while (b * b > a * c) b = b >>> 1;                       // sums of squares and products obey this
            if (kind < 2) begin                                      // nearly parallel gradients
                b = (a < c) ? a : c;
                if (n % 2 == 0) b = b - part(12);
            end
            th = (n % 3 == 0) ? 0 : part(26);
            if (kind == 4) begin                                     // smallest eigenvalue exactly at the threshold or one below
                b = part(20);
                th = part(20);
                a = th + b;
                c = th + b - (n % 2);
                if (c < 0) c = 0;
            end
            if (kind == 5) begin b = 0; th = (n % 2 == 0) ? a : c; end
            i = $urandom % 26;
            side = $urandom % 2;
            if (kind == 6 && i < 25) begin                           // A or C below the threshold, but not without its bit i
                th  = part(25) | (1 << i);
                low = th - 1 - ($urandom & ((1 << i) - 1));
                a   = th + part(24);
                if (a > 33554431) a = 33554431;
                lim = (a - th) * (low - th + (1 << i));
                b   = part(24);
                while (b * b > lim) b = b >>> 1;
                c   = low;
                if (side == 0) begin c = a; a = low; end
            end
            if (kind == 6 && i == 25) begin                          // above all sums
                a  = 33554431 - part(24);
                c  = 33554431 - part(24);
                b  = part(20);
                th = (1 << 25) + part(20);
            end
            if ($urandom % 2 == 0) b = -b;
            if ($urandom % 2 == 0) p = -p;
            if ($urandom % 2 == 0) q = -q;
            det  = a * c - b * b;
            nu   = b * q - c * p;
            nv   = b * p - a * q;
            good = solvable(a, b, c, th, th);
            if (kind == 6 && n < COUNT && !good) begin
                low = th - (1 << i);
                if (solvable(a, b, c, (side == 0 || i == 25) ? low : th, (side == 1 || i == 25) ? low : th)) n_bit[side][i]++;
            end
            want[0] = {good, good ? {quot(nv, det), quot(nu, det)} : 20'd0};
            if (good && n < COUNT) begin
                n_good++;
                lim = 1;
                lim = lim <<< 44;
                if (4 * nu - det > lim || -4 * nu - det > lim) n_far++;
                if (want[0][9:0] == 10'd511 || want[0][9:0] == -10'sd511) n_clip++;
                if ((a - th) * (c - th) == b * b) n_edge++;
            end
            sums[0] <= 31'(a);
            sums[1] <= 31'(b);
            sums[2] <= 31'(c);
            sums[3] <= 31'(16 * p + ($urandom % 16) - 8);            // rounds to p
            sums[4] <= 31'(16 * q + ($urandom % 16) - 8);
            tau     <= 26'(th);
            @(posedge clk);
            #1;
            if (n >= LAT) begin
                checks++;
                if (dut.good_q !== want[LAT][20] || (want[LAT][20] && {dut.nv_q, dut.nu_q} !== want[LAT][19:0])) begin
                    errs++;
                    if (errs <= 20) $display("[6] ERROR t=%0t solver: good %b v %0d u %0d, expected %b %0d %0d", $time, dut.good_q, dut.nv_q, dut.nu_q,
                                             want[LAT][20], $signed(want[LAT][19:10]), $signed(want[LAT][9:0]));
                end
            end
            for (int i = LAT; i > 0; i--) want[i] = want[i-1];
        end
        if (n_good < COUNT / 8 || n_far < 100 || n_clip < 100 || n_edge < 100) begin
            errs++;
            $display("[6] ERROR solver cases missing");
        end
        for (int k = 0; k < 26; k++)
            if (n_bit[0][k] < 5 || n_bit[1][k] < 5) begin
                errs++;
                $display("[6] ERROR threshold bit %0d decides only %0d and %0d sets", k, n_bit[0][k], n_bit[1][k]);
            end
        $display("[6] solver: checks=%0d errors=%0d solved=%0d far above the range=%0d clipped=%0d eigenvalue equal=%0d", checks, errs, n_good, n_far, n_clip, n_edge);
        done = 1'b1;
    end
endmodule

module tb_optical_flow #(parameter bit EXTENDED = 0);
    localparam int NF = 56;                                          // frames in a small vector file
    localparam int MID  = 2 + 40 * 32 + (NF - 1) * (1 + 2 * 40 * 32) + 1;
    localparam int WIDE = 2 + 33 * 27 + (NF - 1) * (1 + 2 * 33 * 27) + 1;
    localparam int TWO  = 2 + 16 * 16 + (NF + 27 - 1) * (1 + 2 * 16 * 16) + 1;   // and 27 more for the bits of the threshold
    localparam int ONE  = TWO;
    localparam int TINY = 2 + 16 * 17 + (NF - 1) * (1 + 2 * 16 * 17) + 1;

    logic [7:0] done;
    int         errs [8];
    int         checks [8];
    int         e, c;

    flow_bench #(.ID(0), .FAST(!EXTENDED), .FIRST(EXTENDED ? 0 : 46), .LAST(53), .W(40), .H(32), .R(2), .ITERS(3), .WORDS(MID),  .FILE("mid.hex"))  b0 (.done(done[0]), .errs(errs[0]), .checks(checks[0]));
    flow_bench #(.ID(1), .FAST(!EXTENDED), .LAST(12), .MORE(40), .MORE_N(4), .W(33), .H(27), .R(7), .ITERS(2), .OUT_DEPTH(64), .WORDS(WIDE), .FILE("wide.hex")) b1 (.done(done[1]), .errs(errs[1]), .checks(checks[1]));
    flow_bench #(.ID(2), .FAST(!EXTENDED), .STEP(EXTENDED ? 1 : 11), .W(16), .H(16), .R(1), .ITERS(1), .OUT_DEPTH(32), .SWEEP(1), .WORDS(ONE), .FILE("one.hex")) b2 (.done(done[2]), .errs(errs[2]), .checks(checks[2]));
    flow_bench #(.ID(3), .FAST(!EXTENDED), .LAST(12), .W(16), .H(17), .R(1), .ITERS(4), .WORDS(TINY), .FILE("tiny.hex")) b3 (.done(done[3]), .errs(errs[3]), .checks(checks[3]));
    flow_bench #(.ID(4), .FAST(!EXTENDED), .LAST(20), .MORE(56), .MORE_N(27), .STEP(EXTENDED ? 1 : 41), .W(16), .H(16), .R(1), .ITERS(2), .OUT_DEPTH(128), .SWEEP(1), .WORDS(TWO), .FILE("two.hex")) b4 (.done(done[4]), .errs(errs[4]), .checks(checks[4]));
    flow_bench #(.ID(5), .FAST(!EXTENDED), .W(1920), .H(1080), .R(7), .ITERS(3), .BIG(1), .WORDS(2175), .FILE("big.hex")) b5 (.done(done[5]), .errs(errs[5]), .checks(checks[5]));
    solver_bench #(.COUNT(EXTENDED ? 60000 : 12000)) b6 (.done(done[6]), .errs(errs[6]), .checks(checks[6]));
    flow_bench #(.ID(7), .FAST(!EXTENDED), .LAST(3), .W(16), .H(16), .R(1), .ITERS(1), .OUT_DEPTH(2), .WORDS(ONE), .FILE("one.hex")) b7 (.done(done[7]), .errs(errs[7]), .checks(checks[7]));
    initial begin
        #1;
        wait (&done);
        e = 0; c = 0;
        for (int i = 0; i < 8; i++) begin e += errs[i]; c += checks[i]; end
        if (e == 0 && c > (EXTENDED ? 1000000 : 300000)) $display("PASS: %0d checks", c);
        else                       $display("FAIL: %0d errors, %0d checks", e, c);
        $finish;
    end
    initial begin
        #(200_000_000);                                              // ns; the longest instance needs a third of this
        $display("FAIL: timeout");
        $finish;
    end
endmodule
