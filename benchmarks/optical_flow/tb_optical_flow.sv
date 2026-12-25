// Self-checking bench for optical_flow. Expected results come from gen_flow.py (whole pictures, formulas of the header).
//
// Six sizes. The five small ones run all pictures of their vector file at full speed, with random gaps and stalls, and with the
// output blocked until the core stops; two of them also get a one-clock reset at every step of a frame, each followed at once by
// two checked frames. The default size runs three pictures made here, results compared by one checksum per line.
// The solver of one iteration also runs alone, with window sums over its whole operand range (solver_bench).
// In every clock: s_ready against a model of the raster and of the room for results, every result at its exact clock while
// the output is never stalled, results held under stall, nothing unknown on the handshake signals.
`timescale 1ns/1ps

module flow_bench #(
    parameter int W = 16, parameter int H = 16, parameter int R = 1, parameter int ITERS = 1, parameter int OUT_DEPTH = 256,
    parameter int ID = 0, parameter bit SWEEP = 0, parameter bit BIG = 0, parameter int WORDS = 1000, parameter string FILE = ""
) (
    output logic done,
    output int   errs,
    output int   checks
);
    localparam int XS = 2 + ITERS * R;
    localparam int YS = XS + 9 * (ITERS - 1);
    localparam int XT = W + XS;
    localparam int YT = H + YS;

    logic clk = 0;
    always #5 if (done !== 1'b1) clk = !clk;                         // a finished instance costs no more time

    logic              rst = 1, s_valid = 0, m_ready = 0;
    logic [7:0]        s_pix = 0;
    logic [25:0]       cfg = 0;
    logic              s_ready, m_valid, m_ok, m_sof, m_eol;
    logic signed [9:0] m_u, m_v;

    optical_flow #(.W(W), .H(H), .R(R), .ITERS(ITERS), .OUT_DEPTH(OUT_DEPTH)) dut (
        .clk, .rst, .cfg_eig_min(cfg), .s_valid, .s_ready, .s_pix, .m_valid, .m_ready, .m_u, .m_v, .m_ok, .m_sof, .m_eol);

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
                        if (sum !== mem[2 + (rf - 1) * H + rn / W]) fail($sformatf("frame %0d line %0d: checksum %h, expected %h", rf, rn / W, sum, mem[2 + (rf - 1) * H + rn / W]));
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
    task automatic finish_frames(input int limit);
        int n;
        n = 0;
        while (rf < s_end && n < limit) begin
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
        len = BIG ? 2 + (frames - 1) * H : start_of(frames);
        if (^mem[0] === 1'bx || len + 1 != WORDS || mem[len] !== (len ^ 32'hE0F0E0F0)) begin
            fail("vector file incomplete");
            frames = 2;
        end
        repeat (3) @(posedge clk);

        restart(0, frames);                                          // full speed
        finish_frames(frames * XT * YT * 4 + 1000);
        repeat (300) @(posedge clk);                                 // nothing may follow
        if (!BIG) begin
            gap = 30; stall = 30;
            restart(0, frames);
            finish_frames(frames * XT * YT * 8);
            gap = 70; stall = 0;
            restart(0, 8);
            finish_frames(8 * XT * YT * 8);
            gap = 0; stall = 65;
            restart(5, 13);
            finish_frames(8 * XT * YT * 8);
            for (int k = 0; k < 6; k++) begin                        // blocked in different places, then released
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
            for (int d = 0; d < XT * YT + 40 * ITERS; d++) begin
                stall = (d % 3 == 2) ? 50 : 0;
                n = (d * 7) % (frames - 1);
                restart((d * 5) % (frames - 2), (d * 5) % (frames - 2) + 3);
                repeat (XT * YT + d) @(posedge clk);
                if (used != 0) n_live++;
                stall = (d % 4 == 1) ? 40 : 0;
                restart(n, n + 2);
                finish_frames(8 * XT * YT);
            end
            if (n_live < W * H / 2) fail("too few resets with results under way");
            if (n_rst_offer < XT * YT / 3) fail("too few resets with a pixel on offer");
        end
        repeat (300) @(posedge clk);
        if (results < (frames - 1) * W * H) fail("results missing");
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

    initial begin
        logic signed [127:0] a, b, c, p, q, th, det, nu, nv, lim;
        int   kind;
        logic good;
        errs = 0; checks = 0; done = 0;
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
            th = (n % 3 == 0) ? 0 : part(25);
            if (kind == 4) begin                                     // smallest eigenvalue exactly at the threshold or one below
                b = part(20);
                th = part(20);
                a = th + b;
                c = th + b - (n % 2);
                if (c < 0) c = 0;
            end
            if (kind == 5) begin b = 0; th = (n % 2 == 0) ? a : c; end
            if ($urandom % 2 == 0) b = -b;
            if ($urandom % 2 == 0) p = -p;
            if ($urandom % 2 == 0) q = -q;
            det  = a * c - b * b;
            nu   = b * q - c * p;
            nv   = b * p - a * q;
            good = (a >= th) && (c >= th) && ((a - th) * (c - th) >= b * b) && (det != 0);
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
        $display("[6] solver: checks=%0d errors=%0d solved=%0d far above the range=%0d clipped=%0d eigenvalue equal=%0d", checks, errs, n_good, n_far, n_clip, n_edge);
        done = 1'b1;
    end
endmodule

module tb_optical_flow;
    localparam int NF = 56;                                          // frames in a small vector file
    localparam int MID  = 2 + 40 * 32 + (NF - 1) * (1 + 2 * 40 * 32) + 1;
    localparam int WIDE = 2 + 33 * 27 + (NF - 1) * (1 + 2 * 33 * 27) + 1;
    localparam int TWO  = 2 + 16 * 16 + (NF - 1) * (1 + 2 * 16 * 16) + 1;
    localparam int ONE  = 2 + 16 * 16 + (NF - 1) * (1 + 2 * 16 * 16) + 1;
    localparam int TINY = 2 + 16 * 17 + (NF - 1) * (1 + 2 * 16 * 17) + 1;

    logic [6:0] done;
    int         errs [7];
    int         checks [7];
    int         e, c;

    flow_bench #(.ID(0), .W(40), .H(32), .R(2), .ITERS(3), .WORDS(MID),  .FILE("mid.hex"))  b0 (.done(done[0]), .errs(errs[0]), .checks(checks[0]));
    flow_bench #(.ID(1), .W(33), .H(27), .R(7), .ITERS(2), .OUT_DEPTH(64), .WORDS(WIDE), .FILE("wide.hex")) b1 (.done(done[1]), .errs(errs[1]), .checks(checks[1]));
    flow_bench #(.ID(2), .W(16), .H(16), .R(1), .ITERS(1), .OUT_DEPTH(32), .SWEEP(1), .WORDS(ONE), .FILE("one.hex")) b2 (.done(done[2]), .errs(errs[2]), .checks(checks[2]));
    flow_bench #(.ID(3), .W(16), .H(17), .R(1), .ITERS(4), .WORDS(TINY), .FILE("tiny.hex")) b3 (.done(done[3]), .errs(errs[3]), .checks(checks[3]));
    flow_bench #(.ID(4), .W(16), .H(16), .R(1), .ITERS(2), .OUT_DEPTH(128), .SWEEP(1), .WORDS(TWO), .FILE("two.hex")) b4 (.done(done[4]), .errs(errs[4]), .checks(checks[4]));
    flow_bench #(.ID(5), .W(1920), .H(1080), .R(7), .ITERS(3), .BIG(1), .WORDS(2163), .FILE("big.hex")) b5 (.done(done[5]), .errs(errs[5]), .checks(checks[5]));
    solver_bench b6 (.done(done[6]), .errs(errs[6]), .checks(checks[6]));
    initial begin
        #1;
        wait (&done);
        e = 0; c = 0;
        for (int i = 0; i < 7; i++) begin e += errs[i]; c += checks[i]; end
        if (e == 0 && c > 1000000) $display("PASS: %0d checks", c);
        else                       $display("FAIL: %0d errors, %0d checks", e, c);
        $finish;
    end
    initial begin
        #(200_000_000);                                              // ns; the longest instance needs a third of this
        $display("FAIL: timeout");
        $finish;
    end
endmodule
