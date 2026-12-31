`timescale 1ns/1ps
// Bench of hdr_tonemap. The vectors come from gen_vectors.py: every result is compared exactly with an integer model that
// takes direct sums over each window; the generator compares that model with the filter in floating point.
//   a  R = 2, 64 columns: 54 frames without waits, then with gaps and a blocking output, a completely blocked output,
//      the upper bits of the statistics
//   b  R = 1, 16 columns: the smallest parameters; settings written around the start of a frame; two frames broken off by
//      a reset in every clock
//   c  the default parameters: a frame broken off with the output full, then 6 frames, two of them 4096 pixels wide
//   d  R = 7, 32 columns      f  R = 1, 4096 columns, one frame of 8191 lines      g  R = 16, 16 columns
// In all of them: every bit of every register, sizes at and beyond their limits, and the number of results that a closed
// output holds. In every clock cfg_rdata is compared with a model of the registers, the frame count and the busy bit, and
// the statistics must not change except at the end of a frame.
module tb_hdr_tonemap;
    logic clk = 0;
    always #5 clk = !clk;
    logic [5:0] fin;
    int e [6];
    tm_bench #(.R(2),  .MAXW(64),   .FILE("small.hex"), .CHECKS(35667), .WAITS(1), .LASTF(54), .BUMP(41'h1A5_0000_0000)) a (.clk_in(clk), .finished(fin[0]), .errs(e[0]));
    tm_bench #(.R(1),  .MAXW(16),   .FILE("one.hex"), .CHECKS(44246), .WAITS(1), .RESETS(1)) b (.clk_in(clk), .finished(fin[1]), .errs(e[1]));
    tm_bench #(.R(16), .MAXW(4096), .FILE("full.hex"), .CHECKS(3828), .TIMES(1), .LASTF(6), .BUMP(41'h0FF_FFFF_FF00)) c (.clk_in(clk), .finished(fin[2]), .errs(e[2]));
    tm_bench #(.R(7),  .MAXW(32),   .FILE("mid.hex"), .CHECKS(1326))  d (.clk_in(clk), .finished(fin[3]), .errs(e[3]));
    tm_bench #(.R(1),  .MAXW(4096), .FILE("thin.hex"), .CHECKS(8501)) f (.clk_in(clk), .finished(fin[4]), .errs(e[4]));
    tm_bench #(.R(16), .MAXW(16),   .FILE("tall.hex"), .CHECKS(1120)) g (.clk_in(clk), .finished(fin[5]), .errs(e[5]));
    initial begin
        wait (&fin);
        if (e[0] + e[1] + e[2] + e[3] + e[4] + e[5] == 0) $display("PASS");
        else              $display("FAIL: %0d errors", e[0] + e[1] + e[2] + e[3] + e[4] + e[5]);
        $finish;
    end
    initial begin
        #100_000_000;
        $display("FAIL: timeout, finished %b", fin);
        $finish;
    end
endmodule

module tm_bench #(
    parameter int R = 2,
    parameter int MAXW = 64,
    parameter     FILE = "small.hex",
    parameter int WORDS = 40000,
    parameter bit WAITS = 0,                        // play the file also with gaps, waits and a closed output
    parameter bit RESETS = 0,
    parameter bit TIMES = 0,                        // compare the clocks of each frame
    parameter int CHECKS = 1,                       // at least so many results, lines and registers compared
    parameter int LASTF = 0,                        // frames in the file
    parameter logic [40:0] BUMP = 0                 // added to the sum of L within the last frame
) (
    input  logic clk_in,
    output logic finished,
    output int   errs
);
    wire         clk = clk_in && !finished;
    logic        rst = 1, cfg_we = 0, in_valid = 0, in_ready, out_valid, out_ready = 0, out_eol, out_eof;
    logic [3:0]  cfg_addr = 0;
    logic [31:0] cfg_wdata = 0, cfg_rdata;
    logic [47:0] in_data = 0;
    logic [29:0] out_data;
    hdr_tonemap #(.R(R), .MAXW(MAXW)) dut (.*);

    int checks = 0;
    task fail(input [8*48-1:0] what, input longint got, input longint want);
        errs = errs + 1;
        $display("ERROR %m %0t: %0s is %h, expected %h", $time, what, got, want);
        $fflush;
        if (errs == 20) begin
            $display("FAIL: stopped after 20 errors");
            $finish;
        end
    endtask

    // ---- vectors: words for the driver, and the expected results ----
    logic [63:0] vec [WORDS];
    logic [63:0] drv [WORDS];
    logic [63:0] res [WORDS];
    int n_drv, n_res;
    task load(input string name);
        int i;
        for (i = 0; i < WORDS; i++) vec[i] = '1;
        $readmemh(name, vec);
        n_drv = 0;
        n_res = 0;
        i = 0;
        while (i < WORDS && vec[i][63:60] != 4'd15) begin
            if (vec[i][63:60] == 4'd3 || vec[i][63:60] == 4'd6) begin
                res[n_res] = vec[i];
                n_res++;
            end else begin
                drv[n_drv] = vec[i];
                n_drv++;
            end
            i++;
        end
        if (i == WORDS || vec[i][59:0] != 60'(i) || i == 0) fail("end word of the vectors", vec[i], i);
    endtask

    // ---- output side ----
    int  gap = 0, stall = 0;                        // percent
    bit  block = 0;                                 // no result is taken
    int  got = 0;                                   // position in res
    int  seed_o = 5;
    logic [31:0] hash = 0;
    logic        held = 0;
    logic [32:0] last_out;
    always @(negedge clk) out_ready <= !block && ($unsigned($random(seed_o)) % 100 >= stall);
    always @(posedge clk) begin
        if (held && !rst && {out_valid, out_eof, out_eol, out_data} !== {1'b1, last_out[31:0]})
            fail("a result that has to wait", {out_valid, out_eof, out_eol, out_data}, last_out);
        held     <= out_valid && !out_ready && !rst;
        last_out <= {1'b1, out_eof, out_eol, out_data};
        if (!rst && out_valid !== 1'b0 && out_valid !== 1'b1) fail("out_valid", out_valid, 0);
        if (!rst && out_valid && out_ready) begin
            if (got >= n_res) fail("number of results", got + 1, n_res);
            else if (res[got][63:60] == 4'd3) begin
                if ({out_eof, out_eol, out_data} !== res[got][31:0]) fail("result", {out_eof, out_eol, out_data}, res[got][31:0]);
                checks++;
                got++;
            end else begin
                hash = (hash ^ {out_eof, out_eol, out_data}) * 32'd16777619 + 32'd1;
                if (out_eol) begin
                    if (hash !== res[got][31:0]) fail("hash of a line", hash, res[got][31:0]);
                    checks++;
                    got++;
                    hash = 0;
                end
            end
        end
    end

    // ---- model of the registers and of the frames in progress, compared in every clock ----
    int  seed_a = 3;
    task tick;                                      // one clock; the address port reads some register
        cfg_addr = (m_last[8:6] != 0) ? 4'd10 : 4'($random(seed_a));   // the frame count at the clock of its change
        @(negedge clk);
    endtask
    logic [15:0] sh [10];                           // registers 0 to 9
    logic [15:0] w_d, h_d;                          // width and height one clock ago
    logic [31:0] m_frames = 0;
    logic [31:0] m_stat [3];                        // registers 11 to 13
    logic [2:0]  m_known = 0;
    logic        m_busy = 0;
    logic [8:0]  m_last = 0;                        // last pixel of a frame, on its way to the statistics
    logic [31:0] exp;
    logic        exp_v = 0;
    longint      left = 0;                          // pixels still to come in this frame
    int          opened = 0;                        // frames begun, less those with their last result transferred
    int          mon = 0, overlaps = 0, stalls = 0, hit_in = 0, hit_out = 0, hit_we = 0, hit_stat = 0;
    longint      now = 0, t_open = 0, t_prev = 0;
    int          periods = 0, delays = 0, idle = 0;     // idle: clocks of the frame in which a pixel was missing
    logic        first_out = 0, ir, ov;
    logic [31:0] od;
    task shadow_reset;
        for (int i = 0; i < 10; i++) sh[i] <= '0;
        sh[2] <= 13933; sh[3] <= 46871; sh[4] <= 4732; sh[5] <= 4096; sh[6] <= 8192; sh[7] <= 16384; sh[8] <= 65535; sh[9] <= 65535;
    endtask
    always @(posedge clk) begin : model
        logic   begins, busy;
        longint n;
        now    <= now + 1;
        // value of cfg_rdata after this clock
        exp_v  <= 1;
        case (cfg_addr)
            0, 1, 2, 3, 4, 5, 6, 7, 8, 9: exp <= 32'(sh[cfg_addr]);
            10:         exp <= m_frames;
            11, 12, 13: begin exp <= m_stat[cfg_addr - 11]; exp_v <= m_known[cfg_addr - 11]; end
            14:         exp <= 32'(m_busy);
            default:    exp <= 0;
        endcase
        if (^{in_ready, out_valid} === 1'bx && !rst && now > 2) fail("a handshake output", {in_ready, out_valid}, 0);
        begins = in_ready && left == 0;
        busy   = opened != 0 || begins;
        m_busy <= busy;
        w_d    <= sh[0];
        h_d    <= sh[1];
        n      = left;
        if (begins) begin
            n = longint'(w_d) * h_d;
            if (n == 0) fail("start of a frame without a size", 1, 0);
            if (opened != 0) overlaps++;
            // a frame takes (w + 2R)(h + 2R) clocks, then the pipeline has to run empty
            if (TIMES && t_prev != 0 && gap == 0 && stall == 0 && now - t_open != t_prev + idle + 53) fail("clocks from frame to frame", now - t_open, t_prev + idle + 53);
            if (TIMES && t_prev != 0) periods++;
            t_open <= now;
            t_prev <= longint'(w_d + 2*R) * (h_d + 2*R);
            first_out <= 1;
        end
        if (first_out && out_valid) begin           // the first result: 2R lines and 2R pixels later, and the pipeline
            if (TIMES && opened == 1 && idle == 0 && now - t_open != longint'(t_prev / (h_d_open + 2*R)) * (2*R) + 2*R + 54)
                fail("clocks to the first result", now - t_open, longint'(t_prev / (h_d_open + 2*R)) * (2*R) + 2*R + 54);
            if (idle == 0) delays++;
            first_out <= 0;
        end
        if (begins) h_d_open <= h_d;
        m_last <= {m_last[7:0], in_valid && in_ready && n == 1};
        if (in_valid && in_ready) n--;
        idle   <= (begins ? 0 : idle) + 32'(in_ready && !in_valid);
        left   <= n;
        opened <= opened + 32'(begins) - 32'(out_valid && out_ready && out_eof);
        if (m_last[8]) begin
            m_frames <= m_frames + 1;
            m_known  <= 0;
        end
        if (opened != 0 && in_valid && !in_ready) stalls++;
        if (cfg_we && cfg_addr < 10)
            sh[cfg_addr] <= (cfg_addr == 0 && cfg_wdata > MAXW || cfg_addr == 1 && cfg_wdata > 8191) ? 16'd0 : cfg_wdata[15:0];
        if (rst) begin
            hit_in   += 32'(in_valid && in_ready);
            hit_out  += 32'(out_valid && out_ready);
            hit_we   += 32'(cfg_we && opened != 0);
            hit_stat += 32'(m_last[8]);
            shadow_reset;
            m_frames <= 0;
            for (int i = 0; i < 3; i++) m_stat[i] <= 0;
            m_known   <= '1;
            m_busy    <= 0;
            m_last    <= 0;
            left      <= 0;
            opened    <= 0;
            t_prev    <= 0;
            first_out <= 0;
        end
    end
    logic [15:0] h_d_open = 0;
    // the outputs hang on registers only: what they show after a clock edge they show until the next one
    always @(posedge clk) begin
        #1 ir = in_ready; ov = out_valid; od = {out_eof, out_eol, out_data};
        #8;
        if (!finished && now > 2 && {ir, ov} !== {in_ready, out_valid}) fail("a handshake within a clock", {in_ready, out_valid}, {ir, ov});
        if (!finished && ov && od !== {out_eof, out_eol, out_data}) fail("a result within a clock", {out_eof, out_eol, out_data}, od);
    end
    always @(negedge clk) if (now > 2) begin
        if (exp_v) begin
            if (cfg_rdata !== exp) fail("cfg_rdata", cfg_rdata, exp);
            mon++;
        end
    end

    // ---- driver ----
    int  seed_i = 9;
    int  taken = 0;                                 // pixels of the picture
    task pixel(input logic [47:0] d);
        while (gap != 0 && $unsigned($random(seed_i)) % 100 < gap) tick;
        in_valid = 1;
        in_data  = d;
        #1;
        while (!in_ready) begin
            tick;
            #1;
        end
        tick;
        in_valid = 0;
        in_data  = {$random(seed_i), 16'h5A5A};
        taken++;
    endtask
    task write(input logic [3:0] a, input logic [31:0] d);
        cfg_we    = 1;
        cfg_addr  = a;
        cfg_wdata = d;
        @(negedge clk);
        cfg_we = 0;
    endtask
    task read(input logic [3:0] a, input logic [31:0] want);
        cfg_addr = a;
        @(negedge clk);
        if (cfg_rdata !== want) begin
            fail("register", {28'd0, a, cfg_rdata}, {28'd0, a, want});
        end
        if (a > 10 && a < 14) begin                 // from now on it must stay
            m_stat[a - 11]  = want;
            m_known[a - 11] = 1;
        end
        checks++;
    endtask

    logic [31:0] s;
    longint      t_first, clocks;
    task picture(input logic [3:0] kind, input logic [23:0] seed, input int w, input int h);
        logic [15:0] v0, v1, v2;
        int          sh;
        s = 32'(seed);
        taken = 0;
        for (int y = 0; y < h; y++)
            for (int x = 0; x < w; x++) begin
                s = s ^ (s << 13);
                s = s ^ (s >> 17);
                s = s ^ (s << 5);
                sh = ((x >> 5) + (y >> 3)) & 15;
                v0 = (kind == 0) ? s[31:16] >> sh : (kind == 2 || x >= w / 2) ? 16'hFFFF : 16'h0;
                v1 = (kind == 0) ? s[15:0]  >> sh : v0;
                v2 = (kind == 0) ? s[23:8]  >> sh : v0;
                pixel({v0, v1, v2});
                if (x == 0 && y == 0) t_first = $time;
            end
        // rate: from the first to the last pixel
        clocks = ($time - t_first) / 10;
        if (gap == 0 && stall == 0 && !block && clocks != longint'(w + 2*R) * (h - 1) + w - 1)
            fail("clocks for a frame", clocks, longint'(w + 2*R) * (h - 1) + w - 1);
    endtask

    int          bump = 0;
    logic [40:0] sum;
    task play;                                      // all words for the driver
        for (int i = 0; i < n_drv; i++)
            case (drv[i][63:60])
                4'd1: write(drv[i][35:32], drv[i][31:0]);
                4'd2: pixel(drv[i][47:0]);
                4'd5: picture(drv[i][59:56], drv[i][55:32], drv[i][31:16], drv[i][15:0]);
                4'd4: begin
                    if (drv[i][35:32] == 4'd10) begin
                        repeat (12) tick;               // the last pixel reaches the statistics
                        read(4'd14, 1);                 // its result is still to come
                    end
                    if (drv[i][35:32] == 4'd12) sum = {drv[i + 1][8:0], drv[i][31:0]} + (bump != 0 && i >= n_drv - 4 ? BUMP : 41'd0);
                    if (bump != 0 && i >= n_drv - 4 && drv[i][35:32] == 4'd10)
                        read(4'd10, 32'h8000_0000);
                    else if (drv[i][35:32] == 4'd12)
                        read(4'd12, sum[31:0]);
                    else if (drv[i][35:32] == 4'd13)
                        read(4'd13, 32'(sum[40:32]));
                    else
                        read(drv[i][35:32], drv[i][31:0]);
                end
                default: fail("tag", drv[i][63:60], 0);
            endcase
    endtask
    task drain;                                     // to the last result
        int n;
        n = 0;
        while (got < n_res && n < 200000) begin
            tick;
            n++;
        end
        repeat (70) tick;                           // and nothing behind it
        if (got != n_res) fail("number of results", got, n_res);
        read(4'd14, 0);
    endtask
    task clear(input int clocks_on);
        rst = 1;
        repeat (clocks_on) @(negedge clk);
        rst  = 0;
        got  = 0;
        hash = 0;
    endtask

    int resets = 0, in_frame = 0;
    task reset_now(input logic [3:0] a);            // one clock, with a write and a pixel at the ports
        rst       = 1;
        cfg_we    = 1;
        cfg_addr  = a;
        cfg_wdata = 32'd3;
        in_valid  = 1;
        in_frame += 32'(opened != 0 || in_ready);
        @(negedge clk);
        cfg_we   = 0;
        in_valid = 0;
        rst      = 0;
        got      = 0;
        hash     = 0;
        resets++;
        if (in_ready !== 1'b0 || out_valid !== 1'b0) fail("handshake after a reset", {in_ready, out_valid}, 0);
    endtask
    task all_registers;                             // compared by the model
        for (int i = 0; i < 16; i++) begin
            cfg_addr = 4'(i + 14);                  // the busy bit in the first clock
            @(negedge clk);
        end
    endtask
    task reset_sweep;
        load("reset.hex");
        for (int b = 0; b < 2; b++)
            for (int d = 0; d < 300; d++) begin
                clear(1);
                block = b[0];
                fork : broken_off
                    play;
                    begin
                        repeat (d) @(negedge clk);
                        disable broken_off;
                    end
                join
                reset_now(4'(d % 10));
                if (d % 3 == 0) reset_now(4'(d / 3 % 10));      // and once more, at once or after a clock
                if (d % 3 == 1) begin
                    @(negedge clk);
                    reset_now(4'(d / 3 % 10));
                end
                block = 0;
                all_registers;
                play;
                drain;
            end
    endtask

    // Settings written around the start of the first frame of reset.hex. In clock 0 in_valid rises; in_ready follows in clock 1.
    // A write in the clock before counts, one in clock 0 or 1 does not.
    int starts = 0;
    task start_edge;
        int          first, i;
        logic [31:0] good;
        load("reset.hex");
        for (first = 0; drv[first][63:60] != 4'd2; first++);
        for (i = 0; !res[i][31]; i++);
        n_res = i + 1;
        for (int a = 0; a < 10; a++)
            for (int m = 0; m < 3; m++) begin
                clear(1);
                for (i = 0; i < first; i++) write(drv[i][35:32], drv[i][31:0]);
                #1 good = 32'(sh[a]);
                cfg_wdata = (a < 2) ? good + 1 : good ^ 32'h8000;
                if (m == 0) begin
                    write(4'(a), cfg_wdata);
                    write(4'(a), good);
                end
                in_valid = 1;
                in_data  = drv[first][47:0];
                if (in_ready !== 1'b0) fail("in_ready without a pixel", in_ready, 0);
                if (m == 1) write(4'(a), cfg_wdata);
                else        tick;
                if (in_ready !== 1'b1) fail("in_ready one clock after in_valid", in_ready, 1);
                if (m == 2) write(4'(a), cfg_wdata);
                else        tick;
                in_valid = 0;
                for (i = first + 1; i < n_drv && got < n_res && opened != 0 && left != 0; i++)
                    if (drv[i][63:60] == 4'd2) pixel(drv[i][47:0]);
                drain;
                starts++;
            end
    endtask

    task register_bits;
        for (int a = 0; a < 16; a++) begin
            for (int k = 0; k < 32; k++) begin
                write(4'(a), 32'd1 << k);
                cfg_addr = 4'(a);
                @(negedge clk);
                write(4'(a), ~(32'd1 << k));
                cfg_addr = 4'(a);
                @(negedge clk);
            end
            write(4'(a), 32'd0);
        end
        write(4'd0, MAXW);      read(4'd0, MAXW);
        write(4'd0, MAXW + 1);  read(4'd0, 0);
        write(4'd0, MAXW - 1);  read(4'd0, MAXW - 1);
        write(4'd1, 8191);      read(4'd1, 8191);
        write(4'd1, 8192);      read(4'd1, 0);
        clear(1);
        all_registers;
    endtask

    // The output is closed: the input stops when 128 results are under way. Then a reset.
    task full_output;
        int w, r, c, n, quiet;
        w = (MAXW > 100) ? 100 : MAXW - 3;
        r = 2*R + 127 / w;
        c = 2*R + 127 % w;                          // the token with the 128th result
        clear(1);
        write(4'd0, w);
        write(4'd1, 8191);
        block    = 1;
        in_valid = 1;
        n        = 0;
        quiet    = 0;
        while (quiet < 300) begin
            in_data = {$random(seed_i), 16'h1234};
            #1;
            quiet = in_ready ? 0 : quiet + 1;
            n    += 32'(in_ready);
            tick;
        end
        if (n != r * w + (c + 1 < w ? c + 1 : w)) fail("pixels until a closed output stops the input", n, r * w + (c + 1 < w ? c + 1 : w));
        checks++;
        reset_now(4'd1);
        block = 0;
        repeat (200) tick;
        all_registers;
    endtask

    task no_start(input logic [3:0] a, input logic [31:0] d);   // a size outside its range
        write(4'd0, 5);
        write(4'd1, 5);
        write(a, d);
        read(a, 0);
        read(4'd14, 0);
        in_valid = 1;
        cfg_addr = 4'd14;
        repeat (100) begin
            @(negedge clk);
            if (in_ready !== 1'b0) fail("in_ready without a size", in_ready, 0);
            if (cfg_rdata !== 32'd0) fail("active without a size", cfg_rdata, 0);
        end
        in_valid = 0;
    endtask

    initial begin
        finished = 0;
        errs     = 0;
        load(FILE);
        @(negedge clk);
        clear(1);
        register_bits;
        no_start(4'd0, 0);
        no_start(4'd0, MAXW + 1);
        no_start(4'd0, 32'h10000 + 5);
        no_start(4'd0, 32'h8000_0005);
        no_start(4'd1, 0);
        no_start(4'd1, 8192);
        no_start(4'd1, 32'h10000 + 5);
        no_start(4'd1, 32'h8000_0005);
        full_output;
        clear(1);
        poke = BUMP != 0 && !WAITS;
        play;
        drain;
        if (WAITS) begin
            // gaps, waits; in the first frames a blocked output
            clear(3);
            gap   = 30;
            stall = 30;
            play;
            drain;
            clear(1);
            gap   = 0;
            stall = 80;
            play;
            drain;
            clear(1);
            gap   = 60;
            stall = 0;
            play;
            drain;
        end
        gap   = 0;
        stall = 0;
        if (RESETS) start_edge;
        if (RESETS) reset_sweep;
        if (WAITS) block_test;
        clear(1);                                   // the counters and their upper bits go back to 0
        all_registers;
        $display("  %m: %0d checks, %0d of cfg_rdata, %0d resets, %0d of them in a frame, %0d errors", checks, mon, resets, in_frame, errs);
        $display("  %m: frames begun before the last result had gone %0d, clocks with a pixel waiting in a frame %0d; reset with a pixel %0d, a result %0d, a write %0d, the statistics %0d; clocks compared for %0d frames, first results %0d",
            overlaps, stalls, hit_in, hit_out, hit_we, hit_stat, periods, delays);
        if (checks < CHECKS || mon < 8000) fail("number of checks", checks, CHECKS);
        if (RESETS && (in_frame < 400 || hit_in < 50 || hit_out < 20 || hit_we < 400 || hit_stat < 2)) fail("resets in a frame", in_frame, 400);
        if (RESETS && starts != 30) fail("writes around a start", starts, 30);
        if (WAITS && overlaps < 5) fail("frames begun before the last result had gone", overlaps, 5);
        if (BUMP != 0 && bump != 1) fail("upper bits of the statistics", bump, 1);
        if (TIMES && (periods < 5 || delays < 3)) fail("frames with their clocks compared", periods, 5);
        finished = 1;
    end

    // the upper bits of the statistics: within the last frame the counters are set close to their next carry
    logic poke = 0;
    always @(posedge poke) begin
        wait (left > 0 && left < 100 && m_frames == LASTF - 1 && m_last == 0);
        repeat (20) @(negedge clk);
        dut.acc    = dut.acc + BUMP;
        dut.frames = 32'h7FFF_FFFF;                 // the last pixel must carry into bit 31
        m_frames   = 32'h7FFF_FFFF;
        bump       = 1;
    end

    // the output is closed until the input stops, then opened
    task block_test;
        int n;
        load(FILE);
        clear(1);
        block = 1;
        poke  = BUMP != 0;
        n     = 0;
        fork
            play;
            begin
                while (n < 400) begin
                    @(negedge clk);
                    n = (in_valid && in_ready) ? 0 : n + 1;
                end
                block = 0;
            end
        join
        drain;
    endtask
endmodule
