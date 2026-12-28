// Self-checking bench for mandelbrot.
// Expected pixels come from vec_<LIMBS>.hex (gen_vectors.py, mandel_model.py). Every pixel of a frame must arrive exactly once with
// the right kind, count and colour, out_last with the last one only, busy until then. Not from the model: the clocks from start
// to the pixel of one-pixel frames, the length of every frame, one pixel per clock where the units are fast enough.
// Passes: full speed; stalls, slow register writes and start pulses that must be ignored; one-clock resets at every offset of
// a short frame, with the output open and with it blocked, each followed at once by the complete frame; writes to every register
// and palette entry in the clock of a reset; palette writes during a frame.
// Last a row and a column of 4096 pixels, whose results are known without the model.
`timescale 1ns/1ps
module tb_core #(parameter int LIMBS = 4, UNITS = 30, SWEEP = 0, HEAVY = 30000) (
    input  logic go,
    output logic done,
    output int   errs, checks
);
    localparam int MAXV = 16384, OVER = UNITS + 14;
    logic        clk = 0, rst = 1, cfg_we = 0, start = 0, busy, out_valid, out_ready = 1, out_last;
    logic [10:0] cfg_addr = 0;
    logic [31:0] cfg_data = 0;
    logic [11:0] out_x, out_y;
    logic [1:0]  out_kind;
    logic [23:0] out_iter, out_rgb;
    mandelbrot #(.LIMBS(LIMBS), .UNITS(UNITS)) dut (.*);
    always begin #5; if (go && !done) clk = !clk; end

    logic [63:0] mem [0:MAXV-1];
    int cyc = 0;
    always @(posedge clk) cyc <= cyc + 1;

    // --- monitor ---
    int   base = 0, xs = 1, ys = 1, npix = 0, got = 0;  // frame under way
    logic active = 0;
    logic seen [0:MAXV-1];
    int   t_start = 0, t_first = 0, t_last = 0, frame = 0;
    int   kinds [0:3];
    int   nheld = 0;
    logic held = 0;
    logic flat = 0;                                     // the palette was filled with one colour while the output was blocked
    localparam logic [23:0] FLAT = 24'h5A3CC3;
    logic [23:0] want;
    logic [75:0] hv;
    wire  [75:0] ov = {out_valid, out_x, out_y, out_kind, out_iter, out_rgb, out_last};
    int   idx;
    localparam int TOP = (26 * LIMBS - 1) / 32;                                   // last word of a coordinate
    localparam logic [127:0] CORNER = 128'h3FF << (26 * LIMBS - 10);              // -1, the corner of the last frame
    localparam logic [23:0] INNER = 24'h0F1E2D;
    localparam int STEP = 26 * LIMBS - 17;              // bit of 1/128 in a coordinate

    task automatic fail(input string s);
        errs = errs + 1;
        if (errs <= 10) $display("LIMBS=%0d UNITS=%0d clock %0d frame %0d pixel %0d: %s", LIMBS, UNITS, cyc, frame, got, s);
    endtask
    task automatic stuck(input string s);
        $display("FAIL LIMBS=%0d UNITS=%0d clock %0d frame %0d: %s, %0d of %0d pixels, %0d errors before", LIMBS, UNITS, cyc, frame, s, got, npix, errs);
        $finish;
    endtask

    always @(posedge clk) begin
        if (rst) begin
            held = 0; active = 0;
        end else begin
            if (out_valid === 1'bx || busy === 1'bx) fail("unknown handshake");
            if (busy !== active) fail($sformatf("busy is %b", busy));
            if (held) begin
                checks = checks + 1; nheld = nheld + 1;
                if (ov !== hv) fail("output changed while stalled");
            end
            held = out_valid && !out_ready; hv = ov;
            if (out_valid && out_ready) begin
                checks = checks + 1;
                idx = int'(out_y) * xs + int'(out_x);
                if (!active) fail("pixel without frame");
                else if (^{out_x, out_y} === 1'bx || int'(out_x) >= xs || int'(out_y) >= ys) fail("pixel outside the frame");
                else begin
                    if (seen[idx]) fail($sformatf("pixel %0d,%0d twice", out_x, out_y));
                    seen[idx] = 1;
                    want = mem[base+idx][23:0];
                    // up to three pixels had read the palette before the output stopped, the first one certainly
                    if (flat && out_kind == 0 && (got >= 3 || got >= 1 && out_rgb === FLAT)) want = FLAT;
                    if ({2'b00, out_kind, out_iter, out_rgb} !== {mem[base+idx][51:24], want})
                        fail($sformatf("pixel %0d,%0d kind %0d count %0d colour %h, expected %0d %0d %h", out_x, out_y, out_kind, out_iter, out_rgb,
                             mem[base+idx][49:48], mem[base+idx][47:24], want));
                    kinds[out_kind] = kinds[out_kind] + 1;
                end
                got = got + 1;
                if (out_last !== (got == npix)) fail("out_last");
                if (got == 1) t_first = cyc;
                t_last = cyc;
                if (got == npix) active = 0;
            end
            if (start && !busy) begin
                active = 1; got = 0; t_start = cyc;
                for (int i = 0; i < npix; i++) seen[i] = 0;
            end
        end
    end

    // --- stimulus ---
    int pstall = 0, pgap = 0;
    always @(posedge clk) out_ready <= #1 (pstall == 0) || int'($urandom_range(99)) >= pstall;

    int nx = 1, ny = 1;                                 // size in the registers
    logic [31:0] regs [32'h20:32'h24];                  // last value written to each
    task automatic write(input logic [63:0] w);
        while (int'($urandom_range(99)) < pgap) begin
            cfg_addr = 11'($urandom); cfg_data = $urandom; @(posedge clk); #1;
        end
        cfg_we = 1; cfg_addr = w[42:32]; cfg_data = w[31:0];
        if (w[42:32] == 11'h21) begin nx = int'(w[11:0]) + 1; ny = int'(w[23:12]) + 1; end
        if (w[42:32] >= 11'h20 && w[42:32] <= 11'h24) regs[int'(w[42:32])] = w[31:0];
        @(posedge clk); #1 cfg_we = 0;
    endtask
    // the complement, then the value itself in the clock of a reset
    task automatic write_rst(input logic [10:0] a, input logic [31:0] d);
        write({21'd0, a, ~d});
        rst = 1; start = 1; write({21'd0, a, d}); rst = 0; start = 0;
    endtask

    int p, pe, total, longest, bad;
    logic [23:0] skip;
    // Runs the frame whose B word is at p and leaves p behind its last pixel. Writes behind B are done while it is drawn.
    task automatic run(input logic writes);
        int w, lim;
        skip = mem[p][23:0]; p++;
        pe = p;
        while (mem[pe][63:60] == 4'hC) pe++;
        base = pe; xs = nx; ys = ny; npix = nx * ny; total = 0; longest = 0;
        for (int i = 0; i < npix; i++) begin
            w = int'(mem[base+i][47:24]) + 1 - int'(skip);
            total += w; if (w > longest) longest = w;
            if (mem[base+i][63:60] != 4'hE) stuck("vector file damaged");
        end
        // the first write comes in the clock of start and already belongs to the next frame
        start = 1;
        if (writes && p < base) begin write(mem[p]); p++; end else begin @(posedge clk); #1; end
        start = 0;
        fork
            if (writes) while (p < base) begin write(mem[p]); p++; end
            if (skip != 0) begin
                while (!(dut.g_unit[0].u_iter.v[0] === 1 && dut.g_unit[0].u_iter.n[0] === 24'd3)) begin @(posedge clk); #1; end
                force dut.g_unit[0].u_iter.n[0] = skip + 24'd3;
                @(posedge clk); #1 release dut.g_unit[0].u_iter.n[0];
            end
        join
        w = 0; lim = (9 * total + 40 * npix + 2000) * (pstall == 0 ? 1 : 30);
        while (active && w < lim) begin
            start = (pstall != 0) && $urandom_range(3) == 0; // must be ignored, also in the clock of the last pixel
            @(posedge clk); #1 w++;
        end
        start = 0;
        if (active) stuck("frame does not end");
        checks = checks + 1; bad = 0;
        for (int i = 0; i < npix; i++) if (!seen[i]) bad++;
        if (bad != 0 || got != npix) fail($sformatf("%0d pixels missing", bad));
        p = base + npix;
    endtask

    int n = 0, body, q, ones = 0, fast = 0, share;
    logic [31:0] ln;
    string file;
    initial begin
        done = 0; errs = 0; checks = 0;
        for (int i = 0; i < 4; i++) kinds[i] = 0;
        for (int i = 0; i < MAXV; i++) mem[i] = '0;
        wait (go);
        file = $sformatf("vec_%0d.hex", LIMBS);
        $readmemh(file, mem);
        while (n < MAXV && mem[n][63:60] >= 4'hB && mem[n][63:60] != 4'hD) n++;
        if (n < 1000 || n > MAXV - 5000 || mem[n] !== {4'hD, 60'(n)}) stuck("vector file damaged");  // ends with D and the count
        @(posedge clk); #1 rst = 0;
        for (int pass = 0; pass < 2; pass++) begin
            pstall = 0; pgap = pass == 0 ? 0 : 30; frame = 0; p = 0;
            while (p < n) begin
                if (mem[p][63:60] == 4'hC) begin write(mem[p]); p++; end
                else begin
                    if (pass == 1) pstall = (frame % 3 == 0) ? 95 : (frame % 3 == 1) ? 50 : 10;
                    run(1'b1);
                    if (pass == 0) begin
                        // clocks: exact for one pixel, a limit for the others
                        checks = checks + 1;
                        if (npix == 1) begin
                            ones++;
                            if (t_last - t_start != 9 * total + OVER)
                                fail($sformatf("%0d clocks for %0d iterations, expected %0d", t_last - t_start, total, 9 * total + OVER));
                        end
                        q = total / UNITS + 9 * longest + npix / 8 + 2 * OVER + (npix * 9) / UNITS;
                        // pixels enter one per clock and the last one still needs its own time, and nine clocks more
                        // if it finds the result register of its unit occupied
                        if (npix - 1 + 9 * (longest + 1) + OVER > q) q = npix - 1 + 9 * (longest + 1) + OVER;
                        if (t_last - t_start > q) fail($sformatf("frame of %0d pixels, %0d iterations took %0d clocks, limit %0d", npix, total, t_last - t_start, q));
                        if (UNITS >= 30 && npix >= 200 && longest <= 4) begin
                            fast++;
                            if (t_last - t_first > npix + 8) fail($sformatf("%0d clocks for %0d quick pixels", t_last - t_first + 1, npix));
                        end
                    end
                    frame++;
                    if (pass == 1 && p < n && mem[p][63:60] == 4'hB) begin
                        // frames too long to be repeated with stalls
                        share = 0;
                        for (int i = p + 1; i < n && mem[i][63:60] != 4'hB; i++) if (mem[i][63:60] == 4'hE) share += int'(mem[i][47:24]) - int'(mem[p][23:0]);
                        if (share > HEAVY) begin
                            p++;
                            while (p < n && mem[p][63:60] != 4'hE) begin write(mem[p]); p++; end
                            while (p < n && mem[p][63:60] == 4'hE) p++;
                            frame++;
                        end
                    end
                end
            end
        end
        // one-clock resets in the last frame, which stays configured; the palette is left as it is too
        pgap = 0;
        body = base - 1;
        for (int blocked = 0; blocked < 2; blocked++) for (int off = 0; off < SWEEP; off++) begin
            p = body; frame = 1000 * (blocked + 1) + off;
            pstall = blocked ? 100 : 0;
            @(posedge clk); #1;
            start = 1; @(posedge clk); #1 start = 0;
            repeat (off) @(posedge clk);
            #1 rst = 1; start = 1; pstall = 0; @(posedge clk); #1 rst = 0; start = 0;    // this start is ignored
            run(1'b0);
        end
        // registers and palette are not touched by rst and take writes in its clock: every register here, the palette below
        frame = 2998; p = body; pstall = 0;
        for (int i = 'h20; i <= 'h24; i++) write_rst(11'(i), regs[i]);
        run(1'b0);
        // the corner is wrong until a write in the clock of a reset, in which start is high as well; the frame starts in the next clock
        frame = 2999; p = body; pstall = 0;
        write({21'd0, 11'(TOP), 32'd0});
        rst = 1; start = 1; cfg_we = 1; cfg_addr = 11'(TOP); cfg_data = CORNER[32*TOP +: 32]; @(posedge clk); #1 rst = 0; start = 0; cfg_we = 0;
        run(1'b0);
        // palette writes during a frame, while the output is blocked
        p = body; frame = 3000; pstall = 100;
        @(posedge clk); #1;
        fork
            run(1'b0);
            begin
                repeat (400) @(posedge clk);
                for (int i = 0; i < 1024; i++) begin #1 cfg_we = 1; cfg_addr = 11'(1024 + i); cfg_data = {8'd0, FLAT}; @(posedge clk); end
                #1 cfg_we = 0; flat = 1; pstall = 0;
            end
        join
        // longest row, longest column: Julia set, limit 0, |z| = 0, 1/128, 2/128 ... reaches 16 at pixel 2048. The palette still has one colour.
        pstall = 0; frame = 4000;
        for (int i = 0; i < 1024; i++) write_rst(11'(1024 + i), {8'd0, FLAT});
        for (int r = 0; r < 6; r++) for (int k = 0; k < 4; k++)
            write({21'd0, 11'(4 * r + k), ((r == 2 || r == 4) && k == STEP / 32) ? 32'd1 << (STEP % 32) : 32'd0});
        write({21'd0, 11'h20, 32'd0});
        write({21'd0, 11'h24, 8'd1, INNER});
        mem[n+1] = {4'hB, 60'd0};
        for (int i = 0; i < 4096; i++) mem[n+2+i] = (i < 2048) ? {4'hE, 10'd0, 2'd1, 24'd0, INNER} : {4'hE, 10'd0, 2'd0, 24'd0, FLAT};
        for (int i = 0; i < 2; i++) begin
            write({21'd0, 11'h21, 8'd0, (i == 0) ? 24'h000FFF : 24'hFFF000});
            p = n + 1; frame = 4000 + i;
            run(1'b0);
            if (UNITS >= 30 && t_last - t_first > npix + 8) fail($sformatf("%0d clocks for %0d quick pixels", t_last - t_first + 1, npix));
        end
        repeat (200) @(posedge clk);
        #1;
        if (ones < 5 || nheld < 100 || kinds[0] < 100 || kinds[1] < 100 || kinds[2] < 100 || (UNITS >= 30 && fast == 0)) fail("coverage");
        $display("LIMBS=%0d UNITS=%0d: %0d words, %0d checks, %0d errors, escaped %0d, limit %0d, cycle %0d, clock %0d",
                 LIMBS, UNITS, n, checks, errs, kinds[0], kinds[1], kinds[2], cyc);
        done = 1;
    end
endmodule

module tb_mandelbrot;
    localparam int K = 3;
    logic [K:0] go = 1;
    logic [K-1:0] done;
    int errs [K], checks [K];
    int e, c;
    tb_core #(.LIMBS(2), .UNITS(2), .SWEEP(170)) a (.go(go[0]), .done(done[0]), .errs(errs[0]), .checks(checks[0]));
    tb_core #(.LIMBS(3), .UNITS(5), .SWEEP(110)) b (.go(go[1]), .done(done[1]), .errs(errs[1]), .checks(checks[1]));
    tb_core #(.LIMBS(4), .UNITS(30), .SWEEP(10)) d (.go(go[2]), .done(done[2]), .errs(errs[2]), .checks(checks[2]));
    always @(done) for (int i = 0; i < K; i++) if (done[i]) go[i+1] = 1;
    initial begin
        #100ms;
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
