`timescale 1ns/1ps
// Bench of hdr_tonemap. The vectors come from gen_vectors.py: every result is compared exactly with an integer model that
// takes direct sums over each window; the generator compares that model with the filter in floating point.
//   a  R = 2, 64 columns: 55 frames without waits, then with gaps and a blocking output, a completely blocked output,
//      invalid sizes, the upper bits of the statistics
//   b  R = 1, 16 columns: the smallest parameters; then two frames broken off by a reset in every clock
//   c  the default parameters: 6 frames, two of them 4096 pixels wide
module tb_hdr_tonemap;
    logic clk = 0;
    always #5 clk = !clk;
    logic [2:0] fin;
    int e0, e1, e2;
    tm_bench #(.R(2),  .MAXW(64),   .FILE("small.hex"), .WORDS(40000)) a (.clk, .finished(fin[0]), .errs(e0));
    tm_bench #(.R(1),  .MAXW(16),   .FILE("one.hex"), .WORDS(4000), .RESETS(1)) b (.clk, .finished(fin[1]), .errs(e1));
    tm_bench #(.R(16), .MAXW(4096), .FILE("full.hex"), .WORDS(40000), .DEFAULT(1)) c (.clk, .finished(fin[2]), .errs(e2));
    initial begin
        wait (&fin);
        if (e0 + e1 + e2 == 0) $display("PASS");
        else                   $display("FAIL: %0d errors", e0 + e1 + e2);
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
    parameter bit RESETS = 0,
    parameter bit DEFAULT = 0
) (
    input  logic clk,
    output logic finished,
    output int   errs
);
    logic        rst = 1, cfg_we = 0, in_valid = 0, in_ready, out_valid, out_ready = 0, out_eol, out_eof;
    logic [3:0]  cfg_addr = 0;
    logic [31:0] cfg_wdata = 0, cfg_rdata;
    logic [47:0] in_data = 0;
    logic [29:0] out_data;
    hdr_tonemap #(.R(R), .MAXW(MAXW)) dut (.*);

    int checks = 0;
    task fail(input [8*48-1:0] what, input longint got, input longint want);
        errs = errs + 1;
        if (errs <= 10) $display("ERROR %m %0t: %0s is %h, expected %h", $time, what, got, want);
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
                hash = {hash[26:0], hash[31:27]} ^ {out_eof, out_eol, out_data};
                if (out_eol) begin
                    if (hash !== res[got][31:0]) fail("hash of a line", hash, res[got][31:0]);
                    checks++;
                    got++;
                    hash = 0;
                end
            end
        end
    end

    // ---- driver ----
    int  seed_i = 9;
    int  taken = 0;                                 // pixels of the picture
    task pixel(input logic [47:0] d);
        while (gap != 0 && $unsigned($random(seed_i)) % 100 < gap) @(negedge clk);
        in_valid = 1;
        in_data  = d;
        #1;
        while (!in_ready) begin
            @(negedge clk);
            #1;
        end
        @(negedge clk);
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

    int bump = 0;
    task play;                                      // all words for the driver
        for (int i = 0; i < n_drv; i++)
            case (drv[i][63:60])
                4'd1: write(drv[i][35:32], drv[i][31:0]);
                4'd2: pixel(drv[i][47:0]);
                4'd5: picture(drv[i][59:56], drv[i][55:32], drv[i][31:16], drv[i][15:0]);
                4'd4: begin
                    if (drv[i][35:32] == 4'd10) begin
                        repeat (12) @(negedge clk);     // the last pixel reaches the statistics
                        read(4'd14, 1);                 // its result is still to come
                    end
                    if (bump && i >= n_drv - 4 && drv[i][35:32] == 4'd10)
                        read(4'd10, 32'h8000_0000);
                    else if (bump && i >= n_drv - 4 && drv[i][35:32] == 4'd13)
                        read(4'd13, drv[i][31:0] + 32'hA5);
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
            @(negedge clk);
            n++;
        end
        repeat (150) @(negedge clk);                // and nothing behind it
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
    task reset_sweep;
        logic [31:0] def [16];
        load("reset.hex");
        for (int i = 0; i < 16; i++) def[i] = 0;
        def[2] = 13933; def[3] = 46871; def[4] = 4732; def[5] = 4096; def[6] = 8192; def[7] = 16384; def[8] = 65535; def[9] = 65535;
        for (int b = 0; b < 2; b++)
            for (int d = 0; d < 300; d++) begin
                got   = 0;
                hash  = 0;
                clear(1);
                block = b[0];
                fork : broken_off
                    play;
                    begin
                        repeat (d) @(negedge clk);
                        disable broken_off;
                    end
                join
                in_frame += 32'(dut.run || dut.room != 128);
                // one clock, with a write and a pixel at the ports
                rst       = 1;
                cfg_we    = 1;
                cfg_addr  = 4'(d % 10);
                cfg_wdata = 32'd3;
                in_valid  = 1;
                @(negedge clk);
                cfg_we   = 0;
                in_valid = 0;
                rst      = 0;
                block    = 0;
                got      = 0;
                hash     = 0;
                resets++;
                #1;
                if (in_ready !== 1'b0 || out_valid !== 1'b0) fail("handshake after a reset", {in_ready, out_valid}, 0);
                if (d % 4 == 0) for (int i = 0; i < 15; i++) read(4'(i), def[i]);
                play;
                drain;
            end
    endtask

    task no_start(input logic [3:0] a, input logic [31:0] d);   // a size outside its range
        write(4'd0, 5);
        write(4'd1, 5);
        write(a, d);
        read(a, 0);
        read(4'd14, 0);
        in_valid = 1;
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
        if (DEFAULT) begin
            play;
            drain;
        end else begin
            play;
            drain;
            clear(3);
            no_start(4'd0, 0);
            no_start(4'd0, MAXW + 1);
            no_start(4'd0, 32'h10000 + 5);
            no_start(4'd1, 0);
            no_start(4'd1, 8192);
            no_start(4'd1, 32'h10000 + 5);
            clear(1);
            // gaps, waits; in the first frames a blocked output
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
        if (RESETS) reset_sweep;
        if (!DEFAULT) block_test;
        $display("  %m: %0d checks, %0d resets, %0d of them in a frame, %0d errors", checks, resets, in_frame, errs);
        if (RESETS && in_frame < 400) fail("resets in a frame", in_frame, 400);
        finished = 1;
    end

    // the output is closed: 128 results are held, then the input stops; and the upper bits of the statistics
    task block_test;
        int n;
        load(FILE);
        clear(1);
        block = 1;
        n     = 0;
        fork
            play;
            begin
                while (n < 400) begin
                    @(negedge clk);
                    n = (in_valid && in_ready) ? 0 : n + 1;
                end
                if (dut.room != 0 && MAXW == 64) fail("room", dut.room, 0);
                block = 0;
            end
            if (MAXW == 64) begin
                wait (dut.run && dut.frames == 54 && taken > 100 && taken < 300 && dut.w_q == 64 && dut.h_q == 5);
                @(negedge clk);
                dut.acc    = dut.acc + 40'hA5_0000_0000;
                // The last pixel of this frame must carry into bit 31.
                dut.frames = 32'h7FFF_FFFF;
                bump       = 1;
            end
        join
        drain;
    endtask
endmodule
