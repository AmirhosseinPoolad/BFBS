// =============================================================================
// tb_demo_mandelbrot.sv
// Self-contained RTL deep-zoom demo for mandelbrot (Dendrite Spiral -> Minibrot).
//
// Instantiates the unmodified `mandelbrot` RTL (LIMBS=2 -> 52-bit signed fixed
// point with 42 fractional bits, UNITS=4 parallel 9-stage iteration pipelines,
// Brent cycle detection, and hardware smooth-iteration 1024-entry interpolated
// palette engine).
//
// Renders a 16-frame 64x64 smooth logarithmic zoom from the full Mandelbrot
// overview (frame 0, span=3.0) into the upper dendrite spiral and self-similar
// embedded mini-Mandelbrot at (-0.1528 + 1.0397i, frame 15, ~406x magnification).
//
// Writes native 64x64 24-bit BMPs into cwd: mandel_frame_00.bmp .. mandel_frame_15.bmp.
// Supports parallel single-frame execution via +FRAME=<k> +N_FRAMES=<N>
// (default FRAME=0, N_FRAMES=16; pass +ALL=1 to render all frames sequentially).
//
// Usage (from repo root):
//   iverilog -g2012 -o /tmp/demo_mandel.vvp \
//     benchmarks/mandelbrot/tb_demo_mandelbrot.sv \
//     benchmarks/mandelbrot/mandelbrot.sv
//   mkdir -p demos/mandelbrot
//   (cd demos/mandelbrot && seq 0 15 | xargs -P 8 -I{} vvp -n /tmp/demo_mandel.vvp +FRAME={} +N_FRAMES=16)
// =============================================================================
`timescale 1ns/1ps

module tb_demo_mandelbrot;
    localparam int  LIMBS = 2;
    localparam int  UNITS = 4;
    localparam int  W     = 26 * LIMBS;   // 52 bits (10 int, 42 frac)
    localparam int  IMG_W = 64;
    localparam int  IMG_H = 64;
    localparam int  NPIX  = IMG_W * IMG_H;
    localparam real PI    = 3.14159265358979323846;

    // Upper dendrite spiral -> self-similar embedded mini-Mandelbrot
    localparam real TARGET_X = -0.1528;
    localparam real TARGET_Y =  1.0397;
    localparam real START_X  = -0.6000;
    localparam real START_Y  =  0.0000;

    logic        clk = 1'b0;
    logic        rst = 1'b1;
    logic        cfg_we = 1'b0;
    logic [10:0] cfg_addr = 11'd0;
    logic [31:0] cfg_data = 32'd0;
    logic        start = 1'b0;
    logic        busy;
    logic        out_valid;
    logic        out_ready = 1'b1;
    logic [11:0] out_x, out_y;
    logic [1:0]  out_kind;
    logic [23:0] out_iter, out_rgb;
    logic        out_last;

    mandelbrot #(
        .LIMBS(LIMBS),
        .UNITS(UNITS)
    ) dut (
        .clk       (clk),
        .rst       (rst),
        .cfg_we    (cfg_we),
        .cfg_addr  (cfg_addr),
        .cfg_data  (cfg_data),
        .start     (start),
        .busy      (busy),
        .out_valid (out_valid),
        .out_ready (out_ready),
        .out_x     (out_x),
        .out_y     (out_y),
        .out_kind  (out_kind),
        .out_iter  (out_iter),
        .out_rgb   (out_rgb),
        .out_last  (out_last)
    );

    always #5 clk = ~clk;

    // Framebuffer collected directly from RTL out_x / out_y / out_rgb
    logic [7:0] fb_r [0:NPIX-1];
    logic [7:0] fb_g [0:NPIX-1];
    logic [7:0] fb_b [0:NPIX-1];
    logic       seen [0:NPIX-1];

    // Convert IEEE double to signed 52-bit fixed point with FR = 42 fraction bits
    function automatic logic [W-1:0] real_to_fp(input real val);
        real    mag, rem;
        integer w1, w0h, w0l;
        logic [W-1:0] u;
        logic neg;
        begin
            neg = (val < 0.0);
            mag = neg ? -val : val;
            w1  = $rtoi($floor(mag * 1024.0));
            rem = mag * 1024.0 - $itor(w1);
            w0h = $rtoi($floor(rem * 65536.0));
            rem = rem * 65536.0 - $itor(w0h);
            w0l = $rtoi($floor(rem * 65536.0 + 0.5));
            u   = (W'(w1) << 32) + (W'(w0h) << 16) + W'(w0l);
            real_to_fp = neg ? ((~u) + W'(1)) : u;
        end
    endfunction

    task automatic cfg_write(input logic [10:0] addr, input logic [31:0] data);
        begin
            @(negedge clk);
            cfg_we   = 1'b1;
            cfg_addr = addr;
            cfg_data = data;
            @(posedge clk);
            @(negedge clk);
            cfg_we   = 1'b0;
        end
    endtask

    task automatic write_coord(input int reg_idx, input real val);
        logic [W-1:0] fp;
        begin
            fp = real_to_fp(val);
            cfg_write(11'(4 * reg_idx + 0), fp[31:0]);
            cfg_write(11'(4 * reg_idx + 1), {12'd0, fp[51:32]});
        end
    endtask

    // Load 1024-entry cyclic Cosmic-Inferno palette into hardware palette RAM (0x400..0x7FF)
    task automatic load_palette;
        real stops_r [0:8];
        real stops_g [0:8];
        real stops_b [0:8];
        real t, frac, s, rr, gg, bb;
        int  seg, ri, gi, bi;
        begin
            stops_r[0] =   8.0; stops_g[0] =  10.0; stops_b[0] =  38.0; // midnight indigo
            stops_r[1] =  20.0; stops_g[1] =  68.0; stops_b[1] = 175.0; // cobalt blue
            stops_r[2] =  28.0; stops_g[2] = 185.0; stops_b[2] = 225.0; // electric cyan
            stops_r[3] = 252.0; stops_g[3] = 236.0; stops_b[3] = 160.0; // luminous gold
            stops_r[4] = 248.0; stops_g[4] = 132.0; stops_b[4] =  24.0; // molten amber
            stops_r[5] = 205.0; stops_g[5] =  26.0; stops_b[5] =  68.0; // fiery crimson
            stops_r[6] = 132.0; stops_g[6] =  18.0; stops_b[6] = 152.0; // cosmic violet
            stops_r[7] =  44.0; stops_g[7] =  14.0; stops_b[7] =  96.0; // deep nebula
            stops_r[8] =   8.0; stops_g[8] =  10.0; stops_b[8] =  38.0; // seamless wrap

            for (int i = 0; i < 1024; i++) begin
                t    = ($itor(i) / 1024.0) * 8.0;
                seg  = $rtoi($floor(t));
                if (seg >= 8) seg = 7;
                frac = t - $itor(seg);
                s    = 0.5 - 0.5 * $cos(PI * frac);
                rr   = stops_r[seg] + (stops_r[seg+1] - stops_r[seg]) * s;
                gg   = stops_g[seg] + (stops_g[seg+1] - stops_g[seg]) * s;
                bb   = stops_b[seg] + (stops_b[seg+1] - stops_b[seg]) * s;
                ri   = $rtoi(rr + 0.5);
                gi   = $rtoi(gg + 0.5);
                bi   = $rtoi(bb + 0.5);
                if (ri < 0) ri = 0; if (ri > 255) ri = 255;
                if (gi < 0) gi = 0; if (gi > 255) gi = 255;
                if (bi < 0) bi = 0; if (bi > 255) bi = 255;
                cfg_write(11'h400 + 11'(i), {8'd0, ri[7:0], gi[7:0], bi[7:0]});
            end
        end
    endtask

    task automatic write_le16(input int fd_h, input logic [15:0] val);
        $fwrite(fd_h, "%c%c", val[7:0], val[15:8]);
    endtask

    task automatic write_le32(input int fd_h, input logic [31:0] val);
        $fwrite(fd_h, "%c%c%c%c", val[7:0], val[15:8], val[23:16], val[31:24]);
    endtask

    task automatic write_bmp(input string fname);
        int fd, y, x, img_bytes;
        begin
            img_bytes = IMG_W * IMG_H * 3;
            fd = $fopen(fname, "wb");
            if (fd == 0) begin
                $display("FAIL: cannot open %0s for write", fname);
                $finish;
            end
            $fwrite(fd, "BM");
            write_le32(fd, 32'd54 + 32'(img_bytes));
            write_le16(fd, 16'd0);
            write_le16(fd, 16'd0);
            write_le32(fd, 32'd54);
            write_le32(fd, 32'd40);
            write_le32(fd, 32'(IMG_W));
            write_le32(fd, 32'(IMG_H));
            write_le16(fd, 16'd1);
            write_le16(fd, 16'd24);
            write_le32(fd, 32'd0);
            write_le32(fd, 32'(img_bytes));
            write_le32(fd, 32'd2835);
            write_le32(fd, 32'd2835);
            write_le32(fd, 32'd0);
            write_le32(fd, 32'd0);
            for (y = IMG_H - 1; y >= 0; y = y - 1) begin
                for (x = 0; x < IMG_W; x = x + 1) begin
                    $fwrite(fd, "%c%c%c", fb_b[y*IMG_W + x], fb_g[y*IMG_W + x], fb_r[y*IMG_W + x]);
                end
            end
            $fclose(fd);
        end
    endtask

    int     single_frame, n_frames, render_all, f_start, f_end, f;
    int     cycles, got_pix, n_esc, n_lim, n_cyc, max_it_seen, lim_val;
    longint sum_iter;
    real    ratio, span, w_blend, cx, cy, step, corner_x, corner_y;
    int     pal_off, pal_dens;
    string  fname;

    initial begin
        if (!$value$plusargs("N_FRAMES=%d", n_frames)) n_frames = 16;
        if (!$value$plusargs("ALL=%d", render_all))    render_all = 0;
        if ($value$plusargs("FRAME=%d", single_frame)) begin
            f_start = single_frame;
            f_end   = single_frame;
        end else if (render_all) begin
            f_start = 0;
            f_end   = n_frames - 1;
        end else begin
            f_start = 0;
            f_end   = 0;
        end

        rst = 1'b1;
        repeat (5) @(posedge clk);
        @(negedge clk);
        rst = 1'b0;
        repeat (2) @(posedge clk);

        load_palette();

        cfg_write(11'h021, {8'd0, 12'(IMG_H - 1), 12'(IMG_W - 1)});
        cfg_write(11'h024, {7'd0, 1'b0, 24'h050310}); // Mandelbrot mode, deep obsidian interior

        for (f = f_start; f <= f_end; f = f + 1) begin
            ratio    = 0.67 ** f;
            span     = 3.0 * ratio;
            w_blend  = ratio * ratio;
            cx       = START_X * w_blend + TARGET_X * (1.0 - w_blend);
            cy       = START_Y * w_blend + TARGET_Y * (1.0 - w_blend);
            step     = span / $itor(IMG_W);
            corner_x = cx - 0.5 * step * $itor(IMG_W - 1);
            corner_y = cy + 0.5 * step * $itor(IMG_H - 1);

            lim_val  = 32 + 2 * f;            // 32 at overview -> 62 at 406x minibrot zoom
            pal_off  = (f * 32) & 1023;
            pal_dens = 16'hF800;              // 15.5 palette entries per smooth iteration

            write_coord(0, corner_x);
            write_coord(1, corner_y);
            write_coord(2, step);
            write_coord(3, 0.0);
            write_coord(4, 0.0);
            write_coord(5, -step);
            cfg_write(11'h020, 32'(lim_val));
            cfg_write(11'h022, {14'd0, pal_off[9:0], 8'd0});
            cfg_write(11'h023, {16'd0, pal_dens[15:0]});

            for (int i = 0; i < NPIX; i++) begin
                seen[i] = 1'b0;
                fb_r[i] = 8'd0; fb_g[i] = 8'd0; fb_b[i] = 8'd0;
            end

            @(negedge clk);
            start = 1'b1;
            @(posedge clk);
            @(negedge clk);
            start = 1'b0;

            cycles      = 0;
            got_pix     = 0;
            n_esc       = 0;
            n_lim       = 0;
            n_cyc       = 0;
            sum_iter    = 0;
            max_it_seen = 0;

            while (got_pix < NPIX && cycles < 500000) begin
                @(posedge clk);
                cycles = cycles + 1;
                if (out_valid && out_ready) begin
                    int idx;
                    idx = int'(out_y) * IMG_W + int'(out_x);
                    if (idx < 0 || idx >= NPIX || seen[idx]) begin
                        $display("FAIL frame %0d: invalid/duplicate pixel (%0d,%0d)", f, out_x, out_y);
                        $finish;
                    end
                    seen[idx] = 1'b1;
                    fb_r[idx] = out_rgb[23:16];
                    fb_g[idx] = out_rgb[15:8];
                    fb_b[idx] = out_rgb[7:0];
                    got_pix   = got_pix + 1;
                    sum_iter  = sum_iter + longint'(out_iter);
                    if (int'(out_iter) > max_it_seen) max_it_seen = int'(out_iter);
                    if (out_kind == 2'd0)      n_esc = n_esc + 1;
                    else if (out_kind == 2'd1) n_lim = n_lim + 1;
                    else                       n_cyc = n_cyc + 1;
                    if (out_last !== (got_pix == NPIX)) begin
                        $display("FAIL frame %0d: out_last mismatch at pix %0d", f, got_pix);
                        $finish;
                    end
                end
            end

            if (got_pix != NPIX) begin
                $display("FAIL frame %0d: timeout with %0d/%0d pixels", f, got_pix, NPIX);
                $finish;
            end

            fname = $sformatf("mandel_frame_%02d.bmp", f);
            write_bmp(fname);
            $display("Mandelbrot frame %02d/%02d: span=%9.3e mag=%6.1fx lim=%2d cyc=%5d esc=%4d lim_in=%4d cyc_in=%3d avg_it=%4.1f max_it=%2d -> %0s",
                     f, n_frames, span, 3.0 / span, lim_val, cycles, n_esc, n_lim, n_cyc,
                     $itor(sum_iter) / $itor(NPIX), max_it_seen, fname);
        end

        $display("PASS: Mandelbrot RTL zoom demo complete");
        $finish;
    end
endmodule
