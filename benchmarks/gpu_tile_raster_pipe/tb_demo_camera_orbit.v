// =============================================================================
// tb_demo_camera_orbit.v
// GPU-only moving-camera 3D animation demo for gpu_tile_raster_pipe (64x64).
// Renders a static 3D architectural diorama (textured central cube, floating
// golden octahedron crystal, coral pillar, cyan obelisk, and checkerboard
// floor — 42 triangles total) while smoothly orbiting the perspective camera
// 360 deg around the scene with a gentle vertical elevation wave.
//
// Writes native 64x64 24-bit BMPs: orbit_frame_00.bmp .. orbit_frame_15.bmp.
// Supports parallel single-frame execution via +FRAME=<id> and +N_FRAMES=<N>
// (default 16), or renders all frames sequentially if +FRAME is omitted.
//
// Usage (from repo root):
//   iverilog -g2005 -o /tmp/demo_gpu_orbit.vvp \
//     benchmarks/gpu_tile_raster_pipe/tb_demo_camera_orbit.v \
//     benchmarks/gpu_tile_raster_pipe/gpu_tile_raster_pipe.v
//   mkdir -p demos/gpu_camera_orbit
//   (cd demos/gpu_camera_orbit && seq 0 15 | xargs -P 8 -I{} vvp -n /tmp/demo_gpu_orbit.vvp +FRAME={} +N_FRAMES=16)
// =============================================================================
`timescale 1ns/1ps

module tb_demo_camera_orbit;
    localparam real PI = 3.14159265358979323846;

    reg         clk;
    reg         rst_n;
    reg         cfg_wr;
    reg  [2:0]  cfg_sel;
    reg  [11:0] cfg_addr;
    reg  [31:0] cfg_wdata;
    reg         frame_start;
    reg  [6:0]  tri_count;

    wire        frame_busy;
    wire        frame_done;
    wire [6:0]  tris_culled;
    wire [15:0] pixels_shaded;
    wire [15:0] early_z_rejected;

    reg         rd_en;
    reg  [5:0]  rd_x, rd_y;
    wire [7:0]  rd_r, rd_g, rd_b;
    wire        rd_valid;

    gpu_tile_raster_pipe dut (
        .clk              (clk),
        .rst_n            (rst_n),
        .cfg_wr           (cfg_wr),
        .cfg_sel          (cfg_sel),
        .cfg_addr         (cfg_addr),
        .cfg_wdata        (cfg_wdata),
        .frame_start      (frame_start),
        .tri_count        (tri_count),
        .frame_busy       (frame_busy),
        .frame_done       (frame_done),
        .tris_culled      (tris_culled),
        .pixels_shaded    (pixels_shaded),
        .early_z_rejected (early_z_rejected),
        .rd_en            (rd_en),
        .rd_x             (rd_x),
        .rd_y             (rd_y),
        .rd_r             (rd_r),
        .rd_g             (rd_g),
        .rd_b             (rd_b),
        .rd_valid         (rd_valid)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    task write_cfg;
        input [2:0]  sel;
        input [11:0] addr;
        input [31:0] data;
        begin
            @(negedge clk);
            cfg_wr = 1'b1; cfg_sel = sel; cfg_addr = addr; cfg_wdata = data;
            @(posedge clk);
            @(negedge clk);
            cfg_wr = 1'b0;
        end
    endtask

    function [15:0] to_q412;
        input real val;
        integer iv;
        begin
            if (val >= 0.0) iv = $rtoi(val * 4096.0 + 0.5);
            else            iv = -$rtoi((-val) * 4096.0 + 0.5);
            to_q412 = iv[15:0];
        end
    endfunction

    function [15:0] to_q88;
        input real val;
        integer iv;
        begin
            if (val >= 0.0) iv = $rtoi(val * 256.0 + 0.5);
            else            iv = -$rtoi((-val) * 256.0 + 0.5);
            to_q88 = iv[15:0];
        end
    endfunction

    task set_vertex;
        input integer tid, vid;
        input real x, y, z, nx, ny, nz, u, v, vr, vg, vb;
        reg [4:0]  wbase;
        reg [15:0] qx, qy, qz, qnx, qny, qnz, qu, qv, qvr, qvg, qvb;
        begin
            wbase = vid * 6;
            qx = to_q412(x);  qy = to_q412(y);  qz = to_q412(z);
            qnx = to_q412(nx); qny = to_q412(ny); qnz = to_q412(nz);
            qu = to_q88(u);   qv = to_q88(v);
            qvr = to_q412(vr); qvg = to_q412(vg); qvb = to_q412(vb);
            write_cfg(3'd2, {1'b0, tid[5:0], wbase + 5'd0}, {qy,  qx});
            write_cfg(3'd2, {1'b0, tid[5:0], wbase + 5'd1}, {qnx, qz});
            write_cfg(3'd2, {1'b0, tid[5:0], wbase + 5'd2}, {qnz, qny});
            write_cfg(3'd2, {1'b0, tid[5:0], wbase + 5'd3}, {qv,  qu});
            write_cfg(3'd2, {1'b0, tid[5:0], wbase + 5'd4}, {qvg, qvr});
            write_cfg(3'd2, {1'b0, tid[5:0], wbase + 5'd5}, {16'd0, qvb});
        end
    endtask

    task set_tri_flags;
        input integer tid;
        input [1:0] blend_mode; input z_write_en; input [7:0] alpha;
        input [2:0] depth_func; input [7:0] stencil_ref; input stencil_en;
        input [1:0] shininess_sel; input [1:0] tex_mode; input tex_en; input cull_en;
        reg [31:0] fw;
        begin
            fw = {3'b000, blend_mode, z_write_en, alpha, depth_func,
                  stencil_ref, stencil_en, shininess_sel, tex_mode, tex_en, cull_en};
            write_cfg(3'd2, {1'b0, tid[5:0], 5'd18}, fw);
        end
    endtask

    task set_light;
        input integer lid, en;
        input real lx, ly, lz, hx, hy, hz, ldr, ldg, ldb, lsr, lsg, lsb;
        reg [11:0] base;
        begin
            base = 12'h040 + (lid << 4);
            write_cfg(3'd0, base + 12'd0, {15'd0, en[0], to_q412(lx)});
            write_cfg(3'd0, base + 12'd1, {to_q412(lz), to_q412(ly)});
            write_cfg(3'd0, base + 12'd2, {to_q412(hy), to_q412(hx)});
            write_cfg(3'd0, base + 12'd3, {16'd0, to_q412(hz)});
            write_cfg(3'd0, base + 12'd4, {to_q412(ldg), to_q412(ldr)});
            write_cfg(3'd0, base + 12'd5, {to_q412(lsr), to_q412(ldb)});
            write_cfg(3'd0, base + 12'd6, {to_q412(lsb), to_q412(lsg)});
        end
    endtask

    integer cur_tid;

    task emit_tri_auto_n;
        input real x0, y0, z0, x1, y1, z1, x2, y2, z2;
        input real u0, v0, u1, v1, u2, v2;
        input real cr, cg, cb;
        input tex_en;
        real ex1, ey1, ez1, ex2, ey2, ez2, nx, ny, nz, nlen;
        begin
            ex1 = x1 - x0; ey1 = y1 - y0; ez1 = z1 - z0;
            ex2 = x2 - x0; ey2 = y2 - y0; ez2 = z2 - z0;
            nx  = ey1 * ez2 - ez1 * ey2;
            ny  = ez1 * ex2 - ex1 * ez2;
            nz  = ex1 * ey2 - ey1 * ex2;
            nlen = $sqrt(nx*nx + ny*ny + nz*nz);
            if (nlen > 1e-6) begin
                nx = nx / nlen; ny = ny / nlen; nz = nz / nlen;
            end else begin
                nx = 0.0; ny = 1.0; nz = 0.0;
            end
            set_vertex(cur_tid, 0, x0, y0, z0, nx, ny, nz, u0, v0, cr, cg, cb);
            set_vertex(cur_tid, 1, x1, y1, z1, nx, ny, nz, u1, v1, cr, cg, cb);
            set_vertex(cur_tid, 2, x2, y2, z2, nx, ny, nz, u2, v2, cr, cg, cb);
            set_tri_flags(cur_tid, 2'd0, 1'b1, 8'd255, 3'd1, 8'd0, 1'b0, 2'd3, 2'd0, tex_en, 1'b1);
            cur_tid = cur_tid + 1;
        end
    endtask

    task add_quad;
        input real x0, y0, z0, x1, y1, z1, x2, y2, z2, x3, y3, z3;
        input real cr, cg, cb;
        input tex_en;
        begin
            emit_tri_auto_n(x0, y0, z0, x1, y1, z1, x2, y2, z2,  0.0,  0.0, 31.0,  0.0, 31.0, 31.0, cr, cg, cb, tex_en);
            emit_tri_auto_n(x0, y0, z0, x2, y2, z2, x3, y3, z3,  0.0,  0.0, 31.0, 31.0,  0.0, 31.0, cr, cg, cb, tex_en);
        end
    endtask

    task add_box;
        input real x0, y0, z0, x1, y1, z1;
        input real cr, cg, cb;
        input tex_en;
        input include_bottom;
        begin
            // Front (+Z), Back (-Z), Right (+X), Left (-X), Top (+Y), optional Bottom (-Y)
            add_quad(x0, y0, z1,  x1, y0, z1,  x1, y1, z1,  x0, y1, z1,  cr, cg, cb, tex_en);
            add_quad(x1, y0, z0,  x0, y0, z0,  x0, y1, z0,  x1, y1, z0,  cr, cg, cb, tex_en);
            add_quad(x1, y0, z1,  x1, y0, z0,  x1, y1, z0,  x1, y1, z1,  cr, cg, cb, tex_en);
            add_quad(x0, y0, z0,  x0, y0, z1,  x0, y1, z1,  x0, y1, z0,  cr, cg, cb, tex_en);
            add_quad(x0, y1, z1,  x1, y1, z1,  x1, y1, z0,  x0, y1, z0,  cr, cg, cb, tex_en);
            if (include_bottom)
                add_quad(x0, y0, z0,  x1, y0, z0,  x1, y0, z1,  x0, y0, z1,  cr, cg, cb, tex_en);
        end
    endtask

    task write_le16;
        input integer fd_h;
        input [15:0] val;
        begin
            $fwrite(fd_h, "%c%c", val[7:0], val[15:8]);
        end
    endtask

    task write_le32;
        input integer fd_h;
        input [31:0] val;
        begin
            $fwrite(fd_h, "%c%c%c%c", val[7:0], val[15:8], val[23:16], val[31:24]);
        end
    endtask

    real m[0:15], nm[0:8];
    reg [7:0] fb_r [0:4095], fb_g [0:4095], fb_b [0:4095];
    integer single_frame, n_frames, f_start, f_end, f;
    integer i, x, y, r_val, g_val, b_val, fd, cycles;
    real phase, cam_yaw, cam_pitch, cy, sy, cx, sx, s;
    real ox, oy, oz, orad, oh;
    reg [8*32-1:0] fname;

    initial begin
        if (!$value$plusargs("N_FRAMES=%d", n_frames)) n_frames = 16;
        if ($value$plusargs("FRAME=%d", single_frame)) begin
            f_start = single_frame;
            f_end   = single_frame;
        end else begin
            f_start = 0;
            f_end   = n_frames - 1;
        end

        rst_n = 1'b0; cfg_wr = 1'b0; cfg_sel = 3'd0; cfg_addr = 12'd0; cfg_wdata = 32'd0;
        frame_start = 1'b0; tri_count = 7'd0; rd_en = 1'b0; rd_x = 6'd0; rd_y = 6'd0;
        repeat (6) @(posedge clk);
        @(negedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);

        // ---------------------------------------------------------------------
        // 1. Configure static scene lighting, fog, tone mapping & 32x32 texture
        // ---------------------------------------------------------------------
        write_cfg(3'd0, 12'h020, {8'd0, 8'd16, 8'd24, 8'd46}); // deep dusk sky
        write_cfg(3'd0, 12'h021, {16'd0, to_q412(0.15)});
        write_cfg(3'd0, 12'h022, {16'd0, to_q412(0.17)});
        write_cfg(3'd0, 12'h023, {16'd0, to_q412(0.24)});
        write_cfg(3'd0, 12'h024, {to_q412(0.08), to_q412(0.92)});
        write_cfg(3'd0, 12'h025, {16'd4500, 16'd34000});
        write_cfg(3'd0, 12'h026, {to_q412(0.14), to_q412(0.09)});
        write_cfg(3'd0, 12'h027, {14'd0, 1'b1, 1'b1, to_q412(0.25)});

        set_light(0, 1,  0.55,  0.65, 0.52,  0.31,  0.37, 0.87,  1.15, 0.95, 0.72,  1.25, 1.08, 0.82);
        set_light(1, 1, -0.70,  0.25, 0.67, -0.38,  0.14, 0.91,  0.30, 0.68, 0.98,  0.42, 0.78, 1.00);
        set_light(2, 1,  0.10, -0.75, 0.65,  0.05, -0.41, 0.91,  0.55, 0.22, 0.48,  0.45, 0.25, 0.45);
        set_light(3, 1,  0.00,  0.35, 0.94,  0.00,  0.18, 0.98,  0.36, 0.36, 0.42,  0.85, 0.85, 0.92);

        // 32x32 architectural tile texture
        for (y = 0; y < 32; y = y + 1) begin
            for (x = 0; x < 32; x = x + 1) begin
                if (x == 0 || x == 31 || y == 0 || y == 31) begin
                    r_val = 235; g_val = 225; b_val = 205;
                end else if (((x >> 3) ^ (y >> 3)) & 1) begin
                    r_val = 68  + x * 4;
                    g_val = 125 + y * 3;
                    b_val = 225 - x * 2;
                end else begin
                    r_val = 235 - y * 2;
                    g_val = 158 + x * 2;
                    b_val = 95  + y * 3;
                end
                write_cfg(3'd1, {2'b00, y[4:0], x[4:0]}, {8'd0, r_val[7:0], g_val[7:0], b_val[7:0]});
            end
        end

        // ---------------------------------------------------------------------
        // 2. Upload STATIC 3D architectural diorama once (40 triangles total)
        //    - Textured square stage floor (2 tris)
        //    - Central textured cube on the stage (10 tris, open bottom)
        //    - Floating golden octahedron crystal above the cube (8 tris)
        //    - Coral-orange architectural pillar on front-right (10 tris)
        //    - Cyan-teal obelisk tower on back-left (10 tris)
        // ---------------------------------------------------------------------
        cur_tid = 0;

        // Textured stage floor at y = -0.62
        add_quad(-1.30, -0.62,  1.30,   1.30, -0.62,  1.30,   1.30, -0.62, -1.30,  -1.30, -0.62, -1.30,
                 0.55, 0.65, 0.82, 1'b1);

        // Central textured cube (-0.42..+0.42, y=-0.62..+0.22)
        add_box(-0.42, -0.62, -0.42,  0.42,  0.22,  0.42,  1.00, 0.96, 0.92, 1'b1, 1'b0);

        // Floating golden octahedron crystal centered at (0, 0.60, 0)
        ox = 0.0; oy = 0.60; oz = 0.0; orad = 0.28; oh = 0.32;
        // Top 4 faces (CCW viewed from outside)
        emit_tri_auto_n(ox, oy+oh, oz,  ox-orad, oy, oz,  ox, oy, oz+orad,   16.0,31.0,  0.0,0.0, 31.0,0.0,  1.00, 0.84, 0.28, 1'b0);
        emit_tri_auto_n(ox, oy+oh, oz,  ox, oy, oz+orad,  ox+orad, oy, oz,   16.0,31.0,  0.0,0.0, 31.0,0.0,  1.00, 0.84, 0.28, 1'b0);
        emit_tri_auto_n(ox, oy+oh, oz,  ox+orad, oy, oz,  ox, oy, oz-orad,   16.0,31.0,  0.0,0.0, 31.0,0.0,  1.00, 0.84, 0.28, 1'b0);
        emit_tri_auto_n(ox, oy+oh, oz,  ox, oy, oz-orad,  ox-orad, oy, oz,   16.0,31.0,  0.0,0.0, 31.0,0.0,  1.00, 0.84, 0.28, 1'b0);
        // Bottom 4 faces (CCW viewed from outside)
        emit_tri_auto_n(ox, oy-oh, oz,  ox, oy, oz+orad,  ox-orad, oy, oz,   16.0, 0.0, 31.0,31.0, 0.0,31.0, 0.92, 0.68, 0.20, 1'b0);
        emit_tri_auto_n(ox, oy-oh, oz,  ox+orad, oy, oz,  ox, oy, oz+orad,   16.0, 0.0, 31.0,31.0, 0.0,31.0, 0.92, 0.68, 0.20, 1'b0);
        emit_tri_auto_n(ox, oy-oh, oz,  ox, oy, oz-orad,  ox+orad, oy, oz,   16.0, 0.0, 31.0,31.0, 0.0,31.0, 0.92, 0.68, 0.20, 1'b0);
        emit_tri_auto_n(ox, oy-oh, oz,  ox-orad, oy, oz,  ox, oy, oz-orad,   16.0, 0.0, 31.0,31.0, 0.0,31.0, 0.92, 0.68, 0.20, 1'b0);

        // Tall coral-orange pillar at front-right (x=0.66..0.98, z=0.42..0.74, y=-0.62..+0.48)
        add_box( 0.66, -0.62,  0.42,  0.98,  0.48,  0.74,  0.98, 0.42, 0.24, 1'b0, 1'b0);

        // Sleek cyan-teal obelisk at back-left (x=-0.98..-0.64, z=-0.78..-0.44, y=-0.62..+0.34)
        add_box(-0.98, -0.62, -0.78, -0.64,  0.34, -0.44,  0.20, 0.88, 0.95, 1'b0, 1'b0);

        // ---------------------------------------------------------------------
        // 3. Orbit the camera 360 deg around the static 3D scene
        // ---------------------------------------------------------------------
        for (f = f_start; f <= f_end; f = f + 1) begin
            phase     = 2.0 * PI * ($itor(f) / $itor(n_frames));
            cam_yaw   = phase + 0.45;
            cam_pitch = 0.36 + 0.10 * $sin(phase); // gentle 15..26 deg elevation wave
            cy = $cos(cam_yaw);   sy = $sin(cam_yaw);
            cx = $cos(cam_pitch); sx = $sin(cam_pitch);
            s  = 1.08;

            m[0]  = s * cy;          m[1]  = 0.0;        m[2]  = s * sy;          m[3]  = 0.0;
            m[4]  = s * sx * sy;     m[5]  = s * cx;     m[6]  = -s * sx * cy;    m[7]  = -0.06;
            m[8]  = cx * sy * 0.56;  m[9]  = -sx * 0.56; m[10] = -cx * cy * 0.56; m[11] = 0.0;
            m[12] = 0.30 * cx * sy;  m[13] = -0.30 * sx; m[14] = -0.30 * cx * cy; m[15] = 1.52;
            for (i = 0; i < 16; i = i + 1)
                write_cfg(3'd0, i[11:0], {16'd0, to_q412(m[i])});

            nm[0] = cy;        nm[1] = 0.0;  nm[2] = sy;
            nm[3] = sx * sy;   nm[4] = cx;   nm[5] = -sx * cy;
            nm[6] = -cx * sy;  nm[7] = sx;   nm[8] = cx * cy;
            for (i = 0; i < 9; i = i + 1)
                write_cfg(3'd0, 12'h010 + i[11:0], {16'd0, to_q412(nm[i])});

            @(negedge clk);
            tri_count   = cur_tid[6:0];
            frame_start = 1'b1;
            @(posedge clk);
            @(negedge clk);
            frame_start = 1'b0;

            cycles = 0;
            while (!frame_done && cycles < 80000) begin
                @(posedge clk);
                cycles = cycles + 1;
            end

            for (y = 0; y < 64; y = y + 1) begin
                for (x = 0; x < 64; x = x + 1) begin
                    @(negedge clk);
                    rd_en = 1'b1; rd_x = x[5:0]; rd_y = y[5:0];
                    @(posedge clk); #1;
                    fb_r[y*64 + x] = rd_r;
                    fb_g[y*64 + x] = rd_g;
                    fb_b[y*64 + x] = rd_b;
                end
            end
            @(negedge clk);
            rd_en = 1'b0;

            $sformat(fname, "orbit_frame_%02d.bmp", f);
            fd = $fopen(fname, "wb");
            $fwrite(fd, "BM");
            write_le32(fd, 32'd54 + 32'd12288);
            write_le16(fd, 16'd0);
            write_le16(fd, 16'd0);
            write_le32(fd, 32'd54);
            write_le32(fd, 32'd40);
            write_le32(fd, 32'd64);
            write_le32(fd, 32'd64);
            write_le16(fd, 16'd1);
            write_le16(fd, 16'd24);
            write_le32(fd, 32'd0);
            write_le32(fd, 32'd12288);
            write_le32(fd, 32'd2835);
            write_le32(fd, 32'd2835);
            write_le32(fd, 32'd0);
            write_le32(fd, 32'd0);
            for (y = 63; y >= 0; y = y - 1) begin
                for (x = 0; x < 64; x = x + 1) begin
                    $fwrite(fd, "%c%c%c", fb_b[y*64 + x], fb_g[y*64 + x], fb_r[y*64 + x]);
                end
            end
            $fclose(fd);

            $display("Orbit frame %02d/%02d: %0d tris, GPU cycles=%0d, culled=%0d, ez_rej=%0d, shaded=%0d -> %0s",
                     f, n_frames, cur_tid, cycles, tris_culled, early_z_rejected, pixels_shaded, fname);
        end

        $display("PASS: GPU moving-camera orbit complete");
        $finish;
    end
endmodule
