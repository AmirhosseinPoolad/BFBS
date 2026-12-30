// =============================================================================
// tb_render_bmp.v
// Renders a 15-triangle 3D scene (textured lit cube, floor plane, translucent
// foreground glass triangle) through gpu_tile_raster_pipe at native 64x64
// resolution and writes an uncompressed 24-bit BMP (gpu_render_64x64.bmp).
//
// Usage (from repo root):
//   iverilog -g2005 -o /tmp/render_64.vvp \
//     benchmarks/gpu_tile_raster_pipe/tb_render_bmp.v \
//     benchmarks/gpu_tile_raster_pipe/gpu_tile_raster_pipe.v
//   vvp -n /tmp/render_64.vvp
// =============================================================================
module tb_render_bmp;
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

    task add_quad;
        input integer tid0;
        input real x0, y0, z0, x1, y1, z1, x2, y2, z2, x3, y3, z3;
        input real nx, ny, nz, cr, cg, cb;
        input tex_en;
        begin
            set_vertex(tid0,   0, x0, y0, z0, nx, ny, nz,  0.0,  0.0, cr, cg, cb);
            set_vertex(tid0,   1, x1, y1, z1, nx, ny, nz, 31.0,  0.0, cr, cg, cb);
            set_vertex(tid0,   2, x2, y2, z2, nx, ny, nz, 31.0, 31.0, cr, cg, cb);
            set_tri_flags(tid0,   2'd0, 1'b1, 8'd255, 3'd1, 8'd0, 1'b0, 2'd3, 2'd0, tex_en, 1'b1);

            set_vertex(tid0+1, 0, x0, y0, z0, nx, ny, nz,  0.0,  0.0, cr, cg, cb);
            set_vertex(tid0+1, 1, x2, y2, z2, nx, ny, nz, 31.0, 31.0, cr, cg, cb);
            set_vertex(tid0+1, 2, x3, y3, z3, nx, ny, nz,  0.0, 31.0, cr, cg, cb);
            set_tri_flags(tid0+1, 2'd0, 1'b1, 8'd255, 3'd1, 8'd0, 1'b0, 2'd3, 2'd0, tex_en, 1'b1);
        end
    endtask

    task write_le16;
        input integer fd_h;
        input [15:0]  val;
        begin
            $fwrite(fd_h, "%c%c", val[7:0], val[15:8]);
        end
    endtask

    task write_le32;
        input integer fd_h;
        input [31:0]  val;
        begin
            $fwrite(fd_h, "%c%c%c%c", val[7:0], val[15:8], val[23:16], val[31:24]);
        end
    endtask

    real m[0:15], nm[0:8];
    real cy, sy, cx, sx, s;
    reg [7:0] fb_r [0:4095], fb_g [0:4095], fb_b [0:4095];
    integer i, x, y, r_val, g_val, b_val, fd, cycles;

    initial begin
        rst_n = 1'b0; cfg_wr = 1'b0; cfg_sel = 3'd0; cfg_addr = 12'd0; cfg_wdata = 32'd0;
        frame_start = 1'b0; tri_count = 7'd0; rd_en = 1'b0; rd_x = 6'd0; rd_y = 6'd0;
        repeat (6) @(posedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);

        // Perspective MVP: Rx(-24 deg) * Ry(34 deg)
        cy = 0.8290; sy = 0.5592;
        cx = 0.9135; sx = 0.4067;
        s  = 1.15;

        m[0]  = s * cy;          m[1]  = 0.0;        m[2]  = s * sy;          m[3]  = 0.0;
        m[4]  = s * sx * sy;     m[5]  = s * cx;     m[6]  = -s * sx * cy;    m[7]  = -0.05;
        m[8]  = cx * sy * 0.6;   m[9]  = -sx * 0.6;  m[10] = -cx * cy * 0.6;  m[11] = 0.0;
        m[12] = 0.32 * cx * sy;  m[13] = -0.32 * sx; m[14] = -0.32 * cx * cy; m[15] = 1.40;
        for (i = 0; i < 16; i = i + 1) write_cfg(3'd0, i[11:0], {16'd0, to_q412(m[i])});

        nm[0] = cy;        nm[1] = 0.0;  nm[2] = sy;
        nm[3] = sx * sy;   nm[4] = cx;   nm[5] = -sx * cy;
        nm[6] = -cx * sy;  nm[7] = sx;   nm[8] = cx * cy;
        for (i = 0; i < 9; i = i + 1) write_cfg(3'd0, 12'h010 + i[11:0], {16'd0, to_q412(nm[i])});

        // Sky clear color, ambient, material, depth fog, tone mapping
        write_cfg(3'd0, 12'h020, {8'd0, 8'd18, 8'd26, 8'd46});
        write_cfg(3'd0, 12'h021, {16'd0, to_q412(0.14)});
        write_cfg(3'd0, 12'h022, {16'd0, to_q412(0.16)});
        write_cfg(3'd0, 12'h023, {16'd0, to_q412(0.22)});
        write_cfg(3'd0, 12'h024, {to_q412(0.08), to_q412(0.90)});
        write_cfg(3'd0, 12'h025, {16'd5000, 16'd34000});
        write_cfg(3'd0, 12'h026, {to_q412(0.14), to_q412(0.09)});
        write_cfg(3'd0, 12'h027, {14'd0, 1'b1, 1'b1, to_q412(0.24)});

        // 4 dynamic lights
        set_light(0, 1,  0.55,  0.65, 0.52,  0.31,  0.37, 0.87,  1.15, 0.95, 0.70,  1.20, 1.05, 0.80);
        set_light(1, 1, -0.70,  0.25, 0.67, -0.38,  0.14, 0.91,  0.30, 0.65, 0.95,  0.40, 0.75, 1.00);
        set_light(2, 1,  0.10, -0.75, 0.65,  0.05, -0.41, 0.91,  0.55, 0.20, 0.45,  0.45, 0.25, 0.45);
        set_light(3, 1,  0.00,  0.35, 0.94,  0.00,  0.18, 0.98,  0.35, 0.35, 0.40,  0.80, 0.80, 0.90);

        // 32x32 RGB888 textured tile pattern
        for (y = 0; y < 32; y = y + 1) begin
            for (x = 0; x < 32; x = x + 1) begin
                if (x == 0 || x == 31 || y == 0 || y == 31) begin
                    r_val = 235; g_val = 225; b_val = 205;
                end else if (((x >> 3) ^ (y >> 3)) & 1) begin
                    r_val = 70  + x * 4;
                    g_val = 120 + y * 3;
                    b_val = 225 - x * 2;
                end else begin
                    r_val = 235 - y * 2;
                    g_val = 155 + x * 2;
                    b_val = 95  + y * 3;
                end
                write_cfg(3'd1, {2'b00, y[4:0], x[4:0]}, {8'd0, r_val[7:0], g_val[7:0], b_val[7:0]});
            end
        end

        // 3D cube (6 faces = 12 triangles; 6 backfacing culled automatically)
        add_quad(0,  -0.55,-0.55, 0.55,   0.55,-0.55, 0.55,   0.55, 0.55, 0.55,  -0.55, 0.55, 0.55,  0.0, 0.0, 1.0,  1.00, 0.95, 0.90, 1'b1);
        add_quad(2,   0.55,-0.55,-0.55,  -0.55,-0.55,-0.55,  -0.55, 0.55,-0.55,   0.55, 0.55,-0.55,  0.0, 0.0,-1.0,  1.00, 0.90, 0.90, 1'b1);
        add_quad(4,   0.55,-0.55, 0.55,   0.55,-0.55,-0.55,   0.55, 0.55,-0.55,   0.55, 0.55, 0.55,  1.0, 0.0, 0.0,  0.90, 1.00, 0.95, 1'b1);
        add_quad(6,  -0.55,-0.55,-0.55,  -0.55,-0.55, 0.55,  -0.55, 0.55, 0.55,  -0.55, 0.55,-0.55, -1.0, 0.0, 0.0,  0.95, 0.85, 1.00, 1'b1);
        add_quad(8,  -0.55, 0.55, 0.55,   0.55, 0.55, 0.55,   0.55, 0.55,-0.55,  -0.55, 0.55,-0.55,  0.0, 1.0, 0.0,  1.00, 1.00, 0.85, 1'b1);
        add_quad(10, -0.55,-0.55,-0.55,   0.55,-0.55,-0.55,   0.55,-0.55, 0.55,  -0.55,-0.55, 0.55,  0.0,-1.0, 0.0,  0.85, 0.85, 1.00, 1'b1);

        // Textured floor plane below the cube
        add_quad(12, -1.30,-0.62, 1.30,   1.30,-0.62, 1.30,   1.30,-0.62,-1.30,  -1.30,-0.62,-1.30,  0.0, 1.0, 0.0,  0.55, 0.65, 0.80, 1'b1);

        // Translucent foreground glass triangle
        set_vertex(14, 0, -0.15, -0.45, 0.85,  0.0, 0.2, 0.98,  0.0,  0.0,  0.20, 0.95, 0.55);
        set_vertex(14, 1,  0.75, -0.35, 0.85,  0.2, 0.2, 0.96, 31.0,  0.0,  0.15, 0.80, 0.95);
        set_vertex(14, 2,  0.25,  0.55, 0.85,  0.0, 0.3, 0.95, 16.0, 31.0,  0.95, 0.95, 0.30);
        set_tri_flags(14, 2'd1, 1'b0, 8'd105, 3'd1, 8'd0, 1'b0, 2'd2, 2'd0, 1'b0, 1'b1);

        @(negedge clk);
        tri_count   = 7'd15;
        frame_start = 1'b1;
        @(posedge clk);
        @(negedge clk);
        frame_start = 1'b0;

        cycles = 0;
        while (!frame_done && cycles < 50000) begin
            @(posedge clk);
            cycles = cycles + 1;
        end
        $display("Rendered 64x64 scene in %0d cycles: culled=%0d ez_rej=%0d shaded=%0d",
                 cycles, tris_culled, early_z_rejected, pixels_shaded);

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

        // Write 24-bit uncompressed BMP directly (64*3 = 192 bytes/row, 4-byte aligned)
        fd = $fopen("gpu_render_64x64.bmp", "wb");
        $fwrite(fd, "BM");
        write_le32(fd, 32'd54 + 32'd12288); // file size
        write_le16(fd, 16'd0);
        write_le16(fd, 16'd0);
        write_le32(fd, 32'd54);             // pixel data offset
        write_le32(fd, 32'd40);             // BITMAPINFOHEADER size
        write_le32(fd, 32'd64);             // width
        write_le32(fd, 32'd64);             // height (bottom-up)
        write_le16(fd, 16'd1);              // planes
        write_le16(fd, 16'd24);             // bits per pixel
        write_le32(fd, 32'd0);              // BI_RGB
        write_le32(fd, 32'd12288);          // image size
        write_le32(fd, 32'd2835);           // x pixels/meter
        write_le32(fd, 32'd2835);           // y pixels/meter
        write_le32(fd, 32'd0);
        write_le32(fd, 32'd0);
        for (y = 63; y >= 0; y = y - 1) begin
            for (x = 0; x < 64; x = x + 1) begin
                $fwrite(fd, "%c%c%c", fb_b[y*64 + x], fb_g[y*64 + x], fb_r[y*64 + x]);
            end
        end
        $fclose(fd);
        $display("Wrote gpu_render_64x64.bmp");
        $finish;
    end
endmodule
