// =============================================================================
// tb_render_bmp_256.v
// Renders a 256x256 3D scene by tiling 4x4 viewport passes of the native 64x64
// gpu_tile_raster_pipe RTL and writes an uncompressed 24-bit BMP
// (gpu_render_256x256.bmp) directly from Verilog.
//
// Usage (from repo root):
//   iverilog -g2005 -o /tmp/render_256.vvp \
//     benchmarks/gpu_tile_raster_pipe/tb_render_bmp_256.v \
//     benchmarks/gpu_tile_raster_pipe/gpu_tile_raster_pipe.v
//   vvp -n /tmp/render_256.vvp
// =============================================================================
module tb_render_bmp_256;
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

    localparam MAX_TRIS = 128;
    real    s_x  [0:MAX_TRIS*3-1], s_y  [0:MAX_TRIS*3-1], s_z  [0:MAX_TRIS*3-1];
    real    s_nx [0:MAX_TRIS*3-1], s_ny [0:MAX_TRIS*3-1], s_nz [0:MAX_TRIS*3-1];
    real    s_u  [0:MAX_TRIS*3-1], s_v  [0:MAX_TRIS*3-1];
    real    s_r  [0:MAX_TRIS*3-1], s_g  [0:MAX_TRIS*3-1], s_b  [0:MAX_TRIS*3-1];
    reg [31:0] s_flg [0:MAX_TRIS-1];
    integer n_scene;

    task push_tri;
        input real x0, y0, z0, nx0, ny0, nz0, u0, v0, r0, g0, b0;
        input real x1, y1, z1, nx1, ny1, nz1, u1, v1, r1, g1, b1;
        input real x2, y2, z2, nx2, ny2, nz2, u2, v2, r2, g2, b2;
        input [31:0] flg;
        integer idx;
        begin
            idx = n_scene * 3;
            s_x[idx+0] = x0; s_y[idx+0] = y0; s_z[idx+0] = z0; s_nx[idx+0] = nx0; s_ny[idx+0] = ny0; s_nz[idx+0] = nz0; s_u[idx+0] = u0; s_v[idx+0] = v0; s_r[idx+0] = r0; s_g[idx+0] = g0; s_b[idx+0] = b0;
            s_x[idx+1] = x1; s_y[idx+1] = y1; s_z[idx+1] = z1; s_nx[idx+1] = nx1; s_ny[idx+1] = ny1; s_nz[idx+1] = nz1; s_u[idx+1] = u1; s_v[idx+1] = v1; s_r[idx+1] = r1; s_g[idx+1] = g1; s_b[idx+1] = b1;
            s_x[idx+2] = x2; s_y[idx+2] = y2; s_z[idx+2] = z2; s_nx[idx+2] = nx2; s_ny[idx+2] = ny2; s_nz[idx+2] = nz2; s_u[idx+2] = u2; s_v[idx+2] = v2; s_r[idx+2] = r2; s_g[idx+2] = g2; s_b[idx+2] = b2;
            s_flg[n_scene] = flg;
            n_scene = n_scene + 1;
        end
    endtask

    task add_tess_quad;
        input integer n_div;
        input real x0, y0, z0, x1, y1, z1, x2, y2, z2, x3, y3, z3;
        input real nx, ny, nz, cr, cg, cb;
        input [31:0] flg;
        integer iu, iv;
        real u0, u1, v0, v1;
        real ax, ay, az, bx, by, bz, cx_q, cy_q, cz_q, dx, dy, dz;
        begin
            for (iv = 0; iv < n_div; iv = iv + 1) begin
                for (iu = 0; iu < n_div; iu = iu + 1) begin
                    u0 = (1.0 * iu) / n_div; u1 = (1.0 * (iu + 1)) / n_div;
                    v0 = (1.0 * iv) / n_div; v1 = (1.0 * (iv + 1)) / n_div;
                    ax = (1-u0)*(1-v0)*x0 + u0*(1-v0)*x1 + u0*v0*x2 + (1-u0)*v0*x3;
                    ay = (1-u0)*(1-v0)*y0 + u0*(1-v0)*y1 + u0*v0*y2 + (1-u0)*v0*y3;
                    az = (1-u0)*(1-v0)*z0 + u0*(1-v0)*z1 + u0*v0*z2 + (1-u0)*v0*z3;
                    bx = (1-u1)*(1-v0)*x0 + u1*(1-v0)*x1 + u1*v0*x2 + (1-u1)*v0*x3;
                    by = (1-u1)*(1-v0)*y0 + u1*(1-v0)*y1 + u1*v0*y2 + (1-u1)*v0*y3;
                    bz = (1-u1)*(1-v0)*z0 + u1*(1-v0)*z1 + u1*v0*z2 + (1-u1)*v0*z3;
                    cx_q = (1-u1)*(1-v1)*x0 + u1*(1-v1)*x1 + u1*v1*x2 + (1-u1)*v1*x3;
                    cy_q = (1-u1)*(1-v1)*y0 + u1*(1-v1)*y1 + u1*v1*y2 + (1-u1)*v1*y3;
                    cz_q = (1-u1)*(1-v1)*z0 + u1*(1-v1)*z1 + u1*v1*z2 + (1-u1)*v1*z3;
                    dx = (1-u0)*(1-v1)*x0 + u0*(1-v1)*x1 + u0*v1*x2 + (1-u0)*v1*x3;
                    dy = (1-u0)*(1-v1)*y0 + u0*(1-v1)*y1 + u0*v1*y2 + (1-u0)*v1*y3;
                    dz = (1-u0)*(1-v1)*z0 + u0*(1-v1)*z1 + u0*v1*z2 + (1-u0)*v1*z3;
                    push_tri(ax, ay, az, nx, ny, nz, u0*31.0, v0*31.0, cr, cg, cb,
                             bx, by, bz, nx, ny, nz, u1*31.0, v0*31.0, cr, cg, cb,
                             cx_q, cy_q, cz_q, nx, ny, nz, u1*31.0, v1*31.0, cr, cg, cb, flg);
                    push_tri(ax, ay, az, nx, ny, nz, u0*31.0, v0*31.0, cr, cg, cb,
                             cx_q, cy_q, cz_q, nx, ny, nz, u1*31.0, v1*31.0, cr, cg, cb,
                             dx, dy, dz, nx, ny, nz, u0*31.0, v1*31.0, cr, cg, cb, flg);
                end
            end
        end
    endtask

    task upload_tri;
        input integer slot, stid;
        integer vv, idx;
        reg [4:0] wbase;
        begin
            for (vv = 0; vv < 3; vv = vv + 1) begin
                idx = stid * 3 + vv;
                wbase = vv * 6;
                write_cfg(3'd2, {1'b0, slot[5:0], wbase + 5'd0}, {to_q412(s_y[idx]),  to_q412(s_x[idx])});
                write_cfg(3'd2, {1'b0, slot[5:0], wbase + 5'd1}, {to_q412(s_nx[idx]), to_q412(s_z[idx])});
                write_cfg(3'd2, {1'b0, slot[5:0], wbase + 5'd2}, {to_q412(s_nz[idx]), to_q412(s_ny[idx])});
                write_cfg(3'd2, {1'b0, slot[5:0], wbase + 5'd3}, {to_q88(s_v[idx]),   to_q88(s_u[idx])});
                write_cfg(3'd2, {1'b0, slot[5:0], wbase + 5'd4}, {to_q412(s_g[idx]),  to_q412(s_r[idx])});
                write_cfg(3'd2, {1'b0, slot[5:0], wbase + 5'd5}, {16'd0,              to_q412(s_b[idx])});
            end
            write_cfg(3'd2, {1'b0, slot[5:0], 5'd18}, s_flg[stid]);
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

    real m[0:15], m_sub[0:15], nm[0:8];
    real cy, sy, cx, sx, s, ox, oy;
    real vx, vy, vz, pcx, pcy, pcw, ndx, ndy;
    real xmin, xmax, ymin, ymax, t_xmin, t_xmax, t_ymin, t_ymax;
    reg [7:0] fb_r [0:65535], fb_g [0:65535], fb_b [0:65535];
    reg [31:0] flg_op, flg_gl;
    integer i, t, v, tx, ty, x, y, r_val, g_val, b_val, fd, cycles, n_sub, gx, gy;

    initial begin
        rst_n = 1'b0; cfg_wr = 1'b0; cfg_sel = 3'd0; cfg_addr = 12'd0; cfg_wdata = 32'd0;
        frame_start = 1'b0; tri_count = 7'd0; rd_en = 1'b0; rd_x = 6'd0; rd_y = 6'd0;
        n_scene = 0;
        repeat (6) @(posedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);

        // Scale base MVP by 0.5 so tiled sub-viewport MVP stays well within Q4.12
        cy = 0.8290; sy = 0.5592;
        cx = 0.9135; sx = 0.4067;
        s  = 1.15;

        m[0]  = 0.5 * s * cy;          m[1]  = 0.0;               m[2]  = 0.5 * s * sy;          m[3]  = 0.0;
        m[4]  = 0.5 * s * sx * sy;     m[5]  = 0.5 * s * cx;      m[6]  = -0.5 * s * sx * cy;    m[7]  = -0.025;
        m[8]  = 0.5 * cx * sy * 0.6;   m[9]  = -0.5 * sx * 0.6;   m[10] = -0.5 * cx * cy * 0.6;  m[11] = 0.0;
        m[12] = 0.5 * 0.32 * cx * sy;  m[13] = -0.5 * 0.32 * sx;  m[14] = -0.5 * 0.32 * cx * cy; m[15] = 0.70;

        nm[0] = cy;        nm[1] = 0.0;  nm[2] = sy;
        nm[3] = sx * sy;   nm[4] = cx;   nm[5] = -sx * cy;
        nm[6] = -cx * sy;  nm[7] = sx;   nm[8] = cx * cy;
        for (i = 0; i < 9; i = i + 1) write_cfg(3'd0, 12'h010 + i[11:0], {16'd0, to_q412(nm[i])});

        write_cfg(3'd0, 12'h020, {8'd0, 8'd18, 8'd26, 8'd46});
        write_cfg(3'd0, 12'h021, {16'd0, to_q412(0.14)});
        write_cfg(3'd0, 12'h022, {16'd0, to_q412(0.16)});
        write_cfg(3'd0, 12'h023, {16'd0, to_q412(0.22)});
        write_cfg(3'd0, 12'h024, {to_q412(0.08), to_q412(0.90)});
        write_cfg(3'd0, 12'h025, {16'd5000, 16'd34000});
        write_cfg(3'd0, 12'h026, {to_q412(0.14), to_q412(0.09)});
        write_cfg(3'd0, 12'h027, {14'd0, 1'b1, 1'b1, to_q412(0.24)});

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

        flg_op = {3'b000, 2'd0, 1'b1, 8'd255, 3'd1, 8'd0, 1'b0, 2'd3, 2'd0, 1'b1, 1'b1};
        flg_gl = {3'b000, 2'd1, 1'b0, 8'd105, 3'd1, 8'd0, 1'b0, 2'd2, 2'd0, 1'b0, 1'b1};

        // 2x2 tessellated cube faces (keeps every triangle inside [-4, 4] sub-NDC)
        add_tess_quad(2, -0.55,-0.55, 0.55,   0.55,-0.55, 0.55,   0.55, 0.55, 0.55,  -0.55, 0.55, 0.55,  0.0, 0.0, 1.0,  1.00, 0.95, 0.90, flg_op);
        add_tess_quad(2,  0.55,-0.55,-0.55,  -0.55,-0.55,-0.55,  -0.55, 0.55,-0.55,   0.55, 0.55,-0.55,  0.0, 0.0,-1.0,  1.00, 0.90, 0.90, flg_op);
        add_tess_quad(2,  0.55,-0.55, 0.55,   0.55,-0.55,-0.55,   0.55, 0.55,-0.55,   0.55, 0.55, 0.55,  1.0, 0.0, 0.0,  0.90, 1.00, 0.95, flg_op);
        add_tess_quad(2, -0.55,-0.55,-0.55,  -0.55,-0.55, 0.55,  -0.55, 0.55, 0.55,  -0.55, 0.55,-0.55, -1.0, 0.0, 0.0,  0.95, 0.85, 1.00, flg_op);
        add_tess_quad(2, -0.55, 0.55, 0.55,   0.55, 0.55, 0.55,   0.55, 0.55,-0.55,  -0.55, 0.55,-0.55,  0.0, 1.0, 0.0,  1.00, 1.00, 0.85, flg_op);
        add_tess_quad(2, -0.55,-0.55,-0.55,   0.55,-0.55,-0.55,   0.55,-0.55, 0.55,  -0.55,-0.55, 0.55,  0.0,-1.0, 0.0,  0.85, 0.85, 1.00, flg_op);

        // 4x4 tessellated textured floor plane
        add_tess_quad(4, -1.30,-0.62, 1.30,   1.30,-0.62, 1.30,   1.30,-0.62,-1.30,  -1.30,-0.62,-1.30,  0.0, 1.0, 0.0,  0.55, 0.65, 0.80, flg_op);

        // 4-subtriangle translucent foreground glass triangle
        push_tri(-0.15,-0.45,0.85, 0.0,0.2,0.98, 0.0,0.0, 0.20,0.95,0.55,
                  0.30,-0.40,0.85, 0.1,0.2,0.97, 0.0,0.0, 0.18,0.88,0.75,
                  0.05, 0.05,0.85, 0.0,0.25,0.97,0.0,0.0, 0.58,0.95,0.43, flg_gl);
        push_tri( 0.30,-0.40,0.85, 0.1,0.2,0.97, 0.0,0.0, 0.18,0.88,0.75,
                  0.75,-0.35,0.85, 0.2,0.2,0.96, 0.0,0.0, 0.15,0.80,0.95,
                  0.50, 0.10,0.85, 0.1,0.25,0.96,0.0,0.0, 0.55,0.88,0.63, flg_gl);
        push_tri( 0.05, 0.05,0.85, 0.0,0.25,0.97,0.0,0.0, 0.58,0.95,0.43,
                  0.50, 0.10,0.85, 0.1,0.25,0.96,0.0,0.0, 0.55,0.88,0.63,
                  0.25, 0.55,0.85, 0.0,0.3,0.95, 0.0,0.0, 0.95,0.95,0.30, flg_gl);
        push_tri( 0.30,-0.40,0.85, 0.1,0.2,0.97, 0.0,0.0, 0.18,0.88,0.75,
                  0.50, 0.10,0.85, 0.1,0.25,0.96,0.0,0.0, 0.55,0.88,0.63,
                  0.05, 0.05,0.85, 0.0,0.25,0.97,0.0,0.0, 0.58,0.95,0.43, flg_gl);

        // Render 4x4 grid of 64x64 viewports -> 256x256
        for (ty = 0; ty < 4; ty = ty + 1) begin
            for (tx = 0; tx < 4; tx = tx + 1) begin
                ox = 2.0 * tx - 3.0;
                oy = 2.0 * ty - 3.0;
                for (i = 0; i < 4; i = i + 1) begin
                    m_sub[0 + i]  = 4.0 * m[0 + i] - ox * m[12 + i];
                    m_sub[4 + i]  = 4.0 * m[4 + i] + oy * m[12 + i];
                    m_sub[8 + i]  = m[8 + i];
                    m_sub[12 + i] = m[12 + i];
                end
                for (i = 0; i < 16; i = i + 1)
                    write_cfg(3'd0, i[11:0], {16'd0, to_q412(m_sub[i])});

                t_xmin = -1.0 + 0.5 * tx - 0.02;
                t_xmax = -0.5 + 0.5 * tx + 0.02;
                t_ymax =  1.0 - 0.5 * ty + 0.02;
                t_ymin =  0.5 - 0.5 * ty - 0.02;
                n_sub = 0;
                for (t = 0; t < n_scene; t = t + 1) begin
                    xmin =  1e9; xmax = -1e9; ymin =  1e9; ymax = -1e9;
                    for (v = 0; v < 3; v = v + 1) begin
                        vx = s_x[t*3+v]; vy = s_y[t*3+v]; vz = s_z[t*3+v];
                        pcx = m[0]*vx + m[1]*vy + m[2]*vz + m[3];
                        pcy = m[4]*vx + m[5]*vy + m[6]*vz + m[7];
                        pcw = m[12]*vx + m[13]*vy + m[14]*vz + m[15];
                        ndx = pcx / pcw;
                        ndy = pcy / pcw;
                        if (ndx < xmin) xmin = ndx;
                        if (ndx > xmax) xmax = ndx;
                        if (ndy < ymin) ymin = ndy;
                        if (ndy > ymax) ymax = ndy;
                    end
                    if (!(xmax < t_xmin || xmin > t_xmax || ymax < t_ymin || ymin > t_ymax) && n_sub < 64) begin
                        upload_tri(n_sub, t);
                        n_sub = n_sub + 1;
                    end
                end

                @(negedge clk);
                tri_count   = n_sub[6:0];
                frame_start = 1'b1;
                @(posedge clk);
                @(negedge clk);
                frame_start = 1'b0;

                cycles = 0;
                while (!frame_done && cycles < 50000) begin
                    @(posedge clk);
                    cycles = cycles + 1;
                end
                $display("Tile (%0d,%0d): %0d tris, %0d cycles, shaded=%0d", tx, ty, n_sub, cycles, pixels_shaded);

                for (y = 0; y < 64; y = y + 1) begin
                    for (x = 0; x < 64; x = x + 1) begin
                        @(negedge clk);
                        rd_en = 1'b1; rd_x = x[5:0]; rd_y = y[5:0];
                        @(posedge clk); #1;
                        gx = tx * 64 + x;
                        gy = ty * 64 + y;
                        fb_r[gy*256 + gx] = rd_r;
                        fb_g[gy*256 + gx] = rd_g;
                        fb_b[gy*256 + gx] = rd_b;
                    end
                end
                @(negedge clk);
                rd_en = 1'b0;
            end
        end

        // Write 24-bit uncompressed BMP directly (256*3 = 768 bytes/row, 4-byte aligned)
        fd = $fopen("gpu_render_256x256.bmp", "wb");
        $fwrite(fd, "BM");
        write_le32(fd, 32'd54 + 32'd196608); // file size
        write_le16(fd, 16'd0);
        write_le16(fd, 16'd0);
        write_le32(fd, 32'd54);              // pixel data offset
        write_le32(fd, 32'd40);              // BITMAPINFOHEADER size
        write_le32(fd, 32'd256);             // width
        write_le32(fd, 32'd256);             // height (bottom-up)
        write_le16(fd, 16'd1);               // planes
        write_le16(fd, 16'd24);              // bits per pixel
        write_le32(fd, 32'd0);               // BI_RGB
        write_le32(fd, 32'd196608);          // image size
        write_le32(fd, 32'd2835);            // x pixels/meter
        write_le32(fd, 32'd2835);            // y pixels/meter
        write_le32(fd, 32'd0);
        write_le32(fd, 32'd0);
        for (y = 255; y >= 0; y = y - 1) begin
            for (x = 0; x < 256; x = x + 1) begin
                $fwrite(fd, "%c%c%c", fb_b[y*256 + x], fb_g[y*256 + x], fb_r[y*256 + x]);
            end
        end
        $fclose(fd);
        $display("Wrote gpu_render_256x256.bmp");
        $finish;
    end
endmodule
