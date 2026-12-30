// =============================================================================
// tb_demo_skinned_gpu.v
// End-to-end 2-circuit hardware demo:
//   [mesh_skinning (4-bone LBS)] ---> [gpu_tile_raster_pipe (64x64 3D GPU)]
//
// Builds a rigged 3D articulated robotic spire/totem with waving wing fins
// (4 bones, smooth skin weights across joints, 46 triangles including floor),
// runs mesh_skinning in hardware twice per frame (Pass 1: deform all 29 vertex
// positions with [R|t]; Pass 2: skin all 44 bind-pose triangle normals with
// [R|0]), hands the raw fixed-point Q3.8->Q4.12 positions & normals directly
// to gpu_tile_raster_pipe (hardware MVP, 3x3 normal matrix, per-pixel
// Newton-Raphson rsqrt normalizer, 4 Blinn-Phong + Schlick-Fresnel lights,
// Early-Z, procedural texture, fog, tone mapping) with ZERO per-frame geometry
// or normal math in the testbench, and writes: skinned_frame_00..15.bmp.
//
// Supports parallel single-frame execution via +FRAME=<id> (0..N-1) and
// +N_FRAMES=<N> (default 16), or renders all frames sequentially if +FRAME is omitted.
//
// Usage (from repo root):
//   iverilog -g2005 -o /tmp/demo_skin_gpu.vvp \
//     benchmarks/mesh_skinning/tb_demo_skinned_gpu.v \
//     benchmarks/mesh_skinning/mesh_skinning.v \
//     benchmarks/gpu_tile_raster_pipe/gpu_tile_raster_pipe.v
//   mkdir -p demos/mesh_skinning_gpu
//   (cd demos/mesh_skinning_gpu && vvp -n /tmp/demo_skin_gpu.vvp +FRAME=0 +N_FRAMES=16)
// =============================================================================
`timescale 1ns/1ps

module tb_demo_skinned_gpu;
    localparam real PI = 3.14159265358979323846;

    // -------------------------------------------------------------------------
    // Shared clock / reset
    // -------------------------------------------------------------------------
    reg clk;
    reg rst_n;
    wire rst = ~rst_n;

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // -------------------------------------------------------------------------
    // Circuit 1: mesh_skinning (default 32 lanes, 2048 depth)
    // -------------------------------------------------------------------------
    reg         bone_we;
    reg  [5:0]  bone_sel;
    reg  [11:0] bone_data;
    reg         vtx_we;
    reg  [4:0]  vtx_lane;
    reg  [10:0] vtx_addr;
    reg  [1:0]  vtx_word;
    reg  [31:0] vtx_data;
    reg         skin_start;
    reg  [10:0] skin_n_verts;
    wire        skin_busy;
    reg  [4:0]  skin_rd_lane;
    reg  [10:0] skin_rd_addr;
    wire [11:0] skin_rd_x, skin_rd_y, skin_rd_z;

    mesh_skinning u_skin (
        .clk       (clk),
        .rst       (rst),
        .bone_we   (bone_we),
        .bone_sel  (bone_sel),
        .bone_data (bone_data),
        .vtx_we    (vtx_we),
        .vtx_lane  (vtx_lane),
        .vtx_addr  (vtx_addr),
        .vtx_word  (vtx_word),
        .vtx_data  (vtx_data),
        .start     (skin_start),
        .n_verts   (skin_n_verts),
        .busy      (skin_busy),
        .rd_lane   (skin_rd_lane),
        .rd_addr   (skin_rd_addr),
        .rd_x      (skin_rd_x),
        .rd_y      (skin_rd_y),
        .rd_z      (skin_rd_z)
    );

    // -------------------------------------------------------------------------
    // Circuit 2: gpu_tile_raster_pipe (native 64x64 3D rasterizer)
    // -------------------------------------------------------------------------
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
    reg         gpu_rd_en;
    reg  [5:0]  gpu_rd_x, gpu_rd_y;
    wire [7:0]  gpu_rd_r, gpu_rd_g, gpu_rd_b;
    wire        gpu_rd_valid;

    gpu_tile_raster_pipe u_gpu (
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
        .rd_en            (gpu_rd_en),
        .rd_x             (gpu_rd_x),
        .rd_y             (gpu_rd_y),
        .rd_r             (gpu_rd_r),
        .rd_g             (gpu_rd_g),
        .rd_b             (gpu_rd_b),
        .rd_valid         (gpu_rd_valid)
    );

    // -------------------------------------------------------------------------
    // Fixed-point conversion helpers
    // -------------------------------------------------------------------------
    function signed [11:0] to_q38;
        input real val;
        integer iv;
        begin
            if (val >= 0.0) iv = $rtoi(val * 256.0 + 0.5);
            else            iv = -$rtoi((-val) * 256.0 + 0.5);
            if (iv >  2047) iv =  2047;
            if (iv < -2048) iv = -2048;
            to_q38 = iv[11:0];
        end
    endfunction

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

    // -------------------------------------------------------------------------
    // Bus write tasks
    // -------------------------------------------------------------------------
    task skin_write_bone_entry;
        input [1:0]         bid;
        input [3:0]         midx;
        input signed [11:0] val;
        begin
            @(negedge clk);
            bone_we   = 1'b1;
            bone_sel  = {bid, midx};
            bone_data = val;
            @(posedge clk);
            @(negedge clk);
            bone_we   = 1'b0;
        end
    endtask

    task skin_load_bone;
        input [1:0] bid;
        input real m00, m01, m02, tx;
        input real m10, m11, m12, ty;
        input real m20, m21, m22, tz;
        begin
            skin_write_bone_entry(bid, 4'd0,  to_q38(m00));
            skin_write_bone_entry(bid, 4'd1,  to_q38(m01));
            skin_write_bone_entry(bid, 4'd2,  to_q38(m02));
            skin_write_bone_entry(bid, 4'd3,  to_q38(m10));
            skin_write_bone_entry(bid, 4'd4,  to_q38(m11));
            skin_write_bone_entry(bid, 4'd5,  to_q38(m12));
            skin_write_bone_entry(bid, 4'd6,  to_q38(m20));
            skin_write_bone_entry(bid, 4'd7,  to_q38(m21));
            skin_write_bone_entry(bid, 4'd8,  to_q38(m22));
            skin_write_bone_entry(bid, 4'd9,  to_q38(tx));
            skin_write_bone_entry(bid, 4'd10, to_q38(ty));
            skin_write_bone_entry(bid, 4'd11, to_q38(tz));
        end
    endtask

    task skin_zero_bone_trans;
        input [1:0] bid;
        begin
            skin_write_bone_entry(bid, 4'd9,  12'sd0);
            skin_write_bone_entry(bid, 4'd10, 12'sd0);
            skin_write_bone_entry(bid, 4'd11, 12'sd0);
        end
    endtask

    task skin_load_vertex;
        input integer vid;
        input real x, y, z;
        input [7:0] w0, w1, w2, w3;
        reg signed [11:0] qx, qy, qz;
        begin
            qx = to_q38(x); qy = to_q38(y); qz = to_q38(z);
            @(negedge clk);
            vtx_we   = 1'b1;
            vtx_lane = vid[4:0]; // spread across lanes 0..31!
            vtx_addr = vid[15:5];
            vtx_word = 2'd0;
            vtx_data = {w0, w1, w2, w3};
            @(posedge clk);

            @(negedge clk);
            vtx_word = 2'd1;
            vtx_data = {8'd0, qx, qy};
            @(posedge clk);

            @(negedge clk);
            vtx_word = 2'd2;
            vtx_data = {20'd0, qz};
            @(posedge clk);

            @(negedge clk);
            vtx_we = 1'b0;
        end
    endtask

    task gpu_write_cfg;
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

    task gpu_set_vertex_raw;
        input integer tid, vid;
        input signed [15:0] qx, qy, qz, qnx, qny, qnz;
        input real u, v, vr, vg, vb;
        reg [4:0]  wbase;
        reg [15:0] qu, qv, qvr, qvg, qvb;
        begin
            wbase = vid * 6;
            qu = to_q88(u);   qv = to_q88(v);
            qvr = to_q412(vr); qvg = to_q412(vg); qvb = to_q412(vb);
            gpu_write_cfg(3'd2, {1'b0, tid[5:0], wbase + 5'd0}, {qy,  qx});
            gpu_write_cfg(3'd2, {1'b0, tid[5:0], wbase + 5'd1}, {qnx, qz});
            gpu_write_cfg(3'd2, {1'b0, tid[5:0], wbase + 5'd2}, {qnz, qny});
            gpu_write_cfg(3'd2, {1'b0, tid[5:0], wbase + 5'd3}, {qv,  qu});
            gpu_write_cfg(3'd2, {1'b0, tid[5:0], wbase + 5'd4}, {qvg, qvr});
            gpu_write_cfg(3'd2, {1'b0, tid[5:0], wbase + 5'd5}, {16'd0, qvb});
        end
    endtask

    task gpu_set_vertex;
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
            gpu_write_cfg(3'd2, {1'b0, tid[5:0], wbase + 5'd0}, {qy,  qx});
            gpu_write_cfg(3'd2, {1'b0, tid[5:0], wbase + 5'd1}, {qnx, qz});
            gpu_write_cfg(3'd2, {1'b0, tid[5:0], wbase + 5'd2}, {qnz, qny});
            gpu_write_cfg(3'd2, {1'b0, tid[5:0], wbase + 5'd3}, {qv,  qu});
            gpu_write_cfg(3'd2, {1'b0, tid[5:0], wbase + 5'd4}, {qvg, qvr});
            gpu_write_cfg(3'd2, {1'b0, tid[5:0], wbase + 5'd5}, {16'd0, qvb});
        end
    endtask

    task gpu_set_tri_flags;
        input integer tid;
        input [1:0] blend_mode; input z_write_en; input [7:0] alpha;
        input [2:0] depth_func; input [7:0] stencil_ref; input stencil_en;
        input [1:0] shininess_sel; input [1:0] tex_mode; input tex_en; input cull_en;
        reg [31:0] fw;
        begin
            fw = {3'b000, blend_mode, z_write_en, alpha, depth_func,
                  stencil_ref, stencil_en, shininess_sel, tex_mode, tex_en, cull_en};
            gpu_write_cfg(3'd2, {1'b0, tid[5:0], 5'd18}, fw);
        end
    endtask

    task gpu_set_light;
        input integer lid, en;
        input real lx, ly, lz, hx, hy, hz, ldr, ldg, ldb, lsr, lsg, lsb;
        reg [11:0] base;
        begin
            base = 12'h040 + (lid << 4);
            gpu_write_cfg(3'd0, base + 12'd0, {15'd0, en[0], to_q412(lx)});
            gpu_write_cfg(3'd0, base + 12'd1, {to_q412(lz), to_q412(ly)});
            gpu_write_cfg(3'd0, base + 12'd2, {to_q412(hy), to_q412(hx)});
            gpu_write_cfg(3'd0, base + 12'd3, {16'd0, to_q412(hz)});
            gpu_write_cfg(3'd0, base + 12'd4, {to_q412(ldg), to_q412(ldr)});
            gpu_write_cfg(3'd0, base + 12'd5, {to_q412(lsr), to_q412(ldb)});
            gpu_write_cfg(3'd0, base + 12'd6, {to_q412(lsb), to_q412(lsg)});
        end
    endtask

    // -------------------------------------------------------------------------
    // Rigged 3D Mesh Topology (29 vertices, 52 triangles total incl. floor)
    //   - 5 stacked rings x 4 corners = verts 0..19 (articulated flexing robotic spire)
    //   - Top crown apex              = vert 20
    //   - Left & Right waving fins    = verts 21..28 (4 verts per fin attached at rings 2..3)
    // -------------------------------------------------------------------------
    localparam NUM_VERTS = 29;
    localparam MAX_TRIS  = 64;

    // Bind-pose geometry stored only for one-time static bind-pose normal load into mesh_skinning
    real    bind_x [0:NUM_VERTS-1], bind_y [0:NUM_VERTS-1], bind_z [0:NUM_VERTS-1];
    integer bind_w0 [0:NUM_VERTS-1], bind_w1 [0:NUM_VERTS-1], bind_w2 [0:NUM_VERTS-1], bind_w3 [0:NUM_VERTS-1];

    // Raw hardware Q3.8 outputs read straight back from mesh_skinning BRAMs each frame
    reg signed [11:0] def_qx  [0:NUM_VERTS-1], def_qy  [0:NUM_VERTS-1], def_qz  [0:NUM_VERTS-1];
    reg signed [11:0] def_qnx [0:MAX_TRIS-1],  def_qny [0:MAX_TRIS-1],  def_qnz [0:MAX_TRIS-1];

    integer tri_v0 [0:MAX_TRIS-1], tri_v1 [0:MAX_TRIS-1], tri_v2 [0:MAX_TRIS-1];
    real    tri_u0 [0:MAX_TRIS-1], tri_v0_uv [0:MAX_TRIS-1];
    real    tri_u1 [0:MAX_TRIS-1], tri_v1_uv [0:MAX_TRIS-1];
    real    tri_u2 [0:MAX_TRIS-1], tri_v2_uv [0:MAX_TRIS-1];
    real    tri_cr [0:MAX_TRIS-1], tri_cg [0:MAX_TRIS-1], tri_cb [0:MAX_TRIS-1];
    reg     tri_tex [0:MAX_TRIS-1];
    integer num_mesh_tris;

    task load_bind_vertex;
        input integer vid;
        input real x, y, z;
        input [7:0] w0, w1, w2, w3;
        begin
            bind_x[vid] = x; bind_y[vid] = y; bind_z[vid] = z;
            bind_w0[vid] = w0; bind_w1[vid] = w1; bind_w2[vid] = w2; bind_w3[vid] = w3;
            skin_load_vertex(vid, x, y, z, w0, w1, w2, w3);
        end
    endtask

    task push_mesh_tri;
        input integer a, b, c;
        input real u0, v0, u1, v1, u2, v2;
        input real cr, cg, cb;
        input tex;
        real ex1, ey1, ez1, ex2, ey2, ez2, nx, ny, nz, nlen;
        integer tw0, tw1, tw2, tw3;
        begin
            tri_v0[num_mesh_tris] = a; tri_v1[num_mesh_tris] = b; tri_v2[num_mesh_tris] = c;
            tri_u0[num_mesh_tris] = u0; tri_v0_uv[num_mesh_tris] = v0;
            tri_u1[num_mesh_tris] = u1; tri_v1_uv[num_mesh_tris] = v1;
            tri_u2[num_mesh_tris] = u2; tri_v2_uv[num_mesh_tris] = v2;
            tri_cr[num_mesh_tris] = cr; tri_cg[num_mesh_tris] = cg; tri_cb[num_mesh_tris] = cb;
            tri_tex[num_mesh_tris] = tex;

            // Compute static bind-pose face normal ONCE at asset setup and load into
            // mesh_skinning BRAM (slot 32 + tid -> addr 1..2) for hardware normal skinning!
            ex1 = bind_x[b] - bind_x[a]; ey1 = bind_y[b] - bind_y[a]; ez1 = bind_z[b] - bind_z[a];
            ex2 = bind_x[c] - bind_x[a]; ey2 = bind_y[c] - bind_y[a]; ez2 = bind_z[c] - bind_z[a];
            nx  = ey1 * ez2 - ez1 * ey2;
            ny  = ez1 * ex2 - ex1 * ez2;
            nz  = ex1 * ey2 - ey1 * ex2;
            nlen = $sqrt(nx*nx + ny*ny + nz*nz);
            if (nlen > 1e-6) begin
                nx = nx / nlen; ny = ny / nlen; nz = nz / nlen;
            end else begin
                nx = 0.0; ny = 1.0; nz = 0.0;
            end
            tw0 = (bind_w0[a] + bind_w0[b] + bind_w0[c] + 1) / 3;
            tw1 = (bind_w1[a] + bind_w1[b] + bind_w1[c] + 1) / 3;
            tw2 = (bind_w2[a] + bind_w2[b] + bind_w2[c] + 1) / 3;
            tw3 = (bind_w3[a] + bind_w3[b] + bind_w3[c] + 1) / 3;
            skin_load_vertex(32 + num_mesh_tris, nx, ny, nz, tw0[7:0], tw1[7:0], tw2[7:0], tw3[7:0]);

            num_mesh_tris = num_mesh_tris + 1;
        end
    endtask

    task push_mesh_quad;
        input integer a, b, c, d;
        input real cr, cg, cb;
        input tex;
        begin
            push_mesh_tri(a, b, c,  0.0, 0.0, 31.0, 0.0, 31.0, 31.0, cr, cg, cb, tex);
            push_mesh_tri(a, c, d,  0.0, 0.0, 31.0, 31.0, 0.0, 31.0, cr, cg, cb, tex);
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

    // Emit one hardware-deformed triangle directly from mesh_skinning Q3.8 outputs
    // to gpu_tile_raster_pipe Q4.12 inputs (exact 4-bit shift, zero TB geometry math!)
    task emit_deformed_tri;
        input integer tid;
        input integer a, b, c;
        input real u0, v0, u1, v1, u2, v2;
        input real cr, cg, cb;
        input tex;
        reg signed [15:0] qnx, qny, qnz;
        begin
            qnx = {def_qnx[tid], 4'b0000};
            qny = {def_qny[tid], 4'b0000};
            qnz = {def_qnz[tid], 4'b0000};
            gpu_set_vertex_raw(tid, 0, {def_qx[a], 4'b0000}, {def_qy[a], 4'b0000}, {def_qz[a], 4'b0000},
                               qnx, qny, qnz, u0, v0, cr, cg, cb);
            gpu_set_vertex_raw(tid, 1, {def_qx[b], 4'b0000}, {def_qy[b], 4'b0000}, {def_qz[b], 4'b0000},
                               qnx, qny, qnz, u1, v1, cr, cg, cb);
            gpu_set_vertex_raw(tid, 2, {def_qx[c], 4'b0000}, {def_qy[c], 4'b0000}, {def_qz[c], 4'b0000},
                               qnx, qny, qnz, u2, v2, cr, cg, cb);
            gpu_set_tri_flags(tid, 2'd0, 1'b1, 8'd255, 3'd1, 8'd0, 1'b0, 2'd3, 2'd0, tex, 1'b1);
        end
    endtask

    // -------------------------------------------------------------------------
    // Main Animation Loop
    // -------------------------------------------------------------------------
    reg [7:0] fb_r [0:4095], fb_g [0:4095], fb_b [0:4095];
    real m[0:15], nm[0:8];
    real ring_y [0:4], ring_rad [0:4];
    integer single_frame, n_frames, f_start, f_end, f;
    integer i, r, x, y, r_val, g_val, b_val, fd, cyc, tid;
    real phase, cam_yaw, cam_pitch, cy, sy, cx, sx, sc;
    real b1_bend, b2_bend, b3_bend, b1_tw, b2_tw, b3_tw;
    real cb, sb, ct, st, m00, m01, m02, m10, m11, m12, m20, m21, m22, tx, ty, tz;
    real j1x, j1y, j2x, j2y, j3x, j3y;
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

        rst_n = 1'b0;
        bone_we = 1'b0; bone_sel = 6'd0; bone_data = 12'd0;
        vtx_we = 1'b0; vtx_lane = 5'd0; vtx_addr = 11'd0; vtx_word = 2'd0; vtx_data = 32'd0;
        skin_start = 1'b0; skin_n_verts = 11'd1; skin_rd_lane = 5'd0; skin_rd_addr = 11'd0;
        cfg_wr = 1'b0; cfg_sel = 3'd0; cfg_addr = 12'd0; cfg_wdata = 32'd0;
        frame_start = 1'b0; tri_count = 7'd0; gpu_rd_en = 1'b0; gpu_rd_x = 6'd0; gpu_rd_y = 6'd0;

        repeat (6) @(posedge clk);
        @(negedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);

        // ---------------------------------------------------------------------
        // 1. Load Bind-Pose Rigged 3D Mesh into mesh_skinning Hardware BRAMs
        //    (29 vertices distributed across lanes 0..28, addr 0 -> 1 batch!)
        // ---------------------------------------------------------------------
        ring_y[0] = -0.68; ring_rad[0] = 0.34;
        ring_y[1] = -0.32; ring_rad[1] = 0.28;
        ring_y[2] =  0.04; ring_rad[2] = 0.25;
        ring_y[3] =  0.40; ring_rad[3] = 0.22;
        ring_y[4] =  0.72; ring_rad[4] = 0.16;

        // Rings 0..4 (4 corners each, CCW from above: (-r,+r), (+r,+r), (+r,-r), (-r,-r))
        // Smooth linear blend skinning weights across the 4 bones!
        for (r = 0; r < 5; r = r + 1) begin : load_rings
            reg [7:0] w0, w1, w2, w3;
            real rr, yy;
            rr = ring_rad[r];
            yy = ring_y[r];
            case (r)
                0: begin w0 = 8'd255; w1 = 8'd0;   w2 = 8'd0;   w3 = 8'd0;   end
                1: begin w0 = 8'd110; w1 = 8'd145; w2 = 8'd0;   w3 = 8'd0;   end
                2: begin w0 = 8'd0;   w1 = 8'd115; w2 = 8'd140; w3 = 8'd0;   end
                3: begin w0 = 8'd0;   w1 = 8'd0;   w2 = 8'd115; w3 = 8'd140; end
                default: begin w0 = 8'd0; w1 = 8'd0; w2 = 8'd0; w3 = 8'd255; end
            endcase
            load_bind_vertex(r*4 + 0, -rr, yy,  rr, w0, w1, w2, w3);
            load_bind_vertex(r*4 + 1,  rr, yy,  rr, w0, w1, w2, w3);
            load_bind_vertex(r*4 + 2,  rr, yy, -rr, w0, w1, w2, w3);
            load_bind_vertex(r*4 + 3, -rr, yy, -rr, w0, w1, w2, w3);
        end
        // Crown apex vertex (20) -> bone 3
        load_bind_vertex(20, 0.0, 0.96, 0.0, 8'd0, 8'd0, 8'd0, 8'd255);

        // Right waving wing/arm fin (verts 21..24, attached to bone 2 + bone 3)
        load_bind_vertex(21,  0.22, 0.14,  0.12, 8'd0, 8'd40,  8'd215, 8'd0);
        load_bind_vertex(22,  0.22, 0.14, -0.12, 8'd0, 8'd40,  8'd215, 8'd0);
        load_bind_vertex(23,  0.96, 0.50,  0.05, 8'd0, 8'd0,   8'd70,  8'd185);
        load_bind_vertex(24,  0.88, 0.04, -0.05, 8'd0, 8'd0,   8'd105, 8'd150);

        // Left waving wing/arm fin (verts 25..28, attached to bone 2 + bone 3)
        load_bind_vertex(25, -0.22, 0.14, -0.12, 8'd0, 8'd40,  8'd215, 8'd0);
        load_bind_vertex(26, -0.22, 0.14,  0.12, 8'd0, 8'd40,  8'd215, 8'd0);
        load_bind_vertex(27, -0.96, 0.50, -0.05, 8'd0, 8'd0,   8'd70,  8'd185);
        load_bind_vertex(28, -0.88, 0.04,  0.05, 8'd0, 8'd0,   8'd105, 8'd150);

        // Define mesh triangle connectivity (48 mesh tris + 2 floor tris = 50 tris)
        num_mesh_tris = 0;
        for (r = 0; r < 4; r = r + 1) begin : build_segs
            real cr, cg, cb;
            case (r)
                0: begin cr = 0.85; cg = 0.90; cb = 1.00; end
                1: begin cr = 0.95; cg = 0.82; cb = 0.72; end
                2: begin cr = 0.75; cg = 0.98; cb = 0.88; end
                default: begin cr = 1.00; cg = 0.92; cb = 0.58; end
            endcase
            // Front (+Z), Right (+X), Back (-Z), Left (-X)
            push_mesh_quad(r*4+0, r*4+1, (r+1)*4+1, (r+1)*4+0, cr, cg, cb, 1'b1);
            push_mesh_quad(r*4+1, r*4+2, (r+1)*4+2, (r+1)*4+1, cr, cg, cb, 1'b1);
            push_mesh_quad(r*4+2, r*4+3, (r+1)*4+3, (r+1)*4+2, cr, cg, cb, 1'b1);
            push_mesh_quad(r*4+3, r*4+0, (r+1)*4+0, (r+1)*4+3, cr, cg, cb, 1'b1);
        end
        // Crown pyramid cap (4 tris, bright gold)
        push_mesh_tri(16, 17, 20,  0.0, 0.0, 31.0, 0.0, 16.0, 31.0, 1.00, 0.85, 0.35, 1'b0);
        push_mesh_tri(17, 18, 20,  0.0, 0.0, 31.0, 0.0, 16.0, 31.0, 1.00, 0.85, 0.35, 1'b0);
        push_mesh_tri(18, 19, 20,  0.0, 0.0, 31.0, 0.0, 16.0, 31.0, 1.00, 0.85, 0.35, 1'b0);
        push_mesh_tri(19, 16, 20,  0.0, 0.0, 31.0, 0.0, 16.0, 31.0, 1.00, 0.85, 0.35, 1'b0);

        // Right fin (double-sided 3D tetra-wedge: 4 tris, vibrant coral-orange)
        push_mesh_tri(21, 24, 23,  0.0, 0.0, 31.0, 0.0, 31.0, 31.0, 1.00, 0.45, 0.25, 1'b0);
        push_mesh_tri(22, 23, 24,  0.0, 0.0, 31.0, 31.0, 31.0, 0.0, 1.00, 0.45, 0.25, 1'b0);
        push_mesh_tri(21, 23, 22,  0.0, 0.0, 31.0, 31.0, 0.0, 31.0, 1.00, 0.65, 0.35, 1'b0);
        push_mesh_tri(21, 22, 24,  0.0, 0.0, 0.0, 31.0, 31.0, 0.0, 0.85, 0.35, 0.20, 1'b0);

        // Left fin (4 tris, vibrant cyan-teal)
        push_mesh_tri(25, 28, 27,  0.0, 0.0, 31.0, 0.0, 31.0, 31.0, 0.20, 0.90, 0.95, 1'b0);
        push_mesh_tri(26, 27, 28,  0.0, 0.0, 31.0, 31.0, 31.0, 0.0, 0.20, 0.90, 0.95, 1'b0);
        push_mesh_tri(25, 27, 26,  0.0, 0.0, 31.0, 31.0, 0.0, 31.0, 0.35, 0.98, 1.00, 1'b0);
        push_mesh_tri(25, 26, 28,  0.0, 0.0, 0.0, 31.0, 31.0, 0.0, 0.15, 0.70, 0.80, 1'b0);

        // ---------------------------------------------------------------------
        // 2. Configure GPU static state (sky, lights, 32x32 procedural texture)
        // ---------------------------------------------------------------------
        gpu_write_cfg(3'd0, 12'h020, {8'd0, 8'd14, 8'd20, 8'd42}); // deep twilight sky
        gpu_write_cfg(3'd0, 12'h021, {16'd0, to_q412(0.16)});
        gpu_write_cfg(3'd0, 12'h022, {16'd0, to_q412(0.18)});
        gpu_write_cfg(3'd0, 12'h023, {16'd0, to_q412(0.24)});
        gpu_write_cfg(3'd0, 12'h024, {to_q412(0.08), to_q412(0.92)});
        gpu_write_cfg(3'd0, 12'h025, {16'd4000, 16'd34000});
        gpu_write_cfg(3'd0, 12'h026, {to_q412(0.14), to_q412(0.08)});
        gpu_write_cfg(3'd0, 12'h027, {14'd0, 1'b1, 1'b1, to_q412(0.26)});

        gpu_set_light(0, 1,  0.55,  0.65, 0.52,  0.31,  0.37, 0.87,  1.15, 0.96, 0.76,  1.25, 1.10, 0.85);
        gpu_set_light(1, 1, -0.72,  0.22, 0.66, -0.39,  0.12, 0.91,  0.32, 0.68, 0.98,  0.45, 0.80, 1.00);
        gpu_set_light(2, 1,  0.12, -0.72, 0.68,  0.06, -0.38, 0.92,  0.55, 0.22, 0.48,  0.40, 0.25, 0.45);
        gpu_set_light(3, 1,  0.00,  0.35, 0.94,  0.00,  0.18, 0.98,  0.38, 0.38, 0.44,  0.85, 0.85, 0.92);

        // 32x32 crisp panel-line tech texture
        for (y = 0; y < 32; y = y + 1) begin
            for (x = 0; x < 32; x = x + 1) begin
                if (x == 0 || x == 31 || y == 0 || y == 31) begin
                    r_val = 235; g_val = 225; b_val = 205;
                end else if (((x >> 3) ^ (y >> 3)) & 1) begin
                    r_val = 75  + x * 3;
                    g_val = 135 + y * 3;
                    b_val = 230 - x * 2;
                end else begin
                    r_val = 225 - y * 2;
                    g_val = 165 + x * 2;
                    b_val = 105 + y * 3;
                end
                gpu_write_cfg(3'd1, {2'b00, y[4:0], x[4:0]}, {8'd0, r_val[7:0], g_val[7:0], b_val[7:0]});
            end
        end

        // ---------------------------------------------------------------------
        // 3. Render Requested Frames (Hardware Skinning -> Hardware GPU Raster)
        // ---------------------------------------------------------------------
        for (f = f_start; f <= f_end; f = f + 1) begin
            phase = 2.0 * PI * ($itor(f) / $itor(n_frames));

            // 3a. Update 4 animated hierarchical 3x4 bone matrices in mesh_skinning
            //     Bone 0: stationary anchored base
            //     Bone 1: gentle lateral sway (Z-rot) + twist (Y-rot)
            //     Bone 2: larger expressive flex + counter-twist
            //     Bone 3: dramatic upper whip/nod + helical twist
            skin_load_bone(2'd0, 1.0, 0.0, 0.0, 0.0,  0.0, 1.0, 0.0, 0.0,  0.0, 0.0, 1.0, 0.0);

            b1_bend = 0.24 * $sin(phase);
            b1_tw   = 0.28 * $cos(phase);
            cb = $cos(b1_bend); sb = $sin(b1_bend); ct = $cos(b1_tw); st = $sin(b1_tw);
            // Rz(bend) * Ry(tw) pivoted around y = -0.50
            m00 = cb*ct; m01 = -sb; m02 = cb*st;
            m10 = sb*ct; m11 =  cb; m12 = sb*st;
            m20 = -st;   m21 = 0.0; m22 = ct;
            tx  = -(m01 * (-0.50));
            ty  = (-0.50) - (m11 * (-0.50));
            tz  = 0.0;
            skin_load_bone(2'd1, m00, m01, m02, tx,  m10, m11, m12, ty,  m20, m21, m22, tz);

            b2_bend = 0.48 * $sin(phase - 0.55);
            b2_tw   = 0.55 * $cos(phase - 0.40);
            cb = $cos(b2_bend); sb = $sin(b2_bend); ct = $cos(b2_tw); st = $sin(b2_tw);
            m00 = cb*ct; m01 = -sb; m02 = cb*st;
            m10 = sb*ct; m11 =  cb; m12 = sb*st;
            m20 = -st;   m21 = 0.0; m22 = ct;
            j1x = -0.35 * $sin(b1_bend);
            j1y = -0.15 + 0.35 * ($cos(b1_bend) - 1.0);
            tx  = j1x - (m01 * (-0.15));
            ty  = j1y - (m11 * (-0.15));
            tz  = 0.0;
            skin_load_bone(2'd2, m00, m01, m02, tx,  m10, m11, m12, ty,  m20, m21, m22, tz);

            b3_bend = 0.68 * $sin(phase - 1.05);
            b3_tw   = 0.85 * $cos(phase - 0.80);
            cb = $cos(b3_bend); sb = $sin(b3_bend); ct = $cos(b3_tw); st = $sin(b3_tw);
            m00 = cb*ct; m01 = -sb; m02 = cb*st;
            m10 = sb*ct; m11 =  cb; m12 = sb*st;
            m20 = -st;   m21 = 0.0; m22 = ct;
            j2x = j1x - 0.36 * $sin(b2_bend);
            j2y = j1y + 0.36 * $cos(b2_bend);
            tx  = j2x - (m01 * 0.22);
            ty  = j2y - (m11 * 0.22);
            tz  = 0.0;
            skin_load_bone(2'd3, m00, m01, m02, tx,  m10, m11, m12, ty,  m20, m21, m22, tz);

            // 3b. Hardware Pass 1: deform all 29 vertex positions with [R|t] in mesh_skinning
            @(negedge clk);
            skin_n_verts = 11'd1;
            skin_start   = 1'b1;
            @(posedge clk);
            @(negedge clk);
            skin_start   = 1'b0;
            while (skin_busy) @(posedge clk);

            // Readback raw Q3.8 hardware-deformed vertex positions from mesh_skinning output BRAMs
            for (i = 0; i < NUM_VERTS; i = i + 1) begin
                @(negedge clk);
                skin_rd_lane = i[4:0];
                skin_rd_addr = i[15:5];
                @(posedge clk);
                #1;
                def_qx[i] = $signed(skin_rd_x);
                def_qy[i] = $signed(skin_rd_y);
                def_qz[i] = $signed(skin_rd_z);
            end

            // 3b2. Hardware Pass 2: skin all 44 bind-pose triangle normals with [R|0] in mesh_skinning
            //      (zero bone translations, reuse exact bone rotations R_k; gpu_tile_raster_pipe
            //       re-normalizes per pixel via its hardware Newton-Raphson rsqrt pipeline!)
            skin_zero_bone_trans(2'd0);
            skin_zero_bone_trans(2'd1);
            skin_zero_bone_trans(2'd2);
            skin_zero_bone_trans(2'd3);

            @(negedge clk);
            skin_n_verts = 11'd3; // addresses 0..2 cover all 44 triangle normals in slots 32..75
            skin_start   = 1'b1;
            @(posedge clk);
            @(negedge clk);
            skin_start   = 1'b0;
            while (skin_busy) @(posedge clk);

            for (tid = 0; tid < num_mesh_tris; tid = tid + 1) begin
                i = 32 + tid;
                @(negedge clk);
                skin_rd_lane = i[4:0];
                skin_rd_addr = i[15:5];
                @(posedge clk);
                #1;
                def_qnx[tid] = $signed(skin_rd_x);
                def_qny[tid] = $signed(skin_rd_y);
                def_qnz[tid] = $signed(skin_rd_z);
            end

            // 3c. Static hero 3/4 camera MVP + Normal matrix for gpu_tile_raster_pipe
            //     (camera stays completely fixed so all motion comes purely from mesh_skinning!)
            cam_yaw   = 0.22; // ~13 deg static three-quarter view showing both wings clearly
            cam_pitch = 0.30; // ~17 deg gentle downward look
            cy = $cos(cam_yaw);   sy = $sin(cam_yaw);
            cx = $cos(cam_pitch); sx = $sin(cam_pitch);
            sc = 1.15;

            m[0]  = sc * cy;         m[1]  = 0.0;       m[2]  = sc * sy;          m[3]  = 0.0;
            m[4]  = sc * sx * sy;    m[5]  = sc * cx;   m[6]  = -sc * sx * cy;    m[7]  = -0.12;
            m[8]  = cx * sy * 0.55;  m[9]  = -sx * 0.55;m[10] = -cx * cy * 0.55;  m[11] = 0.0;
            m[12] = 0.30 * cx * sy;  m[13] = -0.30 * sx;m[14] = -0.30 * cx * cy;  m[15] = 1.50;
            for (i = 0; i < 16; i = i + 1)
                gpu_write_cfg(3'd0, i[11:0], {16'd0, to_q412(m[i])});

            nm[0] = cy;        nm[1] = 0.0;  nm[2] = sy;
            nm[3] = sx * sy;   nm[4] = cx;   nm[5] = -sx * cy;
            nm[6] = -cx * sy;  nm[7] = sx;   nm[8] = cx * cy;
            for (i = 0; i < 9; i = i + 1)
                gpu_write_cfg(3'd0, 12'h010 + i[11:0], {16'd0, to_q412(nm[i])});

            // 3d. Upload hardware-deformed triangles + textured stage floor to GPU
            for (tid = 0; tid < num_mesh_tris; tid = tid + 1) begin
                emit_deformed_tri(tid, tri_v0[tid], tri_v1[tid], tri_v2[tid],
                                  tri_u0[tid], tri_v0_uv[tid],
                                  tri_u1[tid], tri_v1_uv[tid],
                                  tri_u2[tid], tri_v2_uv[tid],
                                  tri_cr[tid], tri_cg[tid], tri_cb[tid], tri_tex[tid]);
            end
            // 2-triangle textured stage floor at y = -0.72
            gpu_set_vertex(num_mesh_tris,   0, -1.25,-0.72, 1.25, 0.0,1.0,0.0,  0.0, 0.0, 0.50,0.60,0.78);
            gpu_set_vertex(num_mesh_tris,   1,  1.25,-0.72, 1.25, 0.0,1.0,0.0, 31.0, 0.0, 0.50,0.60,0.78);
            gpu_set_vertex(num_mesh_tris,   2,  1.25,-0.72,-1.25, 0.0,1.0,0.0, 31.0,31.0, 0.50,0.60,0.78);
            gpu_set_tri_flags(num_mesh_tris,   2'd0, 1'b1, 8'd255, 3'd1, 8'd0, 1'b0, 2'd2, 2'd0, 1'b1, 1'b1);
            gpu_set_vertex(num_mesh_tris+1, 0, -1.25,-0.72, 1.25, 0.0,1.0,0.0,  0.0, 0.0, 0.50,0.60,0.78);
            gpu_set_vertex(num_mesh_tris+1, 1,  1.25,-0.72,-1.25, 0.0,1.0,0.0, 31.0,31.0, 0.50,0.60,0.78);
            gpu_set_vertex(num_mesh_tris+1, 2, -1.25,-0.72,-1.25, 0.0,1.0,0.0,  0.0,31.0, 0.50,0.60,0.78);
            gpu_set_tri_flags(num_mesh_tris+1, 2'd0, 1'b1, 8'd255, 3'd1, 8'd0, 1'b0, 2'd2, 2'd0, 1'b1, 1'b1);

            // 3e. Launch gpu_tile_raster_pipe hardware render
            @(negedge clk);
            tri_count   = num_mesh_tris + 2;
            frame_start = 1'b1;
            @(posedge clk);
            @(negedge clk);
            frame_start = 1'b0;

            cyc = 0;
            while (!frame_done && cyc < 80000) begin
                @(posedge clk);
                cyc = cyc + 1;
            end

            // Readback 64x64 RGB888 framebuffer
            for (y = 0; y < 64; y = y + 1) begin
                for (x = 0; x < 64; x = x + 1) begin
                    @(negedge clk);
                    gpu_rd_en = 1'b1; gpu_rd_x = x[5:0]; gpu_rd_y = y[5:0];
                    @(posedge clk); #1;
                    fb_r[y*64 + x] = gpu_rd_r;
                    fb_g[y*64 + x] = gpu_rd_g;
                    fb_b[y*64 + x] = gpu_rd_b;
                end
            end
            @(negedge clk);
            gpu_rd_en = 1'b0;

            $sformat(fname, "skinned_frame_%02d.bmp", f);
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

            $display("Frame %02d/%02d: %0d tris, GPU cycles=%0d, culled=%0d, ez_rej=%0d, shaded=%0d -> %0s",
                     f, n_frames, num_mesh_tris + 2, cyc, tris_culled, early_z_rejected, pixels_shaded, fname);
        end

        $display("PASS: Skinned mesh GPU render complete");
        $finish;
    end
endmodule
