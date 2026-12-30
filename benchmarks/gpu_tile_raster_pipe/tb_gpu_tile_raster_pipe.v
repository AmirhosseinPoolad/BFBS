// =============================================================================
// tb_gpu_tile_raster_pipe.v
// Self-checking testbench for gpu_tile_raster_pipe at full 64x64 resolution
// against an independent floating-point (real) software tile-based reference.
// Pure Verilog-2005 (zero warnings under iverilog -g2005 -Wall).
// =============================================================================
module tb_gpu_tile_raster_pipe;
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
    reg  [5:0]  rd_x;
    reg  [5:0]  rd_y;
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

    // -------------------------------------------------------------------------
    // Software Reference Storage (Independent double-precision real model)
    // -------------------------------------------------------------------------
    real ref_mvp  [0:15];
    real ref_nmat [0:8];
    integer ref_tex_r [0:1023];
    integer ref_tex_g [0:1023];
    integer ref_tex_b [0:1023];

    integer ref_l_en  [0:3];
    real    ref_lx    [0:3];
    real    ref_ly    [0:3];
    real    ref_lz    [0:3];
    real    ref_hx    [0:3];
    real    ref_hy    [0:3];
    real    ref_hz    [0:3];
    real    ref_ldr   [0:3];
    real    ref_ldg   [0:3];
    real    ref_ldb   [0:3];
    real    ref_lsr   [0:3];
    real    ref_lsg   [0:3];
    real    ref_lsb   [0:3];

    real    ref_amb_r, ref_amb_g, ref_amb_b;
    real    ref_ks, ref_f0;
    integer ref_fog_en, ref_fog_start, ref_fog_inv;
    real    ref_fog_r, ref_fog_g, ref_fog_b;
    integer ref_clr_r, ref_clr_g, ref_clr_b;

    // Reference triangle database (up to 4 triangles)
    real    tri_vx  [0:11];
    real    tri_vy  [0:11];
    real    tri_vz  [0:11];
    real    tri_vnx [0:11];
    real    tri_vny [0:11];
    real    tri_vnz [0:11];
    real    tri_vu  [0:11];
    real    tri_vv  [0:11];
    real    tri_vr  [0:11];
    real    tri_vg  [0:11];
    real    tri_vb  [0:11];
    integer tri_flg [0:3];

    // Reference 64x64 Framebuffer and Depth buffer
    integer ref_fb_r [0:4095];
    integer ref_fb_g [0:4095];
    integer ref_fb_b [0:4095];
    integer ref_zbuf [0:4095];
    integer ref_culled;
    integer ref_ez_rej;
    integer ref_shaded;

    // -------------------------------------------------------------------------
    // Helper Tasks for Bus Writes
    // -------------------------------------------------------------------------
    task write_cfg;
        input [2:0]  sel;
        input [11:0] addr;
        input [31:0] data;
        begin
            @(negedge clk);
            cfg_wr    = 1'b1;
            cfg_sel   = sel;
            cfg_addr  = addr;
            cfg_wdata = data;
            @(posedge clk);
            @(negedge clk);
            cfg_wr    = 1'b0;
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
        input integer tid;
        input integer vid;
        input real x, y, z;
        input real nx, ny, nz;
        input real u, v;
        input real vr, vg, vb;
        integer idx;
        reg [4:0] wbase;
        reg [15:0] qx, qy, qz, qnx, qny, qnz, qu, qv, qvr, qvg, qvb;
        begin
            idx   = tid * 3 + vid;
            wbase = vid * 6;
            qx  = to_q412(x);  qy  = to_q412(y);  qz  = to_q412(z);
            qnx = to_q412(nx); qny = to_q412(ny); qnz = to_q412(nz);
            qu  = to_q88(u);   qv  = to_q88(v);
            qvr = to_q412(vr); qvg = to_q412(vg); qvb = to_q412(vb);

            // Store quantized real inputs so reference sees exact same input vertices
            tri_vx[idx]  = $signed(qx)  / 4096.0;
            tri_vy[idx]  = $signed(qy)  / 4096.0;
            tri_vz[idx]  = $signed(qz)  / 4096.0;
            tri_vnx[idx] = $signed(qnx) / 4096.0;
            tri_vny[idx] = $signed(qny) / 4096.0;
            tri_vnz[idx] = $signed(qnz) / 4096.0;
            tri_vu[idx]  = $signed(qu)  / 256.0;
            tri_vv[idx]  = $signed(qv)  / 256.0;
            tri_vr[idx]  = $signed(qvr) / 4096.0;
            tri_vg[idx]  = $signed(qvg) / 4096.0;
            tri_vb[idx]  = $signed(qvb) / 4096.0;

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
        input [1:0]   blend_mode;
        input         z_write_en;
        input [7:0]   alpha;
        input [2:0]   depth_func;
        input [7:0]   stencil_ref;
        input         stencil_en;
        input [1:0]   shininess_sel;
        input [1:0]   tex_mode;
        input         tex_en;
        input         cull_en;
        reg [31:0] fw;
        begin
            fw = {3'b000, blend_mode, z_write_en, alpha, depth_func,
                  stencil_ref, stencil_en, shininess_sel, tex_mode, tex_en, cull_en};
            tri_flg[tid] = fw;
            write_cfg(3'd2, {1'b0, tid[5:0], 5'd18}, fw);
        end
    endtask

    task set_light;
        input integer lid;
        input integer en;
        input real lx, ly, lz;
        input real hx, hy, hz;
        input real ldr, ldg, ldb;
        input real lsr, lsg, lsb;
        reg [15:0] qlx, qly, qlz, qhx, qhy, qhz;
        reg [15:0] qdr, qdg, qdb, qsr, qsg, qsb;
        reg [11:0] base;
        begin
            qlx = to_q412(lx);  qly = to_q412(ly);  qlz = to_q412(lz);
            qhx = to_q412(hx);  qhy = to_q412(hy);  qhz = to_q412(hz);
            qdr = to_q412(ldr); qdg = to_q412(ldg); qdb = to_q412(ldb);
            qsr = to_q412(lsr); qsg = to_q412(lsg); qsb = to_q412(lsb);

            ref_l_en[lid] = en;
            ref_lx[lid]  = $signed(qlx) / 4096.0;
            ref_ly[lid]  = $signed(qly) / 4096.0;
            ref_lz[lid]  = $signed(qlz) / 4096.0;
            ref_hx[lid]  = $signed(qhx) / 4096.0;
            ref_hy[lid]  = $signed(qhy) / 4096.0;
            ref_hz[lid]  = $signed(qhz) / 4096.0;
            ref_ldr[lid] = qdr / 4096.0;
            ref_ldg[lid] = qdg / 4096.0;
            ref_ldb[lid] = qdb / 4096.0;
            ref_lsr[lid] = qsr / 4096.0;
            ref_lsg[lid] = qsg / 4096.0;
            ref_lsb[lid] = qsb / 4096.0;

            base = 12'h040 + (lid << 4);
            write_cfg(3'd0, base + 12'd0, {15'd0, en[0], qlx});
            write_cfg(3'd0, base + 12'd1, {qlz, qly});
            write_cfg(3'd0, base + 12'd2, {qhy, qhx});
            write_cfg(3'd0, base + 12'd3, {16'd0, qhz});
            write_cfg(3'd0, base + 12'd4, {qdg, qdr});
            write_cfg(3'd0, base + 12'd5, {qsr, qdb});
            write_cfg(3'd0, base + 12'd6, {qsb, qsg});
        end
    endtask

    // -------------------------------------------------------------------------
    // Independent Floating-Point (real) Golden Software Tile-Based Renderer
    // -------------------------------------------------------------------------
    function real clamp_r;
        input real x, lo, hi;
        begin
            if (x < lo)      clamp_r = lo;
            else if (x > hi) clamp_r = hi;
            else             clamp_r = x;
        end
    endfunction

    task run_golden_renderer;
        input integer num_tris;
        integer i, t, v, px, py, k, pidx;
        real cx_r, cy_r, cz_r, cw_r;
        real ndx, ndy, ndz;
        integer sx[0:2], sy[0:2], sz[0:2];
        real    tnx[0:2], tny[0:2], tnz[0:2];
        real    tu[0:2], tv[0:2], tvr[0:2], tvg[0:2], tvb[0:2];
        integer a0, b0, c0, a1, b1, c1, a2, b2, c2, area;
        integer tl0, tl1, tl2;
        integer e0, e1, e2, cov, cx_sub, cy_sub;
        real    w0, w1, w2;
        integer z_pix, z_pass;
        real    nx, ny, nz, nlen;
        real    u_p, v_p, vr_p, vg_p, vb_p;
        integer u0i, u1i, v0i, v1i;
        real    fx, fy, t_r, t_g, t_b;
        real    alb_r, alb_g, alb_b;
        real    ndl, ndh, omh, spow, fres, diff_w, spec_w;
        real    sdr, sdg, sdb, ssr, ssg, ssb;
        real    hdr_r, hdr_g, hdr_b, fog_f;
        integer sr_8, sg_8, sb_8, dr_8, dg_8, db_8;
        integer flg, cull_en, tex_en, tex_mode, shin, dfunc, alpha, zw_en, bmode;
        real    a_eff;
        integer tmp;
        begin
            // Clear golden framebuffer & depth buffer
            for (i = 0; i < 4096; i = i + 1) begin
                ref_fb_r[i] = ref_clr_r;
                ref_fb_g[i] = ref_clr_g;
                ref_fb_b[i] = ref_clr_b;
                ref_zbuf[i] = 65535;
            end
            ref_culled = 0;
            ref_ez_rej = 0;
            ref_shaded = 0;

            for (t = 0; t < num_tris; t = t + 1) begin
                flg      = tri_flg[t];
                cull_en  = flg & 1;
                tex_en   = (flg >> 1) & 1;
                tex_mode = (flg >> 2) & 3;
                shin     = (flg >> 4) & 3;
                dfunc    = (flg >> 15) & 7;
                alpha    = (flg >> 18) & 255;
                zw_en    = (flg >> 26) & 1;
                bmode    = (flg >> 27) & 3;

                // Stage 1: Vertex transform in floating point
                for (v = 0; v < 3; v = v + 1) begin
                    i = t * 3 + v;
                    cx_r = ref_mvp[0]*tri_vx[i] + ref_mvp[1]*tri_vy[i] + ref_mvp[2]*tri_vz[i] + ref_mvp[3];
                    cy_r = ref_mvp[4]*tri_vx[i] + ref_mvp[5]*tri_vy[i] + ref_mvp[6]*tri_vz[i] + ref_mvp[7];
                    cz_r = ref_mvp[8]*tri_vx[i] + ref_mvp[9]*tri_vy[i] + ref_mvp[10]*tri_vz[i] + ref_mvp[11];
                    cw_r = ref_mvp[12]*tri_vx[i] + ref_mvp[13]*tri_vy[i] + ref_mvp[14]*tri_vz[i] + ref_mvp[15];

                    ndx = clamp_r(cx_r / cw_r, -4.0, 3.99975);
                    ndy = clamp_r(cy_r / cw_r, -4.0, 3.99975);
                    ndz = clamp_r(cz_r / cw_r, -4.0, 3.99975);

                    // Match Q12.2 screen mapping (ndc in [-1,1] -> [0,256])
                    sx[v] = $rtoi($floor((ndx + 1.0) * 128.0));
                    sy[v] = $rtoi($floor((1.0 - ndy) * 128.0));
                    tmp   = $rtoi($floor((ndz + 1.0) * 32768.0));
                    if (tmp < 0) tmp = 0;
                    if (tmp > 65535) tmp = 65535;
                    sz[v] = tmp;

                    tnx[v] = ref_nmat[0]*tri_vnx[i] + ref_nmat[1]*tri_vny[i] + ref_nmat[2]*tri_vnz[i];
                    tny[v] = ref_nmat[3]*tri_vnx[i] + ref_nmat[4]*tri_vny[i] + ref_nmat[5]*tri_vnz[i];
                    tnz[v] = ref_nmat[6]*tri_vnx[i] + ref_nmat[7]*tri_vny[i] + ref_nmat[8]*tri_vnz[i];
                    tu[v]  = tri_vu[i];
                    tv[v]  = tri_vv[i];
                    tvr[v] = tri_vr[i];
                    tvg[v] = tri_vg[i];
                    tvb[v] = tri_vb[i];
                end

                a0 = sy[2] - sy[1]; b0 = sx[1] - sx[2]; c0 = -(a0*sx[1] + b0*sy[1]);
                a1 = sy[0] - sy[2]; b1 = sx[2] - sx[0]; c1 = -(a1*sx[2] + b1*sy[2]);
                a2 = sy[1] - sy[0]; b2 = sx[0] - sx[1]; c2 = -(a2*sx[0] + b2*sy[0]);
                area = a0*sx[0] + b0*sy[0] + c0;

                if (area <= 0 && cull_en) begin
                    ref_culled = ref_culled + 1;
                end else if (area != 0) begin
                    if (area < 0) begin
                        a0 = -a0; b0 = -b0; c0 = -c0;
                        a1 = -a1; b1 = -b1; c1 = -c1;
                        a2 = -a2; b2 = -b2; c2 = -c2;
                        area = -area;
                    end
                    tl0 = (a0 > 0) || (a0 == 0 && b0 > 0);
                    tl1 = (a1 > 0) || (a1 == 0 && b1 > 0);
                    tl2 = (a2 > 0) || (a2 == 0 && b2 > 0);

                    // Sweep all 64x64 pixels
                    for (py = 0; py < 64; py = py + 1) begin
                        for (px = 0; px < 64; px = px + 1) begin
                            cx_sub = 4 * px + 2;
                            cy_sub = 4 * py + 2;
                            e0 = a0 * cx_sub + b0 * cy_sub + c0;
                            e1 = a1 * cx_sub + b1 * cy_sub + c1;
                            e2 = a2 * cx_sub + b2 * cy_sub + c2;
                            cov = (tl0 ? (e0 >= 0) : (e0 > 0))
                               && (tl1 ? (e1 >= 0) : (e1 > 0))
                               && (tl2 ? (e2 >= 0) : (e2 > 0));
                            if (cov) begin
                                pidx = py * 64 + px;
                                w0 = (1.0 * e0) / (1.0 * area);
                                w1 = (1.0 * e1) / (1.0 * area);
                                w2 = 1.0 - w0 - w1;

                                z_pix = $rtoi(w0*sz[0] + w1*sz[1] + w2*sz[2] + 0.5);
                                if (z_pix < 0) z_pix = 0;
                                if (z_pix > 65535) z_pix = 65535;

                                case (dfunc)
                                    0: z_pass = 0;
                                    1: z_pass = (z_pix <  ref_zbuf[pidx]);
                                    2: z_pass = (z_pix == ref_zbuf[pidx]);
                                    3: z_pass = (z_pix <= ref_zbuf[pidx]);
                                    4: z_pass = (z_pix >  ref_zbuf[pidx]);
                                    5: z_pass = (z_pix != ref_zbuf[pidx]);
                                    6: z_pass = (z_pix >= ref_zbuf[pidx]);
                                    default: z_pass = 1;
                                endcase

                                if (!z_pass) begin
                                    ref_ez_rej = ref_ez_rej + 1;
                                end else begin
                                    ref_shaded = ref_shaded + 1;
                                    if (zw_en) ref_zbuf[pidx] = z_pix;

                                    // Interpolate attributes
                                    nx   = w0*tnx[0] + w1*tnx[1] + w2*tnx[2];
                                    ny   = w0*tny[0] + w1*tny[1] + w2*tny[2];
                                    nz   = w0*tnz[0] + w1*tnz[1] + w2*tnz[2];
                                    u_p  = w0*tu[0]  + w1*tu[1]  + w2*tu[2];
                                    v_p  = w0*tv[0]  + w1*tv[1]  + w2*tv[2];
                                    vr_p = clamp_r(w0*tvr[0] + w1*tvr[1] + w2*tvr[2], 0.0, 1.0);
                                    vg_p = clamp_r(w0*tvg[0] + w1*tvg[1] + w2*tvg[2], 0.0, 1.0);
                                    vb_p = clamp_r(w0*tvb[0] + w1*tvb[1] + w2*tvb[2], 0.0, 1.0);

                                    // Renormalize normal with exact floating-point sqrt
                                    nlen = $sqrt(nx*nx + ny*ny + nz*nz);
                                    if (nlen > 1.0e-6) begin
                                        nx = nx / nlen;
                                        ny = ny / nlen;
                                        nz = nz / nlen;
                                    end else begin
                                        nx = 0.0; ny = 0.0; nz = 0.0;
                                    end

                                    // Bilinear texture lookup
                                    if (tex_en) begin
                                        if (tex_mode == 1) begin
                                            if (u_p <= 0.0) begin u0i = 0; u1i = 0; fx = 0.0; end
                                            else if (u_p >= 31.0) begin u0i = 31; u1i = 31; fx = 0.0; end
                                            else begin
                                                u0i = $rtoi($floor(u_p));
                                                u1i = (u0i == 31) ? 31 : (u0i + 1);
                                                fx  = u_p - u0i;
                                            end
                                            if (v_p <= 0.0) begin v0i = 0; v1i = 0; fy = 0.0; end
                                            else if (v_p >= 31.0) begin v0i = 31; v1i = 31; fy = 0.0; end
                                            else begin
                                                v0i = $rtoi($floor(v_p));
                                                v1i = (v0i == 31) ? 31 : (v0i + 1);
                                                fy  = v_p - v0i;
                                            end
                                        end else begin
                                            tmp = $rtoi($floor(u_p));
                                            fx  = u_p - tmp;
                                            u0i = ((tmp % 32) + 32) % 32;
                                            u1i = (u0i + 1) % 32;
                                            tmp = $rtoi($floor(v_p));
                                            fy  = v_p - tmp;
                                            v0i = ((tmp % 32) + 32) % 32;
                                            v1i = (v0i + 1) % 32;
                                        end

                                        t_r = (1.0-fx)*(1.0-fy)*ref_tex_r[v0i*32 + u0i]
                                            + fx*(1.0-fy)*ref_tex_r[v0i*32 + u1i]
                                            + (1.0-fx)*fy*ref_tex_r[v1i*32 + u0i]
                                            + fx*fy*ref_tex_r[v1i*32 + u1i];
                                        t_g = (1.0-fx)*(1.0-fy)*ref_tex_g[v0i*32 + u0i]
                                            + fx*(1.0-fy)*ref_tex_g[v0i*32 + u1i]
                                            + (1.0-fx)*fy*ref_tex_g[v1i*32 + u0i]
                                            + fx*fy*ref_tex_g[v1i*32 + u1i];
                                        t_b = (1.0-fx)*(1.0-fy)*ref_tex_b[v0i*32 + u0i]
                                            + fx*(1.0-fy)*ref_tex_b[v0i*32 + u1i]
                                            + (1.0-fx)*fy*ref_tex_b[v1i*32 + u0i]
                                            + fx*fy*ref_tex_b[v1i*32 + u1i];
                                        alb_r = (t_r / 255.0) * vr_p;
                                        alb_g = (t_g / 255.0) * vg_p;
                                        alb_b = (t_b / 255.0) * vb_p;
                                    end else begin
                                        alb_r = vr_p;
                                        alb_g = vg_p;
                                        alb_b = vb_p;
                                    end

                                    // 4-Light Energy-Conserving Blinn-Phong + Schlick Fresnel
                                    sdr = ref_amb_r; sdg = ref_amb_g; sdb = ref_amb_b;
                                    ssr = 0.0;       ssg = 0.0;       ssb = 0.0;
                                    for (k = 0; k < 4; k = k + 1) begin
                                        if (ref_l_en[k]) begin
                                            ndl = clamp_r(nx*ref_lx[k] + ny*ref_ly[k] + nz*ref_lz[k], 0.0, 1.0);
                                            ndh = clamp_r(nx*ref_hx[k] + ny*ref_hy[k] + nz*ref_hz[k], 0.0, 1.0);
                                            omh = 1.0 - ndh;
                                            if      (shin == 0) spow = ndh;
                                            else if (shin == 1) spow = ndh * ndh;
                                            else if (shin == 2) spow = ndh * ndh * ndh * ndh;
                                            else                spow = ndh * ndh * ndh * ndh * ndh * ndh * ndh * ndh;
                                            fres   = clamp_r(ref_f0 + (1.0 - ref_f0) * (omh*omh*omh*omh*omh), 0.0, 1.0);
                                            diff_w = ndl * (1.0 - fres);
                                            spec_w = spow * fres;
                                            sdr = sdr + diff_w * ref_ldr[k];
                                            sdg = sdg + diff_w * ref_ldg[k];
                                            sdb = sdb + diff_w * ref_ldb[k];
                                            ssr = ssr + spec_w * ref_lsr[k];
                                            ssg = ssg + spec_w * ref_lsg[k];
                                            ssb = ssb + spec_w * ref_lsb[k];
                                        end
                                    end

                                    hdr_r = alb_r * sdr + ref_ks * ssr;
                                    hdr_g = alb_g * sdg + ref_ks * ssg;
                                    hdr_b = alb_b * sdb + ref_ks * ssb;

                                    // Linear Depth Fog
                                    if (ref_fog_en && z_pix > ref_fog_start) begin
                                        fog_f = clamp_r(((z_pix - ref_fog_start) * (1.0 * ref_fog_inv)) / 268435456.0, 0.0, 1.0);
                                        hdr_r = hdr_r + (ref_fog_r - hdr_r) * fog_f;
                                        hdr_g = hdr_g + (ref_fog_g - hdr_g) * fog_f;
                                        hdr_b = hdr_b + (ref_fog_b - hdr_b) * fog_f;
                                    end

                                    // Linear Q4.12 -> 8-bit RGB
                                    sr_8 = $rtoi(clamp_r(hdr_r, 0.0, 1.0) * 255.0 + 0.5);
                                    sg_8 = $rtoi(clamp_r(hdr_g, 0.0, 1.0) * 255.0 + 0.5);
                                    sb_8 = $rtoi(clamp_r(hdr_b, 0.0, 1.0) * 255.0 + 0.5);

                                    // Alpha Blending ROP
                                    dr_8 = ref_fb_r[pidx];
                                    dg_8 = ref_fb_g[pidx];
                                    db_8 = ref_fb_b[pidx];
                                    a_eff = (alpha == 255) ? 1.0 : (alpha / 256.0);

                                    if (bmode == 0) begin
                                        ref_fb_r[pidx] = sr_8;
                                        ref_fb_g[pidx] = sg_8;
                                        ref_fb_b[pidx] = sb_8;
                                    end else if (bmode == 1) begin
                                        ref_fb_r[pidx] = $rtoi(sr_8 * a_eff + dr_8 * (1.0 - a_eff) + 0.5);
                                        ref_fb_g[pidx] = $rtoi(sg_8 * a_eff + dg_8 * (1.0 - a_eff) + 0.5);
                                        ref_fb_b[pidx] = $rtoi(sb_8 * a_eff + db_8 * (1.0 - a_eff) + 0.5);
                                    end else if (bmode == 2) begin
                                        tmp = $rtoi(sr_8 * a_eff + dr_8 + 0.5);
                                        ref_fb_r[pidx] = (tmp > 255) ? 255 : tmp;
                                        tmp = $rtoi(sg_8 * a_eff + dg_8 + 0.5);
                                        ref_fb_g[pidx] = (tmp > 255) ? 255 : tmp;
                                        tmp = $rtoi(sb_8 * a_eff + db_8 + 0.5);
                                        ref_fb_b[pidx] = (tmp > 255) ? 255 : tmp;
                                    end else begin
                                        ref_fb_r[pidx] = (sr_8 * dr_8 + 128) / 256;
                                        ref_fb_g[pidx] = (sg_8 * dg_8 + 128) / 256;
                                        ref_fb_b[pidx] = (sb_8 * db_8 + 128) / 256;
                                    end
                                end
                            end
                        end
                    end
                end
            end
        end
    endtask

    // -------------------------------------------------------------------------
    // Main Verification Sequence
    // -------------------------------------------------------------------------
    integer x, y, i, cycles;
    integer err_r, err_g, err_b, max_err, mismatches;
    integer r_val, g_val, b_val;
    integer pidx;
    reg [15:0] qv;

    initial begin
        rst_n       = 1'b0;
        cfg_wr      = 1'b0;
        cfg_sel     = 3'd0;
        cfg_addr    = 12'd0;
        cfg_wdata   = 32'd0;
        frame_start = 1'b0;
        tri_count   = 7'd0;
        rd_en       = 1'b0;
        rd_x        = 6'd0;
        rd_y        = 6'd0;

        repeat (6) @(posedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);

        // 1. Program 4x4 MVP Matrix (mild perspective w = 1.0 + 0.25*z + slight XY scale)
        //    Row 0: [1.0,  0.0,  0.0,  0.0]
        //    Row 1: [0.0,  1.0,  0.0,  0.0]
        //    Row 2: [0.0,  0.0,  1.0,  0.0]
        //    Row 3: [0.0,  0.0,  0.25, 1.0]
        for (i = 0; i < 16; i = i + 1) ref_mvp[i] = 0.0;
        ref_mvp[0]  = 1.0;
        ref_mvp[5]  = 1.0;
        ref_mvp[10] = 1.0;
        ref_mvp[14] = 0.25;
        ref_mvp[15] = 1.0;
        for (i = 0; i < 16; i = i + 1) begin
            qv = to_q412(ref_mvp[i]);
            ref_mvp[i] = $signed(qv) / 4096.0;
            write_cfg(3'd0, i[11:0], {16'd0, qv});
        end

        // 2. Program 3x3 Normal Matrix (slight Y-axis rotation: cos=0.96, sin=0.28)
        for (i = 0; i < 9; i = i + 1) ref_nmat[i] = 0.0;
        ref_nmat[0] =  0.96; ref_nmat[2] =  0.28;
        ref_nmat[4] =  1.00;
        ref_nmat[6] = -0.28; ref_nmat[8] =  0.96;
        for (i = 0; i < 9; i = i + 1) begin
            qv = to_q412(ref_nmat[i]);
            ref_nmat[i] = $signed(qv) / 4096.0;
            write_cfg(3'd0, 12'h010 + i[11:0], {16'd0, qv});
        end

        // 3. Program Clear Color, Material, Ambient, Depth Fog (linear mode)
        ref_clr_r = 16; ref_clr_g = 24; ref_clr_b = 48;
        write_cfg(3'd0, 12'h020, {8'd0, 8'd16, 8'd24, 8'd48});

        ref_amb_r = 0.125; ref_amb_g = 0.125; ref_amb_b = 0.15625;
        write_cfg(3'd0, 12'h021, {16'd0, to_q412(ref_amb_r)});
        write_cfg(3'd0, 12'h022, {16'd0, to_q412(ref_amb_g)});
        write_cfg(3'd0, 12'h023, {16'd0, to_q412(ref_amb_b)});

        ref_ks = 0.75; ref_f0 = 0.0625;
        write_cfg(3'd0, 12'h024, {to_q412(ref_f0), to_q412(ref_ks)});

        ref_fog_en    = 1;
        ref_fog_start = 36000;
        ref_fog_inv   = 8192;
        ref_fog_r     = 0.25; ref_fog_g = 0.3125; ref_fog_b = 0.4375;
        write_cfg(3'd0, 12'h025, {16'd8192, 16'd36000});
        write_cfg(3'd0, 12'h026, {to_q412(ref_fog_g), to_q412(ref_fog_r)});
        write_cfg(3'd0, 12'h027, {14'd0, 1'b0, 1'b1, to_q412(ref_fog_b)}); // fog_en=1, tonemap_en=0

        // 4. Program 4 Dynamic Lights (warm key, cool fill, rim, overhead specular)
        set_light(0, 1,  0.577,  0.577, 0.577,  0.325,  0.325, 0.888,  0.75, 0.65, 0.50,  0.90, 0.85, 0.70);
        set_light(1, 1, -0.600,  0.300, 0.742, -0.321,  0.161, 0.933,  0.25, 0.40, 0.65,  0.30, 0.45, 0.75);
        set_light(2, 1,  0.000, -0.707, 0.707,  0.000, -0.383, 0.924,  0.30, 0.20, 0.35,  0.40, 0.30, 0.45);
        set_light(3, 1,  0.200,  0.200, 0.959,  0.101,  0.101, 0.990,  0.35, 0.35, 0.35,  0.60, 0.60, 0.60);

        // 5. Load 32x32 RGB888 Texture (smooth gradient + checkerboard pattern)
        for (y = 0; y < 32; y = y + 1) begin
            for (x = 0; x < 32; x = x + 1) begin
                if (((x >> 2) ^ (y >> 2)) & 1) begin
                    r_val = 96  + x * 4;
                    g_val = 64  + y * 5;
                    b_val = 180 - x * 2;
                end else begin
                    r_val = 220 - y * 3;
                    g_val = 192 - x * 3;
                    b_val = 80  + y * 4;
                end
                ref_tex_r[y*32 + x] = r_val;
                ref_tex_g[y*32 + x] = g_val;
                ref_tex_b[y*32 + x] = b_val;
                write_cfg(3'd1, {2'b00, y[4:0], x[4:0]}, {8'd0, r_val[7:0], g_val[7:0], b_val[7:0]});
            end
        end

        // 6. Load 4-Triangle 3D Scene spanning multiple tiles
        // Triangle 0: Near Opaque Textured Lit Triangle (CCW front-facing, z = -0.25 => w = 0.9375)
        set_vertex(0, 0, -0.60, -0.50, -0.25,  -0.30, -0.20, 0.93,   2.0,  2.0,  1.00, 0.95, 0.90);
        set_vertex(0, 1,  0.65, -0.45, -0.25,   0.35, -0.15, 0.92,  29.0,  3.0,  0.90, 1.00, 0.95);
        set_vertex(0, 2, -0.05,  0.70, -0.25,   0.00,  0.40, 0.91,  15.5, 29.0,  0.95, 0.92, 1.00);
        set_tri_flags(0, 2'd0, 1'b1, 8'd255, 3'd1, 8'd0, 1'b0, 2'd3, 2'd0, 1'b1, 1'b1);

        // Triangle 1: Farther Overlapping Occluded Triangle (CCW front-facing, z = +0.50 => w = 1.125)
        // Larger footprint: center occluded by Tri 0 (Early-Z rejected!), outer wings visible + depth fog!
        set_vertex(1, 0, -0.85, -0.75,  0.50,  -0.20, -0.20, 0.96,   0.0,  0.0,  0.80, 0.95, 1.00);
        set_vertex(1, 1,  0.85, -0.70,  0.50,   0.20, -0.20, 0.96,  31.0,  0.0,  1.00, 0.85, 0.80);
        set_vertex(1, 2,  0.10,  0.85,  0.50,   0.00,  0.25, 0.96,  16.0, 31.0,  0.85, 1.00, 0.85);
        set_tri_flags(1, 2'd0, 1'b1, 8'd255, 3'd1, 8'd0, 1'b0, 2'd2, 2'd1, 1'b1, 1'b1);

        // Triangle 2: Backfacing Triangle (CW in NDC -> must be culled! tris_culled == 1)
        set_vertex(2, 0, -0.50, -0.50, -0.50,   0.00,  0.00, 1.00,   0.0,  0.0,  1.00, 0.00, 0.00);
        set_vertex(2, 1,  0.00,  0.50, -0.50,   0.00,  0.00, 1.00,  16.0, 31.0,  1.00, 0.00, 0.00);
        set_vertex(2, 2,  0.50, -0.50, -0.50,   0.00,  0.00, 1.00,  31.0,  0.0,  1.00, 0.00, 0.00);
        set_tri_flags(2, 2'd0, 1'b1, 8'd255, 3'd1, 8'd0, 1'b0, 2'd1, 2'd0, 1'b0, 1'b1);

        // Triangle 3: Semi-Transparent Alpha-Blended Foreground Glass Triangle (z = -0.50 => w = 0.875)
        // alpha = 128 (50%), blend_mode = 1, z_write_en = 0, overlaps Tri 0, Tri 1, and background!
        set_vertex(3, 0, -0.70, -0.10, -0.50,  -0.15,  0.10, 0.98,   0.0,  0.0,  0.95, 0.25, 0.35);
        set_vertex(3, 1,  0.75, -0.20, -0.50,   0.15,  0.10, 0.98,  31.0,  0.0,  0.25, 0.95, 0.45);
        set_vertex(3, 2,  0.20,  0.65, -0.50,   0.00,  0.20, 0.98,  16.0, 31.0,  0.30, 0.45, 0.98);
        set_tri_flags(3, 2'd1, 1'b0, 8'd128, 3'd1, 8'd0, 1'b0, 2'd2, 2'd0, 1'b0, 1'b1);

        // 7. Run Independent Floating-Point Golden Software Renderer
        run_golden_renderer(4);

        // 8. Launch Hardware Tile-Based Pipeline
        @(negedge clk);
        tri_count   = 7'd4;
        frame_start = 1'b1;
        @(posedge clk);
        @(negedge clk);
        frame_start = 1'b0;

        cycles = 0;
        while (!frame_done && cycles < 50000) begin
            @(posedge clk);
            cycles = cycles + 1;
        end
        if (!frame_done) begin
            $display("FAIL: timeout waiting for frame_done after %0d cycles", cycles);
            $finish;
        end

        // 9. Verify Counters
        $display("Render complete in %0d cycles: culled=%0d (ref %0d), ez_rej=%0d (ref %0d), shaded=%0d (ref %0d)",
                 cycles, tris_culled, ref_culled, early_z_rejected, ref_ez_rej, pixels_shaded, ref_shaded);

        if (tris_culled !== ref_culled[6:0] || tris_culled !== 7'd1) begin
            $display("FAIL: tris_culled=%0d expected=%0d", tris_culled, ref_culled);
            $finish;
        end
        if (early_z_rejected === 16'd0 || early_z_rejected !== ref_ez_rej[15:0]) begin
            $display("FAIL: early_z_rejected=%0d expected=%0d", early_z_rejected, ref_ez_rej);
            $finish;
        end
        if (pixels_shaded === 16'd0 || pixels_shaded !== ref_shaded[15:0]) begin
            $display("FAIL: pixels_shaded=%0d expected=%0d", pixels_shaded, ref_shaded);
            $finish;
        end

        // 10. Read Back All 4,096 Pixels of 64x64 Framebuffer and Verify Against Golden Model
        max_err    = 0;
        mismatches = 0;
        for (y = 0; y < 64; y = y + 1) begin
            for (x = 0; x < 64; x = x + 1) begin
                @(negedge clk);
                rd_en = 1'b1;
                rd_x  = x[5:0];
                rd_y  = y[5:0];
                @(posedge clk);
                #1;
                pidx = y * 64 + x;
                if (^rd_r === 1'bx || ^rd_g === 1'bx || ^rd_b === 1'bx || rd_valid !== 1'b1) begin
                    $display("FAIL: X/invalid at (%0d,%0d): valid=%b rgb=(%h,%h,%h)",
                             x, y, rd_valid, rd_r, rd_g, rd_b);
                    $finish;
                end
                err_r = (rd_r > ref_fb_r[pidx]) ? (rd_r - ref_fb_r[pidx]) : (ref_fb_r[pidx] - rd_r);
                err_g = (rd_g > ref_fb_g[pidx]) ? (rd_g - ref_fb_g[pidx]) : (ref_fb_g[pidx] - rd_g);
                err_b = (rd_b > ref_fb_b[pidx]) ? (rd_b - ref_fb_b[pidx]) : (ref_fb_b[pidx] - rd_b);
                if (err_r > max_err) max_err = err_r;
                if (err_g > max_err) max_err = err_g;
                if (err_b > max_err) max_err = err_b;
                if (err_r > 2 || err_g > 2 || err_b > 2) begin
                    if (mismatches < 10) begin
                        $display("MISMATCH at (%0d,%0d): dut=(%0d,%0d,%0d) ref=(%0d,%0d,%0d)",
                                 x, y, rd_r, rd_g, rd_b,
                                 ref_fb_r[pidx], ref_fb_g[pidx], ref_fb_b[pidx]);
                    end
                    mismatches = mismatches + 1;
                end
            end
        end
        @(negedge clk);
        rd_en = 1'b0;

        if (mismatches > 0) begin
            $display("FAIL: %0d / 4096 pixels exceeded 2-LSB tolerance (max_err=%0d)", mismatches, max_err);
            $finish;
        end

        $display("Verified 4096/4096 pixels against independent floating-point golden model (max_err=%0d LSBs)", max_err);

        // ---------------------------------------------------------------------
        // Frame 2: Dedicated Top-Left Fill Rule Verification
        // Two adjacent CCW triangles forming an exact [8.5, 24.5] x [8.5, 24.5]
        // pixel-center square (z=0 => w=1, exact Q4.12 NDC -> Q12.2 screen).
        //   TL=(8.5,8.5)   -> ndx=-94/128, ndy=+94/128 (sx=34, sy=34)
        //   BL=(8.5,24.5)  -> ndx=-94/128, ndy=+30/128 (sx=34, sy=98)
        //   BR=(24.5,24.5) -> ndx=-30/128, ndy=+30/128 (sx=98, sy=98)
        //   TR=(24.5,8.5)  -> ndx=-30/128, ndy=+94/128 (sx=98, sy=34)
        // Tri 0 (BR,TL,BL): e0=left (a>0,tl0=1), e1=bottom (a=0,b<0,tl1=0), e2=diag (a<0,tl2=0)
        // Tri 1 (TL,BR,TR): e0=right (a<0,tl0=0), e1=top (a=0,b>0,tl1=1), e2=diag (a>0,tl2=1)
        // Exercises BOTH polarities of tl0, tl1, tl2 on exact pixel centers!
        // With additive blend + depth ALWAYS + z_write=0, any crack or overlap
        // along the shared diagonal or outer edges fails pixels_shaded & color.
        // ---------------------------------------------------------------------
        // Disable fog and lights except ambient=1.0 for exact flat color check
        ref_amb_r = 1.0; ref_amb_g = 1.0; ref_amb_b = 1.0;
        write_cfg(3'd0, 12'h021, {16'd0, to_q412(ref_amb_r)});
        write_cfg(3'd0, 12'h022, {16'd0, to_q412(ref_amb_g)});
        write_cfg(3'd0, 12'h023, {16'd0, to_q412(ref_amb_b)});
        ref_fog_en = 0;
        write_cfg(3'd0, 12'h027, {14'd0, 1'b0, 1'b0, to_q412(ref_fog_b)});
        set_light(0, 0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        set_light(1, 0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        set_light(2, 0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        set_light(3, 0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        ref_clr_r = 0; ref_clr_g = 0; ref_clr_b = 0;
        write_cfg(3'd0, 12'h020, 32'h0000_0000);

        // Tri 0: BR -> TL -> BL (flat red = 0.5, additive blend_mode=2, depth ALWAYS=7, z_write=0)
        set_vertex(0, 0, -30.0/128.0, 30.0/128.0, 0.0,  0.0, 0.0, 1.0,  0.0, 0.0,  0.5, 0.0, 0.0);
        set_vertex(0, 1, -94.0/128.0, 94.0/128.0, 0.0,  0.0, 0.0, 1.0,  0.0, 0.0,  0.5, 0.0, 0.0);
        set_vertex(0, 2, -94.0/128.0, 30.0/128.0, 0.0,  0.0, 0.0, 1.0,  0.0, 0.0,  0.5, 0.0, 0.0);
        set_tri_flags(0, 2'd2, 1'b0, 8'd255, 3'd7, 8'd0, 1'b0, 2'd0, 2'd0, 1'b0, 1'b1);

        // Tri 1: TL -> BR -> TR (flat green = 0.5, additive blend_mode=2, depth ALWAYS=7, z_write=0)
        set_vertex(1, 0, -94.0/128.0, 94.0/128.0, 0.0,  0.0, 0.0, 1.0,  0.0, 0.0,  0.0, 0.5, 0.0);
        set_vertex(1, 1, -30.0/128.0, 30.0/128.0, 0.0,  0.0, 0.0, 1.0,  0.0, 0.0,  0.0, 0.5, 0.0);
        set_vertex(1, 2, -30.0/128.0, 94.0/128.0, 0.0,  0.0, 0.0, 1.0,  0.0, 0.0,  0.0, 0.5, 0.0);
        set_tri_flags(1, 2'd2, 1'b0, 8'd255, 3'd7, 8'd0, 1'b0, 2'd0, 2'd0, 1'b0, 1'b1);

        // Tri 2: Partially off-screen triangle (ndc_x = -1.25 < -1, ndc_y = +1.25 > +1)
        // Verifies signed arithmetic right shift in viewport transform (sx < 0, sy < 0).
        // Covers exact 28 pixels (px + py <= 6) in top-left corner, disjoint from [8..23].
        set_vertex(2, 0, -1.25,  1.25, 0.0,  0.0, 0.0, 1.0,  0.0, 0.0,  0.0, 0.0, 0.5);
        set_vertex(2, 1, -1.25,  0.50, 0.0,  0.0, 0.0, 1.0,  0.0, 0.0,  0.0, 0.0, 0.5);
        set_vertex(2, 2, -0.50,  1.25, 0.0,  0.0, 0.0, 1.0,  0.0, 0.0,  0.0, 0.0, 0.5);
        set_tri_flags(2, 2'd2, 1'b0, 8'd255, 3'd7, 8'd0, 1'b0, 2'd0, 2'd0, 1'b0, 1'b1);

        run_golden_renderer(3);

        @(negedge clk);
        tri_count   = 7'd3;
        frame_start = 1'b1;
        @(posedge clk);
        @(negedge clk);
        frame_start = 1'b0;

        cycles = 0;
        while (!frame_done && cycles < 50000) begin
            @(posedge clk);
            cycles = cycles + 1;
        end
        if (!frame_done) begin
            $display("FAIL: Frame 2 timeout waiting for frame_done");
            $finish;
        end

        if (pixels_shaded !== 16'd284 || ref_shaded !== 284) begin
            $display("FAIL: Top-left + off-screen pixels_shaded=%0d ref=%0d expected=284",
                     pixels_shaded, ref_shaded);
            $finish;
        end

        mismatches = 0;
        for (y = 0; y < 64; y = y + 1) begin
            for (x = 0; x < 64; x = x + 1) begin
                @(negedge clk);
                rd_en = 1'b1;
                rd_x  = x[5:0];
                rd_y  = y[5:0];
                @(posedge clk);
                #1;
                pidx = y * 64 + x;
                err_r = (rd_r > ref_fb_r[pidx]) ? (rd_r - ref_fb_r[pidx]) : (ref_fb_r[pidx] - rd_r);
                err_g = (rd_g > ref_fb_g[pidx]) ? (rd_g - ref_fb_g[pidx]) : (ref_fb_g[pidx] - rd_g);
                err_b = (rd_b > ref_fb_b[pidx]) ? (rd_b - ref_fb_b[pidx]) : (ref_fb_b[pidx] - rd_b);
                if (err_r > 1 || err_g > 1 || err_b > 1) begin
                    if (mismatches < 10) begin
                        $display("TOP-LEFT MISMATCH at (%0d,%0d): dut=(%0d,%0d,%0d) ref=(%0d,%0d,%0d)",
                                 x, y, rd_r, rd_g, rd_b,
                                 ref_fb_r[pidx], ref_fb_g[pidx], ref_fb_b[pidx]);
                    end
                    mismatches = mismatches + 1;
                end
            end
        end
        @(negedge clk);
        rd_en = 1'b0;

        if (mismatches > 0) begin
            $display("FAIL: Top-left fill rule had %0d pixel mismatches", mismatches);
            $finish;
        end

        $display("Verified top-left fill rule (exact 256/256 quad pixels, 0 cracks, 0 overlaps)");
        $display("PASS");
        $finish;
    end
endmodule
