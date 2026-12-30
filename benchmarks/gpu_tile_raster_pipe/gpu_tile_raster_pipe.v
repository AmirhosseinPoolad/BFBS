// =============================================================================
// gpu_tile_raster_pipe.v
// Tile-Based Immediate-Mode (Forward) 3D Graphics Rasterization & Multi-Light
// Energy-Conserving Blinn-Phong / Schlick-Fresnel Shading Pipeline
// Pure Verilog-2005, signed Q4.12 / Q8.8 fixed-point, 64x64 framebuffer (4x4
// tiles of 16x16 pixels), 64-pixel (8x8 super-quad) parallel rasterizer/shader.
// Note: Uses perspective-divided vertex positions (1/w) with screen-space
// affine barycentric interpolation for depth/normals/UVs/vertex colors, and
// immediate per-tile forward shading after Early-Z/stencil testing.
// =============================================================================

// -----------------------------------------------------------------------------
// Helper Module: 3-stage pipelined 64-bit population count (shallow LUT depth)
// -----------------------------------------------------------------------------
module gpu_popcount64 (
    input  wire        clk,
    input  wire        rst_n,
    input  wire [63:0] bits_in,
    output reg  [6:0]  count_out
);
    reg [2:0] s1 [0:15];
    reg [4:0] s2 [0:3];
    integer i;

    always @(posedge clk) begin
        if (!rst_n) begin
            for (i = 0; i < 16; i = i + 1) s1[i] <= 3'd0;
            for (i = 0; i < 4;  i = i + 1) s2[i] <= 5'd0;
            count_out <= 7'd0;
        end else begin
            for (i = 0; i < 16; i = i + 1) begin
                s1[i] <= {2'b00, bits_in[4*i + 0]}
                       + {2'b00, bits_in[4*i + 1]}
                       + {2'b00, bits_in[4*i + 2]}
                       + {2'b00, bits_in[4*i + 3]};
            end
            for (i = 0; i < 4; i = i + 1) begin
                s2[i] <= {2'b00, s1[4*i + 0]}
                       + {2'b00, s1[4*i + 1]}
                       + {2'b00, s1[4*i + 2]}
                       + {2'b00, s1[4*i + 3]};
            end
            count_out <= {2'b00, s2[0]} + {2'b00, s2[1]}
                       + {2'b00, s2[2]} + {2'b00, s2[3]};
        end
    end
endmodule

// -----------------------------------------------------------------------------
// Stage 1: Vertex Shader Transform (4x4 MVP + 3x3 Normal Matrix + sequential
// restoring 1/w divider) & Triangle Setup (backface cull, edge setup, top-left
// fill rule, leading-one area norm, sequential restoring 1/area divider)
// -----------------------------------------------------------------------------
module gpu_vertex_setup (
    input  wire         clk,
    input  wire         rst_n,

    // Vertex/Triangle Command BRAM host write port (2048 x 32b)
    input  wire         vmem_wr_en,
    input  wire [10:0]  vmem_wr_addr,
    input  wire [31:0]  vmem_wr_data,

    // Runtime 4x4 MVP matrix (16 x Q4.12 signed) & 3x3 Normal matrix (9 x Q4.12)
    input  wire [255:0] mvp_bus,
    input  wire [143:0] nmat_bus,

    // Control
    input  wire         start,
    input  wire [6:0]   tri_count,
    output reg          done,
    output reg  [6:0]   tris_culled,

    // Output to Transformed Triangle BRAM & Stage 2 Tile Binner
    output reg          tri_valid,
    output reg  [5:0]   tri_out_id,
    output reg  [669:0] tri_out_data,
    output reg  [5:0]   bbox_min_x,
    output reg  [5:0]   bbox_max_x,
    output reg  [5:0]   bbox_min_y,
    output reg  [5:0]   bbox_max_y,
    output reg  signed [15:0] bin_a0,
    output reg  signed [15:0] bin_b0,
    output reg  signed [23:0] bin_c0,
    output reg  signed [15:0] bin_a1,
    output reg  signed [15:0] bin_b1,
    output reg  signed [23:0] bin_c1,
    output reg  signed [15:0] bin_a2,
    output reg  signed [15:0] bin_b2,
    output reg  signed [23:0] bin_c2,
    output reg                bin_tl0,
    output reg                bin_tl1,
    output reg                bin_tl2
);
    // Synchronous Vertex/Triangle Command BRAM (64 tris x 32 words x 32b)
    reg [31:0] vmem [0:2047];
    reg [10:0] vmem_raddr;
    reg [31:0] vmem_rdata;

    always @(posedge clk) begin
        if (vmem_wr_en)
            vmem[vmem_wr_addr] <= vmem_wr_data;
        vmem_rdata <= vmem[vmem_raddr];
    end

    // Unpack MVP and Normal matrices
    wire signed [15:0] m00 = mvp_bus[ 15:  0];
    wire signed [15:0] m01 = mvp_bus[ 31: 16];
    wire signed [15:0] m02 = mvp_bus[ 47: 32];
    wire signed [15:0] m03 = mvp_bus[ 63: 48];
    wire signed [15:0] m10 = mvp_bus[ 79: 64];
    wire signed [15:0] m11 = mvp_bus[ 95: 80];
    wire signed [15:0] m12 = mvp_bus[111: 96];
    wire signed [15:0] m13 = mvp_bus[127:112];
    wire signed [15:0] m20 = mvp_bus[143:128];
    wire signed [15:0] m21 = mvp_bus[159:144];
    wire signed [15:0] m22 = mvp_bus[175:160];
    wire signed [15:0] m23 = mvp_bus[191:176];
    wire signed [15:0] m30 = mvp_bus[207:192];
    wire signed [15:0] m31 = mvp_bus[223:208];
    wire signed [15:0] m32 = mvp_bus[239:224];
    wire signed [15:0] m33 = mvp_bus[255:240];

    wire signed [15:0] nm00 = nmat_bus[ 15:  0];
    wire signed [15:0] nm01 = nmat_bus[ 31: 16];
    wire signed [15:0] nm02 = nmat_bus[ 47: 32];
    wire signed [15:0] nm10 = nmat_bus[ 63: 48];
    wire signed [15:0] nm11 = nmat_bus[ 79: 64];
    wire signed [15:0] nm12 = nmat_bus[ 95: 80];
    wire signed [15:0] nm20 = nmat_bus[111: 96];
    wire signed [15:0] nm21 = nmat_bus[127:112];
    wire signed [15:0] nm22 = nmat_bus[143:128];

    // FSM States
    localparam [4:0]
        ST_IDLE       = 5'd0,
        ST_LOAD_V     = 5'd1,
        ST_LOAD_FLAGS = 5'd2,
        ST_VTX_MUL    = 5'd3,
        ST_VTX_SUM    = 5'd4,
        ST_DIV_W      = 5'd5,
        ST_PERSP_MUL  = 5'd6,
        ST_VIEWPORT   = 5'd7,
        ST_EDGE_AB    = 5'd8,
        ST_EDGE_C_MUL = 5'd9,
        ST_EDGE_C_SUM = 5'd10,
        ST_AREA_MUL   = 5'd11,
        ST_AREA_CHECK = 5'd12,
        ST_AREA_NORM  = 5'd13,
        ST_DIV_AREA   = 5'd14,
        ST_EMIT       = 5'd15,
        ST_NEXT_TRI   = 5'd16,
        ST_DONE       = 5'd17;

    reg [4:0] state;
    reg [6:0] cur_tri;
    reg [1:0] cur_vtx;
    reg [3:0] load_step;
    reg       tri_clip_fail;

    // Raw current vertex being transformed
    reg signed [15:0] vx_in, vy_in, vz_in;
    reg signed [15:0] vnx_in, vny_in, vnz_in;
    reg signed [15:0] vu_in, vv_in;
    reg signed [15:0] vvr_in, vvg_in, vvb_in;
    reg [28:0]        tri_flags;

    // Stage 1A: registered MVP & Normal matrix products (21 signed 16x16 mults)
    reg signed [31:0] px0, px1, px2, py0, py1, py2, pz0, pz1, pz2, pw0, pw1, pw2;
    reg signed [31:0] pnx0, pnx1, pnx2, pny0, pny1, pny2, pnz0, pnz1, pnz2;

    // Stage 1B: Clip space & transformed normal
    reg signed [21:0] clip_x, clip_y, clip_z, clip_w;
    reg signed [15:0] tnx, tny, tnz;

    // Sequential restoring divider shared by 1/w and 1/area
    reg [18:0] div_rem;
    reg [17:0] div_quot;
    reg [17:0] div_denom;
    reg [4:0]  div_cnt;

    // Perspective divide products
    reg signed [39:0] ndc_px, ndc_py, ndc_pz;

    // Transformed 3 vertices of current triangle
    reg signed [15:0] sx0, sy0, sx1, sy1, sx2, sy2;
    reg        [15:0] sz0, sz1, sz2;
    reg signed [15:0] nx0, ny0, nz0, nx1, ny1, nz1, nx2, ny2, nz2;
    reg signed [15:0] u0, v0, u1, v1, u2, v2;
    reg signed [15:0] vr0, vg0, vb0, vr1, vg1, vb1, vr2, vg2, vb2;

    // Edge coefficients & area
    reg signed [15:0] a0, b0, a1, b1, a2, b2;
    reg signed [31:0] c0_p0, c0_p1, c1_p0, c1_p1, c2_p0, c2_p1;
    reg signed [23:0] c0, c1, c2;
    reg signed [31:0] area_p0, area_p1;
    reg signed [23:0] area_val;
    reg        [22:0] area_abs;
    reg               tl0, tl1, tl2;
    reg               area_sh_right;
    reg        [3:0]  area_sh_amt;
    reg        [14:0] area_mant;
    reg        [14:0] inv_area_mant;

    // Helper functions (pure combinational, Verilog-2005)
    function signed [15:0] sat_s16;
        input signed [23:0] val;
        begin
            if (val > 24'sd32767)       sat_s16 = 16'sd32767;
            else if (val < -24'sd32768) sat_s16 = -16'sd32768;
            else                        sat_s16 = val[15:0];
        end
    endfunction

    function signed [15:0] sat_ndc;
        input signed [27:0] val;
        begin
            if (val > 28'sd16383)       sat_ndc = 16'sd16383;
            else if (val < -28'sd16384) sat_ndc = -16'sd16384;
            else                        sat_ndc = val[15:0];
        end
    endfunction

    // Combinational helpers for restoring divider step
    wire [19:0] div_rem_shift = {div_rem, (div_cnt == 5'd0) ? 1'b1 : 1'b0};
    wire        div_ge        = (div_rem_shift >= {2'b00, div_denom});
    wire [19:0] div_rem_sub   = div_rem_shift - {2'b00, div_denom};

    // Combinational leading-one finder on area_abs[22:0]
    reg [4:0] area_msb;
    always @(*) begin
        if      (area_abs[22]) area_msb = 5'd22;
        else if (area_abs[21]) area_msb = 5'd21;
        else if (area_abs[20]) area_msb = 5'd20;
        else if (area_abs[19]) area_msb = 5'd19;
        else if (area_abs[18]) area_msb = 5'd18;
        else if (area_abs[17]) area_msb = 5'd17;
        else if (area_abs[16]) area_msb = 5'd16;
        else if (area_abs[15]) area_msb = 5'd15;
        else if (area_abs[14]) area_msb = 5'd14;
        else if (area_abs[13]) area_msb = 5'd13;
        else if (area_abs[12]) area_msb = 5'd12;
        else if (area_abs[11]) area_msb = 5'd11;
        else if (area_abs[10]) area_msb = 5'd10;
        else if (area_abs[9])  area_msb = 5'd9;
        else if (area_abs[8])  area_msb = 5'd8;
        else if (area_abs[7])  area_msb = 5'd7;
        else if (area_abs[6])  area_msb = 5'd6;
        else if (area_abs[5])  area_msb = 5'd5;
        else if (area_abs[4])  area_msb = 5'd4;
        else if (area_abs[3])  area_msb = 5'd3;
        else if (area_abs[2])  area_msb = 5'd2;
        else if (area_abs[1])  area_msb = 5'd1;
        else                   area_msb = 5'd0;
    end

    // Combinational bounding box calculation
    wire signed [15:0] sx_min_01 = (sx0 < sx1) ? sx0 : sx1;
    wire signed [15:0] sx_min_all = (sx_min_01 < sx2) ? sx_min_01 : sx2;
    wire signed [15:0] sx_max_01 = (sx0 > sx1) ? sx0 : sx1;
    wire signed [15:0] sx_max_all = (sx_max_01 > sx2) ? sx_max_01 : sx2;
    wire signed [15:0] sy_min_01 = (sy0 < sy1) ? sy0 : sy1;
    wire signed [15:0] sy_min_all = (sy_min_01 < sy2) ? sy_min_01 : sy2;
    wire signed [15:0] sy_max_01 = (sy0 > sy1) ? sy0 : sy1;
    wire signed [15:0] sy_max_all = (sy_max_01 > sy2) ? sy_max_01 : sy2;

    wire signed [13:0] px_min_raw = sx_min_all[15:2];
    wire signed [13:0] px_max_raw = sx_max_all[15:2];
    wire signed [13:0] py_min_raw = sy_min_all[15:2];
    wire signed [13:0] py_max_raw = sy_max_all[15:2];
    wire               offscreen  = (px_max_raw < 14'sd0) || (px_min_raw > 14'sd63)
                                 || (py_max_raw < 14'sd0) || (py_min_raw > 14'sd63);

    wire [5:0] clamped_min_x = (px_min_raw < 14'sd0)  ? 6'd0  : px_min_raw[5:0];
    wire [5:0] clamped_max_x = (px_max_raw > 14'sd63) ? 6'd63 : px_max_raw[5:0];
    wire [5:0] clamped_min_y = (py_min_raw < 14'sd0)  ? 6'd0  : py_min_raw[5:0];
    wire [5:0] clamped_max_y = (py_max_raw > 14'sd63) ? 6'd63 : py_max_raw[5:0];

    // Attribute deltas for Triangle Record
    wire signed [16:0] dz0  = $signed({1'b0, sz0}) - $signed({1'b0, sz2});
    wire signed [16:0] dz1  = $signed({1'b0, sz1}) - $signed({1'b0, sz2});
    wire signed [16:0] dnx0 = {nx0[15], nx0} - {nx2[15], nx2};
    wire signed [16:0] dnx1 = {nx1[15], nx1} - {nx2[15], nx2};
    wire signed [16:0] dny0 = {ny0[15], ny0} - {ny2[15], ny2};
    wire signed [16:0] dny1 = {ny1[15], ny1} - {ny2[15], ny2};
    wire signed [16:0] dnz0 = {nz0[15], nz0} - {nz2[15], nz2};
    wire signed [16:0] dnz1 = {nz1[15], nz1} - {nz2[15], nz2};
    wire signed [16:0] du0  = {u0[15],  u0}  - {u2[15],  u2};
    wire signed [16:0] du1  = {u1[15],  u1}  - {u2[15],  u2};
    wire signed [16:0] dv0  = {v0[15],  v0}  - {v2[15],  v2};
    wire signed [16:0] dv1  = {v1[15],  v1}  - {v2[15],  v2};
    wire signed [16:0] dvr0 = {vr0[15], vr0} - {vr2[15], vr2};
    wire signed [16:0] dvr1 = {vr1[15], vr1} - {vr2[15], vr2};
    wire signed [16:0] dvg0 = {vg0[15], vg0} - {vg2[15], vg2};
    wire signed [16:0] dvg1 = {vg1[15], vg1} - {vg2[15], vg2};
    wire signed [16:0] dvb0 = {vb0[15], vb0} - {vb2[15], vb2};
    wire signed [16:0] dvb1 = {vb1[15], vb1} - {vb2[15], vb2};

    // Combinational temp values for ST_VTX_SUM & ST_VIEWPORT
    wire signed [33:0] sum_cx = {{2{px0[31]}}, px0} + {{2{px1[31]}}, px1} + {{2{px2[31]}}, px2} + {{6{m03[15]}}, m03, 12'd0};
    wire signed [33:0] sum_cy = {{2{py0[31]}}, py0} + {{2{py1[31]}}, py1} + {{2{py2[31]}}, py2} + {{6{m13[15]}}, m13, 12'd0};
    wire signed [33:0] sum_cz = {{2{pz0[31]}}, pz0} + {{2{pz1[31]}}, pz1} + {{2{pz2[31]}}, pz2} + {{6{m23[15]}}, m23, 12'd0};
    wire signed [33:0] sum_cw = {{2{pw0[31]}}, pw0} + {{2{pw1[31]}}, pw1} + {{2{pw2[31]}}, pw2} + {{6{m33[15]}}, m33, 12'd0};

    wire signed [33:0] sum_nx = {{2{pnx0[31]}}, pnx0} + {{2{pnx1[31]}}, pnx1} + {{2{pnx2[31]}}, pnx2};
    wire signed [33:0] sum_ny = {{2{pny0[31]}}, pny0} + {{2{pny1[31]}}, pny1} + {{2{pny2[31]}}, pny2};
    wire signed [33:0] sum_nz = {{2{pnz0[31]}}, pnz0} + {{2{pnz1[31]}}, pnz1} + {{2{pnz2[31]}}, pnz2};

    wire signed [15:0] ndc_x_s = sat_ndc(ndc_px[39:12]);
    wire signed [15:0] ndc_y_s = sat_ndc(ndc_py[39:12]);
    wire signed [15:0] ndc_z_s = sat_ndc(ndc_pz[39:12]);

    wire signed [16:0] sx_tmp  = ($signed({ndc_x_s[15], ndc_x_s}) + 17'sd4096) >>> 5;
    wire signed [16:0] sy_tmp  = (17'sd4096 - $signed({ndc_y_s[15], ndc_y_s})) >>> 5;
    wire signed [19:0] sz_tmp  = ($signed({{4{ndc_z_s[15]}}, ndc_z_s}) + 20'sd4096) <<< 3;
    wire        [15:0] sz_clmp = (sz_tmp <= 20'sd0) ? 16'd0 :
                                 (sz_tmp >= 20'sd65535) ? 16'd65535 : sz_tmp[15:0];

    wire signed [23:0] area_next = area_p0[23:0] + area_p1[23:0] + c0;
    wire signed [23:0] neg_area  = -area_next;

    always @(posedge clk) begin
        if (!rst_n) begin
            state         <= ST_IDLE;
            cur_tri       <= 7'd0;
            cur_vtx       <= 2'd0;
            load_step     <= 4'd0;
            tri_clip_fail <= 1'b0;
            vmem_raddr    <= 11'd0;
            done          <= 1'b0;
            tris_culled   <= 7'd0;
            tri_valid     <= 1'b0;
            tri_out_id    <= 6'd0;
            tri_out_data  <= 670'd0;
            bbox_min_x    <= 6'd0;
            bbox_max_x    <= 6'd0;
            bbox_min_y    <= 6'd0;
            bbox_max_y    <= 6'd0;
            bin_a0 <= 16'sd0; bin_b0 <= 16'sd0; bin_c0 <= 24'sd0;
            bin_a1 <= 16'sd0; bin_b1 <= 16'sd0; bin_c1 <= 24'sd0;
            bin_a2 <= 16'sd0; bin_b2 <= 16'sd0; bin_c2 <= 24'sd0;
            bin_tl0 <= 1'b0;  bin_tl1 <= 1'b0;  bin_tl2 <= 1'b0;
            vx_in <= 16'sd0; vy_in <= 16'sd0; vz_in <= 16'sd0;
            vnx_in <= 16'sd0; vny_in <= 16'sd0; vnz_in <= 16'sd0;
            vu_in <= 16'sd0; vv_in <= 16'sd0;
            vvr_in <= 16'sd0; vvg_in <= 16'sd0; vvb_in <= 16'sd0;
            tri_flags <= 29'd0;
            px0 <= 32'sd0; px1 <= 32'sd0; px2 <= 32'sd0;
            py0 <= 32'sd0; py1 <= 32'sd0; py2 <= 32'sd0;
            pz0 <= 32'sd0; pz1 <= 32'sd0; pz2 <= 32'sd0;
            pw0 <= 32'sd0; pw1 <= 32'sd0; pw2 <= 32'sd0;
            pnx0 <= 32'sd0; pnx1 <= 32'sd0; pnx2 <= 32'sd0;
            pny0 <= 32'sd0; pny1 <= 32'sd0; pny2 <= 32'sd0;
            pnz0 <= 32'sd0; pnz1 <= 32'sd0; pnz2 <= 32'sd0;
            clip_x <= 22'sd0; clip_y <= 22'sd0; clip_z <= 22'sd0; clip_w <= 22'sd0;
            tnx <= 16'sd0; tny <= 16'sd0; tnz <= 16'sd0;
            div_rem <= 19'd0; div_quot <= 18'd0; div_denom <= 18'd1; div_cnt <= 5'd0;
            ndc_px <= 40'sd0; ndc_py <= 40'sd0; ndc_pz <= 40'sd0;
            sx0 <= 16'sd0; sy0 <= 16'sd0; sz0 <= 16'd0;
            sx1 <= 16'sd0; sy1 <= 16'sd0; sz1 <= 16'd0;
            sx2 <= 16'sd0; sy2 <= 16'sd0; sz2 <= 16'd0;
            nx0 <= 16'sd0; ny0 <= 16'sd0; nz0 <= 16'sd0;
            nx1 <= 16'sd0; ny1 <= 16'sd0; nz1 <= 16'sd0;
            nx2 <= 16'sd0; ny2 <= 16'sd0; nz2 <= 16'sd0;
            u0 <= 16'sd0; v0 <= 16'sd0; u1 <= 16'sd0; v1 <= 16'sd0; u2 <= 16'sd0; v2 <= 16'sd0;
            vr0 <= 16'sd0; vg0 <= 16'sd0; vb0 <= 16'sd0;
            vr1 <= 16'sd0; vg1 <= 16'sd0; vb1 <= 16'sd0;
            vr2 <= 16'sd0; vg2 <= 16'sd0; vb2 <= 16'sd0;
            a0 <= 16'sd0; b0 <= 16'sd0; a1 <= 16'sd0; b1 <= 16'sd0; a2 <= 16'sd0; b2 <= 16'sd0;
            c0_p0 <= 32'sd0; c0_p1 <= 32'sd0; c1_p0 <= 32'sd0; c1_p1 <= 32'sd0;
            c2_p0 <= 32'sd0; c2_p1 <= 32'sd0;
            c0 <= 24'sd0; c1 <= 24'sd0; c2 <= 24'sd0;
            area_p0 <= 32'sd0; area_p1 <= 32'sd0;
            area_val <= 24'sd0; area_abs <= 23'd0;
            tl0 <= 1'b0; tl1 <= 1'b0; tl2 <= 1'b0;
            area_sh_right <= 1'b0; area_sh_amt <= 4'd0;
            area_mant <= 15'd16384; inv_area_mant <= 15'd8192;
        end else begin
            tri_valid <= 1'b0;
            done      <= 1'b0;

            case (state)
                ST_IDLE: begin
                    if (start) begin
                        tris_culled <= 7'd0;
                        cur_tri     <= 7'd0;
                        if (tri_count == 7'd0) begin
                            state <= ST_DONE;
                        end else begin
                            cur_vtx       <= 2'd0;
                            load_step     <= 4'd0;
                            tri_clip_fail <= 1'b0;
                            vmem_raddr    <= {6'd0, 5'd0};
                            state         <= ST_LOAD_V;
                        end
                    end
                end

                // Read 6 words of vertex cur_vtx (1 cycle BRAM read latency)
                ST_LOAD_V: begin
                    case (load_step)
                        4'd0: begin
                            vmem_raddr <= {cur_tri[5:0], (cur_vtx == 2'd0) ? 5'd1 : (cur_vtx == 2'd1) ? 5'd7  : 5'd13};
                            load_step  <= 4'd1;
                        end
                        4'd1: begin
                            vx_in <= $signed(vmem_rdata[15:0]);
                            vy_in <= $signed(vmem_rdata[31:16]);
                            vmem_raddr <= {cur_tri[5:0], (cur_vtx == 2'd0) ? 5'd2 : (cur_vtx == 2'd1) ? 5'd8  : 5'd14};
                            load_step  <= 4'd2;
                        end
                        4'd2: begin
                            vz_in  <= $signed(vmem_rdata[15:0]);
                            vnx_in <= $signed(vmem_rdata[31:16]);
                            vmem_raddr <= {cur_tri[5:0], (cur_vtx == 2'd0) ? 5'd3 : (cur_vtx == 2'd1) ? 5'd9  : 5'd15};
                            load_step  <= 4'd3;
                        end
                        4'd3: begin
                            vny_in <= $signed(vmem_rdata[15:0]);
                            vnz_in <= $signed(vmem_rdata[31:16]);
                            vmem_raddr <= {cur_tri[5:0], (cur_vtx == 2'd0) ? 5'd4 : (cur_vtx == 2'd1) ? 5'd10 : 5'd16};
                            load_step  <= 4'd4;
                        end
                        4'd4: begin
                            vu_in <= $signed(vmem_rdata[15:0]);
                            vv_in <= $signed(vmem_rdata[31:16]);
                            vmem_raddr <= {cur_tri[5:0], (cur_vtx == 2'd0) ? 5'd5 : (cur_vtx == 2'd1) ? 5'd11 : 5'd17};
                            load_step  <= 4'd5;
                        end
                        4'd5: begin
                            vvr_in <= $signed(vmem_rdata[15:0]);
                            vvg_in <= $signed(vmem_rdata[31:16]);
                            vmem_raddr <= {cur_tri[5:0], 5'd18}; // prefetch flags
                            load_step  <= 4'd6;
                        end
                        default: begin
                            vvb_in <= $signed(vmem_rdata[15:0]);
                            if (cur_vtx == 2'd0)
                                state <= ST_LOAD_FLAGS;
                            else
                                state <= ST_VTX_MUL;
                        end
                    endcase
                end

                ST_LOAD_FLAGS: begin
                    tri_flags <= vmem_rdata[28:0];
                    state     <= ST_VTX_MUL;
                end

                ST_VTX_MUL: begin
                    px0  <= m00 * vx_in;  px1  <= m01 * vy_in;  px2  <= m02 * vz_in;
                    py0  <= m10 * vx_in;  py1  <= m11 * vy_in;  py2  <= m12 * vz_in;
                    pz0  <= m20 * vx_in;  pz1  <= m21 * vy_in;  pz2  <= m22 * vz_in;
                    pw0  <= m30 * vx_in;  pw1  <= m31 * vy_in;  pw2  <= m32 * vz_in;
                    pnx0 <= nm00 * vnx_in; pnx1 <= nm01 * vny_in; pnx2 <= nm02 * vnz_in;
                    pny0 <= nm10 * vnx_in; pny1 <= nm11 * vny_in; pny2 <= nm12 * vnz_in;
                    pnz0 <= nm20 * vnx_in; pnz1 <= nm21 * vny_in; pnz2 <= nm22 * vnz_in;
                    state <= ST_VTX_SUM;
                end

                ST_VTX_SUM: begin
                    clip_x <= sum_cx[33:12];
                    clip_y <= sum_cy[33:12];
                    clip_z <= sum_cz[33:12];
                    clip_w <= sum_cw[33:12];
                    tnx    <= sat_s16({{2{sum_nx[33]}}, sum_nx[33:12]});
                    tny    <= sat_s16({{2{sum_ny[33]}}, sum_ny[33:12]});
                    tnz    <= sat_s16({{2{sum_nz[33]}}, sum_nz[33:12]});

                    if (sum_cw[33:12] <= 22'sd64 || sum_cw[33:12] >= 22'sd262143) begin
                        tri_clip_fail <= 1'b1;
                        state         <= ST_NEXT_TRI;
                    end else begin
                        div_rem   <= 19'd0;
                        div_quot  <= 18'd0;
                        div_denom <= sum_cw[29:12];
                        div_cnt   <= 5'd0;
                        state     <= ST_DIV_W;
                    end
                end

                // 25-cycle sequential restoring divider: inv_w = floor(2^24 / clip_w)
                ST_DIV_W: begin
                    if (div_ge) begin
                        div_rem  <= div_rem_sub[18:0];
                        div_quot <= {div_quot[16:0], 1'b1};
                    end else begin
                        div_rem  <= div_rem_shift[18:0];
                        div_quot <= {div_quot[16:0], 1'b0};
                    end
                    if (div_cnt == 5'd24)
                        state <= ST_PERSP_MUL;
                    else
                        div_cnt <= div_cnt + 5'd1;
                end

                ST_PERSP_MUL: begin
                    ndc_px <= clip_x * $signed({1'b0, div_quot});
                    ndc_py <= clip_y * $signed({1'b0, div_quot});
                    ndc_pz <= clip_z * $signed({1'b0, div_quot});
                    state  <= ST_VIEWPORT;
                end

                ST_VIEWPORT: begin
                    case (cur_vtx)
                        2'd0: begin
                            sx0 <= sx_tmp[15:0]; sy0 <= sy_tmp[15:0]; sz0 <= sz_clmp;
                            nx0 <= tnx; ny0 <= tny; nz0 <= tnz;
                            u0  <= vu_in; v0 <= vv_in;
                            vr0 <= vvr_in; vg0 <= vvg_in; vb0 <= vvb_in;
                            cur_vtx    <= 2'd1;
                            load_step  <= 4'd0;
                            vmem_raddr <= {cur_tri[5:0], 5'd6};
                            state      <= ST_LOAD_V;
                        end
                        2'd1: begin
                            sx1 <= sx_tmp[15:0]; sy1 <= sy_tmp[15:0]; sz1 <= sz_clmp;
                            nx1 <= tnx; ny1 <= tny; nz1 <= tnz;
                            u1  <= vu_in; v1 <= vv_in;
                            vr1 <= vvr_in; vg1 <= vvg_in; vb1 <= vvb_in;
                            cur_vtx    <= 2'd2;
                            load_step  <= 4'd0;
                            vmem_raddr <= {cur_tri[5:0], 5'd12};
                            state      <= ST_LOAD_V;
                        end
                        default: begin
                            sx2 <= sx_tmp[15:0]; sy2 <= sy_tmp[15:0]; sz2 <= sz_clmp;
                            nx2 <= tnx; ny2 <= tny; nz2 <= tnz;
                            u2  <= vu_in; v2 <= vv_in;
                            vr2 <= vvr_in; vg2 <= vvg_in; vb2 <= vvb_in;
                            state <= ST_EDGE_AB;
                        end
                    endcase
                end

                ST_EDGE_AB: begin
                    // E0 (v1->v2), E1 (v2->v0), E2 (v0->v1); NDC-CCW => area > 0
                    a0 <= sy2 - sy1; b0 <= sx1 - sx2;
                    a1 <= sy0 - sy2; b1 <= sx2 - sx0;
                    a2 <= sy1 - sy0; b2 <= sx0 - sx1;
                    state <= ST_EDGE_C_MUL;
                end

                ST_EDGE_C_MUL: begin
                    c0_p0 <= a0 * sx1; c0_p1 <= b0 * sy1;
                    c1_p0 <= a1 * sx2; c1_p1 <= b1 * sy2;
                    c2_p0 <= a2 * sx0; c2_p1 <= b2 * sy0;
                    state <= ST_EDGE_C_SUM;
                end

                ST_EDGE_C_SUM: begin
                    c0 <= -(c0_p0[23:0] + c0_p1[23:0]);
                    c1 <= -(c1_p0[23:0] + c1_p1[23:0]);
                    c2 <= -(c2_p0[23:0] + c2_p1[23:0]);
                    state <= ST_AREA_MUL;
                end

                ST_AREA_MUL: begin
                    area_p0 <= a0 * sx0;
                    area_p1 <= b0 * sy0;
                    state   <= ST_AREA_CHECK;
                end

                ST_AREA_CHECK: begin
                    area_val <= area_next;
                    if (tri_clip_fail || offscreen) begin
                        state <= ST_NEXT_TRI;
                    end else if (area_next == 24'sd0) begin
                        if (tri_flags[0]) tris_culled <= tris_culled + 7'd1;
                        state <= ST_NEXT_TRI;
                    end else if (area_next < 24'sd0) begin
                        if (tri_flags[0]) begin
                            // Backface culled!
                            tris_culled <= tris_culled + 7'd1;
                            state       <= ST_NEXT_TRI;
                        end else begin
                            // Two-sided: flip edge signs so interior >= 0
                            a0 <= -a0; b0 <= -b0; c0 <= -c0;
                            a1 <= -a1; b1 <= -b1; c1 <= -c1;
                            a2 <= -a2; b2 <= -b2; c2 <= -c2;
                            area_abs <= neg_area[22:0];
                            state    <= ST_AREA_NORM;
                        end
                    end else begin
                        area_abs <= area_next[22:0];
                        state    <= ST_AREA_NORM;
                    end
                end

                ST_AREA_NORM: begin
                    // Top-left fill rule flags
                    tl0 <= (a0 > 16'sd0) || ((a0 == 16'sd0) && (b0 > 16'sd0));
                    tl1 <= (a1 > 16'sd0) || ((a1 == 16'sd0) && (b1 > 16'sd0));
                    tl2 <= (a2 > 16'sd0) || ((a2 == 16'sd0) && (b2 > 16'sd0));

                    if (area_abs < 23'd4) begin
                        // Degenerate sub-quarter-pixel triangle
                        state <= ST_NEXT_TRI;
                    end else begin
                        if (area_msb >= 5'd14) begin
                            area_sh_right <= 1'b1;
                            area_sh_amt   <= area_msb - 5'd14;
                            area_mant     <= area_abs >> (area_msb - 5'd14);
                            div_denom     <= {3'b000, area_abs >> (area_msb - 5'd14)};
                        end else begin
                            area_sh_right <= 1'b0;
                            area_sh_amt   <= 5'd14 - area_msb;
                            area_mant     <= area_abs << (5'd14 - area_msb);
                            div_denom     <= {3'b000, area_abs << (5'd14 - area_msb)};
                        end
                        div_rem  <= 19'd0;
                        div_quot <= 18'd0;
                        div_cnt  <= 5'd0;
                        state    <= ST_DIV_AREA;
                    end
                end

                // 29-cycle sequential restoring divider: inv_area_mant = floor(2^28 / area_mant)
                ST_DIV_AREA: begin
                    if (div_ge) begin
                        div_rem  <= div_rem_sub[18:0];
                        div_quot <= {div_quot[16:0], 1'b1};
                    end else begin
                        div_rem  <= div_rem_shift[18:0];
                        div_quot <= {div_quot[16:0], 1'b0};
                    end
                    if (div_cnt == 5'd28) begin
                        inv_area_mant <= div_ge ? {div_quot[13:0], 1'b1} : {div_quot[13:0], 1'b0};
                        state <= ST_EMIT;
                    end else begin
                        div_cnt <= div_cnt + 5'd1;
                    end
                end

                ST_EMIT: begin
                    tri_valid  <= 1'b1;
                    tri_out_id <= cur_tri[5:0];
                    bbox_min_x <= clamped_min_x;
                    bbox_max_x <= clamped_max_x;
                    bbox_min_y <= clamped_min_y;
                    bbox_max_y <= clamped_max_y;
                    bin_a0 <= a0; bin_b0 <= b0; bin_c0 <= c0;
                    bin_a1 <= a1; bin_b1 <= b1; bin_c1 <= c1;
                    bin_a2 <= a2; bin_b2 <= b2; bin_c2 <= c2;
                    bin_tl0 <= tl0; bin_tl1 <= tl1; bin_tl2 <= tl2;
                    // Pack 670-bit Transformed Triangle Record
                    tri_out_data <= {
                        tri_flags,                          // [669:641] 29b
                        dvb1, dvb0, dvg1, dvg0, dvr1, dvr0, // [640:539] 102b
                        vb2, vg2, vr2,                      // [538:491] 48b
                        dv1, dv0, du1, du0,                 // [490:423] 68b
                        v2, u2,                             // [422:391] 32b
                        dnz1, dnz0, dny1, dny0, dnx1, dnx0, // [390:289] 102b
                        nz2, ny2, nx2,                      // [288:241] 48b
                        dz1, dz0, sz2,                      // [240:191] 50b
                        area_sh_amt, area_sh_right, inv_area_mant, // [190:171] 20b
                        tl2, tl1, tl0,                      // [170:168] 3b
                        c2, c1, c0,                         // [167:96]  72b
                        b2, a2, b1, a1, b0, a0              // [95:0]    96b
                    };
                    state <= ST_NEXT_TRI;
                end

                ST_NEXT_TRI: begin
                    if (cur_tri + 7'd1 >= tri_count) begin
                        state <= ST_DONE;
                    end else begin
                        cur_tri       <= cur_tri + 7'd1;
                        cur_vtx       <= 2'd0;
                        load_step     <= 4'd0;
                        tri_clip_fail <= 1'b0;
                        vmem_raddr    <= {cur_tri[5:0] + 6'd1, 5'd0};
                        state         <= ST_LOAD_V;
                    end
                end

                ST_DONE: begin
                    done  <= 1'b1;
                    state <= ST_IDLE;
                end

                default: state <= ST_IDLE;
            endcase
        end
    end
endmodule

// -----------------------------------------------------------------------------
// Stage 2: 16-Tile Screen-Space Binning Engine
// Parallel 4x4 tile bbox + 4-corner edge trivial-reject test into 16x(64x6b)
// synchronous Tile Command Queue BRAMs.
// -----------------------------------------------------------------------------
module gpu_tile_binner (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               clear_bins,

    input  wire               tri_valid,
    input  wire [5:0]         tri_id,
    input  wire [5:0]         bbox_min_x,
    input  wire [5:0]         bbox_max_x,
    input  wire [5:0]         bbox_min_y,
    input  wire [5:0]         bbox_max_y,
    input  wire signed [15:0] a0,
    input  wire signed [15:0] b0,
    input  wire signed [23:0] c0,
    input  wire signed [15:0] a1,
    input  wire signed [15:0] b1,
    input  wire signed [23:0] c1,
    input  wire signed [15:0] a2,
    input  wire signed [15:0] b2,
    input  wire signed [23:0] c2,
    input  wire               tl0,
    input  wire               tl1,
    input  wire               tl2,

    // Tile Queue Read Port (Stage 3/5 scheduler)
    input  wire [3:0]         rd_tile_id,
    input  wire [5:0]         rd_slot_idx,
    output wire [5:0]         rd_tri_id,
    output wire [6:0]         rd_tile_count
);
    wire [1:0] min_tx = bbox_min_x[5:4];
    wire [1:0] max_tx = bbox_max_x[5:4];
    wire [1:0] min_ty = bbox_min_y[5:4];
    wire [1:0] max_ty = bbox_max_y[5:4];

    wire [5:0] tile_q_out [0:15];
    reg  [6:0] tile_cnt   [0:15];

    genvar gt;
    generate
        for (gt = 0; gt < 16; gt = gt + 1) begin : gen_tile_bin
            localparam [1:0] TX = gt[1:0];
            localparam [1:0] TY = gt[3:2];
            localparam signed [23:0] CX_MIN = (TX * 64) + 2;
            localparam signed [23:0] CX_MAX = (TX * 64) + 62;
            localparam signed [23:0] CY_MIN = (TY * 64) + 2;
            localparam signed [23:0] CY_MAX = (TY * 64) + 62;

            wire bbox_hit = (TX >= min_tx) && (TX <= max_tx)
                         && (TY >= min_ty) && (TY <= max_ty);

            // Trivial-accept corner for each edge (constant shift-adds, 0 mults)
            wire signed [23:0] e0_best = ({{8{a0[15]}}, a0} * ((a0 >= 16'sd0) ? CX_MAX : CX_MIN))
                                       + ({{8{b0[15]}}, b0} * ((b0 >= 16'sd0) ? CY_MAX : CY_MIN)) + c0;
            wire signed [23:0] e1_best = ({{8{a1[15]}}, a1} * ((a1 >= 16'sd0) ? CX_MAX : CX_MIN))
                                       + ({{8{b1[15]}}, b1} * ((b1 >= 16'sd0) ? CY_MAX : CY_MIN)) + c1;
            wire signed [23:0] e2_best = ({{8{a2[15]}}, a2} * ((a2 >= 16'sd0) ? CX_MAX : CX_MIN))
                                       + ({{8{b2[15]}}, b2} * ((b2 >= 16'sd0) ? CY_MAX : CY_MIN)) + c2;

            wire edge_hit = (tl0 ? (e0_best >= 24'sd0) : (e0_best > 24'sd0))
                         && (tl1 ? (e1_best >= 24'sd0) : (e1_best > 24'sd0))
                         && (tl2 ? (e2_best >= 24'sd0) : (e2_best > 24'sd0));

            wire tile_wr = tri_valid && bbox_hit && edge_hit && !tile_cnt[gt][6];

            // Synchronous 64 x 6b Tile Queue BRAM
            reg [5:0] q_mem [0:63];
            reg [5:0] q_dout;
            always @(posedge clk) begin
                if (tile_wr)
                    q_mem[tile_cnt[gt][5:0]] <= tri_id;
                q_dout <= q_mem[rd_slot_idx];
            end
            assign tile_q_out[gt] = q_dout;

            always @(posedge clk) begin
                if (!rst_n || clear_bins)
                    tile_cnt[gt] <= 7'd0;
                else if (tile_wr)
                    tile_cnt[gt] <= tile_cnt[gt] + 7'd1;
            end
        end
    endgenerate

    // Registered tile ID to align with 1-cycle synchronous BRAM read
    reg [3:0] rd_tile_id_q;
    always @(posedge clk) begin
        if (!rst_n) rd_tile_id_q <= 4'd0;
        else        rd_tile_id_q <= rd_tile_id;
    end

    assign rd_tri_id     = tile_q_out[rd_tile_id_q];
    assign rd_tile_count = tile_cnt[rd_tile_id];
endmodule

// -----------------------------------------------------------------------------
// Stages 3 & 4: Parallel Pixel Rasterizer, Early-Z/Stencil ROP, 4-Bank Bilinear
// Texture Unit, Normal Renormalization, 4-Light Energy-Conserving Blinn-Phong +
// Schlick-Fresnel Fragment Shader, Depth Fog, Tone Map, and Alpha Blending Lane
// Instantiated PAR_PIX = 64 times (8x8 super-quad, 4 strips per 16x16 tile).
// -----------------------------------------------------------------------------
module gpu_pixel_lane #(
    parameter [2:0] LANE_X = 3'd0,
    parameter [2:0] LANE_Y = 3'd0
) (
    input  wire        clk,
    input  wire        rst_n,

    // Tile Clear & Resolve interface
    input  wire        tile_clear_en,
    input  wire [1:0]  tile_clear_strip,
    input  wire [23:0] clear_color,
    input  wire [1:0]  resolve_strip,
    output wire [23:0] resolve_color,

    // Texture BRAM host load port (32x32 RGB888 -> 4 banks of 256x24b)
    input  wire        tex_wr_en,
    input  wire [9:0]  tex_wr_addr, // {y[4:0], x[4:0]}
    input  wire [23:0] tex_wr_rgb,

    // Strip launch inputs
    input  wire               strip_valid,
    input  wire [1:0]         strip_id,
    input  wire signed [23:0] e0_orig,
    input  wire signed [23:0] e1_orig,
    input  wire signed [23:0] e2_orig,

    // Active triangle broadcast parameters (constant across triangle + flush)
    input  wire signed [15:0] tri_a0, tri_b0, tri_a1, tri_b1, tri_a2, tri_b2,
    input  wire               tri_tl0, tri_tl1, tri_tl2,
    input  wire        [14:0] tri_inv_area,
    input  wire               tri_sh_right,
    input  wire        [3:0]  tri_sh_amt,
    input  wire        [15:0] tri_z2,
    input  wire signed [16:0] tri_dz0, tri_dz1,
    input  wire signed [15:0] tri_nx2, tri_ny2, tri_nz2,
    input  wire signed [16:0] tri_dnx0, tri_dnx1, tri_dny0, tri_dny1, tri_dnz0, tri_dnz1,
    input  wire signed [15:0] tri_u2, tri_v2,
    input  wire signed [16:0] tri_du0, tri_du1, tri_dv0, tri_dv1,
    input  wire signed [15:0] tri_vr2, tri_vg2, tri_vb2,
    input  wire signed [16:0] tri_dvr0, tri_dvr1, tri_dvg0, tri_dvg1, tri_dvb0, tri_dvb1,
    input  wire        [28:0] tri_flags,

    // Global lighting, material, fog, and tone-mapping registers
    input  wire [3:0]   light_en,
    input  wire [63:0]  light_lx, light_ly, light_lz,
    input  wire [63:0]  light_hx, light_hy, light_hz,
    input  wire [63:0]  light_ldr, light_ldg, light_ldb,
    input  wire [63:0]  light_lsr, light_lsg, light_lsb,
    input  wire [15:0]  amb_r, amb_g, amb_b,
    input  wire [15:0]  mat_ks, mat_f0,
    input  wire [15:0]  fog_start, fog_inv_range,
    input  wire [15:0]  fog_col_r, fog_col_g, fog_col_b,
    input  wire         fog_en,
    input  wire         tonemap_en,

    // Per-lane statistics pulses
    output reg          early_z_rej_pulse,
    output reg          pixel_shaded_pulse
);
    // Unpack triangle render flags
    wire       flg_tex_en      = tri_flags[1];
    wire [1:0] flg_tex_mode    = tri_flags[3:2];
    wire [1:0] flg_shininess   = tri_flags[5:4];
    wire       flg_stencil_en  = tri_flags[6];
    wire [7:0] flg_stencil_ref = tri_flags[14:7];
    wire [2:0] flg_depth_func  = tri_flags[17:15];
    wire [7:0] flg_alpha       = tri_flags[25:18];
    wire       flg_z_write_en  = tri_flags[26];
    wire [1:0] flg_blend_mode  = tri_flags[28:27];

    // Constant subpixel offsets for this lane within 8x8 strip (0 mults!)
    localparam signed [23:0] DX_SUB = {19'd0, LANE_X, 2'b00};
    localparam signed [23:0] DY_SUB = {19'd0, LANE_Y, 2'b00};

    // -------------------------------------------------------------------------
    // Local 4-Strip Tile Depth, Stencil, and Color Registers (0 BRAM conflicts)
    // -------------------------------------------------------------------------
    reg [15:0] z_buf0,  z_buf1,  z_buf2,  z_buf3;
    reg [7:0]  st_buf0, st_buf1, st_buf2, st_buf3;
    reg [23:0] c_buf0,  c_buf1,  c_buf2,  c_buf3;

    assign resolve_color = (resolve_strip == 2'd0) ? c_buf0 :
                           (resolve_strip == 2'd1) ? c_buf1 :
                           (resolve_strip == 2'd2) ? c_buf2 : c_buf3;

    // -------------------------------------------------------------------------
    // Helper functions (pure combinational, shallow LUT depth)
    // -------------------------------------------------------------------------
    function [15:0] clamp_u16_s24;
        input signed [23:0] val;
        begin
            if (val <= 24'sd0)          clamp_u16_s24 = 16'd0;
            else if (val >= 24'sd65535) clamp_u16_s24 = 16'd65535;
            else                        clamp_u16_s24 = val[15:0];
        end
    endfunction

    function signed [15:0] clamp_s16_s24;
        input signed [23:0] val;
        begin
            if (val > 24'sd32767)       clamp_s16_s24 = 16'sd32767;
            else if (val < -24'sd32768) clamp_s16_s24 = -16'sd32768;
            else                        clamp_s16_s24 = val[15:0];
        end
    endfunction

    function [12:0] clamp_0_4096_s20;
        input signed [19:0] val;
        begin
            if (val <= 20'sd0)         clamp_0_4096_s20 = 13'd0;
            else if (val >= 20'sd4096) clamp_0_4096_s20 = 13'd4096;
            else                       clamp_0_4096_s20 = val[12:0];
        end
    endfunction

    function [15:0] rsqrt_lut_fn;
        input [4:0] idx;
        begin
            case (idx)
                5'd8:    rsqrt_lut_fn = 16'd7947;
                5'd9:    rsqrt_lut_fn = 16'd7517;
                5'd10:   rsqrt_lut_fn = 16'd7151;
                5'd11:   rsqrt_lut_fn = 16'd6833;
                5'd12:   rsqrt_lut_fn = 16'd6554;
                5'd13:   rsqrt_lut_fn = 16'd6306;
                5'd14:   rsqrt_lut_fn = 16'd6085;
                5'd15:   rsqrt_lut_fn = 16'd5885;
                5'd16:   rsqrt_lut_fn = 16'd5704;
                5'd17:   rsqrt_lut_fn = 16'd5539;
                5'd18:   rsqrt_lut_fn = 16'd5387;
                5'd19:   rsqrt_lut_fn = 16'd5247;
                5'd20:   rsqrt_lut_fn = 16'd5118;
                5'd21:   rsqrt_lut_fn = 16'd4997;
                5'd22:   rsqrt_lut_fn = 16'd4885;
                5'd23:   rsqrt_lut_fn = 16'd4780;
                5'd24:   rsqrt_lut_fn = 16'd4681;
                5'd25:   rsqrt_lut_fn = 16'd4588;
                5'd26:   rsqrt_lut_fn = 16'd4501;
                5'd27:   rsqrt_lut_fn = 16'd4418;
                5'd28:   rsqrt_lut_fn = 16'd4340;
                5'd29:   rsqrt_lut_fn = 16'd4266;
                5'd30:   rsqrt_lut_fn = 16'd4196;
                default: rsqrt_lut_fn = 16'd4128;
            endcase
        end
    endfunction

    function [7:0] tonemap_srgb_fn;
        input [15:0] hdr_q12;
        reg [4:0] seg;
        reg [7:0] y0, y1;
        reg [9:0] frac;
        reg [17:0] interp;
        begin
            // 32 segments across [0.0, 8.0) in steps of 0.25 (1024 in Q4.12)
            if (hdr_q12 >= 16'd31744) begin
                tonemap_srgb_fn = 8'd242;
            end else begin
                seg  = hdr_q12[14:10];
                frac = hdr_q12[9:0];
                case (seg)
                    5'd0:  begin y0 = 8'd0;   y1 = 8'd124; end
                    5'd1:  begin y0 = 8'd124; y1 = 8'd156; end
                    5'd2:  begin y0 = 8'd156; y1 = 8'd175; end
                    5'd3:  begin y0 = 8'd175; y1 = 8'd188; end
                    5'd4:  begin y0 = 8'd188; y1 = 8'd197; end
                    5'd5:  begin y0 = 8'd197; y1 = 8'd203; end
                    5'd6:  begin y0 = 8'd203; y1 = 8'd209; end
                    5'd7:  begin y0 = 8'd209; y1 = 8'd213; end
                    5'd8:  begin y0 = 8'd213; y1 = 8'd217; end
                    5'd9:  begin y0 = 8'd217; y1 = 8'd220; end
                    5'd10: begin y0 = 8'd220; y1 = 8'd222; end
                    5'd11: begin y0 = 8'd222; y1 = 8'd225; end
                    5'd12: begin y0 = 8'd225; y1 = 8'd227; end
                    5'd13: begin y0 = 8'd227; y1 = 8'd228; end
                    5'd14: begin y0 = 8'd228; y1 = 8'd230; end
                    5'd15: begin y0 = 8'd230; y1 = 8'd231; end
                    5'd16: begin y0 = 8'd231; y1 = 8'd232; end
                    5'd17: begin y0 = 8'd232; y1 = 8'd233; end
                    5'd18: begin y0 = 8'd233; y1 = 8'd234; end
                    5'd19: begin y0 = 8'd234; y1 = 8'd235; end
                    5'd20: begin y0 = 8'd235; y1 = 8'd236; end
                    5'd21: begin y0 = 8'd236; y1 = 8'd237; end
                    5'd22: begin y0 = 8'd237; y1 = 8'd238; end
                    5'd23: begin y0 = 8'd238; y1 = 8'd238; end
                    5'd24: begin y0 = 8'd238; y1 = 8'd239; end
                    5'd25: begin y0 = 8'd239; y1 = 8'd239; end
                    5'd26: begin y0 = 8'd239; y1 = 8'd240; end
                    5'd27: begin y0 = 8'd240; y1 = 8'd240; end
                    5'd28: begin y0 = 8'd240; y1 = 8'd241; end
                    5'd29: begin y0 = 8'd241; y1 = 8'd241; end
                    5'd30: begin y0 = 8'd241; y1 = 8'd242; end
                    default: begin y0 = 8'd242; y1 = 8'd242; end
                endcase
                // Linear interpolate inside segment (pure shift-add, 0 mults)
                interp = {6'd0, y0, 4'b0000}
                       + (frac[9] ? {7'd0, (y1 - y0), 3'b000} : 18'd0)
                       + (frac[8] ? {8'd0, (y1 - y0), 2'b00}  : 18'd0)
                       + (frac[7] ? {9'd0, (y1 - y0), 1'b0}   : 18'd0)
                       + (frac[6] ? {10'd0, (y1 - y0)}        : 18'd0);
                tonemap_srgb_fn = interp[11:4];
            end
        end
    endfunction

    // =========================================================================
    // PIPE STAGE 0: Edge Evaluation & Top-Left Coverage
    // =========================================================================
    wire signed [23:0] e0_c = e0_orig + ({{8{tri_a0[15]}}, tri_a0} * DX_SUB) + ({{8{tri_b0[15]}}, tri_b0} * DY_SUB);
    wire signed [23:0] e1_c = e1_orig + ({{8{tri_a1[15]}}, tri_a1} * DX_SUB) + ({{8{tri_b1[15]}}, tri_b1} * DY_SUB);
    wire signed [23:0] e2_c = e2_orig + ({{8{tri_a2[15]}}, tri_a2} * DX_SUB) + ({{8{tri_b2[15]}}, tri_b2} * DY_SUB);

    wire cov_c = strip_valid
              && (tri_tl0 ? (e0_c >= 24'sd0) : (e0_c > 24'sd0))
              && (tri_tl1 ? (e1_c >= 24'sd0) : (e1_c > 24'sd0))
              && (tri_tl2 ? (e2_c >= 24'sd0) : (e2_c > 24'sd0));

    reg        v_s0;
    reg [1:0]  st_s0;
    reg [22:0] e0_s0, e1_s0;

    always @(posedge clk) begin
        if (!rst_n) begin
            v_s0  <= 1'b0;
            st_s0 <= 2'd0;
            e0_s0 <= 23'd0;
            e1_s0 <= 23'd0;
        end else begin
            v_s0 <= cov_c;
            if (cov_c) begin
                st_s0 <= strip_id;
                e0_s0 <= e0_c[22:0];
                e1_s0 <= e1_c[22:0];
            end
        end
    end

    // =========================================================================
    // PIPE STAGE 1: Normalized Edge Mantissa Barrel Shift
    // =========================================================================
    wire [22:0] e0_sh = tri_sh_right ? (e0_s0 >> tri_sh_amt) : (e0_s0 << tri_sh_amt);
    wire [22:0] e1_sh = tri_sh_right ? (e1_s0 >> tri_sh_amt) : (e1_s0 << tri_sh_amt);

    reg        v_s1;
    reg [1:0]  st_s1;
    reg [15:0] e0m_s1, e1m_s1;

    always @(posedge clk) begin
        if (!rst_n) begin
            v_s1   <= 1'b0;
            st_s1  <= 2'd0;
            e0m_s1 <= 16'd0;
            e1m_s1 <= 16'd0;
        end else begin
            v_s1 <= v_s0;
            if (v_s0) begin
                st_s1  <= st_s0;
                e0m_s1 <= (e0_sh > 23'd65535) ? 16'd65535 : e0_sh[15:0];
                e1m_s1 <= (e1_sh > 23'd65535) ? 16'd65535 : e1_sh[15:0];
            end
        end
    end

    // =========================================================================
    // PIPE STAGE 2: Barycentric Weights w0, w1 (2 mults)
    // =========================================================================
    wire [30:0] w0_prod = e0m_s1 * tri_inv_area;
    wire [30:0] w1_prod = e1m_s1 * tri_inv_area;

    reg        v_s2;
    reg [1:0]  st_s2;
    reg [12:0] w0_s2, w1_s2;

    always @(posedge clk) begin
        if (!rst_n) begin
            v_s2  <= 1'b0;
            st_s2 <= 2'd0;
            w0_s2 <= 13'd0;
            w1_s2 <= 13'd0;
        end else begin
            v_s2 <= v_s1;
            if (v_s1) begin
                st_s2 <= st_s1;
                w0_s2 <= (w0_prod[30:16] > 15'd4096) ? 13'd4096 : w0_prod[28:16];
                w1_s2 <= (w1_prod[30:16] > 15'd4096) ? 13'd4096 : w1_prod[28:16];
            end
        end
    end

    // =========================================================================
    // PIPE STAGE 3: Depth z Interpolation (2 mults) + Tile Depth/Stencil Read
    // =========================================================================
    wire signed [30:0] zp0 = $signed({1'b0, w0_s2}) * tri_dz0;
    wire signed [30:0] zp1 = $signed({1'b0, w1_s2}) * tri_dz1;
    wire signed [31:0] zsum = {zp0[30], zp0} + {zp1[30], zp1};
    wire signed [23:0] z_interp_c = $signed({8'd0, tri_z2}) + {{4{zsum[31]}}, zsum[31:12]};

    wire [15:0] z_cur_c  = (st_s2 == 2'd0) ? z_buf0  :
                           (st_s2 == 2'd1) ? z_buf1  :
                           (st_s2 == 2'd2) ? z_buf2  : z_buf3;
    wire [7:0]  st_cur_c = (st_s2 == 2'd0) ? st_buf0 :
                           (st_s2 == 2'd1) ? st_buf1 :
                           (st_s2 == 2'd2) ? st_buf2 : st_buf3;

    reg        v_s3;
    reg [1:0]  st_s3;
    reg [12:0] w0_s3, w1_s3;
    reg [15:0] z_s3, z_cur_s3;
    reg [7:0]  st_cur_s3;

    always @(posedge clk) begin
        if (!rst_n) begin
            v_s3      <= 1'b0;
            st_s3     <= 2'd0;
            w0_s3     <= 13'd0;
            w1_s3     <= 13'd0;
            z_s3      <= 16'd0;
            z_cur_s3  <= 16'hFFFF;
            st_cur_s3 <= 8'd0;
        end else begin
            v_s3 <= v_s2;
            if (v_s2) begin
                st_s3     <= st_s2;
                w0_s3     <= w0_s2;
                w1_s3     <= w1_s2;
                z_s3      <= clamp_u16_s24(z_interp_c);
                z_cur_s3  <= z_cur_c;
                st_cur_s3 <= st_cur_c;
            end
        end
    end

    // =========================================================================
    // PIPE STAGE 4: Early-Z & 8-bit Stencil Test + Depth/Stencil Writeback
    // =========================================================================
    reg z_pass_c;
    always @(*) begin
        case (flg_depth_func)
            3'd0:    z_pass_c = 1'b0;
            3'd1:    z_pass_c = (z_s3 <  z_cur_s3);
            3'd2:    z_pass_c = (z_s3 == z_cur_s3);
            3'd3:    z_pass_c = (z_s3 <= z_cur_s3);
            3'd4:    z_pass_c = (z_s3 >  z_cur_s3);
            3'd5:    z_pass_c = (z_s3 != z_cur_s3);
            3'd6:    z_pass_c = (z_s3 >= z_cur_s3);
            default: z_pass_c = 1'b1;
        endcase
    end

    wire st_pass_c = (!flg_stencil_en) || (st_cur_s3 == flg_stencil_ref);
    wire pass_s4_c = v_s3 && z_pass_c && st_pass_c;

    reg        v_s4;
    reg [1:0]  st_s4;
    reg [12:0] w0_s4, w1_s4;
    reg [15:0] z_s4;

    always @(posedge clk) begin
        if (!rst_n) begin
            v_s4              <= 1'b0;
            st_s4             <= 2'd0;
            w0_s4             <= 13'd0;
            w1_s4             <= 13'd0;
            z_s4              <= 16'd0;
            early_z_rej_pulse <= 1'b0;
            z_buf0  <= 16'hFFFF; z_buf1  <= 16'hFFFF; z_buf2  <= 16'hFFFF; z_buf3  <= 16'hFFFF;
            st_buf0 <= 8'd0;     st_buf1 <= 8'd0;     st_buf2 <= 8'd0;     st_buf3 <= 8'd0;
        end else begin
            v_s4              <= pass_s4_c;
            early_z_rej_pulse <= v_s3 && (!z_pass_c || !st_pass_c);
            if (pass_s4_c) begin
                st_s4 <= st_s3;
                w0_s4 <= w0_s3;
                w1_s4 <= w1_s3;
                z_s4  <= z_s3;
            end
            // Tile clear or Early-Z/Stencil update (mutually exclusive)
            if (tile_clear_en) begin
                case (tile_clear_strip)
                    2'd0: begin z_buf0 <= 16'hFFFF; st_buf0 <= 8'd0; end
                    2'd1: begin z_buf1 <= 16'hFFFF; st_buf1 <= 8'd0; end
                    2'd2: begin z_buf2 <= 16'hFFFF; st_buf2 <= 8'd0; end
                    default: begin z_buf3 <= 16'hFFFF; st_buf3 <= 8'd0; end
                endcase
            end else if (pass_s4_c) begin
                if (flg_z_write_en) begin
                    case (st_s3)
                        2'd0: z_buf0 <= z_s3;
                        2'd1: z_buf1 <= z_s3;
                        2'd2: z_buf2 <= z_s3;
                        default: z_buf3 <= z_s3;
                    endcase
                end
                if (flg_stencil_en) begin
                    case (st_s3)
                        2'd0: st_buf0 <= flg_stencil_ref;
                        2'd1: st_buf1 <= flg_stencil_ref;
                        2'd2: st_buf2 <= flg_stencil_ref;
                        default: st_buf3 <= flg_stencil_ref;
                    endcase
                end
            end
        end
    end

    // =========================================================================
    // PIPE STAGE 5: 8-Attribute Barycentric Interp Multiply (16 mults)
    // =========================================================================
    reg        v_s5;
    reg [1:0]  st_s5;
    reg [15:0] z_s5;
    reg signed [30:0] pnx0_s5, pnx1_s5, pny0_s5, pny1_s5, pnz0_s5, pnz1_s5;
    reg signed [30:0] pu0_s5,  pu1_s5,  pv0_s5,  pv1_s5;
    reg signed [30:0] pvr0_s5, pvr1_s5, pvg0_s5, pvg1_s5, pvb0_s5, pvb1_s5;

    wire signed [13:0] w0_s4_s = $signed({1'b0, w0_s4});
    wire signed [13:0] w1_s4_s = $signed({1'b0, w1_s4});

    always @(posedge clk) begin
        if (!rst_n) begin
            v_s5 <= 1'b0; st_s5 <= 2'd0; z_s5 <= 16'd0;
            pnx0_s5 <= 31'sd0; pnx1_s5 <= 31'sd0;
            pny0_s5 <= 31'sd0; pny1_s5 <= 31'sd0;
            pnz0_s5 <= 31'sd0; pnz1_s5 <= 31'sd0;
            pu0_s5  <= 31'sd0; pu1_s5  <= 31'sd0;
            pv0_s5  <= 31'sd0; pv1_s5  <= 31'sd0;
            pvr0_s5 <= 31'sd0; pvr1_s5 <= 31'sd0;
            pvg0_s5 <= 31'sd0; pvg1_s5 <= 31'sd0;
            pvb0_s5 <= 31'sd0; pvb1_s5 <= 31'sd0;
        end else begin
            v_s5 <= v_s4;
            if (v_s4) begin
                st_s5   <= st_s4;
                z_s5    <= z_s4;
                pnx0_s5 <= w0_s4_s * tri_dnx0; pnx1_s5 <= w1_s4_s * tri_dnx1;
                pny0_s5 <= w0_s4_s * tri_dny0; pny1_s5 <= w1_s4_s * tri_dny1;
                pnz0_s5 <= w0_s4_s * tri_dnz0; pnz1_s5 <= w1_s4_s * tri_dnz1;
                pu0_s5  <= w0_s4_s * tri_du0;  pu1_s5  <= w1_s4_s * tri_du1;
                pv0_s5  <= w0_s4_s * tri_dv0;  pv1_s5  <= w1_s4_s * tri_dv1;
                pvr0_s5 <= w0_s4_s * tri_dvr0; pvr1_s5 <= w1_s4_s * tri_dvr1;
                pvg0_s5 <= w0_s4_s * tri_dvg0; pvg1_s5 <= w1_s4_s * tri_dvg1;
                pvb0_s5 <= w0_s4_s * tri_dvb0; pvb1_s5 <= w1_s4_s * tri_dvb1;
            end
        end
    end

    // =========================================================================
    // PIPE STAGE 6: Attribute Sums & Clamping
    // =========================================================================
    wire signed [31:0] snx = {pnx0_s5[30], pnx0_s5} + {pnx1_s5[30], pnx1_s5};
    wire signed [31:0] sny = {pny0_s5[30], pny0_s5} + {pny1_s5[30], pny1_s5};
    wire signed [31:0] snz = {pnz0_s5[30], pnz0_s5} + {pnz1_s5[30], pnz1_s5};
    wire signed [31:0] su  = {pu0_s5[30],  pu0_s5}  + {pu1_s5[30],  pu1_s5};
    wire signed [31:0] sv  = {pv0_s5[30],  pv0_s5}  + {pv1_s5[30],  pv1_s5};
    wire signed [31:0] svr = {pvr0_s5[30], pvr0_s5} + {pvr1_s5[30], pvr1_s5};
    wire signed [31:0] svg = {pvg0_s5[30], pvg0_s5} + {pvg1_s5[30], pvg1_s5};
    wire signed [31:0] svb = {pvb0_s5[30], pvb0_s5} + {pvb1_s5[30], pvb1_s5};

    wire signed [23:0] nx_c = {{8{tri_nx2[15]}}, tri_nx2} + {{4{snx[31]}}, snx[31:12]};
    wire signed [23:0] ny_c = {{8{tri_ny2[15]}}, tri_ny2} + {{4{sny[31]}}, sny[31:12]};
    wire signed [23:0] nz_c = {{8{tri_nz2[15]}}, tri_nz2} + {{4{snz[31]}}, snz[31:12]};
    wire signed [23:0] u_c  = {{8{tri_u2[15]}},  tri_u2}  + {{4{su[31]}},  su[31:12]};
    wire signed [23:0] v_c  = {{8{tri_v2[15]}},  tri_v2}  + {{4{sv[31]}},  sv[31:12]};
    wire signed [23:0] vr_c = {{8{tri_vr2[15]}}, tri_vr2} + {{4{svr[31]}}, svr[31:12]};
    wire signed [23:0] vg_c = {{8{tri_vg2[15]}}, tri_vg2} + {{4{svg[31]}}, svg[31:12]};
    wire signed [23:0] vb_c = {{8{tri_vb2[15]}}, tri_vb2} + {{4{svb[31]}}, svb[31:12]};

    reg        v_s6;
    reg [1:0]  st_s6;
    reg [15:0] z_s6;
    reg signed [15:0] nx_s6, ny_s6, nz_s6;
    reg signed [15:0] tu_s6, tv_s6;
    reg        [12:0] vr_s6, vg_s6, vb_s6;

    always @(posedge clk) begin
        if (!rst_n) begin
            v_s6 <= 1'b0; st_s6 <= 2'd0; z_s6 <= 16'd0;
            nx_s6 <= 16'sd0; ny_s6 <= 16'sd0; nz_s6 <= 16'sd4096;
            tu_s6 <= 16'sd0; tv_s6 <= 16'sd0;
            vr_s6 <= 13'd4096; vg_s6 <= 13'd4096; vb_s6 <= 13'd4096;
        end else begin
            v_s6 <= v_s5;
            if (v_s5) begin
                st_s6 <= st_s5;
                z_s6  <= z_s5;
                nx_s6 <= clamp_s16_s24(nx_c);
                ny_s6 <= clamp_s16_s24(ny_c);
                nz_s6 <= clamp_s16_s24(nz_c);
                tu_s6 <= clamp_s16_s24(u_c);
                tv_s6 <= clamp_s16_s24(v_c);
                vr_s6 <= clamp_0_4096_s20(vr_c[19:0]);
                vg_s6 <= clamp_0_4096_s20(vg_c[19:0]);
                vb_s6 <= clamp_0_4096_s20(vb_c[19:0]);
            end
        end
    end

    // =========================================================================
    // PIPE STAGE 7: UV Address Mode (Repeat/Clamp/Mirror), 4-Bank Texture Read,
    // and Bilinear Weight Multiply (4 mults)
    // =========================================================================
    reg [4:0] u0_idx, u1_idx, v0_idx, v1_idx;
    reg [7:0] fx_c, fy_c;

    always @(*) begin
        case (flg_tex_mode)
            2'd1: begin // CLAMP_TO_EDGE
                if (tu_s6 <= 16'sd0) begin
                    u0_idx = 5'd0; u1_idx = 5'd0; fx_c = 8'd0;
                end else if (tu_s6 >= 16'sd7936) begin // 31.0 in Q8.8
                    u0_idx = 5'd31; u1_idx = 5'd31; fx_c = 8'd0;
                end else begin
                    u0_idx = tu_s6[12:8];
                    u1_idx = (tu_s6[12:8] == 5'd31) ? 5'd31 : (tu_s6[12:8] + 5'd1);
                    fx_c   = tu_s6[7:0];
                end
                if (tv_s6 <= 16'sd0) begin
                    v0_idx = 5'd0; v1_idx = 5'd0; fy_c = 8'd0;
                end else if (tv_s6 >= 16'sd7936) begin
                    v0_idx = 5'd31; v1_idx = 5'd31; fy_c = 8'd0;
                end else begin
                    v0_idx = tv_s6[12:8];
                    v1_idx = (tv_s6[12:8] == 5'd31) ? 5'd31 : (tv_s6[12:8] + 5'd1);
                    fy_c   = tv_s6[7:0];
                end
            end
            2'd2: begin // MIRRORED_REPEAT
                if (tu_s6[13]) begin
                    u0_idx = 5'd31 - tu_s6[12:8];
                    u1_idx = (u0_idx == 5'd0) ? 5'd0 : (u0_idx - 5'd1);
                    fx_c   = tu_s6[7:0];
                end else begin
                    u0_idx = tu_s6[12:8];
                    u1_idx = (u0_idx == 5'd31) ? 5'd31 : (u0_idx + 5'd1);
                    fx_c   = tu_s6[7:0];
                end
                if (tv_s6[13]) begin
                    v0_idx = 5'd31 - tv_s6[12:8];
                    v1_idx = (v0_idx == 5'd0) ? 5'd0 : (v0_idx - 5'd1);
                    fy_c   = tv_s6[7:0];
                end else begin
                    v0_idx = tv_s6[12:8];
                    v1_idx = (v0_idx == 5'd31) ? 5'd31 : (v0_idx + 5'd1);
                    fy_c   = tv_s6[7:0];
                end
            end
            default: begin // REPEAT (mod 32)
                u0_idx = tu_s6[12:8];
                u1_idx = tu_s6[12:8] + 5'd1;
                fx_c   = tu_s6[7:0];
                v0_idx = tv_s6[12:8];
                v1_idx = tv_s6[12:8] + 5'd1;
                fy_c   = tv_s6[7:0];
            end
        endcase
    end

    // Conflict-free 4-bank addressing: bank (by, bx) = (y[0], x[0])
    wire [3:0] b_u_even = (u0_idx[0] == 1'b0) ? u0_idx[4:1] : u1_idx[4:1];
    wire [3:0] b_u_odd  = (u0_idx[0] == 1'b1) ? u0_idx[4:1] : u1_idx[4:1];
    wire [3:0] b_v_even = (v0_idx[0] == 1'b0) ? v0_idx[4:1] : v1_idx[4:1];
    wire [3:0] b_v_odd  = (v0_idx[0] == 1'b1) ? v0_idx[4:1] : v1_idx[4:1];

    wire [7:0] addr_b00 = {b_v_even, b_u_even};
    wire [7:0] addr_b01 = {b_v_even, b_u_odd};
    wire [7:0] addr_b10 = {b_v_odd,  b_u_even};
    wire [7:0] addr_b11 = {b_v_odd,  b_u_odd};

    // 4 Synchronous 256 x 24b Texture BRAM Banks (1W1R each -> clean $mem_v2)
    wire [7:0] tex_wr_baddr = {tex_wr_addr[9:6], tex_wr_addr[4:1]};
    wire       tex_wr_b00   = tex_wr_en && ({tex_wr_addr[5], tex_wr_addr[0]} == 2'b00);
    wire       tex_wr_b01   = tex_wr_en && ({tex_wr_addr[5], tex_wr_addr[0]} == 2'b01);
    wire       tex_wr_b10   = tex_wr_en && ({tex_wr_addr[5], tex_wr_addr[0]} == 2'b10);
    wire       tex_wr_b11   = tex_wr_en && ({tex_wr_addr[5], tex_wr_addr[0]} == 2'b11);

    reg [23:0] tex_b00 [0:255];
    reg [23:0] tex_b01 [0:255];
    reg [23:0] tex_b10 [0:255];
    reg [23:0] tex_b11 [0:255];
    reg [23:0] q_b00, q_b01, q_b10, q_b11;

    always @(posedge clk) begin
        if (tex_wr_b00) tex_b00[tex_wr_baddr] <= tex_wr_rgb;
        q_b00 <= tex_b00[addr_b00];
    end
    always @(posedge clk) begin
        if (tex_wr_b01) tex_b01[tex_wr_baddr] <= tex_wr_rgb;
        q_b01 <= tex_b01[addr_b01];
    end
    always @(posedge clk) begin
        if (tex_wr_b10) tex_b10[tex_wr_baddr] <= tex_wr_rgb;
        q_b10 <= tex_b10[addr_b10];
    end
    always @(posedge clk) begin
        if (tex_wr_b11) tex_b11[tex_wr_baddr] <= tex_wr_rgb;
        q_b11 <= tex_b11[addr_b11];
    end

    // Bilinear weights (4 unsigned 9x9 mults, 10-bit Q1.9 rounded weights)
    wire [8:0] om_fx = 9'd256 - {1'b0, fx_c};
    wire [8:0] om_fy = 9'd256 - {1'b0, fy_c};
    wire [17:0] bw00_c = (om_fx * om_fy) + 18'd64;
    wire [17:0] bw10_c = ({1'b0, fx_c} * om_fy) + 18'd64;
    wire [17:0] bw01_c = (om_fx * {1'b0, fy_c}) + 18'd64;
    wire [17:0] bw11_c = ({1'b0, fx_c} * {1'b0, fy_c}) + 18'd64;

    reg        v_s7;
    reg [1:0]  st_s7;
    reg [15:0] z_s7;
    reg signed [15:0] nx_s7, ny_s7, nz_s7;
    reg [12:0] vr_s7, vg_s7, vb_s7;
    reg [1:0]  sel00_s7, sel10_s7, sel01_s7, sel11_s7;
    reg [9:0]  bw00_s7, bw10_s7, bw01_s7, bw11_s7;

    always @(posedge clk) begin
        if (!rst_n) begin
            v_s7 <= 1'b0; st_s7 <= 2'd0; z_s7 <= 16'd0;
            nx_s7 <= 16'sd0; ny_s7 <= 16'sd0; nz_s7 <= 16'sd4096;
            vr_s7 <= 13'd4096; vg_s7 <= 13'd4096; vb_s7 <= 13'd4096;
            sel00_s7 <= 2'd0; sel10_s7 <= 2'd0; sel01_s7 <= 2'd0; sel11_s7 <= 2'd0;
            bw00_s7 <= 10'd512; bw10_s7 <= 10'd0; bw01_s7 <= 10'd0; bw11_s7 <= 10'd0;
        end else begin
            v_s7 <= v_s6;
            if (v_s6) begin
                st_s7    <= st_s6;
                z_s7     <= z_s6;
                nx_s7    <= nx_s6; ny_s7 <= ny_s6; nz_s7 <= nz_s6;
                vr_s7    <= vr_s6; vg_s7 <= vg_s6; vb_s7 <= vb_s6;
                sel00_s7 <= {v0_idx[0], u0_idx[0]};
                sel10_s7 <= {v0_idx[0], u1_idx[0]};
                sel01_s7 <= {v1_idx[0], u0_idx[0]};
                sel11_s7 <= {v1_idx[0], u1_idx[0]};
                bw00_s7  <= bw00_c[16:7];
                bw10_s7  <= bw10_c[16:7];
                bw01_s7  <= bw01_c[16:7];
                bw11_s7  <= bw11_c[16:7];
            end
        end
    end

    // =========================================================================
    // PIPE STAGE 8: 4-Bank Unswizzle + Bilinear Tap Multiplies (12 mults)
    //               + Normal Squared Components nx^2, ny^2, nz^2 (3 mults)
    // =========================================================================
    wire [23:0] t00 = (sel00_s7 == 2'b00) ? q_b00 : (sel00_s7 == 2'b01) ? q_b01 : (sel00_s7 == 2'b10) ? q_b10 : q_b11;
    wire [23:0] t10 = (sel10_s7 == 2'b00) ? q_b00 : (sel10_s7 == 2'b01) ? q_b01 : (sel10_s7 == 2'b10) ? q_b10 : q_b11;
    wire [23:0] t01 = (sel01_s7 == 2'b00) ? q_b00 : (sel01_s7 == 2'b01) ? q_b01 : (sel01_s7 == 2'b10) ? q_b10 : q_b11;
    wire [23:0] t11 = (sel11_s7 == 2'b00) ? q_b00 : (sel11_s7 == 2'b01) ? q_b01 : (sel11_s7 == 2'b10) ? q_b10 : q_b11;

    reg        v_s8;
    reg [1:0]  st_s8;
    reg [15:0] z_s8;
    reg signed [15:0] nx_s8, ny_s8, nz_s8;
    reg [12:0] vr_s8, vg_s8, vb_s8;
    reg [17:0] tr00_s8, tr10_s8, tr01_s8, tr11_s8;
    reg [17:0] tg00_s8, tg10_s8, tg01_s8, tg11_s8;
    reg [17:0] tb00_s8, tb10_s8, tb01_s8, tb11_s8;
    reg signed [31:0] nx2_s8, ny2_s8, nz2_s8;

    always @(posedge clk) begin
        if (!rst_n) begin
            v_s8 <= 1'b0; st_s8 <= 2'd0; z_s8 <= 16'd0;
            nx_s8 <= 16'sd0; ny_s8 <= 16'sd0; nz_s8 <= 16'sd4096;
            vr_s8 <= 13'd4096; vg_s8 <= 13'd4096; vb_s8 <= 13'd4096;
            tr00_s8 <= 18'd0; tr10_s8 <= 18'd0; tr01_s8 <= 18'd0; tr11_s8 <= 18'd0;
            tg00_s8 <= 18'd0; tg10_s8 <= 18'd0; tg01_s8 <= 18'd0; tg11_s8 <= 18'd0;
            tb00_s8 <= 18'd0; tb10_s8 <= 18'd0; tb01_s8 <= 18'd0; tb11_s8 <= 18'd0;
            nx2_s8 <= 32'sd0; ny2_s8 <= 32'sd0; nz2_s8 <= 32'sd0;
        end else begin
            v_s8 <= v_s7;
            if (v_s7) begin
                st_s8 <= st_s7; z_s8 <= z_s7;
                nx_s8 <= nx_s7; ny_s8 <= ny_s7; nz_s8 <= nz_s7;
                vr_s8 <= vr_s7; vg_s8 <= vg_s7; vb_s8 <= vb_s7;
                tr00_s8 <= t00[23:16] * bw00_s7; tr10_s8 <= t10[23:16] * bw10_s7;
                tr01_s8 <= t01[23:16] * bw01_s7; tr11_s8 <= t11[23:16] * bw11_s7;
                tg00_s8 <= t00[15: 8] * bw00_s7; tg10_s8 <= t10[15: 8] * bw10_s7;
                tg01_s8 <= t01[15: 8] * bw01_s7; tg11_s8 <= t11[15: 8] * bw11_s7;
                tb00_s8 <= t00[ 7: 0] * bw00_s7; tb10_s8 <= t10[ 7: 0] * bw10_s7;
                tb01_s8 <= t01[ 7: 0] * bw01_s7; tb11_s8 <= t11[ 7: 0] * bw11_s7;
                nx2_s8 <= nx_s7 * nx_s7;
                ny2_s8 <= ny_s7 * ny_s7;
                nz2_s8 <= nz_s7 * nz_s7;
            end
        end
    end

    // =========================================================================
    // PIPE STAGE 9: Bilinear RGB Sum + Normal Length-Squared Sum
    // =========================================================================
    wire [19:0] tr_sum = {2'b00, tr00_s8} + {2'b00, tr10_s8} + {2'b00, tr01_s8} + {2'b00, tr11_s8} + 20'd256;
    wire [19:0] tg_sum = {2'b00, tg00_s8} + {2'b00, tg10_s8} + {2'b00, tg01_s8} + {2'b00, tg11_s8} + 20'd256;
    wire [19:0] tb_sum = {2'b00, tb00_s8} + {2'b00, tb10_s8} + {2'b00, tb01_s8} + {2'b00, tb11_s8} + 20'd256;
    wire [7:0]  tex_r_c = flg_tex_en ? ((tr_sum[19:9] > 11'd255) ? 8'd255 : tr_sum[16:9]) : 8'd255;
    wire [7:0]  tex_g_c = flg_tex_en ? ((tg_sum[19:9] > 11'd255) ? 8'd255 : tg_sum[16:9]) : 8'd255;
    wire [7:0]  tex_b_c = flg_tex_en ? ((tb_sum[19:9] > 11'd255) ? 8'd255 : tb_sum[16:9]) : 8'd255;

    wire [33:0] n2_raw = {2'b00, nx2_s8[31:0]} + {2'b00, ny2_s8[31:0]} + {2'b00, nz2_s8[31:0]};
    wire [17:0] n2_c   = (n2_raw[33:12] > 22'd262143) ? 18'd262143 : n2_raw[29:12];

    reg        v_s9;
    reg [1:0]  st_s9;
    reg [15:0] z_s9;
    reg signed [15:0] nx_s9, ny_s9, nz_s9;
    reg [12:0] vr_s9, vg_s9, vb_s9;
    reg [7:0]  tex_r_s9, tex_g_s9, tex_b_s9;
    reg [17:0] n2_s9;

    always @(posedge clk) begin
        if (!rst_n) begin
            v_s9 <= 1'b0; st_s9 <= 2'd0; z_s9 <= 16'd0;
            nx_s9 <= 16'sd0; ny_s9 <= 16'sd0; nz_s9 <= 16'sd4096;
            vr_s9 <= 13'd4096; vg_s9 <= 13'd4096; vb_s9 <= 13'd4096;
            tex_r_s9 <= 8'd255; tex_g_s9 <= 8'd255; tex_b_s9 <= 8'd255;
            n2_s9 <= 18'd4096;
        end else begin
            v_s9 <= v_s8;
            if (v_s8) begin
                st_s9 <= st_s8; z_s9 <= z_s8;
                nx_s9 <= nx_s8; ny_s9 <= ny_s8; nz_s9 <= nz_s8;
                vr_s9 <= vr_s8; vg_s9 <= vg_s8; vb_s9 <= vb_s8;
                tex_r_s9 <= tex_r_c; tex_g_s9 <= tex_g_c; tex_b_s9 <= tex_b_c;
                n2_s9 <= n2_c;
            end
        end
    end

    // =========================================================================
    // PIPE STAGE 10: Albedo = Texture * Vertex Color (3 mults) +
    //                Even-Shift Normalizer & rsqrt LUT Lookup
    // =========================================================================
    wire [11:0] tex_rq12 = {tex_r_s9, tex_r_s9[7:4]};
    wire [11:0] tex_gq12 = {tex_g_s9, tex_g_s9[7:4]};
    wire [11:0] tex_bq12 = {tex_b_s9, tex_b_s9[7:4]};
    wire [24:0] alb_rp   = (tex_rq12 * vr_s9) + 25'd2048;
    wire [24:0] alb_gp   = (tex_gq12 * vg_s9) + 25'd2048;
    wire [24:0] alb_bp   = (tex_bq12 * vb_s9) + 25'd2048;

    // Even-shift normalizer into [1024, 4095] (Q4.12 [0.25, 1.0))
    reg [11:0] n2_mant_c;
    reg signed [3:0] n2_exp_c;
    reg        n2_zero_c;
    always @(*) begin
        n2_zero_c = (n2_s9 == 18'd0);
        if      (n2_s9[17] || n2_s9[16]) begin n2_mant_c = n2_s9[17:6];           n2_exp_c =  4'sd3; end
        else if (n2_s9[15] || n2_s9[14]) begin n2_mant_c = n2_s9[15:4];           n2_exp_c =  4'sd2; end
        else if (n2_s9[13] || n2_s9[12]) begin n2_mant_c = n2_s9[13:2];           n2_exp_c =  4'sd1; end
        else if (n2_s9[11] || n2_s9[10]) begin n2_mant_c = n2_s9[11:0];           n2_exp_c =  4'sd0; end
        else if (n2_s9[9]  || n2_s9[8])  begin n2_mant_c = {n2_s9[9:0], 2'b00};   n2_exp_c = -4'sd1; end
        else if (n2_s9[7]  || n2_s9[6])  begin n2_mant_c = {n2_s9[7:0], 4'b0000}; n2_exp_c = -4'sd2; end
        else if (n2_s9[5]  || n2_s9[4])  begin n2_mant_c = {n2_s9[5:0], 6'd0};    n2_exp_c = -4'sd3; end
        else if (n2_s9[3]  || n2_s9[2])  begin n2_mant_c = {n2_s9[3:0], 8'd0};    n2_exp_c = -4'sd4; end
        else                             begin n2_mant_c = {n2_s9[1:0], 10'd0};   n2_exp_c = -4'sd5; end
    end

    reg        v_s10;
    reg [1:0]  st_s10;
    reg [15:0] z_s10;
    reg signed [15:0] nx_s10, ny_s10, nz_s10;
    reg [12:0] alb_r_s10, alb_g_s10, alb_b_s10;
    reg [11:0] n2_m_s10;
    reg signed [3:0] n2_e_s10;
    reg        n2_z_s10;
    reg [15:0] y0_s10;

    always @(posedge clk) begin
        if (!rst_n) begin
            v_s10 <= 1'b0; st_s10 <= 2'd0; z_s10 <= 16'd0;
            nx_s10 <= 16'sd0; ny_s10 <= 16'sd0; nz_s10 <= 16'sd4096;
            alb_r_s10 <= 13'd0; alb_g_s10 <= 13'd0; alb_b_s10 <= 13'd0;
            n2_m_s10 <= 12'd1024; n2_e_s10 <= 4'sd0; n2_z_s10 <= 1'b0; y0_s10 <= 16'd4096;
        end else begin
            v_s10 <= v_s9;
            if (v_s9) begin
                st_s10 <= st_s9; z_s10 <= z_s9;
                nx_s10 <= nx_s9; ny_s10 <= ny_s9; nz_s10 <= nz_s9;
                alb_r_s10 <= alb_rp[24:12];
                alb_g_s10 <= alb_gp[24:12];
                alb_b_s10 <= alb_bp[24:12];
                n2_m_s10  <= n2_mant_c;
                n2_e_s10  <= n2_exp_c;
                n2_z_s10  <= n2_zero_c;
                y0_s10    <= rsqrt_lut_fn(n2_mant_c[11:7]);
            end
        end
    end

    // =========================================================================
    // PIPE STAGES 11-13: Newton-Raphson rsqrt (1 mult/stage -> 3 mults total)
    // =========================================================================
    wire [27:0] my0_p = n2_m_s10 * y0_s10;

    reg        v_s11;
    reg [1:0]  st_s11;
    reg [15:0] z_s11;
    reg signed [15:0] nx_s11, ny_s11, nz_s11;
    reg [12:0] alb_r_s11, alb_g_s11, alb_b_s11;
    reg signed [3:0] n2_e_s11;
    reg        n2_z_s11;
    reg [15:0] y0_s11, my0_s11;

    always @(posedge clk) begin
        if (!rst_n) begin
            v_s11 <= 1'b0; st_s11 <= 2'd0; z_s11 <= 16'd0;
            nx_s11 <= 16'sd0; ny_s11 <= 16'sd0; nz_s11 <= 16'sd4096;
            alb_r_s11 <= 13'd0; alb_g_s11 <= 13'd0; alb_b_s11 <= 13'd0;
            n2_e_s11 <= 4'sd0; n2_z_s11 <= 1'b0; y0_s11 <= 16'd4096; my0_s11 <= 16'd2048;
        end else begin
            v_s11 <= v_s10;
            if (v_s10) begin
                st_s11 <= st_s10; z_s11 <= z_s10;
                nx_s11 <= nx_s10; ny_s11 <= ny_s10; nz_s11 <= nz_s10;
                alb_r_s11 <= alb_r_s10; alb_g_s11 <= alb_g_s10; alb_b_s11 <= alb_b_s10;
                n2_e_s11 <= n2_e_s10; n2_z_s11 <= n2_z_s10;
                y0_s11   <= y0_s10;
                my0_s11  <= my0_p[27:12];
            end
        end
    end

    wire [31:0] my0sq_p = my0_s11 * y0_s11;
    wire [15:0] half_my0sq = {1'b0, my0sq_p[27:13]};
    wire [15:0] nr_fac_c = (half_my0sq >= 16'd6144) ? 16'd0 : (16'd6144 - half_my0sq);

    reg        v_s12;
    reg [1:0]  st_s12;
    reg [15:0] z_s12;
    reg signed [15:0] nx_s12, ny_s12, nz_s12;
    reg [12:0] alb_r_s12, alb_g_s12, alb_b_s12;
    reg signed [3:0] n2_e_s12;
    reg        n2_z_s12;
    reg [15:0] y0_s12, nr_fac_s12;

    always @(posedge clk) begin
        if (!rst_n) begin
            v_s12 <= 1'b0; st_s12 <= 2'd0; z_s12 <= 16'd0;
            nx_s12 <= 16'sd0; ny_s12 <= 16'sd0; nz_s12 <= 16'sd4096;
            alb_r_s12 <= 13'd0; alb_g_s12 <= 13'd0; alb_b_s12 <= 13'd0;
            n2_e_s12 <= 4'sd0; n2_z_s12 <= 1'b0; y0_s12 <= 16'd4096; nr_fac_s12 <= 16'd4096;
        end else begin
            v_s12 <= v_s11;
            if (v_s11) begin
                st_s12 <= st_s11; z_s12 <= z_s11;
                nx_s12 <= nx_s11; ny_s12 <= ny_s11; nz_s12 <= nz_s11;
                alb_r_s12 <= alb_r_s11; alb_g_s12 <= alb_g_s11; alb_b_s12 <= alb_b_s11;
                n2_e_s12   <= n2_e_s11;
                n2_z_s12   <= n2_z_s11;
                y0_s12     <= y0_s11;
                nr_fac_s12 <= nr_fac_c;
            end
        end
    end

    wire [31:0] y1_p = y0_s12 * nr_fac_s12;
    wire [15:0] y1_m = y1_p[27:12];
    reg  [15:0] inv_len_c;
    always @(*) begin
        if (n2_z_s12) begin
            inv_len_c = 16'd0;
        end else begin
            case (n2_e_s12)
                4'sd3:   inv_len_c = {3'b000, y1_m[15:3]};
                4'sd2:   inv_len_c = {2'b00,  y1_m[15:2]};
                4'sd1:   inv_len_c = {1'b0,   y1_m[15:1]};
                4'sd0:   inv_len_c = y1_m;
                -4'sd1:  inv_len_c = (y1_m[15]) ? 16'hFFFF : {y1_m[14:0], 1'b0};
                -4'sd2:  inv_len_c = (|y1_m[15:14]) ? 16'hFFFF : {y1_m[13:0], 2'b00};
                -4'sd3:  inv_len_c = (|y1_m[15:13]) ? 16'hFFFF : {y1_m[12:0], 3'b000};
                -4'sd4:  inv_len_c = (|y1_m[15:12]) ? 16'hFFFF : {y1_m[11:0], 4'b0000};
                default: inv_len_c = (|y1_m[15:11]) ? 16'hFFFF : {y1_m[10:0], 5'b00000};
            endcase
        end
    end

    reg        v_s13;
    reg [1:0]  st_s13;
    reg [15:0] z_s13;
    reg signed [15:0] nx_s13, ny_s13, nz_s13;
    reg [12:0] alb_r_s13, alb_g_s13, alb_b_s13;
    reg [15:0] inv_len_s13;

    always @(posedge clk) begin
        if (!rst_n) begin
            v_s13 <= 1'b0; st_s13 <= 2'd0; z_s13 <= 16'd0;
            nx_s13 <= 16'sd0; ny_s13 <= 16'sd0; nz_s13 <= 16'sd4096;
            alb_r_s13 <= 13'd0; alb_g_s13 <= 13'd0; alb_b_s13 <= 13'd0;
            inv_len_s13 <= 16'd4096;
        end else begin
            v_s13 <= v_s12;
            if (v_s12) begin
                st_s13 <= st_s12; z_s13 <= z_s12;
                nx_s13 <= nx_s12; ny_s13 <= ny_s12; nz_s13 <= nz_s12;
                alb_r_s13 <= alb_r_s12; alb_g_s13 <= alb_g_s12; alb_b_s13 <= alb_b_s12;
                inv_len_s13 <= inv_len_c;
            end
        end
    end

    // =========================================================================
    // PIPE STAGE 14: Apply inv_len -> Normalized Unit Normal N' (3 mults)
    // =========================================================================
    wire signed [32:0] nnx_p = nx_s13 * $signed({1'b0, inv_len_s13});
    wire signed [32:0] nny_p = ny_s13 * $signed({1'b0, inv_len_s13});
    wire signed [32:0] nnz_p = nz_s13 * $signed({1'b0, inv_len_s13});

    reg        v_s14;
    reg [1:0]  st_s14;
    reg [15:0] z_s14;
    reg signed [15:0] nx_s14, ny_s14, nz_s14;
    reg [12:0] alb_r_s14, alb_g_s14, alb_b_s14;

    always @(posedge clk) begin
        if (!rst_n) begin
            v_s14 <= 1'b0; st_s14 <= 2'd0; z_s14 <= 16'd0;
            nx_s14 <= 16'sd0; ny_s14 <= 16'sd0; nz_s14 <= 16'sd4096;
            alb_r_s14 <= 13'd0; alb_g_s14 <= 13'd0; alb_b_s14 <= 13'd0;
        end else begin
            v_s14 <= v_s13;
            if (v_s13) begin
                st_s14 <= st_s13; z_s14 <= z_s13;
                alb_r_s14 <= alb_r_s13; alb_g_s14 <= alb_g_s13; alb_b_s14 <= alb_b_s13;
                nx_s14 <= clamp_s16_s24({{3{nnx_p[32]}}, nnx_p[32:12]});
                ny_s14 <= clamp_s16_s24({{3{nny_p[32]}}, nny_p[32:12]});
                nz_s14 <= clamp_s16_s24({{3{nnz_p[32]}}, nnz_p[32:12]});
            end
        end
    end

    // =========================================================================
    // PIPE STAGES 15-22: 4-Light Energy-Conserving Blinn-Phong + Schlick Fresnel
    // 4 lights x 21 mults/light = 84 mults/lane, 1 mult per stage max!
    // =========================================================================
    // Sideband shift pipeline through Stages 15..22 (8 stages)
    reg [7:0]  v_lp;
    reg [1:0]  st_lp    [0:7];
    reg [15:0] z_lp     [0:7];
    reg [12:0] alb_r_lp [0:7];
    reg [12:0] alb_g_lp [0:7];
    reg [12:0] alb_b_lp [0:7];
    integer li;

    always @(posedge clk) begin
        if (!rst_n) begin
            v_lp <= 8'd0;
            for (li = 0; li < 8; li = li + 1) begin
                st_lp[li] <= 2'd0; z_lp[li] <= 16'd0;
                alb_r_lp[li] <= 13'd0; alb_g_lp[li] <= 13'd0; alb_b_lp[li] <= 13'd0;
            end
        end else begin
            v_lp <= {v_lp[6:0], v_s14};
            if (v_s14) begin
                st_lp[0] <= st_s14; z_lp[0] <= z_s14;
                alb_r_lp[0] <= alb_r_s14; alb_g_lp[0] <= alb_g_s14; alb_b_lp[0] <= alb_b_s14;
            end
            for (li = 1; li < 8; li = li + 1) begin
                if (v_lp[li - 1]) begin
                    st_lp[li] <= st_lp[li - 1]; z_lp[li] <= z_lp[li - 1];
                    alb_r_lp[li] <= alb_r_lp[li - 1];
                    alb_g_lp[li] <= alb_g_lp[li - 1];
                    alb_b_lp[li] <= alb_b_lp[li - 1];
                end
            end
        end
    end

    wire [15:0] dr_out [0:3];
    wire [15:0] dg_out [0:3];
    wire [15:0] db_out [0:3];
    wire [15:0] sr_out [0:3];
    wire [15:0] sg_out [0:3];
    wire [15:0] sb_out [0:3];

    wire [12:0] f0_clamped = (mat_f0 > 16'd4096) ? 13'd4096 : mat_f0[12:0];
    wire [12:0] om_f0      = 13'd4096 - f0_clamped;

    genvar gl;
    generate
        for (gl = 0; gl < 4; gl = gl + 1) begin : gen_light
            wire signed [15:0] lx_k  = light_lx[16*gl + 15 : 16*gl];
            wire signed [15:0] ly_k  = light_ly[16*gl + 15 : 16*gl];
            wire signed [15:0] lz_k  = light_lz[16*gl + 15 : 16*gl];
            wire signed [15:0] hx_k  = light_hx[16*gl + 15 : 16*gl];
            wire signed [15:0] hy_k  = light_hy[16*gl + 15 : 16*gl];
            wire signed [15:0] hz_k  = light_hz[16*gl + 15 : 16*gl];
            wire        [15:0] ldr_k = light_ldr[16*gl + 15 : 16*gl];
            wire        [15:0] ldg_k = light_ldg[16*gl + 15 : 16*gl];
            wire        [15:0] ldb_k = light_ldb[16*gl + 15 : 16*gl];
            wire        [15:0] lsr_k = light_lsr[16*gl + 15 : 16*gl];
            wire        [15:0] lsg_k = light_lsg[16*gl + 15 : 16*gl];
            wire        [15:0] lsb_k = light_lsb[16*gl + 15 : 16*gl];
            wire               en_k  = light_en[gl];

            // Stage 15: Dot-product component multiplies (6 mults)
            reg signed [27:0] dlx_15, dly_15, dlz_15;
            reg signed [27:0] dhx_15, dhy_15, dhz_15;
            wire signed [31:0] dlx_p = nx_s14 * lx_k;
            wire signed [31:0] dly_p = ny_s14 * ly_k;
            wire signed [31:0] dlz_p = nz_s14 * lz_k;
            wire signed [31:0] dhx_p = nx_s14 * hx_k;
            wire signed [31:0] dhy_p = ny_s14 * hy_k;
            wire signed [31:0] dhz_p = nz_s14 * hz_k;

            always @(posedge clk) begin
                if (!rst_n) begin
                    dlx_15 <= 28'sd0; dly_15 <= 28'sd0; dlz_15 <= 28'sd0;
                    dhx_15 <= 28'sd0; dhy_15 <= 28'sd0; dhz_15 <= 28'sd0;
                end else if (v_s14) begin
                    dlx_15 <= dlx_p[27:0]; dly_15 <= dly_p[27:0]; dlz_15 <= dlz_p[27:0];
                    dhx_15 <= dhx_p[27:0]; dhy_15 <= dhy_p[27:0]; dhz_15 <= dhz_p[27:0];
                end
            end

            // Stage 16: Sum & Clamp NdotL, NdotH, and (1 - NdotH)
            wire signed [29:0] ndl_sum = {{2{dlx_15[27]}}, dlx_15} + {{2{dly_15[27]}}, dly_15} + {{2{dlz_15[27]}}, dlz_15};
            wire signed [29:0] ndh_sum = {{2{dhx_15[27]}}, dhx_15} + {{2{dhy_15[27]}}, dhy_15} + {{2{dhz_15[27]}}, dhz_15};
            wire [12:0] ndl_16c = clamp_0_4096_s20({{2{ndl_sum[29]}}, ndl_sum[29:12]});
            wire [12:0] ndh_16c = clamp_0_4096_s20({{2{ndh_sum[29]}}, ndh_sum[29:12]});

            reg [12:0] ndl_16, ndh_16, omh_16;
            always @(posedge clk) begin
                if (!rst_n) begin
                    ndl_16 <= 13'd0; ndh_16 <= 13'd0; omh_16 <= 13'd4096;
                end else if (v_lp[0]) begin
                    ndl_16 <= ndl_16c;
                    ndh_16 <= ndh_16c;
                    omh_16 <= 13'd4096 - ndh_16c;
                end
            end

            // Stage 17: nh2 = ndh^2, f2 = (1 - ndh)^2 (2 mults)
            wire [25:0] nh2_p = ndh_16 * ndh_16;
            wire [25:0] f2_p  = omh_16 * omh_16;
            reg [12:0] ndl_17, ndh_17, nh2_17, omh_17, f2_17;
            always @(posedge clk) begin
                if (!rst_n) begin
                    ndl_17 <= 13'd0; ndh_17 <= 13'd0; nh2_17 <= 13'd0;
                    omh_17 <= 13'd4096; f2_17 <= 13'd4096;
                end else if (v_lp[1]) begin
                    ndl_17 <= ndl_16; ndh_17 <= ndh_16;
                    nh2_17 <= nh2_p[24:12];
                    omh_17 <= omh_16;
                    f2_17  <= f2_p[24:12];
                end
            end

            // Stage 18: nh4 = nh2^2, f4 = f2^2 (2 mults)
            wire [25:0] nh4_p = nh2_17 * nh2_17;
            wire [25:0] f4_p  = f2_17  * f2_17;
            reg [12:0] ndl_18, ndh_18, nh2_18, nh4_18, omh_18, f4_18;
            always @(posedge clk) begin
                if (!rst_n) begin
                    ndl_18 <= 13'd0; ndh_18 <= 13'd0; nh2_18 <= 13'd0;
                    nh4_18 <= 13'd0; omh_18 <= 13'd4096; f4_18 <= 13'd4096;
                end else if (v_lp[2]) begin
                    ndl_18 <= ndl_17; ndh_18 <= ndh_17; nh2_18 <= nh2_17;
                    nh4_18 <= nh4_p[24:12];
                    omh_18 <= omh_17;
                    f4_18  <= f4_p[24:12];
                end
            end

            // Stage 19: nh8 = nh4^2, f5 = f4 * omh (2 mults)
            wire [25:0] nh8_p = nh4_18 * nh4_18;
            wire [25:0] f5_p  = f4_18  * omh_18;
            reg [12:0] ndl_19, ndh_19, nh2_19, nh4_19, nh8_19, f5_19;
            always @(posedge clk) begin
                if (!rst_n) begin
                    ndl_19 <= 13'd0; ndh_19 <= 13'd0; nh2_19 <= 13'd0;
                    nh4_19 <= 13'd0; nh8_19 <= 13'd0; f5_19  <= 13'd4096;
                end else if (v_lp[3]) begin
                    ndl_19 <= ndl_18; ndh_19 <= ndh_18; nh2_19 <= nh2_18; nh4_19 <= nh4_18;
                    nh8_19 <= nh8_p[24:12];
                    f5_19  <= f5_p[24:12];
                end
            end

            // Stage 20: Shininess select & Schlick Fresnel F = F0 + (1-F0)*f5 (1 mult)
            wire [12:0] spow_20c = (flg_shininess == 2'd0) ? ndh_19 :
                                   (flg_shininess == 2'd1) ? nh2_19 :
                                   (flg_shininess == 2'd2) ? nh4_19 : nh8_19;
            wire [25:0] fres_p   = om_f0 * f5_19;
            wire [13:0] fres_sum = {1'b0, f0_clamped} + {1'b0, fres_p[24:12]};

            reg [12:0] ndl_20, spow_20, fres_20;
            always @(posedge clk) begin
                if (!rst_n) begin
                    ndl_20 <= 13'd0; spow_20 <= 13'd0; fres_20 <= 13'd0;
                end else if (v_lp[4]) begin
                    ndl_20  <= ndl_19;
                    spow_20 <= spow_20c;
                    fres_20 <= (fres_sum > 14'd4096) ? 13'd4096 : fres_sum[12:0];
                end
            end

            // Stage 21: Energy-conserving diffuse & specular weights (2 mults)
            wire [12:0] om_fres  = 13'd4096 - fres_20;
            wire [25:0] diff_wp  = ndl_20  * om_fres;
            wire [25:0] spec_wp  = spow_20 * fres_20;

            reg [12:0] diff_w_21, spec_w_21;
            always @(posedge clk) begin
                if (!rst_n) begin
                    diff_w_21 <= 13'd0; spec_w_21 <= 13'd0;
                end else if (v_lp[5]) begin
                    diff_w_21 <= en_k ? diff_wp[24:12] : 13'd0;
                    spec_w_21 <= en_k ? spec_wp[24:12] : 13'd0;
                end
            end

            // Stage 22: Per-light Diffuse & Specular RGB scaling (6 mults)
            wire [28:0] dr_p = diff_w_21 * ldr_k;
            wire [28:0] dg_p = diff_w_21 * ldg_k;
            wire [28:0] db_p = diff_w_21 * ldb_k;
            wire [28:0] sr_p = spec_w_21 * lsr_k;
            wire [28:0] sg_p = spec_w_21 * lsg_k;
            wire [28:0] sb_p = spec_w_21 * lsb_k;

            reg [15:0] dr_22, dg_22, db_22, sr_22, sg_22, sb_22;
            always @(posedge clk) begin
                if (!rst_n) begin
                    dr_22 <= 16'd0; dg_22 <= 16'd0; db_22 <= 16'd0;
                    sr_22 <= 16'd0; sg_22 <= 16'd0; sb_22 <= 16'd0;
                end else if (v_lp[6]) begin
                    dr_22 <= (dr_p[28:12] > 17'd65535) ? 16'd65535 : dr_p[27:12];
                    dg_22 <= (dg_p[28:12] > 17'd65535) ? 16'd65535 : dg_p[27:12];
                    db_22 <= (db_p[28:12] > 17'd65535) ? 16'd65535 : db_p[27:12];
                    sr_22 <= (sr_p[28:12] > 17'd65535) ? 16'd65535 : sr_p[27:12];
                    sg_22 <= (sg_p[28:12] > 17'd65535) ? 16'd65535 : sg_p[27:12];
                    sb_22 <= (sb_p[28:12] > 17'd65535) ? 16'd65535 : sb_p[27:12];
                end
            end

            assign dr_out[gl] = dr_22;
            assign dg_out[gl] = dg_22;
            assign db_out[gl] = db_22;
            assign sr_out[gl] = sr_22;
            assign sg_out[gl] = sg_22;
            assign sb_out[gl] = sb_22;
        end
    endgenerate

    // =========================================================================
    // PIPE STAGE 23: 4-Light HDR Reduction + Ambient + Depth Fog Factor (1 mult)
    // =========================================================================
    wire [18:0] sum_dr_c = {3'd0, amb_r} + {3'd0, dr_out[0]} + {3'd0, dr_out[1]} + {3'd0, dr_out[2]} + {3'd0, dr_out[3]};
    wire [18:0] sum_dg_c = {3'd0, amb_g} + {3'd0, dg_out[0]} + {3'd0, dg_out[1]} + {3'd0, dg_out[2]} + {3'd0, dg_out[3]};
    wire [18:0] sum_db_c = {3'd0, amb_b} + {3'd0, db_out[0]} + {3'd0, db_out[1]} + {3'd0, db_out[2]} + {3'd0, db_out[3]};
    wire [17:0] sum_sr_c = {2'd0, sr_out[0]} + {2'd0, sr_out[1]} + {2'd0, sr_out[2]} + {2'd0, sr_out[3]};
    wire [17:0] sum_sg_c = {2'd0, sg_out[0]} + {2'd0, sg_out[1]} + {2'd0, sg_out[2]} + {2'd0, sg_out[3]};
    wire [17:0] sum_sb_c = {2'd0, sb_out[0]} + {2'd0, sb_out[1]} + {2'd0, sb_out[2]} + {2'd0, sb_out[3]};

    wire [15:0] z_fog_diff = (z_lp[7] > fog_start) ? (z_lp[7] - fog_start) : 16'd0;
    wire [31:0] fog_fp     = z_fog_diff * fog_inv_range;

    reg        v_s23;
    reg [1:0]  st_s23;
    reg [12:0] alb_r_s23, alb_g_s23, alb_b_s23;
    reg [15:0] sum_dr_s23, sum_dg_s23, sum_db_s23;
    reg [15:0] sum_sr_s23, sum_sg_s23, sum_sb_s23;
    reg [12:0] fog_f_s23;

    always @(posedge clk) begin
        if (!rst_n) begin
            v_s23 <= 1'b0; st_s23 <= 2'd0;
            alb_r_s23 <= 13'd0; alb_g_s23 <= 13'd0; alb_b_s23 <= 13'd0;
            sum_dr_s23 <= 16'd0; sum_dg_s23 <= 16'd0; sum_db_s23 <= 16'd0;
            sum_sr_s23 <= 16'd0; sum_sg_s23 <= 16'd0; sum_sb_s23 <= 16'd0;
            fog_f_s23  <= 13'd0;
        end else begin
            v_s23 <= v_lp[7];
            if (v_lp[7]) begin
                st_s23     <= st_lp[7];
                alb_r_s23  <= alb_r_lp[7];
                alb_g_s23  <= alb_g_lp[7];
                alb_b_s23  <= alb_b_lp[7];
                sum_dr_s23 <= (sum_dr_c > 19'd65535) ? 16'd65535 : sum_dr_c[15:0];
                sum_dg_s23 <= (sum_dg_c > 19'd65535) ? 16'd65535 : sum_dg_c[15:0];
                sum_db_s23 <= (sum_db_c > 19'd65535) ? 16'd65535 : sum_db_c[15:0];
                sum_sr_s23 <= (sum_sr_c > 18'd65535) ? 16'd65535 : sum_sr_c[15:0];
                sum_sg_s23 <= (sum_sg_c > 18'd65535) ? 16'd65535 : sum_sg_c[15:0];
                sum_sb_s23 <= (sum_sb_c > 18'd65535) ? 16'd65535 : sum_sb_c[15:0];
                fog_f_s23  <= fog_en ? ((fog_fp[31:16] > 16'd4096) ? 13'd4096 : fog_fp[28:16]) : 13'd0;
            end
        end
    end

    // =========================================================================
    // PIPE STAGE 24: Material Albedo & Specular Modulation (6 mults)
    // =========================================================================
    wire [28:0] ldr_p = (alb_r_s23 * sum_dr_s23) + 29'd2048;
    wire [28:0] ldg_p = (alb_g_s23 * sum_dg_s23) + 29'd2048;
    wire [28:0] ldb_p = (alb_b_s23 * sum_db_s23) + 29'd2048;
    wire [31:0] lsr_p = (mat_ks * sum_sr_s23) + 32'd2048;
    wire [31:0] lsg_p = (mat_ks * sum_sg_s23) + 32'd2048;
    wire [31:0] lsb_p = (mat_ks * sum_sb_s23) + 32'd2048;

    reg        v_s24;
    reg [1:0]  st_s24;
    reg [15:0] lit_dr_s24, lit_dg_s24, lit_db_s24;
    reg [15:0] lit_sr_s24, lit_sg_s24, lit_sb_s24;
    reg [12:0] fog_f_s24;

    always @(posedge clk) begin
        if (!rst_n) begin
            v_s24 <= 1'b0; st_s24 <= 2'd0;
            lit_dr_s24 <= 16'd0; lit_dg_s24 <= 16'd0; lit_db_s24 <= 16'd0;
            lit_sr_s24 <= 16'd0; lit_sg_s24 <= 16'd0; lit_sb_s24 <= 16'd0;
            fog_f_s24  <= 13'd0;
        end else begin
            v_s24 <= v_s23;
            if (v_s23) begin
                st_s24     <= st_s23;
                fog_f_s24  <= fog_f_s23;
                lit_dr_s24 <= (ldr_p[28:12] > 17'd65535) ? 16'd65535 : ldr_p[27:12];
                lit_dg_s24 <= (ldg_p[28:12] > 17'd65535) ? 16'd65535 : ldg_p[27:12];
                lit_db_s24 <= (ldb_p[28:12] > 17'd65535) ? 16'd65535 : ldb_p[27:12];
                lit_sr_s24 <= (lsr_p[31:12] > 20'd65535) ? 16'd65535 : lsr_p[27:12];
                lit_sg_s24 <= (lsg_p[31:12] > 20'd65535) ? 16'd65535 : lsg_p[27:12];
                lit_sb_s24 <= (lsb_p[31:12] > 20'd65535) ? 16'd65535 : lsb_p[27:12];
            end
        end
    end

    // =========================================================================
    // PIPE STAGE 25: Combine Diffuse+Specular & Depth Fog Lerp (3 mults)
    // =========================================================================
    wire [16:0] hdr_r_c = {1'b0, lit_dr_s24} + {1'b0, lit_sr_s24};
    wire [16:0] hdr_g_c = {1'b0, lit_dg_s24} + {1'b0, lit_sg_s24};
    wire [16:0] hdr_b_c = {1'b0, lit_db_s24} + {1'b0, lit_sb_s24};
    wire [15:0] hdr_r_cl = hdr_r_c[16] ? 16'd65535 : hdr_r_c[15:0];
    wire [15:0] hdr_g_cl = hdr_g_c[16] ? 16'd65535 : hdr_g_c[15:0];
    wire [15:0] hdr_b_cl = hdr_b_c[16] ? 16'd65535 : hdr_b_c[15:0];

    wire signed [16:0] fdr = $signed({1'b0, fog_col_r}) - $signed({1'b0, hdr_r_cl});
    wire signed [16:0] fdg = $signed({1'b0, fog_col_g}) - $signed({1'b0, hdr_g_cl});
    wire signed [16:0] fdb = $signed({1'b0, fog_col_b}) - $signed({1'b0, hdr_b_cl});
    wire signed [30:0] fpr = fdr * $signed({1'b0, fog_f_s24});
    wire signed [30:0] fpg = fdg * $signed({1'b0, fog_f_s24});
    wire signed [30:0] fpb = fdb * $signed({1'b0, fog_f_s24});
    wire signed [23:0] fr_c = $signed({8'd0, hdr_r_cl}) + {{5{fpr[30]}}, fpr[30:12]};
    wire signed [23:0] fg_c = $signed({8'd0, hdr_g_cl}) + {{5{fpg[30]}}, fpg[30:12]};
    wire signed [23:0] fb_c = $signed({8'd0, hdr_b_cl}) + {{5{fpb[30]}}, fpb[30:12]};

    reg        v_s25;
    reg [1:0]  st_s25;
    reg [15:0] fog_r_s25, fog_g_s25, fog_b_s25;

    always @(posedge clk) begin
        if (!rst_n) begin
            v_s25 <= 1'b0; st_s25 <= 2'd0;
            fog_r_s25 <= 16'd0; fog_g_s25 <= 16'd0; fog_b_s25 <= 16'd0;
        end else begin
            v_s25 <= v_s24;
            if (v_s24) begin
                st_s25    <= st_s24;
                fog_r_s25 <= clamp_u16_s24(fr_c);
                fog_g_s25 <= clamp_u16_s24(fg_c);
                fog_b_s25 <= clamp_u16_s24(fb_c);
            end
        end
    end

    // =========================================================================
    // PIPE STAGE 26: Linear / Reinhard+sRGB Tone Mapping + Read Tile Color Buf
    // =========================================================================
    // Exact Q4.12 [0..4096] -> 8-bit [0..255]: x * 255 / 4096 = (x - (x >> 8)) >> 4
    wire [16:0] fog_r_rnd = {1'b0, fog_r_s25} - {9'd0, fog_r_s25[15:8]} + 17'd8;
    wire [16:0] fog_g_rnd = {1'b0, fog_g_s25} - {9'd0, fog_g_s25[15:8]} + 17'd8;
    wire [16:0] fog_b_rnd = {1'b0, fog_b_s25} - {9'd0, fog_b_s25[15:8]} + 17'd8;
    wire [7:0] lin_r = (fog_r_s25 >= 16'd4096) ? 8'd255 : ((fog_r_rnd[16:4] > 13'd255) ? 8'd255 : fog_r_rnd[11:4]);
    wire [7:0] lin_g = (fog_g_s25 >= 16'd4096) ? 8'd255 : ((fog_g_rnd[16:4] > 13'd255) ? 8'd255 : fog_g_rnd[11:4]);
    wire [7:0] lin_b = (fog_b_s25 >= 16'd4096) ? 8'd255 : ((fog_b_rnd[16:4] > 13'd255) ? 8'd255 : fog_b_rnd[11:4]);

    wire [7:0] tm_r  = tonemap_srgb_fn(fog_r_s25);
    wire [7:0] tm_g  = tonemap_srgb_fn(fog_g_s25);
    wire [7:0] tm_b  = tonemap_srgb_fn(fog_b_s25);

    wire [23:0] dst_cur_c = (st_s25 == 2'd0) ? c_buf0 :
                            (st_s25 == 2'd1) ? c_buf1 :
                            (st_s25 == 2'd2) ? c_buf2 : c_buf3;

    reg        v_s26;
    reg [1:0]  st_s26;
    reg [7:0]  src_r_s26, src_g_s26, src_b_s26;
    reg [7:0]  dst_r_s26, dst_g_s26, dst_b_s26;

    always @(posedge clk) begin
        if (!rst_n) begin
            v_s26 <= 1'b0; st_s26 <= 2'd0;
            src_r_s26 <= 8'd0; src_g_s26 <= 8'd0; src_b_s26 <= 8'd0;
            dst_r_s26 <= 8'd0; dst_g_s26 <= 8'd0; dst_b_s26 <= 8'd0;
        end else begin
            v_s26 <= v_s25;
            if (v_s25) begin
                st_s26    <= st_s25;
                src_r_s26 <= tonemap_en ? tm_r : lin_r;
                src_g_s26 <= tonemap_en ? tm_g : lin_g;
                src_b_s26 <= tonemap_en ? tm_b : lin_b;
                dst_r_s26 <= dst_cur_c[23:16];
                dst_g_s26 <= dst_cur_c[15: 8];
                dst_b_s26 <= dst_cur_c[ 7: 0];
            end
        end
    end

    // =========================================================================
    // PIPE STAGE 27: Programmable 4-Mode Alpha Blending (6 mults) & Writeback
    // =========================================================================
    wire [8:0] alpha_eff = (flg_alpha == 8'd255) ? 9'd256 : {1'b0, flg_alpha};
    wire [8:0] om_alpha  = 9'd256 - alpha_eff;

    reg [8:0] sf_r, sf_g, sf_b, df_all;
    always @(*) begin
        case (flg_blend_mode)
            2'd0: begin // Opaque
                sf_r = 9'd256; sf_g = 9'd256; sf_b = 9'd256; df_all = 9'd0;
            end
            2'd1: begin // Standard SrcAlpha / OneMinusSrcAlpha
                sf_r = alpha_eff; sf_g = alpha_eff; sf_b = alpha_eff; df_all = om_alpha;
            end
            2'd2: begin // Additive
                sf_r = alpha_eff; sf_g = alpha_eff; sf_b = alpha_eff; df_all = 9'd256;
            end
            default: begin // Multiply (src * dst)
                sf_r = {1'b0, dst_r_s26}; sf_g = {1'b0, dst_g_s26}; sf_b = {1'b0, dst_b_s26}; df_all = 9'd0;
            end
        endcase
    end

    wire [16:0] bsr = src_r_s26 * sf_r;
    wire [16:0] bsg = src_g_s26 * sf_g;
    wire [16:0] bsb = src_b_s26 * sf_b;
    wire [16:0] bdr = dst_r_s26 * df_all;
    wire [16:0] bdg = dst_g_s26 * df_all;
    wire [16:0] bdb = dst_b_s26 * df_all;

    wire [17:0] bl_r = {1'b0, bsr} + {1'b0, bdr} + 18'd128;
    wire [17:0] bl_g = {1'b0, bsg} + {1'b0, bdg} + 18'd128;
    wire [17:0] bl_b = {1'b0, bsb} + {1'b0, bdb} + 18'd128;

    wire [7:0] out_r_c = (bl_r[17:8] > 10'd255) ? 8'd255 : bl_r[15:8];
    wire [7:0] out_g_c = (bl_g[17:8] > 10'd255) ? 8'd255 : bl_g[15:8];
    wire [7:0] out_b_c = (bl_b[17:8] > 10'd255) ? 8'd255 : bl_b[15:8];

    always @(posedge clk) begin
        if (!rst_n) begin
            pixel_shaded_pulse <= 1'b0;
            c_buf0 <= 24'd0; c_buf1 <= 24'd0; c_buf2 <= 24'd0; c_buf3 <= 24'd0;
        end else begin
            pixel_shaded_pulse <= v_s26;
            if (tile_clear_en) begin
                case (tile_clear_strip)
                    2'd0: c_buf0 <= clear_color;
                    2'd1: c_buf1 <= clear_color;
                    2'd2: c_buf2 <= clear_color;
                    default: c_buf3 <= clear_color;
                endcase
            end else if (v_s26) begin
                case (st_s26)
                    2'd0: c_buf0 <= {out_r_c, out_g_c, out_b_c};
                    2'd1: c_buf1 <= {out_r_c, out_g_c, out_b_c};
                    2'd2: c_buf2 <= {out_r_c, out_g_c, out_b_c};
                    default: c_buf3 <= {out_r_c, out_g_c, out_b_c};
                endcase
            end
        end
    end
endmodule

// -----------------------------------------------------------------------------
// Top-Level Module: gpu_tile_raster_pipe (< 150 I/O pins)
// Integrates all 5 Heterogeneous Tile-Based GPU Subsystems + 64x64 Framebuffer BRAM
// -----------------------------------------------------------------------------
module gpu_tile_raster_pipe (
    input  wire        clk,
    input  wire        rst_n,

    // Narrow 32-bit Host Configuration / Texture / Vertex Load Bus
    input  wire        cfg_wr,
    input  wire [2:0]  cfg_sel,    // 0: regs, 1: 32x32 tex BRAM, 2: vertex BRAM
    input  wire [11:0] cfg_addr,
    input  wire [31:0] cfg_wdata,

    // Frame Control & Statistics
    input  wire        frame_start,
    input  wire [6:0]  tri_count,
    output wire        frame_busy,
    output reg         frame_done,
    output wire [6:0]  tris_culled,
    output reg  [15:0] pixels_shaded,
    output reg  [15:0] early_z_rejected,

    // 64x64 RGB888 Framebuffer Synchronous Readout Port
    input  wire        rd_en,
    input  wire [5:0]  rd_x,
    input  wire [5:0]  rd_y,
    output wire [7:0]  rd_r,
    output wire [7:0]  rd_g,
    output wire [7:0]  rd_b,
    output reg         rd_valid
);
    // -------------------------------------------------------------------------
    // Global Configuration Registers (MVP, Normal Matrix, 4 Lights, Material/Fog)
    // -------------------------------------------------------------------------
    reg signed [15:0] mvp_reg  [0:15];
    reg signed [15:0] nmat_reg [0:8];
    reg [23:0]        clear_color;
    reg [15:0]        amb_r, amb_g, amb_b;
    reg [15:0]        mat_ks, mat_f0;
    reg [15:0]        fog_start, fog_inv_range;
    reg [15:0]        fog_col_r, fog_col_g, fog_col_b;
    reg               fog_en, tonemap_en;

    reg [3:0]         light_en;
    reg signed [15:0] light_lx_r  [0:3];
    reg signed [15:0] light_ly_r  [0:3];
    reg signed [15:0] light_lz_r  [0:3];
    reg signed [15:0] light_hx_r  [0:3];
    reg signed [15:0] light_hy_r  [0:3];
    reg signed [15:0] light_hz_r  [0:3];
    reg        [15:0] light_ldr_r [0:3];
    reg        [15:0] light_ldg_r [0:3];
    reg        [15:0] light_ldb_r [0:3];
    reg        [15:0] light_lsr_r [0:3];
    reg        [15:0] light_lsg_r [0:3];
    reg        [15:0] light_lsb_r [0:3];

    integer ri;
    always @(posedge clk) begin
        if (!rst_n) begin
            for (ri = 0; ri < 16; ri = ri + 1)
                mvp_reg[ri] <= (ri == 0 || ri == 5 || ri == 10 || ri == 15) ? 16'sd4096 : 16'sd0;
            for (ri = 0; ri < 9; ri = ri + 1)
                nmat_reg[ri] <= (ri == 0 || ri == 4 || ri == 8) ? 16'sd4096 : 16'sd0;
            clear_color   <= 24'd0;
            amb_r <= 16'd512; amb_g <= 16'd512; amb_b <= 16'd512;
            mat_ks <= 16'd4096; mat_f0 <= 16'd164;
            fog_start <= 16'hFFFF; fog_inv_range <= 16'd0;
            fog_col_r <= 16'd0; fog_col_g <= 16'd0; fog_col_b <= 16'd0;
            fog_en <= 1'b0; tonemap_en <= 1'b0;
            light_en <= 4'b0000;
            for (ri = 0; ri < 4; ri = ri + 1) begin
                light_lx_r[ri]  <= 16'sd0; light_ly_r[ri]  <= 16'sd0; light_lz_r[ri]  <= 16'sd4096;
                light_hx_r[ri]  <= 16'sd0; light_hy_r[ri]  <= 16'sd0; light_hz_r[ri]  <= 16'sd4096;
                light_ldr_r[ri] <= 16'd0;  light_ldg_r[ri] <= 16'd0;  light_ldb_r[ri] <= 16'd0;
                light_lsr_r[ri] <= 16'd0;  light_lsg_r[ri] <= 16'd0;  light_lsb_r[ri] <= 16'd0;
            end
        end else if (cfg_wr && (cfg_sel == 3'd0)) begin
            if (cfg_addr[7:4] == 4'h0) begin
                mvp_reg[cfg_addr[3:0]] <= $signed(cfg_wdata[15:0]);
            end else if (cfg_addr[7:0] >= 8'h10 && cfg_addr[7:0] <= 8'h18) begin
                nmat_reg[cfg_addr[3:0]] <= $signed(cfg_wdata[15:0]);
            end else if (cfg_addr[7:4] == 4'h2) begin
                case (cfg_addr[3:0])
                    4'h0: clear_color <= cfg_wdata[23:0];
                    4'h1: amb_r <= cfg_wdata[15:0];
                    4'h2: amb_g <= cfg_wdata[15:0];
                    4'h3: amb_b <= cfg_wdata[15:0];
                    4'h4: begin mat_ks <= cfg_wdata[15:0]; mat_f0 <= cfg_wdata[31:16]; end
                    4'h5: begin fog_start <= cfg_wdata[15:0]; fog_inv_range <= cfg_wdata[31:16]; end
                    4'h6: begin fog_col_r <= cfg_wdata[15:0]; fog_col_g <= cfg_wdata[31:16]; end
                    4'h7: begin fog_col_b <= cfg_wdata[15:0]; fog_en <= cfg_wdata[16]; tonemap_en <= cfg_wdata[17]; end
                    default: ;
                endcase
            end else if (cfg_addr[7:6] == 2'b01) begin
                // Lights 0..3 at 0x40, 0x50, 0x60, 0x70
                case (cfg_addr[3:0])
                    4'h0: begin light_lx_r[cfg_addr[5:4]] <= $signed(cfg_wdata[15:0]); light_en[cfg_addr[5:4]] <= cfg_wdata[16]; end
                    4'h1: begin light_ly_r[cfg_addr[5:4]] <= $signed(cfg_wdata[15:0]); light_lz_r[cfg_addr[5:4]] <= $signed(cfg_wdata[31:16]); end
                    4'h2: begin light_hx_r[cfg_addr[5:4]] <= $signed(cfg_wdata[15:0]); light_hy_r[cfg_addr[5:4]] <= $signed(cfg_wdata[31:16]); end
                    4'h3: light_hz_r[cfg_addr[5:4]] <= $signed(cfg_wdata[15:0]);
                    4'h4: begin light_ldr_r[cfg_addr[5:4]] <= cfg_wdata[15:0]; light_ldg_r[cfg_addr[5:4]] <= cfg_wdata[31:16]; end
                    4'h5: begin light_ldb_r[cfg_addr[5:4]] <= cfg_wdata[15:0]; light_lsr_r[cfg_addr[5:4]] <= cfg_wdata[31:16]; end
                    4'h6: begin light_lsg_r[cfg_addr[5:4]] <= cfg_wdata[15:0]; light_lsb_r[cfg_addr[5:4]] <= cfg_wdata[31:16]; end
                    default: ;
                endcase
            end
        end
    end

    // Pack flat buses for submodules (pure Verilog-2005)
    wire [255:0] mvp_bus = {
        mvp_reg[15], mvp_reg[14], mvp_reg[13], mvp_reg[12],
        mvp_reg[11], mvp_reg[10], mvp_reg[ 9], mvp_reg[ 8],
        mvp_reg[ 7], mvp_reg[ 6], mvp_reg[ 5], mvp_reg[ 4],
        mvp_reg[ 3], mvp_reg[ 2], mvp_reg[ 1], mvp_reg[ 0]
    };
    wire [143:0] nmat_bus = {
        nmat_reg[8], nmat_reg[7], nmat_reg[6],
        nmat_reg[5], nmat_reg[4], nmat_reg[3],
        nmat_reg[2], nmat_reg[1], nmat_reg[0]
    };
    wire [63:0] light_lx_bus  = {light_lx_r[3],  light_lx_r[2],  light_lx_r[1],  light_lx_r[0]};
    wire [63:0] light_ly_bus  = {light_ly_r[3],  light_ly_r[2],  light_ly_r[1],  light_ly_r[0]};
    wire [63:0] light_lz_bus  = {light_lz_r[3],  light_lz_r[2],  light_lz_r[1],  light_lz_r[0]};
    wire [63:0] light_hx_bus  = {light_hx_r[3],  light_hx_r[2],  light_hx_r[1],  light_hx_r[0]};
    wire [63:0] light_hy_bus  = {light_hy_r[3],  light_hy_r[2],  light_hy_r[1],  light_hy_r[0]};
    wire [63:0] light_hz_bus  = {light_hz_r[3],  light_hz_r[2],  light_hz_r[1],  light_hz_r[0]};
    wire [63:0] light_ldr_bus = {light_ldr_r[3], light_ldr_r[2], light_ldr_r[1], light_ldr_r[0]};
    wire [63:0] light_ldg_bus = {light_ldg_r[3], light_ldg_r[2], light_ldg_r[1], light_ldg_r[0]};
    wire [63:0] light_ldb_bus = {light_ldb_r[3], light_ldb_r[2], light_ldb_r[1], light_ldb_r[0]};
    wire [63:0] light_lsr_bus = {light_lsr_r[3], light_lsr_r[2], light_lsr_r[1], light_lsr_r[0]};
    wire [63:0] light_lsg_bus = {light_lsg_r[3], light_lsg_r[2], light_lsg_r[1], light_lsg_r[0]};
    wire [63:0] light_lsb_bus = {light_lsb_r[3], light_lsb_r[2], light_lsb_r[1], light_lsb_r[0]};

    // -------------------------------------------------------------------------
    // Stage 1: Vertex Shader & Triangle Setup
    // -------------------------------------------------------------------------
    wire         s1_done;
    wire         s1_tri_valid;
    wire [5:0]   s1_tri_id;
    wire [669:0] s1_tri_data;
    wire [5:0]   s1_bmin_x, s1_bmax_x, s1_bmin_y, s1_bmax_y;
    wire signed [15:0] s1_a0, s1_b0, s1_a1, s1_b1, s1_a2, s1_b2;
    wire signed [23:0] s1_c0, s1_c1, s1_c2;
    wire         s1_tl0, s1_tl1, s1_tl2;
    reg          s1_start_pulse;

    gpu_vertex_setup u_vertex_setup (
        .clk          (clk),
        .rst_n        (rst_n),
        .vmem_wr_en   (cfg_wr && (cfg_sel == 3'd2)),
        .vmem_wr_addr (cfg_addr[10:0]),
        .vmem_wr_data (cfg_wdata),
        .mvp_bus      (mvp_bus),
        .nmat_bus     (nmat_bus),
        .start        (s1_start_pulse),
        .tri_count    (tri_count),
        .done         (s1_done),
        .tris_culled  (tris_culled),
        .tri_valid    (s1_tri_valid),
        .tri_out_id   (s1_tri_id),
        .tri_out_data (s1_tri_data),
        .bbox_min_x   (s1_bmin_x),
        .bbox_max_x   (s1_bmax_x),
        .bbox_min_y   (s1_bmin_y),
        .bbox_max_y   (s1_bmax_y),
        .bin_a0       (s1_a0), .bin_b0 (s1_b0), .bin_c0 (s1_c0),
        .bin_a1       (s1_a1), .bin_b1 (s1_b1), .bin_c1 (s1_c1),
        .bin_a2       (s1_a2), .bin_b2 (s1_b2), .bin_c2 (s1_c2),
        .bin_tl0      (s1_tl0), .bin_tl1 (s1_tl1), .bin_tl2 (s1_tl2)
    );

    // Transformed Triangle Buffer BRAM (64 x 670b, 1W1R synchronous)
    reg [669:0] tri_buf_mem [0:63];
    reg [5:0]   tri_buf_raddr;
    reg [669:0] tri_buf_rdata;

    always @(posedge clk) begin
        if (s1_tri_valid)
            tri_buf_mem[s1_tri_id] <= s1_tri_data;
        tri_buf_rdata <= tri_buf_mem[tri_buf_raddr];
    end

    // -------------------------------------------------------------------------
    // Stage 2: 16-Tile Screen-Space Binning Engine
    // -------------------------------------------------------------------------
    reg        clear_bins_pulse;
    reg  [3:0] cur_tile;
    reg  [5:0] cur_slot;
    wire [5:0] bin_rd_tri_id;
    wire [6:0] bin_rd_tile_cnt;

    gpu_tile_binner u_tile_binner (
        .clk           (clk),
        .rst_n         (rst_n),
        .clear_bins    (clear_bins_pulse),
        .tri_valid     (s1_tri_valid),
        .tri_id        (s1_tri_id),
        .bbox_min_x    (s1_bmin_x),
        .bbox_max_x    (s1_bmax_x),
        .bbox_min_y    (s1_bmin_y),
        .bbox_max_y    (s1_bmax_y),
        .a0            (s1_a0), .b0 (s1_b0), .c0 (s1_c0),
        .a1            (s1_a1), .b1 (s1_b1), .c1 (s1_c1),
        .a2            (s1_a2), .b2 (s1_b2), .c2 (s1_c2),
        .tl0           (s1_tl0), .tl1 (s1_tl1), .tl2 (s1_tl2),
        .rd_tile_id    (cur_tile),
        .rd_slot_idx   (cur_slot),
        .rd_tri_id     (bin_rd_tri_id),
        .rd_tile_count (bin_rd_tile_cnt)
    );

    // -------------------------------------------------------------------------
    // Active Triangle Broadcast Registers (unpacked from tri_buf_rdata)
    // -------------------------------------------------------------------------
    reg [669:0] act_tri;

    wire signed [15:0] act_a0   = act_tri[ 15:  0];
    wire signed [15:0] act_b0   = act_tri[ 31: 16];
    wire signed [15:0] act_a1   = act_tri[ 47: 32];
    wire signed [15:0] act_b1   = act_tri[ 63: 48];
    wire signed [15:0] act_a2   = act_tri[ 79: 64];
    wire signed [15:0] act_b2   = act_tri[ 95: 80];
    wire signed [23:0] act_c0   = act_tri[119: 96];
    wire signed [23:0] act_c1   = act_tri[143:120];
    wire signed [23:0] act_c2   = act_tri[167:144];
    wire               act_tl0  = act_tri[168];
    wire               act_tl1  = act_tri[169];
    wire               act_tl2  = act_tri[170];
    wire        [14:0] act_inva = act_tri[185:171];
    wire               act_shr  = act_tri[186];
    wire        [3:0]  act_sha  = act_tri[190:187];
    wire        [15:0] act_z2   = act_tri[206:191];
    wire signed [16:0] act_dz0  = act_tri[223:207];
    wire signed [16:0] act_dz1  = act_tri[240:224];
    wire signed [15:0] act_nx2  = act_tri[256:241];
    wire signed [15:0] act_ny2  = act_tri[272:257];
    wire signed [15:0] act_nz2  = act_tri[288:273];
    wire signed [16:0] act_dnx0 = act_tri[305:289];
    wire signed [16:0] act_dnx1 = act_tri[322:306];
    wire signed [16:0] act_dny0 = act_tri[339:323];
    wire signed [16:0] act_dny1 = act_tri[356:340];
    wire signed [16:0] act_dnz0 = act_tri[373:357];
    wire signed [16:0] act_dnz1 = act_tri[390:374];
    wire signed [15:0] act_u2   = act_tri[406:391];
    wire signed [15:0] act_v2   = act_tri[422:407];
    wire signed [16:0] act_du0  = act_tri[439:423];
    wire signed [16:0] act_du1  = act_tri[456:440];
    wire signed [16:0] act_dv0  = act_tri[473:457];
    wire signed [16:0] act_dv1  = act_tri[490:474];
    wire signed [15:0] act_vr2  = act_tri[506:491];
    wire signed [15:0] act_vg2  = act_tri[522:507];
    wire signed [15:0] act_vb2  = act_tri[538:523];
    wire signed [16:0] act_dvr0 = act_tri[555:539];
    wire signed [16:0] act_dvr1 = act_tri[572:556];
    wire signed [16:0] act_dvg0 = act_tri[589:573];
    wire signed [16:0] act_dvg1 = act_tri[606:590];
    wire signed [16:0] act_dvb0 = act_tri[623:607];
    wire signed [16:0] act_dvb1 = act_tri[640:624];
    wire        [28:0] act_flgs = act_tri[669:641];

    // -------------------------------------------------------------------------
    // Stages 3 & 4: 64 Parallel Pixel Lanes (8x8 Super-Quad per Cycle)
    // -------------------------------------------------------------------------
    reg               tile_clear_en;
    reg  [1:0]        tile_clear_strip;
    reg  [1:0]        resolve_strip;
    reg               strip_valid;
    reg  [1:0]        strip_id;
    reg signed [23:0] e0_orig, e1_orig, e2_orig;

    wire [23:0] lane_res_col [0:63];
    wire [63:0] lane_ez_rej;
    wire [63:0] lane_shaded;

    wire tex_load_en = cfg_wr && (cfg_sel == 3'd1);

    genvar gp;
    generate
        for (gp = 0; gp < 64; gp = gp + 1) begin : gen_pix
            gpu_pixel_lane #(
                .LANE_X (gp[2:0]),
                .LANE_Y (gp[5:3])
            ) u_lane (
                .clk                (clk),
                .rst_n              (rst_n),
                .tile_clear_en      (tile_clear_en),
                .tile_clear_strip   (tile_clear_strip),
                .clear_color        (clear_color),
                .resolve_strip      (resolve_strip),
                .resolve_color      (lane_res_col[gp]),
                .tex_wr_en          (tex_load_en),
                .tex_wr_addr        (cfg_addr[9:0]),
                .tex_wr_rgb         (cfg_wdata[23:0]),
                .strip_valid        (strip_valid),
                .strip_id           (strip_id),
                .e0_orig            (e0_orig),
                .e1_orig            (e1_orig),
                .e2_orig            (e2_orig),
                .tri_a0             (act_a0), .tri_b0 (act_b0),
                .tri_a1             (act_a1), .tri_b1 (act_b1),
                .tri_a2             (act_a2), .tri_b2 (act_b2),
                .tri_tl0            (act_tl0), .tri_tl1 (act_tl1), .tri_tl2 (act_tl2),
                .tri_inv_area       (act_inva),
                .tri_sh_right       (act_shr),
                .tri_sh_amt         (act_sha),
                .tri_z2             (act_z2),
                .tri_dz0            (act_dz0), .tri_dz1 (act_dz1),
                .tri_nx2            (act_nx2), .tri_ny2 (act_ny2), .tri_nz2 (act_nz2),
                .tri_dnx0           (act_dnx0), .tri_dnx1 (act_dnx1),
                .tri_dny0           (act_dny0), .tri_dny1 (act_dny1),
                .tri_dnz0           (act_dnz0), .tri_dnz1 (act_dnz1),
                .tri_u2             (act_u2), .tri_v2 (act_v2),
                .tri_du0            (act_du0), .tri_du1 (act_du1),
                .tri_dv0            (act_dv0), .tri_dv1 (act_dv1),
                .tri_vr2            (act_vr2), .tri_vg2 (act_vg2), .tri_vb2 (act_vb2),
                .tri_dvr0           (act_dvr0), .tri_dvr1 (act_dvr1),
                .tri_dvg0           (act_dvg0), .tri_dvg1 (act_dvg1),
                .tri_dvb0           (act_dvb0), .tri_dvb1 (act_dvb1),
                .tri_flags          (act_flgs),
                .light_en           (light_en),
                .light_lx           (light_lx_bus), .light_ly (light_ly_bus), .light_lz (light_lz_bus),
                .light_hx           (light_hx_bus), .light_hy (light_hy_bus), .light_hz (light_hz_bus),
                .light_ldr          (light_ldr_bus), .light_ldg (light_ldg_bus), .light_ldb (light_ldb_bus),
                .light_lsr          (light_lsr_bus), .light_lsg (light_lsg_bus), .light_lsb (light_lsb_bus),
                .amb_r              (amb_r), .amb_g (amb_g), .amb_b (amb_b),
                .mat_ks             (mat_ks), .mat_f0 (mat_f0),
                .fog_start          (fog_start), .fog_inv_range (fog_inv_range),
                .fog_col_r          (fog_col_r), .fog_col_g (fog_col_g), .fog_col_b (fog_col_b),
                .fog_en             (fog_en),
                .tonemap_en         (tonemap_en),
                .early_z_rej_pulse  (lane_ez_rej[gp]),
                .pixel_shaded_pulse (lane_shaded[gp])
            );
        end
    endgenerate

    // Pipelined 64-bit Popcounts for Performance Counters
    wire [6:0] ez_rej_pop, shaded_pop;
    gpu_popcount64 u_pop_ez     (.clk(clk), .rst_n(rst_n), .bits_in(lane_ez_rej), .count_out(ez_rej_pop));
    gpu_popcount64 u_pop_shaded (.clk(clk), .rst_n(rst_n), .bits_in(lane_shaded), .count_out(shaded_pop));

    // -------------------------------------------------------------------------
    // Stage 5: 2-Level Pipelined 64:1 Tile Resolve Mux & 64x64 Framebuffer BRAM
    // -------------------------------------------------------------------------
    reg        res_v1, res_v2;
    reg [2:0]  res_lane_hi_1;
    reg [11:0] res_fb_addr_1, res_fb_addr_2;
    reg [23:0] res_grp_col [0:7];
    reg [23:0] res_fb_data_2;

    reg        res_req;
    reg [5:0]  res_lane_sel;
    reg [11:0] res_fb_addr_0;

    integer gi_r;
    always @(posedge clk) begin
        if (!rst_n) begin
            res_v1 <= 1'b0; res_v2 <= 1'b0;
            res_lane_hi_1 <= 3'd0;
            res_fb_addr_1 <= 12'd0; res_fb_addr_2 <= 12'd0;
            res_fb_data_2 <= 24'd0;
            for (gi_r = 0; gi_r < 8; gi_r = gi_r + 1) res_grp_col[gi_r] <= 24'd0;
        end else begin
            // Level 1: 8 groups of 8:1 muxes
            res_v1        <= res_req;
            res_lane_hi_1 <= res_lane_sel[5:3];
            res_fb_addr_1 <= res_fb_addr_0;
            for (gi_r = 0; gi_r < 8; gi_r = gi_r + 1) begin
                res_grp_col[gi_r] <= lane_res_col[{gi_r[2:0], res_lane_sel[2:0]}];
            end
            // Level 2: final 8:1 mux -> Framebuffer write
            res_v2        <= res_v1;
            res_fb_addr_2 <= res_fb_addr_1;
            res_fb_data_2 <= res_grp_col[res_lane_hi_1];
        end
    end

    // Synchronous 64x64 RGB888 Output Framebuffer BRAM (4096 x 24b, 1W1R)
    reg [23:0] fb_mem [0:4095];
    reg [23:0] fb_rdata;
    wire [11:0] host_rd_addr = {rd_y, rd_x};

    always @(posedge clk) begin
        if (res_v2)
            fb_mem[res_fb_addr_2] <= res_fb_data_2;
        fb_rdata <= fb_mem[host_rd_addr];
    end

    always @(posedge clk) begin
        if (!rst_n) rd_valid <= 1'b0;
        else        rd_valid <= rd_en;
    end
    assign rd_r = fb_rdata[23:16];
    assign rd_g = fb_rdata[15: 8];
    assign rd_b = fb_rdata[ 7: 0];

    // -------------------------------------------------------------------------
    // Top-Level Tile-Based Scheduler & Pipeline Sequencer FSM
    // -------------------------------------------------------------------------
    localparam [3:0]
        F_IDLE       = 4'd0,
        F_VTX_BIN    = 4'd1,
        F_TILE_CLR   = 4'd2,
        F_TRI_FETCH0 = 4'd3,
        F_TRI_FETCH1 = 4'd4,
        F_TRI_FETCH2 = 4'd5,
        F_TRI_LATCH  = 4'd6,
        F_ORIG_CALC  = 4'd7,
        F_STRIP_RUN  = 4'd8,
        F_TRI_FLUSH  = 4'd9,
        F_RESOLVE    = 4'd10,
        F_RES_DRAIN  = 4'd11,
        F_DONE       = 4'd12;

    reg [3:0] fstate;
    reg [5:0] flush_cnt;
    reg [8:0] res_cnt;
    reg [1:0] strip_cnt;
    reg [1:0] clr_cnt;
    reg signed [23:0] tile_e0_base, tile_e1_base, tile_e2_base;

    assign frame_busy = (fstate != F_IDLE);

    // Strip origin helper from tile origin (cur_tile = {ty[1:0], tx[1:0]})
    wire [1:0] cur_tx = cur_tile[1:0];
    wire [1:0] cur_ty = cur_tile[3:2];
    wire signed [23:0] tile_ox = {14'd0, cur_tx, 6'b000010}; // 64*tx + 2
    wire signed [23:0] tile_oy = {14'd0, cur_ty, 6'b000010}; // 64*ty + 2

    // Strip delta offsets: strip[0]*32 in X, strip[1]*32 in Y (exact shifts!)
    wire signed [23:0] a0_x32 = {{3{act_a0[15]}}, act_a0, 5'd0};
    wire signed [23:0] b0_x32 = {{3{act_b0[15]}}, act_b0, 5'd0};
    wire signed [23:0] a1_x32 = {{3{act_a1[15]}}, act_a1, 5'd0};
    wire signed [23:0] b1_x32 = {{3{act_b1[15]}}, act_b1, 5'd0};
    wire signed [23:0] a2_x32 = {{3{act_a2[15]}}, act_a2, 5'd0};
    wire signed [23:0] b2_x32 = {{3{act_b2[15]}}, act_b2, 5'd0};

    // Counter saturation helpers
    wire [16:0] ez_next  = {1'b0, early_z_rejected} + {10'd0, ez_rej_pop};
    wire [16:0] sh_next  = {1'b0, pixels_shaded}    + {10'd0, shaded_pop};

    always @(posedge clk) begin
        if (!rst_n) begin
            fstate           <= F_IDLE;
            frame_done       <= 1'b0;
            s1_start_pulse   <= 1'b0;
            clear_bins_pulse <= 1'b0;
            cur_tile         <= 4'd0;
            cur_slot         <= 6'd0;
            tri_buf_raddr    <= 6'd0;
            act_tri          <= 670'd0;
            tile_clear_en    <= 1'b0;
            tile_clear_strip <= 2'd0;
            clr_cnt          <= 2'd0;
            strip_valid      <= 1'b0;
            strip_id         <= 2'd0;
            strip_cnt        <= 2'd0;
            flush_cnt        <= 6'd0;
            e0_orig          <= 24'sd0; e1_orig <= 24'sd0; e2_orig <= 24'sd0;
            tile_e0_base     <= 24'sd0; tile_e1_base <= 24'sd0; tile_e2_base <= 24'sd0;
            resolve_strip    <= 2'd0;
            res_req          <= 1'b0;
            res_lane_sel     <= 6'd0;
            res_fb_addr_0    <= 12'd0;
            res_cnt          <= 9'd0;
            pixels_shaded    <= 16'd0;
            early_z_rejected <= 16'd0;
        end else begin
            // Default single-cycle pulses
            frame_done       <= 1'b0;
            s1_start_pulse   <= 1'b0;
            clear_bins_pulse <= 1'b0;
            tile_clear_en    <= 1'b0;
            strip_valid      <= 1'b0;
            res_req          <= 1'b0;

            // Update performance counters whenever active
            if (fstate != F_IDLE) begin
                early_z_rejected <= ez_next[16] ? 16'hFFFF : ez_next[15:0];
                pixels_shaded    <= sh_next[16] ? 16'hFFFF : sh_next[15:0];
            end

            case (fstate)
                F_IDLE: begin
                    if (frame_start) begin
                        pixels_shaded    <= 16'd0;
                        early_z_rejected <= 16'd0;
                        clear_bins_pulse <= 1'b1;
                        s1_start_pulse   <= 1'b1;
                        fstate           <= F_VTX_BIN;
                    end
                end

                F_VTX_BIN: begin
                    if (s1_done) begin
                        cur_tile <= 4'd0;
                        clr_cnt  <= 2'd0;
                        fstate   <= F_TILE_CLR;
                    end
                end

                // Clear all 4 strips (0, 1, 2, 3) of current tile's Depth, Stencil, and Color buffers
                F_TILE_CLR: begin
                    tile_clear_en    <= 1'b1;
                    tile_clear_strip <= clr_cnt;
                    if (clr_cnt == 2'd3) begin
                        cur_slot <= 6'd0;
                        if (bin_rd_tile_cnt == 7'd0) begin
                            res_cnt <= 9'd0;
                            fstate  <= F_RESOLVE;
                        end else begin
                            fstate  <= F_TRI_FETCH0;
                        end
                    end else begin
                        clr_cnt <= clr_cnt + 2'd1;
                    end
                end

                // Cycle 0: tile queue BRAM reads cur_slot -> bin_rd_tri_id valid next cycle
                F_TRI_FETCH0: begin
                    fstate <= F_TRI_FETCH1;
                end

                // Cycle 1: address tri_buf_mem with bin_rd_tri_id
                F_TRI_FETCH1: begin
                    tri_buf_raddr <= bin_rd_tri_id;
                    fstate        <= F_TRI_FETCH2;
                end

                // Cycle 2: wait 1 cycle for synchronous tri_buf_rdata
                F_TRI_FETCH2: begin
                    fstate <= F_TRI_LATCH;
                end

                // Cycle 3: latch 670-bit triangle record
                F_TRI_LATCH: begin
                    act_tri <= tri_buf_rdata;
                    fstate  <= F_ORIG_CALC;
                end

                // Compute tile origin edge values (6 shared mults)
                F_ORIG_CALC: begin
                    tile_e0_base <= ({{8{act_a0[15]}}, act_a0} * tile_ox) + ({{8{act_b0[15]}}, act_b0} * tile_oy) + act_c0;
                    tile_e1_base <= ({{8{act_a1[15]}}, act_a1} * tile_ox) + ({{8{act_b1[15]}}, act_b1} * tile_oy) + act_c1;
                    tile_e2_base <= ({{8{act_a2[15]}}, act_a2} * tile_ox) + ({{8{act_b2[15]}}, act_b2} * tile_oy) + act_c2;
                    strip_cnt    <= 2'd0;
                    fstate       <= F_STRIP_RUN;
                end

                // Launch 4 strips (8x8 pixels each = 256 pixels) across 4 cycles
                F_STRIP_RUN: begin
                    strip_valid <= 1'b1;
                    strip_id    <= strip_cnt;
                    e0_orig     <= tile_e0_base + (strip_cnt[0] ? a0_x32 : 24'sd0) + (strip_cnt[1] ? b0_x32 : 24'sd0);
                    e1_orig     <= tile_e1_base + (strip_cnt[0] ? a1_x32 : 24'sd0) + (strip_cnt[1] ? b1_x32 : 24'sd0);
                    e2_orig     <= tile_e2_base + (strip_cnt[0] ? a2_x32 : 24'sd0) + (strip_cnt[1] ? b2_x32 : 24'sd0);
                    if (strip_cnt == 2'd3) begin
                        flush_cnt <= 6'd0;
                        fstate    <= F_TRI_FLUSH;
                    end else begin
                        strip_cnt <= strip_cnt + 2'd1;
                    end
                end

                // Wait 32 cycles so strip 3 commits Stage 27 & popcounts settle
                F_TRI_FLUSH: begin
                    if (flush_cnt == 6'd32) begin
                        if ({1'b0, cur_slot} + 7'd1 >= bin_rd_tile_cnt) begin
                            res_cnt <= 9'd0;
                            fstate  <= F_RESOLVE;
                        end else begin
                            cur_slot <= cur_slot + 6'd1;
                            fstate   <= F_TRI_FETCH0;
                        end
                    end else begin
                        flush_cnt <= flush_cnt + 6'd1;
                    end
                end

                // Resolve 256 pixels of tile (4 strips x 64 lanes) into 64x64 FB BRAM
                F_RESOLVE: begin
                    res_req       <= 1'b1;
                    resolve_strip <= res_cnt[7:6];
                    res_lane_sel  <= res_cnt[5:0];
                    // Framebuffer address = {py[5:0], px[5:0]}
                    // py = {cur_ty[1:0], strip[1], lane_y[2:0]}
                    // px = {cur_tx[1:0], strip[0], lane_x[2:0]}
                    res_fb_addr_0 <= {cur_ty, res_cnt[7], res_cnt[5:3],
                                      cur_tx, res_cnt[6], res_cnt[2:0]};
                    if (res_cnt == 9'd255) begin
                        flush_cnt <= 6'd0;
                        fstate    <= F_RES_DRAIN;
                    end else begin
                        res_cnt <= res_cnt + 9'd1;
                    end
                end

                // Drain 2-stage resolve pipeline before clearing next tile
                F_RES_DRAIN: begin
                    if (flush_cnt == 6'd2) begin
                        if (cur_tile == 4'd15) begin
                            fstate <= F_DONE;
                        end else begin
                            cur_tile <= cur_tile + 4'd1;
                            clr_cnt  <= 2'd0;
                            fstate   <= F_TILE_CLR;
                        end
                    end else begin
                        flush_cnt <= flush_cnt + 6'd1;
                    end
                end

                F_DONE: begin
                    frame_done <= 1'b1;
                    fstate     <= F_IDLE;
                end

                default: fstate <= F_IDLE;
            endcase
        end
    end
endmodule
