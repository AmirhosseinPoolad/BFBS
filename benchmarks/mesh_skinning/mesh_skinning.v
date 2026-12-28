// Hardware Linear Blend Skinning (LBS) skeletal mesh deformation accelerator.
//
// 4 active 3x4 affine bone matrices (Q3.8 signed 12-bit rotation/scale + 12-bit signed
// translation) are stored in a single top-level registered palette and broadcast to
// N_LANES parallel vertex-skinning lanes. Each lane holds V_DEPTH vertices in a private
// 68-bit input BRAM ({vx[11:0], vy[11:0], vz[11:0], w0[7:0], w1[7:0], w2[7:0], w3[7:0]})
// and writes deformed 36-bit positions ({ox[11:0], oy[11:0], oz[11:0]}) to a private
// output BRAM.
//
// Per-lane 3-stage pipeline:
//   Stage 0: Synchronous input vertex BRAM fetch.
//   Stage 1: 4 bones x 3 axes x 3 terms = 36 signed 12x12 products (Q3.8 -> 16-bit signed),
//            registered along with the 4 8-bit bone weights.
//   Stage 2: Per-bone affine transform sums + 12-bit saturation, 4-bone weighted linear
//            blend (12 signed 12x9 multipliers), dynamic weight-sum normalization via
//            leading-one shift + 7-step exact restoring reciprocal + rounding & 12-bit
//            saturation (with bone-0 rigid fallback when weight sum == 0), then write to
//            output BRAM.

module mesh_skinning #(
    parameter N_LANES = 32,
    parameter V_DEPTH = 2048
) (
    input  wire        clk,
    input  wire        rst,

    // Bone matrix palette write port:
    //   bone_sel[5:4] = bone_id (0..3)
    //   bone_sel[3:0] = entry index: 0..8 -> m00..m22 (row-major), 9..11 -> tx, ty, tz
    input  wire        bone_we,
    input  wire [5:0]  bone_sel,
    input  wire [11:0] bone_data,

    // Vertex BRAM load port (3 words per 68-bit vertex via top-level staging register):
    //   vtx_word == 2'd0 -> stage weights {w0[7:0], w1[7:0], w2[7:0], w3[7:0]}
    //   vtx_word == 2'd1 -> stage {vx[11:0], vy[11:0]} in vtx_data[23:0]
    //   vtx_word == 2'd2 -> commit {stage_xy, vtx_data[11:0] (vz), stage_w} to BRAM
    input  wire        vtx_we,
    input  wire [4:0]  vtx_lane,
    input  wire [10:0] vtx_addr,
    input  wire [1:0]  vtx_word,
    input  wire [31:0] vtx_data,

    // Execution control
    input  wire        start,
    input  wire [10:0] n_verts,
    output wire        busy,

    // Deformed vertex output BRAM read port (1-cycle synchronous read latency)
    input  wire [4:0]  rd_lane,
    input  wire [10:0] rd_addr,
    output wire [11:0] rd_x,
    output wire [11:0] rd_y,
    output wire [11:0] rd_z
);

    localparam ADDR_W = $clog2(V_DEPTH);

    // -------------------------------------------------------------------------
    // Shared bone matrix palette: 4 bones x 12 entries x 12 bits = 576 bits
    // Reset to 4 identity matrices (m00 = m11 = m22 = 256 in Q3.8, others = 0).
    // -------------------------------------------------------------------------
    localparam [143:0] IDENT_BONE = {
        12'sd0,   12'sd0,   12'sd0,    // tz, ty, tx
        12'sd256, 12'sd0,   12'sd0,    // m22, m21, m20
        12'sd0,   12'sd256, 12'sd0,    // m12, m11, m10
        12'sd0,   12'sd0,   12'sd256   // m02, m01, m00
    };

    reg [575:0] bone_flat;

    // Top-level vertex write staging registers
    reg [31:0] stage_w;
    reg [23:0] stage_xy;

    // Pipeline control and shared addresses
    reg        run;
    reg [10:0] rd_ptr;
    reg [10:0] count_lim;
    reg        s1_valid;
    reg [10:0] s1_addr;
    reg        s2_valid;
    reg [10:0] s2_addr;
    reg [4:0]  rd_lane_q;

    assign busy = run | s1_valid | s2_valid;

    wire        vtx_commit_we   = vtx_we && (vtx_word == 2'd2);
    wire [67:0] vtx_commit_word = {stage_xy, vtx_data[11:0], stage_w};

    always @(posedge clk) begin
        if (rst) begin
            bone_flat <= {IDENT_BONE, IDENT_BONE, IDENT_BONE, IDENT_BONE};
            stage_w   <= 32'd0;
            stage_xy  <= 24'd0;
            run       <= 1'b0;
            rd_ptr    <= 11'd0;
            count_lim <= 11'd0;
            s1_valid  <= 1'b0;
            s1_addr   <= 11'd0;
            s2_valid  <= 1'b0;
            s2_addr   <= 11'd0;
            rd_lane_q <= 5'd0;
        end else begin
            rd_lane_q <= rd_lane;

            // Bone palette writes (constant bit-slice selects)
            if (bone_we) begin
                case (bone_sel)
                    6'h00: bone_flat[  0 +: 12] <= bone_data;
                    6'h01: bone_flat[ 12 +: 12] <= bone_data;
                    6'h02: bone_flat[ 24 +: 12] <= bone_data;
                    6'h03: bone_flat[ 36 +: 12] <= bone_data;
                    6'h04: bone_flat[ 48 +: 12] <= bone_data;
                    6'h05: bone_flat[ 60 +: 12] <= bone_data;
                    6'h06: bone_flat[ 72 +: 12] <= bone_data;
                    6'h07: bone_flat[ 84 +: 12] <= bone_data;
                    6'h08: bone_flat[ 96 +: 12] <= bone_data;
                    6'h09: bone_flat[108 +: 12] <= bone_data;
                    6'h0A: bone_flat[120 +: 12] <= bone_data;
                    6'h0B: bone_flat[132 +: 12] <= bone_data;

                    6'h10: bone_flat[144 +: 12] <= bone_data;
                    6'h11: bone_flat[156 +: 12] <= bone_data;
                    6'h12: bone_flat[168 +: 12] <= bone_data;
                    6'h13: bone_flat[180 +: 12] <= bone_data;
                    6'h14: bone_flat[192 +: 12] <= bone_data;
                    6'h15: bone_flat[204 +: 12] <= bone_data;
                    6'h16: bone_flat[216 +: 12] <= bone_data;
                    6'h17: bone_flat[228 +: 12] <= bone_data;
                    6'h18: bone_flat[240 +: 12] <= bone_data;
                    6'h19: bone_flat[252 +: 12] <= bone_data;
                    6'h1A: bone_flat[264 +: 12] <= bone_data;
                    6'h1B: bone_flat[276 +: 12] <= bone_data;

                    6'h20: bone_flat[288 +: 12] <= bone_data;
                    6'h21: bone_flat[300 +: 12] <= bone_data;
                    6'h22: bone_flat[312 +: 12] <= bone_data;
                    6'h23: bone_flat[324 +: 12] <= bone_data;
                    6'h24: bone_flat[336 +: 12] <= bone_data;
                    6'h25: bone_flat[348 +: 12] <= bone_data;
                    6'h26: bone_flat[360 +: 12] <= bone_data;
                    6'h27: bone_flat[372 +: 12] <= bone_data;
                    6'h28: bone_flat[384 +: 12] <= bone_data;
                    6'h29: bone_flat[396 +: 12] <= bone_data;
                    6'h2A: bone_flat[408 +: 12] <= bone_data;
                    6'h2B: bone_flat[420 +: 12] <= bone_data;

                    6'h30: bone_flat[432 +: 12] <= bone_data;
                    6'h31: bone_flat[444 +: 12] <= bone_data;
                    6'h32: bone_flat[456 +: 12] <= bone_data;
                    6'h33: bone_flat[468 +: 12] <= bone_data;
                    6'h34: bone_flat[480 +: 12] <= bone_data;
                    6'h35: bone_flat[492 +: 12] <= bone_data;
                    6'h36: bone_flat[504 +: 12] <= bone_data;
                    6'h37: bone_flat[516 +: 12] <= bone_data;
                    6'h38: bone_flat[528 +: 12] <= bone_data;
                    6'h39: bone_flat[540 +: 12] <= bone_data;
                    6'h3A: bone_flat[552 +: 12] <= bone_data;
                    6'h3B: bone_flat[564 +: 12] <= bone_data;
                    default: ;
                endcase
            end

            // Vertex load staging
            if (vtx_we) begin
                if (vtx_word == 2'd0)
                    stage_w <= vtx_data;
                else if (vtx_word == 2'd1)
                    stage_xy <= vtx_data[23:0];
            end

            // Pipeline advance
            s2_valid <= s1_valid;
            s2_addr  <= s1_addr;
            s1_valid <= run;
            s1_addr  <= rd_ptr;

            if (start && !busy && (n_verts != 11'd0)) begin
                run       <= 1'b1;
                rd_ptr    <= 11'd0;
                count_lim <= n_verts - 11'd1;
            end else if (run) begin
                if (rd_ptr == count_lim)
                    run <= 1'b0;
                else
                    rd_ptr <= rd_ptr + 11'd1;
            end
        end
    end

    // -------------------------------------------------------------------------
    // Parallel vertex-skinning lanes
    // -------------------------------------------------------------------------
    wire [N_LANES*36-1:0] all_rd_data;

    genvar g;
    generate
        for (g = 0; g < N_LANES; g = g + 1) begin : gen_lane
            wire lane_vtx_we = vtx_commit_we && ({27'd0, vtx_lane} == g);

            mesh_skinning_lane #(
                .V_DEPTH (V_DEPTH),
                .ADDR_W  (ADDR_W)
            ) u_lane (
                .clk          (clk),
                .bone_flat    (bone_flat),
                .vtx_we       (lane_vtx_we),
                .vtx_wr_addr  (vtx_addr[ADDR_W-1:0]),
                .vtx_wr_data  (vtx_commit_word),
                .pipe_rd_addr (rd_ptr[ADDR_W-1:0]),
                .out_we       (s2_valid),
                .out_wr_addr  (s2_addr[ADDR_W-1:0]),
                .out_rd_addr  (rd_addr[ADDR_W-1:0]),
                .out_rd_data  (all_rd_data[g*36 +: 36])
            );
        end
    endgenerate

    // Output readback lane mux (aligned with 1-cycle sync BRAM latency via rd_lane_q)
    reg [35:0] rd_mux_data;
    integer li;
    always @(*) begin
        rd_mux_data = 36'd0;
        for (li = 0; li < N_LANES; li = li + 1) begin
            if ({27'd0, rd_lane_q} == li)
                rd_mux_data = all_rd_data[li*36 +: 36];
        end
    end

    assign rd_x = rd_mux_data[35:24];
    assign rd_y = rd_mux_data[23:12];
    assign rd_z = rd_mux_data[11:0];

endmodule


module mesh_skinning_lane #(
    parameter V_DEPTH = 2048,
    parameter ADDR_W  = 11
) (
    input  wire              clk,
    input  wire [575:0]      bone_flat,

    input  wire              vtx_we,
    input  wire [ADDR_W-1:0] vtx_wr_addr,
    input  wire [67:0]       vtx_wr_data,

    input  wire [ADDR_W-1:0] pipe_rd_addr,

    input  wire              out_we,
    input  wire [ADDR_W-1:0] out_wr_addr,

    input  wire [ADDR_W-1:0] out_rd_addr,
    output wire [35:0]       out_rd_data
);

    // -------------------------------------------------------------------------
    // Stage 0: Input vertex BRAM (1 write port, 1 sync read port, no reset)
    // -------------------------------------------------------------------------
    reg [67:0] in_mem [0:V_DEPTH-1];
    reg [67:0] vtx_q;

    always @(posedge clk) begin
        if (vtx_we)
            in_mem[vtx_wr_addr] <= vtx_wr_data;
        vtx_q <= in_mem[pipe_rd_addr];
    end

    wire signed [11:0] vx = vtx_q[67:56];
    wire signed [11:0] vy = vtx_q[55:44];
    wire signed [11:0] vz = vtx_q[43:32];
    wire [7:0]         w0 = vtx_q[31:24];
    wire [7:0]         w1 = vtx_q[23:16];
    wire [7:0]         w2 = vtx_q[15:8];
    wire [7:0]         w3 = vtx_q[7:0];

    // Delay bone weights to Stage 2 alongside the 36 registered products
    reg [7:0] w0_r, w1_r, w2_r, w3_r;
    always @(posedge clk) begin
        w0_r <= w0;
        w1_r <= w1;
        w2_r <= w2;
        w3_r <= w3;
    end

    // Saturation helper functions
    function signed [11:0] sat18_to_12;
        input signed [17:0] val;
        begin
            if (val > 18'sd2047)
                sat18_to_12 = 12'sd2047;
            else if (val < -18'sd2048)
                sat18_to_12 = -12'sd2048;
            else
                sat18_to_12 = val[11:0];
        end
    endfunction

    function signed [11:0] sat16_to_12;
        input signed [15:0] val;
        begin
            if (val > 16'sd2047)
                sat16_to_12 = 12'sd2047;
            else if (val < -16'sd2048)
                sat16_to_12 = -12'sd2048;
            else
                sat16_to_12 = val[11:0];
        end
    endfunction

    // -------------------------------------------------------------------------
    // Stage 1 -> Stage 2A: 4 bones x 3 axes affine transforms (36 12x12 mults)
    // -------------------------------------------------------------------------
    wire [4*3*12-1:0] P_flat;

    genvar b, r;
    generate
        for (b = 0; b < 4; b = b + 1) begin : gen_bone
            for (r = 0; r < 3; r = r + 1) begin : gen_row
                wire signed [11:0] m0 = bone_flat[(b*144 + r*36 +  0) +: 12];
                wire signed [11:0] m1 = bone_flat[(b*144 + r*36 + 12) +: 12];
                wire signed [11:0] m2 = bone_flat[(b*144 + r*36 + 24) +: 12];
                wire signed [11:0] tr = bone_flat[(b*144 + 108 + r*12) +: 12];

                wire signed [23:0] prod0 = m0 * vx;
                wire signed [23:0] prod1 = m1 * vy;
                wire signed [23:0] prod2 = m2 * vz;

                reg signed [15:0] p0_r, p1_r, p2_r;
                always @(posedge clk) begin
                    p0_r <= prod0[23:8];
                    p1_r <= prod1[23:8];
                    p2_r <= prod2[23:8];
                end

                // Stage 2A: sum 3 products + translation and saturate to 12-bit signed
                wire signed [16:0] s01     = $signed({p0_r[15], p0_r}) + $signed({p1_r[15], p1_r});
                wire signed [15:0] s2t     = p2_r + $signed({{4{tr[11]}}, tr});
                wire signed [17:0] raw_sum = $signed({s01[16], s01}) + $signed({{2{s2t[15]}}, s2t});
                wire signed [11:0] p_sat   = sat18_to_12(raw_sum);

                assign P_flat[(b*3 + r)*12 +: 12] = p_sat;
            end
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Stage 2B: Dynamic weight-sum normalization (leading-one + exact 7-step
    //           restoring reciprocal r_inv = floor(131072 / u) in [128..256])
    // -------------------------------------------------------------------------
    wire [8:0] w01_sum = {1'b0, w0_r} + {1'b0, w1_r};
    wire [8:0] w23_sum = {1'b0, w2_r} + {1'b0, w3_r};
    wire [9:0] w_sum   = {1'b0, w01_sum} + {1'b0, w23_sum};
    wire       w_zero  = (w_sum == 10'd0);

    reg [3:0] k_pos;
    always @(*) begin
        if      (w_sum[9]) k_pos = 4'd9;
        else if (w_sum[8]) k_pos = 4'd8;
        else if (w_sum[7]) k_pos = 4'd7;
        else if (w_sum[6]) k_pos = 4'd6;
        else if (w_sum[5]) k_pos = 4'd5;
        else if (w_sum[4]) k_pos = 4'd4;
        else if (w_sum[3]) k_pos = 4'd3;
        else if (w_sum[2]) k_pos = 4'd2;
        else if (w_sum[1]) k_pos = 4'd1;
        else               k_pos = 4'd0;
    end

    // Left-normalize w_sum to u in [512, 1023]
    reg [9:0] u_norm;
    always @(*) begin
        case (k_pos)
            4'd9:    u_norm = w_sum[9:0];
            4'd8:    u_norm = {w_sum[8:0], 1'b0};
            4'd7:    u_norm = {w_sum[7:0], 2'b0};
            4'd6:    u_norm = {w_sum[6:0], 3'b0};
            4'd5:    u_norm = {w_sum[5:0], 4'b0};
            4'd4:    u_norm = {w_sum[4:0], 5'b0};
            4'd3:    u_norm = {w_sum[3:0], 6'b0};
            4'd2:    u_norm = {w_sum[2:0], 7'b0};
            4'd1:    u_norm = {w_sum[1:0], 8'b0};
            4'd0:    u_norm = {w_sum[0],   9'b0};
            default: u_norm = 10'd512;
        endcase
    end

    // 7-step exact restoring division for q[6:0] = floor(128*(1024 - u_norm) / u_norm)
    wire [10:0] rem_init_full = 11'd1024 - {1'b0, u_norm};
    wire [9:0]  rem0          = rem_init_full[9:0];

    wire [10:0] sh6   = {rem0, 1'b0};
    wire [11:0] diff6 = {1'b0, sh6} - {2'b0, u_norm};
    wire        q6    = ~diff6[11];
    wire [9:0]  rem6  = diff6[11] ? sh6[9:0] : diff6[9:0];

    wire [10:0] sh5   = {rem6, 1'b0};
    wire [11:0] diff5 = {1'b0, sh5} - {2'b0, u_norm};
    wire        q5    = ~diff5[11];
    wire [9:0]  rem5  = diff5[11] ? sh5[9:0] : diff5[9:0];

    wire [10:0] sh4   = {rem5, 1'b0};
    wire [11:0] diff4 = {1'b0, sh4} - {2'b0, u_norm};
    wire        q4    = ~diff4[11];
    wire [9:0]  rem4  = diff4[11] ? sh4[9:0] : diff4[9:0];

    wire [10:0] sh3   = {rem4, 1'b0};
    wire [11:0] diff3 = {1'b0, sh3} - {2'b0, u_norm};
    wire        q3    = ~diff3[11];
    wire [9:0]  rem3  = diff3[11] ? sh3[9:0] : diff3[9:0];

    wire [10:0] sh2   = {rem3, 1'b0};
    wire [11:0] diff2 = {1'b0, sh2} - {2'b0, u_norm};
    wire        q2    = ~diff2[11];
    wire [9:0]  rem2  = diff2[11] ? sh2[9:0] : diff2[9:0];

    wire [10:0] sh1   = {rem2, 1'b0};
    wire [11:0] diff1 = {1'b0, sh1} - {2'b0, u_norm};
    wire        q1    = ~diff1[11];
    wire [9:0]  rem1  = diff1[11] ? sh1[9:0] : diff1[9:0];

    wire [10:0] sh0   = {rem1, 1'b0};
    wire [11:0] diff0 = {1'b0, sh0} - {2'b0, u_norm};
    wire        q0    = ~diff0[11];

    wire [8:0]  r_inv = (u_norm == 10'd512) ? 9'd256 : {2'b01, q6, q5, q4, q3, q2, q1, q0};

    // -------------------------------------------------------------------------
    // Stage 2C: Weighted linear blend + normalization + saturation per axis
    // -------------------------------------------------------------------------
    wire [35:0] out_wr_data;

    generate
        for (r = 0; r < 3; r = r + 1) begin : gen_axis
            wire signed [11:0] P0 = P_flat[(0*3 + r)*12 +: 12];
            wire signed [11:0] P1 = P_flat[(1*3 + r)*12 +: 12];
            wire signed [11:0] P2 = P_flat[(2*3 + r)*12 +: 12];
            wire signed [11:0] P3 = P_flat[(3*3 + r)*12 +: 12];

            wire signed [20:0] wp0 = P0 * $signed({1'b0, w0_r});
            wire signed [20:0] wp1 = P1 * $signed({1'b0, w1_r});
            wire signed [20:0] wp2 = P2 * $signed({1'b0, w2_r});
            wire signed [20:0] wp3 = P3 * $signed({1'b0, w3_r});

            wire signed [20:0] b01       = wp0 + wp1;
            wire signed [20:0] b23       = wp2 + wp3;
            wire signed [21:0] blend_sum = $signed({b01[20], b01}) + $signed({b23[20], b23});

            reg signed [13:0] bs_q0;
            always @(*) begin
                case (k_pos)
                    4'd0:    bs_q0 = blend_sum[13:0];
                    4'd1:    bs_q0 = blend_sum[14:1];
                    4'd2:    bs_q0 = blend_sum[15:2];
                    4'd3:    bs_q0 = blend_sum[16:3];
                    4'd4:    bs_q0 = blend_sum[17:4];
                    4'd5:    bs_q0 = blend_sum[18:5];
                    4'd6:    bs_q0 = blend_sum[19:6];
                    4'd7:    bs_q0 = blend_sum[20:7];
                    4'd8:    bs_q0 = blend_sum[21:8];
                    4'd9:    bs_q0 = {blend_sum[21], blend_sum[21:9]};
                    default: bs_q0 = blend_sum[13:0];
                endcase
            end

            wire signed [23:0] norm_prod = bs_q0 * $signed({1'b0, r_inv});
            wire signed [23:0] norm_rnd  = norm_prod + 24'sd128;
            wire signed [15:0] norm_val  = norm_rnd[23:8];
            wire signed [11:0] out_coord = w_zero ? P0 : sat16_to_12(norm_val);

            assign out_wr_data[(2 - r)*12 +: 12] = out_coord;
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Output vertex BRAM (1 write port, 1 sync read port, no reset)
    // -------------------------------------------------------------------------
    reg [35:0] out_mem [0:V_DEPTH-1];
    reg [35:0] out_rd_q;

    always @(posedge clk) begin
        if (out_we)
            out_mem[out_wr_addr] <= out_wr_data;
        out_rd_q <= out_mem[out_rd_addr];
    end

    assign out_rd_data = out_rd_q;

endmodule
