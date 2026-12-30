// =============================================================================
// lidar_pointpillars.v
//
// PointPillars (Lang et al., CVPR 2019) 3D LiDAR Pillar-Voxelization,
// Augmented 9-Feature PointNet + Max-Pool Scatter, Multi-Scale 2D FPN
// Detection Backbone (Stride-2 3x3 Conv + Stride-1 3x3 Conv + Concat),
// and 1x1 3D Anchor-Box Detection Head with Score-Thresholded FIFO.
//
// Arithmetic: Signed 16-bit Q6.10 fixed-point (DATA_W=16, FRAC_W=10),
//             full-precision DSP48-style 32-bit product accumulation.
// Pure Verilog-2005, portable synchronous BRAMs, shallow pipelined stages.
// =============================================================================

`timescale 1ns/1ps

// -----------------------------------------------------------------------------
// Simple Dual-Port Synchronous RAM (1R / 1W) for clean BRAM inference
// -----------------------------------------------------------------------------
module pp_sdp_ram #(
    parameter DATA_W = 16,
    parameter ADDR_W = 10
) (
    input  wire              clk,
    input  wire              we,
    input  wire [ADDR_W-1:0] waddr,
    input  wire [DATA_W-1:0] wdata,
    input  wire [ADDR_W-1:0] raddr,
    output reg  [DATA_W-1:0] rdata
);
    localparam DEPTH = (1 << ADDR_W);
    reg [DATA_W-1:0] mem [0:DEPTH-1];

    always @(posedge clk) begin
        if (we)
            mem[waddr] <= wdata;
        rdata <= mem[raddr];
    end
endmodule

// -----------------------------------------------------------------------------
// Stage 2 Compute Core: 8-Point x 9-Feature x 32-Out PointNet + Max-Pool
//   - 8 * 9 * 32 = 2,304 signed 16x16 multipliers
//   - 5-stage pipeline:
//       P1: 16x16 -> 32-bit signed products
//       P2: 9 -> 3 adder tree
//       P3: 3 -> 1 sum, >>> 10 + bias, ReLU, saturate [0, 32767], mask valid_pt
//       P4: 8 -> 2 element-wise max-pool
//       P5: 2 -> 1 element-wise max-pool -> 32-channel pillar descriptor
// -----------------------------------------------------------------------------
module pp_pointnet_mac #(
    parameter MAX_PTS = 8,
    parameter C_IN    = 9,
    parameter C_OUT   = 32,
    parameter DATA_W  = 16,
    parameter FRAC_W  = 10,
    parameter PIDX_W  = 10
) (
    input  wire                                clk,
    input  wire                                rst_n,
    // Weight / Bias load interface (layer 0)
    // wt_addr[9]==0: weights, cout=wt_addr[8:4] (0..31), k=wt_addr[3:0] (0..8)
    // wt_addr[9]==1: biases,  cout=wt_addr[4:0] (0..31)
    input  wire                                wt_we,
    input  wire [9:0]                          wt_addr,
    input  wire [DATA_W-1:0]                   wt_data,
    // Streaming augmented pillar features
    input  wire                                in_valid,
    input  wire [PIDX_W-1:0]                   in_pidx,
    input  wire [MAX_PTS-1:0]                  in_pt_valid,
    input  wire [MAX_PTS*C_IN*DATA_W-1:0]      in_feat,
    // Max-pooled 32-channel output
    output reg                                 out_valid,
    output reg  [PIDX_W-1:0]                   out_pidx,
    output wire [C_OUT*DATA_W-1:0]             out_feat
);
    // Pipeline metadata
    reg              v_p1, v_p2, v_p3, v_p4;
    reg [PIDX_W-1:0] pidx_p1, pidx_p2, pidx_p3, pidx_p4;
    reg [MAX_PTS-1:0] ptv_p1, ptv_p2;

    always @(posedge clk) begin
        if (!rst_n) begin
            v_p1      <= 1'b0;
            v_p2      <= 1'b0;
            v_p3      <= 1'b0;
            v_p4      <= 1'b0;
            out_valid <= 1'b0;
            pidx_p1   <= {PIDX_W{1'b0}};
            pidx_p2   <= {PIDX_W{1'b0}};
            pidx_p3   <= {PIDX_W{1'b0}};
            pidx_p4   <= {PIDX_W{1'b0}};
            out_pidx  <= {PIDX_W{1'b0}};
            ptv_p1    <= {MAX_PTS{1'b0}};
            ptv_p2    <= {MAX_PTS{1'b0}};
        end else begin
            v_p1      <= in_valid;
            v_p2      <= v_p1;
            v_p3      <= v_p2;
            v_p4      <= v_p3;
            out_valid <= v_p4;
            pidx_p1   <= in_pidx;
            pidx_p2   <= pidx_p1;
            pidx_p3   <= pidx_p2;
            pidx_p4   <= pidx_p3;
            out_pidx  <= pidx_p4;
            ptv_p1    <= in_pt_valid;
            ptv_p2    <= ptv_p1;
        end
    end

    // Pre-decoded write enables
    wire wt_is_bias = wt_we && wt_addr[9];
    wire wt_is_w    = wt_we && !wt_addr[9];
    wire [4:0] wt_cout_sel = wt_is_bias ? wt_addr[4:0] : wt_addr[8:4];
    wire [3:0] wt_k_sel    = wt_addr[3:0];

    genvar gc, gp, gk;
    generate
        for (gc = 0; gc < C_OUT; gc = gc + 1) begin : gen_c
            localparam [4:0] GC_U = gc;
            wire cout_hit = (wt_cout_sel == GC_U);

            // Bias register for output channel gc
            reg signed [DATA_W-1:0] bias_r;
            always @(posedge clk) begin
                if (!rst_n)
                    bias_r <= {DATA_W{1'b0}};
                else if (wt_is_bias && cout_hit)
                    bias_r <= wt_data;
            end

            // 9 weight registers shared across all MAX_PTS points
            wire signed [DATA_W-1:0] w_bus [0:C_IN-1];
            for (gk = 0; gk < C_IN; gk = gk + 1) begin : gen_w
                localparam [3:0] GK_U = gk;
                reg signed [DATA_W-1:0] w_r;
                always @(posedge clk) begin
                    if (!rst_n)
                        w_r <= {DATA_W{1'b0}};
                    else if (wt_is_w && cout_hit && (wt_k_sel == GK_U))
                        w_r <= wt_data;
                end
                assign w_bus[gk] = w_r;
            end

            // Per-point MAC + ReLU + Saturate
            wire [DATA_W-1:0] act_p3 [0:MAX_PTS-1];
            for (gp = 0; gp < MAX_PTS; gp = gp + 1) begin : gen_p
                reg signed [31:0] prod_p1 [0:C_IN-1];
                for (gk = 0; gk < C_IN; gk = gk + 1) begin : gen_mul
                    wire signed [DATA_W-1:0] f_in_s =
                        in_feat[((gp * C_IN + gk) * DATA_W) +: DATA_W];
                    wire signed [31:0] mul_res = f_in_s * w_bus[gk];
                    always @(posedge clk) begin
                        prod_p1[gk] <= mul_res;
                    end
                end

                // P2: 9 -> 3 adder tree (34-bit signed Q14.20)
                reg signed [33:0] s1_0, s1_1, s1_2;
                always @(posedge clk) begin
                    s1_0 <= {{2{prod_p1[0][31]}}, prod_p1[0]} +
                            {{2{prod_p1[1][31]}}, prod_p1[1]} +
                            {{2{prod_p1[2][31]}}, prod_p1[2]};
                    s1_1 <= {{2{prod_p1[3][31]}}, prod_p1[3]} +
                            {{2{prod_p1[4][31]}}, prod_p1[4]} +
                            {{2{prod_p1[5][31]}}, prod_p1[5]};
                    s1_2 <= {{2{prod_p1[6][31]}}, prod_p1[6]} +
                            {{2{prod_p1[7][31]}}, prod_p1[7]} +
                            {{2{prod_p1[8][31]}}, prod_p1[8]};
                end

                // P3: 3 -> 1 sum, arithmetic >>> FRAC_W, + bias, ReLU + sat
                wire signed [35:0] sum_q20 =
                    {{2{s1_0[33]}}, s1_0} +
                    {{2{s1_1[33]}}, s1_1} +
                    {{2{s1_2[33]}}, s1_2};
                wire signed [26:0] sum_q10 =
                    {sum_q20[35], sum_q20[35:FRAC_W]} +
                    {{11{bias_r[15]}}, bias_r};
                wire is_neg = sum_q10[26];
                wire is_ovf = !sum_q10[26] && (|sum_q10[25:15]);
                wire [15:0] relu_sat = is_neg ? 16'd0 :
                                       (is_ovf ? 16'd32767 : sum_q10[15:0]);

                reg [15:0] act_r;
                always @(posedge clk) begin
                    act_r <= ptv_p2[gp] ? relu_sat : 16'd0;
                end
                assign act_p3[gp] = act_r;
            end

            // P4: 8 -> 2 max-pool (unsigned compare since ReLU outputs >= 0)
            wire [15:0] m01 = (act_p3[0] >= act_p3[1]) ? act_p3[0] : act_p3[1];
            wire [15:0] m23 = (act_p3[2] >= act_p3[3]) ? act_p3[2] : act_p3[3];
            wire [15:0] m45 = (act_p3[4] >= act_p3[5]) ? act_p3[4] : act_p3[5];
            wire [15:0] m67 = (act_p3[6] >= act_p3[7]) ? act_p3[6] : act_p3[7];
            reg [15:0] m03_p4, m47_p4;
            always @(posedge clk) begin
                m03_p4 <= (m01 >= m23) ? m01 : m23;
                m47_p4 <= (m45 >= m67) ? m45 : m67;
            end

            // P5: 2 -> 1 final max-pool
            reg [15:0] mp_out_r;
            always @(posedge clk) begin
                mp_out_r <= (m03_p4 >= m47_p4) ? m03_p4 : m47_p4;
            end
            assign out_feat[gc*DATA_W +: DATA_W] = mp_out_r;
        end
    endgenerate
endmodule

// -----------------------------------------------------------------------------
// Stage 3 Compute Core: 3-Beat 3x3 2D Convolution + Bias + ReLU Engine
//   - 3 (ky) * 32 (cin) * 32 (cout) = 3,072 signed 16x16 multipliers
//   - Processes 1 column tap (kx = 0, 1, 2) per cycle over 3 beats/output pixel
//   - 6-stage pipeline:
//       P1: 3:1 kx weight mux + 16x16 -> 32-bit signed products
//       P2: 3 -> 1 sum across ky (34-bit)
//       P3: 32 -> 8 sum across cin (36-bit)
//       P4: 8 -> 2 sum across cin (38-bit)
//       P5: 2 -> 1 beat sum + 3-beat kx accumulator (41-bit)
//       P6: (acc >>> 10) + bias -> ReLU + saturate [0, 32767]
// -----------------------------------------------------------------------------
module pp_conv3x3_engine #(
    parameter C_IN   = 32,
    parameter C_OUT  = 32,
    parameter DATA_W = 16,
    parameter FRAC_W = 10,
    parameter COORD_W = 4
) (
    input  wire                          clk,
    input  wire                          rst_n,
    // Weight / Bias load interface
    // wt_addr[14]==0: {cout[4:0], cin[4:0], ky[1:0], kx[1:0]}
    // wt_addr[14]==1: bias[wt_addr[4:0]]
    input  wire                          wt_we,
    input  wire [14:0]                   wt_addr,
    input  wire [DATA_W-1:0]             wt_data,
    // Streaming 3-row x C_IN column beat
    input  wire                          in_valid,
    input  wire [1:0]                    in_kx,
    input  wire [COORD_W-1:0]            in_oy,
    input  wire [COORD_W-1:0]            in_ox,
    input  wire [C_IN*DATA_W-1:0]        in_row0,
    input  wire [C_IN*DATA_W-1:0]        in_row1,
    input  wire [C_IN*DATA_W-1:0]        in_row2,
    // Output pixel (fires once per 3 beats when kx==2 completes)
    output reg                           out_valid,
    output reg  [COORD_W-1:0]            out_oy,
    output reg  [COORD_W-1:0]            out_ox,
    output wire [C_OUT*DATA_W-1:0]       out_feat
);
    // Pipeline control & coordinate delay chain
    reg               v_p1, v_p2, v_p3, v_p4, v_p5;
    reg [1:0]         kx_p1, kx_p2, kx_p3, kx_p4;
    reg [COORD_W-1:0] oy_p1, oy_p2, oy_p3, oy_p4, oy_p5;
    reg [COORD_W-1:0] ox_p1, ox_p2, ox_p3, ox_p4, ox_p5;

    always @(posedge clk) begin
        if (!rst_n) begin
            v_p1      <= 1'b0;
            v_p2      <= 1'b0;
            v_p3      <= 1'b0;
            v_p4      <= 1'b0;
            v_p5      <= 1'b0;
            out_valid <= 1'b0;
            kx_p1     <= 2'd0;
            kx_p2     <= 2'd0;
            kx_p3     <= 2'd0;
            kx_p4     <= 2'd0;
            oy_p1     <= {COORD_W{1'b0}};
            oy_p2     <= {COORD_W{1'b0}};
            oy_p3     <= {COORD_W{1'b0}};
            oy_p4     <= {COORD_W{1'b0}};
            oy_p5     <= {COORD_W{1'b0}};
            out_oy    <= {COORD_W{1'b0}};
            ox_p1     <= {COORD_W{1'b0}};
            ox_p2     <= {COORD_W{1'b0}};
            ox_p3     <= {COORD_W{1'b0}};
            ox_p4     <= {COORD_W{1'b0}};
            ox_p5     <= {COORD_W{1'b0}};
            out_ox    <= {COORD_W{1'b0}};
        end else begin
            v_p1      <= in_valid;
            v_p2      <= v_p1;
            v_p3      <= v_p2;
            v_p4      <= v_p3;
            v_p5      <= v_p4 && (kx_p4 == 2'd2);
            out_valid <= v_p5;
            kx_p1     <= in_kx;
            kx_p2     <= kx_p1;
            kx_p3     <= kx_p2;
            kx_p4     <= kx_p3;
            oy_p1     <= in_oy;
            oy_p2     <= oy_p1;
            oy_p3     <= oy_p2;
            oy_p4     <= oy_p3;
            oy_p5     <= oy_p4;
            out_oy    <= oy_p5;
            ox_p1     <= in_ox;
            ox_p2     <= ox_p1;
            ox_p3     <= ox_p2;
            ox_p4     <= ox_p3;
            ox_p5     <= ox_p4;
            out_ox    <= ox_p5;
        end
    end

    // Hierarchical pre-decode for weight write-enables (keeps LUT count & depth minimal)
    wire wt_is_bias = wt_we && wt_addr[14];
    wire wt_is_w    = wt_we && !wt_addr[14];

    wire [C_OUT-1:0] cout_hit_vec;
    wire [C_IN-1:0]  cin_hit_vec;
    wire [2:0]       ky_hit_vec;
    wire [2:0]       kx_hit_vec;

    genvar gi;
    generate
        for (gi = 0; gi < C_OUT; gi = gi + 1) begin : gen_dec_cout
            localparam [4:0] GI_COUT = gi;
            assign cout_hit_vec[gi] = wt_is_w && (wt_addr[13:9] == GI_COUT);
        end
        for (gi = 0; gi < C_IN; gi = gi + 1) begin : gen_dec_cin
            localparam [4:0] GI_CIN = gi;
            assign cin_hit_vec[gi] = (wt_addr[8:4] == GI_CIN);
        end
        for (gi = 0; gi < 3; gi = gi + 1) begin : gen_dec_k
            localparam [1:0] GI_K = gi;
            assign ky_hit_vec[gi] = (wt_addr[3:2] == GI_K);
            assign kx_hit_vec[gi] = (wt_addr[1:0] == GI_K);
        end
    endgenerate

    // Unpack input rows for clean signed indexing
    wire signed [DATA_W-1:0] r0_arr [0:C_IN-1];
    wire signed [DATA_W-1:0] r1_arr [0:C_IN-1];
    wire signed [DATA_W-1:0] r2_arr [0:C_IN-1];
    generate
        for (gi = 0; gi < C_IN; gi = gi + 1) begin : gen_unpack_in
            assign r0_arr[gi] = in_row0[gi*DATA_W +: DATA_W];
            assign r1_arr[gi] = in_row1[gi*DATA_W +: DATA_W];
            assign r2_arr[gi] = in_row2[gi*DATA_W +: DATA_W];
        end
    endgenerate

    genvar gc, gn, gg;
    generate
        for (gc = 0; gc < C_OUT; gc = gc + 1) begin : gen_cout
            localparam [4:0] GC_U = gc;
            // Bias register
            reg signed [DATA_W-1:0] bias_r;
            always @(posedge clk) begin
                if (!rst_n)
                    bias_r <= {DATA_W{1'b0}};
                else if (wt_is_bias && (wt_addr[4:0] == GC_U))
                    bias_r <= wt_data;
            end

            // P2 sums per input channel (34-bit signed)
            wire signed [33:0] s1_arr [0:C_IN-1];

            for (gn = 0; gn < C_IN; gn = gn + 1) begin : gen_cin
                wire w_pair_en = cout_hit_vec[gc] & cin_hit_vec[gn];

                // 3x3 weights for (gc, gn): 3 rows (ky=0..2) x 3 cols (kx=0..2)
                reg signed [DATA_W-1:0] w00, w01, w02;
                reg signed [DATA_W-1:0] w10, w11, w12;
                reg signed [DATA_W-1:0] w20, w21, w22;

                always @(posedge clk) begin
                    if (w_pair_en & ky_hit_vec[0] & kx_hit_vec[0]) w00 <= wt_data;
                    if (w_pair_en & ky_hit_vec[0] & kx_hit_vec[1]) w01 <= wt_data;
                    if (w_pair_en & ky_hit_vec[0] & kx_hit_vec[2]) w02 <= wt_data;
                    if (w_pair_en & ky_hit_vec[1] & kx_hit_vec[0]) w10 <= wt_data;
                    if (w_pair_en & ky_hit_vec[1] & kx_hit_vec[1]) w11 <= wt_data;
                    if (w_pair_en & ky_hit_vec[1] & kx_hit_vec[2]) w12 <= wt_data;
                    if (w_pair_en & ky_hit_vec[2] & kx_hit_vec[0]) w20 <= wt_data;
                    if (w_pair_en & ky_hit_vec[2] & kx_hit_vec[1]) w21 <= wt_data;
                    if (w_pair_en & ky_hit_vec[2] & kx_hit_vec[2]) w22 <= wt_data;
                end

                // 3:1 kx weight muxes (1 LUT level)
                wire signed [DATA_W-1:0] wm0 =
                    (in_kx == 2'd0) ? w00 : ((in_kx == 2'd1) ? w01 : w02);
                wire signed [DATA_W-1:0] wm1 =
                    (in_kx == 2'd0) ? w10 : ((in_kx == 2'd1) ? w11 : w12);
                wire signed [DATA_W-1:0] wm2 =
                    (in_kx == 2'd0) ? w20 : ((in_kx == 2'd1) ? w21 : w22);

                // P1: 3 signed 16x16 multipliers
                wire signed [31:0] p0_w = r0_arr[gn] * wm0;
                wire signed [31:0] p1_w = r1_arr[gn] * wm1;
                wire signed [31:0] p2_w = r2_arr[gn] * wm2;

                reg signed [31:0] p0_r, p1_r, p2_r;
                always @(posedge clk) begin
                    p0_r <= p0_w;
                    p1_r <= p1_w;
                    p2_r <= p2_w;
                end

                // P2: Sum across ky=0..2 (34-bit)
                reg signed [33:0] s1_r;
                always @(posedge clk) begin
                    s1_r <= {{2{p0_r[31]}}, p0_r} +
                            {{2{p1_r[31]}}, p1_r} +
                            {{2{p2_r[31]}}, p2_r};
                end
                assign s1_arr[gn] = s1_r;
            end

            // P3: C_IN -> C_IN/4 adder tree (groups of 4 cin, 36-bit)
            localparam G1      = C_IN / 4;
            localparam G1_HALF = G1 / 2;
            wire signed [35:0] s2_arr [0:G1-1];
            for (gg = 0; gg < G1; gg = gg + 1) begin : gen_s2
                reg signed [35:0] s2_r;
                always @(posedge clk) begin
                    s2_r <= ({{2{s1_arr[4*gg+0][33]}}, s1_arr[4*gg+0]} +
                             {{2{s1_arr[4*gg+1][33]}}, s1_arr[4*gg+1]}) +
                            ({{2{s1_arr[4*gg+2][33]}}, s1_arr[4*gg+2]} +
                             {{2{s1_arr[4*gg+3][33]}}, s1_arr[4*gg+3]});
                end
                assign s2_arr[gg] = s2_r;
            end

            // P4: G1 -> 2 adder tree (38-bit)
            reg signed [37:0] s3_0, s3_1;
            reg signed [37:0] tmp3_0, tmp3_1;
            integer k3;
            always @(posedge clk) begin
                tmp3_0 = 38'sd0;
                tmp3_1 = 38'sd0;
                for (k3 = 0; k3 < G1_HALF; k3 = k3 + 1) begin
                    tmp3_0 = tmp3_0 + {{2{s2_arr[k3][35]}}, s2_arr[k3]};
                    tmp3_1 = tmp3_1 + {{2{s2_arr[G1_HALF + k3][35]}}, s2_arr[G1_HALF + k3]};
                end
                s3_0 <= tmp3_0;
                s3_1 <= tmp3_1;
            end

            // P5: Beat sum + 3-beat kx accumulator (41-bit signed Q21.20)
            wire signed [38:0] beat_sum =
                {s3_0[37], s3_0} + {s3_1[37], s3_1};
            reg signed [40:0] acc_r;
            always @(posedge clk) begin
                if (v_p4) begin
                    if (kx_p4 == 2'd0)
                        acc_r <= {{2{beat_sum[38]}}, beat_sum};
                    else
                        acc_r <= acc_r + {{2{beat_sum[38]}}, beat_sum};
                end
            end

            // P6: (acc >>> FRAC_W) + bias -> ReLU + saturate [0, 32767]
            wire signed [31:0] acc_q10 =
                {acc_r[40], acc_r[40:FRAC_W]} + {{16{bias_r[15]}}, bias_r};
            wire is_neg = acc_q10[31];
            wire is_ovf = !acc_q10[31] && (|acc_q10[30:15]);
            wire [15:0] relu_sat = is_neg ? 16'd0 :
                                   (is_ovf ? 16'd32767 : acc_q10[15:0]);

            reg [15:0] out_r;
            always @(posedge clk) begin
                if (v_p5)
                    out_r <= relu_sat;
            end
            assign out_feat[gc*DATA_W +: DATA_W] = out_r;
        end
    endgenerate
endmodule

// -----------------------------------------------------------------------------
// Stage 4 Compute Core: 64-in -> 8-out 1x1 3D Anchor-Box Detection Head
//   - 64 * 8 = 512 signed 16x16 multipliers
//   - Outputs: [0]=score, [1]=dx, [2]=dy, [3]=dz, [4]=dw, [5]=dl, [6]=dh, [7]=dyaw
//   - 4-stage pipeline:
//       P1: 16x16 -> 32-bit signed products
//       P2: 64 -> 16 adder tree (34-bit)
//       P3: 16 -> 4 adder tree (36-bit)
//       P4: 4 -> 1 sum, >>> 10 + bias -> signed saturate [-32768, +32767]
// -----------------------------------------------------------------------------
module pp_det_head #(
    parameter C_IN   = 64,
    parameter C_OUT  = 8,
    parameter DATA_W = 16,
    parameter FRAC_W = 10,
    parameter CELL_W = 8
) (
    input  wire                          clk,
    input  wire                          rst_n,
    // Weight / Bias load interface (layer 3)
    // wt_addr[14]==0: {dout[2:0], cin[5:0]} in wt_addr[8:0]
    // wt_addr[14]==1: bias[wt_addr[2:0]]
    input  wire                          wt_we,
    input  wire [14:0]                   wt_addr,
    input  wire [DATA_W-1:0]             wt_data,
    // Streaming concatenated [F1 || F2] 64-channel BEV cell
    input  wire                          in_valid,
    input  wire [CELL_W-1:0]             in_cell,
    input  wire [C_IN*DATA_W-1:0]        in_feat,
    // 8 signed 16-bit detection outputs
    output reg                           out_valid,
    output reg  [CELL_W-1:0]             out_cell,
    output wire [C_OUT*DATA_W-1:0]       out_det
);
    reg              v_p1, v_p2, v_p3;
    reg [CELL_W-1:0] cell_p1, cell_p2, cell_p3;

    always @(posedge clk) begin
        if (!rst_n) begin
            v_p1      <= 1'b0;
            v_p2      <= 1'b0;
            v_p3      <= 1'b0;
            out_valid <= 1'b0;
            cell_p1   <= {CELL_W{1'b0}};
            cell_p2   <= {CELL_W{1'b0}};
            cell_p3   <= {CELL_W{1'b0}};
            out_cell  <= {CELL_W{1'b0}};
        end else begin
            v_p1      <= in_valid;
            v_p2      <= v_p1;
            v_p3      <= v_p2;
            out_valid <= v_p3;
            cell_p1   <= in_cell;
            cell_p2   <= cell_p1;
            cell_p3   <= cell_p2;
            out_cell  <= cell_p3;
        end
    end

    wire wt_is_bias = wt_we && wt_addr[14];
    wire wt_is_w    = wt_we && !wt_addr[14];

    wire signed [DATA_W-1:0] f_arr [0:C_IN-1];
    genvar gi, gc, gn, gg;
    generate
        for (gi = 0; gi < C_IN; gi = gi + 1) begin : gen_unpack
            assign f_arr[gi] = in_feat[gi*DATA_W +: DATA_W];
        end

        for (gc = 0; gc < C_OUT; gc = gc + 1) begin : gen_dout
            localparam [2:0] GC_U = gc;
            wire dout_hit = (wt_addr[8:6] == GC_U);

            reg signed [DATA_W-1:0] bias_r;
            always @(posedge clk) begin
                if (!rst_n)
                    bias_r <= {DATA_W{1'b0}};
                else if (wt_is_bias && (wt_addr[2:0] == GC_U))
                    bias_r <= wt_data;
            end

            wire signed [31:0] prod_arr [0:C_IN-1];
            for (gn = 0; gn < C_IN; gn = gn + 1) begin : gen_cin
                localparam [5:0] GN_U = gn;
                reg signed [DATA_W-1:0] w_r;
                always @(posedge clk) begin
                    if (wt_is_w && dout_hit && (wt_addr[5:0] == GN_U))
                        w_r <= wt_data;
                end
                wire signed [31:0] mul_w = f_arr[gn] * w_r;
                reg signed [31:0] mul_r;
                always @(posedge clk) begin
                    mul_r <= mul_w;
                end
                assign prod_arr[gn] = mul_r;
            end

            // P2: C_IN -> C_IN/4 (groups of 4)
            localparam DH_G1     = C_IN / 4;
            localparam DH_STRIDE = DH_G1 / 4;
            wire signed [33:0] s1_arr [0:DH_G1-1];
            for (gg = 0; gg < DH_G1; gg = gg + 1) begin : gen_s1
                reg signed [33:0] s1_r;
                always @(posedge clk) begin
                    s1_r <= ({{2{prod_arr[4*gg+0][31]}}, prod_arr[4*gg+0]} +
                             {{2{prod_arr[4*gg+1][31]}}, prod_arr[4*gg+1]}) +
                            ({{2{prod_arr[4*gg+2][31]}}, prod_arr[4*gg+2]} +
                             {{2{prod_arr[4*gg+3][31]}}, prod_arr[4*gg+3]});
                end
                assign s1_arr[gg] = s1_r;
            end

            // P3: DH_G1 -> 4
            wire signed [35:0] s2_arr [0:3];
            for (gg = 0; gg < 4; gg = gg + 1) begin : gen_s2
                reg signed [35:0] s2_r;
                reg signed [35:0] tmp2;
                integer k2;
                always @(posedge clk) begin
                    tmp2 = 36'sd0;
                    for (k2 = 0; k2 < DH_STRIDE; k2 = k2 + 1)
                        tmp2 = tmp2 + {{2{s1_arr[gg*DH_STRIDE + k2][33]}}, s1_arr[gg*DH_STRIDE + k2]};
                    s2_r <= tmp2;
                end
                assign s2_arr[gg] = s2_r;
            end

            // P4: 4 -> 1, >>> FRAC_W + bias, signed saturate [-32768, +32767]
            wire signed [37:0] sum_q20 =
                ({{2{s2_arr[0][35]}}, s2_arr[0]} +
                 {{2{s2_arr[1][35]}}, s2_arr[1]}) +
                ({{2{s2_arr[2][35]}}, s2_arr[2]} +
                 {{2{s2_arr[3][35]}}, s2_arr[3]});
            wire signed [28:0] sum_q10 =
                {sum_q20[37], sum_q20[37:FRAC_W]} +
                {{13{bias_r[15]}}, bias_r};
            wire ovf_pos = !sum_q10[28] && (|sum_q10[27:15]);
            wire ovf_neg =  sum_q10[28] && !(&sum_q10[27:15]);
            wire signed [15:0] sat_val =
                ovf_pos ? 16'sd32767 : (ovf_neg ? -16'sd32768 : sum_q10[15:0]);

            reg signed [15:0] out_r;
            always @(posedge clk) begin
                if (v_p3)
                    out_r <= sat_val;
            end
            assign out_det[gc*DATA_W +: DATA_W] = out_r;
        end
    endgenerate
endmodule

// -----------------------------------------------------------------------------
// Top-Level: lidar_pointpillars (142 pins total)
// -----------------------------------------------------------------------------
module lidar_pointpillars #(
    parameter DATA_W  = 16,
    parameter FRAC_W  = 10,
    parameter GRID_W  = 32,
    parameter GRID_H  = 32,
    parameter MAX_PTS = 8,
    parameter C_FEAT  = 32,
    parameter signed [15:0] X_MIN = -16'sd16384, // -16.0m in Q6.10
    parameter signed [15:0] X_MAX =  16'sd16384, // +16.0m in Q6.10
    parameter signed [15:0] Y_MIN = -16'sd16384, // -16.0m in Q6.10
    parameter signed [15:0] Y_MAX =  16'sd16384, // +16.0m in Q6.10
    parameter signed [15:0] Z_MIN = -16'sd3072,  //  -3.0m in Q6.10
    parameter signed [15:0] Z_MAX =  16'sd1024   //  +1.0m in Q6.10
) (
    input  wire        clk,
    input  wire        rst_n,
    // Host weight / bias / config / detection readout address-data bus
    //   wt_we=1, wt_layer=0: PointNet weights & biases
    //   wt_we=1, wt_layer=1: Block 1 (stride-2 3x3 conv) weights & biases
    //   wt_we=1, wt_layer=2: Block 2 (stride-1 3x3 conv) weights & biases
    //   wt_we=1, wt_layer=3: Detection Head (64->8 1x1 conv) weights & biases
    //   wt_we=1, wt_layer=4: Config register (wt_data -> cfg_score_thresh)
    //   Detection FIFO readout: wt_addr[11:4]=det_rd_idx, wt_addr[3:0]=det_rd_word
    input  wire        wt_we,
    input  wire [2:0]  wt_layer,
    input  wire [14:0] wt_addr,
    input  wire [15:0] wt_data,
    // Streaming 3D LiDAR point cloud port: {pint, pz, py, px}
    input  wire        start,
    output wire        pt_ready,
    input  wire        pt_valid,
    input  wire        pt_last,
    input  wire [63:0] pt_data,
    // Status & detection FIFO readout
    output reg         done,
    output reg  [10:0] active_pillars,
    output reg  [8:0]  det_count,
    output reg  [15:0] det_rd_data
);
    localparam C_IN_PN = 9;
    localparam DET_OUT = 8;
    localparam [3:0] MAX_PTS_U = MAX_PTS;

    // =========================================================================
    // Top-Level FSM State Encoding
    // =========================================================================
    localparam [3:0]
        S_IDLE         = 4'd0,
        S_CLEAR        = 4'd1,
        S_INGEST       = 4'd2,
        S_INGEST_FLUSH = 4'd3,
        S_PN_RUN       = 4'd4,
        S_PN_DRAIN     = 4'd5,
        S_B1_FILL_EVEN = 4'd6,
        S_B1_CONV      = 4'd7,
        S_B1_DRAIN     = 4'd8,
        S_B1_COPY_ODD  = 4'd9,
        S_B2_INIT      = 4'd10,
        S_B2_CONV      = 4'd11,
        S_B2_DRAIN     = 4'd12,
        S_B2_SHIFT     = 4'd13,
        S_DET_RUN      = 4'd14,
        S_DET_DRAIN    = 4'd15;

    reg [3:0] state;
    assign pt_ready = (state == S_INGEST);

    // =========================================================================
    // Registered Host Weight / Config Bus (keeps input-to-FF depth <= 3 LUTs)
    // =========================================================================
    reg        wt_we_r;
    reg [2:0]  wt_layer_r;
    reg [14:0] wt_addr_r;
    reg [15:0] wt_data_r;
    reg signed [15:0] cfg_score_thresh;

    always @(posedge clk) begin
        if (!rst_n) begin
            wt_we_r          <= 1'b0;
            wt_layer_r       <= 3'd0;
            wt_addr_r        <= 15'd0;
            wt_data_r        <= 16'd0;
            cfg_score_thresh <= 16'sd0;
        end else begin
            wt_we_r    <= wt_we;
            wt_layer_r <= wt_layer;
            wt_addr_r  <= wt_addr;
            wt_data_r  <= wt_data;
            if (wt_we_r && (wt_layer_r == 3'd4))
                cfg_score_thresh <= wt_data_r;
        end
    end

    // =========================================================================
    // Counters & Loop Indices
    // =========================================================================
    reg [9:0] clr_idx;
    reg [1:0] flush_cnt;
    reg [9:0] pn_idx;
    reg [3:0] drain_cnt;

    reg [3:0] b1_oy;
    reg [3:0] b1_ox;
    reg [1:0] b1_kx;
    reg [5:0] b1_ix;
    reg       b1_fill_we_d1;
    reg       b1_copy_we_d1;
    reg [4:0] b1_ix_d1;

    reg [3:0] b2_oy;
    reg [3:0] b2_ox;
    reg [1:0] b2_kx;
    reg [4:0] b2_ix;
    reg       b2_init_we_d1;
    reg       b2_shift_we_d1;
    reg [3:0] b2_ix_d1;

    reg [7:0] det_cell;

    // =========================================================================
    // Stage 1: Streaming 3D LiDAR Pillar Voxelizer & Centroid Accumulator
    // =========================================================================
    wire signed [15:0] in_px   = pt_data[15:0];
    wire signed [15:0] in_py   = pt_data[31:16];
    wire signed [15:0] in_pz   = pt_data[47:32];
    wire signed [15:0] in_pint = pt_data[63:48];

    wire in_roi_w = (in_px >= X_MIN) && (in_px < X_MAX) &&
                    (in_py >= Y_MIN) && (in_py < Y_MAX) &&
                    (in_pz >= Z_MIN) && (in_pz < Z_MAX);

    wire signed [16:0] px_off_w = {in_px[15], in_px} - {X_MIN[15], X_MIN};
    wire signed [16:0] py_off_w = {in_py[15], in_py} - {Y_MIN[15], Y_MIN};
    wire [4:0]         in_gx_w  = px_off_w[14:10];
    wire [4:0]         in_gy_w  = py_off_w[14:10];
    wire [9:0]         in_pidx_w = {in_gy_w, in_gx_w};

    // Stage 1A -> 1B pipeline registers
    reg               s1_valid;
    reg               s1_in_roi;
    reg [9:0]         s1_pidx;
    reg signed [15:0] s1_px, s1_py, s1_pz, s1_pint;

    // 1-deep write-forwarding registers for hazard-free 1 pt/cycle RMW
    reg               fwd1_valid;
    reg [9:0]         fwd1_pidx;
    reg [3:0]         fwd1_cnt;
    reg signed [19:0] fwd1_sum_x, fwd1_sum_y, fwd1_sum_z;

    // Stage 1 BRAM signals
    wire [3:0]         cnt_rdata;
    wire [19:0]        sum_x_rdata, sum_y_rdata, sum_z_rdata;
    wire [9:0]         active_list_rdata;

    wire               fwd_hit   = fwd1_valid && (fwd1_pidx == s1_pidx);
    wire [3:0]         cur_cnt   = fwd_hit ? fwd1_cnt : cnt_rdata;
    wire signed [19:0] cur_sum_x = fwd_hit ? fwd1_sum_x : $signed(sum_x_rdata);
    wire signed [19:0] cur_sum_y = fwd_hit ? fwd1_sum_y : $signed(sum_y_rdata);
    wire signed [19:0] cur_sum_z = fwd_hit ? fwd1_sum_z : $signed(sum_z_rdata);

    wire               s1_accept = s1_valid && s1_in_roi && (cur_cnt < MAX_PTS_U);
    wire [3:0]         new_cnt   = cur_cnt + 4'd1;
    wire signed [19:0] new_sum_x = cur_sum_x + {{4{s1_px[15]}}, s1_px};
    wire signed [19:0] new_sum_y = cur_sum_y + {{4{s1_py[15]}}, s1_py};
    wire signed [19:0] new_sum_z = cur_sum_z + {{4{s1_pz[15]}}, s1_pz};

    wire       stat_we    = (state == S_CLEAR) || s1_accept;
    wire [9:0] stat_waddr = (state == S_CLEAR) ? clr_idx : s1_pidx;
    wire [3:0] cnt_wdata  = (state == S_CLEAR) ? 4'd0    : new_cnt;
    wire [19:0] sx_wdata  = (state == S_CLEAR) ? 20'd0   : new_sum_x;
    wire [19:0] sy_wdata  = (state == S_CLEAR) ? 20'd0   : new_sum_y;
    wire [19:0] sz_wdata  = (state == S_CLEAR) ? 20'd0   : new_sum_z;

    // Shared read address for cnt/sum BRAMs: Stage 1 during ingest, Stage 2 during PointNet
    wire [9:0] stat_raddr = (state == S_INGEST || state == S_INGEST_FLUSH)
                            ? in_pidx_w : active_list_rdata;

    pp_sdp_ram #(.DATA_W(4),  .ADDR_W(10)) u_cnt_mem (
        .clk(clk), .we(stat_we), .waddr(stat_waddr), .wdata(cnt_wdata),
        .raddr(stat_raddr), .rdata(cnt_rdata)
    );
    pp_sdp_ram #(.DATA_W(20), .ADDR_W(10)) u_sum_x_mem (
        .clk(clk), .we(stat_we), .waddr(stat_waddr), .wdata(sx_wdata),
        .raddr(stat_raddr), .rdata(sum_x_rdata)
    );
    pp_sdp_ram #(.DATA_W(20), .ADDR_W(10)) u_sum_y_mem (
        .clk(clk), .we(stat_we), .waddr(stat_waddr), .wdata(sy_wdata),
        .raddr(stat_raddr), .rdata(sum_y_rdata)
    );
    pp_sdp_ram #(.DATA_W(20), .ADDR_W(10)) u_sum_z_mem (
        .clk(clk), .we(stat_we), .waddr(stat_waddr), .wdata(sz_wdata),
        .raddr(stat_raddr), .rdata(sum_z_rdata)
    );

    // Compact Active-Pillar Index List BRAM
    wire active_list_we = s1_accept && (cur_cnt == 4'd0);
    pp_sdp_ram #(.DATA_W(10), .ADDR_W(10)) u_active_list (
        .clk(clk), .we(active_list_we), .waddr(active_pillars[9:0]), .wdata(s1_pidx),
        .raddr(pn_idx), .rdata(active_list_rdata)
    );

    // 8 Parallel Pillar Point Banks (1024 x 64b each -> all 8 points read in 1 cycle)
    wire [63:0] pt_bank_rdata [0:MAX_PTS-1];
    wire [63:0] s1_pt_packed = {s1_pint, s1_pz, s1_py, s1_px};

    genvar gp, gc;
    generate
        for (gp = 0; gp < MAX_PTS; gp = gp + 1) begin : gen_pt_bank
            localparam [2:0] GP_U = gp;
            wire bank_we = s1_accept && (cur_cnt[2:0] == GP_U);
            pp_sdp_ram #(.DATA_W(64), .ADDR_W(10)) u_pt_bank (
                .clk(clk), .we(bank_we), .waddr(s1_pidx), .wdata(s1_pt_packed),
                .raddr(active_list_rdata), .rdata(pt_bank_rdata[gp])
            );
        end
    endgenerate

    // =========================================================================
    // Stage 2: Centroid Reciprocal, 9-Feature Augmentation & PointNet Scatter
    // =========================================================================
    reg        pn_v1, pn_v2, pn_v3, pn_v4;
    reg [9:0]  pn_pidx2, pn_pidx3, pn_pidx4;
    reg [3:0]  pn_cnt3;
    reg [63:0] pn_pts3 [0:MAX_PTS-1];
    reg signed [36:0] prod_cx3, prod_cy3, prod_cz3;
    reg signed [15:0] xp3, yp3;

    // Exact Q1.15 reciprocal LUT for cnt = 1..8
    reg [15:0] inv_cnt_lut;
    always @(*) begin
        case (cnt_rdata)
            4'd1:    inv_cnt_lut = 16'd32768; // 1.0
            4'd2:    inv_cnt_lut = 16'd16384; // 0.5
            4'd3:    inv_cnt_lut = 16'd10923; // round(32768/3)
            4'd4:    inv_cnt_lut = 16'd8192;  // 0.25
            4'd5:    inv_cnt_lut = 16'd6554;  // round(32768/5)
            4'd6:    inv_cnt_lut = 16'd5461;  // round(32768/6)
            4'd7:    inv_cnt_lut = 16'd4681;  // round(32768/7)
            4'd8:    inv_cnt_lut = 16'd4096;  // 0.125
            default: inv_cnt_lut = 16'd0;
        endcase
    end

    wire signed [16:0] inv_cnt_s = {1'b0, inv_cnt_lut};
    wire signed [36:0] mul_cx_w  = $signed(sum_x_rdata) * inv_cnt_s;
    wire signed [36:0] mul_cy_w  = $signed(sum_y_rdata) * inv_cnt_s;
    wire signed [36:0] mul_cz_w  = $signed(sum_z_rdata) * inv_cnt_s;

    wire signed [15:0] xp2_w = X_MIN + $signed({1'b0, pn_pidx2[4:0], 10'd0}) + 16'sd512;
    wire signed [15:0] yp2_w = Y_MIN + $signed({1'b0, pn_pidx2[9:5], 10'd0}) + 16'sd512;

    wire signed [15:0] xm3 = prod_cx3[30:15];
    wire signed [15:0] ym3 = prod_cy3[30:15];
    wire signed [15:0] zm3 = prod_cz3[30:15];

    reg [MAX_PTS-1:0]             pn_ptv4;
    reg [MAX_PTS*C_IN_PN*16-1:0]  pn_feat4;

    integer ip;
    always @(posedge clk) begin
        if (!rst_n) begin
            pn_v1    <= 1'b0;
            pn_v2    <= 1'b0;
            pn_v3    <= 1'b0;
            pn_v4    <= 1'b0;
            pn_pidx2 <= 10'd0;
            pn_pidx3 <= 10'd0;
            pn_pidx4 <= 10'd0;
            pn_cnt3  <= 4'd0;
            xp3      <= 16'sd0;
            yp3      <= 16'sd0;
            prod_cx3 <= 37'sd0;
            prod_cy3 <= 37'sd0;
            prod_cz3 <= 37'sd0;
            pn_ptv4  <= {MAX_PTS{1'b0}};
        end else begin
            pn_v1    <= (state == S_PN_RUN);
            pn_v2    <= pn_v1;
            pn_v3    <= pn_v2;
            pn_v4    <= pn_v3;

            pn_pidx2 <= active_list_rdata;
            pn_pidx3 <= pn_pidx2;
            pn_pidx4 <= pn_pidx3;

            // Cycle T2: centroid multiply & pillar center
            pn_cnt3  <= cnt_rdata;
            prod_cx3 <= mul_cx_w;
            prod_cy3 <= mul_cy_w;
            prod_cz3 <= mul_cz_w;
            xp3      <= xp2_w;
            yp3      <= yp2_w;
            for (ip = 0; ip < MAX_PTS; ip = ip + 1)
                pn_pts3[ip] <= pt_bank_rdata[ip];

            // Cycle T3: 9-feature augmentation (masking padding slots p >= cnt to 0)
            for (ip = 0; ip < MAX_PTS; ip = ip + 1) begin
                if (ip < pn_cnt3) begin
                    pn_ptv4[ip] <= 1'b1;
                    pn_feat4[((ip*C_IN_PN + 0)*16) +: 16] <= pn_pts3[ip][15:0];
                    pn_feat4[((ip*C_IN_PN + 1)*16) +: 16] <= pn_pts3[ip][31:16];
                    pn_feat4[((ip*C_IN_PN + 2)*16) +: 16] <= pn_pts3[ip][47:32];
                    pn_feat4[((ip*C_IN_PN + 3)*16) +: 16] <= pn_pts3[ip][63:48];
                    pn_feat4[((ip*C_IN_PN + 4)*16) +: 16] <= $signed(pn_pts3[ip][15:0])  - xm3;
                    pn_feat4[((ip*C_IN_PN + 5)*16) +: 16] <= $signed(pn_pts3[ip][31:16]) - ym3;
                    pn_feat4[((ip*C_IN_PN + 6)*16) +: 16] <= $signed(pn_pts3[ip][47:32]) - zm3;
                    pn_feat4[((ip*C_IN_PN + 7)*16) +: 16] <= $signed(pn_pts3[ip][15:0])  - xp3;
                    pn_feat4[((ip*C_IN_PN + 8)*16) +: 16] <= $signed(pn_pts3[ip][31:16]) - yp3;
                end else begin
                    pn_ptv4[ip] <= 1'b0;
                    pn_feat4[((ip*C_IN_PN + 0)*16) +: 16] <= 16'd0;
                    pn_feat4[((ip*C_IN_PN + 1)*16) +: 16] <= 16'd0;
                    pn_feat4[((ip*C_IN_PN + 2)*16) +: 16] <= 16'd0;
                    pn_feat4[((ip*C_IN_PN + 3)*16) +: 16] <= 16'd0;
                    pn_feat4[((ip*C_IN_PN + 4)*16) +: 16] <= 16'd0;
                    pn_feat4[((ip*C_IN_PN + 5)*16) +: 16] <= 16'd0;
                    pn_feat4[((ip*C_IN_PN + 6)*16) +: 16] <= 16'd0;
                    pn_feat4[((ip*C_IN_PN + 7)*16) +: 16] <= 16'd0;
                    pn_feat4[((ip*C_IN_PN + 8)*16) +: 16] <= 16'd0;
                end
            end
        end
    end

    wire                 pn_out_valid;
    wire [9:0]           pn_out_pidx;
    wire [C_FEAT*16-1:0] pn_out_feat;

    pp_pointnet_mac #(
        .MAX_PTS(MAX_PTS), .C_IN(C_IN_PN), .C_OUT(C_FEAT),
        .DATA_W(DATA_W), .FRAC_W(FRAC_W), .PIDX_W(10)
    ) u_pointnet (
        .clk        (clk),
        .rst_n      (rst_n),
        .wt_we      (wt_we_r && (wt_layer_r == 3'd0)),
        .wt_addr    (wt_addr_r[9:0]),
        .wt_data    (wt_data_r),
        .in_valid   (pn_v4),
        .in_pidx    (pn_pidx4),
        .in_pt_valid(pn_ptv4),
        .in_feat    (pn_feat4),
        .out_valid  (pn_out_valid),
        .out_pidx   (pn_out_pidx),
        .out_feat   (pn_out_feat)
    );

    // =========================================================================
    // 2D Pseudo-Image BRAM (32 channel banks x 1024 x 16b)
    // =========================================================================
    wire       pi_we    = (state == S_CLEAR) || pn_out_valid;
    wire [9:0] pi_waddr = (state == S_CLEAR) ? clr_idx : pn_out_pidx;

    wire       b1_pad_x_w  = (b1_ox == 4'd0) && (b1_kx == 2'd0);
    wire [4:0] b1_ix_eff_w = b1_pad_x_w ? 5'd0 : (({b1_ox, 1'b0} + {3'd0, b1_kx}) - 5'd1);

    reg [9:0] pi_raddr;
    always @(*) begin
        if (state == S_B1_FILL_EVEN)
            pi_raddr = {b1_oy, 1'b0, b1_ix[4:0]};
        else if (state == S_B1_COPY_ODD)
            pi_raddr = {b1_oy, 1'b1, b1_ix[4:0]};
        else
            pi_raddr = {b1_oy, 1'b1, b1_ix_eff_w};
    end

    wire [C_FEAT*16-1:0] pi_rdata_bus;
    generate
        for (gc = 0; gc < C_FEAT; gc = gc + 1) begin : gen_pseudo_img
            wire [15:0] pi_wd = (state == S_CLEAR) ? 16'd0 : pn_out_feat[gc*16 +: 16];
            pp_sdp_ram #(.DATA_W(16), .ADDR_W(10)) u_pseudo_img (
                .clk(clk), .we(pi_we), .waddr(pi_waddr), .wdata(pi_wd),
                .raddr(pi_raddr), .rdata(pi_rdata_bus[gc*16 +: 16])
            );
        end
    endgenerate

    // =========================================================================
    // Stage 3A: Block 1 (Stride-2 3x3 Conv + ReLU, 32x32x32 -> 16x16x32)
    // =========================================================================
    wire [C_FEAT*16-1:0] b1_lb0_rdata_bus;
    wire [C_FEAT*16-1:0] b1_lb1_rdata_bus;

    generate
        for (gc = 0; gc < C_FEAT; gc = gc + 1) begin : gen_b1_lb
            pp_sdp_ram #(.DATA_W(16), .ADDR_W(5)) u_b1_lb0 (
                .clk(clk), .we(b1_copy_we_d1), .waddr(b1_ix_d1),
                .wdata(pi_rdata_bus[gc*16 +: 16]),
                .raddr(b1_ix_eff_w), .rdata(b1_lb0_rdata_bus[gc*16 +: 16])
            );
            pp_sdp_ram #(.DATA_W(16), .ADDR_W(5)) u_b1_lb1 (
                .clk(clk), .we(b1_fill_we_d1), .waddr(b1_ix_d1),
                .wdata(pi_rdata_bus[gc*16 +: 16]),
                .raddr(b1_ix_eff_w), .rdata(b1_lb1_rdata_bus[gc*16 +: 16])
            );
        end
    endgenerate

    reg       b1_in_valid;
    reg [1:0] b1_in_kx;
    reg [3:0] b1_in_oy, b1_in_ox;
    reg       b1_in_pad_x, b1_in_oy0;

    always @(posedge clk) begin
        if (!rst_n) begin
            b1_in_valid <= 1'b0;
            b1_in_kx    <= 2'd0;
            b1_in_oy    <= 4'd0;
            b1_in_ox    <= 4'd0;
            b1_in_pad_x <= 1'b0;
            b1_in_oy0   <= 1'b0;
        end else begin
            b1_in_valid <= (state == S_B1_CONV);
            b1_in_kx    <= b1_kx;
            b1_in_oy    <= b1_oy;
            b1_in_ox    <= b1_ox;
            b1_in_pad_x <= b1_pad_x_w;
            b1_in_oy0   <= (b1_oy == 4'd0);
        end
    end

    wire [C_FEAT*16-1:0] b1_row0_in = (b1_in_pad_x || b1_in_oy0) ? {(C_FEAT*16){1'b0}} : b1_lb0_rdata_bus;
    wire [C_FEAT*16-1:0] b1_row1_in = (b1_in_pad_x)              ? {(C_FEAT*16){1'b0}} : b1_lb1_rdata_bus;
    wire [C_FEAT*16-1:0] b1_row2_in = (b1_in_pad_x)              ? {(C_FEAT*16){1'b0}} : pi_rdata_bus;

    wire                 b1_out_valid;
    wire [3:0]           b1_out_oy, b1_out_ox;
    wire [C_FEAT*16-1:0] b1_out_feat;

    pp_conv3x3_engine #(
        .C_IN(C_FEAT), .C_OUT(C_FEAT), .DATA_W(DATA_W), .FRAC_W(FRAC_W), .COORD_W(4)
    ) u_b1_conv (
        .clk      (clk),
        .rst_n    (rst_n),
        .wt_we    (wt_we_r && (wt_layer_r == 3'd1)),
        .wt_addr  (wt_addr_r),
        .wt_data  (wt_data_r),
        .in_valid (b1_in_valid),
        .in_kx    (b1_in_kx),
        .in_oy    (b1_in_oy),
        .in_ox    (b1_in_ox),
        .in_row0  (b1_row0_in),
        .in_row1  (b1_row1_in),
        .in_row2  (b1_row2_in),
        .out_valid(b1_out_valid),
        .out_oy   (b1_out_oy),
        .out_ox   (b1_out_ox),
        .out_feat (b1_out_feat)
    );

    // =========================================================================
    // Feature Map F1 BRAM (32 channel banks x 256 x 16b)
    // =========================================================================
    wire       b2_pad_x_w  = ((b2_ox == 4'd0) && (b2_kx == 2'd0)) ||
                             ((b2_ox == 4'd15) && (b2_kx == 2'd2));
    wire [3:0] b2_ix_eff_w = b2_pad_x_w ? 4'd0 : ((b2_ox + {2'd0, b2_kx}) - 4'd1);
    wire [3:0] b2_oy_next  = b2_oy + 4'd1;

    reg [7:0] f1_raddr;
    always @(*) begin
        if (state == S_B2_INIT)
            f1_raddr = {4'd0, b2_ix[3:0]};
        else if (state == S_B2_SHIFT)
            f1_raddr = {b2_oy_next, b2_ix[3:0]};
        else if (state == S_B2_CONV)
            f1_raddr = {b2_oy_next, b2_ix_eff_w};
        else
            f1_raddr = det_cell;
    end

    wire [C_FEAT*16-1:0] f1_rdata_bus;
    generate
        for (gc = 0; gc < C_FEAT; gc = gc + 1) begin : gen_f1_mem
            pp_sdp_ram #(.DATA_W(16), .ADDR_W(8)) u_f1_mem (
                .clk(clk), .we(b1_out_valid), .waddr({b1_out_oy, b1_out_ox}),
                .wdata(b1_out_feat[gc*16 +: 16]),
                .raddr(f1_raddr), .rdata(f1_rdata_bus[gc*16 +: 16])
            );
        end
    endgenerate

    // =========================================================================
    // Stage 3B: Block 2 (Stride-1 3x3 Conv + ReLU, 16x16x32 -> 16x16x32)
    // =========================================================================
    wire [C_FEAT*16-1:0] b2_lb0_rdata_bus;
    wire [C_FEAT*16-1:0] b2_lb1_rdata_bus;
    wire [3:0]           b2_lb1_raddr = (state == S_B2_SHIFT) ? b2_ix[3:0] : b2_ix_eff_w;
    wire                 b2_lb1_we    = b2_init_we_d1 || b2_shift_we_d1;

    generate
        for (gc = 0; gc < C_FEAT; gc = gc + 1) begin : gen_b2_lb
            pp_sdp_ram #(.DATA_W(16), .ADDR_W(4)) u_b2_lb0 (
                .clk(clk), .we(b2_shift_we_d1), .waddr(b2_ix_d1),
                .wdata(b2_lb1_rdata_bus[gc*16 +: 16]),
                .raddr(b2_ix_eff_w), .rdata(b2_lb0_rdata_bus[gc*16 +: 16])
            );
            pp_sdp_ram #(.DATA_W(16), .ADDR_W(4)) u_b2_lb1 (
                .clk(clk), .we(b2_lb1_we), .waddr(b2_ix_d1),
                .wdata(f1_rdata_bus[gc*16 +: 16]),
                .raddr(b2_lb1_raddr), .rdata(b2_lb1_rdata_bus[gc*16 +: 16])
            );
        end
    endgenerate

    reg       b2_in_valid;
    reg [1:0] b2_in_kx;
    reg [3:0] b2_in_oy, b2_in_ox;
    reg       b2_in_pad_x, b2_in_oy0, b2_in_oy15;

    always @(posedge clk) begin
        if (!rst_n) begin
            b2_in_valid <= 1'b0;
            b2_in_kx    <= 2'd0;
            b2_in_oy    <= 4'd0;
            b2_in_ox    <= 4'd0;
            b2_in_pad_x <= 1'b0;
            b2_in_oy0   <= 1'b0;
            b2_in_oy15  <= 1'b0;
        end else begin
            b2_in_valid <= (state == S_B2_CONV);
            b2_in_kx    <= b2_kx;
            b2_in_oy    <= b2_oy;
            b2_in_ox    <= b2_ox;
            b2_in_pad_x <= b2_pad_x_w;
            b2_in_oy0   <= (b2_oy == 4'd0);
            b2_in_oy15  <= (b2_oy == 4'd15);
        end
    end

    wire [C_FEAT*16-1:0] b2_row0_in = (b2_in_pad_x || b2_in_oy0)  ? {(C_FEAT*16){1'b0}} : b2_lb0_rdata_bus;
    wire [C_FEAT*16-1:0] b2_row1_in = (b2_in_pad_x)               ? {(C_FEAT*16){1'b0}} : b2_lb1_rdata_bus;
    wire [C_FEAT*16-1:0] b2_row2_in = (b2_in_pad_x || b2_in_oy15) ? {(C_FEAT*16){1'b0}} : f1_rdata_bus;

    wire                 b2_out_valid;
    wire [3:0]           b2_out_oy, b2_out_ox;
    wire [C_FEAT*16-1:0] b2_out_feat;

    pp_conv3x3_engine #(
        .C_IN(C_FEAT), .C_OUT(C_FEAT), .DATA_W(DATA_W), .FRAC_W(FRAC_W), .COORD_W(4)
    ) u_b2_conv (
        .clk      (clk),
        .rst_n    (rst_n),
        .wt_we    (wt_we_r && (wt_layer_r == 3'd2)),
        .wt_addr  (wt_addr_r),
        .wt_data  (wt_data_r),
        .in_valid (b2_in_valid),
        .in_kx    (b2_in_kx),
        .in_oy    (b2_in_oy),
        .in_ox    (b2_in_ox),
        .in_row0  (b2_row0_in),
        .in_row1  (b2_row1_in),
        .in_row2  (b2_row2_in),
        .out_valid(b2_out_valid),
        .out_oy   (b2_out_oy),
        .out_ox   (b2_out_ox),
        .out_feat (b2_out_feat)
    );

    // =========================================================================
    // Feature Map F2 BRAM (32 channel banks x 256 x 16b)
    // =========================================================================
    wire [C_FEAT*16-1:0] f2_rdata_bus;
    generate
        for (gc = 0; gc < C_FEAT; gc = gc + 1) begin : gen_f2_mem
            pp_sdp_ram #(.DATA_W(16), .ADDR_W(8)) u_f2_mem (
                .clk(clk), .we(b2_out_valid), .waddr({b2_out_oy, b2_out_ox}),
                .wdata(b2_out_feat[gc*16 +: 16]),
                .raddr(det_cell), .rdata(f2_rdata_bus[gc*16 +: 16])
            );
        end
    endgenerate

    // =========================================================================
    // Stage 4: FPN Concat [F1 || F2] + 1x1 Detection Head + Threshold FIFO
    // =========================================================================
    reg       det_in_valid;
    reg [7:0] det_in_cell;

    always @(posedge clk) begin
        if (!rst_n) begin
            det_in_valid <= 1'b0;
            det_in_cell  <= 8'd0;
        end else begin
            det_in_valid <= (state == S_DET_RUN);
            det_in_cell  <= det_cell;
        end
    end

    wire [2*C_FEAT*16-1:0] fpn_concat_bus = {f2_rdata_bus, f1_rdata_bus};
    wire                   dh_out_valid;
    wire [7:0]             dh_out_cell;
    wire [DET_OUT*16-1:0]  dh_out_det;

    pp_det_head #(
        .C_IN(2*C_FEAT), .C_OUT(DET_OUT), .DATA_W(DATA_W), .FRAC_W(FRAC_W), .CELL_W(8)
    ) u_det_head (
        .clk      (clk),
        .rst_n    (rst_n),
        .wt_we    (wt_we_r && (wt_layer_r == 3'd3)),
        .wt_addr  (wt_addr_r),
        .wt_data  (wt_data_r),
        .in_valid (det_in_valid),
        .in_cell  (det_in_cell),
        .in_feat  (fpn_concat_bus),
        .out_valid(dh_out_valid),
        .out_cell (dh_out_cell),
        .out_det  (dh_out_det)
    );

    wire signed [15:0] dh_score = dh_out_det[15:0];
    wire det_pass = dh_out_valid && (dh_score >= cfg_score_thresh) && !det_count[8];

    // Detection Output BRAM FIFO (256 x 136b: {cell_y[3:0], cell_x[3:0], 8x16b det})
    wire [135:0] det_fifo_wdata = {dh_out_cell, dh_out_det};
    wire [135:0] det_fifo_rdata;

    pp_sdp_ram #(.DATA_W(136), .ADDR_W(8)) u_det_fifo (
        .clk(clk), .we(det_pass), .waddr(det_count[7:0]), .wdata(det_fifo_wdata),
        .raddr(wt_addr[11:4]), .rdata(det_fifo_rdata)
    );

    reg [7:0]         best_det_idx;
    reg signed [15:0] best_score;
    reg [3:0]         det_rd_word_d1;

    always @(posedge clk) begin
        if (!rst_n) begin
            det_rd_word_d1 <= 4'd0;
            det_rd_data    <= 16'd0;
        end else begin
            det_rd_word_d1 <= wt_addr[3:0];
            case (det_rd_word_d1)
                4'd0:    det_rd_data <= {4'd0, det_fifo_rdata[135:132], 4'd0, det_fifo_rdata[131:128]};
                4'd1:    det_rd_data <= det_fifo_rdata[15:0];    // score
                4'd2:    det_rd_data <= det_fifo_rdata[31:16];   // dx
                4'd3:    det_rd_data <= det_fifo_rdata[47:32];   // dy
                4'd4:    det_rd_data <= det_fifo_rdata[63:48];   // dz
                4'd5:    det_rd_data <= det_fifo_rdata[79:64];   // dw
                4'd6:    det_rd_data <= det_fifo_rdata[95:80];   // dl
                4'd7:    det_rd_data <= det_fifo_rdata[111:96];  // dh
                4'd8:    det_rd_data <= det_fifo_rdata[127:112]; // dyaw
                4'd9:    det_rd_data <= {8'd0, best_det_idx};
                4'd10:   det_rd_data <= best_score;
                default: det_rd_data <= 16'd0;
            endcase
        end
    end

    // =========================================================================
    // Main Sequential Control & Datapath State Transitions
    // =========================================================================
    always @(posedge clk) begin
        if (!rst_n) begin
            state          <= S_IDLE;
            done           <= 1'b0;
            clr_idx        <= 10'd0;
            flush_cnt      <= 2'd0;
            pn_idx         <= 10'd0;
            drain_cnt      <= 4'd0;
            active_pillars <= 11'd0;
            det_count      <= 9'd0;
            best_det_idx   <= 8'd0;
            best_score     <= -16'sd32768;

            s1_valid       <= 1'b0;
            s1_in_roi      <= 1'b0;
            s1_pidx        <= 10'd0;
            s1_px          <= 16'sd0;
            s1_py          <= 16'sd0;
            s1_pz          <= 16'sd0;
            s1_pint        <= 16'sd0;

            fwd1_valid     <= 1'b0;
            fwd1_pidx      <= 10'd0;
            fwd1_cnt       <= 4'd0;
            fwd1_sum_x     <= 20'sd0;
            fwd1_sum_y     <= 20'sd0;
            fwd1_sum_z     <= 20'sd0;

            b1_oy          <= 4'd0;
            b1_ox          <= 4'd0;
            b1_kx          <= 2'd0;
            b1_ix          <= 6'd0;
            b1_fill_we_d1  <= 1'b0;
            b1_copy_we_d1  <= 1'b0;
            b1_ix_d1       <= 5'd0;

            b2_oy          <= 4'd0;
            b2_ox          <= 4'd0;
            b2_kx          <= 2'd0;
            b2_ix          <= 5'd0;
            b2_init_we_d1  <= 1'b0;
            b2_shift_we_d1 <= 1'b0;
            b2_ix_d1       <= 4'd0;

            det_cell       <= 8'd0;
        end else begin
            // Defaults for 1-cycle write strobes
            b1_fill_we_d1  <= 1'b0;
            b1_copy_we_d1  <= 1'b0;
            b2_init_we_d1  <= 1'b0;
            b2_shift_we_d1 <= 1'b0;

            // Stage 1A capture
            if (state == S_INGEST && pt_valid) begin
                s1_valid  <= 1'b1;
                s1_in_roi <= in_roi_w;
                s1_pidx   <= in_pidx_w;
                s1_px     <= in_px;
                s1_py     <= in_py;
                s1_pz     <= in_pz;
                s1_pint   <= in_pint;
            end else begin
                s1_valid  <= 1'b0;
            end

            // Stage 1B forwarding & active-pillar count update
            if (s1_valid && s1_in_roi) begin
                fwd1_valid <= 1'b1;
                fwd1_pidx  <= s1_pidx;
                if (cur_cnt < MAX_PTS_U) begin
                    fwd1_cnt   <= new_cnt;
                    fwd1_sum_x <= new_sum_x;
                    fwd1_sum_y <= new_sum_y;
                    fwd1_sum_z <= new_sum_z;
                    if (cur_cnt == 4'd0)
                        active_pillars <= active_pillars + 11'd1;
                end else begin
                    fwd1_cnt   <= cur_cnt;
                    fwd1_sum_x <= cur_sum_x;
                    fwd1_sum_y <= cur_sum_y;
                    fwd1_sum_z <= cur_sum_z;
                end
            end else begin
                fwd1_valid <= 1'b0;
            end

            // Stage 4 detection FIFO bookkeeping
            if (det_pass) begin
                if ((det_count == 9'd0) || (dh_score > best_score)) begin
                    best_score   <= dh_score;
                    best_det_idx <= det_count[7:0];
                end
                det_count <= det_count + 9'd1;
            end

            case (state)
                S_IDLE: begin
                    if (start) begin
                        done           <= 1'b0;
                        clr_idx        <= 10'd0;
                        active_pillars <= 11'd0;
                        det_count      <= 9'd0;
                        best_det_idx   <= 8'd0;
                        best_score     <= -16'sd32768;
                        fwd1_valid     <= 1'b0;
                        state          <= S_CLEAR;
                    end
                end

                S_CLEAR: begin
                    if (clr_idx == 10'd1023) begin
                        state <= S_INGEST;
                    end else begin
                        clr_idx <= clr_idx + 10'd1;
                    end
                end

                S_INGEST: begin
                    if (pt_valid && pt_last) begin
                        flush_cnt <= 2'd0;
                        state     <= S_INGEST_FLUSH;
                    end
                end

                S_INGEST_FLUSH: begin
                    if (flush_cnt == 2'd1) begin
                        if (active_pillars == 11'd0) begin
                            b1_oy <= 4'd0;
                            b1_ix <= 6'd0;
                            state <= S_B1_FILL_EVEN;
                        end else begin
                            pn_idx <= 10'd0;
                            state  <= S_PN_RUN;
                        end
                    end else begin
                        flush_cnt <= flush_cnt + 2'd1;
                    end
                end

                S_PN_RUN: begin
                    if ({1'b0, pn_idx} == (active_pillars - 11'd1)) begin
                        drain_cnt <= 4'd0;
                        state     <= S_PN_DRAIN;
                    end else begin
                        pn_idx <= pn_idx + 10'd1;
                    end
                end

                S_PN_DRAIN: begin
                    if (drain_cnt == 4'd10) begin
                        b1_oy <= 4'd0;
                        b1_ix <= 6'd0;
                        state <= S_B1_FILL_EVEN;
                    end else begin
                        drain_cnt <= drain_cnt + 4'd1;
                    end
                end

                S_B1_FILL_EVEN: begin
                    b1_ix_d1 <= b1_ix[4:0];
                    if (b1_ix < 6'd32)
                        b1_fill_we_d1 <= 1'b1;
                    if (b1_ix == 6'd32) begin
                        b1_ox <= 4'd0;
                        b1_kx <= 2'd0;
                        state <= S_B1_CONV;
                    end else begin
                        b1_ix <= b1_ix + 6'd1;
                    end
                end

                S_B1_CONV: begin
                    if (b1_kx == 2'd2) begin
                        b1_kx <= 2'd0;
                        if (b1_ox == 4'd15) begin
                            drain_cnt <= 4'd0;
                            state     <= S_B1_DRAIN;
                        end else begin
                            b1_ox <= b1_ox + 4'd1;
                        end
                    end else begin
                        b1_kx <= b1_kx + 2'd1;
                    end
                end

                S_B1_DRAIN: begin
                    if (drain_cnt == 4'd8) begin
                        if (b1_oy == 4'd15) begin
                            b2_oy <= 4'd0;
                            b2_ix <= 5'd0;
                            state <= S_B2_INIT;
                        end else begin
                            b1_ix <= 6'd0;
                            state <= S_B1_COPY_ODD;
                        end
                    end else begin
                        drain_cnt <= drain_cnt + 4'd1;
                    end
                end

                S_B1_COPY_ODD: begin
                    b1_ix_d1 <= b1_ix[4:0];
                    if (b1_ix < 6'd32)
                        b1_copy_we_d1 <= 1'b1;
                    if (b1_ix == 6'd32) begin
                        b1_oy <= b1_oy + 4'd1;
                        b1_ix <= 6'd0;
                        state <= S_B1_FILL_EVEN;
                    end else begin
                        b1_ix <= b1_ix + 6'd1;
                    end
                end

                S_B2_INIT: begin
                    b2_ix_d1 <= b2_ix[3:0];
                    if (b2_ix < 5'd16)
                        b2_init_we_d1 <= 1'b1;
                    if (b2_ix == 5'd16) begin
                        b2_ox <= 4'd0;
                        b2_kx <= 2'd0;
                        state <= S_B2_CONV;
                    end else begin
                        b2_ix <= b2_ix + 5'd1;
                    end
                end

                S_B2_CONV: begin
                    if (b2_kx == 2'd2) begin
                        b2_kx <= 2'd0;
                        if (b2_ox == 4'd15) begin
                            drain_cnt <= 4'd0;
                            state     <= S_B2_DRAIN;
                        end else begin
                            b2_ox <= b2_ox + 4'd1;
                        end
                    end else begin
                        b2_kx <= b2_kx + 2'd1;
                    end
                end

                S_B2_DRAIN: begin
                    if (drain_cnt == 4'd8) begin
                        if (b2_oy == 4'd15) begin
                            det_cell <= 8'd0;
                            state    <= S_DET_RUN;
                        end else begin
                            b2_ix <= 5'd0;
                            state <= S_B2_SHIFT;
                        end
                    end else begin
                        drain_cnt <= drain_cnt + 4'd1;
                    end
                end

                S_B2_SHIFT: begin
                    b2_ix_d1 <= b2_ix[3:0];
                    if (b2_ix < 5'd16)
                        b2_shift_we_d1 <= 1'b1;
                    if (b2_ix == 5'd16) begin
                        b2_oy <= b2_oy + 4'd1;
                        b2_ox <= 4'd0;
                        b2_kx <= 2'd0;
                        state <= S_B2_CONV;
                    end else begin
                        b2_ix <= b2_ix + 5'd1;
                    end
                end

                S_DET_RUN: begin
                    if (det_cell == 8'd255) begin
                        drain_cnt <= 4'd0;
                        state     <= S_DET_DRAIN;
                    end else begin
                        det_cell <= det_cell + 8'd1;
                    end
                end

                S_DET_DRAIN: begin
                    if (drain_cnt == 4'd6) begin
                        done  <= 1'b1;
                        state <= S_IDLE;
                    end else begin
                        drain_cnt <= drain_cnt + 4'd1;
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end
endmodule
