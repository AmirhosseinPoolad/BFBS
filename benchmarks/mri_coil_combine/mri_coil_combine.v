// Roemer phased-array multi-coil MRI sensitivity combiner.
//
// Combines N_COIL broadcast receive-coil complex (I, Q) channels into
// N_VCOIL virtual coils using N_TAP programmable sensitivity crosspoints per
// virtual coil (N_VCOIL * N_TAP = 128 crosspoints, 256 signed W x W
// multipliers at default parameters).
//
// Architecture:
//   - N_COIL (default 16) complex (I, Q) signed W-bit receive-coil scalar
//     registers loaded over a narrow host port (rx_we, rx_coil, rx_i_in,
//     rx_q_in) and broadcast to all N_VCOIL * N_TAP crosspoint muxes.
//   - Per (vcoil, tap) programmable crosspoint configuration loaded over
//     (cfg_we, cfg_vcoil, cfg_tap, cfg_src, cfg_si, cfg_sq, cfg_en):
//       src_coil [COIL_W-1:0] : receive coil index
//       sens_i   [W-1:0]      : signed real sensitivity weight
//       sens_q   [W-1:0]      : signed imaginary sensitivity weight
//       en                    : tap enable (0 forces selected I/Q to 0)
//   - 3-stage streaming pipeline driven by voxel_strobe -> out_valid (3-cycle
//     latency, 1 voxel/cycle throughput):
//       Stage 1: Per (vcoil, tap) N_COIL:1 crosspoint muxes select broadcast
//                (rx_i[src], rx_q[src]) gated by en, registered alongside
//                (sens_i, sens_q).
//       Stage 2: 2 * N_VCOIL * N_TAP signed W x W sensitivity multipliers
//                (pi = s1_i * s1_si, pq = s1_q * s1_sq) followed by adder-tree
//                level 1 (N_TAP -> N_TAP/2 signed (2*W+1)-bit partial sums),
//                registered.
//       Stage 3: Combinational adder-tree levels 2..TAP_W (N_TAP/2 -> 1 signed
//                (2*W+TAP_W)-bit virtual-coil sums), signed saturation to
//                OUT_W-bit (vc_i, vc_q) + clip flag, and running L1 magnitude
//                envelope peak |vc_i| + |vc_q| (unsigned (OUT_W+1)-bit).
//                On peak_clear: clears peak to 0 when idle (v_s2 == 0), or
//                seeds a new peak window with the arriving voxel's envelope
//                when asserted simultaneously with Stage 3 commit (v_s2 == 1).
//   - Narrow registered readout: rd_vcoil -> (rd_vc_i, rd_vc_q, rd_vc_peak,
//     rd_vc_clip) with 1-cycle latency from committed virtual-coil registers,
//     plus registered global any_clip (updated alongside out_valid).

module mri_mux #(
    parameter SEL_W = 4,
    parameter N_IN  = (1 << SEL_W),
    parameter DW    = 6
) (
    input  wire [N_IN*DW-1:0] data_in,
    input  wire [SEL_W-1:0]   sel,
    output wire [DW-1:0]      data_out
);
    localparam STAGE_W = N_IN * DW;

    wire [(SEL_W+1)*STAGE_W-1:0] lvl;
    assign lvl[0 +: STAGE_W] = data_in;

    genvar s, j;
    generate
        for (s = 0; s < SEL_W; s = s + 1) begin : gen_stage
            localparam CNT  = N_IN >> (s + 1);
            localparam USED = CNT * DW;
            localparam PAD  = STAGE_W - USED;

            for (j = 0; j < CNT; j = j + 1) begin : gen_mux2
                assign lvl[(s+1)*STAGE_W + j*DW +: DW] =
                    sel[s] ? lvl[s*STAGE_W + (2*j+1)*DW +: DW]
                           : lvl[s*STAGE_W + (2*j  )*DW +: DW];
            end

            assign lvl[(s+1)*STAGE_W + USED +: PAD] = {PAD{1'b0}};
        end
    endgenerate

    assign data_out = lvl[SEL_W*STAGE_W +: DW];
endmodule

module mri_coil_combine #(
    parameter N_COIL  = 16,
    parameter COIL_W  = 4,
    parameter N_VCOIL = 16,
    parameter VCOIL_W = 4,
    parameter N_TAP   = 8,
    parameter TAP_W   = 3,
    parameter W       = 6,
    parameter OUT_W   = 10
) (
    input  wire                    clk,
    input  wire                    rst,
    // Receive-coil complex I/Q load interface
    input  wire                    rx_we,
    input  wire [COIL_W-1:0]       rx_coil,
    input  wire signed [W-1:0]     rx_i_in,
    input  wire signed [W-1:0]     rx_q_in,
    // Per-(vcoil, tap) crosspoint & sensitivity configuration interface
    input  wire                    cfg_we,
    input  wire [VCOIL_W-1:0]      cfg_vcoil,
    input  wire [TAP_W-1:0]        cfg_tap,
    input  wire [COIL_W-1:0]       cfg_src,
    input  wire signed [W-1:0]     cfg_si,
    input  wire signed [W-1:0]     cfg_sq,
    input  wire                    cfg_en,
    // Pipeline strobe and peak meter clear
    input  wire                    voxel_strobe,
    input  wire                    peak_clear,
    // Narrow registered virtual-coil readout and status
    input  wire [VCOIL_W-1:0]      rd_vcoil,
    output reg  signed [OUT_W-1:0] rd_vc_i,
    output reg  signed [OUT_W-1:0] rd_vc_q,
    output reg  [OUT_W:0]          rd_vc_peak,
    output reg                     rd_vc_clip,
    output reg                     any_clip,
    output reg                     out_valid
);
    localparam PROD_W      = 2 * W;              // 12-bit signed product
    localparam S1_W        = PROD_W + 1;         // 13-bit signed level-1 sum
    localparam SUM_W       = PROD_W + TAP_W;     // 15-bit signed final sum
    localparam N_S1        = N_TAP >> 1;         // 4 pairs after level 1
    localparam TREE_LVLS   = TAP_W - 1;          // 2 combinational tree levels
    localparam TREE_STRIDE = N_S1 * SUM_W;
    localparam PEAK_W      = OUT_W + 1;          // 11-bit unsigned L1 envelope

    localparam signed [OUT_W-1:0] MAX_OUT = {1'b0, {(OUT_W-1){1'b1}}};
    localparam signed [OUT_W-1:0] MIN_OUT = {1'b1, {(OUT_W-1){1'b0}}};

    // -------------------------------------------------------------------------
    // Pipeline valid control (3 stages: voxel_strobe -> v_s1 -> v_s2 -> out_valid)
    // -------------------------------------------------------------------------
    reg v_s1;
    reg v_s2;

    always @(posedge clk) begin
        if (rst) begin
            v_s1      <= 1'b0;
            v_s2      <= 1'b0;
            out_valid <= 1'b0;
        end else begin
            v_s1      <= voxel_strobe;
            v_s2      <= v_s1;
            out_valid <= v_s2;
        end
    end

    // -------------------------------------------------------------------------
    // Broadcast receive-coil complex (I, Q) scalar registers
    // -------------------------------------------------------------------------
    wire [N_COIL*W-1:0] rx_i_flat;
    wire [N_COIL*W-1:0] rx_q_flat;

    genvar c;
    generate
        for (c = 0; c < N_COIL; c = c + 1) begin : gen_rx
            localparam [COIL_W-1:0] COIL_ID = c;

            reg signed [W-1:0] rx_i_r;
            reg signed [W-1:0] rx_q_r;

            wire coil_we = rx_we && (rx_coil == COIL_ID);

            always @(posedge clk) begin
                if (rst) begin
                    rx_i_r <= {W{1'b0}};
                    rx_q_r <= {W{1'b0}};
                end else if (coil_we) begin
                    rx_i_r <= rx_i_in;
                    rx_q_r <= rx_q_in;
                end
            end

            assign rx_i_flat[c*W +: W] = rx_i_r;
            assign rx_q_flat[c*W +: W] = rx_q_r;
        end
    endgenerate

    // Shared tap address decode for config writes
    wire [N_TAP-1:0] cfg_tap_dec;

    genvar td;
    generate
        for (td = 0; td < N_TAP; td = td + 1) begin : gen_tap_dec
            localparam [TAP_W-1:0] TAP_ID = td;
            assign cfg_tap_dec[td] = (cfg_tap == TAP_ID);
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Virtual-coil crosspoint arrays, sensitivity MACs, adder trees & metering
    // -------------------------------------------------------------------------
    wire [N_VCOIL*OUT_W-1:0]  vc_i_flat;
    wire [N_VCOIL*OUT_W-1:0]  vc_q_flat;
    wire [N_VCOIL*PEAK_W-1:0] vc_peak_flat;
    wire [N_VCOIL-1:0]        vc_clip_flat;
    wire [N_VCOIL-1:0]        vc_clip_d_vec;

    genvar v, t, p, lv, j;
    generate
        for (v = 0; v < N_VCOIL; v = v + 1) begin : gen_vcoil
            localparam [VCOIL_W-1:0] VCOIL_ID = v;

            wire vc_we = cfg_we && (cfg_vcoil == VCOIL_ID);

            wire [N_TAP*PROD_W-1:0] prod_i_bus;
            wire [N_TAP*PROD_W-1:0] prod_q_bus;
            wire [N_S1*S1_W-1:0]    s2_i_bus;
            wire [N_S1*S1_W-1:0]    s2_q_bus;

            // Per-tap config registers, Stage 1 crosspoint muxes, and Stage 2 multipliers
            for (t = 0; t < N_TAP; t = t + 1) begin : gen_tap
                reg  [COIL_W-1:0]  src_r;
                reg  signed [W-1:0] si_r;
                reg  signed [W-1:0] sq_r;
                reg                 en_r;

                wire [W-1:0]        mux_i_u;
                wire [W-1:0]        mux_q_u;

                reg  signed [W-1:0] s1_i;
                reg  signed [W-1:0] s1_q;
                reg  signed [W-1:0] s1_si;
                reg  signed [W-1:0] s1_sq;

                always @(posedge clk) begin
                    if (rst) begin
                        src_r <= {COIL_W{1'b0}};
                        si_r  <= {W{1'b0}};
                        sq_r  <= {W{1'b0}};
                        en_r  <= 1'b0;
                    end else if (vc_we && cfg_tap_dec[t]) begin
                        src_r <= cfg_src;
                        si_r  <= cfg_si;
                        sq_r  <= cfg_sq;
                        en_r  <= cfg_en;
                    end
                end

                // Stage 1: 16:1 crosspoint muxes for complex I and Q
                mri_mux #(
                    .SEL_W (COIL_W),
                    .N_IN  (N_COIL),
                    .DW    (W)
                ) u_mux_i (
                    .data_in  (rx_i_flat),
                    .sel      (src_r),
                    .data_out (mux_i_u)
                );

                mri_mux #(
                    .SEL_W (COIL_W),
                    .N_IN  (N_COIL),
                    .DW    (W)
                ) u_mux_q (
                    .data_in  (rx_q_flat),
                    .sel      (src_r),
                    .data_out (mux_q_u)
                );

                always @(posedge clk) begin
                    if (rst) begin
                        s1_i <= {W{1'b0}};
                        s1_q <= {W{1'b0}};
                    end else begin
                        s1_i <= en_r ? $signed(mux_i_u) : $signed({W{1'b0}});
                        s1_q <= en_r ? $signed(mux_q_u) : $signed({W{1'b0}});
                    end
                end

                always @(posedge clk) begin
                    s1_si <= si_r;
                    s1_sq <= sq_r;
                end

                // Stage 2: signed W x W Roemer sensitivity multipliers
                wire signed [PROD_W-1:0] prod_i = s1_i * s1_si;
                wire signed [PROD_W-1:0] prod_q = s1_q * s1_sq;

                assign prod_i_bus[t*PROD_W +: PROD_W] = prod_i;
                assign prod_q_bus[t*PROD_W +: PROD_W] = prod_q;
            end

            // Stage 2: adder tree level 1 (N_TAP -> N_TAP/2 signed 13-bit partial sums)
            for (p = 0; p < N_S1; p = p + 1) begin : gen_s2_add
                wire signed [PROD_W-1:0] pi_a = $signed(prod_i_bus[(2*p  )*PROD_W +: PROD_W]);
                wire signed [PROD_W-1:0] pi_b = $signed(prod_i_bus[(2*p+1)*PROD_W +: PROD_W]);
                wire signed [PROD_W-1:0] pq_a = $signed(prod_q_bus[(2*p  )*PROD_W +: PROD_W]);
                wire signed [PROD_W-1:0] pq_b = $signed(prod_q_bus[(2*p+1)*PROD_W +: PROD_W]);

                reg signed [S1_W-1:0] s2_i_r;
                reg signed [S1_W-1:0] s2_q_r;

                always @(posedge clk) begin
                    s2_i_r <= $signed({pi_a[PROD_W-1], pi_a}) + $signed({pi_b[PROD_W-1], pi_b});
                    s2_q_r <= $signed({pq_a[PROD_W-1], pq_a}) + $signed({pq_b[PROD_W-1], pq_b});
                end

                assign s2_i_bus[p*S1_W +: S1_W] = s2_i_r;
                assign s2_q_bus[p*S1_W +: S1_W] = s2_q_r;
            end

            // Stage 3: combinational adder tree levels 2..TAP_W (N_S1 -> 1 signed 15-bit sum)
            wire [(TREE_LVLS+1)*TREE_STRIDE-1:0] tree_i;
            wire [(TREE_LVLS+1)*TREE_STRIDE-1:0] tree_q;

            for (p = 0; p < N_S1; p = p + 1) begin : gen_tree_in
                assign tree_i[p*SUM_W +: S1_W] = s2_i_bus[p*S1_W +: S1_W];
                assign tree_q[p*SUM_W +: S1_W] = s2_q_bus[p*S1_W +: S1_W];
                if (SUM_W > S1_W) begin : gen_in_pad
                    assign tree_i[p*SUM_W + S1_W +: (SUM_W - S1_W)] = {(SUM_W - S1_W){1'b0}};
                    assign tree_q[p*SUM_W + S1_W +: (SUM_W - S1_W)] = {(SUM_W - S1_W){1'b0}};
                end
            end

            for (lv = 0; lv < TREE_LVLS; lv = lv + 1) begin : gen_tree_lvl
                localparam CNT   = N_S1 >> (lv + 1);
                localparam CUR_W = S1_W + lv;
                localparam NXT_W = S1_W + lv + 1;

                for (j = 0; j < CNT; j = j + 1) begin : gen_tree_add
                    wire signed [CUR_W-1:0] ia = $signed(tree_i[lv*TREE_STRIDE + (2*j  )*SUM_W +: CUR_W]);
                    wire signed [CUR_W-1:0] ib = $signed(tree_i[lv*TREE_STRIDE + (2*j+1)*SUM_W +: CUR_W]);
                    wire signed [CUR_W-1:0] qa = $signed(tree_q[lv*TREE_STRIDE + (2*j  )*SUM_W +: CUR_W]);
                    wire signed [CUR_W-1:0] qb = $signed(tree_q[lv*TREE_STRIDE + (2*j+1)*SUM_W +: CUR_W]);

                    wire signed [NXT_W-1:0] isum = $signed({ia[CUR_W-1], ia}) + $signed({ib[CUR_W-1], ib});
                    wire signed [NXT_W-1:0] qsum = $signed({qa[CUR_W-1], qa}) + $signed({qb[CUR_W-1], qb});

                    assign tree_i[(lv+1)*TREE_STRIDE + j*SUM_W +: NXT_W] = isum;
                    assign tree_q[(lv+1)*TREE_STRIDE + j*SUM_W +: NXT_W] = qsum;

                    if (SUM_W > NXT_W) begin : gen_hi_pad
                        assign tree_i[(lv+1)*TREE_STRIDE + j*SUM_W + NXT_W +: (SUM_W - NXT_W)] = {(SUM_W - NXT_W){1'b0}};
                        assign tree_q[(lv+1)*TREE_STRIDE + j*SUM_W + NXT_W +: (SUM_W - NXT_W)] = {(SUM_W - NXT_W){1'b0}};
                    end
                end

                if (N_S1 > CNT) begin : gen_slot_pad
                    assign tree_i[(lv+1)*TREE_STRIDE + CNT*SUM_W +: (N_S1 - CNT)*SUM_W] = {((N_S1 - CNT)*SUM_W){1'b0}};
                    assign tree_q[(lv+1)*TREE_STRIDE + CNT*SUM_W +: (N_S1 - CNT)*SUM_W] = {((N_S1 - CNT)*SUM_W){1'b0}};
                end
            end

            wire signed [SUM_W-1:0] sum_i = $signed(tree_i[TREE_LVLS*TREE_STRIDE +: SUM_W]);
            wire signed [SUM_W-1:0] sum_q = $signed(tree_q[TREE_LVLS*TREE_STRIDE +: SUM_W]);

            // Signed saturation to OUT_W bits and clip detection
            wire ovf_pos_i = (~sum_i[SUM_W-1]) & (|sum_i[SUM_W-2:OUT_W-1]);
            wire ovf_neg_i =   sum_i[SUM_W-1]  & (~(&sum_i[SUM_W-2:OUT_W-1]));
            wire ovf_pos_q = (~sum_q[SUM_W-1]) & (|sum_q[SUM_W-2:OUT_W-1]);
            wire ovf_neg_q =   sum_q[SUM_W-1]  & (~(&sum_q[SUM_W-2:OUT_W-1]));

            wire vc_clip_d = ovf_pos_i | ovf_neg_i | ovf_pos_q | ovf_neg_q;

            wire signed [OUT_W-1:0] vc_i_d = ovf_pos_i ? MAX_OUT :
                                             ovf_neg_i ? MIN_OUT :
                                                         $signed(sum_i[OUT_W-1:0]);
            wire signed [OUT_W-1:0] vc_q_d = ovf_pos_q ? MAX_OUT :
                                             ovf_neg_q ? MIN_OUT :
                                                         $signed(sum_q[OUT_W-1:0]);

            // L1 magnitude envelope |vc_i| + |vc_q| (unsigned (OUT_W+1)-bit, range [0, 2^OUT_W])
            wire [OUT_W-1:0]  vc_i_u   = vc_i_d;
            wire [OUT_W-1:0]  vc_q_u   = vc_q_d;
            wire [OUT_W-1:0]  vc_i_neg = {OUT_W{1'b0}} - vc_i_u;
            wire [OUT_W-1:0]  vc_q_neg = {OUT_W{1'b0}} - vc_q_u;
            wire [OUT_W-1:0]  abs_i    = sum_i[SUM_W-1] ? vc_i_neg : vc_i_u;
            wire [OUT_W-1:0]  abs_q    = sum_q[SUM_W-1] ? vc_q_neg : vc_q_u;
            wire [PEAK_W-1:0] env_d    = {1'b0, abs_i} + {1'b0, abs_q};

            reg signed [OUT_W-1:0] vc_i_r;
            reg signed [OUT_W-1:0] vc_q_r;
            reg [PEAK_W-1:0]       vc_peak_r;
            reg                    vc_clip_r;

            wire env_gt = (env_d > vc_peak_r);

            always @(posedge clk) begin
                if (rst) begin
                    vc_i_r    <= {OUT_W{1'b0}};
                    vc_q_r    <= {OUT_W{1'b0}};
                    vc_clip_r <= 1'b0;
                    vc_peak_r <= {PEAK_W{1'b0}};
                end else begin
                    if (v_s2) begin
                        vc_i_r    <= vc_i_d;
                        vc_q_r    <= vc_q_d;
                        vc_clip_r <= vc_clip_d;
                    end
                    if (peak_clear) begin
                        vc_peak_r <= v_s2 ? env_d : {PEAK_W{1'b0}};
                    end else if (v_s2 && env_gt) begin
                        vc_peak_r <= env_d;
                    end
                end
            end

            assign vc_i_flat[v*OUT_W +: OUT_W]     = vc_i_r;
            assign vc_q_flat[v*OUT_W +: OUT_W]     = vc_q_r;
            assign vc_peak_flat[v*PEAK_W +: PEAK_W] = vc_peak_r;
            assign vc_clip_flat[v]                 = vc_clip_r;
            assign vc_clip_d_vec[v]                = vc_clip_d;
        end
    endgenerate

    // Global clip flag (registered alongside virtual-coil commit and out_valid)
    always @(posedge clk) begin
        if (rst) begin
            any_clip <= 1'b0;
        end else if (v_s2) begin
            any_clip <= |vc_clip_d_vec;
        end
    end

    // -------------------------------------------------------------------------
    // Narrow registered virtual-coil readout multiplexers
    // -------------------------------------------------------------------------
    wire [OUT_W-1:0]  rd_i_mux;
    wire [OUT_W-1:0]  rd_q_mux;
    wire [PEAK_W-1:0] rd_peak_mux;
    wire              rd_clip_mux;

    mri_mux #(
        .SEL_W (VCOIL_W),
        .N_IN  (N_VCOIL),
        .DW    (OUT_W)
    ) u_rd_i_mux (
        .data_in  (vc_i_flat),
        .sel      (rd_vcoil),
        .data_out (rd_i_mux)
    );

    mri_mux #(
        .SEL_W (VCOIL_W),
        .N_IN  (N_VCOIL),
        .DW    (OUT_W)
    ) u_rd_q_mux (
        .data_in  (vc_q_flat),
        .sel      (rd_vcoil),
        .data_out (rd_q_mux)
    );

    mri_mux #(
        .SEL_W (VCOIL_W),
        .N_IN  (N_VCOIL),
        .DW    (PEAK_W)
    ) u_rd_peak_mux (
        .data_in  (vc_peak_flat),
        .sel      (rd_vcoil),
        .data_out (rd_peak_mux)
    );

    mri_mux #(
        .SEL_W (VCOIL_W),
        .N_IN  (N_VCOIL),
        .DW    (1)
    ) u_rd_clip_mux (
        .data_in  (vc_clip_flat),
        .sel      (rd_vcoil),
        .data_out (rd_clip_mux)
    );

    always @(posedge clk) begin
        if (rst) begin
            rd_vc_i    <= {OUT_W{1'b0}};
            rd_vc_q    <= {OUT_W{1'b0}};
            rd_vc_peak <= {PEAK_W{1'b0}};
            rd_vc_clip <= 1'b0;
        end else begin
            rd_vc_i    <= $signed(rd_i_mux);
            rd_vc_q    <= $signed(rd_q_mux);
            rd_vc_peak <= rd_peak_mux;
            rd_vc_clip <= rd_clip_mux;
        end
    end

endmodule
