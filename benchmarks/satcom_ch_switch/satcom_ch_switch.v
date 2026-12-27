// High-Throughput Satellite (HTS) digital transparent processor (DTP)
// 32-uplink x 16-downlink-beam sub-channel crosspoint switch and complex I/Q
// amplitude equalizer (128 crosspoints, 256 signed 6x6 gain multipliers,
// 3-stage pipelined beam combiners, signed 10-bit saturation with clip
// detection, and running power envelope peak metering).

module satcom_mux #(
    parameter N_IN  = 32,
    parameter SEL_W = 5,
    parameter W     = 12
) (
    input  wire [N_IN*W-1:0] din,
    input  wire [SEL_W-1:0]  sel,
    output wire [W-1:0]      dout
);
    wire [N_IN*W-1:0] stage [0:SEL_W];
    assign stage[0] = din;

    genvar s, k;
    generate
        for (s = 0; s < SEL_W; s = s + 1) begin : gen_lvl
            localparam integer CNT = N_IN >> (s + 1);
            for (k = 0; k < CNT; k = k + 1) begin : gen_m
                assign stage[s+1][k*W +: W] = sel[s]
                    ? stage[s][(2*k + 1)*W +: W]
                    : stage[s][(2*k)*W     +: W];
            end
            if (CNT * W < N_IN * W) begin : gen_pad
                assign stage[s+1][N_IN*W-1 : CNT*W] = {(N_IN - CNT)*W{1'b0}};
            end
        end
    endgenerate

    assign dout = stage[SEL_W][W-1:0];
endmodule

module satcom_add_tree #(
    parameter N_IN = 4,
    parameter LVLS = 2,
    parameter IN_W = 13
) (
    input  wire [N_IN*IN_W-1:0]        din,
    output wire signed [IN_W+LVLS-1:0] dout
);
    localparam integer OUT_W = IN_W + LVLS;
    wire [N_IN*OUT_W-1:0] stage [0:LVLS];

    genvar i, s, k;
    generate
        for (i = 0; i < N_IN; i = i + 1) begin : gen_init
            assign stage[0][i*OUT_W +: OUT_W] =
                {{LVLS{din[(i+1)*IN_W-1]}}, din[i*IN_W +: IN_W]};
        end

        for (s = 0; s < LVLS; s = s + 1) begin : gen_lvl
            localparam integer CNT = N_IN >> (s + 1);
            localparam integer SW  = IN_W + s;
            for (k = 0; k < CNT; k = k + 1) begin : gen_a
                wire signed [SW-1:0] lhs;
                wire signed [SW-1:0] rhs;
                wire signed [SW:0]   sum;
                assign lhs = stage[s][(2*k)*OUT_W     +: SW];
                assign rhs = stage[s][(2*k + 1)*OUT_W +: SW];
                assign sum = lhs + rhs;
                if (SW + 1 < OUT_W) begin : gen_sext
                    assign stage[s+1][k*OUT_W +: OUT_W] =
                        {{(OUT_W - SW - 1){sum[SW]}}, sum};
                end else begin : gen_exact
                    assign stage[s+1][k*OUT_W +: OUT_W] = sum;
                end
            end
            if (CNT * OUT_W < N_IN * OUT_W) begin : gen_pad
                assign stage[s+1][N_IN*OUT_W-1 : CNT*OUT_W] =
                    {(N_IN - CNT)*OUT_W{1'b0}};
            end
        end
    endgenerate

    assign dout = stage[LVLS][OUT_W-1:0];
endmodule

module satcom_ch_switch #(
    parameter N_UP   = 32,
    parameter UP_W   = 5,
    parameter N_BEAM = 16,
    parameter BEAM_W = 4,
    parameter N_SUB  = 8,
    parameter SUB_W  = 3,
    parameter W      = 6,
    parameter OUT_W  = 10
) (
    input  wire              clk,
    input  wire              rst,
    // Narrow uplink complex I/Q sub-channel load port
    input  wire              up_we,
    input  wire [UP_W-1:0]   up_idx,
    input  wire [W-1:0]      up_i_in,
    input  wire [W-1:0]      up_q_in,
    // Evaluate one frame across all downlink beams in parallel
    input  wire              frame_strobe,
    // Narrow crosspoint & complex equalizer configuration port
    input  wire              cfg_we,
    input  wire [BEAM_W-1:0] cfg_beam,
    input  wire [SUB_W-1:0]  cfg_sub,
    input  wire [UP_W-1:0]   cfg_src,
    input  wire [W-1:0]      cfg_gi,
    input  wire [W-1:0]      cfg_gq,
    input  wire              cfg_en,
    // Clear running power envelope peak registers across all beams
    input  wire              peak_clear,
    // Narrow registered downlink beam readout port
    input  wire [BEAM_W-1:0] rd_beam,
    output reg  [OUT_W-1:0]  rd_beam_i,
    output reg  [OUT_W-1:0]  rd_beam_q,
    output reg  [OUT_W:0]    rd_beam_peak,
    output reg               rd_beam_clip,
    output wire              any_clip,
    output reg               out_valid
);
    localparam integer PROD_W = 2 * W;                 // 12-bit signed product
    localparam integer S2_W   = PROD_W + 1;            // 13-bit signed level-1 partial sum
    localparam integer SUM_W  = PROD_W + SUB_W;        // 15-bit signed beam sum
    localparam integer N_GRP  = N_SUB >> 1;            // 4 level-1 partial sums per beam
    localparam integer PEAK_W = OUT_W + 1;             // 11-bit unsigned envelope peak (0..1024)
    localparam integer RD_W   = (2 * OUT_W) + PEAK_W + 1;

    localparam [OUT_W-1:0] SAT_POS     = {1'b0, {(OUT_W-1){1'b1}}}; // +511
    localparam [OUT_W-1:0] SAT_NEG     = {1'b1, {(OUT_W-1){1'b0}}}; // -512
    localparam [OUT_W-1:0] ABS_POS_MAX = {1'b0, {(OUT_W-1){1'b1}}}; // 511
    localparam [OUT_W-1:0] ABS_NEG_MAX = {1'b1, {(OUT_W-1){1'b0}}}; // 512

    // 3-stage pipeline valid tracker
    reg valid_s1;
    reg valid_s2;

    always @(posedge clk) begin
        if (rst) begin
            valid_s1  <= 1'b0;
            valid_s2  <= 1'b0;
            out_valid <= 1'b0;
        end else begin
            valid_s1  <= frame_strobe;
            valid_s2  <= valid_s1;
            out_valid <= valid_s2;
        end
    end

    // 32 uplink complex I/Q registers (scalar regs via generate, no memory inference)
    wire [N_UP*2*W-1:0] up_iq_bus;

    genvar u, b, s, g;
    generate
        for (u = 0; u < N_UP; u = u + 1) begin : gen_up
            localparam [UP_W-1:0] UP_IDX = u;
            reg [W-1:0] up_i_reg;
            reg [W-1:0] up_q_reg;

            always @(posedge clk) begin
                if (rst) begin
                    up_i_reg <= {W{1'b0}};
                    up_q_reg <= {W{1'b0}};
                end else if (up_we && (up_idx == UP_IDX)) begin
                    up_i_reg <= up_i_in;
                    up_q_reg <= up_q_in;
                end
            end

            assign up_iq_bus[u*2*W +: 2*W] = {up_i_reg, up_q_reg};
        end
    endgenerate

    // Per-beam crosspoint switching, I/Q equalization, summing, saturation, peak tracking
    wire [N_BEAM*RD_W-1:0] rd_beam_flat;
    wire [N_BEAM-1:0]      beam_clip_flat;

    generate
        for (b = 0; b < N_BEAM; b = b + 1) begin : gen_beam
            localparam [BEAM_W-1:0] BEAM_IDX = b;

            wire [N_SUB*PROD_W-1:0] pi_bus;
            wire [N_SUB*PROD_W-1:0] pq_bus;
            wire [N_GRP*S2_W-1:0]   s2_i_bus;
            wire [N_GRP*S2_W-1:0]   s2_q_bus;

            // Stage 1: 32:1 complex crosspoint mux + enable gating + pipeline regs
            // Stage 2 (front): 256 signed 6x6 I/Q amplitude equalizer multipliers
            for (s = 0; s < N_SUB; s = s + 1) begin : gen_sub
                localparam [SUB_W-1:0] SUB_IDX = s;

                reg  [UP_W-1:0]          src_sel;
                reg  signed [W-1:0]      eq_gain_i;
                reg  signed [W-1:0]      eq_gain_q;
                reg                      en_cfg;

                wire                     cfg_hit;
                wire [2*W-1:0]           mux_iq;
                wire [W-1:0]             mux_i;
                wire [W-1:0]             mux_q;

                reg  signed [W-1:0]      sel_i_s1;
                reg  signed [W-1:0]      sel_q_s1;
                reg  signed [W-1:0]      gi_s1;
                reg  signed [W-1:0]      gq_s1;

                wire signed [PROD_W-1:0] pi;
                wire signed [PROD_W-1:0] pq;

                assign cfg_hit = cfg_we && (cfg_beam == BEAM_IDX) && (cfg_sub == SUB_IDX);

                always @(posedge clk) begin
                    if (rst) begin
                        src_sel   <= {UP_W{1'b0}};
                        eq_gain_i <= {W{1'b0}};
                        eq_gain_q <= {W{1'b0}};
                        en_cfg    <= 1'b0;
                    end else if (cfg_hit) begin
                        src_sel   <= cfg_src;
                        eq_gain_i <= cfg_gi;
                        eq_gain_q <= cfg_gq;
                        en_cfg    <= cfg_en;
                    end
                end

                satcom_mux #(
                    .N_IN  (N_UP),
                    .SEL_W (UP_W),
                    .W     (2 * W)
                ) u_xpt_mux (
                    .din (up_iq_bus),
                    .sel (src_sel),
                    .dout(mux_iq)
                );

                assign mux_i = mux_iq[2*W-1 : W];
                assign mux_q = mux_iq[W-1   : 0];

                always @(posedge clk) begin
                    if (rst) begin
                        sel_i_s1 <= {W{1'b0}};
                        sel_q_s1 <= {W{1'b0}};
                        gi_s1    <= {W{1'b0}};
                        gq_s1    <= {W{1'b0}};
                    end else begin
                        sel_i_s1 <= en_cfg ? mux_i : {W{1'b0}};
                        sel_q_s1 <= en_cfg ? mux_q : {W{1'b0}};
                        gi_s1    <= eq_gain_i;
                        gq_s1    <= eq_gain_q;
                    end
                end

                assign pi = sel_i_s1 * gi_s1;
                assign pq = sel_q_s1 * gq_s1;

                assign pi_bus[s*PROD_W +: PROD_W] = pi;
                assign pq_bus[s*PROD_W +: PROD_W] = pq;
            end

            // Stage 2 (back): Adder tree level 1 (8 -> 4 partial sums for I and Q) registered
            for (g = 0; g < N_GRP; g = g + 1) begin : gen_grp
                wire signed [S2_W-1:0] sum_l1_i_comb;
                wire signed [S2_W-1:0] sum_l1_q_comb;
                reg  signed [S2_W-1:0] sum_l1_i_reg;
                reg  signed [S2_W-1:0] sum_l1_q_reg;

                satcom_add_tree #(
                    .N_IN (2),
                    .LVLS (1),
                    .IN_W (PROD_W)
                ) u_s2_tree_i (
                    .din (pi_bus[g*2*PROD_W +: 2*PROD_W]),
                    .dout(sum_l1_i_comb)
                );

                satcom_add_tree #(
                    .N_IN (2),
                    .LVLS (1),
                    .IN_W (PROD_W)
                ) u_s2_tree_q (
                    .din (pq_bus[g*2*PROD_W +: 2*PROD_W]),
                    .dout(sum_l1_q_comb)
                );

                always @(posedge clk) begin
                    if (rst) begin
                        sum_l1_i_reg <= {S2_W{1'b0}};
                        sum_l1_q_reg <= {S2_W{1'b0}};
                    end else begin
                        sum_l1_i_reg <= sum_l1_i_comb;
                        sum_l1_q_reg <= sum_l1_q_comb;
                    end
                end

                assign s2_i_bus[g*S2_W +: S2_W] = sum_l1_i_reg;
                assign s2_q_bus[g*S2_W +: S2_W] = sum_l1_q_reg;
            end

            // Stage 3: Adder tree levels 2-3 (4 -> 1 final 15-bit signed beam sum for I and Q)
            wire signed [SUM_W-1:0] sum_i_s3;
            wire signed [SUM_W-1:0] sum_q_s3;

            if (SUB_W > 1) begin : gen_s3_tree
                satcom_add_tree #(
                    .N_IN (N_GRP),
                    .LVLS (SUB_W - 1),
                    .IN_W (S2_W)
                ) u_s3_tree_i (
                    .din (s2_i_bus),
                    .dout(sum_i_s3)
                );

                satcom_add_tree #(
                    .N_IN (N_GRP),
                    .LVLS (SUB_W - 1),
                    .IN_W (S2_W)
                ) u_s3_tree_q (
                    .din (s2_q_bus),
                    .dout(sum_q_s3)
                );
            end else begin : gen_s3_direct
                assign sum_i_s3 = s2_i_bus[SUM_W-1:0];
                assign sum_q_s3 = s2_q_bus[SUM_W-1:0];
            end

            // Signed saturation to OUT_W-bit downlink (beam_i, beam_q) + clip flag
            wire              ovf_pos_i;
            wire              ovf_neg_i;
            wire              ovf_pos_q;
            wire              ovf_neg_q;
            wire              clip_next;
            wire [OUT_W-1:0]  sat_i;
            wire [OUT_W-1:0]  sat_q;

            // Power envelope peak: |beam_i| + |beam_q| (unsigned PEAK_W bits)
            wire [OUT_W-1:0]  neg_low_i;
            wire [OUT_W-1:0]  neg_low_q;
            wire [OUT_W-1:0]  abs_i;
            wire [OUT_W-1:0]  abs_q;
            wire [PEAK_W-1:0] env_next;

            reg  [OUT_W-1:0]  beam_i_reg;
            reg  [OUT_W-1:0]  beam_q_reg;
            reg  [PEAK_W-1:0] beam_peak_reg;
            reg               beam_clip_reg;

            assign ovf_pos_i = ~sum_i_s3[SUM_W-1] && (|sum_i_s3[SUM_W-2:OUT_W-1]);
            assign ovf_neg_i =  sum_i_s3[SUM_W-1] && ~(&sum_i_s3[SUM_W-2:OUT_W-1]);
            assign ovf_pos_q = ~sum_q_s3[SUM_W-1] && (|sum_q_s3[SUM_W-2:OUT_W-1]);
            assign ovf_neg_q =  sum_q_s3[SUM_W-1] && ~(&sum_q_s3[SUM_W-2:OUT_W-1]);
            assign clip_next = ovf_pos_i | ovf_neg_i | ovf_pos_q | ovf_neg_q;

            assign sat_i = ovf_pos_i ? SAT_POS
                         : (ovf_neg_i ? SAT_NEG : sum_i_s3[OUT_W-1:0]);
            assign sat_q = ovf_pos_q ? SAT_POS
                         : (ovf_neg_q ? SAT_NEG : sum_q_s3[OUT_W-1:0]);

            assign neg_low_i = {OUT_W{1'b0}} - sum_i_s3[OUT_W-1:0];
            assign neg_low_q = {OUT_W{1'b0}} - sum_q_s3[OUT_W-1:0];

            assign abs_i = ovf_pos_i ? ABS_POS_MAX
                         : (ovf_neg_i ? ABS_NEG_MAX
                         : (sum_i_s3[SUM_W-1] ? neg_low_i : sum_i_s3[OUT_W-1:0]));
            assign abs_q = ovf_pos_q ? ABS_POS_MAX
                         : (ovf_neg_q ? ABS_NEG_MAX
                         : (sum_q_s3[SUM_W-1] ? neg_low_q : sum_q_s3[OUT_W-1:0]));

            assign env_next = {1'b0, abs_i} + {1'b0, abs_q};

            always @(posedge clk) begin
                if (rst) begin
                    beam_i_reg    <= {OUT_W{1'b0}};
                    beam_q_reg    <= {OUT_W{1'b0}};
                    beam_clip_reg <= 1'b0;
                end else if (valid_s2) begin
                    beam_i_reg    <= sat_i;
                    beam_q_reg    <= sat_q;
                    beam_clip_reg <= clip_next;
                end
            end

            always @(posedge clk) begin
                if (rst) begin
                    beam_peak_reg <= {PEAK_W{1'b0}};
                end else if (peak_clear) begin
                    beam_peak_reg <= valid_s2 ? env_next : {PEAK_W{1'b0}};
                end else if (valid_s2 && (env_next > beam_peak_reg)) begin
                    beam_peak_reg <= env_next;
                end
            end

            assign rd_beam_flat[b*RD_W +: RD_W] =
                {beam_i_reg, beam_q_reg, beam_peak_reg, beam_clip_reg};
            assign beam_clip_flat[b] = beam_clip_reg;
        end
    endgenerate

    // Registered narrow beam readout mux + global clip flag
    wire [RD_W-1:0] rd_mux_out;

    satcom_mux #(
        .N_IN  (N_BEAM),
        .SEL_W (BEAM_W),
        .W     (RD_W)
    ) u_rd_mux (
        .din (rd_beam_flat),
        .sel (rd_beam),
        .dout(rd_mux_out)
    );

    always @(posedge clk) begin
        if (rst) begin
            rd_beam_i    <= {OUT_W{1'b0}};
            rd_beam_q    <= {OUT_W{1'b0}};
            rd_beam_peak <= {PEAK_W{1'b0}};
            rd_beam_clip <= 1'b0;
        end else begin
            rd_beam_i    <= rd_mux_out[OUT_W + PEAK_W + 1 +: OUT_W];
            rd_beam_q    <= rd_mux_out[PEAK_W + 1         +: OUT_W];
            rd_beam_peak <= rd_mux_out[1                  +: PEAK_W];
            rd_beam_clip <= rd_mux_out[0];
        end
    end

    assign any_clip = |beam_clip_flat;
endmodule
