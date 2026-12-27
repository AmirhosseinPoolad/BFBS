// 32-input x 16-bus digital mixing console non-blocking crosspoint routing and
// fader gain matrix with 16 programmable sends per bus (256 signed 8x6 fader
// multipliers), 3-stage pipelined bus summing trees, signed saturation with
// clip detection, and per-bus running absolute-value peak metering.

module audio_mux #(
    parameter N_IN  = 32,
    parameter SEL_W = 5,
    parameter W     = 8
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

module audio_add_tree #(
    parameter N_IN = 4,
    parameter LVLS = 2,
    parameter IN_W = 14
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

module audio_mix_matrix #(
    parameter N_IN   = 32,
    parameter IN_W   = 5,
    parameter N_BUS  = 16,
    parameter BUS_W  = 4,
    parameter N_SEND = 16,
    parameter SEND_W = 4,
    parameter AUD_W  = 8,
    parameter GAIN_W = 6,
    parameter OUT_W  = 12
) (
    input  wire              clk,
    input  wire              rst,
    // Narrow input PCM channel load port
    input  wire              in_we,
    input  wire [IN_W-1:0]   in_ch_idx,
    input  wire [AUD_W-1:0]  in_pcm,
    // Evaluate one audio sample frame across all buses in parallel
    input  wire              sample_strobe,
    // Narrow crosspoint configuration port
    input  wire              cfg_we,
    input  wire [BUS_W-1:0]  cfg_bus,
    input  wire [SEND_W-1:0] cfg_send,
    input  wire [IN_W-1:0]   cfg_src,
    input  wire [GAIN_W-1:0] cfg_gain,
    input  wire              cfg_mute,
    // Peak meter clear (resets all bus peak meters)
    input  wire              peak_clear,
    // Narrow registered bus readout port
    input  wire [BUS_W-1:0]  rd_bus,
    output reg  [OUT_W-1:0]  rd_bus_out,
    output reg  [OUT_W-1:0]  rd_bus_peak,
    output reg               rd_bus_clip,
    output wire              any_clip,
    output reg               out_valid
);
    localparam integer PROD_W = AUD_W + GAIN_W;        // 14-bit signed product
    localparam integer S2_W   = PROD_W + 2;            // 16-bit signed partial sum
    localparam integer SUM_W  = PROD_W + SEND_W;       // 18-bit signed bus sum
    localparam integer N_GRP  = N_SEND >> 2;           // 4 partial sums per bus
    localparam integer RD_W   = (2 * OUT_W) + 1;       // bus_out + bus_peak + clip

    localparam [OUT_W-1:0] SAT_POS     = {1'b0, {(OUT_W-1){1'b1}}}; // +2047
    localparam [OUT_W-1:0] SAT_NEG     = {1'b1, {(OUT_W-1){1'b0}}}; // -2048
    localparam [OUT_W-1:0] ABS_POS_MAX = {1'b0, {(OUT_W-1){1'b1}}}; // 2047
    localparam [OUT_W-1:0] ABS_NEG_MAX = {1'b1, {(OUT_W-1){1'b0}}}; // 2048

    // Pipeline valid shift register (3-stage datapath)
    reg valid_s1;
    reg valid_s2;

    always @(posedge clk) begin
        if (rst) begin
            valid_s1  <= 1'b0;
            valid_s2  <= 1'b0;
            out_valid <= 1'b0;
        end else begin
            valid_s1  <= sample_strobe;
            valid_s2  <= valid_s1;
            out_valid <= valid_s2;
        end
    end

    // Input audio channel registers (scalar regs via generate, no memory inference)
    wire [N_IN*AUD_W-1:0] in_bus;

    genvar i, b, s, g;
    generate
        for (i = 0; i < N_IN; i = i + 1) begin : gen_in
            localparam [IN_W-1:0] IN_IDX = i;
            reg [AUD_W-1:0] in_reg;

            always @(posedge clk) begin
                if (rst) begin
                    in_reg <= {AUD_W{1'b0}};
                end else if (in_we && (in_ch_idx == IN_IDX)) begin
                    in_reg <= in_pcm;
                end
            end

            assign in_bus[i*AUD_W +: AUD_W] = in_reg;
        end
    endgenerate

    // Per-bus crosspoint routing, fader multiplication, summing, saturation, metering
    wire [N_BUS*RD_W-1:0] rd_bus_flat;
    wire [N_BUS-1:0]      bus_clip_flat;

    generate
        for (b = 0; b < N_BUS; b = b + 1) begin : gen_bus
            localparam [BUS_W-1:0] BUS_IDX = b;

            wire [N_SEND*PROD_W-1:0] prod_bus;
            wire [N_GRP*S2_W-1:0]    s2_bus;

            // Stage 1: Crosspoint 32:1 mux + mute gating + pipeline registers
            // Stage 2 (front): Signed 8x6 fader gain multiplication
            for (s = 0; s < N_SEND; s = s + 1) begin : gen_send
                localparam [SEND_W-1:0] SEND_IDX = s;

                reg  [IN_W-1:0]          src_sel;
                reg  signed [GAIN_W-1:0] gain_cfg;
                reg                      mute_cfg;

                wire                     cfg_hit;
                wire [AUD_W-1:0]         mux_sample;
                reg  signed [AUD_W-1:0]  sel_sample_s1;
                reg  signed [GAIN_W-1:0] gain_s1;
                wire signed [PROD_W-1:0] prod;

                assign cfg_hit = cfg_we && (cfg_bus == BUS_IDX) && (cfg_send == SEND_IDX);

                always @(posedge clk) begin
                    if (rst) begin
                        src_sel  <= {IN_W{1'b0}};
                        gain_cfg <= {GAIN_W{1'b0}};
                        mute_cfg <= 1'b1;
                    end else if (cfg_hit) begin
                        src_sel  <= cfg_src;
                        gain_cfg <= cfg_gain;
                        mute_cfg <= cfg_mute;
                    end
                end

                audio_mux #(
                    .N_IN  (N_IN),
                    .SEL_W (IN_W),
                    .W     (AUD_W)
                ) u_xpt_mux (
                    .din (in_bus),
                    .sel (src_sel),
                    .dout(mux_sample)
                );

                always @(posedge clk) begin
                    if (rst) begin
                        sel_sample_s1 <= {AUD_W{1'b0}};
                        gain_s1       <= {GAIN_W{1'b0}};
                    end else begin
                        sel_sample_s1 <= mute_cfg ? {AUD_W{1'b0}} : mux_sample;
                        gain_s1       <= gain_cfg;
                    end
                end

                assign prod = sel_sample_s1 * gain_s1;
                assign prod_bus[s*PROD_W +: PROD_W] = prod;
            end

            // Stage 2 (back): Adder tree levels 1-2 (16 -> 4 partial sums) registered
            for (g = 0; g < N_GRP; g = g + 1) begin : gen_grp
                wire signed [S2_W-1:0] sum_l2_comb;
                reg  signed [S2_W-1:0] sum_l2_reg;

                audio_add_tree #(
                    .N_IN (4),
                    .LVLS (2),
                    .IN_W (PROD_W)
                ) u_s2_tree (
                    .din (prod_bus[g*4*PROD_W +: 4*PROD_W]),
                    .dout(sum_l2_comb)
                );

                always @(posedge clk) begin
                    if (rst) begin
                        sum_l2_reg <= {S2_W{1'b0}};
                    end else begin
                        sum_l2_reg <= sum_l2_comb;
                    end
                end

                assign s2_bus[g*S2_W +: S2_W] = sum_l2_reg;
            end

            // Stage 3: Adder tree levels 3-4 (4 -> 1 final 18-bit signed bus sum)
            wire signed [SUM_W-1:0] sum_s3;

            if (SEND_W > 2) begin : gen_s3_tree
                audio_add_tree #(
                    .N_IN (N_GRP),
                    .LVLS (SEND_W - 2),
                    .IN_W (S2_W)
                ) u_s3_tree (
                    .din (s2_bus),
                    .dout(sum_s3)
                );
            end else begin : gen_s3_direct
                assign sum_s3 = s2_bus[SUM_W-1:0];
            end

            // Signed saturation to OUT_W bits + clip detection + peak metering
            wire             ovf_pos;
            wire             ovf_neg;
            wire             clip_next;
            wire [OUT_W-1:0] sat_val;
            wire [OUT_W-1:0] neg_low;
            wire [OUT_W-1:0] abs_val;

            reg  [OUT_W-1:0] bus_out_reg;
            reg  [OUT_W-1:0] bus_peak_reg;
            reg              bus_clip_reg;

            assign ovf_pos   = ~sum_s3[SUM_W-1] && (|sum_s3[SUM_W-2:OUT_W-1]);
            assign ovf_neg   =  sum_s3[SUM_W-1] && ~(&sum_s3[SUM_W-2:OUT_W-1]);
            assign clip_next = ovf_pos | ovf_neg;

            assign sat_val = ovf_pos ? SAT_POS
                           : (ovf_neg ? SAT_NEG : sum_s3[OUT_W-1:0]);

            assign neg_low = {OUT_W{1'b0}} - sum_s3[OUT_W-1:0];
            assign abs_val = ovf_pos ? ABS_POS_MAX
                           : (ovf_neg ? ABS_NEG_MAX
                           : (sum_s3[SUM_W-1] ? neg_low : sum_s3[OUT_W-1:0]));

            always @(posedge clk) begin
                if (rst) begin
                    bus_out_reg  <= {OUT_W{1'b0}};
                    bus_clip_reg <= 1'b0;
                end else if (valid_s2) begin
                    bus_out_reg  <= sat_val;
                    bus_clip_reg <= clip_next;
                end
            end

            always @(posedge clk) begin
                if (rst) begin
                    bus_peak_reg <= {OUT_W{1'b0}};
                end else if (peak_clear) begin
                    bus_peak_reg <= valid_s2 ? abs_val : {OUT_W{1'b0}};
                end else if (valid_s2 && (abs_val > bus_peak_reg)) begin
                    bus_peak_reg <= abs_val;
                end
            end

            assign rd_bus_flat[b*RD_W +: RD_W] = {bus_out_reg, bus_peak_reg, bus_clip_reg};
            assign bus_clip_flat[b]            = bus_clip_reg;
        end
    endgenerate

    // Registered narrow readout mux + global clip indicator
    wire [RD_W-1:0] rd_mux_out;

    audio_mux #(
        .N_IN  (N_BUS),
        .SEL_W (BUS_W),
        .W     (RD_W)
    ) u_rd_mux (
        .din (rd_bus_flat),
        .sel (rd_bus),
        .dout(rd_mux_out)
    );

    always @(posedge clk) begin
        if (rst) begin
            rd_bus_out  <= {OUT_W{1'b0}};
            rd_bus_peak <= {OUT_W{1'b0}};
            rd_bus_clip <= 1'b0;
        end else begin
            rd_bus_out  <= rd_mux_out[OUT_W+1 +: OUT_W];
            rd_bus_peak <= rd_mux_out[1       +: OUT_W];
            rd_bus_clip <= rd_mux_out[0];
        end
    end

    assign any_clip = |bus_clip_flat;
endmodule
