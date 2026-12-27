// 16-channel DMX512/sACN theatrical lighting cue-scene crossfade and dimmer matrix.
// Routes 16 broadcast Cue-A and 16 broadcast Cue-B channels through per-fixture
// crosspoint muxes to 16 fixture outputs, applies dual 6x6 crossfade multipliers,
// saturating blend, per-fixture dimmer ceiling (topset), grand-master ceiling,
// and blackout gating.

module dmx_light_matrix #(
    parameter N_CH = 16,
    parameter CH_W = 4,
    parameter W    = 6
) (
    input  wire            clk,
    input  wire            rst_n,

    // Narrow host load port for broadcast Cue-A (bank 0) and Cue-B (bank 1) channels
    input  wire            cue_we,
    input  wire            cue_bank,
    input  wire [CH_W-1:0] cue_idx,
    input  wire [W-1:0]    cue_val,

    // Global crossfade, grand-master ceiling, and blackout control
    input  wire            ctrl_we,
    input  wire [W-1:0]    xfade_a,
    input  wire [W-1:0]    xfade_b,
    input  wire [W-1:0]    grand_master,
    input  wire            blackout,

    // Per-fixture crosspoint routing and dimmer ceiling (topset) patch port
    input  wire            patch_we,
    input  wire [CH_W-1:0] patch_fix,
    input  wire [CH_W-1:0] patch_src_a,
    input  wire [CH_W-1:0] patch_src_b,
    input  wire [W-1:0]    patch_dim,

    // Frame evaluation strobe and narrow fixture readout port
    input  wire            frame_strobe,
    input  wire [CH_W-1:0] rd_fix,
    output reg             out_valid,
    output reg             any_clip,
    output reg  [W-1:0]    rd_lvl,
    output reg             rd_clip
);

    localparam [W-1:0] MAX_LVL = {W{1'b1}};

    // Global control registers
    reg [W-1:0] xfade_a_r;
    reg [W-1:0] xfade_b_r;
    reg [W-1:0] grand_master_r;
    reg         blackout_r;

    always @(posedge clk) begin
        if (!rst_n) begin
            xfade_a_r      <= MAX_LVL;
            xfade_b_r      <= {W{1'b0}};
            grand_master_r <= MAX_LVL;
            blackout_r     <= 1'b0;
        end else if (ctrl_we) begin
            xfade_a_r      <= xfade_a;
            xfade_b_r      <= xfade_b;
            grand_master_r <= grand_master;
            blackout_r     <= blackout;
        end
    end

    // Packed broadcast buses driven by per-channel scalar registers
    wire [N_CH*W-1:0] cue_a_flat;
    wire [N_CH*W-1:0] cue_b_flat;
    wire [N_CH*W-1:0] fix_out_flat;
    wire [N_CH-1:0]   fix_clip_vec;
    wire [N_CH-1:0]   next_clip_vec;

    genvar g;

    // Broadcast Cue-A and Cue-B channel register banks (scalar regs via generate)
    generate
        for (g = 0; g < N_CH; g = g + 1) begin : gen_cue_bank
            localparam [CH_W-1:0] G_IDX = g;

            reg [W-1:0] cue_a_r;
            reg [W-1:0] cue_b_r;

            always @(posedge clk) begin
                if (!rst_n) begin
                    cue_a_r <= {W{1'b0}};
                    cue_b_r <= {W{1'b0}};
                end else if (cue_we && (cue_idx == G_IDX)) begin
                    if (!cue_bank)
                        cue_a_r <= cue_val;
                    else
                        cue_b_r <= cue_val;
                end
            end

            assign cue_a_flat[g*W +: W] = cue_a_r;
            assign cue_b_flat[g*W +: W] = cue_b_r;
        end
    endgenerate

    // Per-fixture crosspoint muxes, dual 6x6 crossfade multipliers,
    // saturating blend, dimmer/grand-master ceilings, and blackout gate
    generate
        for (g = 0; g < N_CH; g = g + 1) begin : gen_fixture
            localparam [CH_W-1:0] G_IDX = g;

            // Per-fixture patch registers
            reg [CH_W-1:0] src_a_r;
            reg [CH_W-1:0] src_b_r;
            reg [W-1:0]    patch_dim_r;

            always @(posedge clk) begin
                if (!rst_n) begin
                    src_a_r     <= G_IDX;
                    src_b_r     <= G_IDX;
                    patch_dim_r <= MAX_LVL;
                end else if (patch_we && (patch_fix == G_IDX)) begin
                    src_a_r     <= patch_src_a;
                    src_b_r     <= patch_src_b;
                    patch_dim_r <= patch_dim;
                end
            end

            // 16:1 crosspoint muxes over broadcast Cue-A and Cue-B channels
            reg [W-1:0] sel_a;
            reg [W-1:0] sel_b;
            integer k;
            always @(*) begin
                sel_a = {W{1'b0}};
                sel_b = {W{1'b0}};
                for (k = 0; k < N_CH; k = k + 1) begin
                    if (src_a_r == k[CH_W-1:0])
                        sel_a = cue_a_flat[k*W +: W];
                    if (src_b_r == k[CH_W-1:0])
                        sel_b = cue_b_flat[k*W +: W];
                end
            end

            // Dual 6x6 crossfade multipliers (32 total across 16 fixtures)
            wire [2*W-1:0] prod_a = sel_a * xfade_a_r;
            wire [2*W-1:0] prod_b = sel_b * xfade_b_r;

            // Fixed-point blend: ((sel_a * xfade_a) + (sel_b * xfade_b)) >> W
            wire [2*W:0] blend_sum = {1'b0, prod_a} + {1'b0, prod_b};
            wire [W:0]   mix_lvl   = blend_sum[2*W:W];
            wire         clip_raw  = mix_lvl[W];

            // Saturate to 6-bit DMX range and apply per-fixture topset & grand-master ceiling
            wire         gt_dim   = clip_raw | (mix_lvl[W-1:0] > patch_dim_r);
            wire [W-1:0] dim_lvl  = gt_dim ? patch_dim_r : mix_lvl[W-1:0];
            wire         gt_gm    = (dim_lvl > grand_master_r);
            wire [W-1:0] gm_lvl   = gt_gm ? grand_master_r : dim_lvl;

            // Blackout override
            wire [W-1:0] out_lvl  = blackout_r ? {W{1'b0}} : gm_lvl;
            wire         out_clip = blackout_r ? 1'b0      : clip_raw;

            // Output registers updated on frame_strobe
            reg [W-1:0] fix_out_r;
            reg         fix_clip_r;

            always @(posedge clk) begin
                if (!rst_n) begin
                    fix_out_r  <= {W{1'b0}};
                    fix_clip_r <= 1'b0;
                end else if (frame_strobe) begin
                    fix_out_r  <= out_lvl;
                    fix_clip_r <= out_clip;
                end
            end

            assign fix_out_flat[g*W +: W] = fix_out_r;
            assign fix_clip_vec[g]        = fix_clip_r;
            assign next_clip_vec[g]       = out_clip;
        end
    endgenerate

    // Narrow fixture readout mux
    reg [W-1:0] rd_lvl_mux;
    reg         rd_clip_mux;
    integer m;
    always @(*) begin
        rd_lvl_mux  = {W{1'b0}};
        rd_clip_mux = 1'b0;
        for (m = 0; m < N_CH; m = m + 1) begin
            if (rd_fix == m[CH_W-1:0]) begin
                rd_lvl_mux  = fix_out_flat[m*W +: W];
                rd_clip_mux = fix_clip_vec[m];
            end
        end
    end

    // Registered readout and frame status flags
    always @(posedge clk) begin
        if (!rst_n) begin
            out_valid <= 1'b0;
            any_clip  <= 1'b0;
            rd_lvl    <= {W{1'b0}};
            rd_clip   <= 1'b0;
        end else begin
            out_valid <= frame_strobe;
            if (frame_strobe)
                any_clip <= |next_clip_vec;
            rd_lvl    <= rd_lvl_mux;
            rd_clip   <= rd_clip_mux;
        end
    end

endmodule
