// High-density surface-EMG (HD-sEMG) real-time myoelectric prosthetic hand
// gesture and proportional force decoder. Pure Verilog-2005.
//
// Architecture (default N_CH=128, CH_W=7, N_TAP=16, LOG_TAP=4, N_GRASP=3, W=6):
//   - Narrow sample acquisition port (emg_we, emg_ch, emg_sample) loads per-electrode
//     staging registers; asserting frame_tick shifts all N_CH staging registers into
//     their 16-tap signed 6-bit sliding-window shift registers simultaneously.
//   - Broadcast 3 grasp-mode matched-filter templates (e.g. power-grip, pinch,
//     wrist-pronation), each N_TAP x signed 6-bit, loaded via (tpl_we, tpl_grasp,
//     tpl_tap, tpl_val) and shared across all N_CH electrodes, plus programmable
//     16-bit force activation threshold (thresh_we, thresh_val).
//   - Per-electrode pipelined datapath (reset-free datapath FFs, 1 op per stage):
//       Stage 1     : 3 * 16 signed 6x6 multipliers -> 12-bit signed products
//       Stages 2..5 : 3 parallel 4-stage binary adder trees (16->8->4->2->1, 16-bit signed)
//       Stage 6     : Full-wave rectification |g_sum| -> 16-bit unsigned EMG envelope
//       Stage 7     : Per-electrode 3-way max force & threshold active flag
//   - Pipelined CH_W-stage binary reduction trees across all N_CH electrodes:
//       - Global total proportional force for each of the 3 grasp modes (16+CH_W bits)
//       - Global peak electrode force (16-bit max of per-electrode best_force)
//       - Global active electrode count (active_cnt[CH_W:0])
//       - Pipelined narrow electrode readout mux (rd_ch -> rd_g0, rd_g1, rd_g2, rd_active)
//   - Output stage (latency = 8 + CH_W cycles from frame_tick):
//       Global winning grasp argmax (lowest grasp index wins ties) and registered outputs.

module emg_electrode_pipe #(
    parameter N_TAP   = 16,
    parameter LOG_TAP = 4,
    parameter N_GRASP = 3,
    parameter W       = 6
) (
    input  wire                          clk,
    input  wire                          rst,
    input  wire                          sample_we,
    input  wire signed [W-1:0]           emg_sample,
    input  wire                          frame_tick,
    input  wire [N_GRASP*N_TAP*W-1:0]    tpl_flat,
    input  wire [15:0]                   thresh_val,

    output reg  [15:0]                   env0_out,
    output reg  [15:0]                   env1_out,
    output reg  [15:0]                   env2_out,
    output reg  [15:0]                   best_force_out,
    output reg                           active_out
);
    localparam PROD_W = 2 * W;
    localparam SUM_W  = PROD_W + LOG_TAP; // 16 bits for W=6, LOG_TAP=4

    // Staging register (double-buffered ingress)
    reg signed [W-1:0] stage_reg;
    always @(posedge clk) begin
        if (rst)
            stage_reg <= {W{1'b0}};
        else if (sample_we)
            stage_reg <= emg_sample;
    end

    // N_TAP-sample sliding-window shift register (tap 0 = newest, tap N_TAP-1 = oldest)
    wire [N_TAP*W-1:0] sr_flat;
    genvar t;
    generate
        for (t = 0; t < N_TAP; t = t + 1) begin : g_sr
            reg signed [W-1:0] sr_reg;
            if (t == 0) begin : g_head
                always @(posedge clk) begin
                    if (rst)
                        sr_reg <= {W{1'b0}};
                    else if (frame_tick)
                        sr_reg <= stage_reg;
                end
            end else begin : g_body
                wire signed [W-1:0] sr_prev = sr_flat[(t-1)*W +: W];
                always @(posedge clk) begin
                    if (rst)
                        sr_reg <= {W{1'b0}};
                    else if (frame_tick)
                        sr_reg <= sr_prev;
                end
            end
            assign sr_flat[t*W +: W] = sr_reg;
        end
    endgenerate

    // Stages 1..6: Matched-filter multipliers, 4-stage adder trees, and rectification
    wire [N_GRASP*16-1:0] env_s6_flat;
    genvar g, lvl, k;
    generate
        for (g = 0; g < N_GRASP; g = g + 1) begin : g_grasp
            wire [(LOG_TAP+1)*N_TAP*SUM_W-1:0] tree_flat;

            // Stage 1: N_TAP signed WxW multipliers -> registered PROD_W-bit products
            for (t = 0; t < N_TAP; t = t + 1) begin : g_mul
                wire signed [W-1:0]      x_t = sr_flat[t*W +: W];
                wire signed [W-1:0]      h_t = tpl_flat[(g*N_TAP + t)*W +: W];
                wire signed [PROD_W-1:0] p_w = x_t * h_t;
                reg  signed [PROD_W-1:0] p_r;
                always @(posedge clk) begin
                    p_r <= p_w;
                end
                assign tree_flat[t*SUM_W +: PROD_W] = p_r;
                if (SUM_W > PROD_W) begin : g_zpad0
                    assign tree_flat[t*SUM_W + PROD_W +: (SUM_W - PROD_W)] =
                        {(SUM_W - PROD_W){1'b0}};
                end
            end

            // Stages 2..(1+LOG_TAP): Pipelined binary signed adder tree (exact widths)
            for (lvl = 0; lvl < LOG_TAP; lvl = lvl + 1) begin : g_add_lvl
                localparam N_OUT = N_TAP >> (lvl + 1);
                localparam CUR_W = PROD_W + lvl;
                localparam NXT_W = PROD_W + lvl + 1;

                for (k = 0; k < N_OUT; k = k + 1) begin : g_add_node
                    wire signed [CUR_W-1:0] a =
                        tree_flat[(lvl*N_TAP + 2*k)*SUM_W +: CUR_W];
                    wire signed [CUR_W-1:0] b =
                        tree_flat[(lvl*N_TAP + 2*k + 1)*SUM_W +: CUR_W];
                    wire signed [NXT_W-1:0] s_w =
                        $signed({a[CUR_W-1], a}) + $signed({b[CUR_W-1], b});
                    reg  signed [NXT_W-1:0] s_r;
                    always @(posedge clk) begin
                        s_r <= s_w;
                    end
                    assign tree_flat[((lvl+1)*N_TAP + k)*SUM_W +: NXT_W] = s_r;
                    if (SUM_W > NXT_W) begin : g_zpad
                        assign tree_flat[((lvl+1)*N_TAP + k)*SUM_W + NXT_W +: (SUM_W - NXT_W)] =
                            {(SUM_W - NXT_W){1'b0}};
                    end
                end

                for (k = N_OUT; k < N_TAP; k = k + 1) begin : g_unused
                    assign tree_flat[((lvl+1)*N_TAP + k)*SUM_W +: SUM_W] = {SUM_W{1'b0}};
                end
            end

            // Stage 6: Full-wave rectification |g_sum| -> 16-bit unsigned envelope
            wire [SUM_W-1:0] g_sum_u = tree_flat[(LOG_TAP*N_TAP)*SUM_W +: SUM_W];
            wire [SUM_W-1:0] g_sum_neg = (~g_sum_u) + {{(SUM_W-1){1'b0}}, 1'b1};
            wire [SUM_W-1:0] abs_w = g_sum_u[SUM_W-1] ? g_sum_neg : g_sum_u;
            reg  [15:0]      env_r;

            if (SUM_W < 16) begin : g_widen
                always @(posedge clk) begin
                    env_r <= {{(16 - SUM_W){1'b0}}, abs_w};
                end
            end else begin : g_exact
                always @(posedge clk) begin
                    env_r <= abs_w[15:0];
                end
            end

            assign env_s6_flat[g*16 +: 16] = env_r;
        end
    endgenerate

    // Stage 7: Per-electrode 3-way peak force, threshold check, and aligned envelopes
    wire [15:0] e0 = env_s6_flat[0*16 +: 16];
    wire [15:0] e1 = env_s6_flat[1*16 +: 16];
    wire [15:0] e2 = env_s6_flat[2*16 +: 16];

    wire        ge_01 = (e0 >= e1);
    wire        ge_02 = (e0 >= e2);
    wire        ge_12 = (e1 >= e2);
    wire [15:0] best_f_w = (ge_01 && ge_02) ? e0 : (ge_12 ? e1 : e2);
    wire        active_w = (best_f_w >= thresh_val);

    always @(posedge clk) begin
        env0_out       <= e0;
        env1_out       <= e1;
        env2_out       <= e2;
        best_force_out <= best_f_w;
        active_out     <= active_w;
    end
endmodule


module emg_prosthetic_dec #(
    parameter N_CH    = 128,
    parameter CH_W    = 7,
    parameter N_TAP   = 16,
    parameter LOG_TAP = 4,
    parameter N_GRASP = 3,
    parameter W       = 6
) (
    input  wire                   clk,
    input  wire                   rst,

    // Narrow HD-sEMG sample acquisition port
    input  wire                   emg_we,
    input  wire [CH_W-1:0]        emg_ch,
    input  wire signed [W-1:0]    emg_sample,
    input  wire                   frame_tick,

    // Broadcast grasp-template configuration port
    input  wire                   tpl_we,
    input  wire [1:0]             tpl_grasp,
    input  wire [LOG_TAP-1:0]     tpl_tap,
    input  wire signed [W-1:0]    tpl_val,

    // Programmable force activation threshold
    input  wire                   thresh_we,
    input  wire [15:0]            thresh_val,

    // Pipelined electrode readout select
    input  wire [CH_W-1:0]        rd_ch,

    // Decoded prosthetic hand outputs (latency = 8 + CH_W cycles from frame_tick)
    output reg                    out_valid,
    output reg  [1:0]             global_grasp,
    output reg  [15:0]            global_peak_force,
    output reg  [CH_W:0]          active_cnt,
    output reg  [15:0]            rd_g0,
    output reg  [15:0]            rd_g1,
    output reg  [15:0]            rd_g2,
    output reg                    rd_active
);
    localparam TOT_MAX_W  = 16 + CH_W;
    localparam ACNT_MAX_W = CH_W + 1;
    localparam RD_W       = 49; // {rd_active(1), rd_g2(16), rd_g1(16), rd_g0(16)}

    // -------------------------------------------------------------------------
    // Broadcast grasp-template registers (3 x 16 x signed 6-bit) & threshold
    // -------------------------------------------------------------------------
    wire [N_GRASP*N_TAP*W-1:0] tpl_flat;
    genvar gg, gt;
    generate
        for (gg = 0; gg < N_GRASP; gg = gg + 1) begin : g_tpl_g
            localparam [1:0] GG_IDX = gg;
            for (gt = 0; gt < N_TAP; gt = gt + 1) begin : g_tpl_t
                localparam [LOG_TAP-1:0] GT_IDX = gt;
                reg signed [W-1:0] tap_reg;
                always @(posedge clk) begin
                    if (rst)
                        tap_reg <= {W{1'b0}};
                    else if (tpl_we && (tpl_grasp == GG_IDX) && (tpl_tap == GT_IDX))
                        tap_reg <= tpl_val;
                end
                assign tpl_flat[(gg*N_TAP + gt)*W +: W] = tap_reg;
            end
        end
    endgenerate

    reg [15:0] thresh_reg;
    always @(posedge clk) begin
        if (rst)
            thresh_reg <= 16'd0;
        else if (thresh_we)
            thresh_reg <= thresh_val;
    end

    // -------------------------------------------------------------------------
    // Pipeline control tracking: valid & rd_ch aligned with Stages 0..7
    // -------------------------------------------------------------------------
    reg [7:0]        valid_pipe;
    reg [8*CH_W-1:0] rd_ch_pipe;
    always @(posedge clk) begin
        if (rst) begin
            valid_pipe <= 8'd0;
            rd_ch_pipe <= {(8*CH_W){1'b0}};
        end else begin
            valid_pipe <= {valid_pipe[6:0], frame_tick};
            rd_ch_pipe <= {rd_ch_pipe[7*CH_W-1:0], rd_ch};
        end
    end

    // -------------------------------------------------------------------------
    // N_CH parallel HD-sEMG electrode pipelines (Stages 0..7)
    // -------------------------------------------------------------------------
    wire [(CH_W+1)*N_CH*TOT_MAX_W-1:0]  red_g0;
    wire [(CH_W+1)*N_CH*TOT_MAX_W-1:0]  red_g1;
    wire [(CH_W+1)*N_CH*TOT_MAX_W-1:0]  red_g2;
    wire [(CH_W+1)*N_CH*16-1:0]         red_peak;
    wire [(CH_W+1)*N_CH*ACNT_MAX_W-1:0] red_acnt;
    wire [(CH_W+1)*N_CH*RD_W-1:0]       red_rd;

    genvar ch;
    generate
        for (ch = 0; ch < N_CH; ch = ch + 1) begin : g_ch
            localparam [CH_W-1:0] CH_IDX = ch;
            wire        ch_we = emg_we && (emg_ch == CH_IDX);
            wire [15:0] ch_env0;
            wire [15:0] ch_env1;
            wire [15:0] ch_env2;
            wire [15:0] ch_best_force;
            wire        ch_active;

            emg_electrode_pipe #(
                .N_TAP   (N_TAP),
                .LOG_TAP (LOG_TAP),
                .N_GRASP (N_GRASP),
                .W       (W)
            ) u_pipe (
                .clk            (clk),
                .rst            (rst),
                .sample_we      (ch_we),
                .emg_sample     (emg_sample),
                .frame_tick     (frame_tick),
                .tpl_flat       (tpl_flat),
                .thresh_val     (thresh_reg),
                .env0_out       (ch_env0),
                .env1_out       (ch_env1),
                .env2_out       (ch_env2),
                .best_force_out (ch_best_force),
                .active_out     (ch_active)
            );

            // Reduction level 0 leaves
            assign red_g0[ch*TOT_MAX_W +: 16] = ch_env0;
            assign red_g1[ch*TOT_MAX_W +: 16] = ch_env1;
            assign red_g2[ch*TOT_MAX_W +: 16] = ch_env2;
            assign red_g0[ch*TOT_MAX_W + 16 +: CH_W] = {CH_W{1'b0}};
            assign red_g1[ch*TOT_MAX_W + 16 +: CH_W] = {CH_W{1'b0}};
            assign red_g2[ch*TOT_MAX_W + 16 +: CH_W] = {CH_W{1'b0}};

            assign red_peak[ch*16 +: 16] = ch_best_force;

            assign red_acnt[ch*ACNT_MAX_W +: 1] = ch_active;
            assign red_acnt[ch*ACNT_MAX_W + 1 +: CH_W] = {CH_W{1'b0}};

            assign red_rd[ch*RD_W +: RD_W] = {ch_active, ch_env2, ch_env1, ch_env0};
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Pipelined CH_W-stage binary reduction trees (N_CH -> ... -> 1)
    // -------------------------------------------------------------------------
    wire [CH_W:0]             valid_red;
    wire [(CH_W+1)*CH_W-1:0]  rd_sel_red;

    assign valid_red[0]          = valid_pipe[7];
    assign rd_sel_red[0 +: CH_W] = rd_ch_pipe[7*CH_W +: CH_W];

    genvar r, n;
    generate
        for (r = 0; r < CH_W; r = r + 1) begin : g_red_lvl
            localparam N_OUT  = N_CH >> (r + 1);
            localparam CUR_TW = 16 + r;
            localparam NXT_TW = 16 + r + 1;
            localparam CUR_AW = r + 1;
            localparam NXT_AW = r + 2;

            reg            v_r;
            reg [CH_W-1:0] sel_r;
            wire           mux_bit = rd_sel_red[r*CH_W + r];

            always @(posedge clk) begin
                if (rst) begin
                    v_r   <= 1'b0;
                    sel_r <= {CH_W{1'b0}};
                end else begin
                    v_r   <= valid_red[r];
                    sel_r <= rd_sel_red[r*CH_W +: CH_W];
                end
            end

            assign valid_red[r + 1]             = v_r;
            assign rd_sel_red[(r+1)*CH_W +: CH_W] = sel_r;

            for (n = 0; n < N_OUT; n = n + 1) begin : g_node
                // Global grasp-0, grasp-1, grasp-2 total force sum trees
                wire [CUR_TW-1:0] g0_a = red_g0[(r*N_CH + 2*n)*TOT_MAX_W +: CUR_TW];
                wire [CUR_TW-1:0] g0_b = red_g0[(r*N_CH + 2*n + 1)*TOT_MAX_W +: CUR_TW];
                wire [CUR_TW-1:0] g1_a = red_g1[(r*N_CH + 2*n)*TOT_MAX_W +: CUR_TW];
                wire [CUR_TW-1:0] g1_b = red_g1[(r*N_CH + 2*n + 1)*TOT_MAX_W +: CUR_TW];
                wire [CUR_TW-1:0] g2_a = red_g2[(r*N_CH + 2*n)*TOT_MAX_W +: CUR_TW];
                wire [CUR_TW-1:0] g2_b = red_g2[(r*N_CH + 2*n + 1)*TOT_MAX_W +: CUR_TW];

                reg [NXT_TW-1:0] g0_sum_r;
                reg [NXT_TW-1:0] g1_sum_r;
                reg [NXT_TW-1:0] g2_sum_r;

                // Global peak force max tree
                wire [15:0] pk_a = red_peak[(r*N_CH + 2*n)*16 +: 16];
                wire [15:0] pk_b = red_peak[(r*N_CH + 2*n + 1)*16 +: 16];
                reg  [15:0] pk_max_r;

                // Global active electrode count tree
                wire [CUR_AW-1:0] ac_a = red_acnt[(r*N_CH + 2*n)*ACNT_MAX_W +: CUR_AW];
                wire [CUR_AW-1:0] ac_b = red_acnt[(r*N_CH + 2*n + 1)*ACNT_MAX_W +: CUR_AW];
                reg  [NXT_AW-1:0] ac_sum_r;

                // Pipelined electrode readout mux tree
                wire [RD_W-1:0] rd_a = red_rd[(r*N_CH + 2*n)*RD_W +: RD_W];
                wire [RD_W-1:0] rd_b = red_rd[(r*N_CH + 2*n + 1)*RD_W +: RD_W];
                reg  [RD_W-1:0] rd_mux_r;

                always @(posedge clk) begin
                    g0_sum_r <= {1'b0, g0_a} + {1'b0, g0_b};
                    g1_sum_r <= {1'b0, g1_a} + {1'b0, g1_b};
                    g2_sum_r <= {1'b0, g2_a} + {1'b0, g2_b};
                    pk_max_r <= (pk_a >= pk_b) ? pk_a : pk_b;
                    ac_sum_r <= {1'b0, ac_a} + {1'b0, ac_b};
                    rd_mux_r <= mux_bit ? rd_b : rd_a;
                end

                assign red_g0[((r+1)*N_CH + n)*TOT_MAX_W +: NXT_TW] = g0_sum_r;
                assign red_g1[((r+1)*N_CH + n)*TOT_MAX_W +: NXT_TW] = g1_sum_r;
                assign red_g2[((r+1)*N_CH + n)*TOT_MAX_W +: NXT_TW] = g2_sum_r;
                if (TOT_MAX_W > NXT_TW) begin : g_pad_tot
                    assign red_g0[((r+1)*N_CH + n)*TOT_MAX_W + NXT_TW +: (TOT_MAX_W - NXT_TW)] =
                        {(TOT_MAX_W - NXT_TW){1'b0}};
                    assign red_g1[((r+1)*N_CH + n)*TOT_MAX_W + NXT_TW +: (TOT_MAX_W - NXT_TW)] =
                        {(TOT_MAX_W - NXT_TW){1'b0}};
                    assign red_g2[((r+1)*N_CH + n)*TOT_MAX_W + NXT_TW +: (TOT_MAX_W - NXT_TW)] =
                        {(TOT_MAX_W - NXT_TW){1'b0}};
                end

                assign red_peak[((r+1)*N_CH + n)*16 +: 16] = pk_max_r;

                assign red_acnt[((r+1)*N_CH + n)*ACNT_MAX_W +: NXT_AW] = ac_sum_r;
                if (ACNT_MAX_W > NXT_AW) begin : g_pad_acnt
                    assign red_acnt[((r+1)*N_CH + n)*ACNT_MAX_W + NXT_AW +: (ACNT_MAX_W - NXT_AW)] =
                        {(ACNT_MAX_W - NXT_AW){1'b0}};
                end

                assign red_rd[((r+1)*N_CH + n)*RD_W +: RD_W] = rd_mux_r;
            end

            for (n = N_OUT; n < N_CH; n = n + 1) begin : g_unused_red
                assign red_g0[((r+1)*N_CH + n)*TOT_MAX_W +: TOT_MAX_W]    = {TOT_MAX_W{1'b0}};
                assign red_g1[((r+1)*N_CH + n)*TOT_MAX_W +: TOT_MAX_W]    = {TOT_MAX_W{1'b0}};
                assign red_g2[((r+1)*N_CH + n)*TOT_MAX_W +: TOT_MAX_W]    = {TOT_MAX_W{1'b0}};
                assign red_peak[((r+1)*N_CH + n)*16 +: 16]                = 16'd0;
                assign red_acnt[((r+1)*N_CH + n)*ACNT_MAX_W +: ACNT_MAX_W] = {ACNT_MAX_W{1'b0}};
                assign red_rd[((r+1)*N_CH + n)*RD_W +: RD_W]              = {RD_W{1'b0}};
            end
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Output stage: Global grasp winner argmax & registered outputs
    // -------------------------------------------------------------------------
    wire [TOT_MAX_W-1:0]  tot_g0_root = red_g0[(CH_W*N_CH)*TOT_MAX_W +: TOT_MAX_W];
    wire [TOT_MAX_W-1:0]  tot_g1_root = red_g1[(CH_W*N_CH)*TOT_MAX_W +: TOT_MAX_W];
    wire [TOT_MAX_W-1:0]  tot_g2_root = red_g2[(CH_W*N_CH)*TOT_MAX_W +: TOT_MAX_W];
    wire [15:0]           peak_root   = red_peak[(CH_W*N_CH)*16 +: 16];
    wire [ACNT_MAX_W-1:0] acnt_root   = red_acnt[(CH_W*N_CH)*ACNT_MAX_W +: ACNT_MAX_W];
    wire [RD_W-1:0]       rd_root     = red_rd[(CH_W*N_CH)*RD_W +: RD_W];

    wire       g_ge01 = (tot_g0_root >= tot_g1_root);
    wire       g_ge02 = (tot_g0_root >= tot_g2_root);
    wire       g_ge12 = (tot_g1_root >= tot_g2_root);
    wire [1:0] win_grasp_w = (g_ge01 && g_ge02) ? 2'd0 : (g_ge12 ? 2'd1 : 2'd2);

    always @(posedge clk) begin
        if (rst) begin
            out_valid         <= 1'b0;
            global_grasp      <= 2'd0;
            global_peak_force <= 16'd0;
            active_cnt        <= {ACNT_MAX_W{1'b0}};
            rd_g0             <= 16'd0;
            rd_g1             <= 16'd0;
            rd_g2             <= 16'd0;
            rd_active         <= 1'b0;
        end else begin
            out_valid         <= valid_red[CH_W];
            global_grasp      <= win_grasp_w;
            global_peak_force <= peak_root;
            active_cnt        <= acnt_root;
            rd_g0             <= rd_root[15:0];
            rd_g1             <= rd_root[31:16];
            rd_g2             <= rd_root[47:32];
            rd_active         <= rd_root[48];
        end
    end
endmodule
