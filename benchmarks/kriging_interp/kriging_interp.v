// 2D Ordinary Kriging / Quadratic-Variogram RBF Spatial Covariance Interpolator
// Application: Geostatistics (environmental / mineral / meteorological spatial field mapping)
//
// Evaluates N_TARGETS (24) parallel map locations against N_STATIONS (32) broadcast
// monitoring stations each cycle using a bounded quadratic spatial covariance kernel
// with configurable range-squared (range2_q = R^2 / 16) and zero-lag total sill (sill_w):
//   dx, dy = signed 6-bit periodic displacement on a 64x64 lattice (exact planar for <=32x32)
//   h2     = dx*dx + dy*dy                          (1,536 signed 6x6 multipliers)
//   w      = (h2 == 0) ? sill_w : max(0, range2_q - (h2 >> 4))
//   wv     = w * sval                               (768 unsigned 6x6 multipliers)
//   sum_w[t]  = sum_{s=0}^{31} w[t,s]               (pipelined balanced adder tree)
//   sum_wv[t] = sum_{s=0}^{31} wv[t,s]              (pipelined balanced adder tree)
// Total multipliers = 3 * 24 * 32 = 2,304 compact 6x6 multipliers.
// Pure Verilog-2005; portable behavioral RTL with scalar registers inside generate loops.

module kriging_interp #(
    parameter N_TARGETS  = 24,
    parameter N_STATIONS = 32,
    parameter COORD_W    = 6,
    parameter VAL_W      = 6,
    parameter WT_W       = 6
) (
    input  wire                   clk,
    input  wire                   rst,
    // Unified narrow host loader interface:
    //   ld_mode == 2'd0: target[ld_idx]  <= (ld_x, ld_y)
    //   ld_mode == 2'd1: station[ld_idx] <= (ld_x, ld_y, ld_val)
    //   ld_mode == 2'd2: station_val[ld_idx] <= ld_val (keep coords)
    //   ld_mode == 2'd3: range2_q <= ld_x, sill_w <= ld_y
    input  wire                   ld_we,
    input  wire [1:0]             ld_mode,
    input  wire [4:0]             ld_idx,
    input  wire [COORD_W-1:0]     ld_x,
    input  wire [COORD_W-1:0]     ld_y,
    input  wire [VAL_W-1:0]       ld_val,
    // Execution control (3-cycle pipeline latency, 1/cycle streaming throughput)
    input  wire                   eval_en,
    output reg                    out_valid,
    // Narrow per-target readout + hotspot argmax + full-field XOR signature
    input  wire [4:0]             rd_target,
    output wire [WT_W+4:0]        rd_sum_w,
    output wire [WT_W+VAL_W+4:0]  rd_sum_wv,
    output reg  [4:0]             best_target,
    output reg  [WT_W+VAL_W+4:0]  best_sum_wv,
    output reg  [WT_W+VAL_W+4:0]  field_xor
);

    localparam PROD_W   = WT_W + VAL_W;      // 12-bit unsigned w * sval [0, 3969]
    localparam SUM_W_W  = WT_W + 5;          // 11-bit unsigned sum_w    [0, 2016]
    localparam SUM_WV_W = PROD_W + 5;        // 17-bit unsigned sum_wv   [0, 127008]
    localparam L3_W_W   = WT_W + 3;          // 9-bit partial sum of 8 weights
    localparam L3_WV_W  = PROD_W + 3;        // 15-bit partial sum of 8 products
    localparam H2_W     = 2 * COORD_W;       // 12-bit unsigned dx^2 + dy^2 [0, 2048]
    localparam H2Q_W    = H2_W - 4;          // 8-bit scaled squared distance h2 >> 4 [0, 128]

    // Flattened inter-stage buses (1D packed vectors for strict Verilog-2005)
    wire [N_TARGETS*COORD_W-1:0]           tx_flat;
    wire [N_TARGETS*COORD_W-1:0]           ty_flat;
    wire [N_STATIONS*COORD_W-1:0]          sx_flat;
    wire [N_STATIONS*COORD_W-1:0]          sy_flat;
    wire [N_STATIONS*VAL_W-1:0]            sval_flat;
    wire [N_STATIONS*VAL_W-1:0]            sval_d1_flat;
    wire [N_TARGETS*N_STATIONS*WT_W-1:0]   w_flat;
    wire [N_TARGETS*4*L3_W_W-1:0]          w_l3_flat;
    wire [N_TARGETS*4*L3_WV_W-1:0]         wv_l3_flat;
    wire [N_TARGETS*SUM_W_W-1:0]           sum_w_next_flat;
    wire [N_TARGETS*SUM_WV_W-1:0]          sum_wv_next_flat;
    wire [N_TARGETS*SUM_W_W-1:0]           sum_w_reg_flat;
    wire [N_TARGETS*SUM_WV_W-1:0]          sum_wv_reg_flat;

    // Variogram configuration registers
    reg [WT_W-1:0] range2_q_reg;
    reg [WT_W-1:0] sill_w_reg;

    always @(posedge clk) begin
        if (rst) begin
            range2_q_reg <= {WT_W{1'b0}};
            sill_w_reg   <= {WT_W{1'b0}};
        end else if (ld_we && (ld_mode == 2'd3)) begin
            range2_q_reg <= ld_x[WT_W-1:0];
            sill_w_reg   <= ld_y[WT_W-1:0];
        end
    end

    // Pipeline valid shift register (Stage 1 -> Stage 2 -> Stage 3/out_valid)
    reg s1_valid;
    reg s2_valid;

    always @(posedge clk) begin
        if (rst) begin
            s1_valid  <= 1'b0;
            s2_valid  <= 1'b0;
            out_valid <= 1'b0;
        end else begin
            s1_valid  <= eval_en;
            s2_valid  <= s1_valid;
            out_valid <= s2_valid;
        end
    end

    genvar gt, gs, gk;

    // -------------------------------------------------------------------------
    // Stage 0: Target coordinates (N_TARGETS) and Broadcast stations (N_STATIONS)
    // Scalar registers inside generate loops avoid multi-write array inference.
    // -------------------------------------------------------------------------
    generate
        for (gt = 0; gt < N_TARGETS; gt = gt + 1) begin : gen_tgt
            localparam [4:0] T_IDX = gt;
            reg [COORD_W-1:0] tx_r;
            reg [COORD_W-1:0] ty_r;

            always @(posedge clk) begin
                if (rst) begin
                    tx_r <= {COORD_W{1'b0}};
                    ty_r <= {COORD_W{1'b0}};
                end else if (ld_we && (ld_mode == 2'd0) && (ld_idx == T_IDX)) begin
                    tx_r <= ld_x;
                    ty_r <= ld_y;
                end
            end

            assign tx_flat[(gt * COORD_W) +: COORD_W] = tx_r;
            assign ty_flat[(gt * COORD_W) +: COORD_W] = ty_r;
        end

        for (gs = 0; gs < N_STATIONS; gs = gs + 1) begin : gen_st
            localparam [4:0] S_IDX = gs;
            reg [COORD_W-1:0] sx_r;
            reg [COORD_W-1:0] sy_r;
            reg [VAL_W-1:0]   sval_r;
            reg [VAL_W-1:0]   sval_d1_r;

            always @(posedge clk) begin
                if (rst) begin
                    sx_r      <= {COORD_W{1'b0}};
                    sy_r      <= {COORD_W{1'b0}};
                    sval_r    <= {VAL_W{1'b0}};
                    sval_d1_r <= {VAL_W{1'b0}};
                end else begin
                    if (ld_we && (ld_mode == 2'd1) && (ld_idx == S_IDX)) begin
                        sx_r   <= ld_x;
                        sy_r   <= ld_y;
                        sval_r <= ld_val;
                    end else if (ld_we && (ld_mode == 2'd2) && (ld_idx == S_IDX)) begin
                        sval_r <= ld_val;
                    end
                    // Pipeline sval by 1 cycle to align with Stage 1 variogram weights
                    sval_d1_r <= sval_r;
                end
            end

            assign sx_flat[(gs * COORD_W) +: COORD_W]    = sx_r;
            assign sy_flat[(gs * COORD_W) +: COORD_W]    = sy_r;
            assign sval_flat[(gs * VAL_W) +: VAL_W]      = sval_r;
            assign sval_d1_flat[(gs * VAL_W) +: VAL_W]   = sval_d1_r;
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Stage 1: Pairwise Squared Distance & Quadratic Variogram Covariance Weight
    // 24 * 32 * 2 = 1,536 signed 6x6 multipliers (dx*dx and dy*dy)
    // -------------------------------------------------------------------------
    generate
        for (gt = 0; gt < N_TARGETS; gt = gt + 1) begin : gen_s1_t
            wire [COORD_W-1:0] tx_v = tx_flat[(gt * COORD_W) +: COORD_W];
            wire [COORD_W-1:0] ty_v = ty_flat[(gt * COORD_W) +: COORD_W];

            for (gs = 0; gs < N_STATIONS; gs = gs + 1) begin : gen_s1_s
                wire [COORD_W-1:0] sx_v = sx_flat[(gs * COORD_W) +: COORD_W];
                wire [COORD_W-1:0] sy_v = sy_flat[(gs * COORD_W) +: COORD_W];

                // 6-bit signed periodic displacement [-32, +31]
                wire [COORD_W-1:0]        diff_x_u = tx_v - sx_v;
                wire [COORD_W-1:0]        diff_y_u = ty_v - sy_v;
                wire signed [COORD_W-1:0] dx       = $signed(diff_x_u);
                wire signed [COORD_W-1:0] dy       = $signed(diff_y_u);

                // Two signed 6x6 multipliers per (target, station) pair
                wire signed [H2_W-1:0] dx2_s = dx * dx;
                wire signed [H2_W-1:0] dy2_s = dy * dy;
                wire [H2_W-2:0]        dx2_u = dx2_s[H2_W-2:0]; // [0, 1024]
                wire [H2_W-2:0]        dy2_u = dy2_s[H2_W-2:0]; // [0, 1024]

                // Exact Euclidean squared distance h2 in [0, 2048]
                wire [H2_W-1:0]  h2   = {1'b0, dx2_u} + {1'b0, dy2_u};
                wire [H2Q_W-1:0] h2_q = h2[H2_W-1:4]; // floor(h2 / 16) in [0, 128]

                // Quadratic covariance weight:
                //   h2 == 0       -> sill_w_reg (zero-lag total sill = nugget + partial sill)
                //   h2_q < range2 -> range2_q_reg - h2_q
                //   otherwise     -> 0
                wire [WT_W:0]   sub_r2       = {1'b0, range2_q_reg} - {1'b0, h2_q[WT_W-1:0]};
                wire            out_of_range = h2_q[H2Q_W-1] | h2_q[H2Q_W-2] | sub_r2[WT_W];
                wire            at_origin    = (h2 == {H2_W{1'b0}});
                wire [WT_W-1:0] w_next       = at_origin    ? sill_w_reg :
                                               out_of_range ? {WT_W{1'b0}} :
                                                              sub_r2[WT_W-1:0];

                reg [WT_W-1:0] w_r;
                always @(posedge clk) begin
                    if (rst)
                        w_r <= {WT_W{1'b0}};
                    else
                        w_r <= w_next;
                end

                assign w_flat[((gt * N_STATIONS + gs) * WT_W) +: WT_W] = w_r;
            end
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Stage 2: Weighted Contributions w * sval + Balanced Adder Tree Levels 1-3
    // 24 * 32 = 768 unsigned 6x6 multipliers (total 2,304 multipliers)
    // Reduces 32 station terms -> 4 registered partial sums per target.
    // -------------------------------------------------------------------------
    generate
        for (gt = 0; gt < N_TARGETS; gt = gt + 1) begin : gen_s2_t
            wire [N_STATIONS*WT_W-1:0]   t_w_bus;
            wire [N_STATIONS*PROD_W-1:0] t_wv_bus;

            for (gs = 0; gs < N_STATIONS; gs = gs + 1) begin : gen_s2_s
                wire [WT_W-1:0]   w_v  = w_flat[((gt * N_STATIONS + gs) * WT_W) +: WT_W];
                wire [VAL_W-1:0]  sv_v = sval_d1_flat[(gs * VAL_W) +: VAL_W];
                wire [PROD_W-1:0] wv_v = w_v * sv_v;

                assign t_w_bus[(gs * WT_W) +: WT_W]       = w_v;
                assign t_wv_bus[(gs * PROD_W) +: PROD_W]  = wv_v;
            end

            if (N_STATIONS == 32) begin : gen_tree32_s2
                // 4 independent 8-input balanced binary subtrees -> 4 registered partials
                for (gk = 0; gk < 4; gk = gk + 1) begin : gen_quad
                    wire [WT_W-1:0] w0 = t_w_bus[((gk*8 + 0) * WT_W) +: WT_W];
                    wire [WT_W-1:0] w1 = t_w_bus[((gk*8 + 1) * WT_W) +: WT_W];
                    wire [WT_W-1:0] w2 = t_w_bus[((gk*8 + 2) * WT_W) +: WT_W];
                    wire [WT_W-1:0] w3 = t_w_bus[((gk*8 + 3) * WT_W) +: WT_W];
                    wire [WT_W-1:0] w4 = t_w_bus[((gk*8 + 4) * WT_W) +: WT_W];
                    wire [WT_W-1:0] w5 = t_w_bus[((gk*8 + 5) * WT_W) +: WT_W];
                    wire [WT_W-1:0] w6 = t_w_bus[((gk*8 + 6) * WT_W) +: WT_W];
                    wire [WT_W-1:0] w7 = t_w_bus[((gk*8 + 7) * WT_W) +: WT_W];

                    wire [WT_W:0]   wl1_0 = {1'b0, w0} + {1'b0, w1};
                    wire [WT_W:0]   wl1_1 = {1'b0, w2} + {1'b0, w3};
                    wire [WT_W:0]   wl1_2 = {1'b0, w4} + {1'b0, w5};
                    wire [WT_W:0]   wl1_3 = {1'b0, w6} + {1'b0, w7};

                    wire [WT_W+1:0] wl2_0 = {1'b0, wl1_0} + {1'b0, wl1_1};
                    wire [WT_W+1:0] wl2_1 = {1'b0, wl1_2} + {1'b0, wl1_3};

                    wire [L3_W_W-1:0] wl3_next = {1'b0, wl2_0} + {1'b0, wl2_1};

                    wire [PROD_W-1:0] p0 = t_wv_bus[((gk*8 + 0) * PROD_W) +: PROD_W];
                    wire [PROD_W-1:0] p1 = t_wv_bus[((gk*8 + 1) * PROD_W) +: PROD_W];
                    wire [PROD_W-1:0] p2 = t_wv_bus[((gk*8 + 2) * PROD_W) +: PROD_W];
                    wire [PROD_W-1:0] p3 = t_wv_bus[((gk*8 + 3) * PROD_W) +: PROD_W];
                    wire [PROD_W-1:0] p4 = t_wv_bus[((gk*8 + 4) * PROD_W) +: PROD_W];
                    wire [PROD_W-1:0] p5 = t_wv_bus[((gk*8 + 5) * PROD_W) +: PROD_W];
                    wire [PROD_W-1:0] p6 = t_wv_bus[((gk*8 + 6) * PROD_W) +: PROD_W];
                    wire [PROD_W-1:0] p7 = t_wv_bus[((gk*8 + 7) * PROD_W) +: PROD_W];

                    wire [PROD_W:0]   pl1_0 = {1'b0, p0} + {1'b0, p1};
                    wire [PROD_W:0]   pl1_1 = {1'b0, p2} + {1'b0, p3};
                    wire [PROD_W:0]   pl1_2 = {1'b0, p4} + {1'b0, p5};
                    wire [PROD_W:0]   pl1_3 = {1'b0, p6} + {1'b0, p7};

                    wire [PROD_W+1:0] pl2_0 = {1'b0, pl1_0} + {1'b0, pl1_1};
                    wire [PROD_W+1:0] pl2_1 = {1'b0, pl1_2} + {1'b0, pl1_3};

                    wire [L3_WV_W-1:0] pl3_next = {1'b0, pl2_0} + {1'b0, pl2_1};

                    reg [L3_W_W-1:0]  wl3_r;
                    reg [L3_WV_W-1:0] pl3_r;

                    always @(posedge clk) begin
                        if (rst) begin
                            wl3_r <= {L3_W_W{1'b0}};
                            pl3_r <= {L3_WV_W{1'b0}};
                        end else begin
                            wl3_r <= wl3_next;
                            pl3_r <= pl3_next;
                        end
                    end

                    assign w_l3_flat[((gt * 4 + gk) * L3_W_W) +: L3_W_W]     = wl3_r;
                    assign wv_l3_flat[((gt * 4 + gk) * L3_WV_W) +: L3_WV_W]  = pl3_r;
                end
            end else begin : gen_tree_generic_s2
                reg [L3_W_W-1:0]  acc_w;
                reg [L3_WV_W-1:0] acc_wv;
                integer si;
                always @(*) begin
                    acc_w  = {L3_W_W{1'b0}};
                    acc_wv = {L3_WV_W{1'b0}};
                    for (si = 0; si < N_STATIONS; si = si + 1) begin
                        acc_w  = acc_w  + t_w_bus[(si * WT_W) +: WT_W];
                        acc_wv = acc_wv + t_wv_bus[(si * PROD_W) +: PROD_W];
                    end
                end

                reg [L3_W_W-1:0]  wl3_g;
                reg [L3_WV_W-1:0] pl3_g;
                always @(posedge clk) begin
                    if (rst) begin
                        wl3_g <= {L3_W_W{1'b0}};
                        pl3_g <= {L3_WV_W{1'b0}};
                    end else begin
                        wl3_g <= acc_w;
                        pl3_g <= acc_wv;
                    end
                end

                assign w_l3_flat[((gt * 4 + 0) * L3_W_W) +: L3_W_W]    = wl3_g;
                assign w_l3_flat[((gt * 4 + 1) * L3_W_W) +: L3_W_W]    = {L3_W_W{1'b0}};
                assign w_l3_flat[((gt * 4 + 2) * L3_W_W) +: L3_W_W]    = {L3_W_W{1'b0}};
                assign w_l3_flat[((gt * 4 + 3) * L3_W_W) +: L3_W_W]    = {L3_W_W{1'b0}};
                assign wv_l3_flat[((gt * 4 + 0) * L3_WV_W) +: L3_WV_W] = pl3_g;
                assign wv_l3_flat[((gt * 4 + 1) * L3_WV_W) +: L3_WV_W] = {L3_WV_W{1'b0}};
                assign wv_l3_flat[((gt * 4 + 2) * L3_WV_W) +: L3_WV_W] = {L3_WV_W{1'b0}};
                assign wv_l3_flat[((gt * 4 + 3) * L3_WV_W) +: L3_WV_W] = {L3_WV_W{1'b0}};
            end
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Stage 3: Final 2 Levels of Adder Trees + Registered Per-Target Sums
    // -------------------------------------------------------------------------
    generate
        for (gt = 0; gt < N_TARGETS; gt = gt + 1) begin : gen_s3_t
            wire [L3_W_W-1:0]  qw0 = w_l3_flat[((gt * 4 + 0) * L3_W_W) +: L3_W_W];
            wire [L3_W_W-1:0]  qw1 = w_l3_flat[((gt * 4 + 1) * L3_W_W) +: L3_W_W];
            wire [L3_W_W-1:0]  qw2 = w_l3_flat[((gt * 4 + 2) * L3_W_W) +: L3_W_W];
            wire [L3_W_W-1:0]  qw3 = w_l3_flat[((gt * 4 + 3) * L3_W_W) +: L3_W_W];

            wire [L3_W_W:0]    wl4_0      = {1'b0, qw0} + {1'b0, qw1};
            wire [L3_W_W:0]    wl4_1      = {1'b0, qw2} + {1'b0, qw3};
            wire [SUM_W_W-1:0] sum_w_next = {1'b0, wl4_0} + {1'b0, wl4_1};

            wire [L3_WV_W-1:0]  qp0 = wv_l3_flat[((gt * 4 + 0) * L3_WV_W) +: L3_WV_W];
            wire [L3_WV_W-1:0]  qp1 = wv_l3_flat[((gt * 4 + 1) * L3_WV_W) +: L3_WV_W];
            wire [L3_WV_W-1:0]  qp2 = wv_l3_flat[((gt * 4 + 2) * L3_WV_W) +: L3_WV_W];
            wire [L3_WV_W-1:0]  qp3 = wv_l3_flat[((gt * 4 + 3) * L3_WV_W) +: L3_WV_W];

            wire [L3_WV_W:0]    pl4_0       = {1'b0, qp0} + {1'b0, qp1};
            wire [L3_WV_W:0]    pl4_1       = {1'b0, qp2} + {1'b0, qp3};
            wire [SUM_WV_W-1:0] sum_wv_next = {1'b0, pl4_0} + {1'b0, pl4_1};

            assign sum_w_next_flat[(gt * SUM_W_W) +: SUM_W_W]     = sum_w_next;
            assign sum_wv_next_flat[(gt * SUM_WV_W) +: SUM_WV_W]  = sum_wv_next;

            reg [SUM_W_W-1:0]  sum_w_r;
            reg [SUM_WV_W-1:0] sum_wv_r;

            always @(posedge clk) begin
                if (rst) begin
                    sum_w_r  <= {SUM_W_W{1'b0}};
                    sum_wv_r <= {SUM_WV_W{1'b0}};
                end else if (s2_valid) begin
                    sum_w_r  <= sum_w_next;
                    sum_wv_r <= sum_wv_next;
                end
            end

            assign sum_w_reg_flat[(gt * SUM_W_W) +: SUM_W_W]     = sum_w_r;
            assign sum_wv_reg_flat[(gt * SUM_WV_W) +: SUM_WV_W]  = sum_wv_r;
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Balanced 5-Level Argmax Tournament Tree + 2-Level Field XOR Signature
    // Computed in parallel with Stage 3 final sums and registered on s2_valid
    // so best_target, best_sum_wv, field_xor, and rd_sum_* align on out_valid.
    // -------------------------------------------------------------------------
    wire [4:0]          best_idx_next;
    wire [SUM_WV_W-1:0] best_val_next;
    wire [SUM_WV_W-1:0] field_xor_next;

    generate
        if (N_TARGETS == 24) begin : gen_argmax24
            // Level 1: 24 -> 12
            wire [12*SUM_WV_W-1:0] l1_val;
            wire [12*5-1:0]        l1_idx;
            for (gk = 0; gk < 12; gk = gk + 1) begin : gen_am_l1
                localparam [4:0] IDX_A = 2 * gk;
                localparam [4:0] IDX_B = 2 * gk + 1;
                wire [SUM_WV_W-1:0] va = sum_wv_next_flat[((2*gk) * SUM_WV_W) +: SUM_WV_W];
                wire [SUM_WV_W-1:0] vb = sum_wv_next_flat[((2*gk + 1) * SUM_WV_W) +: SUM_WV_W];
                wire pick_a = (va >= vb);
                assign l1_val[(gk * SUM_WV_W) +: SUM_WV_W] = pick_a ? va : vb;
                assign l1_idx[(gk * 5) +: 5]               = pick_a ? IDX_A : IDX_B;
            end

            // Level 2: 12 -> 6
            wire [6*SUM_WV_W-1:0] l2_val;
            wire [6*5-1:0]        l2_idx;
            for (gk = 0; gk < 6; gk = gk + 1) begin : gen_am_l2
                wire [SUM_WV_W-1:0] va = l1_val[((2*gk) * SUM_WV_W) +: SUM_WV_W];
                wire [SUM_WV_W-1:0] vb = l1_val[((2*gk + 1) * SUM_WV_W) +: SUM_WV_W];
                wire [4:0]          ia = l1_idx[((2*gk) * 5) +: 5];
                wire [4:0]          ib = l1_idx[((2*gk + 1) * 5) +: 5];
                wire pick_a = (va >= vb);
                assign l2_val[(gk * SUM_WV_W) +: SUM_WV_W] = pick_a ? va : vb;
                assign l2_idx[(gk * 5) +: 5]               = pick_a ? ia : ib;
            end

            // Level 3: 6 -> 3
            wire [3*SUM_WV_W-1:0] l3_val;
            wire [3*5-1:0]        l3_idx;
            for (gk = 0; gk < 3; gk = gk + 1) begin : gen_am_l3
                wire [SUM_WV_W-1:0] va = l2_val[((2*gk) * SUM_WV_W) +: SUM_WV_W];
                wire [SUM_WV_W-1:0] vb = l2_val[((2*gk + 1) * SUM_WV_W) +: SUM_WV_W];
                wire [4:0]          ia = l2_idx[((2*gk) * 5) +: 5];
                wire [4:0]          ib = l2_idx[((2*gk + 1) * 5) +: 5];
                wire pick_a = (va >= vb);
                assign l3_val[(gk * SUM_WV_W) +: SUM_WV_W] = pick_a ? va : vb;
                assign l3_idx[(gk * 5) +: 5]               = pick_a ? ia : ib;
            end

            // Level 4: pair (0, 1)
            wire [SUM_WV_W-1:0] v3_0 = l3_val[0*SUM_WV_W +: SUM_WV_W];
            wire [SUM_WV_W-1:0] v3_1 = l3_val[1*SUM_WV_W +: SUM_WV_W];
            wire [SUM_WV_W-1:0] v3_2 = l3_val[2*SUM_WV_W +: SUM_WV_W];
            wire [4:0]          i3_0 = l3_idx[0*5 +: 5];
            wire [4:0]          i3_1 = l3_idx[1*5 +: 5];
            wire [4:0]          i3_2 = l3_idx[2*5 +: 5];

            wire                p4   = (v3_0 >= v3_1);
            wire [SUM_WV_W-1:0] v4_0 = p4 ? v3_0 : v3_1;
            wire [4:0]          i4_0 = p4 ? i3_0 : i3_1;

            // Level 5: final pair
            wire p5 = (v4_0 >= v3_2);
            assign best_val_next = p5 ? v4_0 : v3_2;
            assign best_idx_next = p5 ? i4_0 : i3_2;

            // Balanced 2-level XOR signature across all 24 targets (4 groups of 6)
            wire [4*SUM_WV_W-1:0] xor_wv_g;
            wire [4*SUM_W_W-1:0]  xor_w_g;
            for (gk = 0; gk < 4; gk = gk + 1) begin : gen_xor_g
                assign xor_wv_g[(gk * SUM_WV_W) +: SUM_WV_W] =
                    sum_wv_next_flat[((gk*6 + 0) * SUM_WV_W) +: SUM_WV_W] ^
                    sum_wv_next_flat[((gk*6 + 1) * SUM_WV_W) +: SUM_WV_W] ^
                    sum_wv_next_flat[((gk*6 + 2) * SUM_WV_W) +: SUM_WV_W] ^
                    sum_wv_next_flat[((gk*6 + 3) * SUM_WV_W) +: SUM_WV_W] ^
                    sum_wv_next_flat[((gk*6 + 4) * SUM_WV_W) +: SUM_WV_W] ^
                    sum_wv_next_flat[((gk*6 + 5) * SUM_WV_W) +: SUM_WV_W];

                assign xor_w_g[(gk * SUM_W_W) +: SUM_W_W] =
                    sum_w_next_flat[((gk*6 + 0) * SUM_W_W) +: SUM_W_W] ^
                    sum_w_next_flat[((gk*6 + 1) * SUM_W_W) +: SUM_W_W] ^
                    sum_w_next_flat[((gk*6 + 2) * SUM_W_W) +: SUM_W_W] ^
                    sum_w_next_flat[((gk*6 + 3) * SUM_W_W) +: SUM_W_W] ^
                    sum_w_next_flat[((gk*6 + 4) * SUM_W_W) +: SUM_W_W] ^
                    sum_w_next_flat[((gk*6 + 5) * SUM_W_W) +: SUM_W_W];
            end

            wire [SUM_WV_W-1:0] xor_wv_all =
                xor_wv_g[0*SUM_WV_W +: SUM_WV_W] ^
                xor_wv_g[1*SUM_WV_W +: SUM_WV_W] ^
                xor_wv_g[2*SUM_WV_W +: SUM_WV_W] ^
                xor_wv_g[3*SUM_WV_W +: SUM_WV_W];

            wire [SUM_W_W-1:0] xor_w_all =
                xor_w_g[0*SUM_W_W +: SUM_W_W] ^
                xor_w_g[1*SUM_W_W +: SUM_W_W] ^
                xor_w_g[2*SUM_W_W +: SUM_W_W] ^
                xor_w_g[3*SUM_W_W +: SUM_W_W];

            assign field_xor_next = xor_wv_all ^ {{(SUM_WV_W-SUM_W_W){1'b0}}, xor_w_all};
        end else begin : gen_argmax_generic
            reg [SUM_WV_W-1:0] bv;
            reg [4:0]          bi;
            reg [SUM_WV_W-1:0] fx;
            reg [SUM_WV_W-1:0] cur_wv;
            reg [SUM_W_W-1:0]  cur_w;
            integer ti;
            always @(*) begin
                bv = sum_wv_next_flat[0 +: SUM_WV_W];
                bi = 5'd0;
                fx = {SUM_WV_W{1'b0}};
                for (ti = 0; ti < N_TARGETS; ti = ti + 1) begin
                    cur_wv = sum_wv_next_flat[(ti * SUM_WV_W) +: SUM_WV_W];
                    cur_w  = sum_w_next_flat[(ti * SUM_W_W) +: SUM_W_W];
                    fx     = fx ^ cur_wv ^ {{(SUM_WV_W-SUM_W_W){1'b0}}, cur_w};
                    if (cur_wv > bv) begin
                        bv = cur_wv;
                        bi = ti[4:0];
                    end
                end
            end
            assign best_val_next  = bv;
            assign best_idx_next  = bi;
            assign field_xor_next = fx;
        end
    endgenerate

    always @(posedge clk) begin
        if (rst) begin
            best_target <= 5'd0;
            best_sum_wv <= {SUM_WV_W{1'b0}};
            field_xor   <= {SUM_WV_W{1'b0}};
        end else if (s2_valid) begin
            best_target <= best_idx_next;
            best_sum_wv <= best_val_next;
            field_xor   <= field_xor_next;
        end
    end

    // -------------------------------------------------------------------------
    // Narrow Target Readout Multiplexer (returns 0 if rd_target >= N_TARGETS)
    // -------------------------------------------------------------------------
    reg [SUM_W_W-1:0]  rd_sum_w_r;
    reg [SUM_WV_W-1:0] rd_sum_wv_r;
    integer rt;
    always @(*) begin
        rd_sum_w_r  = {SUM_W_W{1'b0}};
        rd_sum_wv_r = {SUM_WV_W{1'b0}};
        for (rt = 0; rt < N_TARGETS; rt = rt + 1) begin
            if (rd_target == rt[4:0]) begin
                rd_sum_w_r  = sum_w_reg_flat[(rt * SUM_W_W) +: SUM_W_W];
                rd_sum_wv_r = sum_wv_reg_flat[(rt * SUM_WV_W) +: SUM_WV_W];
            end
        end
    end
    assign rd_sum_w  = rd_sum_w_r;
    assign rd_sum_wv = rd_sum_wv_r;

endmodule
