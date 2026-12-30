`timescale 1ns/1ps

// =============================================================================
// Hardware Tableau Simplex Linear Programming Solver (Q16.16 Fixed-Point)
// =============================================================================
// Solves canonical LP: maximize c^T x  subject to  A x <= b, x >= 0 (b >= 0)
//
// Architecture:
//   - Banked Synchronous BRAM Tableau: (N_ROWS+1) x PAR_COLS independent 1R1W
//     synchronous RAMs (default 65 x 4 = 260 banks of 32 x 32b), delivering
//     PAR_COLS columns across all 65 rows simultaneously every cycle.
//   - Phase 1 (Entering-Column Pricing): scans Row 0 at PAR_COLS cols/cycle
//     with selectable Dantzig (most-negative reduced cost) or Bland (lowest
//     column index < -RC_EPS) pricing rule.
//   - Phase 2 (Cross-Multiplied Min-Ratio Tournament Tree): 6-stage pipelined
//     64-way binary reduction tree comparing rhs[A]*a[B][pcol] vs
//     rhs[B]*a[A][pcol] with zero division (63 nodes x 2 = 126 signed 32x32
//     multipliers) and exact tie-breaking by lowest basis index (Bland) or
//     lowest row index (Dantzig).
//   - Phase 3 (Iterative Restoring Reciprocal): 34-cycle restoring divider
//     computing rounded Q16.16 inv_pivot = round(2^32 / a[prow][pcol]).
//   - Phase 4 (Parallel Gauss-Jordan Pivot Update): 65 dedicated signed 32x32
//     multipliers compute row factors factor[r] = a[r][pcol] * inv_pivot,
//     followed by a 65 x 4 = 260 signed 32x32 multiplier streaming pipeline
//     updating all active columns at 4 columns/cycle across all 65 rows.
// =============================================================================

module simplex_ram #(
    parameter DEPTH  = 32,
    parameter WIDTH  = 32,
    parameter ADDR_W = 5
) (
    input  wire                    clk,
    input  wire                    we,
    input  wire [ADDR_W-1:0]       waddr,
    input  wire signed [WIDTH-1:0] wdata,
    input  wire [ADDR_W-1:0]       raddr,
    output reg  signed [WIDTH-1:0] rdata
);
    reg signed [WIDTH-1:0] mem [0:DEPTH-1];

    always @(posedge clk) begin
        if (we) begin
            mem[waddr] <= wdata;
        end
        rdata <= mem[raddr];
    end
endmodule

module simplex_ratio_cmp #(
    parameter DATA_W = 32,
    parameter ROW_W  = 6,
    parameter KEY_W  = 7
) (
    input  wire                     clk,
    input  wire                     rst_n,
    input  wire                     a_valid,
    input  wire signed [DATA_W-1:0] a_rhs,
    input  wire signed [DATA_W-1:0] a_piv,
    input  wire [ROW_W-1:0]         a_row,
    input  wire [KEY_W-1:0]         a_key,
    input  wire                     b_valid,
    input  wire signed [DATA_W-1:0] b_rhs,
    input  wire signed [DATA_W-1:0] b_piv,
    input  wire [ROW_W-1:0]         b_row,
    input  wire [KEY_W-1:0]         b_key,
    output reg                      o_valid,
    output reg  signed [DATA_W-1:0] o_rhs,
    output reg  signed [DATA_W-1:0] o_piv,
    output reg  [ROW_W-1:0]         o_row,
    output reg  [KEY_W-1:0]         o_key
);
    wire signed [2*DATA_W-1:0] prod_a = a_rhs * b_piv;
    wire signed [2*DATA_W-1:0] prod_b = b_rhs * a_piv;

    wire a_lt_b = (prod_a < prod_b);
    wire a_eq_b = (prod_a == prod_b);
    wire key_lt = (a_key < b_key);
    wire pick_a = a_valid && (!b_valid || a_lt_b || (a_eq_b && key_lt));

    always @(posedge clk) begin
        if (!rst_n) begin
            o_valid <= 1'b0;
            o_rhs   <= {DATA_W{1'b0}};
            o_piv   <= {DATA_W{1'b0}};
            o_row   <= {ROW_W{1'b0}};
            o_key   <= {KEY_W{1'b0}};
        end else begin
            o_valid <= a_valid | b_valid;
            if (pick_a) begin
                o_rhs <= a_rhs;
                o_piv <= a_piv;
                o_row <= a_row;
                o_key <= a_key;
            end else begin
                o_rhs <= b_rhs;
                o_piv <= b_piv;
                o_row <= b_row;
                o_key <= b_key;
            end
        end
    end
endmodule

module simplex_q16_mul_sat #(
    parameter DATA_W = 32,
    parameter FRAC_W = 16
) (
    input  wire signed [DATA_W-1:0] a,
    input  wire signed [DATA_W-1:0] b,
    output wire signed [DATA_W-1:0] y
);
    localparam SHIFT_W = 2 * DATA_W - FRAC_W;
    localparam signed [DATA_W-1:0] MAX_POS = {1'b0, {(DATA_W-1){1'b1}}};
    localparam signed [DATA_W-1:0] MAX_NEG = {1'b1, {(DATA_W-1){1'b0}}};

    wire signed [2*DATA_W-1:0] prod = a * b;
    wire signed [SHIFT_W-1:0]  rnd  = prod[2*DATA_W-1:FRAC_W] + {{(SHIFT_W-1){1'b0}}, prod[FRAC_W-1]};

    wire ovf_pos = (!rnd[SHIFT_W-1]) && (|rnd[SHIFT_W-2:DATA_W-1]);
    wire ovf_neg = ( rnd[SHIFT_W-1]) && (!(&rnd[SHIFT_W-2:DATA_W-1]));

    assign y = ovf_pos ? MAX_POS :
               ovf_neg ? MAX_NEG :
                         rnd[DATA_W-1:0];
endmodule

module simplex_lp_solver #(
    parameter N_ROWS    = 64,
    parameter N_COLS    = 128,
    parameter PAR_COLS  = 4,
    parameter DATA_W    = 32,
    parameter FRAC_W    = 16,
    parameter ROW_W     = 7,
    parameter ROW_IDX_W = 6,
    parameter COL_W     = 7,
    parameter PAR_W     = 2,
    parameter GRP_W     = 5,
    parameter TREE_STAGES = 6,
    parameter signed [DATA_W-1:0] RC_EPS    = 32'sd32,
    parameter signed [DATA_W-1:0] PIVOT_EPS = 32'sd64
) (
    input  wire                     clk,
    input  wire                     rst_n,
    input  wire                     start,
    input  wire                     cfg_bland_rule,
    input  wire [ROW_W-1:0]         n_rows_cfg,
    input  wire [COL_W:0]           n_cols_cfg,
    input  wire [11:0]              max_iters,
    input  wire                     tab_we,
    input  wire                     basis_we,
    input  wire [ROW_W-1:0]         tab_row,
    input  wire [COL_W-1:0]         tab_col,
    input  wire signed [DATA_W-1:0] tab_wdata,
    input  wire [1:0]               rd_sel,
    output reg                      done,
    output reg  [1:0]               status,
    output reg  [15:0]              iter_cnt,
    output reg  signed [DATA_W-1:0] obj_val,
    output reg  [15:0]              rd_data
);
    localparam N_TOTAL_ROWS = N_ROWS + 1;
    localparam N_GROUPS     = N_COLS >> PAR_W;
    localparam TREE_SLOTS   = 2 * N_ROWS - 1;
    localparam TREE_ROOT    = 2 * N_ROWS - 2;

    localparam [ROW_W-1:0] N_ROWS_U      = N_ROWS;
    localparam [COL_W-1:0] N_COLS_M1_U   = N_COLS - 1;
    localparam [3:0]       TREE_STAGES_U = TREE_STAGES;

    localparam signed [DATA_W-1:0] ONE_FX  = 32'sd1 <<< FRAC_W;
    localparam signed [DATA_W-1:0] MAX_POS = {1'b0, {(DATA_W-1){1'b1}}};
    localparam signed [DATA_W-1:0] MAX_NEG = {1'b1, {(DATA_W-1){1'b0}}};
    localparam signed [DATA_W-1:0] NEG_RC_EPS = -RC_EPS;

    localparam [1:0] STATUS_OPTIMAL   = 2'd0;
    localparam [1:0] STATUS_UNBOUNDED = 2'd1;
    localparam [1:0] STATUS_MAX_ITER  = 2'd2;

    localparam [3:0] S_IDLE          = 4'd0;
    localparam [3:0] S_PRICE_INIT    = 4'd1;
    localparam [3:0] S_PRICE_SCAN    = 4'd2;
    localparam [3:0] S_RATIO_RD_PCOL = 4'd3;
    localparam [3:0] S_RATIO_RD_RHS  = 4'd4;
    localparam [3:0] S_RATIO_LOAD    = 4'd5;
    localparam [3:0] S_RATIO_PIPE    = 4'd6;
    localparam [3:0] S_RECIP_RUN     = 4'd7;
    localparam [3:0] S_RECIP_DONE    = 4'd8;
    localparam [3:0] S_GJ_FACTORS    = 4'd9;
    localparam [3:0] S_GJ_STREAM     = 4'd10;
    localparam [3:0] S_GJ_COMMIT     = 4'd11;

    // -------------------------------------------------------------------------
    // Control & Configuration Registers
    // -------------------------------------------------------------------------
    reg [3:0]           state;
    reg [ROW_W-1:0]     r_n_rows;
    reg [COL_W-1:0]     r_rhs_col;
    reg [GRP_W-1:0]     r_rhs_grp;
    reg [PAR_W-1:0]     r_rhs_lane;
    reg [GRP_W-1:0]     r_last_grp;
    reg [11:0]          r_max_iters;
    reg                 r_bland;

    // Phase 1 Pricing Registers
    reg [GRP_W-1:0]          price_rd_grp;
    reg                      price_rd_done;
    reg                      price_v1;
    reg [GRP_W-1:0]          price_grp1;
    reg                      price_found;
    reg signed [DATA_W-1:0]  price_best_rc;
    reg [COL_W-1:0]          price_best_col;

    // Pivot selection registers
    reg [COL_W-1:0]          pcol;
    wire [GRP_W-1:0]         pcol_grp  = pcol[COL_W-1:PAR_W];
    wire [PAR_W-1:0]         pcol_lane = pcol[PAR_W-1:0];
    reg [ROW_W-1:0]          prow;
    reg [ROW_IDX_W-1:0]      prow_cidx;

    // Phase 2 Tournament counter & column buffers (packed flat registers)
    reg [3:0]                              tree_cnt;
    reg [N_TOTAL_ROWS*DATA_W-1:0]          pcol_val_flat;
    reg [N_ROWS*DATA_W-1:0]                rhs_val_flat;
    reg [N_ROWS*COL_W-1:0]                 basis_flat;

    // Phase 3 Restoring Divider Registers (34 cycles)
    reg [DATA_W-1:0]         div_denom;
    reg [DATA_W:0]           div_rem;
    reg [DATA_W+1:0]         div_quot;
    reg [5:0]                div_cnt;
    reg signed [DATA_W-1:0]  inv_pivot;

    // Phase 4 Gauss-Jordan Pipeline Control & Buffers
    reg [N_TOTAL_ROWS*DATA_W-1:0]          factor_flat;
    reg [GRP_W-1:0]                        gj_rd_grp;
    reg                                    gj_rd_done;
    reg                                    gj_v0, gj_v1, gj_v2;
    reg [GRP_W-1:0]                        gj_grp0, gj_grp1, gj_grp2;
    reg [PAR_COLS*DATA_W-1:0]              pivot_row_s1_flat;
    reg [N_TOTAL_ROWS*PAR_COLS*DATA_W-1:0] old_val_s1_flat;
    reg [N_TOTAL_ROWS*PAR_COLS*DATA_W-1:0] old_val_s2_flat;
    reg [N_TOTAL_ROWS*PAR_COLS*DATA_W-1:0] prod_s2_flat;

    // Host read pipeline registers
    reg [ROW_W-1:0]          host_row_d1;
    reg [PAR_W-1:0]          host_lane_d1;
    reg [1:0]                host_sel_d1;

    // -------------------------------------------------------------------------
    // Shared BRAM Read Address Mux
    // -------------------------------------------------------------------------
    reg [GRP_W-1:0] bram_raddr;
    always @* begin
        case (state)
            S_PRICE_SCAN:    bram_raddr = price_rd_grp;
            S_RATIO_RD_PCOL: bram_raddr = pcol_grp;
            S_RATIO_RD_RHS:  bram_raddr = r_rhs_grp;
            S_GJ_STREAM:     bram_raddr = gj_rd_grp;
            default:         bram_raddr = tab_col[COL_W-1:PAR_W];
        endcase
    end

    wire [GRP_W-1:0] bram_waddr = (state == S_GJ_STREAM) ? gj_grp2 : tab_col[COL_W-1:PAR_W];

    // -------------------------------------------------------------------------
    // Banked Synchronous BRAM Tableau (65 rows x 4 col-banks x 32x32b)
    // and Parallel Gauss-Jordan 65 x 4 Multiply-Subtract Datapath
    // -------------------------------------------------------------------------
    wire [N_TOTAL_ROWS*PAR_COLS*DATA_W-1:0] bram_rdata_flat;
    wire [N_TOTAL_ROWS*DATA_W-1:0]          factor_calc_flat;

    genvar gr, gp;
    generate
        for (gr = 0; gr < N_TOTAL_ROWS; gr = gr + 1) begin : gen_row
            localparam [ROW_W-1:0] GR_U = gr;
            wire signed [DATA_W-1:0] pcol_val_r = pcol_val_flat[gr*DATA_W +: DATA_W];
            wire signed [DATA_W-1:0] factor_r   = factor_flat[gr*DATA_W +: DATA_W];
            wire signed [DATA_W-1:0] f_calc_r;

            // 65 dedicated signed 32x32 multipliers for row factors
            simplex_q16_mul_sat #(
                .DATA_W(DATA_W),
                .FRAC_W(FRAC_W)
            ) u_factor_mul (
                .a (pcol_val_r),
                .b (inv_pivot),
                .y (f_calc_r)
            );

            assign factor_calc_flat[gr*DATA_W +: DATA_W] = f_calc_r;

            wire is_prow_r    = (prow == GR_U);
            wire row_active_r = (GR_U <= r_n_rows);

            for (gp = 0; gp < PAR_COLS; gp = gp + 1) begin : gen_col_bank
                localparam IDX = gr * PAR_COLS + gp;
                localparam [PAR_W-1:0] GP_U = gp;

                wire signed [DATA_W-1:0] piv_s1_p   = pivot_row_s1_flat[gp*DATA_W +: DATA_W];
                wire signed [DATA_W-1:0] old_s2_rp  = old_val_s2_flat[IDX*DATA_W +: DATA_W];
                wire signed [DATA_W-1:0] prod_s2_rp = prod_s2_flat[IDX*DATA_W +: DATA_W];
                wire signed [DATA_W-1:0] gj_mul_rp;

                // 65 x 4 = 260 parallel signed 32x32 multipliers for Gauss-Jordan update
                simplex_q16_mul_sat #(
                    .DATA_W(DATA_W),
                    .FRAC_W(FRAC_W)
                ) u_gj_mul (
                    .a (factor_r),
                    .b (piv_s1_p),
                    .y (gj_mul_rp)
                );

                // Stage 3: Saturating subtraction + pivot row + exact unit vector on pcol
                wire signed [DATA_W:0] sub_ext = {old_s2_rp[DATA_W-1], old_s2_rp} - {prod_s2_rp[DATA_W-1], prod_s2_rp};
                wire signed [DATA_W-1:0] sub_sat =
                    (sub_ext[DATA_W:DATA_W-1] == 2'b01) ? MAX_POS :
                    (sub_ext[DATA_W:DATA_W-1] == 2'b10) ? MAX_NEG :
                                                          sub_ext[DATA_W-1:0];

                wire is_pcol_rp = (gj_grp2 == pcol_grp) && (pcol_lane == GP_U);
                wire signed [DATA_W-1:0] gj_new_rp =
                    is_pcol_rp ? (is_prow_r ? ONE_FX : {DATA_W{1'b0}}) :
                    is_prow_r  ? prod_s2_rp :
                                 sub_sat;

                wire host_we_rp = (state == S_IDLE) && tab_we &&
                                  (tab_row == GR_U) &&
                                  (tab_col[PAR_W-1:0] == GP_U);
                wire gj_we_rp   = (state == S_GJ_STREAM) && gj_v2 && row_active_r;
                wire bank_we    = host_we_rp || gj_we_rp;
                wire signed [DATA_W-1:0] bank_wdata = (state == S_GJ_STREAM) ? gj_new_rp : tab_wdata;
                wire signed [DATA_W-1:0] bank_rdata;

                simplex_ram #(
                    .DEPTH  (N_GROUPS),
                    .WIDTH  (DATA_W),
                    .ADDR_W (GRP_W)
                ) u_tab_ram (
                    .clk   (clk),
                    .we    (bank_we),
                    .waddr (bram_waddr),
                    .wdata (bank_wdata),
                    .raddr (bram_raddr),
                    .rdata (bank_rdata)
                );

                assign bram_rdata_flat[IDX*DATA_W +: DATA_W] = bank_rdata;

                always @(posedge clk) begin
                    old_val_s1_flat[IDX*DATA_W +: DATA_W] <= bank_rdata;
                    old_val_s2_flat[IDX*DATA_W +: DATA_W] <= old_val_s1_flat[IDX*DATA_W +: DATA_W];
                    prod_s2_flat[IDX*DATA_W +: DATA_W]    <= gj_mul_rp;
                end
            end
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Shared 65-to-1 Row Mux (4 lanes) for Pivot Row Extraction & Host Readout
    // -------------------------------------------------------------------------
    wire [ROW_W-1:0] row_mux_sel = (state == S_GJ_STREAM) ? prow : host_row_d1;
    reg [PAR_COLS*DATA_W-1:0] mux_row_word_flat;

    integer mr, mp;
    always @* begin
        mux_row_word_flat = {(PAR_COLS*DATA_W){1'b0}};
        for (mr = 0; mr < N_TOTAL_ROWS; mr = mr + 1) begin
            if (row_mux_sel == mr[ROW_W-1:0]) begin
                for (mp = 0; mp < PAR_COLS; mp = mp + 1) begin
                    mux_row_word_flat[mp*DATA_W +: DATA_W] =
                        bram_rdata_flat[(mr*PAR_COLS + mp)*DATA_W +: DATA_W];
                end
            end
        end
    end

    // Selected host tableau word and basis word
    wire [DATA_W-1:0] host_tab_word = mux_row_word_flat[host_lane_d1*DATA_W +: DATA_W];
    reg  [COL_W-1:0]  host_basis_word;
    integer mb;
    always @* begin
        host_basis_word = {COL_W{1'b0}};
        for (mb = 0; mb < N_ROWS; mb = mb + 1) begin
            if (host_row_d1[ROW_IDX_W-1:0] == mb[ROW_IDX_W-1:0]) begin
                host_basis_word = basis_flat[mb*COL_W +: COL_W];
            end
        end
    end

    // -------------------------------------------------------------------------
    // Phase 1: Row 0 4-Way Parallel Entering-Column Pricing Combinational Tree
    // -------------------------------------------------------------------------
    wire signed [DATA_W-1:0] row0_w0 = bram_rdata_flat[0*DATA_W +: DATA_W];
    wire signed [DATA_W-1:0] row0_w1 = bram_rdata_flat[1*DATA_W +: DATA_W];
    wire signed [DATA_W-1:0] row0_w2 = bram_rdata_flat[2*DATA_W +: DATA_W];
    wire signed [DATA_W-1:0] row0_w3 = bram_rdata_flat[3*DATA_W +: DATA_W];

    wire [COL_W-1:0] c0 = {price_grp1, 2'd0};
    wire [COL_W-1:0] c1 = {price_grp1, 2'd1};
    wire [COL_W-1:0] c2 = {price_grp1, 2'd2};
    wire [COL_W-1:0] c3 = {price_grp1, 2'd3};

    wire e0 = (c0 < r_rhs_col) && (row0_w0 < NEG_RC_EPS);
    wire e1 = (c1 < r_rhs_col) && (row0_w1 < NEG_RC_EPS);
    wire e2 = (c2 < r_rhs_col) && (row0_w2 < NEG_RC_EPS);
    wire e3 = (c3 < r_rhs_col) && (row0_w3 < NEG_RC_EPS);

    // Pair (0,1)
    wire p01_pick0 = e0 && (!e1 || r_bland || (row0_w0 <= row0_w1));
    wire p01_v     = e0 | e1;
    wire signed [DATA_W-1:0] p01_rc  = p01_pick0 ? row0_w0 : row0_w1;
    wire [COL_W-1:0]         p01_col = p01_pick0 ? c0 : c1;

    // Pair (2,3)
    wire p23_pick2 = e2 && (!e3 || r_bland || (row0_w2 <= row0_w3));
    wire p23_v     = e2 | e3;
    wire signed [DATA_W-1:0] p23_rc  = p23_pick2 ? row0_w2 : row0_w3;
    wire [COL_W-1:0]         p23_col = p23_pick2 ? c2 : c3;

    // Group winner across 4 lanes
    wire grp_pick01 = p01_v && (!p23_v || r_bland || (p01_rc <= p23_rc));
    wire grp_win_v  = p01_v | p23_v;
    wire signed [DATA_W-1:0] grp_win_rc  = grp_pick01 ? p01_rc  : p23_rc;
    wire [COL_W-1:0]         grp_win_col = grp_pick01 ? p01_col : p23_col;

    // Combine group winner with running best
    wire take_grp = grp_win_v && (!price_found || (!r_bland && (grp_win_rc < price_best_rc)));
    wire next_price_found = price_found | grp_win_v;
    wire signed [DATA_W-1:0] next_price_rc  = take_grp ? grp_win_rc  : price_best_rc;
    wire [COL_W-1:0]         next_price_col = take_grp ? grp_win_col : price_best_col;

    wire signed [DATA_W-1:0] row0_rhs_word =
        (r_rhs_lane == 2'd0) ? row0_w0 :
        (r_rhs_lane == 2'd1) ? row0_w1 :
        (r_rhs_lane == 2'd2) ? row0_w2 :
                               row0_w3;

    // -------------------------------------------------------------------------
    // Phase 2: 6-Stage Pipelined 64-Way Cross-Multiplied Min-Ratio Tree
    // -------------------------------------------------------------------------
    wire [TREE_SLOTS-1:0]             t_valid;
    wire [TREE_SLOTS*DATA_W-1:0]      t_rhs_flat;
    wire [TREE_SLOTS*DATA_W-1:0]      t_piv_flat;
    wire [TREE_SLOTS*ROW_IDX_W-1:0]   t_row_flat;
    wire [TREE_SLOTS*COL_W-1:0]       t_key_flat;

    genvar gi, gs, gk;
    generate
        // Stage 0: 64 constraint-row leaves (tableau rows 1..N_ROWS)
        for (gi = 0; gi < N_ROWS; gi = gi + 1) begin : gen_tree_leaf
            localparam [ROW_IDX_W-1:0] GI_U = gi;
            wire signed [DATA_W-1:0] piv_i = pcol_val_flat[(gi+1)*DATA_W +: DATA_W];
            wire signed [DATA_W-1:0] rhs_i = rhs_val_flat[gi*DATA_W +: DATA_W];
            wire [COL_W-1:0]         bas_i = basis_flat[gi*COL_W +: COL_W];

            wire leaf_valid = ({1'b0, GI_U} < r_n_rows) && (piv_i > PIVOT_EPS);
            wire signed [DATA_W-1:0] leaf_rhs = (rhs_i < 32'sd0) ? 32'sd0 : rhs_i;
            wire [COL_W-1:0]         leaf_key = r_bland ? bas_i : {1'b0, GI_U};

            assign t_valid[gi]                           = leaf_valid;
            assign t_rhs_flat[gi*DATA_W +: DATA_W]       = leaf_rhs;
            assign t_piv_flat[gi*DATA_W +: DATA_W]       = piv_i;
            assign t_row_flat[gi*ROW_IDX_W +: ROW_IDX_W] = GI_U;
            assign t_key_flat[gi*COL_W +: COL_W]         = leaf_key;
        end

        // Stages 1..TREE_STAGES: 32 + 16 + 8 + 4 + 2 + 1 = 63 pipelined comparators
        for (gs = 0; gs < TREE_STAGES; gs = gs + 1) begin : gen_tree_stage
            localparam NODES   = N_ROWS >> (gs + 1);
            localparam IN_OFF  = (2 * N_ROWS) - ((2 * N_ROWS) >> gs);
            localparam OUT_OFF = (2 * N_ROWS) - (N_ROWS >> gs);

            for (gk = 0; gk < NODES; gk = gk + 1) begin : gen_tree_node
                localparam A_IDX = IN_OFF + 2 * gk;
                localparam B_IDX = IN_OFF + 2 * gk + 1;
                localparam O_IDX = OUT_OFF + gk;

                simplex_ratio_cmp #(
                    .DATA_W (DATA_W),
                    .ROW_W  (ROW_IDX_W),
                    .KEY_W  (COL_W)
                ) u_ratio_cmp (
                    .clk     (clk),
                    .rst_n   (rst_n),
                    .a_valid (t_valid[A_IDX]),
                    .a_rhs   (t_rhs_flat[A_IDX*DATA_W +: DATA_W]),
                    .a_piv   (t_piv_flat[A_IDX*DATA_W +: DATA_W]),
                    .a_row   (t_row_flat[A_IDX*ROW_IDX_W +: ROW_IDX_W]),
                    .a_key   (t_key_flat[A_IDX*COL_W +: COL_W]),
                    .b_valid (t_valid[B_IDX]),
                    .b_rhs   (t_rhs_flat[B_IDX*DATA_W +: DATA_W]),
                    .b_piv   (t_piv_flat[B_IDX*DATA_W +: DATA_W]),
                    .b_row   (t_row_flat[B_IDX*ROW_IDX_W +: ROW_IDX_W]),
                    .b_key   (t_key_flat[B_IDX*COL_W +: COL_W]),
                    .o_valid (t_valid[O_IDX]),
                    .o_rhs   (t_rhs_flat[O_IDX*DATA_W +: DATA_W]),
                    .o_piv   (t_piv_flat[O_IDX*DATA_W +: DATA_W]),
                    .o_row   (t_row_flat[O_IDX*ROW_IDX_W +: ROW_IDX_W]),
                    .o_key   (t_key_flat[O_IDX*COL_W +: COL_W])
                );
            end
        end
    endgenerate

    wire                      root_valid = t_valid[TREE_ROOT];
    wire signed [DATA_W-1:0]  root_piv   = t_piv_flat[TREE_ROOT*DATA_W +: DATA_W];
    wire [ROW_IDX_W-1:0]      root_row   = t_row_flat[TREE_ROOT*ROW_IDX_W +: ROW_IDX_W];

    // -------------------------------------------------------------------------
    // Basis Register Array (64 x COL_W FFs, constant-index updates)
    // -------------------------------------------------------------------------
    generate
        for (gi = 0; gi < N_ROWS; gi = gi + 1) begin : gen_basis_reg
            localparam [ROW_IDX_W-1:0] GI_U = gi;
            always @(posedge clk) begin
                if (!rst_n) begin
                    basis_flat[gi*COL_W +: COL_W] <= {COL_W{1'b0}};
                end else if (state == S_IDLE && basis_we &&
                             (tab_row[ROW_IDX_W-1:0] == GI_U)) begin
                    basis_flat[gi*COL_W +: COL_W] <= tab_wdata[COL_W-1:0];
                end else if (state == S_GJ_COMMIT &&
                             (prow_cidx == GI_U)) begin
                    basis_flat[gi*COL_W +: COL_W] <= pcol;
                end
            end
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Per-Row Buffers: pcol_val[0..64], rhs_val[0..63], factor[0..64]
    // -------------------------------------------------------------------------
    generate
        for (gr = 0; gr < N_TOTAL_ROWS; gr = gr + 1) begin : gen_row_bufs
            localparam [ROW_W-1:0] GR_U = gr;
            wire signed [DATA_W-1:0] r_lane0 = bram_rdata_flat[(gr*PAR_COLS + 0)*DATA_W +: DATA_W];
            wire signed [DATA_W-1:0] r_lane1 = bram_rdata_flat[(gr*PAR_COLS + 1)*DATA_W +: DATA_W];
            wire signed [DATA_W-1:0] r_lane2 = bram_rdata_flat[(gr*PAR_COLS + 2)*DATA_W +: DATA_W];
            wire signed [DATA_W-1:0] r_lane3 = bram_rdata_flat[(gr*PAR_COLS + 3)*DATA_W +: DATA_W];

            wire signed [DATA_W-1:0] r_pcol_word =
                (pcol_lane == 2'd0) ? r_lane0 :
                (pcol_lane == 2'd1) ? r_lane1 :
                (pcol_lane == 2'd2) ? r_lane2 :
                                      r_lane3;

            wire signed [DATA_W-1:0] r_rhs_word =
                (r_rhs_lane == 2'd0) ? r_lane0 :
                (r_rhs_lane == 2'd1) ? r_lane1 :
                (r_rhs_lane == 2'd2) ? r_lane2 :
                                       r_lane3;

            always @(posedge clk) begin
                if (!rst_n) begin
                    pcol_val_flat[gr*DATA_W +: DATA_W] <= {DATA_W{1'b0}};
                    factor_flat[gr*DATA_W +: DATA_W]   <= {DATA_W{1'b0}};
                end else begin
                    if (state == S_RATIO_RD_RHS) begin
                        pcol_val_flat[gr*DATA_W +: DATA_W] <= r_pcol_word;
                    end
                    if (state == S_GJ_FACTORS) begin
                        if (prow == GR_U) begin
                            factor_flat[gr*DATA_W +: DATA_W] <= inv_pivot;
                        end else begin
                            factor_flat[gr*DATA_W +: DATA_W] <= factor_calc_flat[gr*DATA_W +: DATA_W];
                        end
                    end
                end
            end

            if (gr > 0) begin : gen_rhs_buf
                always @(posedge clk) begin
                    if (!rst_n) begin
                        rhs_val_flat[(gr-1)*DATA_W +: DATA_W] <= {DATA_W{1'b0}};
                    end else if (state == S_RATIO_LOAD) begin
                        rhs_val_flat[(gr-1)*DATA_W +: DATA_W] <= r_rhs_word;
                    end
                end
            end
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Phase 3 Restoring Divider Combinational Step
    // -------------------------------------------------------------------------
    wire             div_in_bit = (div_cnt == 6'd0) ? 1'b1 : 1'b0;
    wire [DATA_W:0]  div_trial  = {div_rem[DATA_W-1:0], div_in_bit};
    wire [DATA_W+1:0] div_sub   = {1'b0, div_trial} - {2'b00, div_denom};
    wire [DATA_W+1:0] recip_rnd = {1'b0, div_quot[DATA_W+1:1]} + {{(DATA_W+1){1'b0}}, div_quot[0]};

    // Config helpers on start
    wire [COL_W:0]   cfg_rhs_ext = n_cols_cfg - {{COL_W{1'b0}}, 1'b1};
    wire [COL_W-1:0] cfg_rhs_col = cfg_rhs_ext[COL_W-1:0];

    // -------------------------------------------------------------------------
    // Main Control FSM & Registered Readout
    // -------------------------------------------------------------------------
    always @(posedge clk) begin
        if (!rst_n) begin
            state             <= S_IDLE;
            done              <= 1'b0;
            status            <= STATUS_OPTIMAL;
            iter_cnt          <= 16'd0;
            obj_val           <= {DATA_W{1'b0}};
            rd_data           <= 16'd0;
            r_n_rows          <= N_ROWS_U;
            r_rhs_col         <= N_COLS_M1_U;
            r_rhs_grp         <= {GRP_W{1'b1}};
            r_rhs_lane        <= {PAR_W{1'b1}};
            r_last_grp        <= {GRP_W{1'b1}};
            r_max_iters       <= 12'd1024;
            r_bland           <= 1'b0;
            price_rd_grp      <= {GRP_W{1'b0}};
            price_rd_done     <= 1'b0;
            price_v1          <= 1'b0;
            price_grp1        <= {GRP_W{1'b0}};
            price_found       <= 1'b0;
            price_best_rc     <= MAX_POS;
            price_best_col    <= {COL_W{1'b0}};
            pcol              <= {COL_W{1'b0}};
            prow              <= {{(ROW_W-1){1'b0}}, 1'b1};
            prow_cidx         <= {ROW_IDX_W{1'b0}};
            tree_cnt          <= 4'd0;
            div_denom         <= {DATA_W{1'b0}};
            div_rem           <= {(DATA_W+1){1'b0}};
            div_quot          <= {(DATA_W+2){1'b0}};
            div_cnt           <= 6'd0;
            inv_pivot         <= ONE_FX;
            gj_rd_grp         <= {GRP_W{1'b0}};
            gj_rd_done        <= 1'b0;
            gj_v0             <= 1'b0;
            gj_v1             <= 1'b0;
            gj_v2             <= 1'b0;
            gj_grp0           <= {GRP_W{1'b0}};
            gj_grp1           <= {GRP_W{1'b0}};
            gj_grp2           <= {GRP_W{1'b0}};
            pivot_row_s1_flat <= {(PAR_COLS*DATA_W){1'b0}};
            host_row_d1       <= {ROW_W{1'b0}};
            host_lane_d1      <= {PAR_W{1'b0}};
            host_sel_d1       <= 2'd0;
        end else begin
            // Host readout pipeline (2-cycle latency in S_IDLE)
            host_row_d1  <= tab_row;
            host_lane_d1 <= tab_col[PAR_W-1:0];
            host_sel_d1  <= rd_sel;
            case (host_sel_d1)
                2'd0:    rd_data <= host_tab_word[15:0];
                2'd1:    rd_data <= host_tab_word[31:16];
                2'd2:    rd_data <= {{(16-COL_W){1'b0}}, host_basis_word};
                default: rd_data <= 16'd0;
            endcase

            // Gauss-Jordan Stage 1 pivot-row register
            pivot_row_s1_flat <= mux_row_word_flat;

            case (state)
                S_IDLE: begin
                    if (start) begin
                        done        <= 1'b0;
                        iter_cnt    <= 16'd0;
                        r_n_rows    <= n_rows_cfg;
                        r_rhs_col   <= cfg_rhs_col;
                        r_rhs_grp   <= cfg_rhs_col[COL_W-1:PAR_W];
                        r_rhs_lane  <= cfg_rhs_col[PAR_W-1:0];
                        r_last_grp  <= cfg_rhs_col[COL_W-1:PAR_W];
                        r_max_iters <= max_iters;
                        r_bland     <= cfg_bland_rule;
                        state       <= S_PRICE_INIT;
                    end
                end

                S_PRICE_INIT: begin
                    price_rd_grp   <= {GRP_W{1'b0}};
                    price_rd_done  <= 1'b0;
                    price_v1       <= 1'b0;
                    price_grp1     <= {GRP_W{1'b0}};
                    price_found    <= 1'b0;
                    price_best_rc  <= MAX_POS;
                    price_best_col <= {COL_W{1'b0}};
                    state          <= S_PRICE_SCAN;
                end

                S_PRICE_SCAN: begin
                    if (!price_rd_done) begin
                        price_v1   <= 1'b1;
                        price_grp1 <= price_rd_grp;
                        if (price_rd_grp == r_last_grp) begin
                            price_rd_done <= 1'b1;
                        end else begin
                            price_rd_grp <= price_rd_grp + {{(GRP_W-1){1'b0}}, 1'b1};
                        end
                    end else begin
                        price_v1 <= 1'b0;
                    end

                    if (price_v1) begin
                        if (price_grp1 == r_rhs_grp) begin
                            obj_val <= row0_rhs_word;
                        end
                        price_found    <= next_price_found;
                        price_best_rc  <= next_price_rc;
                        price_best_col <= next_price_col;

                        if (price_grp1 == r_last_grp) begin
                            if (!next_price_found) begin
                                status <= STATUS_OPTIMAL;
                                done   <= 1'b1;
                                state  <= S_IDLE;
                            end else if (iter_cnt >= {4'd0, r_max_iters}) begin
                                status <= STATUS_MAX_ITER;
                                done   <= 1'b1;
                                state  <= S_IDLE;
                            end else begin
                                pcol  <= next_price_col;
                                state <= S_RATIO_RD_PCOL;
                            end
                        end
                    end
                end

                S_RATIO_RD_PCOL: begin
                    state <= S_RATIO_RD_RHS;
                end

                S_RATIO_RD_RHS: begin
                    state <= S_RATIO_LOAD;
                end

                S_RATIO_LOAD: begin
                    obj_val  <= row0_rhs_word;
                    tree_cnt <= 4'd0;
                    state    <= S_RATIO_PIPE;
                end

                S_RATIO_PIPE: begin
                    if (tree_cnt == TREE_STAGES_U) begin
                        if (!root_valid) begin
                            status <= STATUS_UNBOUNDED;
                            done   <= 1'b1;
                            state  <= S_IDLE;
                        end else begin
                            prow_cidx <= root_row;
                            prow      <= {1'b0, root_row} + {{(ROW_W-1){1'b0}}, 1'b1};
                            div_denom <= root_piv;
                            div_rem   <= {(DATA_W+1){1'b0}};
                            div_quot  <= {(DATA_W+2){1'b0}};
                            div_cnt   <= 6'd0;
                            state     <= S_RECIP_RUN;
                        end
                    end else begin
                        tree_cnt <= tree_cnt + 4'd1;
                    end
                end

                S_RECIP_RUN: begin
                    div_rem  <= div_sub[DATA_W+1] ? div_trial : div_sub[DATA_W:0];
                    div_quot <= {div_quot[DATA_W:0], ~div_sub[DATA_W+1]};
                    if (div_cnt == 6'd33) begin
                        state <= S_RECIP_DONE;
                    end else begin
                        div_cnt <= div_cnt + 6'd1;
                    end
                end

                S_RECIP_DONE: begin
                    if (|recip_rnd[DATA_W+1:DATA_W-1]) begin
                        inv_pivot <= MAX_POS;
                    end else begin
                        inv_pivot <= recip_rnd[DATA_W-1:0];
                    end
                    state <= S_GJ_FACTORS;
                end

                S_GJ_FACTORS: begin
                    gj_rd_grp  <= {GRP_W{1'b0}};
                    gj_rd_done <= 1'b0;
                    gj_v0      <= 1'b0;
                    gj_v1      <= 1'b0;
                    gj_v2      <= 1'b0;
                    gj_grp0    <= {GRP_W{1'b0}};
                    gj_grp1    <= {GRP_W{1'b0}};
                    gj_grp2    <= {GRP_W{1'b0}};
                    state      <= S_GJ_STREAM;
                end

                S_GJ_STREAM: begin
                    if (!gj_rd_done) begin
                        gj_v0   <= 1'b1;
                        gj_grp0 <= gj_rd_grp;
                        if (gj_rd_grp == r_last_grp) begin
                            gj_rd_done <= 1'b1;
                        end else begin
                            gj_rd_grp <= gj_rd_grp + {{(GRP_W-1){1'b0}}, 1'b1};
                        end
                    end else begin
                        gj_v0 <= 1'b0;
                    end

                    gj_v1   <= gj_v0;
                    gj_grp1 <= gj_grp0;
                    gj_v2   <= gj_v1;
                    gj_grp2 <= gj_grp1;

                    if (gj_rd_done && !gj_v0 && !gj_v1 && !gj_v2) begin
                        state <= S_GJ_COMMIT;
                    end
                end

                S_GJ_COMMIT: begin
                    iter_cnt <= iter_cnt + 16'd1;
                    state    <= S_PRICE_INIT;
                end

                default: begin
                    state <= S_IDLE;
                end
            endcase
        end
    end
endmodule
