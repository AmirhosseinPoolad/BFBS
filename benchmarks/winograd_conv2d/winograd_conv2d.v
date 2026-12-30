// Winograd F(2x2, 3x3) Minimal-Filtering 2D Convolution Accelerator
// (Lavin & Gray, CVPR 2016)
//
// Exact integer Winograd domain arithmetic:
//   U = (2G) * g * (2G)^T          (exact integer filter transform, 16-bit signed)
//   V = B^T  * d * B               (exact integer input transform,  14-bit signed)
//   M_k[u,v] = sum_c U_{k,c}[u,v] * V_c[u,v]   (COUT * CIN * 16 signed DSP multipliers)
//   Y_k = (A^T * M_k * A) >>> 2    (100% bit-exact 3x3 2D convolution with pad=1)
//
// Followed by per-channel bias addition, round-to-nearest arithmetic right shift,
// signed saturation, Linear/ReLU/LeakyReLU activation, and optional 2x2 max-pooling.

module winograd_conv2d #(
    parameter CIN    = 16,
    parameter COUT   = 16,
    parameter IMG_W  = 16,
    parameter IMG_H  = 16,
    parameter DATA_W = 12,
    parameter WT_W   = 12,
    parameter BIAS_W = 24
) (
    input  wire                      clk,
    input  wire                      rst_n,

    // Control & configuration
    input  wire                      start,
    output wire                      busy,
    output reg                       done,
    input  wire [4:0]                cfg_shift,
    input  wire [1:0]                cfg_act_mode, // 0:Linear, 1:ReLU, 2:LeakyReLU (>>>3)
    input  wire                      cfg_pool_en,  // 1: 2x2 max-pool output (IMG_H/2 x IMG_W/2)

    // Input feature map write port (write while !busy)
    input  wire                      ifm_we,
    input  wire [$clog2(CIN)-1:0]    ifm_ch,
    input  wire [$clog2(IMG_H)-1:0]  ifm_y,
    input  wire [$clog2(IMG_W)-1:0]  ifm_x,
    input  wire [DATA_W-1:0]         ifm_data,

    // 3x3 filter weight write port (write while !busy)
    input  wire                      wt_we,
    input  wire [$clog2(COUT)-1:0]   wt_oc,
    input  wire [$clog2(CIN)-1:0]    wt_ic,
    input  wire [1:0]                wt_ky,
    input  wire [1:0]                wt_kx,
    input  wire [WT_W-1:0]           wt_data,

    // Per-output-channel bias write port (write while !busy)
    input  wire                      bias_we,
    input  wire [$clog2(COUT)-1:0]   bias_oc,
    input  wire [BIAS_W-1:0]         bias_data,

    // Output feature map read port (2-cycle synchronous read while !busy)
    input  wire                      ofm_re,
    input  wire [$clog2(COUT)-1:0]   ofm_oc,
    input  wire [$clog2(IMG_H)-1:0]  ofm_y,
    input  wire [$clog2(IMG_W)-1:0]  ofm_x,
    output reg  [DATA_W-1:0]         ofm_data,
    output reg                       ofm_valid
);

    // -------------------------------------------------------------------------
    // Derived geometry and exact bit-width parameters
    // -------------------------------------------------------------------------
    localparam IC_W      = $clog2(CIN);
    localparam OC_W      = $clog2(COUT);
    localparam X_W       = $clog2(IMG_W);
    localparam Y_W       = $clog2(IMG_H);

    localparam TILES_X   = IMG_W / 2;
    localparam TILES_Y   = IMG_H / 2;
    localparam TX_W      = $clog2(TILES_X);
    localparam TY_W      = $clog2(TILES_Y);
    localparam COL_W     = $clog2(IMG_W + 2);

    localparam IFM_ROWS  = IMG_H / 4;
    localparam Q_W       = $clog2(IFM_ROWS);
    localparam IFM_DEPTH = IFM_ROWS * IMG_W;
    localparam IFM_AW    = Q_W + X_W;

    localparam OFM_DEPTH = TILES_Y * IMG_W;
    localparam OFM_AW    = TY_W + X_W;

    localparam WT_DEPTH  = COUT * CIN;
    localparam WT_AW     = OC_W + IC_W;

    // Exact lossless internal bit widths
    localparam T_W       = WT_W + 2;            // 14b: column weight transform (2G)*g
    localparam U_W       = WT_W + 4;            // 16b: Winograd weight U = (2G)*g*(2G)^T
    localparam S_W       = DATA_W + 1;          // 13b: column input transform B^T*d
    localparam V_W       = DATA_W + 2;          // 14b: Winograd input V = B^T*d*B
    localparam P_W       = U_W + V_W;           // 30b: Hadamard product U * V
    localparam M_W       = P_W + IC_W;          // 34b (for CIN=16): sum over CIN channels
    localparam QINV_W    = M_W + 2;             // 36b: inverse column transform A^T*M
    localparam Z_W       = QINV_W + 2;          // 38b: inverse row transform Q*A
    localparam Y_OUT_W   = Z_W - 2;             // 36b: exact convolution output Z >>> 2
    localparam ACC_W     = Y_OUT_W + 1;         // 37b: bias + rounding headroom

    localparam TREE_STAGES = (CIN <= 4) ? 1 : 2;

    // Top-level FSM states
    localparam [1:0] ST_IDLE     = 2'd0;
    localparam [1:0] ST_WT_XFORM = 2'd1;
    localparam [1:0] ST_CONV     = 2'd2;
    localparam [1:0] ST_DRAIN    = 2'd3;

    reg [1:0]  state;
    assign busy = (state != ST_IDLE);

    // Latched configuration registers
    reg [4:0]         cfg_shift_r;
    reg [1:0]         cfg_act_mode_r;
    reg               cfg_pool_en_r;
    reg [ACC_W-1:0]   round_bias_r;

    // Weight transform sequencer state
    reg [WT_AW-1:0]   wt_scan_idx;
    reg               wt_scan_done;
    reg               wt_v0, wt_v1, wt_v2;
    reg [OC_W-1:0]    wt_oc0, wt_oc1;
    reg [IC_W-1:0]    wt_ic0, wt_ic1;
    reg [COUT-1:0]    wt_oc_sel_r;
    reg [CIN-1:0]     wt_ic_sel_r;

    // Tile extractor sequencer state
    reg [TY_W-1:0]    scan_ty;
    reg [COL_W-1:0]   scan_col;
    reg               f1_valid;
    reg [TY_W-1:0]    f1_ty;
    reg [COL_W-1:0]   f1_col;
    reg               f1_x_oob;

    // Pipeline metadata valid / tile coordinate tracking
    reg               tile_valid;
    reg [TY_W-1:0]    tile_ty;
    reg [TX_W-1:0]    tile_tx;

    reg               i1_valid, i2_valid;
    reg [TY_W-1:0]    i1_ty, i2_ty;
    reg [TX_W-1:0]    i1_tx, i2_tx;

    reg               m0_valid;
    reg [TY_W-1:0]    m0_ty;
    reg [TX_W-1:0]    m0_tx;

    reg               mt1_valid, mt2_valid;
    reg [TY_W-1:0]    mt1_ty, mt2_ty;
    reg [TX_W-1:0]    mt1_tx, mt2_tx;

    wire              m_valid = (TREE_STAGES == 1) ? mt1_valid : mt2_valid;
    wire [TY_W-1:0]   m_ty    = (TREE_STAGES == 1) ? mt1_ty    : mt2_ty;
    wire [TX_W-1:0]   m_tx    = (TREE_STAGES == 1) ? mt1_tx    : mt2_tx;

    reg               o1_valid, o2_valid, o3_valid, o4_valid, o5_valid;
    reg [TY_W-1:0]    o1_ty, o2_ty, o3_ty, o4_ty, o5_ty;
    reg [TX_W-1:0]    o1_tx, o2_tx, o3_tx, o4_tx, o5_tx;

    reg               wb_phase1;
    reg               wb_pool_v;
    reg [TY_W-1:0]    wb_ty;
    reg [TX_W-1:0]    wb_tx;

    wire pipe_active = f1_valid | tile_valid | i1_valid | i2_valid | m0_valid |
                       mt1_valid | ((TREE_STAGES == 2) ? mt2_valid : 1'b0) |
                       o1_valid | o2_valid | o3_valid | o4_valid | o5_valid |
                       wb_phase1 | wb_pool_v;

    wire [COL_W-1:0]  f1_col_m3 = f1_col - {{(COL_W-2){1'b0}}, 2'd3};

    // -------------------------------------------------------------------------
    // Top-level FSM and control pipeline
    // -------------------------------------------------------------------------
    integer ii;
    always @(posedge clk) begin
        if (!rst_n) begin
            state          <= ST_IDLE;
            done           <= 1'b0;
            cfg_shift_r    <= 5'd0;
            cfg_act_mode_r <= 2'd0;
            cfg_pool_en_r  <= 1'b0;
            round_bias_r   <= {ACC_W{1'b0}};
            wt_scan_idx    <= {WT_AW{1'b0}};
            wt_scan_done   <= 1'b0;
            wt_v0          <= 1'b0;
            wt_v1          <= 1'b0;
            wt_v2          <= 1'b0;
            wt_oc0         <= {OC_W{1'b0}};
            wt_oc1         <= {OC_W{1'b0}};
            wt_ic0         <= {IC_W{1'b0}};
            wt_ic1         <= {IC_W{1'b0}};
            wt_oc_sel_r    <= {COUT{1'b0}};
            wt_ic_sel_r    <= {CIN{1'b0}};
            scan_ty        <= {TY_W{1'b0}};
            scan_col       <= {COL_W{1'b0}};
            f1_valid       <= 1'b0;
            f1_ty          <= {TY_W{1'b0}};
            f1_col         <= {COL_W{1'b0}};
            f1_x_oob       <= 1'b0;
            tile_valid     <= 1'b0;
            tile_ty        <= {TY_W{1'b0}};
            tile_tx        <= {TX_W{1'b0}};
            i1_valid       <= 1'b0;
            i2_valid       <= 1'b0;
            m0_valid       <= 1'b0;
            mt1_valid      <= 1'b0;
            mt2_valid      <= 1'b0;
            o1_valid       <= 1'b0;
            o2_valid       <= 1'b0;
            o3_valid       <= 1'b0;
            o4_valid       <= 1'b0;
            o5_valid       <= 1'b0;
            wb_phase1      <= 1'b0;
            wb_pool_v      <= 1'b0;
        end else begin
            // Default pipeline propagation
            wt_v0 <= 1'b0;
            wt_v1 <= wt_v0;
            wt_v2 <= wt_v1;
            wt_oc1 <= wt_oc0;
            wt_ic1 <= wt_ic0;
            for (ii = 0; ii < COUT; ii = ii + 1)
                wt_oc_sel_r[ii] <= (wt_oc1 == ii[OC_W-1:0]);
            for (ii = 0; ii < CIN; ii = ii + 1)
                wt_ic_sel_r[ii] <= (wt_ic1 == ii[IC_W-1:0]);

            f1_valid   <= 1'b0;
            tile_valid <= f1_valid && (f1_col >= {{(COL_W-2){1'b0}}, 2'd3}) && f1_col[0];
            tile_ty    <= f1_ty;
            tile_tx    <= f1_col_m3[TX_W:1];

            i1_valid  <= tile_valid; i1_ty  <= tile_ty; i1_tx  <= tile_tx;
            i2_valid  <= i1_valid;   i2_ty  <= i1_ty;   i2_tx  <= i1_tx;
            m0_valid  <= i2_valid;   m0_ty  <= i2_ty;   m0_tx  <= i2_tx;
            mt1_valid <= m0_valid;   mt1_ty <= m0_ty;   mt1_tx <= m0_tx;
            mt2_valid <= mt1_valid;  mt2_ty <= mt1_ty;  mt2_tx <= mt1_tx;
            o1_valid  <= m_valid;    o1_ty  <= m_ty;    o1_tx  <= m_tx;
            o2_valid  <= o1_valid;   o2_ty  <= o1_ty;   o2_tx  <= o1_tx;
            o3_valid  <= o2_valid;   o3_ty  <= o2_ty;   o3_tx  <= o2_tx;
            o4_valid  <= o3_valid;   o4_ty  <= o3_ty;   o4_tx  <= o3_tx;
            o5_valid  <= o4_valid;   o5_ty  <= o4_ty;   o5_tx  <= o4_tx;

            wb_phase1 <= o5_valid && !cfg_pool_en_r;
            wb_pool_v <= o5_valid &&  cfg_pool_en_r;
            if (o5_valid) begin
                wb_ty <= o5_ty;
                wb_tx <= o5_tx;
            end

            case (state)
                ST_IDLE: begin
                    if (start) begin
                        done           <= 1'b0;
                        cfg_shift_r    <= cfg_shift;
                        cfg_act_mode_r <= cfg_act_mode;
                        cfg_pool_en_r  <= cfg_pool_en;
                        round_bias_r   <= (cfg_shift == 5'd0) ? {ACC_W{1'b0}} :
                                          ({{(ACC_W-1){1'b0}}, 1'b1} << (cfg_shift - 5'd1));
                        wt_scan_idx    <= {WT_AW{1'b0}};
                        wt_scan_done   <= 1'b0;
                        state          <= ST_WT_XFORM;
                    end
                end

                ST_WT_XFORM: begin
                    if (!wt_scan_done) begin
                        wt_v0  <= 1'b1;
                        wt_oc0 <= wt_scan_idx[WT_AW-1:IC_W];
                        wt_ic0 <= wt_scan_idx[IC_W-1:0];
                        if (wt_scan_idx == WT_DEPTH - 1) begin
                            wt_scan_done <= 1'b1;
                        end else begin
                            wt_scan_idx <= wt_scan_idx + 1'b1;
                        end
                    end else if (!wt_v0 && !wt_v1 && !wt_v2) begin
                        scan_ty  <= {TY_W{1'b0}};
                        scan_col <= {COL_W{1'b0}};
                        state    <= ST_CONV;
                    end
                end

                ST_CONV: begin
                    f1_valid <= 1'b1;
                    f1_ty    <= scan_ty;
                    f1_col   <= scan_col;
                    f1_x_oob <= (scan_col == {COL_W{1'b0}}) || (scan_col == IMG_W + 1);
                    if (scan_col == IMG_W + 1) begin
                        scan_col <= {COL_W{1'b0}};
                        if (scan_ty == TILES_Y - 1) begin
                            state <= ST_DRAIN;
                        end else begin
                            scan_ty <= scan_ty + 1'b1;
                        end
                    end else begin
                        scan_col <= scan_col + 1'b1;
                    end
                end

                ST_DRAIN: begin
                    if (!pipe_active) begin
                        done  <= 1'b1;
                        state <= ST_IDLE;
                    end
                end
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // Subsystem 1: 9-Bank Weight BRAMs & 2-Stage Exact Winograd Weight Transform
    //              U = (2G) * g * (2G)^T
    // -------------------------------------------------------------------------
    wire [WT_AW-1:0] wt_wr_addr = {wt_oc, wt_ic};
    wire [WT_AW-1:0] wt_mem_addr = (state == ST_IDLE) ? wt_wr_addr : wt_scan_idx;

    wire [9*WT_W-1:0] g_rd_bus;

    genvar gky, gkx;
    generate
        for (gky = 0; gky < 3; gky = gky + 1) begin : gen_wt_ky
            for (gkx = 0; gkx < 3; gkx = gkx + 1) begin : gen_wt_kx
                reg [WT_W-1:0] wt_mem [0:WT_DEPTH-1];
                reg [WT_W-1:0] wt_q;
                wire bank_we = (state == ST_IDLE) && wt_we &&
                               (wt_ky == gky[1:0]) && (wt_kx == gkx[1:0]);
                always @(posedge clk) begin
                    if (bank_we) begin
                        wt_mem[wt_mem_addr] <= wt_data;
                    end
                    wt_q <= wt_mem[wt_mem_addr];
                end
                assign g_rd_bus[(gky*3 + gkx)*WT_W +: WT_W] = wt_q;
            end
        end
    endgenerate

    // Stage W1: Column transform T = (2G) * g  (4x3, T_W = WT_W + 2 signed)
    wire signed [T_W-1:0] g_se [0:2][0:2];
    (* mem2reg *) reg signed [T_W-1:0] wt_t_reg [0:3][0:2];

    genvar gw_r, gw_c;
    generate
        for (gw_r = 0; gw_r < 3; gw_r = gw_r + 1) begin : gen_gse_r
            for (gw_c = 0; gw_c < 3; gw_c = gw_c + 1) begin : gen_gse_c
                wire [WT_W-1:0] g_raw = g_rd_bus[(gw_r*3 + gw_c)*WT_W +: WT_W];
                assign g_se[gw_r][gw_c] = $signed({{2{g_raw[WT_W-1]}}, g_raw});
            end
        end

        for (gw_c = 0; gw_c < 3; gw_c = gw_c + 1) begin : gen_wt_col
            always @(posedge clk) begin
                wt_t_reg[0][gw_c] <= g_se[0][gw_c] <<< 1;
                wt_t_reg[1][gw_c] <= g_se[0][gw_c] + g_se[1][gw_c] + g_se[2][gw_c];
                wt_t_reg[2][gw_c] <= g_se[0][gw_c] - g_se[1][gw_c] + g_se[2][gw_c];
                wt_t_reg[3][gw_c] <= g_se[2][gw_c] <<< 1;
            end
        end
    endgenerate

    // Stage W2: Row transform U = T * (2G)^T  (4x4, U_W = WT_W + 4 signed)
    wire [16*U_W-1:0] u_xform_bus;

    generate
        for (gw_r = 0; gw_r < 4; gw_r = gw_r + 1) begin : gen_wt_row
            wire signed [U_W-1:0] t0_se = {{2{wt_t_reg[gw_r][0][T_W-1]}}, wt_t_reg[gw_r][0]};
            wire signed [U_W-1:0] t1_se = {{2{wt_t_reg[gw_r][1][T_W-1]}}, wt_t_reg[gw_r][1]};
            wire signed [U_W-1:0] t2_se = {{2{wt_t_reg[gw_r][2][T_W-1]}}, wt_t_reg[gw_r][2]};

            reg signed [U_W-1:0] u0_r, u1_r, u2_r, u3_r;
            always @(posedge clk) begin
                u0_r <= t0_se <<< 1;
                u1_r <= t0_se + t1_se + t2_se;
                u2_r <= t0_se - t1_se + t2_se;
                u3_r <= t2_se <<< 1;
            end
            assign u_xform_bus[(gw_r*4 + 0)*U_W +: U_W] = u0_r;
            assign u_xform_bus[(gw_r*4 + 1)*U_W +: U_W] = u1_r;
            assign u_xform_bus[(gw_r*4 + 2)*U_W +: U_W] = u2_r;
            assign u_xform_bus[(gw_r*4 + 3)*U_W +: U_W] = u3_r;
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Subsystem 2 & 3: 4-Bank Row-Interleaved IFM BRAMs, Zero-Padded Tile
    //                  Extractor, and CIN Parallel Input Transform Units (B^T d B)
    // -------------------------------------------------------------------------
    wire [Q_W-1:0]    scan_q      = scan_ty[TY_W-1:1];
    wire [Q_W-1:0]    scan_qp1    = scan_q + {{(Q_W-1){1'b0}}, 1'b1};
    wire [Q_W-1:0]    scan_qm1    = scan_q - {{(Q_W-1){1'b0}}, 1'b1};
    wire [COL_W-1:0]  scan_col_m1 = scan_col - {{(COL_W-1){1'b0}}, 1'b1};
    wire [X_W-1:0]    scan_x      = (scan_col == {COL_W{1'b0}} || scan_col == IMG_W + 1) ?
                                    {X_W{1'b0}} : scan_col_m1[X_W-1:0];

    wire [IFM_AW-1:0] ifm_wr_addr = {ifm_y[Y_W-1:2], ifm_x};
    wire [IFM_AW-1:0] ifm_rd_a0   = {(scan_ty[0] ? scan_qp1 : scan_q), scan_x};
    wire [IFM_AW-1:0] ifm_rd_a1   = {scan_q, scan_x};
    wire [IFM_AW-1:0] ifm_rd_a2   = {scan_q, scan_x};
    wire [IFM_AW-1:0] ifm_rd_a3   = {(scan_ty[0] ? scan_q : scan_qm1), scan_x};

    wire [IFM_AW-1:0] ifm_a0 = (state == ST_IDLE) ? ifm_wr_addr : ifm_rd_a0;
    wire [IFM_AW-1:0] ifm_a1 = (state == ST_IDLE) ? ifm_wr_addr : ifm_rd_a1;
    wire [IFM_AW-1:0] ifm_a2 = (state == ST_IDLE) ? ifm_wr_addr : ifm_rd_a2;
    wire [IFM_AW-1:0] ifm_a3 = (state == ST_IDLE) ? ifm_wr_addr : ifm_rd_a3;

    // Transformed input Winograd tiles V_c[u,v]: CIN * 16 * V_W
    wire [CIN*16*V_W-1:0] v_bus;

    genvar gic, gr, gc;
    generate
        for (gic = 0; gic < CIN; gic = gic + 1) begin : gen_ifm_ch
            // 4 row-interleaved single-port BRAMs per channel (bank = y[1:0])
            reg [DATA_W-1:0] ifm_b0 [0:IFM_DEPTH-1];
            reg [DATA_W-1:0] ifm_b1 [0:IFM_DEPTH-1];
            reg [DATA_W-1:0] ifm_b2 [0:IFM_DEPTH-1];
            reg [DATA_W-1:0] ifm_b3 [0:IFM_DEPTH-1];

            reg [DATA_W-1:0] q_b0, q_b1, q_b2, q_b3;

            wire ch_we = (state == ST_IDLE) && ifm_we && (ifm_ch == gic[IC_W-1:0]);

            always @(posedge clk) begin
                if (ch_we && (ifm_y[1:0] == 2'd0)) ifm_b0[ifm_a0] <= ifm_data;
                q_b0 <= ifm_b0[ifm_a0];
            end
            always @(posedge clk) begin
                if (ch_we && (ifm_y[1:0] == 2'd1)) ifm_b1[ifm_a1] <= ifm_data;
                q_b1 <= ifm_b1[ifm_a1];
            end
            always @(posedge clk) begin
                if (ch_we && (ifm_y[1:0] == 2'd2)) ifm_b2[ifm_a2] <= ifm_data;
                q_b2 <= ifm_b2[ifm_a2];
            end
            always @(posedge clk) begin
                if (ch_we && (ifm_y[1:0] == 2'd3)) ifm_b3[ifm_a3] <= ifm_data;
                q_b3 <= ifm_b3[ifm_a3];
            end

            // Stage F1: Row rotation + border zero-padding (pad=1)
            wire [DATA_W-1:0] col_r0 = f1_x_oob ? {DATA_W{1'b0}} :
                                       (!f1_ty[0] ? ((f1_ty == {TY_W{1'b0}}) ? {DATA_W{1'b0}} : q_b3) : q_b1);
            wire [DATA_W-1:0] col_r1 = f1_x_oob ? {DATA_W{1'b0}} : (!f1_ty[0] ? q_b0 : q_b2);
            wire [DATA_W-1:0] col_r2 = f1_x_oob ? {DATA_W{1'b0}} : (!f1_ty[0] ? q_b1 : q_b3);
            wire [DATA_W-1:0] col_r3 = f1_x_oob ? {DATA_W{1'b0}} :
                                       (!f1_ty[0] ? q_b2 : ((f1_ty == TILES_Y - 1) ? {DATA_W{1'b0}} : q_b0));

            // 4x4 sliding tile shift register (constant-index pure DFF shift)
            reg [DATA_W-1:0] d00, d01, d02, d03;
            reg [DATA_W-1:0] d10, d11, d12, d13;
            reg [DATA_W-1:0] d20, d21, d22, d23;
            reg [DATA_W-1:0] d30, d31, d32, d33;

            always @(posedge clk) begin
                if (f1_valid) begin
                    d00 <= d01; d01 <= d02; d02 <= d03; d03 <= col_r0;
                    d10 <= d11; d11 <= d12; d12 <= d13; d13 <= col_r1;
                    d20 <= d21; d21 <= d22; d22 <= d23; d23 <= col_r2;
                    d30 <= d31; d31 <= d32; d32 <= d33; d33 <= col_r3;
                end
            end

            // Stage I1: Column transform S = B^T * d  (4x4, S_W = DATA_W + 1 signed)
            wire signed [S_W-1:0] d_se [0:3][0:3];
            assign d_se[0][0] = $signed({d00[DATA_W-1], d00});
            assign d_se[0][1] = $signed({d01[DATA_W-1], d01});
            assign d_se[0][2] = $signed({d02[DATA_W-1], d02});
            assign d_se[0][3] = $signed({d03[DATA_W-1], d03});
            assign d_se[1][0] = $signed({d10[DATA_W-1], d10});
            assign d_se[1][1] = $signed({d11[DATA_W-1], d11});
            assign d_se[1][2] = $signed({d12[DATA_W-1], d12});
            assign d_se[1][3] = $signed({d13[DATA_W-1], d13});
            assign d_se[2][0] = $signed({d20[DATA_W-1], d20});
            assign d_se[2][1] = $signed({d21[DATA_W-1], d21});
            assign d_se[2][2] = $signed({d22[DATA_W-1], d22});
            assign d_se[2][3] = $signed({d23[DATA_W-1], d23});
            assign d_se[3][0] = $signed({d30[DATA_W-1], d30});
            assign d_se[3][1] = $signed({d31[DATA_W-1], d31});
            assign d_se[3][2] = $signed({d32[DATA_W-1], d32});
            assign d_se[3][3] = $signed({d33[DATA_W-1], d33});

            (* mem2reg *) reg signed [S_W-1:0] s_reg [0:3][0:3];
            for (gc = 0; gc < 4; gc = gc + 1) begin : gen_bt_col
                always @(posedge clk) begin
                    s_reg[0][gc] <= d_se[0][gc] - d_se[2][gc];
                    s_reg[1][gc] <= d_se[1][gc] + d_se[2][gc];
                    s_reg[2][gc] <= d_se[2][gc] - d_se[1][gc];
                    s_reg[3][gc] <= d_se[1][gc] - d_se[3][gc];
                end
            end

            // Stage I2: Row transform V = S * B  (4x4, V_W = DATA_W + 2 signed)
            for (gr = 0; gr < 4; gr = gr + 1) begin : gen_bt_row
                wire signed [V_W-1:0] s0_se = {s_reg[gr][0][S_W-1], s_reg[gr][0]};
                wire signed [V_W-1:0] s1_se = {s_reg[gr][1][S_W-1], s_reg[gr][1]};
                wire signed [V_W-1:0] s2_se = {s_reg[gr][2][S_W-1], s_reg[gr][2]};
                wire signed [V_W-1:0] s3_se = {s_reg[gr][3][S_W-1], s_reg[gr][3]};

                reg signed [V_W-1:0] v0_r, v1_r, v2_r, v3_r;
                always @(posedge clk) begin
                    v0_r <= s0_se - s2_se;
                    v1_r <= s1_se + s2_se;
                    v2_r <= s2_se - s1_se;
                    v3_r <= s1_se - s3_se;
                end
                assign v_bus[(gic*16 + gr*4 + 0)*V_W +: V_W] = v0_r;
                assign v_bus[(gic*16 + gr*4 + 1)*V_W +: V_W] = v1_r;
                assign v_bus[(gic*16 + gr*4 + 2)*V_W +: V_W] = v2_r;
                assign v_bus[(gic*16 + gr*4 + 3)*V_W +: V_W] = v3_r;
            end
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Subsystem 4 & 5: COUT x CIN x 16 Hadamard MAC Array, Pipelined Reduction
    //                  Trees, Inverse Transform (A^T M A >>> 2), Bias/Requant/
    //                  Activation/2x2 Max-Pool, and 2-Bank OFM BRAMs
    // -------------------------------------------------------------------------
    wire [OFM_AW-1:0] ofm_rd_addr  = {ofm_y[Y_W-1:1], ofm_x};
    wire [OFM_AW-1:0] ofm_wb0_addr = {o5_ty, o5_tx, 1'b0};
    wire [OFM_AW-1:0] ofm_wb1_addr = {wb_ty, wb_tx, 1'b1};
    wire [OFM_AW-1:0] ofm_pool_addr = {1'b0, wb_ty[TY_W-1:1], 1'b0, wb_tx};

    wire [OFM_AW-1:0] ofm_addr = (state == ST_IDLE) ? ofm_rd_addr :
                                 (cfg_pool_en_r)    ? ofm_pool_addr :
                                 (o5_valid)         ? ofm_wb0_addr : ofm_wb1_addr;

    wire ofm_we_b0 = (state != ST_IDLE) && (
                        (!cfg_pool_en_r && (o5_valid || wb_phase1)) ||
                        ( cfg_pool_en_r && wb_pool_v && !wb_ty[0])
                     );
    wire ofm_we_b1 = (state != ST_IDLE) && (
                        (!cfg_pool_en_r && (o5_valid || wb_phase1)) ||
                        ( cfg_pool_en_r && wb_pool_v &&  wb_ty[0])
                     );

    // Host OFM synchronous readout pipeline
    reg               ofm_re_d1;
    reg [OC_W-1:0]    ofm_oc_d1;
    reg               ofm_y0_d1;
    wire [COUT*DATA_W-1:0] ofm_rd_bus;

    always @(posedge clk) begin
        if (!rst_n) begin
            ofm_re_d1 <= 1'b0;
            ofm_oc_d1 <= {OC_W{1'b0}};
            ofm_y0_d1 <= 1'b0;
            ofm_valid <= 1'b0;
            ofm_data  <= {DATA_W{1'b0}};
        end else begin
            ofm_re_d1 <= ofm_re && (state == ST_IDLE);
            ofm_oc_d1 <= ofm_oc;
            ofm_y0_d1 <= ofm_y[0];
            ofm_valid <= ofm_re_d1;
            ofm_data  <= ofm_rd_bus[ofm_oc_d1*DATA_W +: DATA_W];
        end
    end

    genvar goc, guv, gp;
    generate
        for (goc = 0; goc < COUT; goc = goc + 1) begin : gen_oc
            // Per-output-channel 24-bit signed bias register
            reg signed [BIAS_W-1:0] bias_reg;
            always @(posedge clk) begin
                if (!rst_n) begin
                    bias_reg <= {BIAS_W{1'b0}};
                end else if ((state == ST_IDLE) && bias_we && (bias_oc == goc[OC_W-1:0])) begin
                    bias_reg <= $signed(bias_data);
                end
            end

            // 16 spatial Winograd outputs M_k[u,v] (each M_W bits signed)
            wire [16*M_W-1:0] m_bus;

            for (guv = 0; guv < 16; guv = guv + 1) begin : gen_uv
                // CIN signed U*V products (Stage M0)
                wire [CIN*P_W-1:0] prod_bus;

                for (gic = 0; gic < CIN; gic = gic + 1) begin : gen_mac
                    // Scalar Winograd weight register (constant-index write enable)
                    reg signed [U_W-1:0] u_reg;
                    wire u_we = wt_v2 && wt_oc_sel_r[goc] && wt_ic_sel_r[gic];

                    always @(posedge clk) begin
                        if (u_we) begin
                            u_reg <= $signed(u_xform_bus[guv*U_W +: U_W]);
                        end
                    end

                    // Signed Hadamard multiplier (inferred DSP) -> pipeline register
                    wire signed [V_W-1:0] v_in = $signed(v_bus[(gic*16 + guv)*V_W +: V_W]);
                    reg  signed [P_W-1:0] p_reg;
                    always @(posedge clk) begin
                        p_reg <= u_reg * v_in;
                    end
                    assign prod_bus[gic*P_W +: P_W] = p_reg;
                end

                // Pipelined 4-to-1 binary adder reduction tree over CIN products
                if (CIN == 16) begin : gen_tree16
                    (* mem2reg *) reg signed [P_W+1:0] t1_reg [0:3];
                    for (gp = 0; gp < 4; gp = gp + 1) begin : gen_t1
                        wire signed [P_W-1:0] p0 = $signed(prod_bus[(gp*4 + 0)*P_W +: P_W]);
                        wire signed [P_W-1:0] p1 = $signed(prod_bus[(gp*4 + 1)*P_W +: P_W]);
                        wire signed [P_W-1:0] p2 = $signed(prod_bus[(gp*4 + 2)*P_W +: P_W]);
                        wire signed [P_W-1:0] p3 = $signed(prod_bus[(gp*4 + 3)*P_W +: P_W]);
                        wire signed [P_W:0]   s01 = $signed({p0[P_W-1], p0}) + $signed({p1[P_W-1], p1});
                        wire signed [P_W:0]   s23 = $signed({p2[P_W-1], p2}) + $signed({p3[P_W-1], p3});
                        always @(posedge clk) begin
                            t1_reg[gp] <= $signed({s01[P_W], s01}) + $signed({s23[P_W], s23});
                        end
                    end
                    wire signed [P_W+2:0] s01_2 = $signed({t1_reg[0][P_W+1], t1_reg[0]}) +
                                                  $signed({t1_reg[1][P_W+1], t1_reg[1]});
                    wire signed [P_W+2:0] s23_2 = $signed({t1_reg[2][P_W+1], t1_reg[2]}) +
                                                  $signed({t1_reg[3][P_W+1], t1_reg[3]});
                    reg  signed [M_W-1:0] m_reg;
                    always @(posedge clk) begin
                        m_reg <= $signed({s01_2[P_W+2], s01_2}) + $signed({s23_2[P_W+2], s23_2});
                    end
                    assign m_bus[guv*M_W +: M_W] = m_reg;
                end else if (CIN == 8) begin : gen_tree8
                    (* mem2reg *) reg signed [P_W+1:0] t1_reg [0:1];
                    for (gp = 0; gp < 2; gp = gp + 1) begin : gen_t1
                        wire signed [P_W-1:0] p0 = $signed(prod_bus[(gp*4 + 0)*P_W +: P_W]);
                        wire signed [P_W-1:0] p1 = $signed(prod_bus[(gp*4 + 1)*P_W +: P_W]);
                        wire signed [P_W-1:0] p2 = $signed(prod_bus[(gp*4 + 2)*P_W +: P_W]);
                        wire signed [P_W-1:0] p3 = $signed(prod_bus[(gp*4 + 3)*P_W +: P_W]);
                        wire signed [P_W:0]   s01 = $signed({p0[P_W-1], p0}) + $signed({p1[P_W-1], p1});
                        wire signed [P_W:0]   s23 = $signed({p2[P_W-1], p2}) + $signed({p3[P_W-1], p3});
                        always @(posedge clk) begin
                            t1_reg[gp] <= $signed({s01[P_W], s01}) + $signed({s23[P_W], s23});
                        end
                    end
                    reg signed [M_W-1:0] m_reg;
                    always @(posedge clk) begin
                        m_reg <= $signed({t1_reg[0][P_W+1], t1_reg[0]}) +
                                 $signed({t1_reg[1][P_W+1], t1_reg[1]});
                    end
                    assign m_bus[guv*M_W +: M_W] = m_reg;
                end else begin : gen_tree4
                    wire signed [P_W-1:0] p0 = $signed(prod_bus[0*P_W +: P_W]);
                    wire signed [P_W-1:0] p1 = $signed(prod_bus[1*P_W +: P_W]);
                    wire signed [P_W-1:0] p2 = $signed(prod_bus[2*P_W +: P_W]);
                    wire signed [P_W-1:0] p3 = $signed(prod_bus[3*P_W +: P_W]);
                    wire signed [P_W:0]   s01 = $signed({p0[P_W-1], p0}) + $signed({p1[P_W-1], p1});
                    wire signed [P_W:0]   s23 = $signed({p2[P_W-1], p2}) + $signed({p3[P_W-1], p3});
                    reg  signed [M_W-1:0] m_reg;
                    always @(posedge clk) begin
                        m_reg <= $signed({s01[P_W], s01}) + $signed({s23[P_W], s23});
                    end
                    assign m_bus[guv*M_W +: M_W] = m_reg;
                end
            end

            // Stage O1: Inverse column transform Q = A^T * M  (2x4, QINV_W signed)
            (* mem2reg *) reg signed [QINV_W-1:0] q_inv [0:1][0:3];
            for (gc = 0; gc < 4; gc = gc + 1) begin : gen_at_col
                wire signed [M_W-1:0] m0 = $signed(m_bus[(0*4 + gc)*M_W +: M_W]);
                wire signed [M_W-1:0] m1 = $signed(m_bus[(1*4 + gc)*M_W +: M_W]);
                wire signed [M_W-1:0] m2 = $signed(m_bus[(2*4 + gc)*M_W +: M_W]);
                wire signed [M_W-1:0] m3 = $signed(m_bus[(3*4 + gc)*M_W +: M_W]);

                wire signed [QINV_W-1:0] m0_se = {{2{m0[M_W-1]}}, m0};
                wire signed [QINV_W-1:0] m1_se = {{2{m1[M_W-1]}}, m1};
                wire signed [QINV_W-1:0] m2_se = {{2{m2[M_W-1]}}, m2};
                wire signed [QINV_W-1:0] m3_se = {{2{m3[M_W-1]}}, m3};

                always @(posedge clk) begin
                    q_inv[0][gc] <= m0_se + m1_se + m2_se;
                    q_inv[1][gc] <= m1_se - m2_se - m3_se;
                end
            end

            // Stage O2: Inverse row transform Z = Q * A and exact divide by 4 (>>> 2)
            // Stage O3: Bias addition + rounding offset
            // Stage O4: Arithmetic right shift by cfg_shift_r
            // Stage O5: 12-bit signed saturation + Linear/ReLU/LeakyReLU activation
            wire [4*DATA_W-1:0] act_bus;

            for (gr = 0; gr < 2; gr = gr + 1) begin : gen_at_row
                wire signed [Z_W-1:0] q0_se = {{2{q_inv[gr][0][QINV_W-1]}}, q_inv[gr][0]};
                wire signed [Z_W-1:0] q1_se = {{2{q_inv[gr][1][QINV_W-1]}}, q_inv[gr][1]};
                wire signed [Z_W-1:0] q2_se = {{2{q_inv[gr][2][QINV_W-1]}}, q_inv[gr][2]};
                wire signed [Z_W-1:0] q3_se = {{2{q_inv[gr][3][QINV_W-1]}}, q_inv[gr][3]};

                wire signed [Z_W-1:0] z0_c = q0_se + q1_se + q2_se;
                wire signed [Z_W-1:0] z1_c = q1_se - q2_se - q3_se;

                (* mem2reg *) reg signed [Y_OUT_W-1:0] y_r [0:1];
                always @(posedge clk) begin
                    y_r[0] <= z0_c[Z_W-1:2]; // exact /4 (bottom 2 bits always 2'b00)
                    y_r[1] <= z1_c[Z_W-1:2];
                end

                for (gc = 0; gc < 2; gc = gc + 1) begin : gen_post
                    reg signed [ACC_W-1:0] b_r;
                    reg signed [ACC_W-1:0] sh_r;
                    reg        [DATA_W-1:0] act_r;

                    wire signed [ACC_W-1:0] bias_se = {{(ACC_W-BIAS_W){bias_reg[BIAS_W-1]}}, bias_reg};
                    wire signed [ACC_W-1:0] y_se    = {y_r[gc][Y_OUT_W-1], y_r[gc]};

                    // Saturation check on sh_r
                    wire hi_all_zero = (sh_r[ACC_W-1:DATA_W-1] == {(ACC_W-DATA_W+1){1'b0}});
                    wire hi_all_one  = (&sh_r[ACC_W-1:DATA_W-1]);
                    wire [DATA_W-1:0] sat_val = (hi_all_zero || hi_all_one) ? sh_r[DATA_W-1:0] :
                                                (!sh_r[ACC_W-1]) ? {1'b0, {(DATA_W-1){1'b1}}} :
                                                                   {1'b1, {(DATA_W-1){1'b0}}};

                    wire [DATA_W-1:0] relu_val  = sat_val[DATA_W-1] ? {DATA_W{1'b0}} : sat_val;
                    wire [DATA_W-1:0] leaky_val = sat_val[DATA_W-1] ?
                                                  {{3{sat_val[DATA_W-1]}}, sat_val[DATA_W-1:3]} :
                                                  sat_val;
                    wire [DATA_W-1:0] act_next  = (cfg_act_mode_r == 2'd1) ? relu_val :
                                                  (cfg_act_mode_r == 2'd2) ? leaky_val :
                                                  sat_val;

                    always @(posedge clk) begin
                        b_r   <= y_se + bias_se + $signed(round_bias_r);
                        sh_r  <= b_r >>> cfg_shift_r;
                        act_r <= act_next;
                    end

                    assign act_bus[(gr*2 + gc)*DATA_W +: DATA_W] = act_r;
                end
            end

            // Stage O6: Optional 2x2 max-pool & 2-bank OFM write-back
            wire [DATA_W-1:0] a00 = act_bus[0*DATA_W +: DATA_W];
            wire [DATA_W-1:0] a01 = act_bus[1*DATA_W +: DATA_W];
            wire [DATA_W-1:0] a10 = act_bus[2*DATA_W +: DATA_W];
            wire [DATA_W-1:0] a11 = act_bus[3*DATA_W +: DATA_W];

            reg [DATA_W-1:0] a01_r, a11_r;
            reg [DATA_W-1:0] pool_top_r, pool_bot_r;

            always @(posedge clk) begin
                if (o5_valid) begin
                    a01_r      <= a01;
                    a11_r      <= a11;
                    pool_top_r <= ($signed(a00) >= $signed(a01)) ? a00 : a01;
                    pool_bot_r <= ($signed(a10) >= $signed(a11)) ? a10 : a11;
                end
            end

            wire [DATA_W-1:0] pool_max = ($signed(pool_top_r) >= $signed(pool_bot_r)) ?
                                         pool_top_r : pool_bot_r;

            wire [DATA_W-1:0] ofm_din_b0 = cfg_pool_en_r ? pool_max : (o5_valid ? a00 : a01_r);
            wire [DATA_W-1:0] ofm_din_b1 = cfg_pool_en_r ? pool_max : (o5_valid ? a10 : a11_r);

            // 2 row-interleaved single-port OFM BRAMs per output channel (bank = y[0])
            reg [DATA_W-1:0] ofm_b0 [0:OFM_DEPTH-1];
            reg [DATA_W-1:0] ofm_b1 [0:OFM_DEPTH-1];
            reg [DATA_W-1:0] ofm_q0, ofm_q1;

            always @(posedge clk) begin
                if (ofm_we_b0) ofm_b0[ofm_addr] <= ofm_din_b0;
                ofm_q0 <= ofm_b0[ofm_addr];
            end
            always @(posedge clk) begin
                if (ofm_we_b1) ofm_b1[ofm_addr] <= ofm_din_b1;
                ofm_q1 <= ofm_b1[ofm_addr];
            end

            assign ofm_rd_bus[goc*DATA_W +: DATA_W] = ofm_y0_d1 ? ofm_q1 : ofm_q0;
        end
    endgenerate

endmodule
