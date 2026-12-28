// Raman Spectroscopy Non-Negative Least-Squares (NNLS) 4-Component Spectral
// Deconvolution Engine.
//
// Runs 2 unrolled projected-gradient NNLS iterations plus final residual evaluation
// across N_PIX parallel spatial Raman-map pixel pipelines sharing a broadcast
// 4-component reference spectrum matrix A[c][b]:
//   Stage 0: Synchronous fetch of N_BAND x 8-bit measured spectrum y[b] from
//            each pixel pipeline's private BRAM (meas_mem).
//   Stage 1: Matched-filter initialization x1[c] = (sum_b A[c][b] * y[b]) >> 6.
//   Stage 2: Forward spectral synthesis yhat1[b] = (sum_c A[c][b] * (x1[c] >> 4)) >> 6,
//            signed 9-bit clamped residual r1[b] = clamp_s9(y[b] - yhat1[b]).
//   Stage 3: Back-projected gradient g[c] = sum_b A[c][b] * r1[b],
//            step-scaled NNLS projection x2[c] = clamp_0_4095(x1[c] + (g[c] >>> step_shift)).
//   Stage 4: Final forward synthesis yhat2[b] = (sum_c A[c][b] * (x2[c] >> 4)) >> 6,
//            quantized final goodness-of-fit residual |y[b] - yhat2[b]|,
//            written back with x2[c] to private conc_mem and resid_mem BRAMs.
//
// Pure Verilog-2005.

module raman_nnls_pipe #(
    parameter N_BAND = 16,
    parameter N_COMP = 4,
    parameter DEPTH  = 4096,
    parameter ADDR_W = 12
) (
    input  wire                       clk,
    input  wire                       rst,

    // Broadcast pure-component Raman reference spectra A[c][b] (6-bit unsigned)
    input  wire [N_COMP*N_BAND*6-1:0] basis_flat,
    input  wire [2:0]                 step_shift_q,

    // Measured Raman spectrum BRAM write port
    input  wire                       meas_we,
    input  wire [ADDR_W-1:0]          meas_addr,
    input  wire [N_BAND*8-1:0]        meas_wdata,

    // Shared pipeline scan control
    input  wire [ADDR_W-1:0]          s0_addr,
    input  wire                       s4_valid,
    input  wire [ADDR_W-1:0]          s4_addr,

    // Concentration and final residual BRAM synchronous readout
    input  wire [ADDR_W-1:0]          rd_addr,
    input  wire [1:0]                 rd_comp_q,
    input  wire [3:0]                 rd_band_q,
    output wire [11:0]                rd_conc_o,
    output wire [3:0]                 rd_resid_o
);

    localparam BAND_LOG   = (N_BAND <= 2) ? 1 :
                            (N_BAND <= 4) ? 2 :
                            (N_BAND <= 8) ? 3 :
                            (N_BAND <= 16) ? 4 : 5;
    localparam COMP_LOG   = (N_COMP <= 2) ? 1 :
                            (N_COMP <= 4) ? 2 : 3;

    localparam MF_PROD_W  = 14;
    localparam MF_SUM_W   = MF_PROD_W + BAND_LOG;
    localparam MF_TREE_N  = 2 * N_BAND - 1;

    localparam FWD_PROD_W = 14;
    localparam FWD_SUM_W  = FWD_PROD_W + COMP_LOG;
    localparam FWD_TREE_N = 2 * N_COMP - 1;

    localparam GRD_PROD_W = 15;
    localparam GRD_SUM_W  = GRD_PROD_W + BAND_LOG;
    localparam GRD_TREE_N = 2 * N_BAND - 1;

    // -------------------------------------------------------------------------
    // Private simple dual-port BRAMs (1 write port, 1 sync read port, NO reset)
    // -------------------------------------------------------------------------
    reg [N_BAND*8-1:0]  meas_mem  [0:DEPTH-1];
    reg [N_COMP*12-1:0] conc_mem  [0:DEPTH-1];
    reg [N_BAND*4-1:0]  resid_mem [0:DEPTH-1];

    reg [N_BAND*8-1:0]  y_s1;
    reg [N_COMP*12-1:0] rd_conc_word;
    reg [N_BAND*4-1:0]  rd_resid_word;

    always @(posedge clk) begin
        if (meas_we)
            meas_mem[meas_addr] <= meas_wdata;
        y_s1 <= meas_mem[s0_addr];
    end

    // -------------------------------------------------------------------------
    // Stage 1: Matched-filter initialization x1[c] = (sum_b A[c][b] * y[b]) >> 6
    // -------------------------------------------------------------------------
    wire [N_COMP*12-1:0] x1_s1_bus;

    genvar c, b, s, k;
    generate
        for (c = 0; c < N_COMP; c = c + 1) begin : gen_s1_comp
            wire [MF_TREE_N*MF_SUM_W-1:0] mf_tree;

            for (b = 0; b < N_BAND; b = b + 1) begin : gen_s1_mul
                wire [5:0]  a_cb = basis_flat[(c*N_BAND + b)*6 +: 6];
                wire [7:0]  y_b  = y_s1[b*8 +: 8];
                wire [13:0] prod = a_cb * y_b;
                assign mf_tree[b*MF_SUM_W +: MF_SUM_W] = {{(MF_SUM_W-14){1'b0}}, prod};
            end

            for (s = 0; s < BAND_LOG; s = s + 1) begin : gen_s1_stg
                localparam CNT     = N_BAND >> (s + 1);
                localparam SRC_OFF = (s == 0) ? 0 : (2 * N_BAND - (N_BAND >> (s - 1)));
                localparam DST_OFF = 2 * N_BAND - (N_BAND >> s);
                localparam IN_W    = MF_PROD_W + s;
                localparam OUT_W   = MF_PROD_W + s + 1;

                for (k = 0; k < CNT; k = k + 1) begin : gen_s1_node
                    wire [IN_W-1:0]  lhs = mf_tree[(SRC_OFF + 2*k)*MF_SUM_W +: IN_W];
                    wire [IN_W-1:0]  rhs = mf_tree[(SRC_OFF + 2*k + 1)*MF_SUM_W +: IN_W];
                    wire [OUT_W-1:0] sum = {1'b0, lhs} + {1'b0, rhs};

                    if (OUT_W == MF_SUM_W) begin : gen_s1_root
                        assign mf_tree[(DST_OFF + k)*MF_SUM_W +: MF_SUM_W] = sum;
                    end else begin : gen_s1_ext
                        assign mf_tree[(DST_OFF + k)*MF_SUM_W +: MF_SUM_W] =
                            {{(MF_SUM_W-OUT_W){1'b0}}, sum};
                    end
                end
            end

            wire [MF_SUM_W-1:0] mf_root = mf_tree[(MF_TREE_N-1)*MF_SUM_W +: MF_SUM_W];
            wire [19:0]         mf_ext  = {{(20-MF_SUM_W){1'b0}}, mf_root};
            wire [11:0]         x1_c    = (|mf_ext[19:18]) ? 12'd4095 : mf_ext[17:6];
            assign x1_s1_bus[c*12 +: 12] = x1_c;
        end
    endgenerate

    // Stage 1 -> Stage 2 pipeline registers
    reg [N_COMP*12-1:0] x1_s2;
    reg [N_BAND*8-1:0]  y_s2;

    always @(posedge clk) begin
        if (rst) begin
            x1_s2 <= {(N_COMP*12){1'b0}};
            y_s2  <= {(N_BAND*8){1'b0}};
        end else begin
            x1_s2 <= x1_s1_bus;
            y_s2  <= y_s1;
        end
    end

    // -------------------------------------------------------------------------
    // Stage 2: Forward model yhat1[b] = (sum_c A[c][b] * x1_hi[c]) >> 6,
    //          residual r1[b] = clamp_s9(y[b] - yhat1[b])
    // -------------------------------------------------------------------------
    wire [N_BAND*9-1:0] r_s2_bus;

    generate
        for (b = 0; b < N_BAND; b = b + 1) begin : gen_s2_band
            wire [FWD_TREE_N*FWD_SUM_W-1:0] fwd_tree;

            for (c = 0; c < N_COMP; c = c + 1) begin : gen_s2_mul
                wire [5:0]  a_cb  = basis_flat[(c*N_BAND + b)*6 +: 6];
                wire [7:0]  x1_hi = x1_s2[c*12 + 4 +: 8];
                wire [13:0] prod  = a_cb * x1_hi;
                assign fwd_tree[c*FWD_SUM_W +: FWD_SUM_W] = {{(FWD_SUM_W-14){1'b0}}, prod};
            end

            for (s = 0; s < COMP_LOG; s = s + 1) begin : gen_s2_stg
                localparam CNT     = N_COMP >> (s + 1);
                localparam SRC_OFF = (s == 0) ? 0 : (2 * N_COMP - (N_COMP >> (s - 1)));
                localparam DST_OFF = 2 * N_COMP - (N_COMP >> s);
                localparam IN_W    = FWD_PROD_W + s;
                localparam OUT_W   = FWD_PROD_W + s + 1;

                for (k = 0; k < CNT; k = k + 1) begin : gen_s2_node
                    wire [IN_W-1:0]  lhs = fwd_tree[(SRC_OFF + 2*k)*FWD_SUM_W +: IN_W];
                    wire [IN_W-1:0]  rhs = fwd_tree[(SRC_OFF + 2*k + 1)*FWD_SUM_W +: IN_W];
                    wire [OUT_W-1:0] sum = {1'b0, lhs} + {1'b0, rhs};

                    if (OUT_W == FWD_SUM_W) begin : gen_s2_root
                        assign fwd_tree[(DST_OFF + k)*FWD_SUM_W +: FWD_SUM_W] = sum;
                    end else begin : gen_s2_ext
                        assign fwd_tree[(DST_OFF + k)*FWD_SUM_W +: FWD_SUM_W] =
                            {{(FWD_SUM_W-OUT_W){1'b0}}, sum};
                    end
                end
            end

            wire [FWD_SUM_W-1:0] fwd_root = fwd_tree[(FWD_TREE_N-1)*FWD_SUM_W +: FWD_SUM_W];
            wire [9:0]           yhat_b   = fwd_root[15:6];
            wire [7:0]           y_b      = y_s2[b*8 +: 8];
            wire signed [10:0]   r_full   = $signed({3'b000, y_b}) - $signed({1'b0, yhat_b});
            wire signed [8:0]    r_clamp  = (r_full < -11'sd256) ? -9'sd256 : $signed(r_full[8:0]);

            assign r_s2_bus[b*9 +: 9] = r_clamp;
        end
    endgenerate

    // Stage 2 -> Stage 3 pipeline registers
    reg [N_BAND*9-1:0]  r_s3;
    reg [N_COMP*12-1:0] x1_s3;
    reg [N_BAND*8-1:0]  y_s3;

    always @(posedge clk) begin
        if (rst) begin
            r_s3  <= {(N_BAND*9){1'b0}};
            x1_s3 <= {(N_COMP*12){1'b0}};
            y_s3  <= {(N_BAND*8){1'b0}};
        end else begin
            r_s3  <= r_s2_bus;
            x1_s3 <= x1_s2;
            y_s3  <= y_s2;
        end
    end

    // -------------------------------------------------------------------------
    // Stage 3: Back-projected gradient g[c] = sum_b A[c][b] * r1[b],
    //          NNLS non-negativity projection x2[c] = clamp_0_4095(x1 + (g >>> step))
    // -------------------------------------------------------------------------
    wire [N_COMP*12-1:0] x2_s3_bus;

    generate
        for (c = 0; c < N_COMP; c = c + 1) begin : gen_s3_comp
            wire [GRD_TREE_N*GRD_SUM_W-1:0] grd_tree;

            for (b = 0; b < N_BAND; b = b + 1) begin : gen_s3_mul
                wire signed [6:0]  a_s    = $signed({1'b0, basis_flat[(c*N_BAND + b)*6 +: 6]});
                wire signed [8:0]  r_b    = $signed(r_s3[b*9 +: 9]);
                wire signed [15:0] p_full = a_s * r_b;
                wire signed [14:0] p_s15  = p_full[14:0];
                assign grd_tree[b*GRD_SUM_W +: GRD_SUM_W] =
                    {{(GRD_SUM_W-15){p_s15[14]}}, p_s15};
            end

            for (s = 0; s < BAND_LOG; s = s + 1) begin : gen_s3_stg
                localparam CNT     = N_BAND >> (s + 1);
                localparam SRC_OFF = (s == 0) ? 0 : (2 * N_BAND - (N_BAND >> (s - 1)));
                localparam DST_OFF = 2 * N_BAND - (N_BAND >> s);
                localparam IN_W    = GRD_PROD_W + s;
                localparam OUT_W   = GRD_PROD_W + s + 1;

                for (k = 0; k < CNT; k = k + 1) begin : gen_s3_node
                    wire signed [IN_W-1:0]  lhs = grd_tree[(SRC_OFF + 2*k)*GRD_SUM_W +: IN_W];
                    wire signed [IN_W-1:0]  rhs = grd_tree[(SRC_OFF + 2*k + 1)*GRD_SUM_W +: IN_W];
                    wire signed [OUT_W-1:0] sum = $signed({lhs[IN_W-1], lhs}) +
                                                  $signed({rhs[IN_W-1], rhs});

                    if (OUT_W == GRD_SUM_W) begin : gen_s3_root
                        assign grd_tree[(DST_OFF + k)*GRD_SUM_W +: GRD_SUM_W] = sum;
                    end else begin : gen_s3_ext
                        assign grd_tree[(DST_OFF + k)*GRD_SUM_W +: GRD_SUM_W] =
                            {{(GRD_SUM_W-OUT_W){sum[OUT_W-1]}}, sum};
                    end
                end
            end

            // Parameter-safe arithmetic shift directly at width GRD_SUM_W (no zero-count replication)
            wire signed [GRD_SUM_W-1:0] g_root = grd_tree[(GRD_TREE_N-1)*GRD_SUM_W +: GRD_SUM_W];
            reg  signed [GRD_SUM_W-1:0] g_step;
            always @* begin
                case (step_shift_q)
                    3'd0: g_step = g_root;
                    3'd1: g_step = g_root >>> 1;
                    3'd2: g_step = g_root >>> 2;
                    3'd3: g_step = g_root >>> 3;
                    3'd4: g_step = g_root >>> 4;
                    3'd5: g_step = g_root >>> 5;
                    3'd6: g_step = g_root >>> 6;
                    3'd7: g_step = g_root >>> 7;
                endcase
            end

            wire [11:0]                 x1_c  = x1_s3[c*12 +: 12];
            wire signed [GRD_SUM_W:0]   x_upd = $signed({{(GRD_SUM_W+1-12){1'b0}}, x1_c}) +
                                                $signed({g_step[GRD_SUM_W-1], g_step});
            wire [11:0]                 x2_c  = x_upd[GRD_SUM_W]             ? 12'd0 :
                                                (|x_upd[GRD_SUM_W-1:12])     ? 12'd4095 :
                                                                               x_upd[11:0];

            assign x2_s3_bus[c*12 +: 12] = x2_c;
        end
    endgenerate

    // Stage 3 -> Stage 4 pipeline registers
    reg [N_COMP*12-1:0] x2_s4;
    reg [N_BAND*8-1:0]  y_s4;

    always @(posedge clk) begin
        if (rst) begin
            x2_s4 <= {(N_COMP*12){1'b0}};
            y_s4  <= {(N_BAND*8){1'b0}};
        end else begin
            x2_s4 <= x2_s3_bus;
            y_s4  <= y_s3;
        end
    end

    // -------------------------------------------------------------------------
    // Stage 4: Final forward model yhat2[b] = (sum_c A[c][b] * x2_hi[c]) >> 6,
    //          quantized final goodness-of-fit residual |y[b] - yhat2[b]|
    // -------------------------------------------------------------------------
    wire [N_BAND*4-1:0] resid_s4_bus;

    generate
        for (b = 0; b < N_BAND; b = b + 1) begin : gen_s4_band
            wire [FWD_TREE_N*FWD_SUM_W-1:0] fwd2_tree;

            for (c = 0; c < N_COMP; c = c + 1) begin : gen_s4_mul
                wire [5:0]  a_cb  = basis_flat[(c*N_BAND + b)*6 +: 6];
                wire [7:0]  x2_hi = x2_s4[c*12 + 4 +: 8];
                wire [13:0] prod  = a_cb * x2_hi;
                assign fwd2_tree[c*FWD_SUM_W +: FWD_SUM_W] = {{(FWD_SUM_W-14){1'b0}}, prod};
            end

            for (s = 0; s < COMP_LOG; s = s + 1) begin : gen_s4_stg
                localparam CNT     = N_COMP >> (s + 1);
                localparam SRC_OFF = (s == 0) ? 0 : (2 * N_COMP - (N_COMP >> (s - 1)));
                localparam DST_OFF = 2 * N_COMP - (N_COMP >> s);
                localparam IN_W    = FWD_PROD_W + s;
                localparam OUT_W   = FWD_PROD_W + s + 1;

                for (k = 0; k < CNT; k = k + 1) begin : gen_s4_node
                    wire [IN_W-1:0]  lhs = fwd2_tree[(SRC_OFF + 2*k)*FWD_SUM_W +: IN_W];
                    wire [IN_W-1:0]  rhs = fwd2_tree[(SRC_OFF + 2*k + 1)*FWD_SUM_W +: IN_W];
                    wire [OUT_W-1:0] sum = {1'b0, lhs} + {1'b0, rhs};

                    if (OUT_W == FWD_SUM_W) begin : gen_s4_root
                        assign fwd2_tree[(DST_OFF + k)*FWD_SUM_W +: FWD_SUM_W] = sum;
                    end else begin : gen_s4_ext
                        assign fwd2_tree[(DST_OFF + k)*FWD_SUM_W +: FWD_SUM_W] =
                            {{(FWD_SUM_W-OUT_W){1'b0}}, sum};
                    end
                end
            end

            wire [FWD_SUM_W-1:0] fwd2_root = fwd2_tree[(FWD_TREE_N-1)*FWD_SUM_W +: FWD_SUM_W];
            wire [9:0]           yhat2_b   = fwd2_root[15:6];
            wire [7:0]           y_b       = y_s4[b*8 +: 8];
            wire signed [10:0]   r2_full   = $signed({3'b000, y_b}) - $signed({1'b0, yhat2_b});
            wire signed [8:0]    r2_clamp  = (r2_full < -11'sd256) ? -9'sd256 : $signed(r2_full[8:0]);
            wire [8:0]           r2_abs    = r2_clamp[8] ? (9'd0 - r2_clamp) : r2_clamp;
            wire [3:0]           r2_quant  = r2_abs[8] ? 4'hF : r2_abs[7:4];

            assign resid_s4_bus[b*4 +: 4] = r2_quant;
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Writeback & synchronous readout of conc_mem and final resid_mem
    // -------------------------------------------------------------------------
    always @(posedge clk) begin
        if (s4_valid) begin
            conc_mem[s4_addr]  <= x2_s4;
            resid_mem[s4_addr] <= resid_s4_bus;
        end
        rd_conc_word  <= conc_mem[rd_addr];
        rd_resid_word <= resid_mem[rd_addr];
    end

    reg [11:0] conc_sel;
    reg [3:0]  resid_sel;
    integer ic, ib;

    always @* begin
        conc_sel = 12'd0;
        for (ic = 0; ic < N_COMP; ic = ic + 1) begin
            if ({30'd0, rd_comp_q} == ic)
                conc_sel = rd_conc_word[ic*12 +: 12];
        end
    end

    always @* begin
        resid_sel = 4'd0;
        for (ib = 0; ib < N_BAND; ib = ib + 1) begin
            if ({28'd0, rd_band_q} == ib)
                resid_sel = rd_resid_word[ib*4 +: 4];
        end
    end

    assign rd_conc_o  = conc_sel;
    assign rd_resid_o = resid_sel;

endmodule


module raman_spec_fit #(
    parameter N_PIX  = 16,
    parameter N_BAND = 16,
    parameter N_COMP = 4,
    parameter DEPTH  = 4096,
    parameter ADDR_W = 12
) (
    input  wire              clk,
    input  wire              rst,

    // Pure chemical basis spectrum loader (shared & broadcast, gated by !busy)
    input  wire              basis_we,
    input  wire [1:0]        basis_comp,
    input  wire [3:0]        basis_band,
    input  wire [5:0]        basis_val,
    input  wire              step_we,
    input  wire [2:0]        step_shift,

    // Measured Raman map BRAM loader (shift bands 0..N_BAND-1, then commit)
    input  wire              meas_shift_en,
    input  wire [7:0]        meas_band_data,
    input  wire              meas_commit,
    input  wire [4:0]        meas_pix,
    input  wire [ADDR_W-1:0] meas_addr,

    // Spatial scan control
    input  wire              start,
    input  wire [ADDR_W:0]   n_pts,
    output wire              busy,
    output reg               done,

    // Converged concentration and final quantized fit residual readout (1-cycle latency)
    input  wire [4:0]        rd_pix,
    input  wire [ADDR_W-1:0] rd_addr,
    input  wire [1:0]        rd_comp,
    input  wire [3:0]        rd_band,
    output wire [11:0]       rd_conc,
    output wire [3:0]        rd_resid
);

    reg [N_COMP*N_BAND*6-1:0] basis_flat;
    reg [2:0]                 step_shift_q;

    integer ic, ib;
    always @(posedge clk) begin
        if (rst) begin
            basis_flat   <= {(N_COMP*N_BAND*6){1'b0}};
            step_shift_q <= 3'd4;
        end else if (!busy) begin
            if (basis_we) begin
                for (ic = 0; ic < N_COMP; ic = ic + 1) begin
                    for (ib = 0; ib < N_BAND; ib = ib + 1) begin
                        if ({30'd0, basis_comp} == ic && {28'd0, basis_band} == ib)
                            basis_flat[(ic*N_BAND + ib)*6 +: 6] <= basis_val;
                    end
                end
            end
            if (step_we)
                step_shift_q <= step_shift;
        end
    end

    reg [N_BAND*8-1:0] meas_stage;

    always @(posedge clk) begin
        if (rst)
            meas_stage <= {(N_BAND*8){1'b0}};
        else if (meas_shift_en)
            meas_stage <= {meas_band_data, meas_stage[N_BAND*8-1:8]};
    end

    // Spatial scan pipeline controller (4 stages: S1..S4)
    reg              run;
    reg [ADDR_W-1:0] s0_addr;
    reg [ADDR_W:0]   rem_cnt;
    reg              s1_valid, s2_valid, s3_valid, s4_valid;
    reg [ADDR_W-1:0] s1_addr, s2_addr, s3_addr, s4_addr;

    assign busy = run | s1_valid | s2_valid | s3_valid | s4_valid;

    localparam [ADDR_W:0] DEPTH_LIM = DEPTH;
    wire [ADDR_W:0] pts_clamped = (n_pts > DEPTH_LIM) ? DEPTH_LIM : n_pts;

    always @(posedge clk) begin
        if (rst) begin
            run      <= 1'b0;
            s0_addr  <= {ADDR_W{1'b0}};
            rem_cnt  <= {(ADDR_W+1){1'b0}};
            s1_valid <= 1'b0; s2_valid <= 1'b0; s3_valid <= 1'b0; s4_valid <= 1'b0;
            s1_addr  <= {ADDR_W{1'b0}}; s2_addr  <= {ADDR_W{1'b0}};
            s3_addr  <= {ADDR_W{1'b0}}; s4_addr  <= {ADDR_W{1'b0}};
            done     <= 1'b0;
        end else begin
            s1_valid <= run;      s1_addr <= s0_addr;
            s2_valid <= s1_valid; s2_addr <= s1_addr;
            s3_valid <= s2_valid; s3_addr <= s2_addr;
            s4_valid <= s3_valid; s4_addr <= s3_addr;

            if (run) begin
                if (rem_cnt <= {{ADDR_W{1'b0}}, 1'b1}) begin
                    run     <= 1'b0;
                    rem_cnt <= {(ADDR_W+1){1'b0}};
                end else begin
                    s0_addr <= s0_addr + {{(ADDR_W-1){1'b0}}, 1'b1};
                    rem_cnt <= rem_cnt - {{(ADDR_W-1){1'b0}}, 1'b1};
                end
            end else if (start && !busy) begin
                if (pts_clamped == {(ADDR_W+1){1'b0}}) begin
                    done <= 1'b1;
                end else begin
                    run     <= 1'b1;
                    s0_addr <= {ADDR_W{1'b0}};
                    rem_cnt <= pts_clamped;
                    done    <= 1'b0;
                end
            end

            if (!run && !s1_valid && !s2_valid && !s3_valid && s4_valid)
                done <= 1'b1;
        end
    end

    reg [4:0] rd_pix_q;
    reg [1:0] rd_comp_q;
    reg [3:0] rd_band_q;

    always @(posedge clk) begin
        if (rst) begin
            rd_pix_q  <= 5'd0;
            rd_comp_q <= 2'd0;
            rd_band_q <= 4'd0;
        end else begin
            rd_pix_q  <= rd_pix;
            rd_comp_q <= rd_comp;
            rd_band_q <= rd_band;
        end
    end

    wire [N_PIX*12-1:0] pipe_conc_bus;
    wire [N_PIX*4-1:0]  pipe_resid_bus;

    genvar p;
    generate
        for (p = 0; p < N_PIX; p = p + 1) begin : gen_pix
            wire pix_meas_we = meas_commit && !busy && ({27'd0, meas_pix} == p);

            raman_nnls_pipe #(
                .N_BAND (N_BAND),
                .N_COMP (N_COMP),
                .DEPTH  (DEPTH),
                .ADDR_W (ADDR_W)
            ) u_pipe (
                .clk          (clk),
                .rst          (rst),
                .basis_flat   (basis_flat),
                .step_shift_q (step_shift_q),
                .meas_we      (pix_meas_we),
                .meas_addr    (meas_addr),
                .meas_wdata   (meas_stage),
                .s0_addr      (s0_addr),
                .s4_valid     (s4_valid),
                .s4_addr      (s4_addr),
                .rd_addr      (rd_addr),
                .rd_comp_q    (rd_comp_q),
                .rd_band_q    (rd_band_q),
                .rd_conc_o    (pipe_conc_bus[p*12 +: 12]),
                .rd_resid_o   (pipe_resid_bus[p*4 +: 4])
            );
        end
    endgenerate

    reg [11:0] rd_conc_mux;
    reg [3:0]  rd_resid_mux;
    integer ip;

    always @* begin
        rd_conc_mux  = 12'd0;
        rd_resid_mux = 4'd0;
        for (ip = 0; ip < N_PIX; ip = ip + 1) begin
            if ({27'd0, rd_pix_q} == ip) begin
                rd_conc_mux  = pipe_conc_bus[ip*12 +: 12];
                rd_resid_mux = pipe_resid_bus[ip*4 +: 4];
            end
        end
    end

    assign rd_conc  = rd_conc_mux;
    assign rd_resid = rd_resid_mux;

endmodule
