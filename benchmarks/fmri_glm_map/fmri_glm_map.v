// Functional MRI (fMRI) General Linear Model (GLM) Hemodynamic Response
// Function (HRF) Voxel-Wise Brain Activation Mapper
//
// Executes massively parallel voxel-wise GLM regression across N_SLICES
// independent brain-slice pipelines. Each slice stores VOX_DEPTH voxels of
// N_TR-point signed W-bit BOLD time-series signals in a private simple
// dual-port BRAM. During a volume scan, each slice correlates every voxel's
// BOLD time series in parallel against N_REG=4 broadcast HRF design-matrix
// regressors (pseudoinverse rows of (X^T X)^-1 X^T) via N_REG*N_TR signed WxW
// multipliers and N_REG fully pipelined signed binary adder trees to estimate
// the 4 parameter weights beta_0..beta_3.
//
// A pipelined linear contrast combiner forms c = sum_r w_r * beta_r using
// programmable 3-bit signed shift/scale contrast weights w_r in
// {-2, -1, -0.5, 0, +0.5, +1, +2}. Each slice tracks its full-precision peak
// activation contrast score and voxel ID (lowest ID breaks ties), quantizes
// and saturates the contrast score to a signed ACT_W-bit (8-bit) statistical
// activation map written to a private per-slice output BRAM, and counts
// suprathreshold active voxels (act_val >= act_thresh). A 2-stage pipelined
// OR reduction produces the global any_active alert flag.
//
// Default synthesis parameters:
//   N_SLICES=64, N_TR=32, N_REG=4, W=8, ACT_W=8, VOX_DEPTH=16384
//   -> 64 * 4 * 32 = 8,192 signed 8x8 multipliers
//   -> 64 * 8 * (256 + 8) = 135,168 BRAM slices (2048-deep chunks)
//   -> 143 total I/O pins
//
// Host interface:
//   - Shared 8-bit signed bus `data_in`:
//       * BOLD volume loader: assert `bold_shift_en` for N_TR cycles (TR 0
//         first .. TR N_TR-1 last), then pulse `bold_commit` with `wr_slice`
//         and `wr_addr` to commit the voxel time series in 1 cycle.
//       * HRF design-matrix loader: pulse `reg_we` with `reg_sel` (0..3),
//         `reg_tr` (0..N_TR-1), and `data_in`.
//       * GLM config loader: pulse `cfg_we` with `cfg_addr`:
//           2'd0: contrast weights c0 = data_in[2:0], c1 = data_in[5:3]
//           2'd1: contrast weights c2 = data_in[2:0], c3 = data_in[5:3]
//                 encoding: [2]=sign (0:+, 1:-), [1:0]=scale (0:0, 1:1x, 2:2x, 3:0.5x)
//           2'd2: quant_shift_sel = data_in[2:0] (arithmetic right shift by 2*sel)
//           2'd3: act_thresh = data_in[7:0] (signed 8-bit active-voxel threshold)
//   - Scan control: pulse `start` with `n_voxels` (0..VOX_DEPTH); `busy` stays
//     high until all pipeline, BRAM write, and global reduction stages finish
//     and `done` asserts.
//   - Readout (3-cycle uniform latency from `(rd_slice, rd_addr)`):
//       `rd_act_val` (signed 8-bit activation map value at `rd_addr`),
//       `rd_peak_val` (signed full-precision peak contrast score),
//       `rd_peak_voxel` (voxel ID of peak), `rd_active_cnt` (suprathreshold
//       voxel count in `rd_slice`), and global `any_active`.

module fmri_slice_pipe #(
    parameter integer N_TR      = 32,
    parameter integer LOG_TR    = 5,
    parameter integer N_REG     = 4,
    parameter integer W         = 8,
    parameter integer ACT_W     = 8,
    parameter integer VOX_DEPTH = 16384,
    parameter integer ADDR_W    = 14,
    parameter integer PROD_W    = 2 * W,
    parameter integer BETA_W    = PROD_W + LOG_TR,
    parameter integer TERM_W    = BETA_W + 1,
    parameter integer PAIR_W    = BETA_W + 2,
    parameter integer CONT_W    = BETA_W + 3
) (
    input  wire                        clk,

    // BOLD volume BRAM write port
    input  wire                        bold_we,
    input  wire [ADDR_W-1:0]           bold_waddr,
    input  wire [N_TR*W-1:0]           bold_wdata,

    // Scan read address & broadcast GLM configuration
    input  wire [ADDR_W-1:0]           scan_raddr,
    input  wire [N_REG*N_TR*W-1:0]     hrf_vec,
    input  wire [N_REG*3-1:0]          contrast_cfg,
    input  wire [2:0]                  quant_shift_sel,
    input  wire signed [ACT_W-1:0]     act_thresh,

    // Shared pipeline control signals
    input  wire                        clear_stats,
    input  wire                        pipe_c_valid,
    input  wire                        pipe_c_first,
    input  wire [ADDR_W-1:0]           pipe_c_id,
    input  wire                        pipe_w_valid,
    input  wire [ADDR_W-1:0]           pipe_w_id,

    // Readback address for activation map BRAM
    input  wire [ADDR_W-1:0]           rd_addr,

    // Slice outputs
    output reg  signed [ACT_W-1:0]     act_rd,
    output reg  signed [CONT_W-1:0]    peak_val,
    output reg  [ADDR_W-1:0]           peak_voxel,
    output reg  [ADDR_W:0]             active_cnt,
    output reg                         has_active
);
    localparam integer TR_BUS_W = N_TR * W;

    // -------------------------------------------------------------------------
    // Stage 0: Private simple dual-port BOLD time-series BRAM (1W1R, no reset)
    // -------------------------------------------------------------------------
    reg [TR_BUS_W-1:0] bold_mem [0:VOX_DEPTH-1];
    reg [TR_BUS_W-1:0] bold_rd;

    always @(posedge clk) begin
        if (bold_we)
            bold_mem[bold_waddr] <= bold_wdata;
        bold_rd <= bold_mem[scan_raddr];
    end

    // -------------------------------------------------------------------------
    // Stages 1 .. LOG_TR+1: N_REG parallel HRF dot-product engines
    //   Stage 1: N_REG * N_TR parallel signed WxW multipliers, registered
    //   Stages 2 .. LOG_TR+1: pipelined growing-width signed binary adder trees
    // -------------------------------------------------------------------------
    wire [N_REG*BETA_W-1:0] beta_bus;

    genvar r, t, s, k;
    generate
        for (r = 0; r < N_REG; r = r + 1) begin : gen_reg
            wire [(LOG_TR+1)*N_TR*BETA_W-1:0] tree_bus;

            // Stage 1: signed WxW multipliers for regressor r
            for (t = 0; t < N_TR; t = t + 1) begin : gen_mul
                wire signed [W-1:0]      y_t = bold_rd[t*W +: W];
                wire signed [W-1:0]      x_t = hrf_vec[(r*N_TR + t)*W +: W];
                wire signed [PROD_W-1:0] p_d = y_t * x_t;
                reg  signed [PROD_W-1:0] p_q;

                always @(posedge clk) begin
                    p_q <= p_d;
                end

                assign tree_bus[t*BETA_W +: PROD_W] = p_q;
                if (PROD_W < BETA_W) begin : gen_pad0
                    assign tree_bus[t*BETA_W + PROD_W +: (BETA_W - PROD_W)] =
                        {(BETA_W - PROD_W){1'b0}};
                end
            end

            // Stages 2 .. LOG_TR+1: pipelined exact-width signed adder tree
            for (s = 0; s < LOG_TR; s = s + 1) begin : gen_stage
                localparam integer N_OUT = N_TR >> (s + 1);
                localparam integer IN_W  = PROD_W + s;
                localparam integer OUT_W = PROD_W + s + 1;

                for (k = 0; k < N_OUT; k = k + 1) begin : gen_add
                    wire signed [IN_W-1:0]  a_in = tree_bus[(s*N_TR + 2*k    )*BETA_W +: IN_W];
                    wire signed [IN_W-1:0]  b_in = tree_bus[(s*N_TR + 2*k + 1)*BETA_W +: IN_W];
                    reg  signed [OUT_W-1:0] sum_q;

                    always @(posedge clk) begin
                        sum_q <= $signed({a_in[IN_W-1], a_in}) + $signed({b_in[IN_W-1], b_in});
                    end

                    assign tree_bus[((s+1)*N_TR + k)*BETA_W +: OUT_W] = sum_q;
                    if (OUT_W < BETA_W) begin : gen_pad
                        assign tree_bus[((s+1)*N_TR + k)*BETA_W + OUT_W +: (BETA_W - OUT_W)] =
                            {(BETA_W - OUT_W){1'b0}};
                    end
                end

                for (k = N_OUT; k < N_TR; k = k + 1) begin : gen_unused
                    assign tree_bus[((s+1)*N_TR + k)*BETA_W +: BETA_W] = {BETA_W{1'b0}};
                end
            end

            assign beta_bus[r*BETA_W +: BETA_W] = tree_bus[LOG_TR*N_TR*BETA_W +: BETA_W];
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Contrast Stage A (Cycle LOG_TR+2): programmable shift/scale & sign apply
    // -------------------------------------------------------------------------
    wire [N_REG*TERM_W-1:0] term_bus;

    generate
        for (r = 0; r < N_REG; r = r + 1) begin : gen_cweight
            wire [BETA_W-1:0]       b_val   = beta_bus[r*BETA_W +: BETA_W];
            wire [2:0]              c_w     = contrast_cfg[r*3 +: 3];
            wire                    c_sign  = c_w[2];
            wire [1:0]              c_scale = c_w[1:0];

            reg  signed [TERM_W-1:0] mag_val;
            always @(*) begin
                case (c_scale)
                    2'd0:    mag_val = {TERM_W{1'b0}};
                    2'd1:    mag_val = $signed({b_val[BETA_W-1], b_val});
                    2'd2:    mag_val = $signed({b_val, 1'b0});
                    default: mag_val = $signed({{2{b_val[BETA_W-1]}}, b_val[BETA_W-1:1]});
                endcase
            end

            reg signed [TERM_W-1:0] term_q;
            always @(posedge clk) begin
                term_q <= c_sign ? (-mag_val) : mag_val;
            end

            assign term_bus[r*TERM_W +: TERM_W] = term_q;
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Contrast Stage B (Cycle LOG_TR+3): pair sums
    // -------------------------------------------------------------------------
    wire signed [TERM_W-1:0] t0 = term_bus[0*TERM_W +: TERM_W];
    wire signed [TERM_W-1:0] t1 = term_bus[1*TERM_W +: TERM_W];
    wire signed [TERM_W-1:0] t2 = term_bus[2*TERM_W +: TERM_W];
    wire signed [TERM_W-1:0] t3 = term_bus[3*TERM_W +: TERM_W];

    reg signed [PAIR_W-1:0] pair0_q;
    reg signed [PAIR_W-1:0] pair1_q;

    always @(posedge clk) begin
        pair0_q <= $signed({t0[TERM_W-1], t0}) + $signed({t1[TERM_W-1], t1});
        pair1_q <= $signed({t2[TERM_W-1], t2}) + $signed({t3[TERM_W-1], t3});
    end

    // -------------------------------------------------------------------------
    // Contrast Stage C (Cycle LOG_TR+4): final full-precision contrast score
    // -------------------------------------------------------------------------
    reg signed [CONT_W-1:0] contrast_q;

    always @(posedge clk) begin
        contrast_q <= $signed({pair0_q[PAIR_W-1], pair0_q}) +
                      $signed({pair1_q[PAIR_W-1], pair1_q});
    end

    // -------------------------------------------------------------------------
    // Stage D1 (Cycle LOG_TR+5): Peak activation tracker + quantize right-shift
    //   Strict signed '>' breaks ties toward lowest voxel ID; first valid
    //   voxel captured unconditionally so all-negative volumes track properly.
    // -------------------------------------------------------------------------
    wire cand_gt   = ($signed(contrast_q) > $signed(peak_val));
    wire take_peak = pipe_c_valid && (pipe_c_first || cand_gt);

    always @(posedge clk) begin
        if (clear_stats) begin
            peak_val   <= {CONT_W{1'b0}};
            peak_voxel <= {ADDR_W{1'b0}};
        end else if (take_peak) begin
            peak_val   <= contrast_q;
            peak_voxel <= pipe_c_id;
        end
    end

    wire c_sgn = contrast_q[CONT_W-1];
    reg  signed [CONT_W-1:0] shifted_d;
    reg  signed [CONT_W-1:0] shifted_q;

    always @(*) begin
        case (quant_shift_sel)
            3'd0:    shifted_d = contrast_q;
            3'd1:    shifted_d = $signed({{ 2{c_sgn}}, contrast_q[CONT_W-1: 2]});
            3'd2:    shifted_d = $signed({{ 4{c_sgn}}, contrast_q[CONT_W-1: 4]});
            3'd3:    shifted_d = $signed({{ 6{c_sgn}}, contrast_q[CONT_W-1: 6]});
            3'd4:    shifted_d = $signed({{ 8{c_sgn}}, contrast_q[CONT_W-1: 8]});
            3'd5:    shifted_d = $signed({{10{c_sgn}}, contrast_q[CONT_W-1:10]});
            3'd6:    shifted_d = $signed({{12{c_sgn}}, contrast_q[CONT_W-1:12]});
            default: shifted_d = $signed({{14{c_sgn}}, contrast_q[CONT_W-1:14]});
        endcase
    end

    always @(posedge clk) begin
        shifted_q <= shifted_d;
    end

    // -------------------------------------------------------------------------
    // Stage D2 (Cycle LOG_TR+6): Signed saturation to ACT_W-bit (8-bit) score
    // -------------------------------------------------------------------------
    wire pos_ovf = !shifted_q[CONT_W-1] && (|shifted_q[CONT_W-2:ACT_W-1]);
    wire neg_ovf =  shifted_q[CONT_W-1] && !(&shifted_q[CONT_W-2:ACT_W-1]);

    wire signed [ACT_W-1:0] act_max = {1'b0, {(ACT_W-1){1'b1}}};
    wire signed [ACT_W-1:0] act_min = {1'b1, {(ACT_W-1){1'b0}}};
    wire signed [ACT_W-1:0] act_sat = pos_ovf ? act_max :
                                      neg_ovf ? act_min :
                                                shifted_q[ACT_W-1:0];

    reg signed [ACT_W-1:0] act_q;

    always @(posedge clk) begin
        act_q <= act_sat;
    end

    // -------------------------------------------------------------------------
    // Stage E (Cycle LOG_TR+7): Output activation map BRAM write & active count
    //   Simple dual-port BRAM (1W1R, no reset) with registered write inputs.
    // -------------------------------------------------------------------------
    reg [ACT_W-1:0] act_mem [0:VOX_DEPTH-1];

    always @(posedge clk) begin
        if (pipe_w_valid)
            act_mem[pipe_w_id] <= act_q;
        act_rd <= act_mem[rd_addr];
    end

    wire is_active = pipe_w_valid && ($signed(act_q) >= $signed(act_thresh));

    always @(posedge clk) begin
        if (clear_stats) begin
            active_cnt <= {(ADDR_W+1){1'b0}};
            has_active <= 1'b0;
        end else if (is_active) begin
            active_cnt <= active_cnt + {{ADDR_W{1'b0}}, 1'b1};
            has_active <= 1'b1;
        end
    end
endmodule


module fmri_glm_map #(
    parameter integer N_SLICES  = 64,
    parameter integer SLICE_W   = 6,
    parameter integer N_TR      = 32,
    parameter integer LOG_TR    = 5,
    parameter integer N_REG     = 4,
    parameter integer REG_W     = 2,
    parameter integer W         = 8,
    parameter integer ACT_W     = 8,
    parameter integer VOX_DEPTH = 16384,
    parameter integer ADDR_W    = 14
) (
    input  wire                             clk,
    input  wire                             rst,

    // Shared 8-bit signed host data bus
    input  wire [W-1:0]                     data_in,

    // BOLD volume BRAM loader
    input  wire                             bold_shift_en,
    input  wire                             bold_commit,
    input  wire [SLICE_W-1:0]               wr_slice,
    input  wire [ADDR_W-1:0]                wr_addr,

    // Broadcast HRF design-matrix regressor loader
    input  wire                             reg_we,
    input  wire [REG_W-1:0]                 reg_sel,
    input  wire [LOG_TR-1:0]                reg_tr,

    // GLM contrast, quantization shift, and activation threshold loader
    input  wire                             cfg_we,
    input  wire [1:0]                       cfg_addr,

    // Volume scan control
    input  wire                             start,
    input  wire [ADDR_W:0]                  n_voxels,
    output reg                              busy,
    output reg                              done,

    // Readout (3-cycle uniform latency from rd_slice & rd_addr)
    input  wire [SLICE_W-1:0]               rd_slice,
    input  wire [ADDR_W-1:0]                rd_addr,
    output reg  signed [ACT_W-1:0]          rd_act_val,
    output reg  signed [2*W+LOG_TR+2:0]     rd_peak_val,
    output reg  [ADDR_W-1:0]                rd_peak_voxel,
    output reg  [ADDR_W:0]                  rd_active_cnt,
    output reg                              any_active
);
    localparam integer TR_BUS_W      = N_TR * W;
    localparam integer PROD_W        = 2 * W;
    localparam integer BETA_W        = PROD_W + LOG_TR;
    localparam integer TERM_W        = BETA_W + 1;
    localparam integer PAIR_W        = BETA_W + 2;
    localparam integer CONT_W        = BETA_W + 3;

    // Pipeline alignment indices from scan_addr issue:
    //   0: bold_rd | 1: mul | 2..LOG_TR+1: adder tree | LOG_TR+2: term
    //   LOG_TR+3: pair | LOG_TR+4: contrast_q (peak check)
    //   LOG_TR+5: shifted_q | LOG_TR+6: act_q (act_mem write & active_cnt)
    localparam integer PIPE_CONT_IDX = 4 + LOG_TR;
    localparam integer PIPE_WR_IDX   = 6 + LOG_TR;
    localparam integer PIPE_LEN      = 7 + LOG_TR;

    localparam integer GRP_SZ        = 8;
    localparam integer N_GRP         = (N_SLICES + GRP_SZ - 1) / GRP_SZ;

    // -------------------------------------------------------------------------
    // BOLD time-series staging shift register (TR 0 shifted first -> LSBs)
    // -------------------------------------------------------------------------
    reg [TR_BUS_W-1:0] bold_stage;
    always @(posedge clk) begin
        if (bold_shift_en)
            bold_stage <= {data_in, bold_stage[TR_BUS_W-1:W]};
    end

    // Factored write-enable decode across N_SLICES (shallow depth <= 2)
    wire [SLICE_W+6:0] wr_slice_ext = {7'b0, wr_slice};
    wire [2:0]         wr_lo        = wr_slice_ext[2:0];
    wire [3:0]         wr_hi        = wr_slice_ext[6:3];

    wire [N_GRP-1:0]    wr_grp_we;
    wire [GRP_SZ-1:0]   wr_lane_en;
    wire [N_SLICES-1:0] slice_bold_we;

    genvar g, j;
    generate
        for (g = 0; g < N_GRP; g = g + 1) begin : gen_wr_grp
            assign wr_grp_we[g] = bold_commit && !busy && (wr_hi == g[3:0]);
        end
        for (j = 0; j < GRP_SZ; j = j + 1) begin : gen_wr_lane
            assign wr_lane_en[j] = (wr_lo == j[2:0]);
        end
        for (g = 0; g < N_GRP; g = g + 1) begin : gen_wr_we_g
            for (j = 0; j < GRP_SZ; j = j + 1) begin : gen_wr_we_j
                if (g * GRP_SZ + j < N_SLICES) begin : gen_en
                    assign slice_bold_we[g * GRP_SZ + j] = wr_grp_we[g] && wr_lane_en[j];
                end
            end
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Broadcast HRF design-matrix registers (N_REG x N_TR x W signed)
    // -------------------------------------------------------------------------
    reg [N_REG*N_TR*W-1:0] hrf_vec;
    integer ri, ti;

    always @(posedge clk) begin
        if (rst) begin
            hrf_vec <= {(N_REG*N_TR*W){1'b0}};
        end else if (reg_we && !busy) begin
            for (ri = 0; ri < N_REG; ri = ri + 1) begin
                for (ti = 0; ti < N_TR; ti = ti + 1) begin
                    if ((reg_sel == ri[REG_W-1:0]) && (reg_tr == ti[LOG_TR-1:0]))
                        hrf_vec[(ri*N_TR + ti)*W +: W] <= data_in;
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // Broadcast GLM contrast weights, quantize shift, and activation threshold
    //   Default contrast: c = [+1, -1, +1, -1]
    //   Default quant_shift_sel: 3'd4 (arithmetic right shift by 8)
    //   Default act_thresh: +32 (8'h20)
    // -------------------------------------------------------------------------
    reg [N_REG*3-1:0]      contrast_cfg;
    reg [2:0]              quant_shift_sel;
    reg signed [ACT_W-1:0] act_thresh;

    always @(posedge clk) begin
        if (rst) begin
            contrast_cfg    <= {3'b101, 3'b001, 3'b101, 3'b001};
            quant_shift_sel <= 3'd4;
            act_thresh      <= 8'h20;
        end else if (cfg_we && !busy) begin
            case (cfg_addr)
                2'd0:    contrast_cfg[5:0]  <= data_in[5:0];
                2'd1:    contrast_cfg[11:6] <= data_in[5:0];
                2'd2:    quant_shift_sel    <= data_in[2:0];
                default: act_thresh         <= data_in[ACT_W-1:0];
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // Volume Scan FSM & shared pipeline control delay chain
    // -------------------------------------------------------------------------
    localparam [1:0] S_IDLE  = 2'd0;
    localparam [1:0] S_SCAN  = 2'd1;
    localparam [1:0] S_FLUSH = 2'd2;

    reg [1:0]        state;
    reg [ADDR_W-1:0] scan_addr;
    reg [ADDR_W-1:0] scan_rem;
    reg              scan_first;
    reg [4:0]        flush_cnt;
    reg              clear_stats_r;

    wire [ADDR_W:0] clamped_voxels =
        (n_voxels > VOX_DEPTH[ADDR_W:0]) ? VOX_DEPTH[ADDR_W:0] : n_voxels;
    wire [ADDR_W:0] voxels_m1 = clamped_voxels - {{ADDR_W{1'b0}}, 1'b1};
    wire            issue_valid = (state == S_SCAN);
    wire            slice_clear = rst || clear_stats_r;

    always @(posedge clk) begin
        if (rst) begin
            state         <= S_IDLE;
            scan_addr     <= {ADDR_W{1'b0}};
            scan_rem      <= {ADDR_W{1'b0}};
            scan_first    <= 1'b0;
            flush_cnt     <= 5'd0;
            clear_stats_r <= 1'b0;
            busy          <= 1'b0;
            done          <= 1'b0;
        end else begin
            clear_stats_r <= 1'b0;
            case (state)
                S_IDLE: begin
                    if (start) begin
                        done          <= 1'b0;
                        busy          <= 1'b1;
                        clear_stats_r <= 1'b1;
                        if (n_voxels == {(ADDR_W+1){1'b0}}) begin
                            state      <= S_FLUSH;
                            flush_cnt  <= 5'd4;
                            scan_first <= 1'b0;
                        end else begin
                            state      <= S_SCAN;
                            scan_addr  <= {ADDR_W{1'b0}};
                            scan_rem   <= voxels_m1[ADDR_W-1:0];
                            scan_first <= 1'b1;
                        end
                    end
                end

                S_SCAN: begin
                    scan_first <= 1'b0;
                    if (scan_rem == {ADDR_W{1'b0}}) begin
                        state     <= S_FLUSH;
                        flush_cnt <= PIPE_LEN[4:0] + 5'd3;
                    end else begin
                        scan_addr <= scan_addr + {{(ADDR_W-1){1'b0}}, 1'b1};
                        scan_rem  <= scan_rem  - {{(ADDR_W-1){1'b0}}, 1'b1};
                    end
                end

                S_FLUSH: begin
                    if (flush_cnt == 5'd0) begin
                        state <= S_IDLE;
                        busy  <= 1'b0;
                        done  <= 1'b1;
                    end else begin
                        flush_cnt <= flush_cnt - 5'd1;
                    end
                end

                default: begin
                    state <= S_IDLE;
                    busy  <= 1'b0;
                end
            endcase
        end
    end

    // Shared pipeline delay chain (flat registers -> pure FFs)
    reg [PIPE_LEN-1:0]        v_pipe;
    reg [PIPE_LEN-1:0]        first_pipe;
    reg [PIPE_LEN*ADDR_W-1:0] id_pipe;
    integer pi;

    always @(posedge clk) begin
        if (rst) begin
            v_pipe     <= {PIPE_LEN{1'b0}};
            first_pipe <= {PIPE_LEN{1'b0}};
            id_pipe    <= {(PIPE_LEN*ADDR_W){1'b0}};
        end else begin
            v_pipe[0]            <= issue_valid;
            first_pipe[0]        <= issue_valid && scan_first;
            id_pipe[0 +: ADDR_W] <= scan_addr;
            for (pi = 1; pi < PIPE_LEN; pi = pi + 1) begin
                v_pipe[pi]                   <= v_pipe[pi - 1];
                first_pipe[pi]               <= first_pipe[pi - 1];
                id_pipe[pi*ADDR_W +: ADDR_W] <= id_pipe[(pi - 1)*ADDR_W +: ADDR_W];
            end
        end
    end

    wire              pipe_c_valid = v_pipe[PIPE_CONT_IDX];
    wire              pipe_c_first = first_pipe[PIPE_CONT_IDX];
    wire [ADDR_W-1:0] pipe_c_id    = id_pipe[PIPE_CONT_IDX*ADDR_W +: ADDR_W];

    wire              pipe_w_valid = v_pipe[PIPE_WR_IDX];
    wire [ADDR_W-1:0] pipe_w_id    = id_pipe[PIPE_WR_IDX*ADDR_W +: ADDR_W];

    // -------------------------------------------------------------------------
    // N_SLICES parallel brain-slice GLM pipelines
    // -------------------------------------------------------------------------
    wire [N_SLICES*ACT_W-1:0]      slice_act_rd;
    wire [N_SLICES*CONT_W-1:0]     slice_peak_val;
    wire [N_SLICES*ADDR_W-1:0]     slice_peak_vox;
    wire [N_SLICES*(ADDR_W+1)-1:0] slice_active_cnt;
    wire [N_SLICES-1:0]            slice_has_active;

    genvar sl;
    generate
        for (sl = 0; sl < N_SLICES; sl = sl + 1) begin : gen_slice
            fmri_slice_pipe #(
                .N_TR      (N_TR),
                .LOG_TR    (LOG_TR),
                .N_REG     (N_REG),
                .W         (W),
                .ACT_W     (ACT_W),
                .VOX_DEPTH (VOX_DEPTH),
                .ADDR_W    (ADDR_W),
                .PROD_W    (PROD_W),
                .BETA_W    (BETA_W),
                .TERM_W    (TERM_W),
                .PAIR_W    (PAIR_W),
                .CONT_W    (CONT_W)
            ) u_slice (
                .clk             (clk),
                .bold_we         (slice_bold_we[sl]),
                .bold_waddr      (wr_addr),
                .bold_wdata      (bold_stage),
                .scan_raddr      (scan_addr),
                .hrf_vec         (hrf_vec),
                .contrast_cfg    (contrast_cfg),
                .quant_shift_sel (quant_shift_sel),
                .act_thresh      (act_thresh),
                .clear_stats     (slice_clear),
                .pipe_c_valid    (pipe_c_valid),
                .pipe_c_first    (pipe_c_first),
                .pipe_c_id       (pipe_c_id),
                .pipe_w_valid    (pipe_w_valid),
                .pipe_w_id       (pipe_w_id),
                .rd_addr         (rd_addr),
                .act_rd          (slice_act_rd    [sl*ACT_W      +: ACT_W     ]),
                .peak_val        (slice_peak_val  [sl*CONT_W     +: CONT_W    ]),
                .peak_voxel      (slice_peak_vox  [sl*ADDR_W     +: ADDR_W    ]),
                .active_cnt      (slice_active_cnt[sl*(ADDR_W+1) +: (ADDR_W+1)]),
                .has_active      (slice_has_active[sl])
            );
        end
    endgenerate

    // -------------------------------------------------------------------------
    // 2-stage pipelined global suprathreshold any_active OR reduction
    // -------------------------------------------------------------------------
    reg [N_GRP-1:0] grp_act_r;

    generate
        for (g = 0; g < N_GRP; g = g + 1) begin : gen_act_s1
            wire [GRP_SZ-1:0] g_act_vec;
            for (j = 0; j < GRP_SZ; j = j + 1) begin : gen_act_slot
                if (g * GRP_SZ + j < N_SLICES) begin : gen_av
                    assign g_act_vec[j] = slice_has_active[g * GRP_SZ + j];
                end else begin : gen_az
                    assign g_act_vec[j] = 1'b0;
                end
            end

            always @(posedge clk) begin
                if (rst)
                    grp_act_r[g] <= 1'b0;
                else
                    grp_act_r[g] <= |g_act_vec;
            end
        end
    endgenerate

    always @(posedge clk) begin
        if (rst)
            any_active <= 1'b0;
        else
            any_active <= |grp_act_r;
    end

    // -------------------------------------------------------------------------
    // 3-cycle uniform readout path (1-cycle act_mem BRAM read + 2-stage 8:1/16:1 mux)
    // -------------------------------------------------------------------------
    wire [SLICE_W+6:0] rd_slice_ext = {7'b0, rd_slice};
    reg  [2:0]         rd_lo_d1;
    reg  [3:0]         rd_hi_d1;
    reg  [3:0]         rd_hi_d2;

    always @(posedge clk) begin
        if (rst) begin
            rd_lo_d1 <= 3'd0;
            rd_hi_d1 <= 4'd0;
            rd_hi_d2 <= 4'd0;
        end else begin
            rd_lo_d1 <= rd_slice_ext[2:0];
            rd_hi_d1 <= rd_slice_ext[6:3];
            rd_hi_d2 <= rd_hi_d1;
        end
    end

    // Mux Stage 1 (Cycle 2): 8:1 mux per group of 8 slices, registered (depth 2)
    wire [N_GRP*ACT_W-1:0]      grp_act_rd;
    wire [N_GRP*CONT_W-1:0]     grp_peak_val;
    wire [N_GRP*ADDR_W-1:0]     grp_peak_vox;
    wire [N_GRP*(ADDR_W+1)-1:0] grp_active_cnt;

    generate
        for (g = 0; g < N_GRP; g = g + 1) begin : gen_rd_s1
            wire [GRP_SZ*ACT_W-1:0]      g_act;
            wire [GRP_SZ*CONT_W-1:0]     g_pval;
            wire [GRP_SZ*ADDR_W-1:0]     g_pvox;
            wire [GRP_SZ*(ADDR_W+1)-1:0] g_acnt;

            for (j = 0; j < GRP_SZ; j = j + 1) begin : gen_slot
                if (g * GRP_SZ + j < N_SLICES) begin : gen_v
                    assign g_act [j*ACT_W      +: ACT_W     ] =
                        slice_act_rd    [(g*GRP_SZ + j)*ACT_W      +: ACT_W     ];
                    assign g_pval[j*CONT_W     +: CONT_W    ] =
                        slice_peak_val  [(g*GRP_SZ + j)*CONT_W     +: CONT_W    ];
                    assign g_pvox[j*ADDR_W     +: ADDR_W    ] =
                        slice_peak_vox  [(g*GRP_SZ + j)*ADDR_W     +: ADDR_W    ];
                    assign g_acnt[j*(ADDR_W+1) +: (ADDR_W+1)] =
                        slice_active_cnt[(g*GRP_SZ + j)*(ADDR_W+1) +: (ADDR_W+1)];
                end else begin : gen_z
                    assign g_act [j*ACT_W      +: ACT_W     ] = {ACT_W{1'b0}};
                    assign g_pval[j*CONT_W     +: CONT_W    ] = {CONT_W{1'b0}};
                    assign g_pvox[j*ADDR_W     +: ADDR_W    ] = {ADDR_W{1'b0}};
                    assign g_acnt[j*(ADDR_W+1) +: (ADDR_W+1)] = {(ADDR_W+1){1'b0}};
                end
            end

            reg [ACT_W-1:0]  m_act;
            reg [CONT_W-1:0] m_pval;
            reg [ADDR_W-1:0] m_pvox;
            reg [ADDR_W:0]   m_acnt;

            always @(*) begin
                case (rd_lo_d1)
                    3'd0: begin
                        m_act  = g_act [0*ACT_W      +: ACT_W     ];
                        m_pval = g_pval[0*CONT_W     +: CONT_W    ];
                        m_pvox = g_pvox[0*ADDR_W     +: ADDR_W    ];
                        m_acnt = g_acnt[0*(ADDR_W+1) +: (ADDR_W+1)];
                    end
                    3'd1: begin
                        m_act  = g_act [1*ACT_W      +: ACT_W     ];
                        m_pval = g_pval[1*CONT_W     +: CONT_W    ];
                        m_pvox = g_pvox[1*ADDR_W     +: ADDR_W    ];
                        m_acnt = g_acnt[1*(ADDR_W+1) +: (ADDR_W+1)];
                    end
                    3'd2: begin
                        m_act  = g_act [2*ACT_W      +: ACT_W     ];
                        m_pval = g_pval[2*CONT_W     +: CONT_W    ];
                        m_pvox = g_pvox[2*ADDR_W     +: ADDR_W    ];
                        m_acnt = g_acnt[2*(ADDR_W+1) +: (ADDR_W+1)];
                    end
                    3'd3: begin
                        m_act  = g_act [3*ACT_W      +: ACT_W     ];
                        m_pval = g_pval[3*CONT_W     +: CONT_W    ];
                        m_pvox = g_pvox[3*ADDR_W     +: ADDR_W    ];
                        m_acnt = g_acnt[3*(ADDR_W+1) +: (ADDR_W+1)];
                    end
                    3'd4: begin
                        m_act  = g_act [4*ACT_W      +: ACT_W     ];
                        m_pval = g_pval[4*CONT_W     +: CONT_W    ];
                        m_pvox = g_pvox[4*ADDR_W     +: ADDR_W    ];
                        m_acnt = g_acnt[4*(ADDR_W+1) +: (ADDR_W+1)];
                    end
                    3'd5: begin
                        m_act  = g_act [5*ACT_W      +: ACT_W     ];
                        m_pval = g_pval[5*CONT_W     +: CONT_W    ];
                        m_pvox = g_pvox[5*ADDR_W     +: ADDR_W    ];
                        m_acnt = g_acnt[5*(ADDR_W+1) +: (ADDR_W+1)];
                    end
                    3'd6: begin
                        m_act  = g_act [6*ACT_W      +: ACT_W     ];
                        m_pval = g_pval[6*CONT_W     +: CONT_W    ];
                        m_pvox = g_pvox[6*ADDR_W     +: ADDR_W    ];
                        m_acnt = g_acnt[6*(ADDR_W+1) +: (ADDR_W+1)];
                    end
                    default: begin
                        m_act  = g_act [7*ACT_W      +: ACT_W     ];
                        m_pval = g_pval[7*CONT_W     +: CONT_W    ];
                        m_pvox = g_pvox[7*ADDR_W     +: ADDR_W    ];
                        m_acnt = g_acnt[7*(ADDR_W+1) +: (ADDR_W+1)];
                    end
                endcase
            end

            reg [ACT_W-1:0]  s1_act_r;
            reg [CONT_W-1:0] s1_pval_r;
            reg [ADDR_W-1:0] s1_pvox_r;
            reg [ADDR_W:0]   s1_acnt_r;

            always @(posedge clk) begin
                if (rst) begin
                    s1_act_r  <= {ACT_W{1'b0}};
                    s1_pval_r <= {CONT_W{1'b0}};
                    s1_pvox_r <= {ADDR_W{1'b0}};
                    s1_acnt_r <= {(ADDR_W+1){1'b0}};
                end else begin
                    s1_act_r  <= m_act;
                    s1_pval_r <= m_pval;
                    s1_pvox_r <= m_pvox;
                    s1_acnt_r <= m_acnt;
                end
            end

            assign grp_act_rd    [g*ACT_W      +: ACT_W     ] = s1_act_r;
            assign grp_peak_val  [g*CONT_W     +: CONT_W    ] = s1_pval_r;
            assign grp_peak_vox  [g*ADDR_W     +: ADDR_W    ] = s1_pvox_r;
            assign grp_active_cnt[g*(ADDR_W+1) +: (ADDR_W+1)] = s1_acnt_r;
        end
    endgenerate

    // Mux Stage 2 (Cycle 3): up to 16:1 mux across groups, registered (depth 2)
    wire [16*ACT_W-1:0]      s2_act_pad;
    wire [16*CONT_W-1:0]     s2_pval_pad;
    wire [16*ADDR_W-1:0]     s2_pvox_pad;
    wire [16*(ADDR_W+1)-1:0] s2_acnt_pad;

    generate
        for (g = 0; g < 16; g = g + 1) begin : gen_rd_s2_pad
            if (g < N_GRP) begin : gen_v
                assign s2_act_pad [g*ACT_W      +: ACT_W     ] =
                    grp_act_rd    [g*ACT_W      +: ACT_W     ];
                assign s2_pval_pad[g*CONT_W     +: CONT_W    ] =
                    grp_peak_val  [g*CONT_W     +: CONT_W    ];
                assign s2_pvox_pad[g*ADDR_W     +: ADDR_W    ] =
                    grp_peak_vox  [g*ADDR_W     +: ADDR_W    ];
                assign s2_acnt_pad[g*(ADDR_W+1) +: (ADDR_W+1)] =
                    grp_active_cnt[g*(ADDR_W+1) +: (ADDR_W+1)];
            end else begin : gen_z
                assign s2_act_pad [g*ACT_W      +: ACT_W     ] = {ACT_W{1'b0}};
                assign s2_pval_pad[g*CONT_W     +: CONT_W    ] = {CONT_W{1'b0}};
                assign s2_pvox_pad[g*ADDR_W     +: ADDR_W    ] = {ADDR_W{1'b0}};
                assign s2_acnt_pad[g*(ADDR_W+1) +: (ADDR_W+1)] = {(ADDR_W+1){1'b0}};
            end
        end
    endgenerate

    reg [ACT_W-1:0]  s2_act_mux;
    reg [CONT_W-1:0] s2_pval_mux;
    reg [ADDR_W-1:0] s2_pvox_mux;
    reg [ADDR_W:0]   s2_acnt_mux;

    always @(*) begin
        case (rd_hi_d2)
            4'd0:  begin s2_act_mux = s2_act_pad[ 0*ACT_W +: ACT_W]; s2_pval_mux = s2_pval_pad[ 0*CONT_W +: CONT_W]; s2_pvox_mux = s2_pvox_pad[ 0*ADDR_W +: ADDR_W]; s2_acnt_mux = s2_acnt_pad[ 0*(ADDR_W+1) +: (ADDR_W+1)]; end
            4'd1:  begin s2_act_mux = s2_act_pad[ 1*ACT_W +: ACT_W]; s2_pval_mux = s2_pval_pad[ 1*CONT_W +: CONT_W]; s2_pvox_mux = s2_pvox_pad[ 1*ADDR_W +: ADDR_W]; s2_acnt_mux = s2_acnt_pad[ 1*(ADDR_W+1) +: (ADDR_W+1)]; end
            4'd2:  begin s2_act_mux = s2_act_pad[ 2*ACT_W +: ACT_W]; s2_pval_mux = s2_pval_pad[ 2*CONT_W +: CONT_W]; s2_pvox_mux = s2_pvox_pad[ 2*ADDR_W +: ADDR_W]; s2_acnt_mux = s2_acnt_pad[ 2*(ADDR_W+1) +: (ADDR_W+1)]; end
            4'd3:  begin s2_act_mux = s2_act_pad[ 3*ACT_W +: ACT_W]; s2_pval_mux = s2_pval_pad[ 3*CONT_W +: CONT_W]; s2_pvox_mux = s2_pvox_pad[ 3*ADDR_W +: ADDR_W]; s2_acnt_mux = s2_acnt_pad[ 3*(ADDR_W+1) +: (ADDR_W+1)]; end
            4'd4:  begin s2_act_mux = s2_act_pad[ 4*ACT_W +: ACT_W]; s2_pval_mux = s2_pval_pad[ 4*CONT_W +: CONT_W]; s2_pvox_mux = s2_pvox_pad[ 4*ADDR_W +: ADDR_W]; s2_acnt_mux = s2_acnt_pad[ 4*(ADDR_W+1) +: (ADDR_W+1)]; end
            4'd5:  begin s2_act_mux = s2_act_pad[ 5*ACT_W +: ACT_W]; s2_pval_mux = s2_pval_pad[ 5*CONT_W +: CONT_W]; s2_pvox_mux = s2_pvox_pad[ 5*ADDR_W +: ADDR_W]; s2_acnt_mux = s2_acnt_pad[ 5*(ADDR_W+1) +: (ADDR_W+1)]; end
            4'd6:  begin s2_act_mux = s2_act_pad[ 6*ACT_W +: ACT_W]; s2_pval_mux = s2_pval_pad[ 6*CONT_W +: CONT_W]; s2_pvox_mux = s2_pvox_pad[ 6*ADDR_W +: ADDR_W]; s2_acnt_mux = s2_acnt_pad[ 6*(ADDR_W+1) +: (ADDR_W+1)]; end
            4'd7:  begin s2_act_mux = s2_act_pad[ 7*ACT_W +: ACT_W]; s2_pval_mux = s2_pval_pad[ 7*CONT_W +: CONT_W]; s2_pvox_mux = s2_pvox_pad[ 7*ADDR_W +: ADDR_W]; s2_acnt_mux = s2_acnt_pad[ 7*(ADDR_W+1) +: (ADDR_W+1)]; end
            4'd8:  begin s2_act_mux = s2_act_pad[ 8*ACT_W +: ACT_W]; s2_pval_mux = s2_pval_pad[ 8*CONT_W +: CONT_W]; s2_pvox_mux = s2_pvox_pad[ 8*ADDR_W +: ADDR_W]; s2_acnt_mux = s2_acnt_pad[ 8*(ADDR_W+1) +: (ADDR_W+1)]; end
            4'd9:  begin s2_act_mux = s2_act_pad[ 9*ACT_W +: ACT_W]; s2_pval_mux = s2_pval_pad[ 9*CONT_W +: CONT_W]; s2_pvox_mux = s2_pvox_pad[ 9*ADDR_W +: ADDR_W]; s2_acnt_mux = s2_acnt_pad[ 9*(ADDR_W+1) +: (ADDR_W+1)]; end
            4'd10: begin s2_act_mux = s2_act_pad[10*ACT_W +: ACT_W]; s2_pval_mux = s2_pval_pad[10*CONT_W +: CONT_W]; s2_pvox_mux = s2_pvox_pad[10*ADDR_W +: ADDR_W]; s2_acnt_mux = s2_acnt_pad[10*(ADDR_W+1) +: (ADDR_W+1)]; end
            4'd11: begin s2_act_mux = s2_act_pad[11*ACT_W +: ACT_W]; s2_pval_mux = s2_pval_pad[11*CONT_W +: CONT_W]; s2_pvox_mux = s2_pvox_pad[11*ADDR_W +: ADDR_W]; s2_acnt_mux = s2_acnt_pad[11*(ADDR_W+1) +: (ADDR_W+1)]; end
            4'd12: begin s2_act_mux = s2_act_pad[12*ACT_W +: ACT_W]; s2_pval_mux = s2_pval_pad[12*CONT_W +: CONT_W]; s2_pvox_mux = s2_pvox_pad[12*ADDR_W +: ADDR_W]; s2_acnt_mux = s2_acnt_pad[12*(ADDR_W+1) +: (ADDR_W+1)]; end
            4'd13: begin s2_act_mux = s2_act_pad[13*ACT_W +: ACT_W]; s2_pval_mux = s2_pval_pad[13*CONT_W +: CONT_W]; s2_pvox_mux = s2_pvox_pad[13*ADDR_W +: ADDR_W]; s2_acnt_mux = s2_acnt_pad[13*(ADDR_W+1) +: (ADDR_W+1)]; end
            4'd14: begin s2_act_mux = s2_act_pad[14*ACT_W +: ACT_W]; s2_pval_mux = s2_pval_pad[14*CONT_W +: CONT_W]; s2_pvox_mux = s2_pvox_pad[14*ADDR_W +: ADDR_W]; s2_acnt_mux = s2_acnt_pad[14*(ADDR_W+1) +: (ADDR_W+1)]; end
            default: begin s2_act_mux = s2_act_pad[15*ACT_W +: ACT_W]; s2_pval_mux = s2_pval_pad[15*CONT_W +: CONT_W]; s2_pvox_mux = s2_pvox_pad[15*ADDR_W +: ADDR_W]; s2_acnt_mux = s2_acnt_pad[15*(ADDR_W+1) +: (ADDR_W+1)]; end
        endcase
    end

    always @(posedge clk) begin
        if (rst) begin
            rd_act_val    <= {ACT_W{1'b0}};
            rd_peak_val   <= {CONT_W{1'b0}};
            rd_peak_voxel <= {ADDR_W{1'b0}};
            rd_active_cnt <= {(ADDR_W+1){1'b0}};
        end else begin
            rd_act_val    <= s2_act_mux;
            rd_peak_val   <= s2_pval_mux;
            rd_peak_voxel <= s2_pvox_mux;
            rd_active_cnt <= s2_acnt_mux;
        end
    end
endmodule
