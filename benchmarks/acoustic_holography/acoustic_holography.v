// Near-field Acoustic Holography (NAH) 2D planar microphone-array wavenumber
// propagator and acoustic pressure field reconstruction engine.
//
// Each spatial reconstruction grid point (N_GRID = 384, 24x16 planar grid)
// holds a private dual-port BRAM storing precomputed complex frequency-domain
// wavenumber-propagator rows H[g, m](f) across N_MIC = 16 microphones and
// FREQ_DEPTH = 2048 frequency bins (signed W = 6-bit I/Q). On each evaluation
// cycle, all N_GRID engines read bin freq_bin in lockstep and compute the
// exact complex inner product
//
//     P[g](f) = sum_{m=0}^{N_MIC-1} H[g, m](f) * S[m](f)
//
// using 4*N_MIC parallel signed multipliers and a pipelined binary adder tree
// per grid point, followed by a 2-stage pipelined readout mux and full-grid
// XOR parity reduction.

module nah_adder_tree #(
    parameter IN_W  = 13,
    parameter N_IN  = 16,
    parameter LOG_N = 4,
    parameter OUT_W = IN_W + LOG_N
) (
    input  wire                     clk,
    input  wire                     rst,
    input  wire                     out_en,
    input  wire [N_IN*IN_W-1:0]     in_vec,
    output wire signed [OUT_W-1:0]  out_sum
);
    localparam HALF_N = N_IN / 2;
    localparam NEXT_W = IN_W + 1;

    reg [HALF_N*NEXT_W-1:0] stage_r;

    genvar i;
    generate
        if (LOG_N == 1) begin : g_base
            wire signed [IN_W-1:0]   a      = in_vec[0 +: IN_W];
            wire signed [IN_W-1:0]   b      = in_vec[IN_W +: IN_W];
            wire signed [NEXT_W-1:0] sum_ab = $signed({a[IN_W-1], a}) + $signed({b[IN_W-1], b});

            always @(posedge clk) begin
                if (rst)
                    stage_r <= {NEXT_W{1'b0}};
                else if (out_en)
                    stage_r <= sum_ab;
            end

            assign out_sum = stage_r;
        end else begin : g_rec
            for (i = 0; i < HALF_N; i = i + 1) begin : g_add
                wire signed [IN_W-1:0]   a      = in_vec[(2*i)*IN_W +: IN_W];
                wire signed [IN_W-1:0]   b      = in_vec[(2*i+1)*IN_W +: IN_W];
                wire signed [NEXT_W-1:0] sum_ab = $signed({a[IN_W-1], a}) + $signed({b[IN_W-1], b});

                always @(posedge clk) begin
                    stage_r[i*NEXT_W +: NEXT_W] <= sum_ab;
                end
            end

            nah_adder_tree #(
                .IN_W  (NEXT_W),
                .N_IN  (HALF_N),
                .LOG_N (LOG_N - 1),
                .OUT_W (OUT_W)
            ) u_next (
                .clk     (clk),
                .rst     (rst),
                .out_en  (out_en),
                .in_vec  (stage_r),
                .out_sum (out_sum)
            );
        end
    endgenerate
endmodule


module nah_grid_point #(
    parameter N_MIC      = 16,
    parameter MIC_W      = 4,
    parameter W          = 6,
    parameter FREQ_DEPTH = 2048,
    parameter FADDR_W    = 11,
    parameter OUT_W      = 2 * W + 1 + MIC_W
) (
    input  wire                        clk,
    input  wire                        rst,
    input  wire                        wr_en,
    input  wire [FADDR_W-1:0]          wr_addr,
    input  wire [N_MIC*2*W-1:0]        wr_data,
    input  wire [FADDR_W-1:0]          rd_addr,
    input  wire [N_MIC*2*W-1:0]        mic_vec,
    input  wire                        out_en,
    output wire signed [OUT_W-1:0]     p_i,
    output wire signed [OUT_W-1:0]     p_q
);
    localparam MIC_PAIR_W = 2 * W;
    localparam ROW_W      = N_MIC * MIC_PAIR_W;
    localparam PROD_W     = 2 * W;
    localparam CMUL_W     = 2 * W + 1;

    // Private simple dual-port BRAM (no reset for clean $mem_v2 inference)
    reg [ROW_W-1:0] h_mem [0:FREQ_DEPTH-1];
    reg [ROW_W-1:0] h_rd_data;

    always @(posedge clk) begin
        if (wr_en)
            h_mem[wr_addr] <= wr_data;
        h_rd_data <= h_mem[rd_addr];
    end

    // Stage 1: N_MIC parallel complex signed W x W multipliers (4*N_MIC $mul)
    reg [N_MIC*CMUL_W-1:0] re_r;
    reg [N_MIC*CMUL_W-1:0] im_r;

    genvar k;
    generate
        for (k = 0; k < N_MIC; k = k + 1) begin : g_cmul
            wire signed [W-1:0]      h_i  = h_rd_data[k*MIC_PAIR_W     +: W];
            wire signed [W-1:0]      h_q  = h_rd_data[k*MIC_PAIR_W + W +: W];
            wire signed [W-1:0]      s_i  = mic_vec[k*MIC_PAIR_W       +: W];
            wire signed [W-1:0]      s_q  = mic_vec[k*MIC_PAIR_W + W   +: W];

            wire signed [PROD_W-1:0] p_ii = h_i * s_i;
            wire signed [PROD_W-1:0] p_qq = h_q * s_q;
            wire signed [PROD_W-1:0] p_iq = h_i * s_q;
            wire signed [PROD_W-1:0] p_qi = h_q * s_i;

            wire signed [CMUL_W-1:0] re_w = $signed({p_ii[PROD_W-1], p_ii}) - $signed({p_qq[PROD_W-1], p_qq});
            wire signed [CMUL_W-1:0] im_w = $signed({p_iq[PROD_W-1], p_iq}) + $signed({p_qi[PROD_W-1], p_qi});

            always @(posedge clk) begin
                re_r[k*CMUL_W +: CMUL_W] <= re_w;
                im_r[k*CMUL_W +: CMUL_W] <= im_w;
            end
        end
    endgenerate

    // Stages 2 .. 1+MIC_W: pipelined exact-width signed binary adder trees
    nah_adder_tree #(
        .IN_W  (CMUL_W),
        .N_IN  (N_MIC),
        .LOG_N (MIC_W),
        .OUT_W (OUT_W)
    ) u_tree_i (
        .clk     (clk),
        .rst     (rst),
        .out_en  (out_en),
        .in_vec  (re_r),
        .out_sum (p_i)
    );

    nah_adder_tree #(
        .IN_W  (CMUL_W),
        .N_IN  (N_MIC),
        .LOG_N (MIC_W),
        .OUT_W (OUT_W)
    ) u_tree_q (
        .clk     (clk),
        .rst     (rst),
        .out_en  (out_en),
        .in_vec  (im_r),
        .out_sum (p_q)
    );
endmodule


module acoustic_holography #(
    parameter N_GRID     = 384,
    parameter GRID_W     = $clog2(N_GRID),
    parameter N_MIC      = 16,
    parameter MIC_W      = $clog2(N_MIC),
    parameter W          = 6,
    parameter FREQ_DEPTH = 2048,
    parameter FADDR_W    = 11
) (
    input  wire                             clk,
    input  wire                             rst,

    // Propagator matrix BRAM loader
    input  wire                             h_shift_en,
    input  wire [W-1:0]                     h_mic_i,
    input  wire [W-1:0]                     h_mic_q,
    input  wire                             h_commit,
    input  wire [GRID_W-1:0]                h_grid,
    input  wire [FADDR_W-1:0]               h_freq,

    // Microphone spectrum snapshot loader
    input  wire                             mic_we,
    input  wire [MIC_W-1:0]                 mic_idx,
    input  wire [W-1:0]                     mic_i,
    input  wire [W-1:0]                     mic_q,

    // Frequency-bin evaluation trigger
    input  wire                             eval_en,
    input  wire [FADDR_W-1:0]               freq_bin,

    // 2-stage pipelined readout and full-grid parity
    output reg                              out_valid,
    input  wire [GRID_W-1:0]                rd_grid,
    output reg  signed [2*W+MIC_W:0]        out_p_i,
    output reg  signed [2*W+MIC_W:0]        out_p_q,
    output reg  [2*W+MIC_W:0]               energy_xor
);
    localparam MIC_PAIR_W = 2 * W;
    localparam ROW_W      = N_MIC * MIC_PAIR_W;
    localparam OUT_W      = 2 * W + 1 + MIC_W;
    localparam VPIPE_W    = MIC_W + 3;

    // -------------------------------------------------------------------------
    // Shared propagator row staging shift register (shifts mic 0 .. N_MIC-1)
    // -------------------------------------------------------------------------
    reg [ROW_W-1:0] h_staging;

    always @(posedge clk) begin
        if (rst)
            h_staging <= {ROW_W{1'b0}};
        else if (h_shift_en)
            h_staging <= {{h_mic_q, h_mic_i}, h_staging[ROW_W-1:MIC_PAIR_W]};
    end

    // -------------------------------------------------------------------------
    // Broadcast microphone spectrum register + 1-cycle BRAM alignment register
    // -------------------------------------------------------------------------
    reg [ROW_W-1:0] mic_vec;
    reg [ROW_W-1:0] mic_vec_d1;

    genvar m;
    generate
        for (m = 0; m < N_MIC; m = m + 1) begin : g_mic_ld
            localparam [MIC_W-1:0] MIC_IDX = m;
            always @(posedge clk) begin
                if (rst)
                    mic_vec[m*MIC_PAIR_W +: MIC_PAIR_W] <= {MIC_PAIR_W{1'b0}};
                else if (mic_we && (mic_idx == MIC_IDX))
                    mic_vec[m*MIC_PAIR_W +: MIC_PAIR_W] <= {mic_q, mic_i};
            end
        end
    endgenerate

    always @(posedge clk) begin
        if (rst)
            mic_vec_d1 <= {ROW_W{1'b0}};
        else
            mic_vec_d1 <= mic_vec;
    end

    // -------------------------------------------------------------------------
    // Pipeline valid alignment shift register
    // Latency from eval_en to out_valid: 1 (BRAM) + 1 (cmul) + MIC_W (tree) + 2 (readout)
    // -------------------------------------------------------------------------
    reg [VPIPE_W-1:0] valid_pipe;

    always @(posedge clk) begin
        if (rst) begin
            valid_pipe <= {VPIPE_W{1'b0}};
            out_valid  <= 1'b0;
        end else begin
            valid_pipe <= {valid_pipe[VPIPE_W-2:0], eval_en};
            out_valid  <= valid_pipe[VPIPE_W-1];
        end
    end

    wire grid_out_en = valid_pipe[MIC_W];

    // -------------------------------------------------------------------------
    // Parallel planar reconstruction grid points
    // -------------------------------------------------------------------------
    wire [N_GRID*OUT_W-1:0] all_p_i;
    wire [N_GRID*OUT_W-1:0] all_p_q;

    genvar g;
    generate
        for (g = 0; g < N_GRID; g = g + 1) begin : g_grid
            localparam [GRID_W-1:0] GRID_IDX = g;
            wire gp_wr_en = h_commit && (h_grid == GRID_IDX);
            wire signed [OUT_W-1:0] gp_p_i;
            wire signed [OUT_W-1:0] gp_p_q;

            nah_grid_point #(
                .N_MIC      (N_MIC),
                .MIC_W      (MIC_W),
                .W          (W),
                .FREQ_DEPTH (FREQ_DEPTH),
                .FADDR_W    (FADDR_W),
                .OUT_W      (OUT_W)
            ) u_gp (
                .clk     (clk),
                .rst     (rst),
                .wr_en   (gp_wr_en),
                .wr_addr (h_freq),
                .wr_data (h_staging),
                .rd_addr (freq_bin),
                .mic_vec (mic_vec_d1),
                .out_en  (grid_out_en),
                .p_i     (gp_p_i),
                .p_q     (gp_p_q)
            );

            assign all_p_i[g*OUT_W +: OUT_W] = gp_p_i;
            assign all_p_q[g*OUT_W +: OUT_W] = gp_p_q;
        end
    endgenerate

    // -------------------------------------------------------------------------
    // 2-stage pipelined readout mux (24 groups of 16 -> 24:1 mux for N_GRID=384)
    // and matched 2-stage full-grid XOR parity reduction
    // -------------------------------------------------------------------------
    localparam GRP_BITS = (GRID_W > 4) ? 4 : GRID_W;
    localparam GRP_SIZE = (1 << GRP_BITS);
    localparam N_GRP    = N_GRID / GRP_SIZE;

    reg [N_GRP*OUT_W-1:0] grp_p_i_r;
    reg [N_GRP*OUT_W-1:0] grp_p_q_r;
    reg [N_GRP*OUT_W-1:0] grp_xor_r;

    wire [GRP_BITS-1:0] rd_lo = rd_grid[GRP_BITS-1:0];

    genvar grp, b, j;
    generate
        for (grp = 0; grp < N_GRP; grp = grp + 1) begin : g_rd1
            wire [GRP_SIZE*OUT_W-1:0] g_i_slice = all_p_i[(grp*GRP_SIZE)*OUT_W +: GRP_SIZE*OUT_W];
            wire [GRP_SIZE*OUT_W-1:0] g_q_slice = all_p_q[(grp*GRP_SIZE)*OUT_W +: GRP_SIZE*OUT_W];

            always @(posedge clk) begin
                if (rst) begin
                    grp_p_i_r[grp*OUT_W +: OUT_W] <= {OUT_W{1'b0}};
                    grp_p_q_r[grp*OUT_W +: OUT_W] <= {OUT_W{1'b0}};
                end else begin
                    grp_p_i_r[grp*OUT_W +: OUT_W] <= g_i_slice[rd_lo*OUT_W +: OUT_W];
                    grp_p_q_r[grp*OUT_W +: OUT_W] <= g_q_slice[rd_lo*OUT_W +: OUT_W];
                end
            end

            for (b = 0; b < OUT_W; b = b + 1) begin : g_xbit
                wire [2*GRP_SIZE-1:0] xbits;
                for (j = 0; j < GRP_SIZE; j = j + 1) begin : g_xj
                    assign xbits[2*j]     = g_i_slice[j*OUT_W + b];
                    assign xbits[2*j + 1] = g_q_slice[j*OUT_W + b];
                end
                always @(posedge clk) begin
                    if (rst)
                        grp_xor_r[grp*OUT_W + b] <= 1'b0;
                    else
                        grp_xor_r[grp*OUT_W + b] <= ^xbits;
                end
            end
        end

        if (N_GRP == 1) begin : g_rd2_single
            always @(posedge clk) begin
                if (rst) begin
                    out_p_i    <= {OUT_W{1'b0}};
                    out_p_q    <= {OUT_W{1'b0}};
                    energy_xor <= {OUT_W{1'b0}};
                end else begin
                    out_p_i    <= grp_p_i_r[0 +: OUT_W];
                    out_p_q    <= grp_p_q_r[0 +: OUT_W];
                    energy_xor <= grp_xor_r[0 +: OUT_W];
                end
            end
        end else begin : g_rd2_multi
            localparam HI_W     = GRID_W - GRP_BITS;
            localparam PAD_GRPS = (1 << HI_W);

            wire [PAD_GRPS*OUT_W-1:0] grp_p_i_pad;
            wire [PAD_GRPS*OUT_W-1:0] grp_p_q_pad;

            if (PAD_GRPS == N_GRP) begin : g_nopad
                assign grp_p_i_pad = grp_p_i_r;
                assign grp_p_q_pad = grp_p_q_r;
            end else begin : g_pad
                assign grp_p_i_pad = {{((PAD_GRPS - N_GRP)*OUT_W){1'b0}}, grp_p_i_r};
                assign grp_p_q_pad = {{((PAD_GRPS - N_GRP)*OUT_W){1'b0}}, grp_p_q_r};
            end

            reg [HI_W-1:0] rd_hi_r;

            always @(posedge clk) begin
                if (rst) begin
                    rd_hi_r <= {HI_W{1'b0}};
                    out_p_i <= {OUT_W{1'b0}};
                    out_p_q <= {OUT_W{1'b0}};
                end else begin
                    rd_hi_r <= rd_grid[GRID_W-1:GRP_BITS];
                    out_p_i <= grp_p_i_pad[rd_hi_r*OUT_W +: OUT_W];
                    out_p_q <= grp_p_q_pad[rd_hi_r*OUT_W +: OUT_W];
                end
            end

            for (b = 0; b < OUT_W; b = b + 1) begin : g_txbit
                wire [N_GRP-1:0] txbits;
                for (j = 0; j < N_GRP; j = j + 1) begin : g_txg
                    assign txbits[j] = grp_xor_r[j*OUT_W + b];
                end
                always @(posedge clk) begin
                    if (rst)
                        energy_xor[b] <= 1'b0;
                    else
                        energy_xor[b] <= ^txbits;
                end
            end
        end
    endgenerate
endmodule
