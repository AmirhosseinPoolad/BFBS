// 3-way PARAFAC / CP (Canonical Polyadic) Rank-8 Blocked Tensor Reconstructor
// Application: Fluorescence excitation-emission matrix (EEM) chemometrics
// Reconstructs an NI x NJ x NK 3D tensor tile in parallel (with optional rank-block accumulation):
//   AB[i,j,r]  = round((A[i,r] * B[j,r]) / 2^(W-1))     (Stage 1: Khatri-Rao product)
//   T[i,j,k]  += sum_{r=0}^{R-1} AB[i,j,r] * C[k,r]     (Stage 2: Mode-3 contraction)
// Pure Verilog-2005; portable behavioral RTL with scalar registers inside generate loops.

module parafac_tensor #(
    parameter NI    = 4,
    parameter NJ    = 4,
    parameter NK    = 4,
    parameter R     = 8,
    parameter W     = 12,
    parameter OUT_W = 32,
    parameter IDX_W = 2,
    parameter RNK_W = 3
) (
    input  wire                   clk,
    input  wire                   rst,
    // Narrow factor loader interface
    // fac_mode: 2'd0 -> A[i,r], 2'd1 -> B[j,r], 2'd2 -> C[k,r]
    input  wire                   fac_we,
    input  wire [1:0]             fac_mode,
    input  wire [IDX_W-1:0]       fac_idx,
    input  wire [RNK_W-1:0]       fac_rank,
    input  wire [W-1:0]           fac_data,
    // Execution control: acc_mode=0 overwrites tile, acc_mode=1 accumulates rank block
    input  wire                   eval_en,
    input  wire                   acc_mode,
    output reg                    out_valid,
    // Registered voxel readout
    input  wire [IDX_W-1:0]       rd_i,
    input  wire [IDX_W-1:0]       rd_j,
    input  wire [IDX_W-1:0]       rd_k,
    output reg  [OUT_W-1:0]       rd_val
);

    localparam SHIFT  = W - 1;       // 11: Q1.11 right-shift scaling after A*B
    localparam AB_W   = W + 1;       // 13-bit signed
    localparam PROD_W = 2 * W + 1;   // 25-bit signed: 13x12 product
    localparam signed [2*W-1:0] RND_AB = (2*W > 1) ? ({{(W){1'b0}}, 1'b1, {(W-2){1'b0}}}) : 0;

    // Flattened inter-stage buses (1D packed vectors for strict Verilog-2005)
    wire [NI*R*W-1:0]          a_flat;
    wire [NJ*R*W-1:0]          b_flat;
    wire [NK*R*W-1:0]          c_flat;
    wire [NI*NJ*R*AB_W-1:0]    ab_flat;
    wire [NK*R*W-1:0]          c_d1_flat;
    wire [NI*NJ*NK*OUT_W-1:0]  t_flat;

    reg s1_valid;
    reg s1_acc;

    always @(posedge clk) begin
        if (rst) begin
            s1_valid  <= 1'b0;
            s1_acc    <= 1'b0;
            out_valid <= 1'b0;
        end else begin
            s1_valid  <= eval_en;
            if (eval_en)
                s1_acc <= acc_mode;
            out_valid <= s1_valid;
        end
    end

    genvar gi, gj, gk, gr;

    // -------------------------------------------------------------------------
    // Stage 0: Factor matrices A (NI x R), B (NJ x R), C (NK x R)
    // -------------------------------------------------------------------------
    generate
        for (gi = 0; gi < NI; gi = gi + 1) begin : gen_fac_a_i
            localparam [IDX_W-1:0] A_IDX = gi;
            for (gr = 0; gr < R; gr = gr + 1) begin : gen_fac_a_r
                localparam [RNK_W-1:0] A_RNK = gr;
                reg signed [W-1:0] a_reg;
                always @(posedge clk) begin
                    if (rst)
                        a_reg <= {W{1'b0}};
                    else if (fac_we && (fac_mode == 2'd0) &&
                             (fac_idx == A_IDX) && (fac_rank == A_RNK))
                        a_reg <= $signed(fac_data);
                end
                assign a_flat[((gi * R + gr) * W) +: W] = a_reg;
            end
        end

        for (gj = 0; gj < NJ; gj = gj + 1) begin : gen_fac_b_j
            localparam [IDX_W-1:0] B_IDX = gj;
            for (gr = 0; gr < R; gr = gr + 1) begin : gen_fac_b_r
                localparam [RNK_W-1:0] B_RNK = gr;
                reg signed [W-1:0] b_reg;
                always @(posedge clk) begin
                    if (rst)
                        b_reg <= {W{1'b0}};
                    else if (fac_we && (fac_mode == 2'd1) &&
                             (fac_idx == B_IDX) && (fac_rank == B_RNK))
                        b_reg <= $signed(fac_data);
                end
                assign b_flat[((gj * R + gr) * W) +: W] = b_reg;
            end
        end

        for (gk = 0; gk < NK; gk = gk + 1) begin : gen_fac_c_k
            localparam [IDX_W-1:0] C_IDX = gk;
            for (gr = 0; gr < R; gr = gr + 1) begin : gen_fac_c_r
                localparam [RNK_W-1:0] C_RNK = gr;
                reg signed [W-1:0] c_reg;
                always @(posedge clk) begin
                    if (rst)
                        c_reg <= {W{1'b0}};
                    else if (fac_we && (fac_mode == 2'd2) &&
                             (fac_idx == C_IDX) && (fac_rank == C_RNK))
                        c_reg <= $signed(fac_data);
                end
                assign c_flat[((gk * R + gr) * W) +: W] = c_reg;
            end
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Stage 1: Excitation-Emission Khatri-Rao Products AB[i,j,r] and C pipeline
    // -------------------------------------------------------------------------
    generate
        for (gi = 0; gi < NI; gi = gi + 1) begin : gen_s1_i
            for (gj = 0; gj < NJ; gj = gj + 1) begin : gen_s1_j
                for (gr = 0; gr < R; gr = gr + 1) begin : gen_s1_r
                    wire signed [W-1:0]   a_val   = $signed(a_flat[((gi * R + gr) * W) +: W]);
                    wire signed [W-1:0]   b_val   = $signed(b_flat[((gj * R + gr) * W) +: W]);
                    wire signed [2*W-1:0] prod_ab = a_val * b_val;
                    wire signed [2*W:0]   prod_rnd = $signed({prod_ab[2*W-1], prod_ab}) + $signed({1'b0, RND_AB});
                    reg  signed [AB_W-1:0] ab_reg;

                    always @(posedge clk) begin
                        if (rst)
                            ab_reg <= {AB_W{1'b0}};
                        else if (eval_en)
                            ab_reg <= $signed(prod_rnd[2*W-1 : SHIFT]);
                    end

                    assign ab_flat[(((gi * NJ + gj) * R + gr) * AB_W) +: AB_W] = ab_reg;
                end
            end
        end

        for (gk = 0; gk < NK; gk = gk + 1) begin : gen_c_d1_k
            for (gr = 0; gr < R; gr = gr + 1) begin : gen_c_d1_r
                wire signed [W-1:0] c_in = $signed(c_flat[((gk * R + gr) * W) +: W]);
                reg  signed [W-1:0] c_d1;

                always @(posedge clk) begin
                    if (rst)
                        c_d1 <= {W{1'b0}};
                    else if (eval_en)
                        c_d1 <= c_in;
                end

                assign c_d1_flat[((gk * R + gr) * W) +: W] = c_d1;
            end
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Stage 2: Mode-3 Tensor Contraction + Balanced Adder Tree + Optional Accumulate
    // -------------------------------------------------------------------------
    generate
        for (gi = 0; gi < NI; gi = gi + 1) begin : gen_s2_i
            for (gj = 0; gj < NJ; gj = gj + 1) begin : gen_s2_j
                for (gk = 0; gk < NK; gk = gk + 1) begin : gen_s2_k
                    wire [R*PROD_W-1:0] prod_flat;

                    for (gr = 0; gr < R; gr = gr + 1) begin : gen_s2_r
                        wire signed [AB_W-1:0]   ab_v     = $signed(ab_flat[(((gi * NJ + gj) * R + gr) * AB_W) +: AB_W]);
                        wire signed [W-1:0]      c_v      = $signed(c_d1_flat[((gk * R + gr) * W) +: W]);
                        wire signed [PROD_W-1:0] prod_abc = ab_v * c_v;
                        assign prod_flat[(gr * PROD_W) +: PROD_W] = prod_abc;
                    end

                    wire signed [OUT_W-1:0] voxel_sum;

                    if (R == 8) begin : gen_tree8
                        wire signed [PROD_W-1:0] t0 = $signed(prod_flat[0*PROD_W +: PROD_W]);
                        wire signed [PROD_W-1:0] t1 = $signed(prod_flat[1*PROD_W +: PROD_W]);
                        wire signed [PROD_W-1:0] t2 = $signed(prod_flat[2*PROD_W +: PROD_W]);
                        wire signed [PROD_W-1:0] t3 = $signed(prod_flat[3*PROD_W +: PROD_W]);
                        wire signed [PROD_W-1:0] t4 = $signed(prod_flat[4*PROD_W +: PROD_W]);
                        wire signed [PROD_W-1:0] t5 = $signed(prod_flat[5*PROD_W +: PROD_W]);
                        wire signed [PROD_W-1:0] t6 = $signed(prod_flat[6*PROD_W +: PROD_W]);
                        wire signed [PROD_W-1:0] t7 = $signed(prod_flat[7*PROD_W +: PROD_W]);

                        wire signed [PROD_W:0]   p0 = $signed({t0[PROD_W-1], t0}) + $signed({t1[PROD_W-1], t1});
                        wire signed [PROD_W:0]   p1 = $signed({t2[PROD_W-1], t2}) + $signed({t3[PROD_W-1], t3});
                        wire signed [PROD_W:0]   p2 = $signed({t4[PROD_W-1], t4}) + $signed({t5[PROD_W-1], t5});
                        wire signed [PROD_W:0]   p3 = $signed({t6[PROD_W-1], t6}) + $signed({t7[PROD_W-1], t7});

                        wire signed [PROD_W+1:0] q0 = $signed({p0[PROD_W], p0}) + $signed({p1[PROD_W], p1});
                        wire signed [PROD_W+1:0] q1 = $signed({p2[PROD_W], p2}) + $signed({p3[PROD_W], p3});

                        wire signed [PROD_W+2:0] s_all = $signed({q0[PROD_W+1], q0}) + $signed({q1[PROD_W+1], q1});

                        assign voxel_sum = $signed(s_all);
                    end else begin : gen_tree_generic
                        reg signed [OUT_W-1:0] acc;
                        integer rr;
                        reg signed [PROD_W-1:0] term_r;
                        always @(*) begin
                            acc = {OUT_W{1'b0}};
                            for (rr = 0; rr < R; rr = rr + 1) begin
                                term_r = $signed(prod_flat[(rr * PROD_W) +: PROD_W]);
                                acc = acc + term_r;
                            end
                        end
                        assign voxel_sum = acc;
                    end

                    reg signed [OUT_W-1:0] t_reg;
                    always @(posedge clk) begin
                        if (rst)
                            t_reg <= {OUT_W{1'b0}};
                        else if (s1_valid)
                            t_reg <= s1_acc ? (t_reg + voxel_sum) : voxel_sum;
                    end

                    assign t_flat[(((gi * NJ + gj) * NK + gk) * OUT_W) +: OUT_W] = t_reg;
                end
            end
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Registered Readout Multiplexer: T[rd_i, rd_j, rd_k]
    // -------------------------------------------------------------------------
    reg [OUT_W-1:0] rd_val_comb;
    integer ri, rj, rk;
    always @(*) begin
        rd_val_comb = {OUT_W{1'b0}};
        for (ri = 0; ri < NI; ri = ri + 1) begin
            for (rj = 0; rj < NJ; rj = rj + 1) begin
                for (rk = 0; rk < NK; rk = rk + 1) begin
                    if ((rd_i == ri[IDX_W-1:0]) && (rd_j == rj[IDX_W-1:0]) && (rd_k == rk[IDX_W-1:0]))
                        rd_val_comb = t_flat[(((ri * NJ + rj) * NK + rk) * OUT_W) +: OUT_W];
                end
            end
        end
    end

    always @(posedge clk) begin
        if (rst)
            rd_val <= {OUT_W{1'b0}};
        else
            rd_val <= rd_val_comb;
    end

endmodule
