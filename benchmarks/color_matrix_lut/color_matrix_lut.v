// Multi-profile 2nd-order polynomial RGB color gamut & broadcast camera color-grading engine.
//
// Architecture:
//   Stage 0: Input pixel & control registration.
//   Stage 1: Shared quadratic basis expansion (6 unsigned 8x8 multipliers -> 9-element basis
//            feat[0..8] = {r, g, b, r2, g2, b2, rg, gb, rb}), broadcast to all N_PROF*3 channels.
//   Stage 2: Parallel matrix-vector multiply (N_PROF * 3 * 9 signed 9x8 multipliers) and
//            first level of registered adder tree (9 -> 3 partial sums per channel).
//   Stage 3: Second level of adder tree (3 -> 1 + bias), arithmetic shift by Q1.6 scale (>>> 6),
//            clamping to [0, 255], and per-channel out-of-gamut clip detection.
//   Stage 4: Profile output multiplexer (selected by rd_prof) and 6-bit simultaneous gamut_clip.
//
// Host coefficient programming:
//   coef_term 0..8 : signed Q1.6 basis coefficients (64 == +1.0)
//   coef_term 9    : signed 8-bit pixel bias offset (added as bias << 6 before >>> 6)
//   coef_ch   0..2 : 0=R, 1=G, 2=B
//   coef_prof 0..5 : profile index

module color_matrix_lut #(
    parameter N_PROF = 6,
    parameter W_PIX  = 8,
    parameter W_COEF = 8
) (
    input  wire              clk,
    input  wire              rst,
    input  wire              coef_we,
    input  wire [2:0]        coef_prof,
    input  wire [1:0]        coef_ch,
    input  wire [3:0]        coef_term,
    input  wire [W_COEF-1:0] coef_data,
    input  wire              in_valid,
    input  wire [W_PIX-1:0]  r_in,
    input  wire [W_PIX-1:0]  g_in,
    input  wire [W_PIX-1:0]  b_in,
    input  wire [2:0]        rd_prof,
    output reg               out_valid,
    output reg  [W_PIX-1:0]  r_out,
    output reg  [W_PIX-1:0]  g_out,
    output reg  [W_PIX-1:0]  b_out,
    output reg  [N_PROF-1:0] gamut_clip
);

    localparam FRAC_BITS = W_COEF - 2;          // 6 fractional bits for Q1.6
    localparam W_PROD    = W_PIX + W_COEF + 1;  // 17-bit signed product (9s x 8s)
    localparam W_GRP     = W_PROD + 1;          // 18-bit signed sum of 3 products
    localparam W_ACC     = W_GRP + 2;           // 20-bit signed sum of 9 products + bias
    localparam W_SHIFTED = W_ACC - FRAC_BITS;   // 14-bit signed integer pixel before clamp

    // -------------------------------------------------------------------------
    // Stage 0: Register inputs
    // -------------------------------------------------------------------------
    reg [W_PIX-1:0] r_s0, g_s0, b_s0;
    reg             v_s0;
    reg [2:0]       prof_s0;

    always @(posedge clk) begin
        if (rst) begin
            r_s0    <= {W_PIX{1'b0}};
            g_s0    <= {W_PIX{1'b0}};
            b_s0    <= {W_PIX{1'b0}};
            v_s0    <= 1'b0;
            prof_s0 <= 3'd0;
        end else begin
            r_s0    <= r_in;
            g_s0    <= g_in;
            b_s0    <= b_in;
            v_s0    <= in_valid;
            prof_s0 <= rd_prof;
        end
    end

    // -------------------------------------------------------------------------
    // Stage 1: Shared quadratic basis expansion (6 multipliers)
    // -------------------------------------------------------------------------
    wire [2*W_PIX-1:0] sq_r  = r_s0 * r_s0;
    wire [2*W_PIX-1:0] sq_g  = g_s0 * g_s0;
    wire [2*W_PIX-1:0] sq_b  = b_s0 * b_s0;
    wire [2*W_PIX-1:0] cr_rg = r_s0 * g_s0;
    wire [2*W_PIX-1:0] cr_gb = g_s0 * b_s0;
    wire [2*W_PIX-1:0] cr_rb = r_s0 * b_s0;

    reg [W_PIX-1:0] feat_r,  feat_g,  feat_b;
    reg [W_PIX-1:0] feat_r2, feat_g2, feat_b2;
    reg [W_PIX-1:0] feat_rg, feat_gb, feat_rb;
    reg             v_s1;
    reg [2:0]       prof_s1;

    always @(posedge clk) begin
        if (rst) begin
            feat_r  <= {W_PIX{1'b0}};
            feat_g  <= {W_PIX{1'b0}};
            feat_b  <= {W_PIX{1'b0}};
            feat_r2 <= {W_PIX{1'b0}};
            feat_g2 <= {W_PIX{1'b0}};
            feat_b2 <= {W_PIX{1'b0}};
            feat_rg <= {W_PIX{1'b0}};
            feat_gb <= {W_PIX{1'b0}};
            feat_rb <= {W_PIX{1'b0}};
            v_s1    <= 1'b0;
            prof_s1 <= 3'd0;
        end else begin
            feat_r  <= r_s0;
            feat_g  <= g_s0;
            feat_b  <= b_s0;
            feat_r2 <= sq_r[2*W_PIX-1:W_PIX];
            feat_g2 <= sq_g[2*W_PIX-1:W_PIX];
            feat_b2 <= sq_b[2*W_PIX-1:W_PIX];
            feat_rg <= cr_rg[2*W_PIX-1:W_PIX];
            feat_gb <= cr_gb[2*W_PIX-1:W_PIX];
            feat_rb <= cr_rb[2*W_PIX-1:W_PIX];
            v_s1    <= v_s0;
            prof_s1 <= prof_s0;
        end
    end

    // Broadcast feature bus: feat[0..8] = {r, g, b, r2, g2, b2, rg, gb, rb}
    wire [9*W_PIX-1:0] feat_bus = {
        feat_rb, feat_gb, feat_rg,
        feat_b2, feat_g2, feat_r2,
        feat_b,  feat_g,  feat_r
    };

    // Control pipeline for Stages 2 and 3
    reg       v_s2, v_s3;
    reg [2:0] prof_s2, prof_s3;

    always @(posedge clk) begin
        if (rst) begin
            v_s2    <= 1'b0;
            prof_s2 <= 3'd0;
            v_s3    <= 1'b0;
            prof_s3 <= 3'd0;
        end else begin
            v_s2    <= v_s1;
            prof_s2 <= prof_s1;
            v_s3    <= v_s2;
            prof_s3 <= prof_s2;
        end
    end

    // -------------------------------------------------------------------------
    // Stages 2 & 3: Parallel N_PROF x 3 matrix-vector engines (162 multipliers)
    // -------------------------------------------------------------------------
    wire [N_PROF*W_PIX-1:0] r_prof_bus;
    wire [N_PROF*W_PIX-1:0] g_prof_bus;
    wire [N_PROF*W_PIX-1:0] b_prof_bus;
    wire [N_PROF-1:0]       clip_prof_bus;

    genvar p, c, k;
    generate
        for (p = 0; p < N_PROF; p = p + 1) begin : gen_prof
            localparam [2:0] P_IDX = p;

            wire [W_PIX-1:0] ch_pix_0, ch_pix_1, ch_pix_2;
            wire [3*W_PIX-1:0] ch_pix_bus;
            wire [2:0]         ch_clip_bus;

            for (c = 0; c < 3; c = c + 1) begin : gen_ch
                localparam [1:0] C_IDX = c;

                // Default broadcast bias per profile/channel
                localparam signed [W_COEF-1:0] INIT_BIAS =
                    (p == 3 && c == 0) ?  8'sd4 :
                    (p == 3 && c == 1) ?  8'sd4 :
                    (p == 3 && c == 2) ?  8'sd6 :
                    (p == 5 && c == 0) ?  8'sd2 :
                    (p == 5 && c == 2) ? -8'sd2 :
                                          8'sd0;

                reg signed [W_COEF-1:0] bias_reg;

                always @(posedge clk) begin
                    if (rst) begin
                        bias_reg <= INIT_BIAS;
                    end else if (coef_we &&
                                 (coef_prof == P_IDX) &&
                                 (coef_ch   == C_IDX) &&
                                 (coef_term == 4'd9)) begin
                        bias_reg <= $signed(coef_data);
                    end
                end

                // 9 signed-by-unsigned (9s x 8s) product terms
                wire [9*W_PROD-1:0] prod_bus;

                for (k = 0; k < 9; k = k + 1) begin : gen_term
                    localparam [3:0] K_IDX = k;

                    // Default broadcast color-grading profiles in Q1.6 (64 = +1.0):
                    //   p=0: Rec.709 Identity
                    //   p=1: Rec.709 -> Rec.2020 (BT.2087)
                    //   p=2: Rec.709 -> DCI-P3 (SMPTE RP 431-2)
                    //   p=3: Log-C / Film toe-shoulder quadratic curve
                    //   p=4: HLG OOTF quadratic gamma boost
                    //   p=5: Custom broadcast camera warm skin-tone + cross-talk look
                    localparam signed [W_COEF-1:0] INIT_COEF =
                        // Profile 0: Rec.709 Identity
                        (p == 0 && c == k) ? 8'sd64 :
                        // Profile 1: Rec.709 -> Rec.2020
                        (p == 1 && c == 0 && k == 0) ?  8'sd40 :
                        (p == 1 && c == 0 && k == 1) ?  8'sd21 :
                        (p == 1 && c == 0 && k == 2) ?  8'sd3  :
                        (p == 1 && c == 1 && k == 0) ?  8'sd4  :
                        (p == 1 && c == 1 && k == 1) ?  8'sd59 :
                        (p == 1 && c == 1 && k == 2) ?  8'sd1  :
                        (p == 1 && c == 2 && k == 0) ?  8'sd1  :
                        (p == 1 && c == 2 && k == 1) ?  8'sd6  :
                        (p == 1 && c == 2 && k == 2) ?  8'sd57 :
                        // Profile 2: Rec.709 -> DCI-P3
                        (p == 2 && c == 0 && k == 0) ?  8'sd53 :
                        (p == 2 && c == 0 && k == 1) ?  8'sd11 :
                        (p == 2 && c == 1 && k == 0) ?  8'sd2  :
                        (p == 2 && c == 1 && k == 1) ?  8'sd62 :
                        (p == 2 && c == 2 && k == 0) ?  8'sd1  :
                        (p == 2 && c == 2 && k == 1) ?  8'sd5  :
                        (p == 2 && c == 2 && k == 2) ?  8'sd58 :
                        // Profile 3: Log-C shoulder curve
                        (p == 3 && c == 0 && k == 0) ?  8'sd80 :
                        (p == 3 && c == 0 && k == 3) ? -8'sd16 :
                        (p == 3 && c == 1 && k == 1) ?  8'sd78 :
                        (p == 3 && c == 1 && k == 4) ? -8'sd14 :
                        (p == 3 && c == 2 && k == 2) ?  8'sd74 :
                        (p == 3 && c == 2 && k == 5) ? -8'sd10 :
                        // Profile 4: HLG OOTF quadratic boost
                        (p == 4 && c == 0 && k == 0) ?  8'sd44 :
                        (p == 4 && c == 0 && k == 3) ?  8'sd20 :
                        (p == 4 && c == 1 && k == 1) ?  8'sd44 :
                        (p == 4 && c == 1 && k == 4) ?  8'sd20 :
                        (p == 4 && c == 2 && k == 2) ?  8'sd44 :
                        (p == 4 && c == 2 && k == 5) ?  8'sd20 :
                        // Profile 5: Custom camera look with quadratic cross-talk
                        (p == 5 && c == 0 && k == 0) ?  8'sd68 :
                        (p == 5 && c == 0 && k == 1) ?  8'sd4  :
                        (p == 5 && c == 0 && k == 2) ? -8'sd4  :
                        (p == 5 && c == 0 && k == 3) ? -8'sd4  :
                        (p == 5 && c == 0 && k == 6) ?  8'sd2  :
                        (p == 5 && c == 1 && k == 0) ? -8'sd2  :
                        (p == 5 && c == 1 && k == 1) ?  8'sd66 :
                        (p == 5 && c == 1 && k == 2) ?  8'sd2  :
                        (p == 5 && c == 1 && k == 4) ? -8'sd2  :
                        (p == 5 && c == 2 && k == 0) ? -8'sd4  :
                        (p == 5 && c == 2 && k == 1) ?  8'sd2  :
                        (p == 5 && c == 2 && k == 2) ?  8'sd64 :
                        (p == 5 && c == 2 && k == 7) ?  8'sd2  :
                        (p == 5 && c == 2 && k == 8) ? -8'sd2  :
                        // Fallback identity for any extra profiles if N_PROF > 6
                        (p >= 6 && c == k) ? 8'sd64 : 8'sd0;

                    reg signed [W_COEF-1:0] coef_reg;

                    always @(posedge clk) begin
                        if (rst) begin
                            coef_reg <= INIT_COEF;
                        end else if (coef_we &&
                                     (coef_prof == P_IDX) &&
                                     (coef_ch   == C_IDX) &&
                                     (coef_term == K_IDX)) begin
                            coef_reg <= $signed(coef_data);
                        end
                    end

                    wire [W_PIX-1:0]        feat_k   = feat_bus[k*W_PIX +: W_PIX];
                    wire signed [W_PIX:0]   feat_k_s = {1'b0, feat_k};
                    wire signed [W_PROD-1:0] prod_k  = feat_k_s * coef_reg;

                    assign prod_bus[k*W_PROD +: W_PROD] = prod_k;
                end

                // Extract 9 signed products
                wire signed [W_PROD-1:0] p0 = prod_bus[0*W_PROD +: W_PROD];
                wire signed [W_PROD-1:0] p1 = prod_bus[1*W_PROD +: W_PROD];
                wire signed [W_PROD-1:0] p2 = prod_bus[2*W_PROD +: W_PROD];
                wire signed [W_PROD-1:0] p3 = prod_bus[3*W_PROD +: W_PROD];
                wire signed [W_PROD-1:0] p4 = prod_bus[4*W_PROD +: W_PROD];
                wire signed [W_PROD-1:0] p5 = prod_bus[5*W_PROD +: W_PROD];
                wire signed [W_PROD-1:0] p6 = prod_bus[6*W_PROD +: W_PROD];
                wire signed [W_PROD-1:0] p7 = prod_bus[7*W_PROD +: W_PROD];
                wire signed [W_PROD-1:0] p8 = prod_bus[8*W_PROD +: W_PROD];

                // Stage 2: Adder tree level 1 (9 -> 3)
                wire signed [W_GRP-1:0] grp0_comb =
                    {{(W_GRP-W_PROD){p0[W_PROD-1]}}, p0} +
                    {{(W_GRP-W_PROD){p1[W_PROD-1]}}, p1} +
                    {{(W_GRP-W_PROD){p2[W_PROD-1]}}, p2};
                wire signed [W_GRP-1:0] grp1_comb =
                    {{(W_GRP-W_PROD){p3[W_PROD-1]}}, p3} +
                    {{(W_GRP-W_PROD){p4[W_PROD-1]}}, p4} +
                    {{(W_GRP-W_PROD){p5[W_PROD-1]}}, p5};
                wire signed [W_GRP-1:0] grp2_comb =
                    {{(W_GRP-W_PROD){p6[W_PROD-1]}}, p6} +
                    {{(W_GRP-W_PROD){p7[W_PROD-1]}}, p7} +
                    {{(W_GRP-W_PROD){p8[W_PROD-1]}}, p8};

                reg signed [W_GRP-1:0] grp0_s2, grp1_s2, grp2_s2;

                always @(posedge clk) begin
                    if (rst) begin
                        grp0_s2 <= {W_GRP{1'b0}};
                        grp1_s2 <= {W_GRP{1'b0}};
                        grp2_s2 <= {W_GRP{1'b0}};
                    end else begin
                        grp0_s2 <= grp0_comb;
                        grp1_s2 <= grp1_comb;
                        grp2_s2 <= grp2_comb;
                    end
                end

                // Stage 3: Adder tree level 2 (3 -> 1 + bias) and [0, 255] clamp
                wire signed [W_ACC-1:0] bias_ext = {
                    {(W_ACC-W_COEF-FRAC_BITS){bias_reg[W_COEF-1]}},
                    bias_reg,
                    {FRAC_BITS{1'b0}}
                };
                wire signed [W_ACC-1:0] sum_01 =
                    {{(W_ACC-W_GRP){grp0_s2[W_GRP-1]}}, grp0_s2} +
                    {{(W_ACC-W_GRP){grp1_s2[W_GRP-1]}}, grp1_s2};
                wire signed [W_ACC-1:0] sum_2b =
                    {{(W_ACC-W_GRP){grp2_s2[W_GRP-1]}}, grp2_s2} + bias_ext;
                wire signed [W_ACC-1:0] sum_total = sum_01 + sum_2b;

                // Arithmetic right shift by FRAC_BITS (6)
                wire signed [W_SHIFTED-1:0] pix_signed = sum_total[W_ACC-1:FRAC_BITS];
                wire underflow = pix_signed[W_SHIFTED-1];
                wire overflow  = (~pix_signed[W_SHIFTED-1]) &
                                 (|pix_signed[W_SHIFTED-2:W_PIX]);
                wire [W_PIX-1:0] pix_clamped =
                    underflow ? {W_PIX{1'b0}} :
                    overflow  ? {W_PIX{1'b1}} :
                                pix_signed[W_PIX-1:0];
                wire clip_flag = underflow | overflow;

                reg [W_PIX-1:0] pix_s3;
                reg             clip_s3;

                always @(posedge clk) begin
                    if (rst) begin
                        pix_s3  <= {W_PIX{1'b0}};
                        clip_s3 <= 1'b0;
                    end else begin
                        pix_s3  <= pix_clamped;
                        clip_s3 <= clip_flag;
                    end
                end

                assign ch_pix_bus[c*W_PIX +: W_PIX] = pix_s3;
                assign ch_clip_bus[c]               = clip_s3;
            end

            assign ch_pix_0 = ch_pix_bus[0*W_PIX +: W_PIX];
            assign ch_pix_1 = ch_pix_bus[1*W_PIX +: W_PIX];
            assign ch_pix_2 = ch_pix_bus[2*W_PIX +: W_PIX];

            assign r_prof_bus[p*W_PIX +: W_PIX] = ch_pix_0;
            assign g_prof_bus[p*W_PIX +: W_PIX] = ch_pix_1;
            assign b_prof_bus[p*W_PIX +: W_PIX] = ch_pix_2;
            assign clip_prof_bus[p]             = |ch_clip_bus;
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Stage 4: Profile output multiplexer & gamut clip registration
    // -------------------------------------------------------------------------
    integer pi;
    reg [W_PIX-1:0] r_mux, g_mux, b_mux;

    always @(*) begin
        r_mux = {W_PIX{1'b0}};
        g_mux = {W_PIX{1'b0}};
        b_mux = {W_PIX{1'b0}};
        for (pi = 0; pi < N_PROF; pi = pi + 1) begin
            if ({29'd0, prof_s3} == pi) begin
                r_mux = r_prof_bus[pi*W_PIX +: W_PIX];
                g_mux = g_prof_bus[pi*W_PIX +: W_PIX];
                b_mux = b_prof_bus[pi*W_PIX +: W_PIX];
            end
        end
    end

    always @(posedge clk) begin
        if (rst) begin
            out_valid  <= 1'b0;
            r_out      <= {W_PIX{1'b0}};
            g_out      <= {W_PIX{1'b0}};
            b_out      <= {W_PIX{1'b0}};
            gamut_clip <= {N_PROF{1'b0}};
        end else begin
            out_valid  <= v_s3;
            r_out      <= r_mux;
            g_out      <= g_mux;
            b_out      <= b_mux;
            gamut_clip <= clip_prof_bus;
        end
    end

endmodule
