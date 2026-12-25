// Multi-user WCDMA / IS-95 Rake receiver despreader and 4-finger MRC baseband bank.
// Pure Verilog-2005.
//
// Architecture:
//   - Top-level 36-chip complex shift register (win_i, win_q) broadcasts the sliding
//     window to all N_USERS parallel cdma_user_rake instances.
//   - Stage 1 (captured on sym_strobe): Each user has N_FINGERS=4 multipath fingers
//     at chip offsets f..f+SF-1 (SF=32). Each finger despreads 32 signed 5-bit I/Q
//     chips against the user's 32-bit spreading code pn_code using exact two's
//     complement inversion (bitwise XOR + shared pn_code popcount bias) and a
//     balanced adder tree, clamping to signed 10-bit (di[f], dq[f]).
//   - Stage 2 (captured 1 cycle later): Complex Maximal Ratio Combining (MRC) across
//     all 4 fingers using signed 8-bit complex channel weights (wI[f], wQ[f]):
//       comb_i = sum_f (di[f]*wI[f] + dq[f]*wQ[f])
//       comb_q = sum_f (dq[f]*wI[f] - di[f]*wQ[f])
//     followed by arithmetic right shift by 3 and saturation to signed 16-bit soft
//     QPSK symbols (sym_i, sym_q).
//   - Output stage: Registered readout mux selected by rd_user plus all-user hard
//     QPSK decision parity hard_bits_xor = {^(sym_i >= 0), ^(sym_q >= 0)}.

module cdma_despread_ch #(
    parameter SF     = 32,
    parameter CW     = 5,
    parameter DESP_W = 10
) (
    input  wire [SF*CW-1:0]         chips_flat,
    input  wire [SF-1:0]            pn_code,
    input  wire [5:0]               pn_popcount,
    output wire signed [DESP_W-1:0] despread_out
);
    // Bitwise conditional inversion: ~x = -x - 1 fits exactly in CW-bit signed.
    wire [32*CW-1:0]     s0_flat;
    wire [16*(CW+1)-1:0] s1_flat;
    wire [8*(CW+2)-1:0]  s2_flat;
    wire [4*(CW+3)-1:0]  s3_flat;
    wire [2*(CW+4)-1:0]  s4_flat;

    genvar k;
    generate
        for (k = 0; k < 32; k = k + 1) begin : g_xor
            wire [CW-1:0] chip_k = chips_flat[k*CW +: CW];
            assign s0_flat[k*CW +: CW] = chip_k ^ {CW{pn_code[k]}};
        end

        for (k = 0; k < 16; k = k + 1) begin : g_l1
            wire [CW-1:0] a = s0_flat[(2*k)*CW +: CW];
            wire [CW-1:0] b = s0_flat[(2*k+1)*CW +: CW];
            wire signed [CW:0] sum = $signed({a[CW-1], a}) + $signed({b[CW-1], b});
            assign s1_flat[k*(CW+1) +: (CW+1)] = sum;
        end

        for (k = 0; k < 8; k = k + 1) begin : g_l2
            wire [CW:0] a = s1_flat[(2*k)*(CW+1) +: (CW+1)];
            wire [CW:0] b = s1_flat[(2*k+1)*(CW+1) +: (CW+1)];
            wire signed [CW+1:0] sum = $signed({a[CW], a}) + $signed({b[CW], b});
            assign s2_flat[k*(CW+2) +: (CW+2)] = sum;
        end

        for (k = 0; k < 4; k = k + 1) begin : g_l3
            wire [CW+1:0] a = s2_flat[(2*k)*(CW+2) +: (CW+2)];
            wire [CW+1:0] b = s2_flat[(2*k+1)*(CW+2) +: (CW+2)];
            wire signed [CW+2:0] sum = $signed({a[CW+1], a}) + $signed({b[CW+1], b});
            assign s3_flat[k*(CW+3) +: (CW+3)] = sum;
        end

        for (k = 0; k < 2; k = k + 1) begin : g_l4
            wire [CW+2:0] a = s3_flat[(2*k)*(CW+3) +: (CW+3)];
            wire [CW+2:0] b = s3_flat[(2*k+1)*(CW+3) +: (CW+3)];
            wire signed [CW+3:0] sum = $signed({a[CW+2], a}) + $signed({b[CW+2], b});
            assign s4_flat[k*(CW+4) +: (CW+4)] = sum;
        end
    endgenerate

    wire [CW+3:0] a5 = s4_flat[0 +: (CW+4)];
    wire [CW+3:0] b5 = s4_flat[(CW+4) +: (CW+4)];
    wire signed [DESP_W-1:0] s5 = $signed({a5[CW+3], a5}) + $signed({b5[CW+3], b5});

    // Add +1 per inverted chip (pn_popcount in 0..32) to complete two's complement negation.
    wire signed [DESP_W:0] s_total =
        $signed({s5[DESP_W-1], s5}) + $signed({{(DESP_W-5){1'b0}}, pn_popcount});

    // Exact range is [-512, +512]; saturate +512 to +511 for signed 10-bit output.
    wire pos_ovf = (~s_total[DESP_W]) & s_total[DESP_W-1];
    assign despread_out = pos_ovf ? {1'b0, {(DESP_W-1){1'b1}}} : s_total[DESP_W-1:0];
endmodule


module cdma_user_rake #(
    parameter N_FINGERS = 4,
    parameter SF        = 32,
    parameter CW        = 5,
    parameter WW        = 8
) (
    input  wire                                clk,
    input  wire                                rst,

    input  wire                                cfg_en,
    input  wire [1:0]                          cfg_kind,
    input  wire [31:0]                         cfg_data,
    input  wire [5:0]                          cfg_popcount,

    input  wire [(SF+N_FINGERS)*CW-1:0]        win_i_flat,
    input  wire [(SF+N_FINGERS)*CW-1:0]        win_q_flat,
    input  wire                                sym_strobe,
    input  wire                                stage1_valid,

    output reg  signed [15:0]                  sym_i_out,
    output reg  signed [15:0]                  sym_q_out,
    output wire                                hard_i_out,
    output wire                                hard_q_out
);
    localparam DESP_W = CW + 5;       // 10-bit signed (-512..+511)
    localparam PROD_W = DESP_W + WW;  // 18-bit signed

    // Per-user spreading code and 4-finger complex MRC channel weights
    reg [SF-1:0]         pn_code;
    reg [5:0]            pn_popcount;
    reg signed [WW-1:0]  wi_0, wq_0, wi_1, wq_1, wi_2, wq_2, wi_3, wq_3;

    // Stage 1: Combinational despreading across 4 multipath fingers
    wire signed [DESP_W-1:0] di_c0, dq_c0;
    wire signed [DESP_W-1:0] di_c1, dq_c1;
    wire signed [DESP_W-1:0] di_c2, dq_c2;
    wire signed [DESP_W-1:0] di_c3, dq_c3;

    cdma_despread_ch #(.SF(SF), .CW(CW), .DESP_W(DESP_W)) u_di0 (
        .chips_flat(win_i_flat[0*CW +: SF*CW]),
        .pn_code(pn_code), .pn_popcount(pn_popcount), .despread_out(di_c0)
    );
    cdma_despread_ch #(.SF(SF), .CW(CW), .DESP_W(DESP_W)) u_dq0 (
        .chips_flat(win_q_flat[0*CW +: SF*CW]),
        .pn_code(pn_code), .pn_popcount(pn_popcount), .despread_out(dq_c0)
    );

    cdma_despread_ch #(.SF(SF), .CW(CW), .DESP_W(DESP_W)) u_di1 (
        .chips_flat(win_i_flat[1*CW +: SF*CW]),
        .pn_code(pn_code), .pn_popcount(pn_popcount), .despread_out(di_c1)
    );
    cdma_despread_ch #(.SF(SF), .CW(CW), .DESP_W(DESP_W)) u_dq1 (
        .chips_flat(win_q_flat[1*CW +: SF*CW]),
        .pn_code(pn_code), .pn_popcount(pn_popcount), .despread_out(dq_c1)
    );

    cdma_despread_ch #(.SF(SF), .CW(CW), .DESP_W(DESP_W)) u_di2 (
        .chips_flat(win_i_flat[2*CW +: SF*CW]),
        .pn_code(pn_code), .pn_popcount(pn_popcount), .despread_out(di_c2)
    );
    cdma_despread_ch #(.SF(SF), .CW(CW), .DESP_W(DESP_W)) u_dq2 (
        .chips_flat(win_q_flat[2*CW +: SF*CW]),
        .pn_code(pn_code), .pn_popcount(pn_popcount), .despread_out(dq_c2)
    );

    cdma_despread_ch #(.SF(SF), .CW(CW), .DESP_W(DESP_W)) u_di3 (
        .chips_flat(win_i_flat[3*CW +: SF*CW]),
        .pn_code(pn_code), .pn_popcount(pn_popcount), .despread_out(di_c3)
    );
    cdma_despread_ch #(.SF(SF), .CW(CW), .DESP_W(DESP_W)) u_dq3 (
        .chips_flat(win_q_flat[3*CW +: SF*CW]),
        .pn_code(pn_code), .pn_popcount(pn_popcount), .despread_out(dq_c3)
    );

    // Stage 1 pipeline registers
    reg signed [DESP_W-1:0] di_r0, dq_r0;
    reg signed [DESP_W-1:0] di_r1, dq_r1;
    reg signed [DESP_W-1:0] di_r2, dq_r2;
    reg signed [DESP_W-1:0] di_r3, dq_r3;

    // Stage 2: 4-finger complex conjugate MRC (16 signed 10x8 multipliers per user)
    wire signed [PROD_W-1:0] p_ii0 = di_r0 * wi_0;
    wire signed [PROD_W-1:0] p_qq0 = dq_r0 * wq_0;
    wire signed [PROD_W-1:0] p_qi0 = dq_r0 * wi_0;
    wire signed [PROD_W-1:0] p_iq0 = di_r0 * wq_0;

    wire signed [PROD_W-1:0] p_ii1 = di_r1 * wi_1;
    wire signed [PROD_W-1:0] p_qq1 = dq_r1 * wq_1;
    wire signed [PROD_W-1:0] p_qi1 = dq_r1 * wi_1;
    wire signed [PROD_W-1:0] p_iq1 = di_r1 * wq_1;

    wire signed [PROD_W-1:0] p_ii2 = di_r2 * wi_2;
    wire signed [PROD_W-1:0] p_qq2 = dq_r2 * wq_2;
    wire signed [PROD_W-1:0] p_qi2 = dq_r2 * wi_2;
    wire signed [PROD_W-1:0] p_iq2 = di_r2 * wq_2;

    wire signed [PROD_W-1:0] p_ii3 = di_r3 * wi_3;
    wire signed [PROD_W-1:0] p_qq3 = dq_r3 * wq_3;
    wire signed [PROD_W-1:0] p_qi3 = dq_r3 * wi_3;
    wire signed [PROD_W-1:0] p_iq3 = di_r3 * wq_3;

    // Per-finger complex products: d[f] * conj(w[f])
    wire signed [PROD_W:0] fi0 = $signed({p_ii0[PROD_W-1], p_ii0}) + $signed({p_qq0[PROD_W-1], p_qq0});
    wire signed [PROD_W:0] fq0 = $signed({p_qi0[PROD_W-1], p_qi0}) - $signed({p_iq0[PROD_W-1], p_iq0});
    wire signed [PROD_W:0] fi1 = $signed({p_ii1[PROD_W-1], p_ii1}) + $signed({p_qq1[PROD_W-1], p_qq1});
    wire signed [PROD_W:0] fq1 = $signed({p_qi1[PROD_W-1], p_qi1}) - $signed({p_iq1[PROD_W-1], p_iq1});
    wire signed [PROD_W:0] fi2 = $signed({p_ii2[PROD_W-1], p_ii2}) + $signed({p_qq2[PROD_W-1], p_qq2});
    wire signed [PROD_W:0] fq2 = $signed({p_qi2[PROD_W-1], p_qi2}) - $signed({p_iq2[PROD_W-1], p_iq2});
    wire signed [PROD_W:0] fi3 = $signed({p_ii3[PROD_W-1], p_ii3}) + $signed({p_qq3[PROD_W-1], p_qq3});
    wire signed [PROD_W:0] fq3 = $signed({p_qi3[PROD_W-1], p_qi3}) - $signed({p_iq3[PROD_W-1], p_iq3});

    // Combine across all 4 fingers
    wire signed [PROD_W+1:0] fi01 = $signed({fi0[PROD_W], fi0}) + $signed({fi1[PROD_W], fi1});
    wire signed [PROD_W+1:0] fi23 = $signed({fi2[PROD_W], fi2}) + $signed({fi3[PROD_W], fi3});
    wire signed [PROD_W+1:0] fq01 = $signed({fq0[PROD_W], fq0}) + $signed({fq1[PROD_W], fq1});
    wire signed [PROD_W+1:0] fq23 = $signed({fq2[PROD_W], fq2}) + $signed({fq3[PROD_W], fq3});

    wire signed [PROD_W+2:0] comb_i = $signed({fi01[PROD_W+1], fi01}) + $signed({fi23[PROD_W+1], fi23});
    wire signed [PROD_W+2:0] comb_q = $signed({fq01[PROD_W+1], fq01}) + $signed({fq23[PROD_W+1], fq23});

    // Scale by 1/8 (arithmetic shift right by 3) and saturate to signed 16-bit
    wire signed [PROD_W-1:0] scaled_i = comb_i[PROD_W+2:3];
    wire signed [PROD_W-1:0] scaled_q = comb_q[PROD_W+2:3];

    wire ovf_pos_i = (~scaled_i[PROD_W-1]) & (|scaled_i[PROD_W-2:15]);
    wire ovf_neg_i = ( scaled_i[PROD_W-1]) & (~(&scaled_i[PROD_W-2:15]));
    wire signed [15:0] sat_i = ovf_pos_i ? 16'sh7fff :
                               ovf_neg_i ? 16'sh8000 :
                               scaled_i[15:0];

    wire ovf_pos_q = (~scaled_q[PROD_W-1]) & (|scaled_q[PROD_W-2:15]);
    wire ovf_neg_q = ( scaled_q[PROD_W-1]) & (~(&scaled_q[PROD_W-2:15]));
    wire signed [15:0] sat_q = ovf_pos_q ? 16'sh7fff :
                               ovf_neg_q ? 16'sh8000 :
                               scaled_q[15:0];

    always @(posedge clk) begin
        if (rst) begin
            pn_code     <= {SF{1'b0}};
            pn_popcount <= 6'd0;
            wi_0        <= {WW{1'b0}};
            wq_0        <= {WW{1'b0}};
            wi_1        <= {WW{1'b0}};
            wq_1        <= {WW{1'b0}};
            wi_2        <= {WW{1'b0}};
            wq_2        <= {WW{1'b0}};
            wi_3        <= {WW{1'b0}};
            wq_3        <= {WW{1'b0}};
            di_r0       <= {DESP_W{1'b0}};
            dq_r0       <= {DESP_W{1'b0}};
            di_r1       <= {DESP_W{1'b0}};
            dq_r1       <= {DESP_W{1'b0}};
            di_r2       <= {DESP_W{1'b0}};
            dq_r2       <= {DESP_W{1'b0}};
            di_r3       <= {DESP_W{1'b0}};
            dq_r3       <= {DESP_W{1'b0}};
            sym_i_out   <= 16'sd0;
            sym_q_out   <= 16'sd0;
        end else begin
            if (cfg_en) begin
                if (cfg_kind == 2'd0) begin
                    pn_code     <= cfg_data[SF-1:0];
                    pn_popcount <= cfg_popcount;
                end else if (cfg_kind == 2'd1) begin
                    wi_0 <= cfg_data[7:0];
                    wq_0 <= cfg_data[15:8];
                    wi_1 <= cfg_data[23:16];
                    wq_1 <= cfg_data[31:24];
                end else if (cfg_kind == 2'd2) begin
                    wi_2 <= cfg_data[7:0];
                    wq_2 <= cfg_data[15:8];
                    wi_3 <= cfg_data[23:16];
                    wq_3 <= cfg_data[31:24];
                end
            end

            if (sym_strobe) begin
                di_r0 <= di_c0;
                dq_r0 <= dq_c0;
                di_r1 <= di_c1;
                dq_r1 <= dq_c1;
                di_r2 <= di_c2;
                dq_r2 <= dq_c2;
                di_r3 <= di_c3;
                dq_r3 <= dq_c3;
            end

            if (stage1_valid) begin
                sym_i_out <= sat_i;
                sym_q_out <= sat_q;
            end
        end
    end

    // Hard QPSK decisions: 1 when >= 0 (sign bit == 0), 0 when < 0
    assign hard_i_out = ~sym_i_out[15];
    assign hard_q_out = ~sym_q_out[15];
endmodule


module cdma_rake_bank #(
    parameter N_USERS   = 64,
    parameter N_FINGERS = 4,
    parameter SF        = 32,
    parameter CW        = 5,
    parameter WW        = 8,
    parameter USER_W    = 6
) (
    input  wire                  clk,
    input  wire                  rst,

    // Code and MRC channel-estimate weight configuration
    input  wire                  cfg_we,
    input  wire [USER_W-1:0]     cfg_user,
    input  wire [1:0]            cfg_kind,
    input  wire [31:0]           cfg_data,

    // Baseband chip stream
    input  wire                  chip_valid,
    input  wire signed [CW-1:0]  chip_i,
    input  wire signed [CW-1:0]  chip_q,
    input  wire                  sym_strobe,

    // Symbol readout and all-user hard-decision parity
    input  wire [USER_W-1:0]     rd_user,
    output reg                   out_valid,
    output reg  signed [15:0]    sym_i_out,
    output reg  signed [15:0]    sym_q_out,
    output reg  [1:0]            hard_bits_xor
);
    localparam WIN_LEN = SF + N_FINGERS; // 36-chip sliding window

    // Top-level 36-chip complex shift register broadcast to all N_USERS
    // Index 0 = oldest chip, index WIN_LEN-1 = newest chip
    reg [WIN_LEN*CW-1:0] win_i_flat;
    reg [WIN_LEN*CW-1:0] win_q_flat;

    // Pipeline control
    reg stage1_valid;
    reg stage2_valid;

    // Shared popcount of cfg_data[31:0] for two's complement despreading bias
    reg [5:0] cfg_popcount;
    integer bi;
    always @(*) begin
        cfg_popcount = 6'd0;
        for (bi = 0; bi < SF; bi = bi + 1) begin
            cfg_popcount = cfg_popcount + {5'd0, cfg_data[bi]};
        end
    end

    // Parallel bank of N_USERS Rake receivers
    wire [N_USERS*16-1:0] all_sym_i;
    wire [N_USERS*16-1:0] all_sym_q;
    wire [N_USERS-1:0]    all_hard_i;
    wire [N_USERS-1:0]    all_hard_q;

    genvar u;
    generate
        for (u = 0; u < N_USERS; u = u + 1) begin : g_user
            wire user_cfg_en = cfg_we && (cfg_user == u[USER_W-1:0]);
            wire signed [15:0] u_sym_i;
            wire signed [15:0] u_sym_q;

            cdma_user_rake #(
                .N_FINGERS(N_FINGERS),
                .SF(SF),
                .CW(CW),
                .WW(WW)
            ) u_rake (
                .clk(clk),
                .rst(rst),
                .cfg_en(user_cfg_en),
                .cfg_kind(cfg_kind),
                .cfg_data(cfg_data),
                .cfg_popcount(cfg_popcount),
                .win_i_flat(win_i_flat),
                .win_q_flat(win_q_flat),
                .sym_strobe(sym_strobe),
                .stage1_valid(stage1_valid),
                .sym_i_out(u_sym_i),
                .sym_q_out(u_sym_q),
                .hard_i_out(all_hard_i[u]),
                .hard_q_out(all_hard_q[u])
            );

            assign all_sym_i[u*16 +: 16] = u_sym_i;
            assign all_sym_q[u*16 +: 16] = u_sym_q;
        end
    endgenerate

    // Readout multiplexer across all users
    reg signed [15:0] mux_sym_i;
    reg signed [15:0] mux_sym_q;
    integer ui;
    always @(*) begin
        mux_sym_i = 16'sd0;
        mux_sym_q = 16'sd0;
        for (ui = 0; ui < N_USERS; ui = ui + 1) begin
            if (rd_user == ui[USER_W-1:0]) begin
                mux_sym_i = all_sym_i[ui*16 +: 16];
                mux_sym_q = all_sym_q[ui*16 +: 16];
            end
        end
    end

    wire [1:0] next_hard_xor = {^all_hard_i, ^all_hard_q};

    always @(posedge clk) begin
        if (rst) begin
            win_i_flat    <= {(WIN_LEN*CW){1'b0}};
            win_q_flat    <= {(WIN_LEN*CW){1'b0}};
            stage1_valid  <= 1'b0;
            stage2_valid  <= 1'b0;
            out_valid     <= 1'b0;
            sym_i_out     <= 16'sd0;
            sym_q_out     <= 16'sd0;
            hard_bits_xor <= 2'b00;
        end else begin
            if (chip_valid) begin
                win_i_flat <= {chip_i, win_i_flat[WIN_LEN*CW-1:CW]};
                win_q_flat <= {chip_q, win_q_flat[WIN_LEN*CW-1:CW]};
            end

            stage1_valid  <= sym_strobe;
            stage2_valid  <= stage1_valid;
            out_valid     <= stage2_valid;
            sym_i_out     <= mux_sym_i;
            sym_q_out     <= mux_sym_q;
            hard_bits_xor <= next_hard_xor;
        end
    end
endmodule
