// Multi-user OVSF / Walsh-32 CDMA 4-finger Rake receiver baseband bank.
// Pure Verilog-2005.
//
// Architecture (chip-rate serial integrate-and-dump, 100% chip-rate utilization):
//   - Top-level 16-chip complex delay line (delay_i, delay_q) broadcasts the
//     latest MAX_DELAY=16 received I/Q chips (signed 5-bit) every chip_valid.
//   - Each of N_USERS=64 parallel users has N_FINGERS=4 multipath Rake fingers,
//     each with a programmable 4-bit delay offset f_del[0..3] in [0..15] chips,
//     a 32-bit spreading code pn_code, and signed 8-bit complex MRC weights.
//   - Stage 1 (every chip_valid, chip_cnt = 0..SF-1): Each finger taps
//     delay[f_del[f]], conditionally negates by pn_code[chip_cnt], and
//     accumulates into signed 11-bit I/Q integrate-and-dump accumulators.
//     On chip_cnt == SF-1 (or sym_strobe), clamps each finger sum to signed
//     10-bit [-512, +511] into (di_r[f], dq_r[f]) and clears accumulators.
//   - Stage 2 (1 cycle after symbol dump): Complex conjugate Maximal Ratio
//     Combining (MRC) across all 4 fingers (16 signed 10x8 multipliers/user):
//       comb_i = sum_f (di[f]*wI[f] + dq[f]*wQ[f])
//       comb_q = sum_f (dq[f]*wI[f] - di[f]*wQ[f])
//     with rounding (+4) >>> 3 and saturation to signed 16-bit QPSK soft outputs.
//   - Output stage: 2-stage pipelined readout mux across all N_USERS users plus
//     all-user hard QPSK decision parity hard_bits_xor.

module cdma_user_rake #(
    parameter N_FINGERS = 4,
    parameter SF        = 32,
    parameter SF_W      = 5,
    parameter CW        = 5,
    parameter WW        = 8,
    parameter MAX_DELAY = 16,
    parameter DELAY_W   = 4
) (
    input  wire                          clk,
    input  wire                          rst,

    // cfg_kind: 0=pn_code, 1={wq1,wi1,wq0,wi0}, 2={wq3,wi3,wq2,wi2},
    //           3={d3[3:0], d2[3:0], d1[3:0], d0[3:0]} programmable finger delays
    input  wire                          cfg_en,
    input  wire [1:0]                    cfg_kind,
    input  wire [31:0]                   cfg_data,

    input  wire [MAX_DELAY*CW-1:0]       delay_i_flat,
    input  wire [MAX_DELAY*CW-1:0]       delay_q_flat,
    input  wire                          chip_valid,
    input  wire                          sym_sync,
    input  wire [SF_W-1:0]               chip_cnt,
    input  wire                          sym_dump,
    input  wire                          stage1_valid,

    output reg  signed [15:0]            sym_i_out,
    output reg  signed [15:0]            sym_q_out,
    output wire                          hard_i_out,
    output wire                          hard_q_out
);
    localparam DESP_W = CW + SF_W;    // 10-bit signed (-512..+511)
    localparam ACC_W  = DESP_W + 1;   // 11-bit signed (-512..+512 exact)
    localparam PROD_W = DESP_W + WW;  // 18-bit signed

    // Per-user spreading code, programmable finger delays, and MRC channel weights
    reg [SF-1:0]        pn_code;
    reg [DELAY_W-1:0]   f_del [0:N_FINGERS-1];
    reg signed [WW-1:0] wi_r  [0:N_FINGERS-1];
    reg signed [WW-1:0] wq_r  [0:N_FINGERS-1];

    // Current spreading chip bit for this symbol chip index
    wire pn_bit = pn_code[chip_cnt];

    // Per-finger integrate-and-dump accumulators and latched despread outputs
    wire [N_FINGERS*DESP_W-1:0] di_r_flat;
    wire [N_FINGERS*DESP_W-1:0] dq_r_flat;

    genvar f;
    generate
        for (f = 0; f < N_FINGERS; f = f + 1) begin : g_finger
            reg signed [CW-1:0] tap_i;
            reg signed [CW-1:0] tap_q;
            integer d;
            always @(*) begin
                tap_i = {CW{1'b0}};
                tap_q = {CW{1'b0}};
                for (d = 0; d < MAX_DELAY; d = d + 1) begin
                    if (f_del[f] == d[DELAY_W-1:0]) begin
                        tap_i = $signed(delay_i_flat[d*CW +: CW]);
                        tap_q = $signed(delay_q_flat[d*CW +: CW]);
                    end
                end
            end

            reg signed [ACC_W-1:0]  acc_i;
            reg signed [ACC_W-1:0]  acc_q;
            reg signed [DESP_W-1:0] di_reg;
            reg signed [DESP_W-1:0] dq_reg;

            wire signed [ACC_W-1:0] tap_i_ext = {{(ACC_W-CW){tap_i[CW-1]}}, tap_i};
            wire signed [ACC_W-1:0] tap_q_ext = {{(ACC_W-CW){tap_q[CW-1]}}, tap_q};
            wire signed [ACC_W-1:0] base_i    = sym_sync ? {ACC_W{1'b0}} : acc_i;
            wire signed [ACC_W-1:0] base_q    = sym_sync ? {ACC_W{1'b0}} : acc_q;
            wire signed [ACC_W-1:0] next_i    = pn_bit ? (base_i - tap_i_ext) : (base_i + tap_i_ext);
            wire signed [ACC_W-1:0] next_q    = pn_bit ? (base_q - tap_q_ext) : (base_q + tap_q_ext);

            // Clamp to signed 10-bit [-512, +511]
            wire signed [DESP_W-1:0] sat_di = (~next_i[ACC_W-1] & next_i[DESP_W-1]) ? {1'b0, {(DESP_W-1){1'b1}}} :
                                              ( next_i[ACC_W-1] & ~next_i[DESP_W-1]) ? {1'b1, {(DESP_W-1){1'b0}}} :
                                                                                       next_i[DESP_W-1:0];
            wire signed [DESP_W-1:0] sat_dq = (~next_q[ACC_W-1] & next_q[DESP_W-1]) ? {1'b0, {(DESP_W-1){1'b1}}} :
                                              ( next_q[ACC_W-1] & ~next_q[DESP_W-1]) ? {1'b1, {(DESP_W-1){1'b0}}} :
                                                                                       next_q[DESP_W-1:0];

            always @(posedge clk) begin
                if (rst) begin
                    acc_i  <= {ACC_W{1'b0}};
                    acc_q  <= {ACC_W{1'b0}};
                    di_reg <= {DESP_W{1'b0}};
                    dq_reg <= {DESP_W{1'b0}};
                end else if (chip_valid) begin
                    if (sym_dump) begin
                        di_reg <= sat_di;
                        dq_reg <= sat_dq;
                        acc_i  <= {ACC_W{1'b0}};
                        acc_q  <= {ACC_W{1'b0}};
                    end else begin
                        acc_i <= next_i;
                        acc_q <= next_q;
                    end
                end
            end

            assign di_r_flat[f*DESP_W +: DESP_W] = di_reg;
            assign dq_r_flat[f*DESP_W +: DESP_W] = dq_reg;
        end
    endgenerate

    // Stage 2: 4-finger complex conjugate MRC (16 signed 10x8 multipliers/user)
    wire signed [PROD_W:0] fi [0:N_FINGERS-1];
    wire signed [PROD_W:0] fq [0:N_FINGERS-1];

    generate
        for (f = 0; f < N_FINGERS; f = f + 1) begin : g_mrc
            wire signed [DESP_W-1:0] di_f = $signed(di_r_flat[f*DESP_W +: DESP_W]);
            wire signed [DESP_W-1:0] dq_f = $signed(dq_r_flat[f*DESP_W +: DESP_W]);
            wire signed [PROD_W-1:0] p_ii = di_f * wi_r[f];
            wire signed [PROD_W-1:0] p_qq = dq_f * wq_r[f];
            wire signed [PROD_W-1:0] p_qi = dq_f * wi_r[f];
            wire signed [PROD_W-1:0] p_iq = di_f * wq_r[f];

            assign fi[f] = $signed({p_ii[PROD_W-1], p_ii}) + $signed({p_qq[PROD_W-1], p_qq});
            assign fq[f] = $signed({p_qi[PROD_W-1], p_qi}) - $signed({p_iq[PROD_W-1], p_iq});
        end
    endgenerate

    wire signed [PROD_W+1:0] fi01   = $signed({fi[0][PROD_W], fi[0]}) + $signed({fi[1][PROD_W], fi[1]});
    wire signed [PROD_W+1:0] fi23   = $signed({fi[2][PROD_W], fi[2]}) + $signed({fi[3][PROD_W], fi[3]});
    wire signed [PROD_W+1:0] fq01   = $signed({fq[0][PROD_W], fq[0]}) + $signed({fq[1][PROD_W], fq[1]});
    wire signed [PROD_W+1:0] fq23   = $signed({fq[2][PROD_W], fq[2]}) + $signed({fq[3][PROD_W], fq[3]});

    wire signed [PROD_W+2:0] comb_i = $signed({fi01[PROD_W+1], fi01}) + $signed({fi23[PROD_W+1], fi23});
    wire signed [PROD_W+2:0] comb_q = $signed({fq01[PROD_W+1], fq01}) + $signed({fq23[PROD_W+1], fq23});

    // Rounded scale by 1/8: (comb + 4) >>> 3, saturate to signed 16-bit
    wire signed [PROD_W+3:0] rnd_i    = $signed({comb_i[PROD_W+2], comb_i}) + $signed({{(PROD_W+1){1'b0}}, 3'd4});
    wire signed [PROD_W+3:0] rnd_q    = $signed({comb_q[PROD_W+2], comb_q}) + $signed({{(PROD_W+1){1'b0}}, 3'd4});
    wire signed [PROD_W:0]   scaled_i = rnd_i[PROD_W+3:3];
    wire signed [PROD_W:0]   scaled_q = rnd_q[PROD_W+3:3];

    wire ovf_pos_i = (~scaled_i[PROD_W]) & (|scaled_i[PROD_W-1:15]);
    wire ovf_neg_i = ( scaled_i[PROD_W]) & (~(&scaled_i[PROD_W-1:15]));
    wire signed [15:0] sat_i = ovf_pos_i ? 16'sh7fff :
                               ovf_neg_i ? 16'sh8000 :
                               scaled_i[15:0];

    wire ovf_pos_q = (~scaled_q[PROD_W]) & (|scaled_q[PROD_W-1:15]);
    wire ovf_neg_q = ( scaled_q[PROD_W]) & (~(&scaled_q[PROD_W-1:15]));
    wire signed [15:0] sat_q = ovf_pos_q ? 16'sh7fff :
                               ovf_neg_q ? 16'sh8000 :
                               scaled_q[15:0];

    always @(posedge clk) begin
        if (rst) begin
            pn_code   <= {SF{1'b0}};
            f_del[0]  <= 4'd0; f_del[1] <= 4'd1; f_del[2] <= 4'd2; f_del[3] <= 4'd3;
            wi_r[0]   <= {WW{1'b0}}; wq_r[0] <= {WW{1'b0}};
            wi_r[1]   <= {WW{1'b0}}; wq_r[1] <= {WW{1'b0}};
            wi_r[2]   <= {WW{1'b0}}; wq_r[2] <= {WW{1'b0}};
            wi_r[3]   <= {WW{1'b0}}; wq_r[3] <= {WW{1'b0}};
            sym_i_out <= 16'sd0;
            sym_q_out <= 16'sd0;
        end else begin
            if (cfg_en) begin
                case (cfg_kind)
                    2'd0: pn_code <= cfg_data[SF-1:0];
                    2'd1: begin
                        wi_r[0] <= cfg_data[7:0];
                        wq_r[0] <= cfg_data[15:8];
                        wi_r[1] <= cfg_data[23:16];
                        wq_r[1] <= cfg_data[31:24];
                    end
                    2'd2: begin
                        wi_r[2] <= cfg_data[7:0];
                        wq_r[2] <= cfg_data[15:8];
                        wi_r[3] <= cfg_data[23:16];
                        wq_r[3] <= cfg_data[31:24];
                    end
                    2'd3: begin
                        f_del[0] <= cfg_data[3:0];
                        f_del[1] <= cfg_data[7:4];
                        f_del[2] <= cfg_data[11:8];
                        f_del[3] <= cfg_data[15:12];
                    end
                endcase
            end

            if (stage1_valid) begin
                sym_i_out <= sat_i;
                sym_q_out <= sat_q;
            end
        end
    end

    assign hard_i_out = ~sym_i_out[15];
    assign hard_q_out = ~sym_q_out[15];
endmodule


module cdma_rake_bank #(
    parameter N_USERS   = 64,
    parameter N_FINGERS = 4,
    parameter SF        = 32,
    parameter SF_W      = 5,
    parameter CW        = 5,
    parameter WW        = 8,
    parameter MAX_DELAY = 16,
    parameter DELAY_W   = 4,
    parameter USER_W    = 6
) (
    input  wire                  clk,
    input  wire                  rst,

    // Code, MRC channel weight, and programmable finger-delay configuration
    input  wire                  cfg_we,
    input  wire [USER_W-1:0]     cfg_user,
    input  wire [1:0]            cfg_kind,
    input  wire [31:0]           cfg_data,

    // Chip-rate baseband stream (chip_cnt auto-wraps every SF chips; sym_sync resets chip_cnt)
    input  wire                  chip_valid,
    input  wire signed [CW-1:0]  chip_i,
    input  wire signed [CW-1:0]  chip_q,
    input  wire                  sym_sync,

    // 2-stage pipelined symbol readout and all-user hard-decision parity
    input  wire [USER_W-1:0]     rd_user,
    output reg                   out_valid,
    output reg  signed [15:0]    sym_i_out,
    output reg  signed [15:0]    sym_q_out,
    output reg  [1:0]            hard_bits_xor
);
    // Top-level MAX_DELAY-chip delay line: tap 0 = newest chip (delay 0), tap d = delay d chips
    // On chip_valid, tap 0 sees incoming chip directly, tap d sees delay_sr[d-1].
    reg [(MAX_DELAY-1)*CW-1:0] delay_i_sr;
    reg [(MAX_DELAY-1)*CW-1:0] delay_q_sr;
    wire [MAX_DELAY*CW-1:0]    delay_i_flat = {delay_i_sr, chip_i};
    wire [MAX_DELAY*CW-1:0]    delay_q_flat = {delay_q_sr, chip_q};

    // Global chip-within-symbol counter (0..SF-1)
    reg [SF_W-1:0] chip_cnt;
    wire [SF_W-1:0] eff_chip_cnt = sym_sync ? {SF_W{1'b0}} : chip_cnt;
    wire            sym_dump     = chip_valid && (eff_chip_cnt == (SF - 1));

    reg stage1_valid;
    reg stage2_valid;
    reg stage3_valid;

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
                .SF_W(SF_W),
                .CW(CW),
                .WW(WW),
                .MAX_DELAY(MAX_DELAY),
                .DELAY_W(DELAY_W)
            ) u_rake (
                .clk(clk),
                .rst(rst),
                .cfg_en(user_cfg_en),
                .cfg_kind(cfg_kind),
                .cfg_data(cfg_data),
                .delay_i_flat(delay_i_flat),
                .delay_q_flat(delay_q_flat),
                .chip_valid(chip_valid),
                .sym_sync(sym_sync),
                .chip_cnt(eff_chip_cnt),
                .sym_dump(sym_dump),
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

    // 2-stage pipelined readout mux (Stage A: 8-user groups; Stage B: final group select)
    localparam GRP_SZ = 8;
    localparam N_GRP  = (N_USERS + GRP_SZ - 1) / GRP_SZ;

    reg [USER_W-1:0] rd_user_d1;

    wire [N_GRP*16-1:0] grp_sym_i;
    wire [N_GRP*16-1:0] grp_sym_q;
    wire [N_GRP-1:0]    grp_hi_xor;
    wire [N_GRP-1:0]    grp_hq_xor;

    genvar g;
    generate
        for (g = 0; g < N_GRP; g = g + 1) begin : g_rd_grp
            reg signed [15:0] gi_comb, gi_reg;
            reg signed [15:0] gq_comb, gq_reg;
            reg               gh_i_comb, gh_i_reg;
            reg               gh_q_comb, gh_q_reg;
            integer k;
            always @(*) begin
                gi_comb   = 16'sd0;
                gq_comb   = 16'sd0;
                gh_i_comb = 1'b0;
                gh_q_comb = 1'b0;
                for (k = 0; k < GRP_SZ; k = k + 1) begin
                    if ((g * GRP_SZ + k) < N_USERS) begin
                        if (rd_user[2:0] == k[2:0]) begin
                            gi_comb = $signed(all_sym_i[(g * GRP_SZ + k)*16 +: 16]);
                            gq_comb = $signed(all_sym_q[(g * GRP_SZ + k)*16 +: 16]);
                        end
                        gh_i_comb = gh_i_comb ^ all_hard_i[g * GRP_SZ + k];
                        gh_q_comb = gh_q_comb ^ all_hard_q[g * GRP_SZ + k];
                    end
                end
            end
            always @(posedge clk) begin
                if (rst) begin
                    gi_reg   <= 16'sd0;
                    gq_reg   <= 16'sd0;
                    gh_i_reg <= 1'b0;
                    gh_q_reg <= 1'b0;
                end else begin
                    gi_reg   <= gi_comb;
                    gq_reg   <= gq_comb;
                    gh_i_reg <= gh_i_comb;
                    gh_q_reg <= gh_q_comb;
                end
            end
            assign grp_sym_i[g*16 +: 16] = gi_reg;
            assign grp_sym_q[g*16 +: 16] = gq_reg;
            assign grp_hi_xor[g]         = gh_i_reg;
            assign grp_hq_xor[g]         = gh_q_reg;
        end
    endgenerate

    reg signed [15:0] final_sym_i;
    reg signed [15:0] final_sym_q;
    integer mg;
    always @(*) begin
        final_sym_i = 16'sd0;
        final_sym_q = 16'sd0;
        for (mg = 0; mg < N_GRP; mg = mg + 1) begin
            if (N_GRP == 1 || ({26'd0, rd_user_d1} >> 3) == mg) begin
                final_sym_i = $signed(grp_sym_i[mg*16 +: 16]);
                final_sym_q = $signed(grp_sym_q[mg*16 +: 16]);
            end
        end
    end

    always @(posedge clk) begin
        if (rst) begin
            delay_i_sr    <= {((MAX_DELAY-1)*CW){1'b0}};
            delay_q_sr    <= {((MAX_DELAY-1)*CW){1'b0}};
            chip_cnt      <= {SF_W{1'b0}};
            stage1_valid  <= 1'b0;
            stage2_valid  <= 1'b0;
            stage3_valid  <= 1'b0;
            rd_user_d1    <= {USER_W{1'b0}};
            out_valid     <= 1'b0;
            sym_i_out     <= 16'sd0;
            sym_q_out     <= 16'sd0;
            hard_bits_xor <= 2'b00;
        end else begin
            if (chip_valid) begin
                delay_i_sr <= {delay_i_sr[(MAX_DELAY-2)*CW-1:0], chip_i};
                delay_q_sr <= {delay_q_sr[(MAX_DELAY-2)*CW-1:0], chip_q};
                if (eff_chip_cnt == (SF - 1))
                    chip_cnt <= {SF_W{1'b0}};
                else
                    chip_cnt <= eff_chip_cnt + {{(SF_W-1){1'b0}}, 1'b1};
            end else if (sym_sync) begin
                chip_cnt <= {SF_W{1'b0}};
            end

            stage1_valid  <= sym_dump;
            stage2_valid  <= stage1_valid;
            stage3_valid  <= stage2_valid;
            rd_user_d1    <= rd_user;
            out_valid     <= stage3_valid;
            sym_i_out     <= final_sym_i;
            sym_q_out     <= final_sym_q;
            hard_bits_xor <= {^grp_hi_xor, ^grp_hq_xor};
        end
    end
endmodule
