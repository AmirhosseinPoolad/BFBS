// Vector Network Analyzer (VNA) Complex S-Parameter and Smith-Chart Converter
// Converts incident (a = a_i + j*a_q) and reflected (b = b_i + j*b_q) RF phasors
// in a 3-stage pipelined datapath (1 sample/cycle throughput, 4-cycle latency):
//   Stage 1: Complex reflection coefficient Gamma = b / a                 (Q1.8)
//   Stage 2: Normalized Smith-chart impedance Z = (1 + Gamma)/(1 - Gamma) (Q5.6)
//            and reflection magnitude |Gamma| = sqrt(Gr^2 + Gi^2)         (Q2.8)
//   Stage 3: Voltage Standing Wave Ratio VSWR = (1 + |Gamma|)/(1 - |Gamma|) (Q6.6)

module norm_recip_20 (
    input  wire [19:0] din,
    output wire [15:0] recip,
    output wire [4:0]  msb_pos
);
    reg [4:0] pos;
    always @(*) begin
        if      (din[19]) pos = 5'd19;
        else if (din[18]) pos = 5'd18;
        else if (din[17]) pos = 5'd17;
        else if (din[16]) pos = 5'd16;
        else if (din[15]) pos = 5'd15;
        else if (din[14]) pos = 5'd14;
        else if (din[13]) pos = 5'd13;
        else if (din[12]) pos = 5'd12;
        else if (din[11]) pos = 5'd11;
        else if (din[10]) pos = 5'd10;
        else if (din[9])  pos = 5'd9;
        else if (din[8])  pos = 5'd8;
        else if (din[7])  pos = 5'd7;
        else if (din[6])  pos = 5'd6;
        else if (din[5])  pos = 5'd5;
        else if (din[4])  pos = 5'd4;
        else if (din[3])  pos = 5'd3;
        else if (din[2])  pos = 5'd2;
        else if (din[1])  pos = 5'd1;
        else              pos = 5'd0;
    end

    assign msb_pos = pos;

    wire [4:0]  lshift = 5'd19 - pos;
    wire [19:0] norm_d = din << lshift;

    // 16-step unrolled restoring divider: recip = floor(2^34 / norm_d)
    wire [20:0] rem [0:16];
    assign rem[0] = 21'h040000;

    genvar s;
    generate
        for (s = 0; s < 16; s = s + 1) begin : g_div
            wire [20:0] rem_s = {rem[s][19:0], 1'b0};
            wire [21:0] diff  = {1'b0, rem_s} - {2'b00, norm_d};
            wire        ge    = ~diff[21];
            assign recip[15 - s] = ge;
            assign rem[s + 1]    = ge ? diff[20:0] : rem_s;
        end
    endgenerate
endmodule


module isqrt_20 (
    input  wire [19:0] din,
    output wire [9:0]  root
);
    wire [11:0] rem [0:10];
    wire [9:0]  q   [0:10];

    assign rem[0] = 12'd0;
    assign q[0]   = 10'd0;

    genvar s;
    generate
        for (s = 0; s < 10; s = s + 1) begin : g_sqrt
            wire [11:0] rem_cand = {rem[s][9:0], din[19 - 2*s], din[18 - 2*s]};
            wire [11:0] trial    = {1'b0, q[s][8:0], 2'b01};
            wire [12:0] diff     = {1'b0, rem_cand} - {1'b0, trial};
            wire        ge       = ~diff[12];
            assign q[s + 1]   = {q[s][8:0], ge};
            assign rem[s + 1] = ge ? diff[11:0] : rem_cand;
        end
    endgenerate

    assign root = q[10];
endmodule


module div_15_9 (
    input  wire [14:0] num,
    input  wire [8:0]  den,
    output wire [14:0] quot
);
    wire [9:0] rem [0:15];
    assign rem[0] = 10'd0;

    genvar s;
    generate
        for (s = 0; s < 15; s = s + 1) begin : g_vdiv
            wire [9:0]  rem_s = {rem[s][8:0], num[14 - s]};
            wire [10:0] diff  = {1'b0, rem_s} - {2'b00, den};
            wire        ge    = ~diff[10];
            assign quot[14 - s] = ge;
            assign rem[s + 1]   = ge ? diff[9:0] : rem_s;
        end
    endgenerate
endmodule


module smith_chart_vna (
    input  wire               clk,
    input  wire               rst,
    input  wire               in_valid,
    input  wire signed [9:0]  a_i,
    input  wire signed [9:0]  a_q,
    input  wire signed [9:0]  b_i,
    input  wire signed [9:0]  b_q,
    output reg                out_valid,
    output reg  signed [9:0]  gamma_r,
    output reg  signed [9:0]  gamma_i,
    output reg  signed [11:0] z_r,
    output reg  signed [11:0] z_x,
    output reg         [11:0] vswr,
    output reg                open_circuit_flag,
    output reg                zero_inc_flag
);
    // =========================================================================
    // Input registers (Stage 0)
    // =========================================================================
    reg               valid_s0;
    reg signed [9:0]  a_i_s0, a_q_s0, b_i_s0, b_q_s0;

    // =========================================================================
    // Stage 1: Complex reflection coefficient Gamma = b / a (signed Q1.8)
    // =========================================================================
    wire signed [19:0] a_i_sq = a_i_s0 * a_i_s0;
    wire signed [19:0] a_q_sq = a_q_s0 * a_q_s0;
    wire        [19:0] den_a  = {1'b0, a_i_sq[18:0]} + {1'b0, a_q_sq[18:0]};
    wire               zero_inc_c = (den_a == 20'd0);

    wire signed [19:0] bi_ai  = b_i_s0 * a_i_s0;
    wire signed [19:0] bq_aq  = b_q_s0 * a_q_s0;
    wire signed [19:0] bq_ai  = b_q_s0 * a_i_s0;
    wire signed [19:0] bi_aq  = b_i_s0 * a_q_s0;

    wire signed [20:0] num_gr = $signed({bi_ai[19], bi_ai}) + $signed({bq_aq[19], bq_aq});
    wire signed [20:0] num_gi = $signed({bq_ai[19], bq_ai}) - $signed({bi_aq[19], bi_aq});

    wire [15:0] inv_den_a;
    wire [4:0]  sh_a;
    norm_recip_20 u_recip_a (
        .din     (den_a),
        .recip   (inv_den_a),
        .msb_pos (sh_a)
    );

    wire signed [16:0] inv_den_a_s = $signed({1'b0, inv_den_a});
    wire signed [37:0] gr_prod     = num_gr * inv_den_a_s;
    wire signed [37:0] gi_prod     = num_gi * inv_den_a_s;

    wire [4:0]         sh_g        = 5'd6 + sh_a;
    wire signed [37:0] gr_pre      = gr_prod >>> sh_g;
    wire signed [37:0] gi_pre      = gi_prod >>> sh_g;
    wire signed [37:0] gr_round    = (gr_pre + 38'sd1) >>> 1;
    wire signed [37:0] gi_round    = (gi_pre + 38'sd1) >>> 1;

    wire signed [9:0] gr_sat = (gr_round > 38'sd511)  ? 10'sd511 :
                               (gr_round < -38'sd512) ? 10'sh200 :
                                                        $signed(gr_round[9:0]);
    wire signed [9:0] gi_sat = (gi_round > 38'sd511)  ? 10'sd511 :
                               (gi_round < -38'sd512) ? 10'sh200 :
                                                        $signed(gi_round[9:0]);

    wire signed [9:0] gamma_r_c = zero_inc_c ? 10'sd0 : gr_sat;
    wire signed [9:0] gamma_i_c = zero_inc_c ? 10'sd0 : gi_sat;

    // Stage 1 -> Stage 2 pipeline registers
    reg               valid_s1;
    reg               zero_inc_s1;
    reg signed [9:0]  gamma_r_s1;
    reg signed [9:0]  gamma_i_s1;

    // =========================================================================
    // Stage 2: Normalized Smith-chart impedance Z = (1 + Gamma) / (1 - Gamma)
    //          and |Gamma| = floor(sqrt(Gr^2 + Gi^2)) in parallel
    //   Note: num_zx = (p_r + m_r) * Gi = 512 * Gi (exact left-shift, 0 mults)
    // =========================================================================
    wire signed [10:0] p_r     = 11'sd256 + $signed({gamma_r_s1[9], gamma_r_s1});
    wire signed [10:0] m_r     = 11'sd256 - $signed({gamma_r_s1[9], gamma_r_s1});

    wire signed [21:0] m_r_sq  = m_r * m_r;
    wire signed [19:0] gi_sq   = gamma_i_s1 * gamma_i_s1;
    wire        [19:0] den_z   = m_r_sq[19:0] + {1'b0, gi_sq[18:0]};

    wire               open_circuit_c = (~zero_inc_s1) && (den_z < 20'd4);

    wire signed [21:0] pm_prod  = p_r * m_r;
    wire signed [21:0] num_zr_w = pm_prod - $signed({2'b00, gi_sq[19:0]});
    wire signed [20:0] num_zr   = num_zr_w[20:0];
    wire signed [20:0] num_zx   = $signed({{2{gamma_i_s1[9]}}, gamma_i_s1, 9'd0});

    wire [15:0] inv_den_z;
    wire [4:0]  sh_z;
    norm_recip_20 u_recip_z (
        .din     (den_z),
        .recip   (inv_den_z),
        .msb_pos (sh_z)
    );

    wire signed [16:0] inv_den_z_s = $signed({1'b0, inv_den_z});
    wire signed [37:0] zr_prod     = num_zr * inv_den_z_s;
    wire signed [37:0] zx_prod     = num_zx * inv_den_z_s;

    wire [4:0]         sh_z_tot    = 5'd8 + sh_z;
    wire signed [37:0] zr_pre      = zr_prod >>> sh_z_tot;
    wire signed [37:0] zx_pre      = zx_prod >>> sh_z_tot;
    wire signed [37:0] zr_round    = (zr_pre + 38'sd1) >>> 1;
    wire signed [37:0] zx_round    = (zx_pre + 38'sd1) >>> 1;

    wire signed [11:0] zr_sat = (zr_round > 38'sd2047)  ? 12'sd2047 :
                                (zr_round < -38'sd2048) ? 12'sh800  :
                                                          $signed(zr_round[11:0]);
    wire signed [11:0] zx_sat = (zx_round > 38'sd2047)  ? 12'sd2047 :
                                (zx_round < -38'sd2048) ? 12'sh800  :
                                                          $signed(zx_round[11:0]);

    wire signed [11:0] z_r_c = zero_inc_s1    ? 12'sd0    :
                               open_circuit_c ? 12'sd2047 :
                                                zr_sat;
    wire signed [11:0] z_x_c = (zero_inc_s1 || open_circuit_c) ? 12'sd0 : zx_sat;

    wire signed [19:0] gr_sq = gamma_r_s1 * gamma_r_s1;
    wire        [19:0] g2    = {1'b0, gr_sq[18:0]} + {1'b0, gi_sq[18:0]};

    wire [9:0] g_mag_c;
    isqrt_20 u_isqrt (
        .din  (g2),
        .root (g_mag_c)
    );

    // Stage 2 -> Stage 3 pipeline registers
    reg               valid_s2;
    reg               zero_inc_s2;
    reg               open_circuit_s2;
    reg signed [9:0]  gamma_r_s2;
    reg signed [9:0]  gamma_i_s2;
    reg signed [11:0] z_r_s2;
    reg signed [11:0] z_x_s2;
    reg        [9:0]  g_mag_s2;

    // =========================================================================
    // Stage 3: VSWR = (1 + |Gamma|)/(1 - |Gamma|) in unsigned Q6.6
    // =========================================================================
    wire        vswr_inf     = zero_inc_s2 || (g_mag_s2 >= 10'd256);
    wire [8:0]  vswr_den     = 9'd256 - {1'b0, g_mag_s2[7:0]};
    wire [14:0] vswr_num     = {1'b1, g_mag_s2[7:0], 6'd0};
    wire [14:0] vswr_num_rnd = vswr_num + {7'd0, vswr_den[8:1]};

    wire [14:0] vswr_quot;
    div_15_9 u_vswr_div (
        .num  (vswr_num_rnd),
        .den  (vswr_den),
        .quot (vswr_quot)
    );

    wire [11:0] vswr_c = (vswr_inf || (|vswr_quot[14:12])) ? 12'd4095 : vswr_quot[11:0];

    // =========================================================================
    // Sequential pipeline registers
    // =========================================================================
    always @(posedge clk) begin
        if (rst) begin
            valid_s0          <= 1'b0;
            a_i_s0            <= 10'sd0;
            a_q_s0            <= 10'sd0;
            b_i_s0            <= 10'sd0;
            b_q_s0            <= 10'sd0;

            valid_s1          <= 1'b0;
            zero_inc_s1       <= 1'b0;
            gamma_r_s1        <= 10'sd0;
            gamma_i_s1        <= 10'sd0;

            valid_s2          <= 1'b0;
            zero_inc_s2       <= 1'b0;
            open_circuit_s2   <= 1'b0;
            gamma_r_s2        <= 10'sd0;
            gamma_i_s2        <= 10'sd0;
            z_r_s2            <= 12'sd0;
            z_x_s2            <= 12'sd0;
            g_mag_s2          <= 10'd0;

            out_valid         <= 1'b0;
            gamma_r           <= 10'sd0;
            gamma_i           <= 10'sd0;
            z_r               <= 12'sd0;
            z_x               <= 12'sd0;
            vswr              <= 12'd0;
            open_circuit_flag <= 1'b0;
            zero_inc_flag     <= 1'b0;
        end else begin
            // Stage 0
            valid_s0 <= in_valid;
            if (in_valid) begin
                a_i_s0 <= a_i;
                a_q_s0 <= a_q;
                b_i_s0 <= b_i;
                b_q_s0 <= b_q;
            end

            // Stage 1
            valid_s1 <= valid_s0;
            if (valid_s0) begin
                zero_inc_s1 <= zero_inc_c;
                gamma_r_s1  <= gamma_r_c;
                gamma_i_s1  <= gamma_i_c;
            end

            // Stage 2
            valid_s2 <= valid_s1;
            if (valid_s1) begin
                zero_inc_s2     <= zero_inc_s1;
                open_circuit_s2 <= open_circuit_c;
                gamma_r_s2      <= gamma_r_s1;
                gamma_i_s2      <= gamma_i_s1;
                z_r_s2          <= z_r_c;
                z_x_s2          <= z_x_c;
                g_mag_s2        <= g_mag_c;
            end

            // Stage 3 (outputs)
            out_valid <= valid_s2;
            if (valid_s2) begin
                gamma_r           <= gamma_r_s2;
                gamma_i           <= gamma_i_s2;
                z_r               <= z_r_s2;
                z_x               <= z_x_s2;
                vswr              <= vswr_c;
                open_circuit_flag <= open_circuit_s2;
                zero_inc_flag     <= zero_inc_s2;
            end
        end
    end
endmodule
