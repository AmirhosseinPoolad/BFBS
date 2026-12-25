// Vector Network Analyzer (VNA) Complex S-Parameter and Smith-Chart Converter
// Converts incident (a = a_i + j*a_q) and reflected (b = b_i + j*b_q) RF phasors
// into:
//   1. Complex reflection coefficient Gamma = b / a                 (Q1.8)
//   2. Normalized Smith-chart impedance Z = (1 + Gamma)/(1 - Gamma) (Q5.6)
//   3. Voltage Standing Wave Ratio VSWR = (1 + |Gamma|)/(1 - |Gamma|) (Q6.6)
//
// All three stages execute in a single combinational datapath between registered
// inputs and registered outputs (1 sample/cycle throughput, 2-cycle latency).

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
    // For din != 0, 2^19 <= norm_d < 2^20, so 16384 <= recip <= 32768.
    wire [20:0] rem [0:16];
    assign rem[0] = 21'h040000; // 2^18; first left shift forms 2^19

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
    // 10-step unrolled digit-by-digit binary integer square root: floor(sqrt(din))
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
    // 15-step unrolled restoring unsigned divider: floor(num / den)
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
    output reg                open_short_flag,
    output reg                zero_inc_flag
);
    // =========================================================================
    // Input registers
    // =========================================================================
    reg               valid_r;
    reg signed [9:0]  a_i_r;
    reg signed [9:0]  a_q_r;
    reg signed [9:0]  b_i_r;
    reg signed [9:0]  b_q_r;

    // =========================================================================
    // Stage 1: Complex reflection coefficient Gamma = b / a (signed Q1.8)
    //   Gamma = ((b_i*a_i + b_q*a_q) + j*(b_q*a_i - b_i*a_q)) / (a_i^2 + a_q^2)
    // =========================================================================
    wire signed [19:0] a_i_sq = a_i_r * a_i_r;
    wire signed [19:0] a_q_sq = a_q_r * a_q_r;
    wire        [19:0] den_a  = {1'b0, a_i_sq[18:0]} + {1'b0, a_q_sq[18:0]};
    wire               zero_inc_c = (den_a == 20'd0);

    wire signed [19:0] bi_ai  = b_i_r * a_i_r;
    wire signed [19:0] bq_aq  = b_q_r * a_q_r;
    wire signed [19:0] bq_ai  = b_q_r * a_i_r;
    wire signed [19:0] bi_aq  = b_i_r * a_q_r;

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

    // Exact scaling: (num * inv_den_a) / 2^(7 + sh_a), rounded to nearest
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

    // =========================================================================
    // Stage 2: Normalized Smith-chart impedance Z = (1 + Gamma) / (1 - Gamma)
    //   Let p_r = 256 + Gr, m_r = 256 - Gr
    //   Z = ((p_r + j*Gi) * (m_r + j*Gi)) / (m_r^2 + Gi^2)  in signed Q5.6
    // =========================================================================
    wire signed [10:0] p_r     = 11'sd256 + $signed({gamma_r_c[9], gamma_r_c});
    wire signed [10:0] m_r     = 11'sd256 - $signed({gamma_r_c[9], gamma_r_c});

    wire signed [21:0] m_r_sq  = m_r * m_r;
    wire signed [19:0] gi_sq   = gamma_i_c * gamma_i_c;
    wire        [19:0] den_z   = m_r_sq[19:0] + {1'b0, gi_sq[18:0]};

    wire               open_short_c = (~zero_inc_c) && (den_z < 20'd4);

    wire signed [21:0] pm_prod  = p_r * m_r;
    wire signed [21:0] num_zr_w = pm_prod - $signed({2'b00, gi_sq[19:0]});
    wire signed [20:0] num_zr   = num_zr_w[20:0];

    wire signed [20:0] pr_gi    = p_r * gamma_i_c;
    wire signed [20:0] mr_gi    = m_r * gamma_i_c;
    wire signed [20:0] num_zx   = pr_gi + mr_gi;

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

    // Exact scaling: (num_z * inv_den_z) / 2^(9 + sh_z), rounded to nearest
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

    wire signed [11:0] z_r_c = zero_inc_c   ? 12'sd0    :
                               open_short_c ? 12'sd2047 :
                                              zr_sat;
    wire signed [11:0] z_x_c = (zero_inc_c || open_short_c) ? 12'sd0 : zx_sat;

    // =========================================================================
    // Stage 3: Reflection magnitude |Gamma| and VSWR = (1 + |Gamma|)/(1 - |Gamma|)
    //   |Gamma| = floor(sqrt(Gr^2 + Gi^2)) in unsigned Q2.8
    //   VSWR in unsigned Q6.6 (1.0 = 64), clamped at 4095 for |Gamma| >= 1
    // =========================================================================
    wire signed [19:0] gr_sq = gamma_r_c * gamma_r_c;
    wire        [19:0] g2    = {1'b0, gr_sq[18:0]} + {1'b0, gi_sq[18:0]};

    wire [9:0] g_mag;
    isqrt_20 u_isqrt (
        .din  (g2),
        .root (g_mag)
    );

    wire        vswr_inf     = zero_inc_c || (g_mag >= 10'd256);
    wire [8:0]  vswr_den     = 9'd256 - {1'b0, g_mag[7:0]};
    wire [14:0] vswr_num     = {1'b1, g_mag[7:0], 6'd0};
    wire [14:0] vswr_num_rnd = vswr_num + {7'd0, vswr_den[8:1]};

    wire [14:0] vswr_quot;
    div_15_9 u_vswr_div (
        .num  (vswr_num_rnd),
        .den  (vswr_den),
        .quot (vswr_quot)
    );

    wire [11:0] vswr_c = (vswr_inf || (|vswr_quot[14:12])) ? 12'd4095 : vswr_quot[11:0];

    // =========================================================================
    // Sequential input & output registers
    // =========================================================================
    always @(posedge clk) begin
        if (rst) begin
            valid_r         <= 1'b0;
            a_i_r           <= 10'sd0;
            a_q_r           <= 10'sd0;
            b_i_r           <= 10'sd0;
            b_q_r           <= 10'sd0;
            out_valid       <= 1'b0;
            gamma_r         <= 10'sd0;
            gamma_i         <= 10'sd0;
            z_r             <= 12'sd0;
            z_x             <= 12'sd0;
            vswr            <= 12'd0;
            open_short_flag <= 1'b0;
            zero_inc_flag   <= 1'b0;
        end else begin
            valid_r <= in_valid;
            if (in_valid) begin
                a_i_r <= a_i;
                a_q_r <= a_q;
                b_i_r <= b_i;
                b_q_r <= b_q;
            end

            out_valid <= valid_r;
            if (valid_r) begin
                gamma_r         <= gamma_r_c;
                gamma_i         <= gamma_i_c;
                z_r             <= z_r_c;
                z_x             <= z_x_c;
                vswr            <= vswr_c;
                open_short_flag <= open_short_c;
                zero_inc_flag   <= zero_inc_c;
            end
        end
    end
endmodule
