// Dual-Pitot International Standard Atmosphere (ISA) Barometric Air-Data Computer
//
// Computes pressure-to-altitude, vertical speed (EMA), air density ratio, and
// dual-pitot discrepancy fault detection from two calibrated pitot-static pressure
// sensors and outside air temperature (OAT) deviation.
//
// Architecture (strict Verilog-2005, single combinational stage between input
// registers and output registers):
//   1. Dual-pitot gain calibration (2 mults), averaging, and discrepancy check:
//        pa_cal = sat10((p_a * gain_a) >> 7)
//        pb_cal = sat10((p_b * gain_b) >> 7)
//        p_avg  = (pa_cal + pb_cal) >> 1
//        dp     = |pa_cal - pb_cal|
//        pitot_fault = (dp > pitot_thresh)
//   2. Compact 14-step unrolled restoring divider for QNH pressure ratio (Q2.12):
//        ratio_q12 = clamp((p_avg << 12) / max(1, qnh_p0), 0, 16383)
//   3. Dual unrolled restoring square roots (10-step + 9-step) computing the ISA
//      fourth-root pressure factor w = (P / P0)^(1/4) in Q1.8 (256 = 1.0), and
//      ISA deviation v = clamp(256 - w, -128, +127).
//   4. Degree-3 Horner ISA barometric altitude polynomial in v (3 mults) with
//      sea-level temperature scale and OAT true-altitude correction (2 mults).
//   5. Exponential moving average (EMA) vertical-speed estimator (2 mults).
//   6. Degree-3 Horner ISA air-density ratio polynomial in v (3 mults) with OAT
//      ideal-gas correction and pitot compressibility increment (2 mults).
//
// Total runtime multipliers: 14. Latency: 2 clock cycles (input reg -> output reg).

module baro_alt_calc #(
    parameter [9:0]         DEF_QNH_P0       = 10'd1013,
    parameter [7:0]         DEF_T0_SCALE     = 8'd128,
    parameter [7:0]         DEF_GAIN_A       = 8'd128,
    parameter [7:0]         DEF_GAIN_B       = 8'd128,
    parameter signed [11:0] DEF_C0           = 12'sd0,
    parameter signed [7:0]  DEF_C1           = 8'sd66,
    parameter signed [7:0]  DEF_C2           = 8'sd31,
    parameter signed [7:0]  DEF_C3           = 8'sd13,
    parameter [5:0]         DEF_VS_ALPHA     = 6'd16,
    parameter [5:0]         DEF_VS_BETA      = 6'd48,
    parameter [7:0]         DEF_PITOT_THRESH = 8'd20,
    parameter [9:0]         DEF_D0           = 10'd256,
    parameter signed [7:0]  DEF_D1           = -8'sd104,
    parameter signed [7:0]  DEF_D2           = 8'sd116,
    parameter signed [7:0]  DEF_D3           = -8'sd48,
    parameter [7:0]         DEF_TAS_GAIN     = 8'd32
) (
    input  wire               clk,
    input  wire               rst,

    // Narrow host configuration port
    input  wire               cfg_we,
    input  wire        [3:0]  cfg_addr,
    input  wire        [15:0] cfg_data,

    // Sensor input stream
    input  wire               in_valid,
    input  wire        [9:0]  p_pitot_a,
    input  wire        [9:0]  p_pitot_b,
    input  wire signed [7:0]  oat_k,

    // Air-data outputs
    output reg                out_valid,
    output reg  signed [13:0] alt_out,
    output reg  signed [11:0] vspeed_out,
    output reg         [9:0]  rho_out,
    output reg                pitot_fault
);

    // -------------------------------------------------------------------------
    // Configuration registers
    // -------------------------------------------------------------------------
    reg        [9:0]  qnh_p0;
    reg        [7:0]  t0_scale;
    reg        [7:0]  gain_a;
    reg        [7:0]  gain_b;
    reg signed [11:0] c0;
    reg signed [7:0]  c1;
    reg signed [7:0]  c2;
    reg signed [7:0]  c3;
    reg        [5:0]  vs_alpha;
    reg        [5:0]  vs_beta;
    reg        [7:0]  pitot_thresh;
    reg        [9:0]  d0;
    reg signed [7:0]  d1;
    reg signed [7:0]  d2;
    reg signed [7:0]  d3;
    reg        [7:0]  tas_gain;

    // Input pipeline registers
    reg               in_valid_r;
    reg        [9:0]  p_a_r;
    reg        [9:0]  p_b_r;
    reg signed [7:0]  oat_r;

    // -------------------------------------------------------------------------
    // Stage 1: Dual-pitot sensor calibration, voting, and fault detection
    // -------------------------------------------------------------------------
    wire [17:0] mul_pa = p_a_r * gain_a;                       // Mult #1
    wire [17:0] mul_pb = p_b_r * gain_b;                       // Mult #2

    wire [9:0]  pa_cal = mul_pa[17] ? 10'd1023 : mul_pa[16:7];
    wire [9:0]  pb_cal = mul_pb[17] ? 10'd1023 : mul_pb[16:7];

    wire [10:0] p_sum  = {1'b0, pa_cal} + {1'b0, pb_cal};
    wire [9:0]  p_avg  = p_sum[10:1];

    wire        pa_ge_pb      = (pa_cal >= pb_cal);
    wire [9:0]  dp            = pa_ge_pb ? (pa_cal - pb_cal) : (pb_cal - pa_cal);
    wire        pitot_fault_c = (dp > {2'b00, pitot_thresh});

    wire [9:0]  denom   = (qnh_p0 == 10'd0) ? 10'd1 : qnh_p0;
    wire        div_ovf = ({2'b00, p_avg} >= {denom, 2'b00});

    // -------------------------------------------------------------------------
    // Stage 2: 14-step unrolled restoring divider -> ratio_q12 (Q2.12, 4096=1.0)
    // -------------------------------------------------------------------------
    reg [9:0]  div_rem;
    reg [10:0] div_rem_sh;
    reg [11:0] div_diff;
    reg [13:0] div_quot;
    reg [13:0] div_num_low;
    integer    di;

    always @(*) begin
        div_num_low = {p_avg[1:0], 12'd0};
        div_rem     = {2'b00, p_avg[9:2]};
        div_quot    = 14'd0;
        for (di = 13; di >= 0; di = di - 1) begin
            div_rem_sh = {div_rem, div_num_low[di]};
            div_diff   = {1'b0, div_rem_sh} - {2'b00, denom};
            if (!div_diff[11]) begin
                div_rem      = div_diff[9:0];
                div_quot[di] = 1'b1;
            end else begin
                div_rem      = div_rem_sh[9:0];
                div_quot[di] = 1'b0;
            end
        end
    end

    wire [13:0] ratio_q12 = div_ovf ? 14'd16383 : div_quot;

    // -------------------------------------------------------------------------
    // Stage 3a: 10-step unrolled restoring sqrt -> s_q9 = sqrt(ratio) (512=1.0)
    // -------------------------------------------------------------------------
    reg [19:0] sq1_rad;
    reg [11:0] sq1_rem;
    reg [11:0] sq1_trial;
    reg [12:0] sq1_diff;
    reg [9:0]  sq1_root;
    integer    s1i;

    always @(*) begin
        sq1_rad  = {ratio_q12, 6'd0};
        sq1_rem  = 12'd0;
        sq1_root = 10'd0;
        for (s1i = 9; s1i >= 0; s1i = s1i - 1) begin
            sq1_rem   = {sq1_rem[9:0], sq1_rad[19:18]};
            sq1_rad   = {sq1_rad[17:0], 2'b00};
            sq1_trial = {sq1_root, 2'b01};
            sq1_diff  = {1'b0, sq1_rem} - {1'b0, sq1_trial};
            if (!sq1_diff[12]) begin
                sq1_rem  = sq1_diff[11:0];
                sq1_root = {sq1_root[8:0], 1'b1};
            end else begin
                sq1_root = {sq1_root[8:0], 1'b0};
            end
        end
    end

    // -------------------------------------------------------------------------
    // Stage 3b: 9-step unrolled restoring sqrt -> w_q8 = ratio^(1/4) (256=1.0)
    // -------------------------------------------------------------------------
    reg [17:0] sq2_rad;
    reg [10:0] sq2_rem;
    reg [10:0] sq2_trial;
    reg [11:0] sq2_diff;
    reg [8:0]  sq2_root;
    integer    s2i;

    always @(*) begin
        sq2_rad  = {1'b0, sq1_root, 7'd0};
        sq2_rem  = 11'd0;
        sq2_root = 9'd0;
        for (s2i = 8; s2i >= 0; s2i = s2i - 1) begin
            sq2_rem   = {sq2_rem[8:0], sq2_rad[17:16]};
            sq2_rad   = {sq2_rad[15:0], 2'b00};
            sq2_trial = {sq2_root, 2'b01};
            sq2_diff  = {1'b0, sq2_rem} - {1'b0, sq2_trial};
            if (!sq2_diff[11]) begin
                sq2_rem  = sq2_diff[10:0];
                sq2_root = {sq2_root[7:0], 1'b1};
            end else begin
                sq2_root = {sq2_root[7:0], 1'b0};
            end
        end
    end

    // ISA pressure-root deviation v = clamp(256 - w_q8, -128, +127)
    wire signed [9:0] v_raw = 10'sd256 - $signed({1'b0, sq2_root});
    wire signed [7:0] v     = (v_raw > 10'sd127)  ?  8'sd127 :
                              (v_raw < -10'sd128) ? -8'sd128 : $signed(v_raw[7:0]);

    // -------------------------------------------------------------------------
    // Stage 4a: ISA Altitude Cubic Horner Polynomial (3 mults)
    // -------------------------------------------------------------------------
    wire signed [15:0] p3_raw = c3 * v;                        // Mult #3
    wire signed [7:0]  p3     = p3_raw[15:8];

    wire signed [8:0]  t2     = $signed({c2[7], c2}) + $signed({p3[7], p3});
    wire signed [16:0] p2_raw = t2 * v;                        // Mult #4
    wire signed [8:0]  p2     = p2_raw[16:8];

    wire signed [10:0] c1_sh2 = $signed({c1[7], c1, 2'b00});
    wire signed [10:0] t1     = c1_sh2 + $signed({{2{p2[8]}}, p2});
    wire signed [18:0] p1_raw = t1 * v;                        // Mult #5
    wire signed [17:0] p1     = p1_raw[18:1];

    wire signed [17:0] alt_isa_full = p1 + $signed({{6{c0[11]}}, c0});
    wire signed [13:0] alt_isa      = (alt_isa_full > 18'sd8191)  ?  14'sd8191 :
                                      (alt_isa_full < -18'sd8192) ? -14'sd8192 :
                                                                     $signed(alt_isa_full[13:0]);

    // -------------------------------------------------------------------------
    // Stage 4b: Temperature-lapse & OAT True-Altitude Correction (2 mults)
    // -------------------------------------------------------------------------
    wire signed [8:0]  t0_scale_s   = $signed({1'b0, t0_scale});
    wire signed [22:0] mul_t0       = alt_isa * t0_scale_s;    // Mult #6
    wire signed [15:0] alt_t0       = mul_t0[22:7];

    wire signed [21:0] mul_oat      = alt_isa * oat_r;         // Mult #7
    wire signed [13:0] alt_oat      = mul_oat[21:8];

    wire signed [16:0] alt_corr_sum = $signed({alt_t0[15], alt_t0}) +
                                      $signed({{3{alt_oat[13]}}, alt_oat});
    wire signed [13:0] alt_next     = (alt_corr_sum > 17'sd8191)  ?  14'sd8191 :
                                      (alt_corr_sum < -17'sd8192) ? -14'sd8192 :
                                                                     $signed(alt_corr_sum[13:0]);

    // -------------------------------------------------------------------------
    // Stage 4c: Exponential Moving Average Vertical-Speed Estimator (2 mults)
    // -------------------------------------------------------------------------
    wire signed [14:0] alt_diff_raw = $signed({alt_next[13], alt_next}) -
                                      $signed({alt_out[13], alt_out});
    wire signed [11:0] alt_delta    = (alt_diff_raw > 15'sd2047)  ?  12'sd2047 :
                                      (alt_diff_raw < -15'sd2048) ? -12'sd2048 :
                                                                     $signed(alt_diff_raw[11:0]);

    wire signed [6:0]  vs_alpha_s   = $signed({1'b0, vs_alpha});
    wire signed [6:0]  vs_beta_s    = $signed({1'b0, vs_beta});
    wire signed [18:0] mul_vs_a     = alt_delta * vs_alpha_s;  // Mult #8
    wire signed [18:0] mul_vs_b     = vspeed_out * vs_beta_s;  // Mult #9

    wire signed [19:0] vs_sum       = $signed({mul_vs_a[18], mul_vs_a}) +
                                      $signed({mul_vs_b[18], mul_vs_b});
    wire signed [13:0] vs_scaled    = vs_sum[19:6];
    wire signed [11:0] vs_next      = (vs_scaled > 14'sd2047)  ?  12'sd2047 :
                                      (vs_scaled < -14'sd2048) ? -12'sd2048 :
                                                                  $signed(vs_scaled[11:0]);

    // -------------------------------------------------------------------------
    // Stage 4d: ISA Air-Density Ratio Polynomial & OAT/Compressibility (5 mults)
    // -------------------------------------------------------------------------
    wire signed [15:0] r3_raw       = d3 * v;                  // Mult #10
    wire signed [7:0]  r3           = r3_raw[15:8];

    wire signed [8:0]  rt2          = $signed({d2[7], d2}) + $signed({r3[7], r3});
    wire signed [16:0] r2_raw       = rt2 * v;                 // Mult #11
    wire signed [8:0]  r2           = r2_raw[16:8];

    wire signed [9:0]  rt1          = $signed({{2{d1[7]}}, d1}) + $signed({r2[8], r2});
    wire signed [17:0] r1_raw       = rt1 * v;                 // Mult #12
    wire signed [12:0] r1           = r1_raw[17:5];

    wire signed [12:0] rho_isa_sum  = $signed({3'b000, d0}) + r1;
    wire        [9:0]  rho_isa      = (rho_isa_sum < 13'sd0)    ? 10'd0 :
                                      (rho_isa_sum > 13'sd1023) ? 10'd1023 :
                                                                  rho_isa_sum[9:0];

    wire signed [10:0] rho_isa_s    = $signed({1'b0, rho_isa});
    wire signed [18:0] mul_rho_oat  = rho_isa_s * oat_r;       // Mult #13
    wire signed [10:0] rho_oat      = mul_rho_oat[18:8];

    wire        [17:0] mul_tas      = dp * tas_gain;           // Mult #14
    wire        [9:0]  tas_term     = mul_tas[17:8];

    wire signed [12:0] rho_corr_sum = $signed({3'b000, rho_isa}) -
                                      $signed({{2{rho_oat[10]}}, rho_oat}) +
                                      $signed({3'b000, tas_term});
    wire        [9:0]  rho_next     = (rho_corr_sum < 13'sd0)    ? 10'd0 :
                                      (rho_corr_sum > 13'sd1023) ? 10'd1023 :
                                                                   rho_corr_sum[9:0];

    // -------------------------------------------------------------------------
    // Sequential state: configuration, input capture, and output registers
    // -------------------------------------------------------------------------
    always @(posedge clk) begin
        if (rst) begin
            qnh_p0       <= DEF_QNH_P0;
            t0_scale     <= DEF_T0_SCALE;
            gain_a       <= DEF_GAIN_A;
            gain_b       <= DEF_GAIN_B;
            c0           <= DEF_C0;
            c1           <= DEF_C1;
            c2           <= DEF_C2;
            c3           <= DEF_C3;
            vs_alpha     <= DEF_VS_ALPHA;
            vs_beta      <= DEF_VS_BETA;
            pitot_thresh <= DEF_PITOT_THRESH;
            d0           <= DEF_D0;
            d1           <= DEF_D1;
            d2           <= DEF_D2;
            d3           <= DEF_D3;
            tas_gain     <= DEF_TAS_GAIN;

            in_valid_r   <= 1'b0;
            p_a_r        <= 10'd0;
            p_b_r        <= 10'd0;
            oat_r        <= 8'sd0;

            out_valid    <= 1'b0;
            alt_out      <= 14'sd0;
            vspeed_out   <= 12'sd0;
            rho_out      <= 10'd0;
            pitot_fault  <= 1'b0;
        end else begin
            if (cfg_we) begin
                case (cfg_addr)
                    4'h0: qnh_p0       <= cfg_data[9:0];
                    4'h1: t0_scale     <= cfg_data[7:0];
                    4'h2: gain_a       <= cfg_data[7:0];
                    4'h3: gain_b       <= cfg_data[7:0];
                    4'h4: c0           <= $signed(cfg_data[11:0]);
                    4'h5: c1           <= $signed(cfg_data[7:0]);
                    4'h6: c2           <= $signed(cfg_data[7:0]);
                    4'h7: c3           <= $signed(cfg_data[7:0]);
                    4'h8: vs_alpha     <= cfg_data[5:0];
                    4'h9: vs_beta      <= cfg_data[5:0];
                    4'hA: pitot_thresh <= cfg_data[7:0];
                    4'hB: d0           <= cfg_data[9:0];
                    4'hC: d1           <= $signed(cfg_data[7:0]);
                    4'hD: d2           <= $signed(cfg_data[7:0]);
                    4'hE: d3           <= $signed(cfg_data[7:0]);
                    4'hF: tas_gain     <= cfg_data[7:0];
                    default: ;
                endcase
            end

            in_valid_r <= in_valid;
            p_a_r      <= p_pitot_a;
            p_b_r      <= p_pitot_b;
            oat_r      <= oat_k;

            out_valid <= in_valid_r;
            if (in_valid_r) begin
                alt_out     <= alt_next;
                vspeed_out  <= vs_next;
                rho_out     <= rho_next;
                pitot_fault <= pitot_fault_c;
            end
        end
    end

endmodule
