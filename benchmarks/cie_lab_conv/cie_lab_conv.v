// CIE 1976 sRGB/XYZ to L*a*b* Perceptual Color-Space & Delta-E^2 Converter
//
// Single-cycle combinational datapath between registered inputs and registered outputs
// (1 pixel/cycle throughput, 2-cycle latency) with host-programmable 3x3 color-adaptation
// matrix, white-point reciprocal gains, and reference L*a*b* color.
//
// Fixed-point formats:
//   - Input pixels r_in, g_in, b_in : unsigned 8-bit [0..255] (linear RGB)
//   - 3x3 matrix m00..m22           : signed 8-bit Q1.6 (64 == +1.0, range [-2.0, +1.984])
//   - Tristimulus X, Y, Z           : unsigned 12-bit Q2.10 (1024 == 1.0, clamped [0, 4095])
//   - White-point reciprocals       : unsigned 10-bit Q2.8 (256 == 1.0, range [0, 3.996])
//   - Normalized t_x, t_y, t_z      : unsigned 12-bit Q2.10 (1024 == 1.0, range [0, 3.999])
//   - Cube-root transfer f(t)       : unsigned 11-bit Q1.10 (1024 == 1.0, CIE 1976 piecewise)
//   - Output l_out, a_out, b_out    : signed 12-bit Q9.2 (4 == 1.0 CIE unit, [-512, +511.75])
//   - Output delta_e2_out           : unsigned 24-bit Q18.4 (16 == 1.0 Delta-E^2, saturated)
//
// Host configuration bus (cfg_we, cfg_addr[3:0], cfg_data[15:0]):
//   0x0..0x8 : m00..m22 (row-major, signed cfg_data[7:0], reset to D65 sRGB->XYZ)
//   0x9..0xB : inv_wp0..inv_wp2 (unsigned cfg_data[9:0], reset to D65 reciprocals)
//   0xC..0xE : l_ref, a_ref, b_ref (signed cfg_data[11:0], reset to 0)

module cie_lab_cbrt #(
    parameter DIV_STEPS = 12
) (
    input  wire [11:0] t_in,
    output wire [10:0] f_out
);
    localparam SHIFT_NUM = DIV_STEPS - 3;
    localparam W_NUM     = 10 + SHIFT_NUM;

    // CIE 1976 linear threshold: epsilon = (6/29)^3 = 0.008856 -> 9 in Q2.10
    wire is_linear = (t_in <= 12'd9);

    // Linear segment: f(t) = (t * 125 + 8) >> 4 + 141  (exact continuity at t=9, L*=0 at t=0)
    wire [10:0] t_lin_ext = {7'd0, t_in[3:0]};
    wire [10:0] t_mul125  = (t_lin_ext << 7) - (t_lin_ext << 1) - t_lin_ext;
    wire [10:0] f_linear  = {4'd0, (t_mul125 + 11'd8) >> 4} + 11'd141;

    // Leading-one position msb in [3..11] for t_in > 9
    reg [3:0] msb;
    always @(*) begin
        if      (t_in[11]) msb = 4'd11;
        else if (t_in[10]) msb = 4'd10;
        else if (t_in[9])  msb = 4'd9;
        else if (t_in[8])  msb = 4'd8;
        else if (t_in[7])  msb = 4'd7;
        else if (t_in[6])  msb = 4'd6;
        else if (t_in[5])  msb = 4'd5;
        else if (t_in[4])  msb = 4'd4;
        else               msb = 4'd3;
    end

    // Normalize mantissa t_norm in [2048, 4095] representing m in [1.0, 2.0)
    wire [3:0]  lshift = 4'd11 - msb;
    wire [11:0] t_norm = t_in << lshift;
    wire [9:0]  t_m    = t_norm[11:2];  // Q1.9 mantissa in [512, 1023]

    // 16-entry initial cube-root LUT for m^(1/3) in Q1.7 (128 == 1.0)
    reg [7:0] y0_m;
    always @(*) begin
        case (t_norm[10:7])
            4'd0:  y0_m = 8'd129;
            4'd1:  y0_m = 8'd132;
            4'd2:  y0_m = 8'd134;
            4'd3:  y0_m = 8'd137;
            4'd4:  y0_m = 8'd139;
            4'd5:  y0_m = 8'd141;
            4'd6:  y0_m = 8'd143;
            4'd7:  y0_m = 8'd145;
            4'd8:  y0_m = 8'd148;
            4'd9:  y0_m = 8'd150;
            4'd10: y0_m = 8'd151;
            4'd11: y0_m = 8'd153;
            4'd12: y0_m = 8'd155;
            4'd13: y0_m = 8'd157;
            4'd14: y0_m = 8'd159;
            default: y0_m = 8'd160;
        endcase
    end

    // Newton-Raphson denominator: y0_m^2 rounded to 8-bit Q1.7 [128..203] (1 $mul)
    wire [15:0] y0_sq     = y0_m * y0_m;
    wire [15:0] y0_sq_rnd = y0_sq + 16'd64;
    wire [7:0]  denom     = y0_sq_rnd[14:7];

    // Unrolled restoring divider: q_m = floor((t_m << SHIFT_NUM) / denom) in Q1.(DIV_STEPS-1)
    wire [W_NUM-1:0]     num = {t_m, {SHIFT_NUM{1'b0}}};
    wire [7:0]           rem [0:DIV_STEPS];
    wire [DIV_STEPS-1:0] q_m;

    // Initial remainder is top 7 bits of num (range [64, 127]), strictly < denom [128, 203]
    assign rem[0] = {1'b0, num[W_NUM-1:DIV_STEPS]};

    genvar s;
    generate
        for (s = 0; s < DIV_STEPS; s = s + 1) begin : g_nr_div
            wire [8:0] rem_s = {rem[s], num[DIV_STEPS - 1 - s]};
            wire [9:0] diff  = {1'b0, rem_s} - {2'b00, denom};
            wire       ge    = ~diff[9];
            assign q_m[DIV_STEPS - 1 - s] = ge;
            assign rem[s + 1]             = ge ? diff[7:0] : rem_s[7:0];
        end
    endgenerate

    // Newton-Raphson update: y1_m = (2*y0_m + q_m) / 3 in Q1.10
    wire [DIV_STEPS:0] q_m_rnd = {1'b0, q_m} + {{DIV_STEPS{1'b0}}, 1'b1};
    wire [10:0]        q_m_q10 = q_m_rnd[DIV_STEPS-1 : DIV_STEPS-11];
    wire [11:0]        nr_sum  = {y0_m, 4'd0} + {1'b0, q_m_q10};

    // Accurate divide-by-3 via shift-add series: 1/3 ~= (1 + 1/4)*(1 + 1/16)*(1 + 1/256)/4
    wire [12:0] div3_t1 = {1'b0, nr_sum} + {3'd0, nr_sum[11:2]};
    wire [12:0] div3_t2 = div3_t1 + {4'd0, div3_t1[12:4]};
    wire [12:0] div3_t3 = div3_t2 + {8'd0, div3_t2[12:8]} + 13'd2;
    wire [10:0] y1_m    = div3_t3[12:2];  // Q1.10 mantissa cube root [1024..1290]

    // Exponent rescaling: 2^((msb - 10)/3) = exp_scale[Q1.9] * 2^(-exp_rsh)
    reg [9:0] exp_scale;
    reg [1:0] exp_rsh;
    always @(*) begin
        case (msb)
            4'd11: begin exp_scale = 10'd645; exp_rsh = 2'd0; end // 2^(+1/3)
            4'd10: begin exp_scale = 10'd512; exp_rsh = 2'd0; end // 2^( 0/3)
            4'd9:  begin exp_scale = 10'd813; exp_rsh = 2'd1; end // 2^(-1/3)
            4'd8:  begin exp_scale = 10'd645; exp_rsh = 2'd1; end // 2^(-2/3)
            4'd7:  begin exp_scale = 10'd512; exp_rsh = 2'd1; end // 2^(-3/3)
            4'd6:  begin exp_scale = 10'd813; exp_rsh = 2'd2; end // 2^(-4/3)
            4'd5:  begin exp_scale = 10'd645; exp_rsh = 2'd2; end // 2^(-5/3)
            4'd4:  begin exp_scale = 10'd512; exp_rsh = 2'd2; end // 2^(-6/3)
            default: begin exp_scale = 10'd813; exp_rsh = 2'd3; end // 2^(-7/3)
        endcase
    end

    // Mantissa * exponent fractional scale (1 $mul) + barrel right shift
    wire [20:0] sc_prod  = y1_m * exp_scale;
    wire [20:0] sc_rnd   = sc_prod + 21'd256;
    wire [11:0] sc_q10   = sc_rnd[20:9];
    wire [11:0] f_cbrt_w = sc_q10 >> exp_rsh;
    wire [10:0] f_cbrt   = f_cbrt_w[10:0];

    assign f_out = is_linear ? f_linear : f_cbrt;
endmodule


module cie_lab_conv #(
    parameter DIV_STEPS = 12
) (
    input  wire               clk,
    input  wire               rst,
    input  wire               cfg_we,
    input  wire [3:0]         cfg_addr,
    input  wire [15:0]        cfg_data,
    input  wire               in_valid,
    input  wire [7:0]         r_in,
    input  wire [7:0]         g_in,
    input  wire [7:0]         b_in,
    output reg                out_valid,
    output reg  signed [11:0] l_out,
    output reg  signed [11:0] a_out,
    output reg  signed [11:0] b_out,
    output reg  [23:0]        delta_e2_out,
    output reg                out_of_gamut
);
    // -------------------------------------------------------------------------
    // Programmable host configuration registers (reset to D65 sRGB -> XYZ)
    // -------------------------------------------------------------------------
    reg signed [7:0]  m00, m01, m02;
    reg signed [7:0]  m10, m11, m12;
    reg signed [7:0]  m20, m21, m22;
    reg        [9:0]  inv_wp0, inv_wp1, inv_wp2;
    reg signed [11:0] l_ref, a_ref, b_ref;

    // Input pixel registers
    reg               valid_r;
    reg        [7:0]  r_r, g_r, b_r;

    always @(posedge clk) begin
        if (rst) begin
            // Standard D65 sRGB -> XYZ matrix in Q1.6 (64 == 1.0)
            m00     <= 8'sd26;   m01     <= 8'sd23;   m02     <= 8'sd12;
            m10     <= 8'sd14;   m11     <= 8'sd45;   m12     <= 8'sd5;
            m20     <= 8'sd1;    m21     <= 8'sd8;    m22     <= 8'sd61;
            // D65 white-point reciprocal gains in Q2.8 (256 == 1.0)
            inv_wp0 <= 10'd270;  inv_wp1 <= 10'd257;  inv_wp2 <= 10'd235;
            // Reference L*a*b* color (Q9.2)
            l_ref   <= 12'sd0;   a_ref   <= 12'sd0;   b_ref   <= 12'sd0;
            // Input pipeline registers
            valid_r <= 1'b0;
            r_r     <= 8'd0;
            g_r     <= 8'd0;
            b_r     <= 8'd0;
        end else begin
            if (cfg_we) begin
                case (cfg_addr)
                    4'h0: m00     <= $signed(cfg_data[7:0]);
                    4'h1: m01     <= $signed(cfg_data[7:0]);
                    4'h2: m02     <= $signed(cfg_data[7:0]);
                    4'h3: m10     <= $signed(cfg_data[7:0]);
                    4'h4: m11     <= $signed(cfg_data[7:0]);
                    4'h5: m12     <= $signed(cfg_data[7:0]);
                    4'h6: m20     <= $signed(cfg_data[7:0]);
                    4'h7: m21     <= $signed(cfg_data[7:0]);
                    4'h8: m22     <= $signed(cfg_data[7:0]);
                    4'h9: inv_wp0 <= cfg_data[9:0];
                    4'hA: inv_wp1 <= cfg_data[9:0];
                    4'hB: inv_wp2 <= cfg_data[9:0];
                    4'hC: l_ref   <= $signed(cfg_data[11:0]);
                    4'hD: a_ref   <= $signed(cfg_data[11:0]);
                    4'hE: b_ref   <= $signed(cfg_data[11:0]);
                    default: ;
                endcase
            end
            valid_r <= in_valid;
            r_r     <= r_in;
            g_r     <= g_in;
            b_r     <= b_in;
        end
    end

    // -------------------------------------------------------------------------
    // Stage 1: Programmable 3x3 color-adaptation / sRGB-to-XYZ matrix (9 $mul)
    // -------------------------------------------------------------------------
    wire signed [8:0] r_s = $signed({1'b0, r_r});
    wire signed [8:0] g_s = $signed({1'b0, g_r});
    wire signed [8:0] b_s = $signed({1'b0, b_r});

    wire signed [16:0] p00 = r_s * m00;
    wire signed [16:0] p01 = g_s * m01;
    wire signed [16:0] p02 = b_s * m02;

    wire signed [16:0] p10 = r_s * m10;
    wire signed [16:0] p11 = g_s * m11;
    wire signed [16:0] p12 = b_s * m12;

    wire signed [16:0] p20 = r_s * m20;
    wire signed [16:0] p21 = g_s * m21;
    wire signed [16:0] p22 = b_s * m22;

    wire signed [17:0] x_acc = $signed({p00[16], p00}) + $signed({p01[16], p01}) + $signed({p02[16], p02});
    wire signed [17:0] y_acc = $signed({p10[16], p10}) + $signed({p11[16], p11}) + $signed({p12[16], p12});
    wire signed [17:0] z_acc = $signed({p20[16], p20}) + $signed({p21[16], p21}) + $signed({p22[16], p22});

    // Arithmetic right shift by 4 -> signed 14-bit, then clamp to unsigned 12-bit [0, 4095]
    wire signed [13:0] x_sh = x_acc[17:4];
    wire signed [13:0] y_sh = y_acc[17:4];
    wire signed [13:0] z_sh = z_acc[17:4];

    wire x_neg = x_sh[13];
    wire y_neg = y_sh[13];
    wire z_neg = z_sh[13];

    wire x_ovf = (~x_neg) && (x_sh[12]);
    wire y_ovf = (~y_neg) && (y_sh[12]);
    wire z_ovf = (~z_neg) && (z_sh[12]);

    wire [11:0] x_u = x_neg ? 12'd0 : (x_ovf ? 12'd4095 : x_sh[11:0]);
    wire [11:0] y_u = y_neg ? 12'd0 : (y_ovf ? 12'd4095 : y_sh[11:0]);
    wire [11:0] z_u = z_neg ? 12'd0 : (z_ovf ? 12'd4095 : z_sh[11:0]);

    // -------------------------------------------------------------------------
    // Stage 2: White-point normalization (3 $mul) -> 12-bit Q2.10 t_x, t_y, t_z
    // -------------------------------------------------------------------------
    wire [21:0] xn_prod = x_u * inv_wp0;
    wire [21:0] yn_prod = y_u * inv_wp1;
    wire [21:0] zn_prod = z_u * inv_wp2;

    wire tx_ovf = (xn_prod[21:20] != 2'd0);
    wire ty_ovf = (yn_prod[21:20] != 2'd0);
    wire tz_ovf = (zn_prod[21:20] != 2'd0);

    wire [11:0] t_x = tx_ovf ? 12'd4095 : xn_prod[19:8];
    wire [11:0] t_y = ty_ovf ? 12'd4095 : yn_prod[19:8];
    wire [11:0] t_z = tz_ovf ? 12'd4095 : zn_prod[19:8];

    // -------------------------------------------------------------------------
    // Stage 3: CIE 1976 piecewise linear + Newton-Raphson cube-root (6 $mul)
    // -------------------------------------------------------------------------
    wire [10:0] f_x, f_y, f_z;

    cie_lab_cbrt #(.DIV_STEPS(DIV_STEPS)) u_cbrt_x (.t_in(t_x), .f_out(f_x));
    cie_lab_cbrt #(.DIV_STEPS(DIV_STEPS)) u_cbrt_y (.t_in(t_y), .f_out(f_y));
    cie_lab_cbrt #(.DIV_STEPS(DIV_STEPS)) u_cbrt_z (.t_in(t_z), .f_out(f_z));

    // -------------------------------------------------------------------------
    // Stage 4: CIE L*a*b* projection (Q9.2) & Delta-E^2 (3 $mul -> 21 total)
    //   L* = ((29 * f_y + 32) >> 6) - 64        (116 * f_y/1024 - 16 in Q9.2)
    //   a* = (125 * (f_x - f_y)) >>> 6          (500 * (f_x - f_y)/1024 in Q9.2)
    //   b* = (25  * (f_y - f_z)) >>> 5          (200 * (f_y - f_z)/1024 in Q9.2)
    // -------------------------------------------------------------------------
    wire [15:0] fy_ext   = {5'd0, f_y};
    wire [15:0] l_mul29  = (fy_ext << 5) - (fy_ext << 1) - fy_ext;
    wire [15:0] l_rnd    = l_mul29 + 16'd32;
    wire signed [11:0] l_raw = $signed({2'b00, l_rnd[15:6]}) - 12'sd64;

    wire signed [11:0] d_xy     = $signed({1'b0, f_x}) - $signed({1'b0, f_y});
    wire signed [19:0] d_xy_ext = {{8{d_xy[11]}}, d_xy};
    wire signed [19:0] a_mul125 = (d_xy_ext <<< 7) - (d_xy_ext <<< 1) - d_xy_ext;
    wire signed [13:0] a_raw    = $signed(a_mul125[19:6]);

    wire signed [11:0] d_yz     = $signed({1'b0, f_y}) - $signed({1'b0, f_z});
    wire signed [17:0] d_yz_ext = {{6{d_yz[11]}}, d_yz};
    wire signed [17:0] b_mul25  = (d_yz_ext <<< 4) + (d_yz_ext <<< 3) + d_yz_ext;
    wire signed [12:0] b_raw    = $signed(b_mul25[17:5]);

    wire a_hi = (a_raw > 14'sd2047);
    wire a_lo = (a_raw < -14'sd2048);
    wire b_hi = (b_raw > 13'sd2047);
    wire b_lo = (b_raw < -13'sd2048);

    wire signed [11:0] l_sat = l_raw;
    wire signed [11:0] a_sat = a_hi ? 12'sd2047 : (a_lo ? -12'sd2048 : a_raw[11:0]);
    wire signed [11:0] b_sat = b_hi ? 12'sd2047 : (b_lo ? -12'sd2048 : b_raw[11:0]);

    // Squared perceptual color difference Delta-E^2 = dL^2 + da^2 + db^2
    wire signed [12:0] dl = $signed({l_sat[11], l_sat}) - $signed({l_ref[11], l_ref});
    wire signed [12:0] da = $signed({a_sat[11], a_sat}) - $signed({a_ref[11], a_ref});
    wire signed [12:0] db = $signed({b_sat[11], b_sat}) - $signed({b_ref[11], b_ref});

    wire signed [25:0] dl_sq = dl * dl;
    wire signed [25:0] da_sq = da * da;
    wire signed [25:0] db_sq = db * db;

    wire [26:0] de2_sum = {2'b00, dl_sq[24:0]} + {2'b00, da_sq[24:0]} + {2'b00, db_sq[24:0]};
    wire        de2_ovf = (de2_sum[26:24] != 3'd0);
    wire [23:0] de2_sat = de2_ovf ? 24'hFFFFFF : de2_sum[23:0];

    // Out-of-gamut indicator: negative/overflowed XYZ, normalized overflow, L* outside [0, 100],
    // chroma saturation, or Delta-E^2 saturation
    wire oog_c = x_neg || y_neg || z_neg ||
                 x_ovf || y_ovf || z_ovf ||
                 tx_ovf || ty_ovf || tz_ovf ||
                 (l_raw < 12'sd0) || (l_raw > 12'sd400) ||
                 a_hi || a_lo || b_hi || b_lo || de2_ovf;

    // -------------------------------------------------------------------------
    // Output registers
    // -------------------------------------------------------------------------
    always @(posedge clk) begin
        if (rst) begin
            out_valid    <= 1'b0;
            l_out        <= 12'sd0;
            a_out        <= 12'sd0;
            b_out        <= 12'sd0;
            delta_e2_out <= 24'd0;
            out_of_gamut <= 1'b0;
        end else begin
            out_valid    <= valid_r;
            l_out        <= l_sat;
            a_out        <= a_sat;
            b_out        <= b_sat;
            delta_e2_out <= de2_sat;
            out_of_gamut <= oog_c;
        end
    end
endmodule
