// CIE 1976 sRGB/XYZ to L*a*b* Perceptual Color-Space & Delta-E^2 Converter
//
// 2-stage pipelined datapath (1 pixel/cycle throughput, 3-cycle latency) with
// IEC 61966-2-1 sRGB EOTF linearization LUT (bypassable via cfg 0xF), programmable
// Q1.10 3x3 color-adaptation matrix, Q2.10 white-point normalization, piecewise
// linear + Newton-Raphson cube-root transfer, and Delta-E^2 computation.
//
// Fixed-point formats:
//   - Input pixels r_in, g_in, b_in : unsigned 8-bit [0..255] (sRGB or linear)
//   - Linearized RGB                : unsigned 11-bit Q1.10 [0..1024] (1024 == 1.0)
//   - 3x3 matrix m00..m22           : signed 12-bit Q1.10 (1024 == +1.0, [-2.0, +1.999])
//   - Tristimulus X, Y, Z           : unsigned 12-bit Q2.10 (1024 == 1.0, [0, 4095])
//   - White-point reciprocals       : unsigned 12-bit Q2.10 (1024 == 1.0, [0, 3.999])
//   - Normalized t_x, t_y, t_z      : unsigned 12-bit Q2.10 (1024 == 1.0, [0, 4095])
//   - Cube-root transfer f(t)       : unsigned 11-bit Q1.10 (1024 == 1.0, CIE 1976)
//   - Output l_out, a_out, b_out    : signed 12-bit Q9.2 (4 == 1.0 CIE unit)
//   - Output delta_e2_out           : unsigned 24-bit Q18.4 (16 == 1.0 Delta-E^2)
//
// Host configuration bus (cfg_we, cfg_addr[3:0], cfg_data[15:0]):
//   0x0..0x8 : m00..m22 (row-major, signed cfg_data[11:0], reset to D65 sRGB->XYZ)
//   0x9..0xB : inv_wp0..inv_wp2 (unsigned cfg_data[11:0], reset to D65 reciprocals)
//   0xC..0xE : l_ref, a_ref, b_ref (signed cfg_data[11:0], reset to 0)
//   0xF      : cfg_data[0] = srgb_en (1 = IEC 61966-2-1 EOTF enabled, 0 = linear)

module srgb_eotf_lut (
    input  wire [7:0]  srgb_in,
    output reg  [10:0] lin_out
);
    always @(*) begin
        case (srgb_in)
            8'd  0: lin_out = 11'd0;
            8'd  1: lin_out = 11'd0;
            8'd  2: lin_out = 11'd1;
            8'd  3: lin_out = 11'd1;
            8'd  4: lin_out = 11'd1;
            8'd  5: lin_out = 11'd2;
            8'd  6: lin_out = 11'd2;
            8'd  7: lin_out = 11'd2;
            8'd  8: lin_out = 11'd2;
            8'd  9: lin_out = 11'd3;
            8'd 10: lin_out = 11'd3;
            8'd 11: lin_out = 11'd3;
            8'd 12: lin_out = 11'd4;
            8'd 13: lin_out = 11'd4;
            8'd 14: lin_out = 11'd4;
            8'd 15: lin_out = 11'd5;
            8'd 16: lin_out = 11'd5;
            8'd 17: lin_out = 11'd6;
            8'd 18: lin_out = 11'd6;
            8'd 19: lin_out = 11'd7;
            8'd 20: lin_out = 11'd7;
            8'd 21: lin_out = 11'd8;
            8'd 22: lin_out = 11'd8;
            8'd 23: lin_out = 11'd9;
            8'd 24: lin_out = 11'd9;
            8'd 25: lin_out = 11'd10;
            8'd 26: lin_out = 11'd11;
            8'd 27: lin_out = 11'd11;
            8'd 28: lin_out = 11'd12;
            8'd 29: lin_out = 11'd13;
            8'd 30: lin_out = 11'd13;
            8'd 31: lin_out = 11'd14;
            8'd 32: lin_out = 11'd15;
            8'd 33: lin_out = 11'd16;
            8'd 34: lin_out = 11'd16;
            8'd 35: lin_out = 11'd17;
            8'd 36: lin_out = 11'd18;
            8'd 37: lin_out = 11'd19;
            8'd 38: lin_out = 11'd20;
            8'd 39: lin_out = 11'd21;
            8'd 40: lin_out = 11'd22;
            8'd 41: lin_out = 11'd23;
            8'd 42: lin_out = 11'd24;
            8'd 43: lin_out = 11'd25;
            8'd 44: lin_out = 11'd26;
            8'd 45: lin_out = 11'd27;
            8'd 46: lin_out = 11'd28;
            8'd 47: lin_out = 11'd29;
            8'd 48: lin_out = 11'd30;
            8'd 49: lin_out = 11'd31;
            8'd 50: lin_out = 11'd33;
            8'd 51: lin_out = 11'd34;
            8'd 52: lin_out = 11'd35;
            8'd 53: lin_out = 11'd36;
            8'd 54: lin_out = 11'd38;
            8'd 55: lin_out = 11'd39;
            8'd 56: lin_out = 11'd40;
            8'd 57: lin_out = 11'd42;
            8'd 58: lin_out = 11'd43;
            8'd 59: lin_out = 11'd45;
            8'd 60: lin_out = 11'd46;
            8'd 61: lin_out = 11'd48;
            8'd 62: lin_out = 11'd49;
            8'd 63: lin_out = 11'd51;
            8'd 64: lin_out = 11'd52;
            8'd 65: lin_out = 11'd54;
            8'd 66: lin_out = 11'd56;
            8'd 67: lin_out = 11'd57;
            8'd 68: lin_out = 11'd59;
            8'd 69: lin_out = 11'd61;
            8'd 70: lin_out = 11'd63;
            8'd 71: lin_out = 11'd65;
            8'd 72: lin_out = 11'd66;
            8'd 73: lin_out = 11'd68;
            8'd 74: lin_out = 11'd70;
            8'd 75: lin_out = 11'd72;
            8'd 76: lin_out = 11'd74;
            8'd 77: lin_out = 11'd76;
            8'd 78: lin_out = 11'd78;
            8'd 79: lin_out = 11'd80;
            8'd 80: lin_out = 11'd82;
            8'd 81: lin_out = 11'd84;
            8'd 82: lin_out = 11'd86;
            8'd 83: lin_out = 11'd89;
            8'd 84: lin_out = 11'd91;
            8'd 85: lin_out = 11'd93;
            8'd 86: lin_out = 11'd95;
            8'd 87: lin_out = 11'd98;
            8'd 88: lin_out = 11'd100;
            8'd 89: lin_out = 11'd102;
            8'd 90: lin_out = 11'd105;
            8'd 91: lin_out = 11'd107;
            8'd 92: lin_out = 11'd110;
            8'd 93: lin_out = 11'd112;
            8'd 94: lin_out = 11'd115;
            8'd 95: lin_out = 11'd117;
            8'd 96: lin_out = 11'd120;
            8'd 97: lin_out = 11'd122;
            8'd 98: lin_out = 11'd125;
            8'd 99: lin_out = 11'd128;
            8'd100: lin_out = 11'd130;
            8'd101: lin_out = 11'd133;
            8'd102: lin_out = 11'd136;
            8'd103: lin_out = 11'd139;
            8'd104: lin_out = 11'd142;
            8'd105: lin_out = 11'd145;
            8'd106: lin_out = 11'd148;
            8'd107: lin_out = 11'd151;
            8'd108: lin_out = 11'd154;
            8'd109: lin_out = 11'd157;
            8'd110: lin_out = 11'd160;
            8'd111: lin_out = 11'd163;
            8'd112: lin_out = 11'd166;
            8'd113: lin_out = 11'd169;
            8'd114: lin_out = 11'd172;
            8'd115: lin_out = 11'd176;
            8'd116: lin_out = 11'd179;
            8'd117: lin_out = 11'd182;
            8'd118: lin_out = 11'd186;
            8'd119: lin_out = 11'd189;
            8'd120: lin_out = 11'd192;
            8'd121: lin_out = 11'd196;
            8'd122: lin_out = 11'd199;
            8'd123: lin_out = 11'd203;
            8'd124: lin_out = 11'd206;
            8'd125: lin_out = 11'd210;
            8'd126: lin_out = 11'd214;
            8'd127: lin_out = 11'd217;
            8'd128: lin_out = 11'd221;
            8'd129: lin_out = 11'd225;
            8'd130: lin_out = 11'd229;
            8'd131: lin_out = 11'd232;
            8'd132: lin_out = 11'd236;
            8'd133: lin_out = 11'd240;
            8'd134: lin_out = 11'd244;
            8'd135: lin_out = 11'd248;
            8'd136: lin_out = 11'd252;
            8'd137: lin_out = 11'd256;
            8'd138: lin_out = 11'd260;
            8'd139: lin_out = 11'd264;
            8'd140: lin_out = 11'd269;
            8'd141: lin_out = 11'd273;
            8'd142: lin_out = 11'd277;
            8'd143: lin_out = 11'd281;
            8'd144: lin_out = 11'd286;
            8'd145: lin_out = 11'd290;
            8'd146: lin_out = 11'd294;
            8'd147: lin_out = 11'd299;
            8'd148: lin_out = 11'd303;
            8'd149: lin_out = 11'd308;
            8'd150: lin_out = 11'd312;
            8'd151: lin_out = 11'd317;
            8'd152: lin_out = 11'd322;
            8'd153: lin_out = 11'd326;
            8'd154: lin_out = 11'd331;
            8'd155: lin_out = 11'd336;
            8'd156: lin_out = 11'd340;
            8'd157: lin_out = 11'd345;
            8'd158: lin_out = 11'd350;
            8'd159: lin_out = 11'd355;
            8'd160: lin_out = 11'd360;
            8'd161: lin_out = 11'd365;
            8'd162: lin_out = 11'd370;
            8'd163: lin_out = 11'd375;
            8'd164: lin_out = 11'd380;
            8'd165: lin_out = 11'd385;
            8'd166: lin_out = 11'd390;
            8'd167: lin_out = 11'd396;
            8'd168: lin_out = 11'd401;
            8'd169: lin_out = 11'd406;
            8'd170: lin_out = 11'd412;
            8'd171: lin_out = 11'd417;
            8'd172: lin_out = 11'd422;
            8'd173: lin_out = 11'd428;
            8'd174: lin_out = 11'd433;
            8'd175: lin_out = 11'd439;
            8'd176: lin_out = 11'd445;
            8'd177: lin_out = 11'd450;
            8'd178: lin_out = 11'd456;
            8'd179: lin_out = 11'd462;
            8'd180: lin_out = 11'd467;
            8'd181: lin_out = 11'd473;
            8'd182: lin_out = 11'd479;
            8'd183: lin_out = 11'd485;
            8'd184: lin_out = 11'd491;
            8'd185: lin_out = 11'd497;
            8'd186: lin_out = 11'd503;
            8'd187: lin_out = 11'd509;
            8'd188: lin_out = 11'd515;
            8'd189: lin_out = 11'd521;
            8'd190: lin_out = 11'd527;
            8'd191: lin_out = 11'd533;
            8'd192: lin_out = 11'd540;
            8'd193: lin_out = 11'd546;
            8'd194: lin_out = 11'd552;
            8'd195: lin_out = 11'd559;
            8'd196: lin_out = 11'd565;
            8'd197: lin_out = 11'd572;
            8'd198: lin_out = 11'd578;
            8'd199: lin_out = 11'd585;
            8'd200: lin_out = 11'd591;
            8'd201: lin_out = 11'd598;
            8'd202: lin_out = 11'd605;
            8'd203: lin_out = 11'd612;
            8'd204: lin_out = 11'd618;
            8'd205: lin_out = 11'd625;
            8'd206: lin_out = 11'd632;
            8'd207: lin_out = 11'd639;
            8'd208: lin_out = 11'd646;
            8'd209: lin_out = 11'd653;
            8'd210: lin_out = 11'd660;
            8'd211: lin_out = 11'd667;
            8'd212: lin_out = 11'd674;
            8'd213: lin_out = 11'd681;
            8'd214: lin_out = 11'd689;
            8'd215: lin_out = 11'd696;
            8'd216: lin_out = 11'd703;
            8'd217: lin_out = 11'd711;
            8'd218: lin_out = 11'd718;
            8'd219: lin_out = 11'd725;
            8'd220: lin_out = 11'd733;
            8'd221: lin_out = 11'd740;
            8'd222: lin_out = 11'd748;
            8'd223: lin_out = 11'd756;
            8'd224: lin_out = 11'd763;
            8'd225: lin_out = 11'd771;
            8'd226: lin_out = 11'd779;
            8'd227: lin_out = 11'd787;
            8'd228: lin_out = 11'd794;
            8'd229: lin_out = 11'd802;
            8'd230: lin_out = 11'd810;
            8'd231: lin_out = 11'd818;
            8'd232: lin_out = 11'd826;
            8'd233: lin_out = 11'd834;
            8'd234: lin_out = 11'd843;
            8'd235: lin_out = 11'd851;
            8'd236: lin_out = 11'd859;
            8'd237: lin_out = 11'd867;
            8'd238: lin_out = 11'd876;
            8'd239: lin_out = 11'd884;
            8'd240: lin_out = 11'd892;
            8'd241: lin_out = 11'd901;
            8'd242: lin_out = 11'd909;
            8'd243: lin_out = 11'd918;
            8'd244: lin_out = 11'd926;
            8'd245: lin_out = 11'd935;
            8'd246: lin_out = 11'd944;
            8'd247: lin_out = 11'd952;
            8'd248: lin_out = 11'd961;
            8'd249: lin_out = 11'd970;
            8'd250: lin_out = 11'd979;
            8'd251: lin_out = 11'd988;
            8'd252: lin_out = 11'd997;
            8'd253: lin_out = 11'd1006;
            8'd254: lin_out = 11'd1015;
            8'd255: lin_out = 11'd1024;
            default: lin_out = 11'd0;
        endcase
    end
endmodule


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

    wire [3:0]  lshift = 4'd11 - msb;
    wire [11:0] t_norm = t_in << lshift;
    wire [9:0]  t_m    = t_norm[11:2];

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

    wire [15:0] y0_sq     = y0_m * y0_m;
    wire [15:0] y0_sq_rnd = y0_sq + 16'd64;
    wire [7:0]  denom     = y0_sq_rnd[14:7];

    wire [W_NUM-1:0]     num = {t_m, {SHIFT_NUM{1'b0}}};
    wire [7:0]           rem [0:DIV_STEPS];
    wire [DIV_STEPS-1:0] q_m;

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

    wire [DIV_STEPS:0] q_m_rnd = {1'b0, q_m} + {{DIV_STEPS{1'b0}}, 1'b1};
    wire [10:0]        q_m_q10 = q_m_rnd[DIV_STEPS-1 : DIV_STEPS-11];
    wire [11:0]        nr_sum  = {y0_m, 4'd0} + {1'b0, q_m_q10};

    wire [12:0] div3_t1 = {1'b0, nr_sum} + {3'd0, nr_sum[11:2]};
    wire [12:0] div3_t2 = div3_t1 + {4'd0, div3_t1[12:4]};
    wire [12:0] div3_t3 = div3_t2 + {8'd0, div3_t2[12:8]} + 13'd2;
    wire [10:0] y1_m    = div3_t3[12:2];

    reg [9:0] exp_scale;
    reg [1:0] exp_rsh;
    always @(*) begin
        case (msb)
            4'd11: begin exp_scale = 10'd645; exp_rsh = 2'd0; end
            4'd10: begin exp_scale = 10'd512; exp_rsh = 2'd0; end
            4'd9:  begin exp_scale = 10'd813; exp_rsh = 2'd1; end
            4'd8:  begin exp_scale = 10'd645; exp_rsh = 2'd1; end
            4'd7:  begin exp_scale = 10'd512; exp_rsh = 2'd1; end
            4'd6:  begin exp_scale = 10'd813; exp_rsh = 2'd2; end
            4'd5:  begin exp_scale = 10'd645; exp_rsh = 2'd2; end
            4'd4:  begin exp_scale = 10'd512; exp_rsh = 2'd2; end
            default: begin exp_scale = 10'd813; exp_rsh = 2'd3; end
        endcase
    end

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
    // Programmable configuration registers (reset to D65 sRGB -> XYZ, Q1.10)
    reg signed [11:0] m00, m01, m02;
    reg signed [11:0] m10, m11, m12;
    reg signed [11:0] m20, m21, m22;
    reg        [11:0] inv_wp0, inv_wp1, inv_wp2;
    reg signed [11:0] l_ref, a_ref, b_ref;
    reg               srgb_en;

    // Input registers (Stage 0)
    reg               valid_s0;
    reg        [7:0]  r_s0, g_s0, b_s0;

    // Stage 1: sRGB EOTF -> 3x3 Q1.10 matrix -> Q2.10 white-point normalization
    wire [10:0] r_eotf, g_eotf, b_eotf;
    srgb_eotf_lut u_eotf_r (.srgb_in(r_s0), .lin_out(r_eotf));
    srgb_eotf_lut u_eotf_g (.srgb_in(g_s0), .lin_out(g_eotf));
    srgb_eotf_lut u_eotf_b (.srgb_in(b_s0), .lin_out(b_eotf));

    wire [10:0] r_lin = srgb_en ? r_eotf : {1'b0, r_s0, 2'b00};
    wire [10:0] g_lin = srgb_en ? g_eotf : {1'b0, g_s0, 2'b00};
    wire [10:0] b_lin = srgb_en ? b_eotf : {1'b0, b_s0, 2'b00};

    wire signed [11:0] r_s = $signed({1'b0, r_lin});
    wire signed [11:0] g_s = $signed({1'b0, g_lin});
    wire signed [11:0] b_s = $signed({1'b0, b_lin});

    wire signed [23:0] p00 = r_s * m00;
    wire signed [23:0] p01 = g_s * m01;
    wire signed [23:0] p02 = b_s * m02;

    wire signed [23:0] p10 = r_s * m10;
    wire signed [23:0] p11 = g_s * m11;
    wire signed [23:0] p12 = b_s * m12;

    wire signed [23:0] p20 = r_s * m20;
    wire signed [23:0] p21 = g_s * m21;
    wire signed [23:0] p22 = b_s * m22;

    wire signed [25:0] x_acc = $signed({{2{p00[23]}}, p00}) + $signed({{2{p01[23]}}, p01}) + $signed({{2{p02[23]}}, p02}) + 26'sd512;
    wire signed [25:0] y_acc = $signed({{2{p10[23]}}, p10}) + $signed({{2{p11[23]}}, p11}) + $signed({{2{p12[23]}}, p12}) + 26'sd512;
    wire signed [25:0] z_acc = $signed({{2{p20[23]}}, p20}) + $signed({{2{p21[23]}}, p21}) + $signed({{2{p22[23]}}, p22}) + 26'sd512;

    wire signed [15:0] x_sh = x_acc[25:10];
    wire signed [15:0] y_sh = y_acc[25:10];
    wire signed [15:0] z_sh = z_acc[25:10];

    wire x_neg = x_sh[15];
    wire y_neg = y_sh[15];
    wire z_neg = z_sh[15];

    wire x_ovf = (~x_neg) && (|x_sh[14:12]);
    wire y_ovf = (~y_neg) && (|y_sh[14:12]);
    wire z_ovf = (~z_neg) && (|z_sh[14:12]);

    wire [11:0] x_u = x_neg ? 12'd0 : (x_ovf ? 12'd4095 : x_sh[11:0]);
    wire [11:0] y_u = y_neg ? 12'd0 : (y_ovf ? 12'd4095 : y_sh[11:0]);
    wire [11:0] z_u = z_neg ? 12'd0 : (z_ovf ? 12'd4095 : z_sh[11:0]);

    wire [23:0] xn_prod = x_u * inv_wp0 + 24'd512;
    wire [23:0] yn_prod = y_u * inv_wp1 + 24'd512;
    wire [23:0] zn_prod = z_u * inv_wp2 + 24'd512;

    wire tx_ovf = (xn_prod[23:22] != 2'd0);
    wire ty_ovf = (yn_prod[23:22] != 2'd0);
    wire tz_ovf = (zn_prod[23:22] != 2'd0);

    wire [11:0] t_x_c = tx_ovf ? 12'd4095 : xn_prod[21:10];
    wire [11:0] t_y_c = ty_ovf ? 12'd4095 : yn_prod[21:10];
    wire [11:0] t_z_c = tz_ovf ? 12'd4095 : zn_prod[21:10];
    wire        oog_s1_c = x_neg || y_neg || z_neg ||
                           x_ovf || y_ovf || z_ovf ||
                           tx_ovf || ty_ovf || tz_ovf;

    // Stage 1 -> Stage 2 pipeline registers
    reg               valid_s1;
    reg        [11:0] t_x_s1, t_y_s1, t_z_s1;
    reg               oog_s1;

    // Stage 2: CIE 1976 cube-root + L*a*b* projection + Delta-E^2
    wire [10:0] f_x, f_y, f_z;
    cie_lab_cbrt #(.DIV_STEPS(DIV_STEPS)) u_cbrt_x (.t_in(t_x_s1), .f_out(f_x));
    cie_lab_cbrt #(.DIV_STEPS(DIV_STEPS)) u_cbrt_y (.t_in(t_y_s1), .f_out(f_y));
    cie_lab_cbrt #(.DIV_STEPS(DIV_STEPS)) u_cbrt_z (.t_in(t_z_s1), .f_out(f_z));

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

    wire signed [12:0] dl = $signed({l_sat[11], l_sat}) - $signed({l_ref[11], l_ref});
    wire signed [12:0] da = $signed({a_sat[11], a_sat}) - $signed({a_ref[11], a_ref});
    wire signed [12:0] db = $signed({b_sat[11], b_sat}) - $signed({b_ref[11], b_ref});

    wire signed [25:0] dl_sq = dl * dl;
    wire signed [25:0] da_sq = da * da;
    wire signed [25:0] db_sq = db * db;

    wire [26:0] de2_sum = {2'b00, dl_sq[24:0]} + {2'b00, da_sq[24:0]} + {2'b00, db_sq[24:0]};
    wire        de2_ovf = (de2_sum[26:24] != 3'd0);
    wire [23:0] de2_sat = de2_ovf ? 24'hFFFFFF : de2_sum[23:0];

    wire oog_c = oog_s1 ||
                 (l_raw < 12'sd0) || (l_raw > 12'sd400) ||
                 a_hi || a_lo || b_hi || b_lo || de2_ovf;

    always @(posedge clk) begin
        if (rst) begin
            // Standard D65 sRGB -> XYZ matrix in Q1.10 (1024 == 1.0)
            m00     <= 12'sd422; m01     <= 12'sd366; m02     <= 12'sd185;
            m10     <= 12'sd218; m11     <= 12'sd732; m12     <= 12'sd74;
            m20     <= 12'sd20;  m21     <= 12'sd122; m22     <= 12'sd973;
            // D65 white-point reciprocals in Q2.10 (1024 == 1.0)
            inv_wp0 <= 12'd1077; inv_wp1 <= 12'd1024; inv_wp2 <= 12'd940;
            l_ref   <= 12'sd0;   a_ref   <= 12'sd0;   b_ref   <= 12'sd0;
            srgb_en <= 1'b1;

            valid_s0     <= 1'b0;
            r_s0         <= 8'd0;
            g_s0         <= 8'd0;
            b_s0         <= 8'd0;

            valid_s1     <= 1'b0;
            t_x_s1       <= 12'd0;
            t_y_s1       <= 12'd0;
            t_z_s1       <= 12'd0;
            oog_s1       <= 1'b0;

            out_valid    <= 1'b0;
            l_out        <= 12'sd0;
            a_out        <= 12'sd0;
            b_out        <= 12'sd0;
            delta_e2_out <= 24'd0;
            out_of_gamut <= 1'b0;
        end else begin
            if (cfg_we) begin
                case (cfg_addr)
                    4'h0: m00     <= $signed(cfg_data[11:0]);
                    4'h1: m01     <= $signed(cfg_data[11:0]);
                    4'h2: m02     <= $signed(cfg_data[11:0]);
                    4'h3: m10     <= $signed(cfg_data[11:0]);
                    4'h4: m11     <= $signed(cfg_data[11:0]);
                    4'h5: m12     <= $signed(cfg_data[11:0]);
                    4'h6: m20     <= $signed(cfg_data[11:0]);
                    4'h7: m21     <= $signed(cfg_data[11:0]);
                    4'h8: m22     <= $signed(cfg_data[11:0]);
                    4'h9: inv_wp0 <= cfg_data[11:0];
                    4'hA: inv_wp1 <= cfg_data[11:0];
                    4'hB: inv_wp2 <= cfg_data[11:0];
                    4'hC: l_ref   <= $signed(cfg_data[11:0]);
                    4'hD: a_ref   <= $signed(cfg_data[11:0]);
                    4'hE: b_ref   <= $signed(cfg_data[11:0]);
                    4'hF: srgb_en <= cfg_data[0];
                    default: ;
                endcase
            end

            valid_s0 <= in_valid;
            r_s0     <= r_in;
            g_s0     <= g_in;
            b_s0     <= b_in;

            valid_s1 <= valid_s0;
            t_x_s1   <= t_x_c;
            t_y_s1   <= t_y_c;
            t_z_s1   <= t_z_c;
            oog_s1   <= oog_s1_c;

            out_valid    <= valid_s1;
            l_out        <= l_sat;
            a_out        <= a_sat;
            b_out        <= b_sat;
            delta_e2_out <= de2_sat;
            out_of_gamut <= oog_c;
        end
    end
endmodule
