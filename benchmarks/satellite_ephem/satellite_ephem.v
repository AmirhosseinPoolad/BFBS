// satellite_ephem.v
// GNSS/GPS Broadcast Ephemeris Keplerian Orbital Anomaly & Harmonic Perturbation Solver
//
// Pure Verilog-2005, single combinational stage between input/config registers and
// output registers. Solves Kepler's equation M = E - e*sin(E) via 2 unrolled
// Newton-Raphson iterations with 5th/4th-order Taylor sin/cos polynomials and
// 12-step combinational restoring dividers, then applies 2nd-harmonic ephemeris
// perturbations (Cus, Cuc, Crs, Crc) and projects to 2D orbital-plane coordinates
// (x_orb, y_orb) = (r*cos(u), r*sin(u)).
//
// Fixed-point formats:
//   mean_anom, omega, cus, cuc, crs, crc, ecc_anom, kepler_res : signed Q1.8 (10-bit)
//   ecc                                                        : unsigned Q0.8 (8-bit, 0..192)
//   a_scale                                                    : unsigned Q2.8 (10-bit)
//   rad_out, x_orb, y_orb                                      : signed Q3.8 (12-bit)

module taylor_sincos (
    input  wire signed [9:0] x,
    output wire signed [9:0] sin_x,
    output wire signed [9:0] cos_x
);
    // 4 true variable-variable multipliers: x^2, x^3, x^4, x^5 in Q*.8
    wire signed [19:0] x2_p = x * x;
    wire signed [11:0] x2   = x2_p[19:8];

    wire signed [21:0] x3_p = x2 * x;
    wire signed [12:0] x3   = x3_p[20:8];

    wire signed [23:0] x4_p = x2 * x2;
    wire signed [13:0] x4   = x4_p[21:8];

    wire signed [24:0] x5_p = x3 * x2;
    wire signed [14:0] x5   = x5_p[22:8];

    // Constant-coefficient scaling via shift-and-add (zero extra DSP/$mul):
    //   1/6   ~= 683 / 4096   (683 = 5 * 17 * 8 + 3)
    //   1/24  ~= 683 / 16384
    //   1/120 ~= 273 / 32768  (273 = 256 + 16 + 1)
    wire signed [25:0] x3_e    = {{13{x3[12]}}, x3};
    wire signed [25:0] x3_x5   = (x3_e <<< 2) + x3_e;
    wire signed [25:0] x3_x85  = (x3_x5 <<< 4) + x3_x5;
    wire signed [25:0] x3_x683 = (x3_x85 <<< 3) + (x3_e <<< 1) + x3_e;
    wire signed [13:0] x3_div6 = x3_x683[25:12];

    wire signed [25:0] x5_e     = {{11{x5[14]}}, x5};
    wire signed [25:0] x5_x273  = (x5_e <<< 8) + (x5_e <<< 4) + x5_e;
    wire signed [13:0] x5_div120 = {{3{x5_x273[25]}}, x5_x273[25:15]};

    wire signed [25:0] x4_e     = {{12{x4[13]}}, x4};
    wire signed [25:0] x4_x5    = (x4_e <<< 2) + x4_e;
    wire signed [25:0] x4_x85   = (x4_x5 <<< 4) + x4_x5;
    wire signed [25:0] x4_x683  = (x4_x85 <<< 3) + (x4_e <<< 1) + x4_e;
    wire signed [13:0] x4_div24 = {{2{x4_x683[25]}}, x4_x683[25:14]};

    wire signed [13:0] x2_div2  = {{3{x2[11]}}, x2[11:1]};

    wire signed [13:0] sin_raw = {{4{x[9]}}, x} - x3_div6 + x5_div120;
    wire signed [13:0] cos_raw = 14'sd256 - x2_div2 + x4_div24;

    assign sin_x = (sin_raw > 14'sd256)  ? 10'sd256  :
                   (sin_raw < -14'sd256) ? -10'sd256 : sin_raw[9:0];
    assign cos_x = (cos_raw > 14'sd256)  ? 10'sd256  :
                   (cos_raw < -14'sd256) ? -10'sd256 : cos_raw[9:0];
endmodule


module restoring_div12 (
    input  wire [17:0] num,
    input  wire [9:0]  den,
    output wire [11:0] quot
);
    wire ovf = ({4'd0, num[17:12]} >= den);
    wire [10:0] rem [0:12];
    wire [11:0] q_raw;

    assign rem[0] = {5'd0, num[17:12]};

    genvar i;
    generate
        for (i = 0; i < 12; i = i + 1) begin : g_step
            localparam integer BIT = 11 - i;
            wire [10:0] rem_shift = {rem[i][9:0], num[BIT]};
            wire [11:0] trial     = {1'b0, rem_shift} - {2'b00, den};
            assign q_raw[BIT]     = ~trial[11];
            assign rem[i+1]       = trial[11] ? rem_shift : trial[10:0];
        end
    endgenerate

    assign quot = ovf ? 12'd4095 : q_raw;
endmodule


module satellite_ephem (
    input  wire               clk,
    input  wire               rst,

    // Ephemeris parameter loader
    input  wire               cfg_we,
    input  wire [2:0]         cfg_sel,
    input  wire [9:0]         cfg_data,

    // Mean anomaly input
    input  wire               in_valid,
    input  wire signed [9:0]  mean_anom,

    // Converged Keplerian & orbital-plane outputs
    output reg                out_valid,
    output reg  signed [9:0]  ecc_anom,
    output reg  signed [11:0] rad_out,
    output reg  signed [11:0] x_orb,
    output reg  signed [11:0] y_orb,
    output reg  signed [9:0]  kepler_res
);
    // Ephemeris configuration registers
    reg        [7:0] reg_ecc;
    reg        [9:0] reg_a_scale;
    reg signed [9:0] reg_omega;
    reg signed [9:0] reg_cus;
    reg signed [9:0] reg_cuc;
    reg signed [9:0] reg_crs;
    reg signed [9:0] reg_crc;

    // Input pipeline registers
    reg              reg_in_valid;
    reg signed [9:0] reg_mean_anom;

    always @(posedge clk) begin
        if (rst) begin
            reg_ecc       <= 8'd0;
            reg_a_scale   <= 10'd256;
            reg_omega     <= 10'sd0;
            reg_cus       <= 10'sd0;
            reg_cuc       <= 10'sd0;
            reg_crs       <= 10'sd0;
            reg_crc       <= 10'sd0;
            reg_in_valid  <= 1'b0;
            reg_mean_anom <= 10'sd0;
        end else begin
            if (cfg_we) begin
                case (cfg_sel)
                    3'd0: reg_ecc     <= cfg_data[7:0];
                    3'd1: reg_a_scale <= cfg_data[9:0];
                    3'd2: reg_omega   <= cfg_data[9:0];
                    3'd3: reg_cus     <= cfg_data[9:0];
                    3'd4: reg_cuc     <= cfg_data[9:0];
                    3'd5: reg_crs     <= cfg_data[9:0];
                    3'd6: reg_crc     <= cfg_data[9:0];
                    default: ;
                endcase
            end
            reg_in_valid  <= in_valid;
            reg_mean_anom <= mean_anom;
        end
    end

    // Explicit signed views of unsigned parameters
    wire signed [8:0]  ecc_s     = $signed({1'b0, reg_ecc});
    wire signed [10:0] a_scale_s = $signed({1'b0, reg_a_scale});

    // Saturation helpers
    function signed [9:0] sat10;
        input signed [13:0] val;
        begin
            if (val > 14'sd511)
                sat10 = 10'sd511;
            else if (val < -14'sd512)
                sat10 = -10'sd512;
            else
                sat10 = val[9:0];
        end
    endfunction

    function signed [11:0] sat12;
        input signed [15:0] val;
        begin
            if (val > 16'sd2047)
                sat12 = 12'sd2047;
            else if (val < -16'sd2048)
                sat12 = -12'sd2048;
            else
                sat12 = val[11:0];
        end
    endfunction

    // =========================================================================
    // Newton-Raphson Iteration 1 (E0 = M)
    // =========================================================================
    wire signed [9:0] e0 = reg_mean_anom;
    wire signed [9:0] s0, c0;
    taylor_sincos u_sc0 (
        .x     (e0),
        .sin_x (s0),
        .cos_x (c0)
    );

    wire signed [18:0] es0_p  = ecc_s * s0;
    wire signed [10:0] es0    = es0_p[18:8];
    wire signed [18:0] ec0_p  = ecc_s * c0;
    wire signed [10:0] ec0    = ec0_p[18:8];

    // f0 = E0 - e*sin(E0) - M = -e*sin(E0) (keep full form for generality)
    wire signed [11:0] f0     = {{2{e0[9]}}, e0} - {{1{es0[10]}}, es0} - {{2{reg_mean_anom[9]}}, reg_mean_anom};
    wire signed [11:0] df0    = 12'sd256 - {{1{ec0[10]}}, ec0};

    wire               f0_neg = f0[11];
    wire        [11:0] f0_mag = f0_neg ? (~f0 + 12'd1) : f0;
    wire        [9:0]  f0_abs = (|f0_mag[11:10]) ? 10'd1023 : f0_mag[9:0];
    wire        [9:0]  df0_s  = (df0 < 12'sd16) ? 10'd16 : df0[9:0];

    wire        [11:0] step0;
    restoring_div12 u_div0 (
        .num  ({f0_abs, 8'd0}),
        .den  (df0_s),
        .quot (step0)
    );

    wire signed [13:0] step0_s = $signed({2'b00, step0});
    wire signed [13:0] e1_raw  = f0_neg ? ({{4{e0[9]}}, e0} + step0_s)
                                        : ({{4{e0[9]}}, e0} - step0_s);
    wire signed [9:0]  e1      = sat10(e1_raw);

    // =========================================================================
    // Newton-Raphson Iteration 2 (from E1)
    // =========================================================================
    wire signed [9:0] s1, c1;
    taylor_sincos u_sc1 (
        .x     (e1),
        .sin_x (s1),
        .cos_x (c1)
    );

    wire signed [18:0] es1_p  = ecc_s * s1;
    wire signed [10:0] es1    = es1_p[18:8];
    wire signed [18:0] ec1_p  = ecc_s * c1;
    wire signed [10:0] ec1    = ec1_p[18:8];

    wire signed [11:0] f1     = {{2{e1[9]}}, e1} - {{1{es1[10]}}, es1} - {{2{reg_mean_anom[9]}}, reg_mean_anom};
    wire signed [11:0] df1    = 12'sd256 - {{1{ec1[10]}}, ec1};

    wire               f1_neg = f1[11];
    wire        [11:0] f1_mag = f1_neg ? (~f1 + 12'd1) : f1;
    wire        [9:0]  f1_abs = (|f1_mag[11:10]) ? 10'd1023 : f1_mag[9:0];
    wire        [9:0]  df1_s  = (df1 < 12'sd16) ? 10'd16 : df1[9:0];

    wire        [11:0] step1;
    restoring_div12 u_div1 (
        .num  ({f1_abs, 8'd0}),
        .den  (df1_s),
        .quot (step1)
    );

    wire signed [13:0] step1_s = $signed({2'b00, step1});
    wire signed [13:0] e2_raw  = f1_neg ? ({{4{e1[9]}}, e1} + step1_s)
                                        : ({{4{e1[9]}}, e1} - step1_s);
    wire signed [9:0]  e2      = sat10(e2_raw);

    // =========================================================================
    // Post-convergence residual, harmonic perturbations & orbital plane (x, y)
    // =========================================================================
    wire signed [9:0] s2, c2;
    taylor_sincos u_sc2 (
        .x     (e2),
        .sin_x (s2),
        .cos_x (c2)
    );

    wire signed [18:0] es2_p = ecc_s * s2;
    wire signed [10:0] es2   = es2_p[18:8];
    wire signed [18:0] ec2_p = ecc_s * c2;
    wire signed [10:0] ec2   = ec2_p[18:8];

    wire signed [11:0] f2_raw     = {{2{e2[9]}}, e2} - {{1{es2[10]}}, es2} - {{2{reg_mean_anom[9]}}, reg_mean_anom};
    wire signed [9:0]  k_res_next = sat10({{2{f2_raw[11]}}, f2_raw});

    // Argument of latitude before perturbation: phi = sat10(E2 + omega)
    wire signed [13:0] phi_raw = {{4{e2[9]}}, e2} + {{4{reg_omega[9]}}, reg_omega};
    wire signed [9:0]  phi     = sat10(phi_raw);

    wire signed [9:0] sp, cp;
    taylor_sincos u_scp (
        .x     (phi),
        .sin_x (sp),
        .cos_x (cp)
    );

    // Double-angle identities: sin(2*phi) = 2*sp*cp, cos(2*phi) = cp^2 - sp^2
    wire signed [19:0] sin2p_p   = sp * cp;
    wire signed [12:0] sin2p_raw = sin2p_p[19:7];
    wire signed [9:0]  sin2p     = (sin2p_raw > 13'sd256)  ? 10'sd256  :
                                   (sin2p_raw < -13'sd256) ? -10'sd256 : sin2p_raw[9:0];

    wire signed [19:0] cp2_p     = cp * cp;
    wire signed [19:0] sp2_p     = sp * sp;
    wire signed [20:0] cos2p_d   = {cp2_p[19], cp2_p} - {sp2_p[19], sp2_p};
    wire signed [12:0] cos2p_raw = cos2p_d[20:8];
    wire signed [9:0]  cos2p     = (cos2p_raw > 13'sd256)  ? 10'sd256  :
                                   (cos2p_raw < -13'sd256) ? -10'sd256 : cos2p_raw[9:0];

    // Harmonic corrections du, dr
    wire signed [19:0] du_s_p = reg_cus * sin2p;
    wire signed [19:0] du_c_p = reg_cuc * cos2p;
    wire signed [20:0] du_sum = {du_s_p[19], du_s_p} + {du_c_p[19], du_c_p};
    wire signed [12:0] du     = du_sum[20:8];

    wire signed [19:0] dr_s_p = reg_crs * sin2p;
    wire signed [19:0] dr_c_p = reg_crc * cos2p;
    wire signed [20:0] dr_sum = {dr_s_p[19], dr_s_p} + {dr_c_p[19], dr_c_p};
    wire signed [12:0] dr     = dr_sum[20:8];

    // Orbital radius r = a*(1 - e*cos(E2)) + dr
    wire signed [11:0] one_minus_ec2 = 12'sd256 - {{1{ec2[10]}}, ec2};
    wire signed [22:0] r0_p          = a_scale_s * one_minus_ec2;
    wire signed [14:0] r0            = r0_p[22:8];
    wire signed [15:0] r_raw         = {r0[14], r0} + {{3{dr[12]}}, dr};
    wire signed [11:0] r_next        = sat12(r_raw);

    // Corrected argument of latitude u = sat10(phi + du)
    wire signed [13:0] u_raw = {{4{phi[9]}}, phi} + {du[12], du};
    wire signed [9:0]  u     = sat10(u_raw);

    wire signed [9:0] su, cu;
    taylor_sincos u_scu (
        .x     (u),
        .sin_x (su),
        .cos_x (cu)
    );

    // 2D orbital-plane coordinates (x_orb, y_orb) = (r*cos(u), r*sin(u))
    wire signed [21:0] x_orb_p    = r_next * cu;
    wire signed [21:0] y_orb_p    = r_next * su;
    wire signed [11:0] x_orb_next = sat12({{2{x_orb_p[21]}}, x_orb_p[21:8]});
    wire signed [11:0] y_orb_next = sat12({{2{y_orb_p[21]}}, y_orb_p[21:8]});

    // Output registers
    always @(posedge clk) begin
        if (rst) begin
            out_valid  <= 1'b0;
            ecc_anom   <= 10'sd0;
            rad_out    <= 12'sd0;
            x_orb      <= 12'sd0;
            y_orb      <= 12'sd0;
            kepler_res <= 10'sd0;
        end else begin
            out_valid  <= reg_in_valid;
            ecc_anom   <= e2;
            rad_out    <= r_next;
            x_orb      <= x_orb_next;
            y_orb      <= y_orb_next;
            kepler_res <= k_res_next;
        end
    end
endmodule
