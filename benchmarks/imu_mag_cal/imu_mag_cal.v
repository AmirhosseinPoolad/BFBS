// 3-Axis Magnetometer & 3-Axis Accelerometer Calibration Engine
// Performs quadratic temperature-compensated hard-iron/zero-g bias removal,
// 3x3 soft-iron and cross-axis misalignment correction, and calibrated
// magnetic field norm-squared anomaly detection.
//
// Fixed-point format (default FRAC_BITS = 6, Q1.6 where 1.0 = 64):
//   - Raw sensor inputs (mx, my, mz, ax, ay, az), temperature delta (dT),
//     and 36 calibration parameters: signed 8-bit [-128, +127].
//   - Calibrated outputs (cal_mx..cal_az): signed 10-bit [-512, +511].
//   - Magnetic field magnitude-squared (mag_norm2): unsigned 16-bit,
//     computed as (cal_mx^2 + cal_my^2 + cal_mz^2) >> 4.
//
// Calibration datapath (single combinational stage between input and output regs):
//   1. dt2 = sat8((dT * dT) >>> FRAC_BITS)                          (1 mult)
//   2. For each of 6 channels c:
//        drift[c]    = b0[c] + ((b1[c]*dT + b2[c]*dt2 + 32) >>> 6)  (12 mults)
//        unbiased[c] = sat8(raw[c] - drift[c])
//   3. 3x3 calibration matrices:
//        cal_m = sat10((Sm * unbiased_m + 32) >>> 6)                (9 mults)
//        cal_a = sat10((Sa * unbiased_a + 32) >>> 6)                (9 mults)
//   4. Field anomaly detector:
//        mag_norm2    = (cal_mx^2 + cal_my^2 + cal_mz^2) >> 4       (3 mults)
//        anomaly_flag = (mag_norm2 > NORM2_MAX) || (mag_norm2 < NORM2_MIN)
//   Total multipliers: 1 + 12 + 9 + 9 + 3 = 34.

module imu_thermal_ch #(
    parameter FRAC_BITS = 6
) (
    input  wire signed [7:0] raw,
    input  wire signed [7:0] b0,
    input  wire signed [7:0] b1,
    input  wire signed [7:0] b2,
    input  wire signed [7:0] dt,
    input  wire signed [7:0] dt2,
    output wire signed [7:0] unbiased
);
    localparam signed [16:0] ROUND_HALF = (FRAC_BITS > 0) ? (17'sd1 <<< (FRAC_BITS - 1)) : 17'sd0;

    wire signed [15:0] prod1 = b1 * dt;
    wire signed [15:0] prod2 = b2 * dt2;
    wire signed [16:0] poly_sum = $signed({prod1[15], prod1})
                                + $signed({prod2[15], prod2})
                                + ROUND_HALF;
    wire signed [16:0] poly_shifted = poly_sum >>> FRAC_BITS;
    wire signed [10:0] poly_q = $signed(poly_shifted[10:0]);
    wire signed [10:0] drift  = $signed({{3{b0[7]}}, b0}) + poly_q;
    wire signed [10:0] diff   = $signed({{3{raw[7]}}, raw}) - drift;

    assign unbiased = (diff > 11'sd127)  ? 8'sd127 :
                      (diff < -11'sd128) ? 8'sh80  :
                                           $signed(diff[7:0]);
endmodule

module imu_mat3_row #(
    parameter FRAC_BITS = 6
) (
    input  wire signed [7:0] c0,
    input  wire signed [7:0] c1,
    input  wire signed [7:0] c2,
    input  wire signed [7:0] x0,
    input  wire signed [7:0] x1,
    input  wire signed [7:0] x2,
    output wire signed [9:0] y
);
    localparam signed [17:0] ROUND_HALF = (FRAC_BITS > 0) ? (18'sd1 <<< (FRAC_BITS - 1)) : 18'sd0;

    wire signed [15:0] p0 = c0 * x0;
    wire signed [15:0] p1 = c1 * x1;
    wire signed [15:0] p2 = c2 * x2;
    wire signed [17:0] acc = $signed({{2{p0[15]}}, p0})
                           + $signed({{2{p1[15]}}, p1})
                           + $signed({{2{p2[15]}}, p2})
                           + ROUND_HALF;
    wire signed [17:0] scaled = acc >>> FRAC_BITS;
    wire signed [10:0] scaled_q = $signed(scaled[10:0]);

    assign y = (scaled_q > 11'sd511)  ? 10'sd511 :
               (scaled_q < -11'sd512) ? 10'sh200 :
                                        $signed(scaled_q[9:0]);
endmodule

module imu_mag_cal #(
    parameter        FRAC_BITS = 6,
    parameter [15:0] NORM2_MIN = 16'd256,
    parameter [15:0] NORM2_MAX = 16'd4096
) (
    input  wire               clk,
    input  wire               rst,
    // Calibration parameter loader (36 signed 8-bit Q1.6 registers):
    //   0..8:   Sm[0..8]  (3x3 magnetometer soft-iron matrix, row-major)
    //   9..17:  Sa[0..8]  (3x3 accelerometer misalignment matrix, row-major)
    //   18..20: bm0[x,y,z] (magnetometer 0th-order hard-iron bias)
    //   21..23: bm1[x,y,z] (magnetometer 1st-order thermal drift)
    //   24..26: bm2[x,y,z] (magnetometer 2nd-order thermal drift)
    //   27..29: ba0[x,y,z] (accelerometer 0th-order zero-g bias)
    //   30..32: ba1[x,y,z] (accelerometer 1st-order thermal drift)
    //   33..35: ba2[x,y,z] (accelerometer 2nd-order thermal drift)
    input  wire               cfg_we,
    input  wire [5:0]         cfg_addr,
    input  wire [7:0]         cfg_data,
    // Sensor sample input loader:
    //   0=raw_mx, 1=raw_my, 2=raw_mz, 3=raw_ax, 4=raw_ay, 5=raw_az, 6=temp_dt
    input  wire               sample_we,
    input  wire [2:0]         sample_addr,
    input  wire [7:0]         sample_data,
    // Trigger capture of calibrated outputs
    input  wire               eval_en,
    // Output sensor select: 0=magnetometer (cal_m), 1=accelerometer (cal_a)
    input  wire               rd_sensor,
    // Outputs
    output reg                out_valid,
    output wire signed [9:0]  cal_x,
    output wire signed [9:0]  cal_y,
    output wire signed [9:0]  cal_z,
    output reg         [15:0] mag_norm2,
    output reg                anomaly_flag
);
    localparam signed [7:0] ONE_Q = (8'sd1 <<< FRAC_BITS);

    // 36 calibration parameter registers (reset to identity matrices, zero bias)
    reg signed [7:0] sm00, sm01, sm02;
    reg signed [7:0] sm10, sm11, sm12;
    reg signed [7:0] sm20, sm21, sm22;

    reg signed [7:0] sa00, sa01, sa02;
    reg signed [7:0] sa10, sa11, sa12;
    reg signed [7:0] sa20, sa21, sa22;

    reg signed [7:0] bm0_x, bm0_y, bm0_z;
    reg signed [7:0] bm1_x, bm1_y, bm1_z;
    reg signed [7:0] bm2_x, bm2_y, bm2_z;

    reg signed [7:0] ba0_x, ba0_y, ba0_z;
    reg signed [7:0] ba1_x, ba1_y, ba1_z;
    reg signed [7:0] ba2_x, ba2_y, ba2_z;

    always @(posedge clk) begin
        if (rst) begin
            sm00  <= ONE_Q; sm01  <= 8'sd0; sm02  <= 8'sd0;
            sm10  <= 8'sd0; sm11  <= ONE_Q; sm12  <= 8'sd0;
            sm20  <= 8'sd0; sm21  <= 8'sd0; sm22  <= ONE_Q;

            sa00  <= ONE_Q; sa01  <= 8'sd0; sa02  <= 8'sd0;
            sa10  <= 8'sd0; sa11  <= ONE_Q; sa12  <= 8'sd0;
            sa20  <= 8'sd0; sa21  <= 8'sd0; sa22  <= ONE_Q;

            bm0_x <= 8'sd0; bm0_y <= 8'sd0; bm0_z <= 8'sd0;
            bm1_x <= 8'sd0; bm1_y <= 8'sd0; bm1_z <= 8'sd0;
            bm2_x <= 8'sd0; bm2_y <= 8'sd0; bm2_z <= 8'sd0;

            ba0_x <= 8'sd0; ba0_y <= 8'sd0; ba0_z <= 8'sd0;
            ba1_x <= 8'sd0; ba1_y <= 8'sd0; ba1_z <= 8'sd0;
            ba2_x <= 8'sd0; ba2_y <= 8'sd0; ba2_z <= 8'sd0;
        end else if (cfg_we) begin
            case (cfg_addr)
                6'd0:  sm00  <= $signed(cfg_data);
                6'd1:  sm01  <= $signed(cfg_data);
                6'd2:  sm02  <= $signed(cfg_data);
                6'd3:  sm10  <= $signed(cfg_data);
                6'd4:  sm11  <= $signed(cfg_data);
                6'd5:  sm12  <= $signed(cfg_data);
                6'd6:  sm20  <= $signed(cfg_data);
                6'd7:  sm21  <= $signed(cfg_data);
                6'd8:  sm22  <= $signed(cfg_data);

                6'd9:  sa00  <= $signed(cfg_data);
                6'd10: sa01  <= $signed(cfg_data);
                6'd11: sa02  <= $signed(cfg_data);
                6'd12: sa10  <= $signed(cfg_data);
                6'd13: sa11  <= $signed(cfg_data);
                6'd14: sa12  <= $signed(cfg_data);
                6'd15: sa20  <= $signed(cfg_data);
                6'd16: sa21  <= $signed(cfg_data);
                6'd17: sa22  <= $signed(cfg_data);

                6'd18: bm0_x <= $signed(cfg_data);
                6'd19: bm0_y <= $signed(cfg_data);
                6'd20: bm0_z <= $signed(cfg_data);
                6'd21: bm1_x <= $signed(cfg_data);
                6'd22: bm1_y <= $signed(cfg_data);
                6'd23: bm1_z <= $signed(cfg_data);
                6'd24: bm2_x <= $signed(cfg_data);
                6'd25: bm2_y <= $signed(cfg_data);
                6'd26: bm2_z <= $signed(cfg_data);

                6'd27: ba0_x <= $signed(cfg_data);
                6'd28: ba0_y <= $signed(cfg_data);
                6'd29: ba0_z <= $signed(cfg_data);
                6'd30: ba1_x <= $signed(cfg_data);
                6'd31: ba1_y <= $signed(cfg_data);
                6'd32: ba1_z <= $signed(cfg_data);
                6'd33: ba2_x <= $signed(cfg_data);
                6'd34: ba2_y <= $signed(cfg_data);
                6'd35: ba2_z <= $signed(cfg_data);
                default: ;
            endcase
        end
    end

    // Raw sensor and temperature input registers
    reg signed [7:0] raw_mx, raw_my, raw_mz;
    reg signed [7:0] raw_ax, raw_ay, raw_az;
    reg signed [7:0] temp_dt;

    always @(posedge clk) begin
        if (rst) begin
            raw_mx  <= 8'sd0;
            raw_my  <= 8'sd0;
            raw_mz  <= 8'sd0;
            raw_ax  <= 8'sd0;
            raw_ay  <= 8'sd0;
            raw_az  <= 8'sd0;
            temp_dt <= 8'sd0;
        end else if (sample_we) begin
            case (sample_addr)
                3'd0: raw_mx  <= $signed(sample_data);
                3'd1: raw_my  <= $signed(sample_data);
                3'd2: raw_mz  <= $signed(sample_data);
                3'd3: raw_ax  <= $signed(sample_data);
                3'd4: raw_ay  <= $signed(sample_data);
                3'd5: raw_az  <= $signed(sample_data);
                3'd6: temp_dt <= $signed(sample_data);
                default: ;
            endcase
        end
    end

    // Stage 1: Quadratic thermal term dt2 = sat8((dT * dT) >>> FRAC_BITS) (1 mult)
    wire signed [15:0] dt2_prod    = temp_dt * temp_dt;
    wire signed [15:0] dt2_shifted = dt2_prod >>> FRAC_BITS;
    wire signed [7:0]  dt2         = (dt2_shifted > 16'sd127) ? 8'sd127 : $signed(dt2_shifted[7:0]);

    // Stage 1b: Per-channel quadratic thermal drift & hard-iron/zero-g removal (12 mults)
    wire signed [7:0] ub_mx, ub_my, ub_mz;
    wire signed [7:0] ub_ax, ub_ay, ub_az;

    imu_thermal_ch #(.FRAC_BITS(FRAC_BITS)) u_th_mx (
        .raw(raw_mx), .b0(bm0_x), .b1(bm1_x), .b2(bm2_x), .dt(temp_dt), .dt2(dt2), .unbiased(ub_mx)
    );
    imu_thermal_ch #(.FRAC_BITS(FRAC_BITS)) u_th_my (
        .raw(raw_my), .b0(bm0_y), .b1(bm1_y), .b2(bm2_y), .dt(temp_dt), .dt2(dt2), .unbiased(ub_my)
    );
    imu_thermal_ch #(.FRAC_BITS(FRAC_BITS)) u_th_mz (
        .raw(raw_mz), .b0(bm0_z), .b1(bm1_z), .b2(bm2_z), .dt(temp_dt), .dt2(dt2), .unbiased(ub_mz)
    );
    imu_thermal_ch #(.FRAC_BITS(FRAC_BITS)) u_th_ax (
        .raw(raw_ax), .b0(ba0_x), .b1(ba1_x), .b2(ba2_x), .dt(temp_dt), .dt2(dt2), .unbiased(ub_ax)
    );
    imu_thermal_ch #(.FRAC_BITS(FRAC_BITS)) u_th_ay (
        .raw(raw_ay), .b0(ba0_y), .b1(ba1_y), .b2(ba2_y), .dt(temp_dt), .dt2(dt2), .unbiased(ub_ay)
    );
    imu_thermal_ch #(.FRAC_BITS(FRAC_BITS)) u_th_az (
        .raw(raw_az), .b0(ba0_z), .b1(ba1_z), .b2(ba2_z), .dt(temp_dt), .dt2(dt2), .unbiased(ub_az)
    );

    // Stage 2: 3x3 Soft-iron (magnetometer) & cross-axis (accelerometer) calibration (18 mults)
    wire signed [9:0] cal_mx_w, cal_my_w, cal_mz_w;
    wire signed [9:0] cal_ax_w, cal_ay_w, cal_az_w;

    imu_mat3_row #(.FRAC_BITS(FRAC_BITS)) u_sm_x (
        .c0(sm00), .c1(sm01), .c2(sm02), .x0(ub_mx), .x1(ub_my), .x2(ub_mz), .y(cal_mx_w)
    );
    imu_mat3_row #(.FRAC_BITS(FRAC_BITS)) u_sm_y (
        .c0(sm10), .c1(sm11), .c2(sm12), .x0(ub_mx), .x1(ub_my), .x2(ub_mz), .y(cal_my_w)
    );
    imu_mat3_row #(.FRAC_BITS(FRAC_BITS)) u_sm_z (
        .c0(sm20), .c1(sm21), .c2(sm22), .x0(ub_mx), .x1(ub_my), .x2(ub_mz), .y(cal_mz_w)
    );

    imu_mat3_row #(.FRAC_BITS(FRAC_BITS)) u_sa_x (
        .c0(sa00), .c1(sa01), .c2(sa02), .x0(ub_ax), .x1(ub_ay), .x2(ub_az), .y(cal_ax_w)
    );
    imu_mat3_row #(.FRAC_BITS(FRAC_BITS)) u_sa_y (
        .c0(sa10), .c1(sa11), .c2(sa12), .x0(ub_ax), .x1(ub_ay), .x2(ub_az), .y(cal_ay_w)
    );
    imu_mat3_row #(.FRAC_BITS(FRAC_BITS)) u_sa_z (
        .c0(sa20), .c1(sa21), .c2(sa22), .x0(ub_ax), .x1(ub_ay), .x2(ub_az), .y(cal_az_w)
    );

    // Stage 3: Calibrated magnetic field magnitude-squared & anomaly detector (3 mults)
    wire signed [19:0] sq_mx = cal_mx_w * cal_mx_w;
    wire signed [19:0] sq_my = cal_my_w * cal_my_w;
    wire signed [19:0] sq_mz = cal_mz_w * cal_mz_w;
    wire        [19:0] sq_sum = sq_mx[19:0] + sq_my[19:0] + sq_mz[19:0];
    wire        [15:0] mag_norm2_w = sq_sum[19:4];
    wire               anomaly_flag_w = (mag_norm2_w > NORM2_MAX) || (mag_norm2_w < NORM2_MIN);

    // Output registers
    reg signed [9:0] cal_mx_r, cal_my_r, cal_mz_r;
    reg signed [9:0] cal_ax_r, cal_ay_r, cal_az_r;

    always @(posedge clk) begin
        if (rst) begin
            out_valid    <= 1'b0;
            cal_mx_r     <= 10'sd0;
            cal_my_r     <= 10'sd0;
            cal_mz_r     <= 10'sd0;
            cal_ax_r     <= 10'sd0;
            cal_ay_r     <= 10'sd0;
            cal_az_r     <= 10'sd0;
            mag_norm2    <= 16'd0;
            anomaly_flag <= 1'b0;
        end else begin
            out_valid <= eval_en;
            if (eval_en) begin
                cal_mx_r     <= cal_mx_w;
                cal_my_r     <= cal_my_w;
                cal_mz_r     <= cal_mz_w;
                cal_ax_r     <= cal_ax_w;
                cal_ay_r     <= cal_ay_w;
                cal_az_r     <= cal_az_w;
                mag_norm2    <= mag_norm2_w;
                anomaly_flag <= anomaly_flag_w;
            end
        end
    end

    assign cal_x = rd_sensor ? cal_ax_r : cal_mx_r;
    assign cal_y = rd_sensor ? cal_ay_r : cal_my_r;
    assign cal_z = rd_sensor ? cal_az_r : cal_mz_r;
endmodule
