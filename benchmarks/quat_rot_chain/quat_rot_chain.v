// Unrolled 4-joint 3D Hamilton quaternion attitude composition and vector rotation.
// Fixed-point format: signed Q1.8 (W=10, FRAC=8, 1.0 = 256, range [-2.0, +1.996]).
//
// Datapath (single combinational cycle between input and output registers):
//   1. q01   = q1 * q0                     (16 multipliers)
//   2. q23   = q3 * q2                     (16 multipliers)
//   3. q_tot = q23 * q01                   (16 multipliers)
//   4. qv    = q_tot * (0, vx, vy, vz)     (12 multipliers)
//   5. v_rot = (qv * conj(q_tot)).xyz      (12 multipliers)
// Total multipliers: 72 signed WxW multipliers.
//
// Host load_idx map (19 registers):
//   0..3   : q0 (w, x, y, z)
//   4..7   : q1 (w, x, y, z)
//   8..11  : q2 (w, x, y, z)
//   12..15 : q3 (w, x, y, z)
//   16..18 : v  (x, y, z)

module quat_sat_round #(
    parameter W    = 10,
    parameter FRAC = 8,
    parameter SW   = 2*W + 2
) (
    input  wire signed [SW-1:0] sum_in,
    output reg  signed [W-1:0]  val_out
);
    localparam signed [SW-1:0] ROUND_BIAS = (FRAC > 0) ? (1 << (FRAC - 1)) : 0;
    localparam signed [SW-1:0] SAT_MAX    = (1 << (W - 1)) - 1;
    localparam signed [SW-1:0] SAT_MIN    = -(1 << (W - 1));
    localparam signed [W-1:0]  OUT_MAX    = {1'b0, {(W-1){1'b1}}};
    localparam signed [W-1:0]  OUT_MIN    = {1'b1, {(W-1){1'b0}}};

    wire signed [SW-1:0] rounded = sum_in + ROUND_BIAS;
    wire signed [SW-1:0] shifted = rounded >>> FRAC;

    always @(*) begin
        if (shifted > SAT_MAX)
            val_out = OUT_MAX;
        else if (shifted < SAT_MIN)
            val_out = OUT_MIN;
        else
            val_out = shifted[W-1:0];
    end
endmodule

// Full Hamilton quaternion product c = a * b (16 signed multipliers).
module quat_mul #(
    parameter W    = 10,
    parameter FRAC = 8
) (
    input  wire signed [W-1:0] a_w,
    input  wire signed [W-1:0] a_x,
    input  wire signed [W-1:0] a_y,
    input  wire signed [W-1:0] a_z,
    input  wire signed [W-1:0] b_w,
    input  wire signed [W-1:0] b_x,
    input  wire signed [W-1:0] b_y,
    input  wire signed [W-1:0] b_z,
    output wire signed [W-1:0] c_w,
    output wire signed [W-1:0] c_x,
    output wire signed [W-1:0] c_y,
    output wire signed [W-1:0] c_z
);
    localparam PW = 2*W;
    localparam SW = PW + 2;

    wire signed [PW-1:0] p_ww = a_w * b_w;
    wire signed [PW-1:0] p_xx = a_x * b_x;
    wire signed [PW-1:0] p_yy = a_y * b_y;
    wire signed [PW-1:0] p_zz = a_z * b_z;

    wire signed [PW-1:0] p_wx = a_w * b_x;
    wire signed [PW-1:0] p_xw = a_x * b_w;
    wire signed [PW-1:0] p_yz = a_y * b_z;
    wire signed [PW-1:0] p_zy = a_z * b_y;

    wire signed [PW-1:0] p_wy = a_w * b_y;
    wire signed [PW-1:0] p_xz = a_x * b_z;
    wire signed [PW-1:0] p_yw = a_y * b_w;
    wire signed [PW-1:0] p_zx = a_z * b_x;

    wire signed [PW-1:0] p_wz = a_w * b_z;
    wire signed [PW-1:0] p_xy = a_x * b_y;
    wire signed [PW-1:0] p_yx = a_y * b_x;
    wire signed [PW-1:0] p_zw = a_z * b_w;

    wire signed [SW-1:0] sum_w = p_ww - p_xx - p_yy - p_zz;
    wire signed [SW-1:0] sum_x = p_wx + p_xw + p_yz - p_zy;
    wire signed [SW-1:0] sum_y = p_wy - p_xz + p_yw + p_zx;
    wire signed [SW-1:0] sum_z = p_wz + p_xy - p_yx + p_zw;

    quat_sat_round #(.W(W), .FRAC(FRAC), .SW(SW)) u_sat_w (.sum_in(sum_w), .val_out(c_w));
    quat_sat_round #(.W(W), .FRAC(FRAC), .SW(SW)) u_sat_x (.sum_in(sum_x), .val_out(c_x));
    quat_sat_round #(.W(W), .FRAC(FRAC), .SW(SW)) u_sat_y (.sum_in(sum_y), .val_out(c_y));
    quat_sat_round #(.W(W), .FRAC(FRAC), .SW(SW)) u_sat_z (.sum_in(sum_z), .val_out(c_z));
endmodule

// Pure-vector Hamilton product c = q * (0, v_x, v_y, v_z) (12 signed multipliers).
module quat_mul_pure_vec #(
    parameter W    = 10,
    parameter FRAC = 8
) (
    input  wire signed [W-1:0] q_w,
    input  wire signed [W-1:0] q_x,
    input  wire signed [W-1:0] q_y,
    input  wire signed [W-1:0] q_z,
    input  wire signed [W-1:0] v_x,
    input  wire signed [W-1:0] v_y,
    input  wire signed [W-1:0] v_z,
    output wire signed [W-1:0] c_w,
    output wire signed [W-1:0] c_x,
    output wire signed [W-1:0] c_y,
    output wire signed [W-1:0] c_z
);
    localparam PW = 2*W;
    localparam SW = PW + 2;
    localparam signed [SW-1:0] ZERO = 0;

    wire signed [PW-1:0] p_xx = q_x * v_x;
    wire signed [PW-1:0] p_yy = q_y * v_y;
    wire signed [PW-1:0] p_zz = q_z * v_z;

    wire signed [PW-1:0] p_wx = q_w * v_x;
    wire signed [PW-1:0] p_yz = q_y * v_z;
    wire signed [PW-1:0] p_zy = q_z * v_y;

    wire signed [PW-1:0] p_wy = q_w * v_y;
    wire signed [PW-1:0] p_xz = q_x * v_z;
    wire signed [PW-1:0] p_zx = q_z * v_x;

    wire signed [PW-1:0] p_wz = q_w * v_z;
    wire signed [PW-1:0] p_xy = q_x * v_y;
    wire signed [PW-1:0] p_yx = q_y * v_x;

    wire signed [SW-1:0] sum_w = ZERO - p_xx - p_yy - p_zz;
    wire signed [SW-1:0] sum_x = p_wx + p_yz - p_zy;
    wire signed [SW-1:0] sum_y = p_wy - p_xz + p_zx;
    wire signed [SW-1:0] sum_z = p_wz + p_xy - p_yx;

    quat_sat_round #(.W(W), .FRAC(FRAC), .SW(SW)) u_sat_w (.sum_in(sum_w), .val_out(c_w));
    quat_sat_round #(.W(W), .FRAC(FRAC), .SW(SW)) u_sat_x (.sum_in(sum_x), .val_out(c_x));
    quat_sat_round #(.W(W), .FRAC(FRAC), .SW(SW)) u_sat_y (.sum_in(sum_y), .val_out(c_y));
    quat_sat_round #(.W(W), .FRAC(FRAC), .SW(SW)) u_sat_z (.sum_in(sum_z), .val_out(c_z));
endmodule

// Conjugate-product vector extraction: (v_x, v_y, v_z) = (qv * conj(q)).xyz (12 signed multipliers).
module quat_mul_conj_xyz #(
    parameter W    = 10,
    parameter FRAC = 8
) (
    input  wire signed [W-1:0] qv_w,
    input  wire signed [W-1:0] qv_x,
    input  wire signed [W-1:0] qv_y,
    input  wire signed [W-1:0] qv_z,
    input  wire signed [W-1:0] q_w,
    input  wire signed [W-1:0] q_x,
    input  wire signed [W-1:0] q_y,
    input  wire signed [W-1:0] q_z,
    output wire signed [W-1:0] v_x,
    output wire signed [W-1:0] v_y,
    output wire signed [W-1:0] v_z
);
    localparam PW = 2*W;
    localparam SW = PW + 2;

    wire signed [PW-1:0] p_wx = qv_w * q_x;
    wire signed [PW-1:0] p_xw = qv_x * q_w;
    wire signed [PW-1:0] p_yz = qv_y * q_z;
    wire signed [PW-1:0] p_zy = qv_z * q_y;

    wire signed [PW-1:0] p_wy = qv_w * q_y;
    wire signed [PW-1:0] p_xz = qv_x * q_z;
    wire signed [PW-1:0] p_yw = qv_y * q_w;
    wire signed [PW-1:0] p_zx = qv_z * q_x;

    wire signed [PW-1:0] p_wz = qv_w * q_z;
    wire signed [PW-1:0] p_xy = qv_x * q_y;
    wire signed [PW-1:0] p_yx = qv_y * q_x;
    wire signed [PW-1:0] p_zw = qv_z * q_w;

    wire signed [SW-1:0] sum_x = p_xw - p_wx - p_yz + p_zy;
    wire signed [SW-1:0] sum_y = p_yw + p_xz - p_wy - p_zx;
    wire signed [SW-1:0] sum_z = p_zw + p_yx - p_wz - p_xy;

    quat_sat_round #(.W(W), .FRAC(FRAC), .SW(SW)) u_sat_x (.sum_in(sum_x), .val_out(v_x));
    quat_sat_round #(.W(W), .FRAC(FRAC), .SW(SW)) u_sat_y (.sum_in(sum_y), .val_out(v_y));
    quat_sat_round #(.W(W), .FRAC(FRAC), .SW(SW)) u_sat_z (.sum_in(sum_z), .val_out(v_z));
endmodule

module quat_rot_chain #(
    parameter W    = 10,
    parameter FRAC = 8
) (
    input  wire                clk,
    input  wire                rst,
    input  wire                load_en,
    input  wire [4:0]          load_idx,
    input  wire signed [W-1:0] load_data,
    input  wire                eval_en,
    output reg                 out_valid,
    output reg  signed [W-1:0] qx_out,
    output reg  signed [W-1:0] qy_out,
    output reg  signed [W-1:0] qz_out,
    output reg  signed [W-1:0] qw_out,
    output reg  signed [W-1:0] vx_out,
    output reg  signed [W-1:0] vy_out,
    output reg  signed [W-1:0] vz_out
);
    localparam signed [W-1:0] ONE_Q  = (1 << FRAC);
    localparam signed [W-1:0] ZERO_Q = 0;

    // Input state registers (4 quaternions + 1 3D vector = 19 signed W-bit regs)
    reg signed [W-1:0] q0_w, q0_x, q0_y, q0_z;
    reg signed [W-1:0] q1_w, q1_x, q1_y, q1_z;
    reg signed [W-1:0] q2_w, q2_x, q2_y, q2_z;
    reg signed [W-1:0] q3_w, q3_x, q3_y, q3_z;
    reg signed [W-1:0] v_x, v_y, v_z;

    // Stage 1 (parallel): q01 = q1 * q0, q23 = q3 * q2
    wire signed [W-1:0] q01_w, q01_x, q01_y, q01_z;
    wire signed [W-1:0] q23_w, q23_x, q23_y, q23_z;

    quat_mul #(.W(W), .FRAC(FRAC)) u_q01 (
        .a_w(q1_w), .a_x(q1_x), .a_y(q1_y), .a_z(q1_z),
        .b_w(q0_w), .b_x(q0_x), .b_y(q0_y), .b_z(q0_z),
        .c_w(q01_w), .c_x(q01_x), .c_y(q01_y), .c_z(q01_z)
    );

    quat_mul #(.W(W), .FRAC(FRAC)) u_q23 (
        .a_w(q3_w), .a_x(q3_x), .a_y(q3_y), .a_z(q3_z),
        .b_w(q2_w), .b_x(q2_x), .b_y(q2_y), .b_z(q2_z),
        .c_w(q23_w), .c_x(q23_x), .c_y(q23_y), .c_z(q23_z)
    );

    // Stage 2: q_tot = q23 * q01 = q3 * q2 * q1 * q0
    wire signed [W-1:0] qtot_w, qtot_x, qtot_y, qtot_z;

    quat_mul #(.W(W), .FRAC(FRAC)) u_qtot (
        .a_w(q23_w), .a_x(q23_x), .a_y(q23_y), .a_z(q23_z),
        .b_w(q01_w), .b_x(q01_x), .b_y(q01_y), .b_z(q01_z),
        .c_w(qtot_w), .c_x(qtot_x), .c_y(qtot_y), .c_z(qtot_z)
    );

    // Stage 3: qv = q_tot * (0, v_x, v_y, v_z)
    wire signed [W-1:0] qv_w, qv_x, qv_y, qv_z;

    quat_mul_pure_vec #(.W(W), .FRAC(FRAC)) u_qv (
        .q_w(qtot_w), .q_x(qtot_x), .q_y(qtot_y), .q_z(qtot_z),
        .v_x(v_x), .v_y(v_y), .v_z(v_z),
        .c_w(qv_w), .c_x(qv_x), .c_y(qv_y), .c_z(qv_z)
    );

    // Stage 4: v_rot = (qv * conj(q_tot)).xyz
    wire signed [W-1:0] vrot_x, vrot_y, vrot_z;

    quat_mul_conj_xyz #(.W(W), .FRAC(FRAC)) u_vrot (
        .qv_w(qv_w), .qv_x(qv_x), .qv_y(qv_y), .qv_z(qv_z),
        .q_w(qtot_w), .q_x(qtot_x), .q_y(qtot_y), .q_z(qtot_z),
        .v_x(vrot_x), .v_y(vrot_y), .v_z(vrot_z)
    );

    always @(posedge clk) begin
        if (rst) begin
            q0_w <= ONE_Q;  q0_x <= ZERO_Q; q0_y <= ZERO_Q; q0_z <= ZERO_Q;
            q1_w <= ONE_Q;  q1_x <= ZERO_Q; q1_y <= ZERO_Q; q1_z <= ZERO_Q;
            q2_w <= ONE_Q;  q2_x <= ZERO_Q; q2_y <= ZERO_Q; q2_z <= ZERO_Q;
            q3_w <= ONE_Q;  q3_x <= ZERO_Q; q3_y <= ZERO_Q; q3_z <= ZERO_Q;
            v_x  <= ZERO_Q; v_y  <= ZERO_Q; v_z  <= ZERO_Q;

            out_valid <= 1'b0;
            qw_out    <= ZERO_Q;
            qx_out    <= ZERO_Q;
            qy_out    <= ZERO_Q;
            qz_out    <= ZERO_Q;
            vx_out    <= ZERO_Q;
            vy_out    <= ZERO_Q;
            vz_out    <= ZERO_Q;
        end else begin
            if (load_en) begin
                case (load_idx)
                    5'd0:  q0_w <= load_data;
                    5'd1:  q0_x <= load_data;
                    5'd2:  q0_y <= load_data;
                    5'd3:  q0_z <= load_data;
                    5'd4:  q1_w <= load_data;
                    5'd5:  q1_x <= load_data;
                    5'd6:  q1_y <= load_data;
                    5'd7:  q1_z <= load_data;
                    5'd8:  q2_w <= load_data;
                    5'd9:  q2_x <= load_data;
                    5'd10: q2_y <= load_data;
                    5'd11: q2_z <= load_data;
                    5'd12: q3_w <= load_data;
                    5'd13: q3_x <= load_data;
                    5'd14: q3_y <= load_data;
                    5'd15: q3_z <= load_data;
                    5'd16: v_x  <= load_data;
                    5'd17: v_y  <= load_data;
                    5'd18: v_z  <= load_data;
                    default: ;
                endcase
            end

            out_valid <= eval_en;
            if (eval_en) begin
                qw_out <= qtot_w;
                qx_out <= qtot_x;
                qy_out <= qtot_y;
                qz_out <= qtot_z;
                vx_out <= vrot_x;
                vy_out <= vrot_y;
                vz_out <= vrot_z;
            end
        end
    end
endmodule
