// Parallel 3D cubic Bezier curve evaluation engine (pure Verilog-2005).
// Evaluates N_CURVES 3D cubic Bezier curves P(t) = B0*P0 + B1*P1 + B2*P2 + B3*P3
// in parallel every cycle using a shared pipelined Bernstein basis generator.
//
// Number formats (default W = 12):
//   - Control points P0..P3 (X, Y, Z): signed Q3.9  (W bits, [-2048, +2047])
//   - Curve parameter t_in           : unsigned Q0.12 (W bits, t = t_in / 2^W)
//   - Bernstein basis weights B0..B3 : unsigned Q1.12 (B0 in [0, 2^W], B1..B3 < 2^W)
//
// Latency: 9 clock cycles from (in_valid, t_in, rd_curve) to
//          (out_valid, out_x, out_y, out_z, bbox_xor).

module bezier_axis_eval #(
    parameter W = 12
) (
    input  wire                 clk,
    input  wire signed [W-1:0]  p0,
    input  wire signed [W-1:0]  p1,
    input  wire signed [W-1:0]  p2,
    input  wire signed [W-1:0]  p3,
    input  wire        [W:0]    b0,
    input  wire        [W-1:0]  b1,
    input  wire        [W-1:0]  b2,
    input  wire        [W-1:0]  b3,
    output reg  signed [W-1:0]  out_coord
);
    localparam PW = 2 * W;
    localparam signed [PW+1:0] RND = (1 << (W - 1));

    // Signed extensions of unsigned Bernstein weights
    wire signed [W+1:0] b0_s = $signed({1'b0, b0});
    wire signed [W:0]   b1_s = $signed({1'b0, b1});
    wire signed [W:0]   b2_s = $signed({1'b0, b2});
    wire signed [W:0]   b3_s = $signed({1'b0, b3});

    // Stage 4: Four parallel multipliers (1 multiply per stage, registered)
    wire signed [PW+1:0] m0_full = p0 * b0_s;
    wire signed [PW:0]   m1_full = p1 * b1_s;
    wire signed [PW:0]   m2_full = p2 * b2_s;
    wire signed [PW:0]   m3_full = p3 * b3_s;

    reg signed [PW-1:0] m0_r;
    reg signed [PW-1:0] m1_r;
    reg signed [PW-1:0] m2_r;
    reg signed [PW-1:0] m3_r;

    always @(posedge clk) begin
        m0_r <= m0_full[PW-1:0];
        m1_r <= m1_full[PW-1:0];
        m2_r <= m2_full[PW-1:0];
        m3_r <= m3_full[PW-1:0];
    end

    // Stage 5: Registered pairwise sums
    wire signed [PW:0] m0_e = m0_r;
    wire signed [PW:0] m1_e = m1_r;
    wire signed [PW:0] m2_e = m2_r;
    wire signed [PW:0] m3_e = m3_r;

    reg signed [PW:0] s01_r;
    reg signed [PW:0] s23_r;

    always @(posedge clk) begin
        s01_r <= m0_e + m1_e;
        s23_r <= m2_e + m3_e;
    end

    // Stage 6: Registered final rounded sum ((s01 + s23 + 2^(W-1)) >>> W)
    wire signed [PW+1:0] s01_e   = s01_r;
    wire signed [PW+1:0] s23_e   = s23_r;
    wire signed [PW+1:0] sum_rnd = s01_e + s23_e + RND;

    always @(posedge clk) begin
        out_coord <= sum_rnd[PW-1:W];
    end
endmodule


module bezier_eval #(
    parameter N_CURVES = 24,
    parameter W        = 12,
    parameter CURVE_W  = 5
) (
    input  wire                    clk,
    input  wire                    rst,
    // Control-point load interface
    input  wire                    cp_we,
    input  wire [CURVE_W-1:0]      cp_curve,
    input  wire [1:0]              cp_idx,
    input  wire [1:0]              cp_axis,
    input  wire signed [W-1:0]     cp_data,
    // Parameter input
    input  wire                    in_valid,
    input  wire [W-1:0]            t_in,
    // Curve readout
    input  wire [CURVE_W-1:0]      rd_curve,
    output reg                     out_valid,
    output reg  signed [W-1:0]     out_x,
    output reg  signed [W-1:0]     out_y,
    output reg  signed [W-1:0]     out_z,
    output reg         [W-1:0]     bbox_xor
);
    localparam N_GRP = (N_CURVES + 3) / 4;
    localparam GRP_W = CURVE_W - 2;

    // -------------------------------------------------------------------------
    // Shared Bernstein basis generator (Stages 0..3)
    // Computes u = 1 - t, t2 = t*t, u2 = u*u,
    //          B0 = u2*u, B1 = 3*u2*t, B2 = 3*u*t2, B3 = t2*t
    // with 1 multiply per stage and Q14 intermediates so B0+B1+B2+B3 <= 2^W.
    // -------------------------------------------------------------------------
    localparam [W:0] ONE_Q = (1 << W);

    // Stage 0: Register t and u = 1 - t
    reg [W-1:0]       t_s0;
    reg [W:0]         u_s0;
    reg               v_s0;
    reg [CURVE_W-1:0] rd_s0;

    always @(posedge clk) begin
        t_s0  <= t_in;
        u_s0  <= ONE_Q - {1'b0, t_in};
        rd_s0 <= rd_curve;
        if (rst)
            v_s0 <= 1'b0;
        else
            v_s0 <= in_valid;
    end

    // Stage 1: Squares t2 = t*t (Q0.14) and u2 = u*u (Q1.14)
    wire [2*W-1:0] t2_prod = t_s0 * t_s0;
    wire [2*W+1:0] u2_prod = u_s0 * u_s0;

    reg [W+1:0]       t2_s1; // Q0.14 (14 bits for W=12)
    reg [W+2:0]       u2_s1; // Q1.14 (15 bits for W=12)
    reg [W-1:0]       t_s1;
    reg [W:0]         u_s1;
    reg               v_s1;
    reg [CURVE_W-1:0] rd_s1;

    always @(posedge clk) begin
        t2_s1 <= t2_prod[2*W-1 : W-2];
        u2_s1 <= u2_prod[2*W   : W-2];
        t_s1  <= t_s0;
        u_s1  <= u_s0;
        rd_s1 <= rd_s0;
        if (rst)
            v_s1 <= 1'b0;
        else
            v_s1 <= v_s0;
    end

    // Stage 2: Cubic products u2*u, u2*t, u*t2, t2*t
    wire [2*W+3:0] b0_prod  = u2_s1 * u_s1;  // Q2.26 (max 2^26)
    wire [2*W+2:0] u2t_prod = u2_s1 * t_s1;  // Q1.26 (max < 2^24)
    wire [2*W+2:0] ut2_prod = u_s1  * t2_s1; // Q1.26 (max < 2^24)
    wire [2*W+1:0] b3_prod  = t2_s1 * t_s1;  // Q0.26 (max < 2^26)

    reg [W+1:0]       b0_s2;  // Q1.13 (14 bits for W=12)
    reg [W-1:0]       u2t_s2; // Q0.14 (12 bits for W=12, max ~2427)
    reg [W-1:0]       ut2_s2; // Q0.14 (12 bits for W=12, max ~2427)
    reg [W:0]         b3_s2;  // Q0.13 (13 bits for W=12)
    reg               v_s2;
    reg [CURVE_W-1:0] rd_s2;

    always @(posedge clk) begin
        b0_s2  <= b0_prod[2*W+2 : W+1];
        u2t_s2 <= u2t_prod[2*W-1 : W];
        ut2_s2 <= ut2_prod[2*W-1 : W];
        b3_s2  <= b3_prod[2*W+1 : W+1];
        rd_s2  <= rd_s1;
        if (rst)
            v_s2 <= 1'b0;
        else
            v_s2 <= v_s1;
    end

    // Stage 3: Round/scale (*3 for B1, B2) and register broadcast weights B0..B3
    wire [W+2:0] b0_rnd  = {1'b0, b0_s2} + {{(W+2){1'b0}}, 1'b1};
    wire [W+1:0] b1_rnd  = {2'b00, u2t_s2} + {1'b0, u2t_s2, 1'b0} + {{W{1'b0}}, 2'd2};
    wire [W+1:0] b2_rnd  = {2'b00, ut2_s2} + {1'b0, ut2_s2, 1'b0} + {{W{1'b0}}, 2'd2};
    wire [W+1:0] b3_rnd  = {1'b0, b3_s2} + {{(W+1){1'b0}}, 1'b1};

    reg [W:0]         b0_s3; // Q1.12 (0..4096)
    reg [W-1:0]       b1_s3; // Q0.12 (0..1821)
    reg [W-1:0]       b2_s3; // Q0.12 (0..1821)
    reg [W-1:0]       b3_s3; // Q0.12 (0..4093)
    reg               v_s3;
    reg [CURVE_W-1:0] rd_s3;

    always @(posedge clk) begin
        b0_s3 <= b0_rnd[W+1:1];
        b1_s3 <= b1_rnd[W+1:2];
        b2_s3 <= b2_rnd[W+1:2];
        b3_s3 <= b3_rnd[W:1];
        rd_s3 <= rd_s2;
        if (rst)
            v_s3 <= 1'b0;
        else
            v_s3 <= v_s2;
    end

    // Valid and readout-index pipeline across curve evaluator (Stages 4..6)
    reg               v_s4, v_s5, v_s6;
    reg [CURVE_W-1:0] rd_s4, rd_s5, rd_s6;

    always @(posedge clk) begin
        rd_s4 <= rd_s3;
        rd_s5 <= rd_s4;
        rd_s6 <= rd_s5;
        if (rst) begin
            v_s4 <= 1'b0;
            v_s5 <= 1'b0;
            v_s6 <= 1'b0;
        end else begin
            v_s4 <= v_s3;
            v_s5 <= v_s4;
            v_s6 <= v_s5;
        end
    end

    // -------------------------------------------------------------------------
    // Pre-decoded control-point (idx, axis) write strobes (1 LUT level)
    // -------------------------------------------------------------------------
    wire we_p0_x = (cp_idx == 2'd0) && (cp_axis == 2'd0);
    wire we_p1_x = (cp_idx == 2'd1) && (cp_axis == 2'd0);
    wire we_p2_x = (cp_idx == 2'd2) && (cp_axis == 2'd0);
    wire we_p3_x = (cp_idx == 2'd3) && (cp_axis == 2'd0);

    wire we_p0_y = (cp_idx == 2'd0) && (cp_axis == 2'd1);
    wire we_p1_y = (cp_idx == 2'd1) && (cp_axis == 2'd1);
    wire we_p2_y = (cp_idx == 2'd2) && (cp_axis == 2'd1);
    wire we_p3_y = (cp_idx == 2'd3) && (cp_axis == 2'd1);

    wire we_p0_z = (cp_idx == 2'd0) && (cp_axis == 2'd2);
    wire we_p1_z = (cp_idx == 2'd1) && (cp_axis == 2'd2);
    wire we_p2_z = (cp_idx == 2'd2) && (cp_axis == 2'd2);
    wire we_p3_z = (cp_idx == 2'd3) && (cp_axis == 2'd2);

    // -------------------------------------------------------------------------
    // N_CURVES parallel 3D cubic Bezier curve units (Stages 4..6)
    // -------------------------------------------------------------------------
    wire [N_CURVES*W-1:0] curve_x_flat;
    wire [N_CURVES*W-1:0] curve_y_flat;
    wire [N_CURVES*W-1:0] curve_z_flat;

    genvar c;
    generate
        for (c = 0; c < N_CURVES; c = c + 1) begin : gen_curve
            wire curve_sel = cp_we && (cp_curve == c[CURVE_W-1:0]);

            reg signed [W-1:0] p0_x, p1_x, p2_x, p3_x;
            reg signed [W-1:0] p0_y, p1_y, p2_y, p3_y;
            reg signed [W-1:0] p0_z, p1_z, p2_z, p3_z;

            always @(posedge clk) begin
                if (rst) begin
                    p0_x <= {W{1'b0}}; p1_x <= {W{1'b0}};
                    p2_x <= {W{1'b0}}; p3_x <= {W{1'b0}};
                    p0_y <= {W{1'b0}}; p1_y <= {W{1'b0}};
                    p2_y <= {W{1'b0}}; p3_y <= {W{1'b0}};
                    p0_z <= {W{1'b0}}; p1_z <= {W{1'b0}};
                    p2_z <= {W{1'b0}}; p3_z <= {W{1'b0}};
                end else begin
                    if (curve_sel && we_p0_x) p0_x <= cp_data;
                    if (curve_sel && we_p1_x) p1_x <= cp_data;
                    if (curve_sel && we_p2_x) p2_x <= cp_data;
                    if (curve_sel && we_p3_x) p3_x <= cp_data;

                    if (curve_sel && we_p0_y) p0_y <= cp_data;
                    if (curve_sel && we_p1_y) p1_y <= cp_data;
                    if (curve_sel && we_p2_y) p2_y <= cp_data;
                    if (curve_sel && we_p3_y) p3_y <= cp_data;

                    if (curve_sel && we_p0_z) p0_z <= cp_data;
                    if (curve_sel && we_p1_z) p1_z <= cp_data;
                    if (curve_sel && we_p2_z) p2_z <= cp_data;
                    if (curve_sel && we_p3_z) p3_z <= cp_data;
                end
            end

            wire signed [W-1:0] eval_x;
            wire signed [W-1:0] eval_y;
            wire signed [W-1:0] eval_z;

            bezier_axis_eval #(.W(W)) u_eval_x (
                .clk       (clk),
                .p0        (p0_x),
                .p1        (p1_x),
                .p2        (p2_x),
                .p3        (p3_x),
                .b0        (b0_s3),
                .b1        (b1_s3),
                .b2        (b2_s3),
                .b3        (b3_s3),
                .out_coord (eval_x)
            );

            bezier_axis_eval #(.W(W)) u_eval_y (
                .clk       (clk),
                .p0        (p0_y),
                .p1        (p1_y),
                .p2        (p2_y),
                .p3        (p3_y),
                .b0        (b0_s3),
                .b1        (b1_s3),
                .b2        (b2_s3),
                .b3        (b3_s3),
                .out_coord (eval_y)
            );

            bezier_axis_eval #(.W(W)) u_eval_z (
                .clk       (clk),
                .p0        (p0_z),
                .p1        (p1_z),
                .p2        (p2_z),
                .p3        (p3_z),
                .b0        (b0_s3),
                .b1        (b1_s3),
                .b2        (b2_s3),
                .b3        (b3_s3),
                .out_coord (eval_z)
            );

            assign curve_x_flat[c*W +: W] = eval_x;
            assign curve_y_flat[c*W +: W] = eval_y;
            assign curve_z_flat[c*W +: W] = eval_z;
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Stage 7: Group-of-4 readout mux and per-group XOR reduction
    // -------------------------------------------------------------------------
    wire [N_GRP*W-1:0] mux_x_s7;
    wire [N_GRP*W-1:0] mux_y_s7;
    wire [N_GRP*W-1:0] mux_z_s7;
    wire [N_GRP*W-1:0] xor_grp_s7;

    genvar g;
    generate
        for (g = 0; g < N_GRP; g = g + 1) begin : gen_grp
            localparam I0 = 4 * g + 0;
            localparam I1 = 4 * g + 1;
            localparam I2 = 4 * g + 2;
            localparam I3 = 4 * g + 3;

            wire [W-1:0] x0 = (I0 < N_CURVES) ? curve_x_flat[I0*W +: W] : {W{1'b0}};
            wire [W-1:0] x1 = (I1 < N_CURVES) ? curve_x_flat[I1*W +: W] : {W{1'b0}};
            wire [W-1:0] x2 = (I2 < N_CURVES) ? curve_x_flat[I2*W +: W] : {W{1'b0}};
            wire [W-1:0] x3 = (I3 < N_CURVES) ? curve_x_flat[I3*W +: W] : {W{1'b0}};

            wire [W-1:0] y0 = (I0 < N_CURVES) ? curve_y_flat[I0*W +: W] : {W{1'b0}};
            wire [W-1:0] y1 = (I1 < N_CURVES) ? curve_y_flat[I1*W +: W] : {W{1'b0}};
            wire [W-1:0] y2 = (I2 < N_CURVES) ? curve_y_flat[I2*W +: W] : {W{1'b0}};
            wire [W-1:0] y3 = (I3 < N_CURVES) ? curve_y_flat[I3*W +: W] : {W{1'b0}};

            wire [W-1:0] z0 = (I0 < N_CURVES) ? curve_z_flat[I0*W +: W] : {W{1'b0}};
            wire [W-1:0] z1 = (I1 < N_CURVES) ? curve_z_flat[I1*W +: W] : {W{1'b0}};
            wire [W-1:0] z2 = (I2 < N_CURVES) ? curve_z_flat[I2*W +: W] : {W{1'b0}};
            wire [W-1:0] z3 = (I3 < N_CURVES) ? curve_z_flat[I3*W +: W] : {W{1'b0}};

            reg [W-1:0] gx_r, gy_r, gz_r, gxor_r;

            always @(posedge clk) begin
                case (rd_s6[1:0])
                    2'd0: begin gx_r <= x0; gy_r <= y0; gz_r <= z0; end
                    2'd1: begin gx_r <= x1; gy_r <= y1; gz_r <= z1; end
                    2'd2: begin gx_r <= x2; gy_r <= y2; gz_r <= z2; end
                    default: begin gx_r <= x3; gy_r <= y3; gz_r <= z3; end
                endcase
                gxor_r <= (x0 ^ y0 ^ z0 ^ x1 ^ y1 ^ z1) ^
                          (x2 ^ y2 ^ z2 ^ x3 ^ y3 ^ z3);
            end

            assign mux_x_s7[g*W +: W]   = gx_r;
            assign mux_y_s7[g*W +: W]   = gy_r;
            assign mux_z_s7[g*W +: W]   = gz_r;
            assign xor_grp_s7[g*W +: W] = gxor_r;
        end
    endgenerate

    reg             v_s7;
    reg [GRP_W-1:0] rd_grp_s7;

    always @(posedge clk) begin
        rd_grp_s7 <= rd_s6[CURVE_W-1:2];
        if (rst)
            v_s7 <= 1'b0;
        else
            v_s7 <= v_s6;
    end

    // -------------------------------------------------------------------------
    // Stage 8: Final group-to-output mux and bbox_xor reduction
    // -------------------------------------------------------------------------
    reg [W-1:0] sel_x, sel_y, sel_z, xor_all;
    integer gi;

    always @(*) begin
        sel_x   = {W{1'b0}};
        sel_y   = {W{1'b0}};
        sel_z   = {W{1'b0}};
        xor_all = {W{1'b0}};
        for (gi = 0; gi < N_GRP; gi = gi + 1) begin
            if (rd_grp_s7 == gi) begin
                sel_x = mux_x_s7[gi*W +: W];
                sel_y = mux_y_s7[gi*W +: W];
                sel_z = mux_z_s7[gi*W +: W];
            end
            xor_all = xor_all ^ xor_grp_s7[gi*W +: W];
        end
    end

    always @(posedge clk) begin
        if (rst) begin
            out_valid <= 1'b0;
            out_x     <= {W{1'b0}};
            out_y     <= {W{1'b0}};
            out_z     <= {W{1'b0}};
            bbox_xor  <= {W{1'b0}};
        end else begin
            out_valid <= v_s7;
            out_x     <= $signed(sel_x);
            out_y     <= $signed(sel_y);
            out_z     <= $signed(sel_z);
            bbox_xor  <= xor_all;
        end
    end
endmodule
