// 3x3 fixed-point matrix determinant, adjugate, and inverse unit for 3D geodetic
// and homography coordinate transforms (A^-1 = adj(A) / det(A)).
//
// Format:
//   - Input matrix A entries a00..a22: signed 8-bit Q1.6 (1.0 = 64, range [-2.0, +1.984375])
//   - Output inverse A^-1 entries inv00..inv22: signed 12-bit Q5.6 (1.0 = 64, range [-32.0, +31.984375])
//   - Output determinant det_out: signed 24-bit Q5.18 (1.0 = 64^3 = 262144)
//   - Output trace inv_trace: signed 14-bit Q7.6 (inv00 + inv11 + inv22)
//
// Single combinational datapath between input matrix registers and output result registers:
//   1. 9 signed 2x2 cofactors (18 8x8 signed multipliers)
//   2. 3x3 determinant expansion (3 8x17 signed multipliers)
//   3. Singular check (|det| < 4) and leading-one normalization of |det|
//   4. Unrolled combinational restoring unsigned reciprocal divider (DIV_STEPS stages)
//   5. Adjugate * signed reciprocal (9 17x(DIV_STEPS+1) signed multipliers),
//      variable arithmetic right-shift with rounding, and saturation to signed 12-bit Q5.6

module mat3x3_inv #(
    parameter DIV_STEPS = 22
) (
    input  wire        clk,
    input  wire        rst,
    input  wire        load_en,
    input  wire [3:0]  load_idx,
    input  wire [7:0]  load_data,
    input  wire        eval_en,
    input  wire [3:0]  rd_idx,
    output reg         out_valid,
    output reg         singular,
    output reg  [23:0] det_out,
    output reg  [11:0] inv_out,
    output wire [13:0] inv_trace
);

    // Input matrix registers (row-major: 0..8 -> a00..a22), signed Q1.6
    reg signed [7:0] a00, a01, a02;
    reg signed [7:0] a10, a11, a12;
    reg signed [7:0] a20, a21, a22;

    // Registered inverse matrix outputs (row-major: 0..8 -> inv00..inv22), signed Q5.6
    reg signed [11:0] inv00, inv01, inv02;
    reg signed [11:0] inv10, inv11, inv12;
    reg signed [11:0] inv20, inv21, inv22;

    // -------------------------------------------------------------------------
    // Stage 1: 9 signed 2x2 cofactors (18 signed 8x8 multipliers)
    // -------------------------------------------------------------------------
    wire signed [15:0] p00_a = a11 * a22;
    wire signed [15:0] p00_b = a12 * a21;
    wire signed [16:0] c00   = $signed({p00_a[15], p00_a}) - $signed({p00_b[15], p00_b});

    wire signed [15:0] p01_a = a12 * a20;
    wire signed [15:0] p01_b = a10 * a22;
    wire signed [16:0] c01   = $signed({p01_a[15], p01_a}) - $signed({p01_b[15], p01_b});

    wire signed [15:0] p02_a = a10 * a21;
    wire signed [15:0] p02_b = a11 * a20;
    wire signed [16:0] c02   = $signed({p02_a[15], p02_a}) - $signed({p02_b[15], p02_b});

    wire signed [15:0] p10_a = a02 * a21;
    wire signed [15:0] p10_b = a01 * a22;
    wire signed [16:0] c10   = $signed({p10_a[15], p10_a}) - $signed({p10_b[15], p10_b});

    wire signed [15:0] p11_a = a00 * a22;
    wire signed [15:0] p11_b = a02 * a20;
    wire signed [16:0] c11   = $signed({p11_a[15], p11_a}) - $signed({p11_b[15], p11_b});

    wire signed [15:0] p12_a = a01 * a20;
    wire signed [15:0] p12_b = a00 * a21;
    wire signed [16:0] c12   = $signed({p12_a[15], p12_a}) - $signed({p12_b[15], p12_b});

    wire signed [15:0] p20_a = a01 * a12;
    wire signed [15:0] p20_b = a02 * a11;
    wire signed [16:0] c20   = $signed({p20_a[15], p20_a}) - $signed({p20_b[15], p20_b});

    wire signed [15:0] p21_a = a02 * a10;
    wire signed [15:0] p21_b = a00 * a12;
    wire signed [16:0] c21   = $signed({p21_a[15], p21_a}) - $signed({p21_b[15], p21_b});

    wire signed [15:0] p22_a = a00 * a11;
    wire signed [15:0] p22_b = a01 * a10;
    wire signed [16:0] c22   = $signed({p22_a[15], p22_a}) - $signed({p22_b[15], p22_b});

    // Adjugate matrix adj[i][j] = C[j][i] (transpose of cofactor matrix)
    wire signed [16:0] adj [0:8];
    assign adj[0] = c00; assign adj[1] = c10; assign adj[2] = c20;
    assign adj[3] = c01; assign adj[4] = c11; assign adj[5] = c21;
    assign adj[6] = c02; assign adj[7] = c12; assign adj[8] = c22;

    // -------------------------------------------------------------------------
    // Stage 2: 3x3 determinant det = a00*c00 + a01*c01 + a02*c02 (3 8x17 mults)
    // -------------------------------------------------------------------------
    wire signed [24:0] det_t0   = a00 * c00;
    wire signed [24:0] det_t1   = a01 * c01;
    wire signed [24:0] det_t2   = a02 * c02;
    wire signed [24:0] det_full = det_t0 + det_t1 + det_t2;

    // -------------------------------------------------------------------------
    // Stage 3: Sign/magnitude, singular detection, and leading-one normalization
    // -------------------------------------------------------------------------
    wire        det_neg = det_full[24];
    wire [23:0] abs_det = det_neg ? (~det_full[23:0] + 24'd1) : det_full[23:0];
    wire        is_sing = (abs_det < 24'd4);

    reg [4:0] norm_sh;
    always @(*) begin
        if      (abs_det[23]) norm_sh = 5'd0;
        else if (abs_det[22]) norm_sh = 5'd1;
        else if (abs_det[21]) norm_sh = 5'd2;
        else if (abs_det[20]) norm_sh = 5'd3;
        else if (abs_det[19]) norm_sh = 5'd4;
        else if (abs_det[18]) norm_sh = 5'd5;
        else if (abs_det[17]) norm_sh = 5'd6;
        else if (abs_det[16]) norm_sh = 5'd7;
        else if (abs_det[15]) norm_sh = 5'd8;
        else if (abs_det[14]) norm_sh = 5'd9;
        else if (abs_det[13]) norm_sh = 5'd10;
        else if (abs_det[12]) norm_sh = 5'd11;
        else if (abs_det[11]) norm_sh = 5'd12;
        else if (abs_det[10]) norm_sh = 5'd13;
        else if (abs_det[9])  norm_sh = 5'd14;
        else if (abs_det[8])  norm_sh = 5'd15;
        else if (abs_det[7])  norm_sh = 5'd16;
        else if (abs_det[6])  norm_sh = 5'd17;
        else if (abs_det[5])  norm_sh = 5'd18;
        else if (abs_det[4])  norm_sh = 5'd19;
        else if (abs_det[3])  norm_sh = 5'd20;
        else if (abs_det[2])  norm_sh = 5'd21;
        else if (abs_det[1])  norm_sh = 5'd22;
        else                  norm_sh = 5'd23;
    end

    // norm_det is in [2^23, 2^24 - 1] whenever abs_det != 0
    wire [23:0] norm_det = abs_det << norm_sh;

    // -------------------------------------------------------------------------
    // Stage 4: Unrolled restoring unsigned divider
    // Computes recip_u = floor(2^(22 + DIV_STEPS) / norm_det)
    // Since norm_det in [2^23, 2^24-1], recip_u is in [2^(DIV_STEPS-2), 2^(DIV_STEPS-1)].
    // -------------------------------------------------------------------------
    wire [24:0]          div_rem [0:DIV_STEPS];
    wire [DIV_STEPS-1:0] recip_u;

    assign div_rem[0] = 25'h0800000; // 2^23

    genvar gi;
    generate
        for (gi = 0; gi < DIV_STEPS; gi = gi + 1) begin : g_div
            wire [25:0] diff = {1'b0, div_rem[gi]} - {2'b00, norm_det};
            assign recip_u[DIV_STEPS - 1 - gi] = ~diff[25];
            assign div_rem[gi + 1] = diff[25] ? {div_rem[gi][23:0], 1'b0}
                                              : {diff[23:0], 1'b0};
        end
    endgenerate

    wire signed [DIV_STEPS:0] recip_pos = $signed({1'b0, recip_u});
    wire signed [DIV_STEPS:0] recip_s   = det_neg ? -recip_pos : recip_pos;

    // -------------------------------------------------------------------------
    // Stage 5: Multiply adj[0..8] by signed reciprocal (9 mults -> 30 total),
    //          scale back to Q5.6 with rounding and saturation to signed 12-bit
    // -------------------------------------------------------------------------
    // prod = adj * recip_s ~= adj * 2^(22 + DIV_STEPS - norm_sh) / det
    // Target Q5.6 integer is adj * 2^12 / det = prod / 2^(10 + DIV_STEPS - norm_sh)
    localparam [5:0] BASE_RSHIFT = 10 + DIV_STEPS;
    wire [5:0] rshift_m1 = (BASE_RSHIFT - 6'd1) - {1'b0, norm_sh};

    wire signed [11:0] inv_next [0:8];

    generate
        for (gi = 0; gi < 9; gi = gi + 1) begin : g_inv
            wire signed [17 + DIV_STEPS:0] prod    = adj[gi] * recip_s;
            wire signed [17 + DIV_STEPS:0] sh_full = prod >>> rshift_m1;
            wire signed [29:0]             sh_x2   = sh_full[29:0];
            wire signed [29:0]             rnd     = (sh_x2 + 30'sd1) >>> 1;
            assign inv_next[gi] = is_sing              ? 12'sd0   :
                                  (rnd >  30'sd2047)   ? 12'sh7FF :
                                  (rnd < -30'sd2048)   ? 12'sh800 :
                                                         rnd[11:0];
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Host interface registers (load A, latch inverse/det/singular on eval_en)
    // -------------------------------------------------------------------------
    always @(posedge clk) begin
        if (rst) begin
            a00 <= 8'sd0; a01 <= 8'sd0; a02 <= 8'sd0;
            a10 <= 8'sd0; a11 <= 8'sd0; a12 <= 8'sd0;
            a20 <= 8'sd0; a21 <= 8'sd0; a22 <= 8'sd0;
            inv00 <= 12'sd0; inv01 <= 12'sd0; inv02 <= 12'sd0;
            inv10 <= 12'sd0; inv11 <= 12'sd0; inv12 <= 12'sd0;
            inv20 <= 12'sd0; inv21 <= 12'sd0; inv22 <= 12'sd0;
            det_out   <= 24'd0;
            singular  <= 1'b0;
            out_valid <= 1'b0;
        end else begin
            if (load_en) begin
                case (load_idx)
                    4'd0: a00 <= load_data;
                    4'd1: a01 <= load_data;
                    4'd2: a02 <= load_data;
                    4'd3: a10 <= load_data;
                    4'd4: a11 <= load_data;
                    4'd5: a12 <= load_data;
                    4'd6: a20 <= load_data;
                    4'd7: a21 <= load_data;
                    4'd8: a22 <= load_data;
                    default: ;
                endcase
            end

            if (eval_en) begin
                inv00     <= inv_next[0];
                inv01     <= inv_next[1];
                inv02     <= inv_next[2];
                inv10     <= inv_next[3];
                inv11     <= inv_next[4];
                inv12     <= inv_next[5];
                inv20     <= inv_next[6];
                inv21     <= inv_next[7];
                inv22     <= inv_next[8];
                det_out   <= det_full[23:0];
                singular  <= is_sing;
                out_valid <= 1'b1;
            end else if (load_en) begin
                out_valid <= 1'b0;
            end
        end
    end

    // Readout mux for all 9 registered inverse elements
    always @(*) begin
        case (rd_idx)
            4'd0: inv_out = inv00;
            4'd1: inv_out = inv01;
            4'd2: inv_out = inv02;
            4'd3: inv_out = inv10;
            4'd4: inv_out = inv11;
            4'd5: inv_out = inv12;
            4'd6: inv_out = inv20;
            4'd7: inv_out = inv21;
            4'd8: inv_out = inv22;
            default: inv_out = 12'd0;
        endcase
    end

    // Trace of inverse matrix: inv00 + inv11 + inv22 (signed 14-bit Q7.6)
    wire signed [13:0] tr0 = {{2{inv00[11]}}, inv00};
    wire signed [13:0] tr1 = {{2{inv11[11]}}, inv11};
    wire signed [13:0] tr2 = {{2{inv22[11]}}, inv22};
    assign inv_trace = tr0 + tr1 + tr2;

endmodule
