// 3-stage pipelined 3x3 fixed-point matrix determinant, adjugate, and inverse unit
// for 3D homography, robotics, and coordinate transforms (A^-1 = adj(A) / det(A)).
//
// Format:
//   - Input matrix A entries a00..a22: signed 10-bit Q1.8 (1.0 = 256, range [-2.0, +1.996])
//   - Output inverse A^-1 entries inv00..inv22: signed 16-bit Q7.8 (1.0 = 256, [-128, +127.996])
//   - Output determinant det_out: signed 31-bit Q6.24 (1.0 = 256^3 = 16,777,216)
//   - Output trace inv_trace: signed 18-bit Q9.8 (inv00 + inv11 + inv22)
//
// 3-stage pipeline (1 matrix/cycle throughput, 3-cycle latency after eval_en):
//   Stage 1: 9 signed 2x2 cofactors (18 mults), 3x3 determinant (3 mults),
//            singular detection (|det| < 16), leading-one normalization of |det|.
//   Stage 2: Normalized unrolled restoring unsigned reciprocal divider (DIV_STEPS stages).
//   Stage 3: Adjugate * signed reciprocal (9 mults -> 30 total), variable arithmetic
//            right-shift with rounding, and saturation to signed 16-bit Q7.8.

module mat3x3_inv #(
    parameter DIV_STEPS = 24
) (
    input  wire        clk,
    input  wire        rst,
    input  wire        load_en,
    input  wire [3:0]  load_idx,
    input  wire [9:0]  load_data,
    input  wire        eval_en,
    input  wire [3:0]  rd_idx,
    output reg         out_valid,
    output reg         singular,
    output reg  [30:0] det_out,
    output reg  [15:0] inv_out,
    output wire [17:0] inv_trace
);

    // Input matrix registers (row-major: 0..8 -> a00..a22), signed Q1.8
    reg signed [9:0] a00, a01, a02;
    reg signed [9:0] a10, a11, a12;
    reg signed [9:0] a20, a21, a22;

    // -------------------------------------------------------------------------
    // Stage 1 (comb -> s1 regs): 9 signed 2x2 cofactors, 3x3 det, normalize |det|
    // -------------------------------------------------------------------------
    wire signed [19:0] p00_a = a11 * a22;
    wire signed [19:0] p00_b = a12 * a21;
    wire signed [20:0] c00   = $signed({p00_a[19], p00_a}) - $signed({p00_b[19], p00_b});

    wire signed [19:0] p01_a = a12 * a20;
    wire signed [19:0] p01_b = a10 * a22;
    wire signed [20:0] c01   = $signed({p01_a[19], p01_a}) - $signed({p01_b[19], p01_b});

    wire signed [19:0] p02_a = a10 * a21;
    wire signed [19:0] p02_b = a11 * a20;
    wire signed [20:0] c02   = $signed({p02_a[19], p02_a}) - $signed({p02_b[19], p02_b});

    wire signed [19:0] p10_a = a02 * a21;
    wire signed [19:0] p10_b = a01 * a22;
    wire signed [20:0] c10   = $signed({p10_a[19], p10_a}) - $signed({p10_b[19], p10_b});

    wire signed [19:0] p11_a = a00 * a22;
    wire signed [19:0] p11_b = a02 * a20;
    wire signed [20:0] c11   = $signed({p11_a[19], p11_a}) - $signed({p11_b[19], p11_b});

    wire signed [19:0] p12_a = a01 * a20;
    wire signed [19:0] p12_b = a00 * a21;
    wire signed [20:0] c12   = $signed({p12_a[19], p12_a}) - $signed({p12_b[19], p12_b});

    wire signed [19:0] p20_a = a01 * a12;
    wire signed [19:0] p20_b = a02 * a11;
    wire signed [20:0] c20   = $signed({p20_a[19], p20_a}) - $signed({p20_b[19], p20_b});

    wire signed [19:0] p21_a = a02 * a10;
    wire signed [19:0] p21_b = a00 * a12;
    wire signed [20:0] c21   = $signed({p21_a[19], p21_a}) - $signed({p21_b[19], p21_b});

    wire signed [19:0] p22_a = a00 * a11;
    wire signed [19:0] p22_b = a01 * a10;
    wire signed [20:0] c22   = $signed({p22_a[19], p22_a}) - $signed({p22_b[19], p22_b});

    // Determinant: max |det| <= 4 * 512^3 = 2^29, fits cleanly in signed 31-bit
    wire signed [30:0] det_t0   = a00 * c00;
    wire signed [30:0] det_t1   = a01 * c01;
    wire signed [30:0] det_t2   = a02 * c02;
    wire signed [30:0] det_full = det_t0 + det_t1 + det_t2;

    wire        det_neg_c = det_full[30];
    wire [29:0] abs_det_c = det_neg_c ? (~det_full[29:0] + 30'd1) : det_full[29:0];
    wire        is_sing_c = (abs_det_c < 30'd16);

    reg [4:0] norm_sh_c;
    always @(*) begin
        if      (abs_det_c[29]) norm_sh_c = 5'd0;
        else if (abs_det_c[28]) norm_sh_c = 5'd1;
        else if (abs_det_c[27]) norm_sh_c = 5'd2;
        else if (abs_det_c[26]) norm_sh_c = 5'd3;
        else if (abs_det_c[25]) norm_sh_c = 5'd4;
        else if (abs_det_c[24]) norm_sh_c = 5'd5;
        else if (abs_det_c[23]) norm_sh_c = 5'd6;
        else if (abs_det_c[22]) norm_sh_c = 5'd7;
        else if (abs_det_c[21]) norm_sh_c = 5'd8;
        else if (abs_det_c[20]) norm_sh_c = 5'd9;
        else if (abs_det_c[19]) norm_sh_c = 5'd10;
        else if (abs_det_c[18]) norm_sh_c = 5'd11;
        else if (abs_det_c[17]) norm_sh_c = 5'd12;
        else if (abs_det_c[16]) norm_sh_c = 5'd13;
        else if (abs_det_c[15]) norm_sh_c = 5'd14;
        else if (abs_det_c[14]) norm_sh_c = 5'd15;
        else if (abs_det_c[13]) norm_sh_c = 5'd16;
        else if (abs_det_c[12]) norm_sh_c = 5'd17;
        else if (abs_det_c[11]) norm_sh_c = 5'd18;
        else if (abs_det_c[10]) norm_sh_c = 5'd19;
        else if (abs_det_c[9])  norm_sh_c = 5'd20;
        else if (abs_det_c[8])  norm_sh_c = 5'd21;
        else if (abs_det_c[7])  norm_sh_c = 5'd22;
        else if (abs_det_c[6])  norm_sh_c = 5'd23;
        else if (abs_det_c[5])  norm_sh_c = 5'd24;
        else if (abs_det_c[4])  norm_sh_c = 5'd25;
        else if (abs_det_c[3])  norm_sh_c = 5'd26;
        else if (abs_det_c[2])  norm_sh_c = 5'd27;
        else if (abs_det_c[1])  norm_sh_c = 5'd28;
        else                    norm_sh_c = 5'd29;
    end

    wire [29:0] norm_det_c = abs_det_c << norm_sh_c;

    // Stage 1 -> Stage 2 pipeline registers
    reg               valid_s1;
    reg               det_neg_s1;
    reg               is_sing_s1;
    reg        [4:0]  norm_sh_s1;
    reg        [29:0] norm_det_s1;
    reg signed [30:0] det_s1;
    reg signed [20:0] adj_s1_0, adj_s1_1, adj_s1_2;
    reg signed [20:0] adj_s1_3, adj_s1_4, adj_s1_5;
    reg signed [20:0] adj_s1_6, adj_s1_7, adj_s1_8;

    // -------------------------------------------------------------------------
    // Stage 2 (comb -> s2 regs): Normalized unrolled restoring divider
    // Computes recip_u = floor(2^(28 + DIV_STEPS) / norm_det_s1)
    // Since norm_det_s1 in [2^29, 2^30 - 1], recip_u in [2^(DIV_STEPS-2), 2^(DIV_STEPS-1)].
    // -------------------------------------------------------------------------
    wire [30:0]          div_rem [0:DIV_STEPS];
    wire [DIV_STEPS-1:0] recip_u;

    assign div_rem[0] = 31'h2000_0000; // 2^29

    genvar gi;
    generate
        for (gi = 0; gi < DIV_STEPS; gi = gi + 1) begin : g_div
            wire [31:0] diff = {1'b0, div_rem[gi]} - {2'b00, norm_det_s1};
            assign recip_u[DIV_STEPS - 1 - gi] = ~diff[31];
            assign div_rem[gi + 1] = diff[31] ? {div_rem[gi][29:0], 1'b0}
                                              : {diff[29:0], 1'b0};
        end
    endgenerate

    wire signed [DIV_STEPS:0] recip_pos = $signed({1'b0, recip_u});
    wire signed [DIV_STEPS:0] recip_s_c = det_neg_s1 ? -recip_pos : recip_pos;

    // Stage 2 -> Stage 3 pipeline registers
    reg                       valid_s2;
    reg                       is_sing_s2;
    reg        [4:0]          norm_sh_s2;
    reg signed [30:0]         det_s2;
    reg signed [DIV_STEPS:0]  recip_s2;
    reg signed [20:0]         adj_s2_0, adj_s2_1, adj_s2_2;
    reg signed [20:0]         adj_s2_3, adj_s2_4, adj_s2_5;
    reg signed [20:0]         adj_s2_6, adj_s2_7, adj_s2_8;

    // -------------------------------------------------------------------------
    // Stage 3 (comb -> output regs): Adjugate * signed reciprocal + shift/round/sat
    //   prod = adj * recip_s2 ~= adj * 2^(28 + DIV_STEPS - norm_sh_s2) / det
    //   Target Q7.8 integer is adj * 2^16 / det = prod / 2^(12 + DIV_STEPS - norm_sh_s2)
    // -------------------------------------------------------------------------
    wire signed [20:0] adj_s2 [0:8];
    assign adj_s2[0] = adj_s2_0; assign adj_s2[1] = adj_s2_1; assign adj_s2[2] = adj_s2_2;
    assign adj_s2[3] = adj_s2_3; assign adj_s2[4] = adj_s2_4; assign adj_s2[5] = adj_s2_5;
    assign adj_s2[6] = adj_s2_6; assign adj_s2[7] = adj_s2_7; assign adj_s2[8] = adj_s2_8;

    localparam [5:0] BASE_RSHIFT = 12 + DIV_STEPS;
    wire [5:0] rshift_m1 = (BASE_RSHIFT - 6'd1) - {1'b0, norm_sh_s2};

    wire signed [15:0] inv_next [0:8];

    generate
        for (gi = 0; gi < 9; gi = gi + 1) begin : g_inv
            wire signed [21 + DIV_STEPS:0] prod    = adj_s2[gi] * recip_s2;
            wire signed [21 + DIV_STEPS:0] sh_full = prod >>> rshift_m1;
            wire signed [36:0]             sh_x2   = sh_full[36:0];
            wire signed [36:0]             rnd     = (sh_x2 + 37'sd1) >>> 1;
            assign inv_next[gi] = is_sing_s2             ? 16'sd0    :
                                  (rnd >  37'sd32767)    ? 16'sh7FFF :
                                  (rnd < -37'sd32768)    ? 16'sh8000 :
                                                           rnd[15:0];
        end
    endgenerate

    // Registered inverse matrix outputs (row-major: 0..8 -> inv00..inv22), signed Q7.8
    reg signed [15:0] inv00, inv01, inv02;
    reg signed [15:0] inv10, inv11, inv12;
    reg signed [15:0] inv20, inv21, inv22;

    always @(posedge clk) begin
        if (rst) begin
            a00 <= 10'sd0; a01 <= 10'sd0; a02 <= 10'sd0;
            a10 <= 10'sd0; a11 <= 10'sd0; a12 <= 10'sd0;
            a20 <= 10'sd0; a21 <= 10'sd0; a22 <= 10'sd0;

            valid_s1    <= 1'b0;
            det_neg_s1  <= 1'b0;
            is_sing_s1  <= 1'b0;
            norm_sh_s1  <= 5'd0;
            norm_det_s1 <= 30'd0;
            det_s1      <= 31'sd0;
            adj_s1_0 <= 21'sd0; adj_s1_1 <= 21'sd0; adj_s1_2 <= 21'sd0;
            adj_s1_3 <= 21'sd0; adj_s1_4 <= 21'sd0; adj_s1_5 <= 21'sd0;
            adj_s1_6 <= 21'sd0; adj_s1_7 <= 21'sd0; adj_s1_8 <= 21'sd0;

            valid_s2   <= 1'b0;
            is_sing_s2 <= 1'b0;
            norm_sh_s2 <= 5'd0;
            det_s2     <= 31'sd0;
            recip_s2   <= {(DIV_STEPS+1){1'b0}};
            adj_s2_0 <= 21'sd0; adj_s2_1 <= 21'sd0; adj_s2_2 <= 21'sd0;
            adj_s2_3 <= 21'sd0; adj_s2_4 <= 21'sd0; adj_s2_5 <= 21'sd0;
            adj_s2_6 <= 21'sd0; adj_s2_7 <= 21'sd0; adj_s2_8 <= 21'sd0;

            inv00 <= 16'sd0; inv01 <= 16'sd0; inv02 <= 16'sd0;
            inv10 <= 16'sd0; inv11 <= 16'sd0; inv12 <= 16'sd0;
            inv20 <= 16'sd0; inv21 <= 16'sd0; inv22 <= 16'sd0;
            det_out   <= 31'd0;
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

            // Stage 1 capture
            valid_s1 <= eval_en;
            if (eval_en) begin
                det_neg_s1  <= det_neg_c;
                is_sing_s1  <= is_sing_c;
                norm_sh_s1  <= norm_sh_c;
                norm_det_s1 <= norm_det_c;
                det_s1      <= det_full;
                // Transpose of cofactor matrix = adjugate
                adj_s1_0 <= c00; adj_s1_1 <= c10; adj_s1_2 <= c20;
                adj_s1_3 <= c01; adj_s1_4 <= c11; adj_s1_5 <= c21;
                adj_s1_6 <= c02; adj_s1_7 <= c12; adj_s1_8 <= c22;
            end

            // Stage 2 capture
            valid_s2 <= valid_s1;
            if (valid_s1) begin
                is_sing_s2 <= is_sing_s1;
                norm_sh_s2 <= norm_sh_s1;
                det_s2     <= det_s1;
                recip_s2   <= recip_s_c;
                adj_s2_0 <= adj_s1_0; adj_s2_1 <= adj_s1_1; adj_s2_2 <= adj_s1_2;
                adj_s2_3 <= adj_s1_3; adj_s2_4 <= adj_s1_4; adj_s2_5 <= adj_s1_5;
                adj_s2_6 <= adj_s1_6; adj_s2_7 <= adj_s1_7; adj_s2_8 <= adj_s1_8;
            end

            // Stage 3 output capture
            if (valid_s2) begin
                inv00     <= inv_next[0];
                inv01     <= inv_next[1];
                inv02     <= inv_next[2];
                inv10     <= inv_next[3];
                inv11     <= inv_next[4];
                inv12     <= inv_next[5];
                inv20     <= inv_next[6];
                inv21     <= inv_next[7];
                inv22     <= inv_next[8];
                det_out   <= det_s2;
                singular  <= is_sing_s2;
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
            default: inv_out = 16'd0;
        endcase
    end

    // Trace of inverse matrix: inv00 + inv11 + inv22 (signed 18-bit Q9.8)
    wire signed [17:0] tr0 = {{2{inv00[15]}}, inv00};
    wire signed [17:0] tr1 = {{2{inv11[15]}}, inv11};
    wire signed [17:0] tr2 = {{2{inv22[15]}}, inv22};
    assign inv_trace = tr0 + tr1 + tr2;

endmodule
