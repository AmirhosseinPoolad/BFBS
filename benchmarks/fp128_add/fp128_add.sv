// IEEE 754-2019 binary128 (quadruple precision) adder/subtractor. Operands arrive over one 128-bit
// bus; the addition itself is a single deep combinational path (magnitude swap, sticky alignment,
// add/subtract, leading-zero count, exponent-limited normalization, rounding) between registers.
// All five rounding modes (RISC-V encoding) and full subnormal support; NaN results are canonical.
module fp128_add (
    input  logic         clk,
    input  logic         rst,
    input  logic         load_a,        // operand a
    input  logic         load_b,        // operand b: starts the operation
    input  logic         sub,           // with load_b: a - b
    input  logic [2:0]   rm,            // with load_b: 0 RNE, 1 RTZ, 2 RDN, 3 RUP, 4 RMM
    input  logic [127:0] din,
    output logic         done,
    output logic [127:0] res,
    output logic [3:0]   flags          // {NV, OF, UF, NX}; UF is never raised by an adder
);
    logic [127:0] a, b;
    logic [2:0]   m;
    logic         go;
    always_ff @(posedge clk) begin
        if (load_a) a <= din;
        if (load_b) begin b <= {din[127] ^ sub, din[126:0]}; m <= rm; end
        go <= load_b & ~rst;
        done <= go & ~rst;
    end

    // ---- unpack and order by magnitude
    wire         swap = b[126:0] > a[126:0];
    wire [127:0] x = swap ? b : a;
    wire [127:0] y = swap ? a : b;
    wire [14:0]  ex = x[126:112], ey = y[126:112];
    wire [14:0]  nx = (ex == 0) ? 15'd1 : ex;
    wire [14:0]  ny = (ey == 0) ? 15'd1 : ey;
    wire [115:0] mx = {ex != 0, x[111:0], 3'b000};
    wire [115:0] my = {ey != 0, y[111:0], 3'b000};
    wire         eff_sub = x[127] ^ y[127];

    // ---- align with sticky
    wire [14:0]  shamt = nx - ny;
    wire         far_y  = |shamt[14:7];
    wire [231:0] wide_y = {my, 116'd0} >> shamt[6:0];
    wire [115:0] al   = far_y ? {115'd0, |my} : {wide_y[231:117], wide_y[116] | (|wide_y[115:0])};

    // ---- add or subtract, normalize
    wire [116:0] sum = eff_sub ? {1'b0, mx} - {1'b0, al} : {1'b0, mx} + {1'b0, al};
    logic [6:0] lz;
    always_comb begin
        lz = 7'd116;
        for (int i = 0; i < 116; i++) if (sum[i]) lz = 7'(115 - i);
    end
    wire [14:0]  room = nx - 15'd1;                  // the exponent may not go below 1
    wire [6:0]   ls   = ({8'd0, lz} > room) ? room[6:0] : lz;
    wire [115:0] norm = sum[116] ? {sum[116:2], sum[1] | sum[0]} : sum[115:0] << ls;
    wire [15:0]  e0   = sum[116] ? {1'b0, nx} + 16'd1 : {1'b0, nx} - {9'd0, ls};
    wire [15:0]  e1   = norm[115] ? e0 : 16'd0;      // hidden bit clear: subnormal encoding

    // ---- round
    wire sgn = x[127];
    wire inexact = |norm[2:0];
    logic up;
    always_comb begin
        case (m)
            3'd0:    up = norm[2] & (norm[1] | norm[0] | norm[3]);
            3'd1:    up = 1'b0;
            3'd2:    up = inexact & sgn;
            3'd3:    up = inexact & ~sgn;
            default: up = norm[2];
        endcase
    end
    wire [127:0] mag = {e1, norm[114:3]} + {127'd0, up};
    wire         ovf = mag[127:112] >= 16'h7fff;
    wire         to_inf = (m == 3'd0) | (m == 3'd4) | (m == 3'd2 & sgn) | (m == 3'd3 & ~sgn);

    // ---- special operands
    wire a_nan = (&a[126:112]) & (|a[111:0]);
    wire b_nan = (&b[126:112]) & (|b[111:0]);
    wire snan  = (a_nan & ~a[111]) | (b_nan & ~b[111]);
    wire a_inf = (&a[126:112]) & ~(|a[111:0]);
    wire b_inf = (&b[126:112]) & ~(|b[111:0]);
    wire bad   = a_inf & b_inf & (a[127] ^ b[127]);
    always_ff @(posedge clk) begin
        if (a_nan | b_nan | bad) begin
            res <= {1'b0, 15'h7fff, 1'b1, 111'd0}; flags <= {snan | bad, 3'b000};
        end else if (a_inf | b_inf) begin
            res <= {a_inf ? a[127] : b[127], 15'h7fff, 112'd0}; flags <= 4'd0;
        end else if (sum == '0) begin
            res <= {eff_sub ? (m == 3'd2) : sgn, 127'd0}; flags <= 4'd0;
        end else if (ovf) begin
            res <= to_inf ? {sgn, 15'h7fff, 112'd0} : {sgn, 15'h7ffe, {112{1'b1}}}; flags <= 4'b0101;
        end else begin
            res <= {sgn, mag[126:0]}; flags <= {3'b000, inexact};
        end
    end
endmodule
