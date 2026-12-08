// Dual-mode CORDIC unit (rotation / vectoring), fully unrolled: all ITER micro-rotations are one
// combinational chain between the input and output registers (one result per cycle, latency 2).
//
//   mode 0 (rotation):  rotates (x, y) by angle z    -> x', y' = K * R(z) (x, y), z' ~ 0
//                       e.g. x = round(2^15 / K'), y = 0 gives cos/sin of z (scaled)
//   mode 1 (vectoring): rotates (x, y) onto the x axis -> x' = K * |(x, y)|, y' ~ 0,
//                       z' = z + atan2(y, x)
//   K = prod sqrt(1 + 2^-2i) ~ 1.6468 (CORDIC gain, not compensated).
// Angles: 16-bit two's complement, full circle = 2^16 (0x4000 = 90 deg). Coordinates: signed
// 16-bit in, signed 18-bit out (room for the gain). Internally x/y carry FRAC extra fraction
// bits and z has 22 bits (full circle = 2^22); outputs are rounded.
// Quadrant pre-rotation: rotation mode folds |z| > 90 deg by negating (x, y) and adding 180 deg;
// vectoring mode folds x < 0 the same way, so all four quadrants converge.
module cordic_unit #(
    parameter int ITER = 18,
    parameter int FRAC = 4
) (
    input  logic               clk,
    input  logic               rst,
    input  logic               in_valid,
    input  logic               in_mode,
    input  logic signed [15:0] in_x,
    input  logic signed [15:0] in_y,
    input  logic signed [15:0] in_z,
    output logic               out_valid,
    output logic               out_mode,
    output logic signed [17:0] out_x,
    output logic signed [17:0] out_y,
    output logic signed [15:0] out_z
);
    localparam int W  = 16 + FRAC + 2;     // x/y: 2 integer guard bits for the gain
    localparam int ZW = 22;                // full circle = 2^ZW

    // round(atan(2^-i) / (2 pi) * 2^22)
    function automatic logic [ZW-1:0] atan_lut(input int i);
        case (i)
            0: atan_lut = 22'd524288;
            1: atan_lut = 22'd309505;
            2: atan_lut = 22'd163534;
            3: atan_lut = 22'd83012;
            4: atan_lut = 22'd41667;
            5: atan_lut = 22'd20854;
            6: atan_lut = 22'd10430;
            7: atan_lut = 22'd5215;
            8: atan_lut = 22'd2608;
            9: atan_lut = 22'd1304;
            10: atan_lut = 22'd652;
            11: atan_lut = 22'd326;
            12: atan_lut = 22'd163;
            13: atan_lut = 22'd81;
            14: atan_lut = 22'd41;
            15: atan_lut = 22'd20;
            16: atan_lut = 22'd10;
            17: atan_lut = 22'd5;
            18: atan_lut = 22'd3;
            19: atan_lut = 22'd1;
            default: atan_lut = '0;
        endcase
    endfunction

    // input registers
    logic               v0, m0;
    logic signed [15:0] x0, y0, z0;
    always_ff @(posedge clk) begin
        v0 <= !rst && in_valid;
        m0 <= in_mode; x0 <= in_x; y0 <= in_y; z0 <= in_z;
    end

    // quadrant fold + ITER micro-rotations (one combinational chain)
    logic signed [W-1:0]  xs [ITER+1], ys [ITER+1];   // per-stage wires (not registers)
    logic        [ZW-1:0] zs [ITER+1];
    logic signed [W-1:0]  xi, yi;
    logic        [ZW-1:0] zi;
    logic                 fold;
    assign xi   = W'(x0) <<< FRAC;                    // sign-extended (x0 is signed)
    assign yi   = W'(y0) <<< FRAC;
    assign zi   = {z0, {(ZW - 16){1'b0}}};
    assign fold = m0 ? x0[15] : (z0[15] ^ z0[14]);    // vectoring: x < 0; rotation: |z| > 90 deg
    assign xs[0] = fold ? -xi : xi;
    assign ys[0] = fold ? -yi : yi;
    assign zs[0] = fold ? zi + (ZW'(1) << (ZW - 1)) : zi;
    for (genvar i = 0; i < ITER; i++) begin : g_it
        // counter-clockwise when vectoring with y < 0, or rotating with z >= 0
        wire pos = m0 ? ys[i][W-1] : !zs[i][ZW-1];
        wire signed [W-1:0] xsh = xs[i] >>> i, ysh = ys[i] >>> i;
        assign xs[i+1] = pos ? xs[i] - ysh : xs[i] + ysh;
        assign ys[i+1] = pos ? ys[i] + xsh : ys[i] - xsh;
        assign zs[i+1] = pos ? zs[i] - atan_lut(i) : zs[i] + atan_lut(i);
    end

    // output registers (rounded)
    logic signed [W-1:0]  xr, yr;
    logic        [ZW-1:0] zr;
    assign xr = xs[ITER] + W'(1 << (FRAC - 1));
    assign yr = ys[ITER] + W'(1 << (FRAC - 1));
    assign zr = zs[ITER] + ZW'(1 << (ZW - 17));
    always_ff @(posedge clk) begin
        out_valid <= !rst && v0;
        out_mode  <= m0;
        out_x     <= 18'(xr >>> FRAC);
        out_y     <= 18'(yr >>> FRAC);
        out_z     <= zr[ZW-1 -: 16];
    end
endmodule
