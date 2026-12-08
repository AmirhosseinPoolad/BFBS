// 3D vector normalization unit (graphics normals / lighting, robotics direction vectors).
// Input: signed 16-bit x, y, z. Output: length L = floor(sqrt(x^2 + y^2 + z^2)) and the unit vector
// n = v / L in signed Q1.15 (|n_i| = floor(|v_i| * 2^15 / L), saturated to 32767), zero flag for
// the null vector. Datapath: three squarers and a 3-input sum, a fully unrolled 16-stage
// digit-by-digit integer square root, and three fully unrolled 16-stage restoring dividers, all
// in one combinational stage between input and output registers (latency 2).
module vec3_normalize (
    input  wire        clk,
    input  wire        in_valid,
    input  wire [15:0] x, y, z,
    output reg         out_valid,
    output reg  [15:0] len,
    output reg  [15:0] nx, ny, nz,
    output reg         zero
);
    reg [15:0] rx, ry, rz; reg rv;
    always @(posedge clk) begin rx <= x; ry <= y; rz <= z; rv <= in_valid; end

    function [15:0] absv(input [15:0] v); absv = v[15] ? -v : v; endfunction

    // integer square root of a 32-bit value (restoring, one result bit per stage)
    function [15:0] isqrt(input [31:0] v);
        reg [33:0] rem; reg [17:0] root, trial; integer i;
        begin
            rem = 0; root = 0;
            for (i = 15; i >= 0; i = i - 1) begin
                rem = {rem[31:0], v[2*i+1 -: 2]};
                trial = {root[15:0], 2'b01};
                if (rem >= trial) begin rem = rem - trial; root = {root[16:0], 1'b1}; end
                else root = {root[16:0], 1'b0};
            end
            isqrt = root[15:0];
        end
    endfunction

    // floor(a * 2^15 / d) for a <= d (16 quotient bits, restoring)
    function [15:0] fdiv(input [15:0] a, input [15:0] d);
        reg [31:0] r; reg [16:0] q; integer i; reg [31:0] num;
        begin
            num = {1'b0, a, 15'b0}; r = 0; q = 0;
            for (i = 31; i >= 0; i = i - 1) begin
                r = {r[30:0], num[i]};
                if (r >= {16'b0, d}) begin r = r - {16'b0, d}; q = {q[15:0], 1'b1}; end
                else q = {q[15:0], 1'b0};
            end
            fdiv = (q > 17'd32767) ? 16'd32767 : q[15:0];
        end
    endfunction

    wire [15:0] ax = absv(rx), ay = absv(ry), az = absv(rz);
    wire [31:0] l2 = ax * ax + ay * ay + az * az;
    wire [15:0] l  = isqrt(l2);
    wire [15:0] qx = fdiv(ax, l), qy = fdiv(ay, l), qz = fdiv(az, l);
    always @(posedge clk) begin
        out_valid <= rv;
        len  <= l;
        zero <= (l == 0);
        nx <= (l == 0) ? 16'd0 : (rx[15] ? -qx : qx);
        ny <= (l == 0) ? 16'd0 : (ry[15] ? -qy : qy);
        nz <= (l == 0) ? 16'd0 : (rz[15] ? -qz : qz);
    end
endmodule
