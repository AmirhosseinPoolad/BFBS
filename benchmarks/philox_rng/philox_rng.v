// Philox4x32-10 counter-based random number generator (Salmon et al., "Parallel random numbers:
// as easy as 1, 2, 3", SC'11), the generator used by Random123, NumPy, TensorFlow and CUDA for
// Monte Carlo work. Fully pipelined: one 128-bit block per clock, two pipeline stages per round
// (multiply, then mix), latency 21 clocks. The counter is {stream, index}: `start` loads key,
// stream and first index, then the index increments on every accepted request.
module philox_rng (
    input  wire         clk,
    input  wire         rst,
    input  wire         start,
    input  wire [63:0]  key,          // {k1, k0}
    input  wire [63:0]  stream,       // {c3, c2}
    input  wire [63:0]  first,        // {c1, c0} of the first block
    input  wire         req,          // produce one block
    output wire         valid,
    output wire [127:0] rnd           // {x3, x2, x1, x0}
);
    localparam [31:0] M0 = 32'hD2511F53, M1 = 32'hCD9E8D57;
    localparam [31:0] W0 = 32'h9E3779B9, W1 = 32'hBB67AE85;

    reg [63:0] key_r, stream_r, index;
    always @(posedge clk)
        if (start) begin key_r <= key; stream_r <= stream; index <= first; end
        else if (req) index <= index + 64'd1;

    // round key schedule: constant for a run, so it is registered once and not pipelined
    wire [31:0]  c [0:10][0:3];
    wire [10:0]  v;
    reg  [127:0] in_r;
    reg          in_v;
    always @(posedge clk) begin
        in_r <= {stream_r, index};
        in_v <= req && !start && !rst;
    end
    assign {c[0][3], c[0][2], c[0][1], c[0][0]} = in_r;
    assign v[0] = in_v;

    genvar r;
    generate for (r = 0; r < 10; r = r + 1) begin : rnd_g
        reg [31:0] k0, k1;                      // key + r * Weyl constant
        reg [63:0] p0, p1;
        reg [31:0] c1, c3, x0, x1, x2, x3;
        reg        v1, v2;
        always @(posedge clk) begin
            k0 <= key_r[31:0]  + W0 * r;
            k1 <= key_r[63:32] + W1 * r;
            p0 <= M0 * {32'd0, c[r][0]};
            p1 <= M1 * {32'd0, c[r][2]};
            c1 <= c[r][1]; c3 <= c[r][3];
            x0 <= p1[63:32] ^ c1 ^ k0;
            x1 <= p1[31:0];
            x2 <= p0[63:32] ^ c3 ^ k1;
            x3 <= p0[31:0];
            v1 <= v[r] && !rst;
            v2 <= v1 && !rst;
        end
        assign c[r+1][0] = x0; assign c[r+1][1] = x1;
        assign c[r+1][2] = x2; assign c[r+1][3] = x3;
        assign v[r+1] = v2;
    end endgenerate
    assign rnd   = {c[10][3], c[10][2], c[10][1], c[10][0]};
    assign valid = v[10];
endmodule
