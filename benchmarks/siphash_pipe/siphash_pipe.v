// SipHash-2-4 (Aumasson & Bernstein) of fixed 16-byte keys, the keyed hash used to protect hash
// tables against collision flooding. Fully pipelined, one hash per clock: 10 SipRounds of two
// half-round stages each (3 message blocks x 2 compression rounds + 4 finalization rounds).
// `bucket` is the hash reduced to a table index by taking the low BUCKET_W bits.
module siphash_pipe #(parameter BUCKET_W = 20) (
    input  wire                 clk,
    input  wire                 rst,
    input  wire                 key_we,      // load the 128-bit secret from data
    input  wire                 in_valid,
    input  wire [127:0]         data,        // little endian: byte 0 = data[7:0]
    output wire                 out_valid,
    output wire [63:0]          hash,
    output wire [BUCKET_W-1:0]  bucket
);
    localparam NR = 10;
    reg [127:0] k;
    always @(posedge clk) if (key_we) k <= data;

    reg  [63:0] m0_r, m1_r;
    reg  [63:0] i0, i1, i2, i3;
    reg         iv;
    always @(posedge clk) begin
        i0 <= k[63:0]   ^ 64'h736f6d6570736575;
        i1 <= k[127:64] ^ 64'h646f72616e646f6d;
        i2 <= k[63:0]   ^ 64'h6c7967656e657261;
        i3 <= k[127:64] ^ 64'h7465646279746573 ^ data[63:0];
        m0_r <= data[63:0]; m1_r <= data[127:64];
        iv <= in_valid && !rst;
    end

    wire [63:0] a [0:NR], b [0:NR], c [0:NR], d [0:NR];
    wire [63:0] m0 [0:NR], m1 [0:NR];
    wire [NR:0] v;
    assign a[0] = i0; assign b[0] = i1; assign c[0] = i2; assign d[0] = i3;
    assign m0[0] = m0_r; assign m1[0] = m1_r; assign v[0] = iv;

    genvar r;
    generate for (r = 0; r < NR; r = r + 1) begin : g
        // message words are only carried as far as they are needed
        reg [63:0] a1, b1, c1, d1, a2, b2, c2, d2, ma1, ma2, mb1, mb2;
        reg        v1, v2;
        wire [63:0] s0 = a[r] + b[r];
        wire [63:0] s2 = c[r] + d[r];
        wire [63:0] t2 = c1 + b1;
        wire [63:0] t0 = a1 + d1;
        wire [63:0] x3 = {d1[42:0], d1[63:43]} ^ t0;
        always @(posedge clk) begin
            // first half: v0+=v1; v1<<<13; v1^=v0; v0<<<32;  v2+=v3; v3<<<16; v3^=v2
            a1 <= {s0[31:0], s0[63:32]};
            b1 <= {b[r][50:0], b[r][63:51]} ^ s0;
            c1 <= s2;
            d1 <= {d[r][47:0], d[r][63:48]} ^ s2;
            // second half: v0+=v3; v3<<<21; v3^=v0;  v2+=v1; v1<<<17; v1^=v2; v2<<<32
            // plus the XOR of the message word that closes / opens a block
            a2 <= t0 ^ (r == 1 ? ma1 : r == 3 ? mb1 : r == 5 ? 64'h1000000000000000 : 64'd0);
            b2 <= {b1[46:0], b1[63:47]} ^ t2;
            c2 <= {t2[31:0], t2[63:32]} ^ (r == 5 ? 64'hff : 64'd0);
            d2 <= x3 ^ (r == 1 ? mb1 : r == 3 ? 64'h1000000000000000 : 64'd0);
            ma1 <= m0[r]; ma2 <= ma1; mb1 <= m1[r]; mb2 <= mb1;
            v1 <= v[r] && !rst; v2 <= v1 && !rst;
        end
        assign a[r+1] = a2; assign b[r+1] = b2; assign c[r+1] = c2; assign d[r+1] = d2;
        assign m0[r+1] = ma2; assign m1[r+1] = mb2; assign v[r+1] = v2;
    end endgenerate

    reg [63:0] h; reg hv;
    always @(posedge clk) begin h <= a[NR] ^ b[NR] ^ c[NR] ^ d[NR]; hv <= v[NR] && !rst; end
    assign hash = h; assign out_valid = hv; assign bucket = h[BUCKET_W-1:0];
endmodule
