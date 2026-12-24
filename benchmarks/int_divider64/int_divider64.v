// Single-cycle 64/64-bit integer divider: a fully unrolled restoring array (one subtract-and-select
// row per quotient bit) between input and output registers, for signed and unsigned operands, with
// RISC-V semantics for division by zero (q = -1, r = a) and signed overflow (q = a, r = 0).
module int_divider64 #(parameter W = 64) (
    input  wire         clk,
    input  wire         rst,
    input  wire         in_valid,
    input  wire         is_signed,
    input  wire [W-1:0] a,
    input  wire [W-1:0] b,
    output reg          out_valid,
    output reg  [W-1:0] q,
    output reg  [W-1:0] r
);
    reg [W-1:0] ua, ub, a_r;
    reg         neg_q, neg_r, bz, v;
    always @(posedge clk) begin
        v     <= in_valid && !rst;
        a_r   <= a;
        ua    <= (is_signed && a[W-1]) ? -a : a;
        ub    <= (is_signed && b[W-1]) ? -b : b;
        neg_q <= is_signed && (a[W-1] ^ b[W-1]);
        neg_r <= is_signed && a[W-1];
        bz    <= (b == {W{1'b0}});
    end

    wire [W-1:0] rem [0:W];
    wire [W-1:0] quo;
    assign rem[0] = {W{1'b0}};
    genvar i;
    generate for (i = 0; i < W; i = i + 1) begin : row
        wire [W:0] sh   = {rem[i], ua[W-1-i]};
        wire [W:0] diff = sh - {1'b0, ub};
        // rem < b always holds, so sh < 2b and the borrow is the sign of the difference
        assign quo[W-1-i] = ~diff[W];
        assign rem[i+1]   = diff[W] ? sh[W-1:0] : diff[W-1:0];
    end endgenerate

    always @(posedge clk) begin
        out_valid <= v && !rst;
        q <= bz ? {W{1'b1}} : neg_q ? -quo : quo;
        r <= bz ? a_r       : neg_r ? -rem[W] : rem[W];
    end
endmodule
