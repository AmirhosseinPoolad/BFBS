// Self-checking TB: the three Random123 known-answer vectors for philox4x32-10, then 3000 blocks
// with gaps in `req` against a behavioural model.
`timescale 1ns/1ps
module tb_philox_rng;
    reg clk = 0, rst = 1, start = 0, req = 0; reg [63:0] key, stream, first;
    wire valid; wire [127:0] rnd;
    always #5 clk = ~clk;
    philox_rng dut(.clk(clk), .rst(rst), .start(start), .key(key), .stream(stream), .first(first),
                   .req(req), .valid(valid), .rnd(rnd));
    function [127:0] model(input [127:0] ctr, input [63:0] k);
        reg [31:0] a, b, c, d, k0, k1; reg [63:0] p, q; integer i;
        begin
            {d, c, b, a} = ctr; {k1, k0} = k;
            for (i = 0; i < 10; i = i + 1) begin
                p = 64'hD2511F53 * a; q = 64'hCD9E8D57 * c;
                a = q[63:32] ^ b ^ k0; b = q[31:0]; c = p[63:32] ^ d ^ k1; d = p[31:0];
                k0 = k0 + 32'h9E3779B9; k1 = k1 + 32'hBB67AE85;
            end
            model = {d, c, b, a};
        end
    endfunction
    integer errors = 0, n = 0, i; reg [63:0] idx; reg [127:0] kat; reg use_kat = 0; reg [127:0] e;
    always @(posedge clk) if (valid) begin
        e = use_kat ? kat : model({stream, idx}, key);
        if (rnd !== e) begin errors = errors + 1; if (errors < 5) $display("got %h exp %h", rnd, e); end
        idx = idx + 1; n = n + 1;
    end
    task go(input [127:0] c, input [63:0] k);
        begin @(negedge clk); start = 1; {stream, first} = c; key = k; idx = c[63:0]; @(negedge clk); start = 0; repeat (2) @(negedge clk); end
    endtask
    task one(input [127:0] c, input [63:0] k, input [127:0] x);
        begin go(c, k); use_kat = 1; kat = x; req = 1; @(negedge clk); req = 0; repeat (30) @(negedge clk); use_kat = 0; end
    endtask
    initial begin
        repeat (30) @(negedge clk); rst = 0;
        one(128'h0, 64'h0, 128'h9b00dbd8_bc57ac4c_e169c58d_6627e8d5);
        one({128{1'b1}}, {64{1'b1}}, 128'h6d5451fd_a20bc7c6_41c83b0e_408f276d);
        one(128'h03707344_13198a2e_85a308d3_243f6a88, 64'h299f31d0_a4093822, 128'h24126ea1_5001e420_94fdcceb_d16cfe09);
        go({$random, $random, 32'h0, 32'hFFFFFF00}, {$random, $random});
        for (i = 0; i < 4000; i = i + 1) begin req = ($random & 3) != 0; @(negedge clk); end
        req = 0; repeat (30) @(negedge clk);
        if (errors == 0 && n > 2500) $display("PASS (%0d blocks)", n); else $display("FAIL %0d errors, %0d blocks", errors, n);
        $finish;
    end
endmodule
