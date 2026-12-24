// Self-checking TB: the GB/T 32907 standard vector (as keystream of counter block = plaintext),
// then 4 keys x 63 blocks from a Python model
// (itself checked against the standard's 1- and 1,000,000-iteration vectors), one with a carry out of the low counter byte.
`timescale 1ns/1ps
module tb_sm4_ctr;
    reg clk = 0, rst = 1, kw = 0, iw = 0, iv = 0; reg [127:0] d = 0; wire rdy, ov; wire [127:0] q;
    always #5 clk = ~clk;
    sm4_ctr dut(.clk(clk), .rst(rst), .key_we(kw), .iv_we(iw), .ready(rdy), .in_valid(iv), .din(d), .out_valid(ov), .dout(q));
    reg [255:0] v [0:255]; reg [127:0] e [0:511]; integer wr = 0, n = 0, errors = 0, t, i;
    always @(posedge clk) if (ov) begin
        if (q !== e[n] || ^q === 1'bx) begin errors = errors + 1; if (errors < 5) $display("%0d: %h exp %h", n, q, e[n]); end
        n = n + 1;
    end
    task setup(input [127:0] k, input [127:0] c);
        begin kw = 1; d = k; @(negedge clk); kw = 0; iw = 1; d = c; @(negedge clk); iw = 0; while (!rdy) @(negedge clk); end
    endtask
    initial begin
        $readmemh("vectors.hex", v);
        repeat (40) @(negedge clk); rst = 0; @(negedge clk);
        setup(128'h0123456789abcdeffedcba9876543210, 128'h0123456789abcdeffedcba9876543210);
        e[0] = 128'h681edf34d206965e86b3e94f536e4246; wr = 1; iv = 1; d = 0; @(negedge clk); iv = 0; repeat (40) @(negedge clk);
        for (t = 0; t < 4; t = t + 1) begin
            setup(v[64*t][255:128], v[64*t][127:0]);
            for (i = 1; i < 64; i = i + 1) begin
                iv = 1; d = v[64*t+i][255:128]; e[wr] = v[64*t+i][127:0]; wr = wr + 1; @(negedge clk);
                if (i % 7 == 3) begin iv = 0; d = 128'hx; @(negedge clk); end
            end
            iv = 0; repeat (40) @(negedge clk);
        end
        if (errors == 0 && n == 253) $display("PASS (%0d blocks)", n); else $display("FAIL %0d errors n=%0d", errors, n);
        $finish;
    end
endmodule
