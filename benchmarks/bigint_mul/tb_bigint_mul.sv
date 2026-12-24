// Self-checking TB: random, all-ones and sparse 512-bit operands against the simulator's product.
`timescale 1ns/1ps
module tb_bigint_mul;
    logic clk = 0, rst = 1, iv = 0, ov; logic [63:0] aw, bw, pw; logic [7:0] it = 0, ot;
    always #5 clk = ~clk;
    bigint_mul dut(.clk(clk), .rst(rst), .in_valid(iv), .a_word(aw), .b_word(bw), .in_tag(it), .out_valid(ov), .p_word(pw), .out_tag(ot));
    logic [511:0] a, b; logic [1023:0] e, g; int errors = 0, k, n;
    initial begin
        repeat (20) @(negedge clk); rst = 0;
        for (int t = 0; t < 60; t++) begin
            for (int i = 0; i < 16; i++) begin a[32*i +: 32] = $random; b[32*i +: 32] = $random; end
            if (t == 0) begin a = '1; b = '1; end
            if (t == 1) begin a = 1; b = '1; end
            if (t == 2) begin a = {1'b1, 511'd0}; b = a; end
            if (t % 7 == 3) a = a >> 200;
            for (int i = 0; i < 8; i++) begin
                @(negedge clk); iv = 1; aw = a[64*i +: 64]; bw = b[64*i +: 64]; it = t;
                if ($random & 1) begin @(negedge clk); iv = 0; aw = 'x; end
            end
            @(negedge clk); iv = 0;
            e = {512'd0, a} * {512'd0, b};
            n = 0; while (!ov && n < 40) begin @(negedge clk); n++; end
            for (int i = 0; i < 16; i++) begin g[64*i +: 64] = pw; if (!ov || ot !== t[7:0]) errors++; @(negedge clk); end
            if (ov) errors++;
            if (g !== e) begin errors++; if (errors < 4) $display("t%0d\n%h exp\n%h", t, g, e); end
        end
        if (errors == 0) $display("PASS"); else $display("FAIL %0d errors", errors);
        $finish;
    end
endmodule
