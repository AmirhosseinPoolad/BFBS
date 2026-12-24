// Self-checking TB: corner and random operands against the simulator's 256-bit product.
`timescale 1ns/1ps
module tb_wallace_mul128;
    logic clk = 0, rst = 1, la = 0, lb = 0, hi = 0, done; logic [127:0] din = 0, dout;
    always #5 clk = ~clk;
    wallace_mul128 dut(.clk(clk), .rst(rst), .load_a(la), .load_b(lb), .din(din), .hi_sel(hi), .dout(dout), .done(done));
    int errors = 0; logic [127:0] c [0:5]; logic [255:0] e, g; int n;
    task t(input logic [127:0] x, input logic [127:0] y);
        @(negedge clk); la = 1; din = x; @(negedge clk); la = 0; lb = 1; din = y; @(negedge clk); lb = 0; din = 0;
        n = 0; while (!done && n < 10) begin @(negedge clk); n++; end
        hi = 0; #1 g[127:0] = dout; hi = 1; #1 g[255:128] = dout;
        e = {128'd0, x} * {128'd0, y};
        if (g !== e || n > 5) begin errors++; if (errors < 5) $display("%h * %h = %h exp %h", x, y, g, e); end
    endtask
    initial begin
        c[0] = 0; c[1] = 1; c[2] = '1; c[3] = {1'b1, 127'd0}; c[4] = {64{2'b10}}; c[5] = {64{2'b01}};
        repeat (4) @(negedge clk); rst = 0;
        for (int i = 0; i < 6; i++) for (int j = 0; j < 6; j++) t(c[i], c[j]);
        for (int i = 0; i < 400; i++) t({$random, $random, $random, $random} >> ($random & 127), {$random, $random, $random, $random});
        if (errors == 0) $display("PASS"); else $display("FAIL %0d errors", errors);
        $finish;
    end
endmodule
