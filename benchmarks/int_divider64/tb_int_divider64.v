// Self-checking TB: corner cases (zero divisor, MIN/-1, all-ones) and random operands of random
// magnitude against the simulator's / and % operators.
`timescale 1ns/1ps
module tb_int_divider64;
    reg clk = 0, rst = 1, in_valid = 0, is_signed = 0; reg [63:0] a = 0, b = 0; wire ov; wire [63:0] q, r;
    always #5 clk = ~clk;
    int_divider64 dut(.clk(clk), .rst(rst), .in_valid(in_valid), .is_signed(is_signed), .a(a), .b(b), .out_valid(ov), .q(q), .r(r));
    reg [63:0] eq, er; integer i, errors = 0; reg signed [63:0] sa, sb;
    reg [63:0] c [0:6];
    task t(input s, input [63:0] x, input [63:0] y);
        begin
            @(negedge clk); in_valid = 1; is_signed = s; a = x; b = y; @(negedge clk); in_valid = 0; a = ~x; b = ~y; @(negedge clk);
            sa = x; sb = y;
            if (y == 0) begin eq = -64'd1; er = x; end
            else if (s && x == 64'h8000000000000000 && &y) begin eq = x; er = 0; end
            else if (s) begin eq = sa / sb; er = sa % sb; end
            else begin eq = x / y; er = x % y; end
            if (!ov || q !== eq || r !== er) begin errors = errors + 1; if (errors < 10) $display("s=%b %h/%h q=%h r=%h exp %h %h", s, x, y, q, r, eq, er); end
        end
    endtask
    integer j;
    initial begin
        c[0] = 0; c[1] = 1; c[2] = {64{1'b1}}; c[3] = 64'h8000000000000000; c[4] = 64'h7fffffffffffffff; c[5] = 3; c[6] = 64'h8000000000000001;
        repeat (3) @(negedge clk); rst = 0;
        for (i = 0; i < 7; i = i + 1) for (j = 0; j < 7; j = j + 1) begin t(0, c[i], c[j]); t(1, c[i], c[j]); end
        for (i = 0; i < 3000; i = i + 1) t($random, {$random, $random} >> ($random & 63), {$random, $random} >> ($random & 63));
        for (i = 0; i < 500; i = i + 1) t(1, -({$random, $random} >> ($random & 63)), {$random, $random} >> ($random & 63));
        if (errors == 0) $display("PASS"); else $display("FAIL %0d errors", errors);
        $finish;
    end
endmodule
