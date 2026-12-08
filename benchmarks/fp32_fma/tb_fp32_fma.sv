// Self-checking TB for fp32_fma: streams 30000 vectors from gen_vectors.py (exact Fraction
// reference: random/special/subnormal/near-cancellation/overflow operands, all 4 rounding modes)
// one per cycle and compares result bits and flags.
`timescale 1ns/1ps
module tb_fp32_fma;
    localparam int NV = 30000;
    logic clk = 0, in_valid = 0; logic [31:0] a = 0, b = 0, c = 0; logic [1:0] rm = 0;
    logic out_valid; logic [31:0] r; logic [3:0] flags;
    always #5 clk = ~clk;
    fp32_fma dut(.*);
    logic [31:0] va, vb, vc, vr; logic [3:0] vm, vf;
    logic [31:0] ea [NV], er [NV]; logic [3:0] ef [NV];
    int fd, n, chk = 0, errors = 0, k = 0;
    always @(posedge clk) if (out_valid) begin
        if (r !== er[k] || flags !== ef[k]) begin
            errors++;
            if (errors < 15) $display("vec %0d: a %h -> r %h fl %b, exp %h fl %b", k, ea[k], r, flags, er[k], ef[k]);
        end
        k++; chk++;
    end
    initial begin
        fd = $fopen("vectors.hex", "r");
        repeat (2) @(posedge clk);
        for (int i = 0; i < NV; i++) begin
            n = $fscanf(fd, "%h %h %h %h %h %h\n", va, vb, vc, vm, vr, vf);
            ea[i] = va; er[i] = vr; ef[i] = vf;
            @(negedge clk); in_valid = 1; a = va; b = vb; c = vc; rm = vm[1:0];
        end
        @(negedge clk); in_valid = 0;
        repeat (5) @(posedge clk);
        if (errors == 0 && chk == NV) $display("PASS (%0d vectors)", chk);
        else $display("FAIL %0d errors, %0d checked", errors, chk);
        $finish;
    end
endmodule
