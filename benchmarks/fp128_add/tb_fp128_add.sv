// Self-checking TB: 4196 vectors {a, b, result, sub, rm, flags} computed with exact integer
// arithmetic (Python big integers): special-value cross product, near cancellation, alignment
// boundary distances, subnormals, overflow, all five rounding modes.
`timescale 1ns/1ps
module tb_fp128_add;
    logic clk = 0, rst = 1, la = 0, lb = 0, sub = 0, done; logic [2:0] rm = 0; logic [127:0] d = 0, r; logic [3:0] f;
    always #5 clk = ~clk;
    fp128_add dut(.clk(clk), .rst(rst), .load_a(la), .load_b(lb), .sub(sub), .rm(rm), .din(d), .done(done), .res(r), .flags(f));
    logic [391:0] v [0:4195]; logic [391:0] t; int errors = 0;
    initial begin
        $readmemh("vectors.hex", v);
        repeat (3) @(negedge clk); rst = 0;
        for (int i = 0; i < 4196; i++) begin
            t = v[i];
            la = 1; d = t[391:264]; @(negedge clk); la = 0; lb = 1; d = t[263:136]; sub = t[7]; rm = t[6:4]; @(negedge clk);
            lb = 0; d = 'x; @(negedge clk);
            if (!done || r !== t[135:8] || f !== t[3:0]) begin errors++; if (errors < 6) $display("%0d: %h %s %h rm%0d = %h/%b exp %h/%b", i, t[391:264], t[7] ? "-" : "+", t[263:136], rm, r, f, t[135:8], t[3:0]); end
        end
        if (errors == 0) $display("PASS (4196 vectors)"); else $display("FAIL %0d errors", errors);
        $finish;
    end
endmodule
