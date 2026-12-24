// Self-checking TB (3 lanes, full N = 1024): three 128-byte blocks run concurrently; expected ROMix
// outputs come from a Python model validated against hashlib.scrypt (first block is the PBKDF2
// output for password "password", salt "NaCl").
`timescale 1ns/1ps
module tb_scrypt_core;
    logic clk = 0, rst = 1, iv = 0, st = 0, os = 0; logic [1:0] ln = 0; logic [31:0] iw = 0, ow; logic [2:0] busy;
    always #5 clk = ~clk;
    scrypt_core #(.LANES(3)) dut(.clk(clk), .rst(rst), .lane(ln), .in_valid(iv), .in_word(iw), .start(st), .out_shift(os), .out_word(ow), .busy(busy));
    logic [31:0] v [0:191]; int errors = 0, n = 0;
    initial begin
        $readmemh("vectors.hex", v);
        repeat (3) @(negedge clk); rst = 0;
        for (int l = 0; l < 3; l++) begin
            ln = l; for (int i = 0; i < 32; i++) begin iv = 1; iw = v[64*l+i]; @(negedge clk); end
            iv = 0; st = 1; @(negedge clk); st = 0;
        end
        while (busy != 0 && n < 40000) begin @(negedge clk); n++; end
        for (int l = 0; l < 3; l++) begin
            ln = l; for (int i = 0; i < 32; i++) begin
                #1 if (ow !== v[64*l+32+i]) begin errors++; if (errors < 5) $display("lane %0d word %0d %h exp %h", l, i, ow, v[64*l+32+i]); end
                os = 1; @(negedge clk);
            end
            os = 0;
        end
        if (errors == 0 && busy == 0) $display("PASS (%0d clocks)", n); else $display("FAIL %0d errors busy=%b", errors, busy);
        $finish;
    end
endmodule
