// Self-checking TB: both RFC 7748 section 5.2 vectors plus 8 cases computed with OpenSSL (via
// Python cryptography): base point, non-canonical u >= p, all-ones scalar, random. Also checks
// that the run time does not depend on the scalar.
`timescale 1ns/1ps
module tb_x25519;
    logic clk = 0, rst = 1, we = 0, st = 0, busy, done; logic [3:0] a = 0; logic [31:0] wd = 0, rd; logic [2:0] ra = 0;
    always #5 clk = ~clk;
    x25519 dut(.clk(clk), .rst(rst), .we(we), .addr(a), .wdata(wd), .start(st), .busy(busy), .done(done), .raddr(ra), .rdata(rd));
    logic [767:0] v [0:9]; logic [767:0] t; int errors = 0, n, n0 = 0;
    initial begin
        $readmemh("vectors.hex", v);
        repeat (3) @(negedge clk); rst = 0;
        for (int i = 0; i < 10; i++) begin
            t = v[i];
            for (int w = 0; w < 8; w++) begin we = 1; a = w; wd = t[512+32*w +: 32]; @(negedge clk); a = 8 + w; wd = t[256+32*w +: 32]; @(negedge clk); end
            we = 0; st = 1; @(negedge clk); st = 0; n = 0;
            while (!done && n < 200000) begin @(negedge clk); n++; end
            if (i == 0) n0 = n; if (n != n0) begin errors++; $display("time varies %0d %0d", n, n0); end
            for (int w = 0; w < 8; w++) begin ra = w; #1 if (rd !== t[32*w +: 32] || ^rd === 1'bx) begin errors++; if (errors < 9) $display("v%0d w%0d %h exp %h", i, w, rd, t[32*w +: 32]); end end
            @(negedge clk);
        end
        if (errors == 0) $display("PASS (10 vectors, %0d clocks each)", n0); else $display("FAIL %0d errors", errors);
        $finish;
    end
endmodule
