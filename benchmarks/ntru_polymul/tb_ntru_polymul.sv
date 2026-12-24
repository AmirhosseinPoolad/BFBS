// Self-checking TB at full size (N = 821): random dense a and ternary b, multiply-accumulate mode
// and reuse of a loaded b, against a schoolbook cyclic convolution.
`timescale 1ns/1ps
module tb_ntru_polymul;
    localparam N = 821;
    logic clk = 0, rst = 1, bv = 0, av = 0, mac = 0, ar, cv; logic [1:0] bc = 0; logic [11:0] ac = 0, cc;
    always #5 clk = ~clk;
    ntru_polymul dut(.clk(clk), .rst(rst), .b_valid(bv), .b_coef(bc), .a_valid(av), .a_coef(ac), .mac(mac), .a_ready(ar), .c_valid(cv), .c_coef(cc));
    int a [0:N-1], b [0:N-1], c [0:N-1]; int errors = 0, n;
    initial begin
        repeat (4) @(negedge clk); rst = 0;
        for (int i = 0; i < N; i++) c[i] = 0;
        for (int t = 0; t < 6; t++) begin
            for (int i = 0; i < N; i++) a[i] = (t == 0) ? 4095 : ($random & 4095);
            if (t != 3) begin
                for (int i = 0; i < N; i++) begin b[i] = (t == 0) ? 1 : ($random & 32'h7fffffff) % 3 - 1; bv = 1; bc = b[i]; @(negedge clk); end
                bv = 0;
            end
            mac = (t == 2 || t == 5);
            for (int i = 0; i < N; i++) c[i] = mac ? c[i] : 0;
            for (int i = 0; i < N; i++) if (b[i] != 0) for (int j = 0; j < N; j++) c[(i+j) % N] += a[j] * b[i];
            for (int i = 0; i < N; i++) begin
                av = 1; ac = a[i]; while (!ar) @(negedge clk); @(negedge clk);
                if (($random & 7) == 0) begin av = 0; ac = 'x; @(negedge clk); end
            end
            av = 0; n = 0; while (!cv && n < 10) begin @(negedge clk); n++; end
            for (int i = 0; i < N; i++) begin
                if (!cv || cc !== c[i][11:0]) begin errors++; if (errors < 5) $display("t%0d c%0d %h exp %h", t, i, cc, c[i][11:0]); end
                @(negedge clk);
            end
            if (cv) errors++;
            while (!ar) @(negedge clk);
        end
        if (errors == 0) $display("PASS"); else $display("FAIL %0d errors", errors);
        $finish;
    end
endmodule
