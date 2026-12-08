`timescale 1ns/1ps
module tb;
    localparam int N = 32, KMAX = 256;
    logic clk = 0; always #5 clk = ~clk;
    logic rst = 1, ld_valid = 0, ld_sel = 0, start = 0;
    logic [$clog2(KMAX)+$clog2(N/8)-1:0] ld_addr = 0;
    logic [63:0] ld_data = 0; logic [$clog2(KMAX):0] k_len = 0;
    logic busy, done, c_valid; logic [31:0] c_data;
    systolic_mm dut(.*);
    byte A [N][KMAX]; byte B [KMAX][N];
    int C [N][N];
    int errs = 0;
    task automatic run(int K);
        // load
        for (int k = 0; k < K; k++) for (int l = 0; l < N/8; l++) begin
            logic [63:0] wa, wb;
            for (int e = 0; e < 8; e++) begin wa[8*e +: 8] = A[8*l+e][k]; wb[8*e +: 8] = B[k][8*l+e]; end
            @(negedge clk); ld_valid = 1; ld_addr = {k[7:0], l[1:0]};
            ld_sel = 0; ld_data = wa; @(negedge clk); ld_sel = 1; ld_data = wb;
        end
        @(negedge clk); ld_valid = 0;
        for (int i = 0; i < N; i++) for (int j = 0; j < N; j++) begin
            C[i][j] = 0; for (int k = 0; k < K; k++) C[i][j] = C[i][j] + int'(A[i][k]) * int'(B[k][j]); end
        @(negedge clk); k_len = K; start = 1; @(negedge clk); start = 0;
        begin
            int p = N*N - 1;
            while (p >= 0) begin
                @(posedge clk); #1;
                if (c_valid) begin
                    int i = p / N, o = p % N, j = (i % 2 == 0) ? o : N - 1 - o;
                    if (c_data !== C[i][j]) begin
                        errs++; if (errs < 10) $display("FAIL K=%0d C[%0d][%0d]=%0d exp %0d", K, i, j, $signed(c_data), C[i][j]);
                    end
                    p--;
                end
            end
        end
        wait (!busy);
    endtask
    initial begin
        repeat (3) @(negedge clk); rst = 0;
        foreach (A[i, k]) A[i][k] = $urandom;
        foreach (B[k, j]) B[k][j] = $urandom;
        run(5); run(64);
        for (int k = 0; k < 256; k++) for (int i = 0; i < N; i++) begin A[i][k] = -128; B[k][i] = -128; end
        run(256);   // worst-case magnitude: 256 * 16384 = 2^22
        if (errs == 0) $display("PASS"); else $display("FAIL errs=%0d", errs);
        $finish;
    end
endmodule
