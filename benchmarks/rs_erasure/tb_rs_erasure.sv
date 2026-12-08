// Self-checking TB for rs_erasure: random stripes (plus all-zero / all-0xFF / single-byte ones)
// streamed with random gaps; parity checked against a GF(2^8) model in the TB (Cauchy matrix
// recomputed here with field inversion). Then an erasure test: for each stripe 4 random shards
// out of 14 are erased and the data is recovered by solving the 10x10 system in GF(2^8),
// confirming the MDS property of the produced code.
`timescale 1ns/1ps
module tb_rs_erasure;
    localparam int K = 10, M = 4, SW = 512, NB = 64, NS = 12;
    logic clk = 0, rst = 1, in_valid = 0; logic [63:0] in_data = 0;
    logic out_valid, out_first; logic [63:0] out_data;
    always #5 clk = ~clk;
    rs_erasure dut(.*);

    logic [7:0] dat [NS][K][NB], par [NS][M][NB], got [NS][M][NB];
    logic [7:0] C [M][K];
    int errors = 0, so = 0, bo = 0;

    function automatic logic [7:0] gm(logic [7:0] a, logic [7:0] b);
        logic [7:0] r = 0;
        for (int i = 0; i < 8; i++) begin
            if (b[i]) r ^= a;
            a = {a[6:0], 1'b0} ^ (a[7] ? 8'h1D : 8'h00);
        end
        return r;
    endfunction
    function automatic logic [7:0] ginv(logic [7:0] a);
        for (int b = 1; b < 256; b++) if (gm(a, b) == 1) return b;
        return 0;
    endfunction

    // collect output: 32 beats per stripe, parity shard-major, byte 0 in bits [7:0]
    always @(posedge clk) if (out_valid) begin
        for (int q = 0; q < 8; q++) got[so][bo / 8][(bo % 8) * 8 + q] = out_data[q*8 +: 8];
        bo++; if (bo == M * 8) begin bo = 0; so++; end
    end

    initial begin
        for (int i = 0; i < M; i++) for (int j = 0; j < K; j++) C[i][j] = ginv(8'(K + i) ^ 8'(j));
        for (int s = 0; s < NS; s++) for (int j = 0; j < K; j++) for (int n = 0; n < NB; n++)
            dat[s][j][n] = (s == 0) ? 8'h00 : (s == 1) ? 8'hFF : (s == 2) ? ((j == 3 && n == 17) ? 8'h5A : 8'h00) : 8'($urandom);
        for (int s = 0; s < NS; s++) for (int i = 0; i < M; i++) for (int n = 0; n < NB; n++) begin
            logic [7:0] a; a = 0;
            for (int j = 0; j < K; j++) a ^= gm(C[i][j], dat[s][j][n]);
            par[s][i][n] = a;
        end
        repeat (3) @(negedge clk); rst = 0;
        for (int s = 0; s < NS; s++) for (int j = 0; j < K; j++) for (int b = 0; b < 8; b++) begin
            while ($urandom % 4 == 0) begin @(negedge clk); in_valid = 0; end
            @(negedge clk); in_valid = 1;
            for (int q = 0; q < 8; q++) in_data[q*8 +: 8] = dat[s][j][b*8 + q];
        end
        @(negedge clk); in_valid = 0;
        repeat (60) @(negedge clk);
        if (so != NS) begin errors++; $display("got %0d stripes", so); end
        for (int s = 0; s < so; s++) for (int i = 0; i < M; i++) for (int n = 0; n < NB; n++)
            if (got[s][i][n] !== par[s][i][n]) begin errors++; if (errors < 10) $display("stripe %0d parity %0d byte %0d: %h exp %h", s, i, n, got[s][i][n], par[s][i][n]); end
        // erasure decoding with the DUT's parity: pick 10 surviving shards, solve for the data
        for (int s = 0; s < so; s++) begin
            int keep [K]; int nk; logic [7:0] A [K][K+1]; logic [7:0] f, iv; int lost [M];
            for (int e = 0; e < M; e++) begin
                int c; c = $urandom % 14;
                for (int t = 0; t < e; t++) if (lost[t] == c) begin c = (c + 1) % 14; t = -1; end
                lost[e] = c;
            end
            nk = 0;
            for (int c = 0; c < 14 && nk < K; c++) begin
                bit l; l = 0; for (int e = 0; e < M; e++) if (lost[e] == c) l = 1;
                if (!l) keep[nk++] = c;
            end
            for (int n = 0; n < NB; n++) begin
                for (int r = 0; r < K; r++) begin
                    for (int j = 0; j < K; j++) A[r][j] = (keep[r] < K) ? ((keep[r] == j) ? 8'd1 : 8'd0) : C[keep[r] - K][j];
                    A[r][K] = (keep[r] < K) ? dat[s][keep[r]][n] : got[s][keep[r] - K][n];
                end
                for (int col = 0; col < K; col++) begin            // Gauss-Jordan over GF(2^8)
                    int p; p = col; while (A[p][col] == 0) p++;
                    for (int j = 0; j <= K; j++) begin f = A[col][j]; A[col][j] = A[p][j]; A[p][j] = f; end
                    iv = ginv(A[col][col]);
                    for (int j = 0; j <= K; j++) A[col][j] = gm(A[col][j], iv);
                    for (int r = 0; r < K; r++) if (r != col && A[r][col] != 0) begin
                        f = A[r][col];
                        for (int j = 0; j <= K; j++) A[r][j] ^= gm(f, A[col][j]);
                    end
                end
                for (int j = 0; j < K; j++) if (A[j][K] !== dat[s][j][n]) begin errors++; if (errors < 10) $display("stripe %0d: recovery failed", s); end
            end
        end
        if (errors == 0) $display("PASS (%0d stripes, parity exact, erasure recovery ok)", so);
        else $display("FAIL %0d errors", errors);
        $finish;
    end
endmodule
