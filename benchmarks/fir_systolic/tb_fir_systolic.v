`timescale 1ns/1ps
module tb;
    localparam T = 32, NS = 600, LAT = T + 3;
    reg clk = 0; always #5 clk = ~clk;
    reg rst = 1, cwe = 0, iv = 0; reg [5:0] ca = 0;
    reg signed [23:0] cd = 0, x = 0; wire yv; wire signed [23:0] y;
    fir_systolic dut(clk, rst, cwe, ca, cd, iv, x, yv, y);
    reg signed [23:0] h [0:T-1]; reg signed [23:0] xs [0:NS-1];
    integer i, k, n, errs = 0, nout = 0, gap;
    reg signed [63:0] acc, r;
    function signed [23:0] ref_y(input integer nn);
        integer kk; reg signed [63:0] s;
        begin s = 0;
            for (kk = 0; kk < T; kk = kk + 1) if (nn - kk >= 0) s = s + h[kk] * xs[nn - kk];
            s = (s + (64'sd1 <<< 22)) >>> 23;
            if (s > 64'sd8388607) s = 8388607; else if (s < -64'sd8388608) s = -8388608;
            ref_y = s[23:0];
        end
    endfunction
    initial begin
        for (k = 0; k < T; k = k + 1) h[k] = $random % 2000000;   // mix of signs
        h[10] = 24'sh7FFFFF; h[11] = 24'sh7FFFFF; h[12] = 24'sh7FFFFF; // force saturation on loud input
        for (n = 0; n < NS; n = n + 1)
            xs[n] = (n < 300) ? ($random % 4000000) : ((n % 7 < 3) ? 24'sh7FFFF0 : -24'sh7FFFF0);
        repeat (2) @(negedge clk); rst = 0;
        for (k = 0; k < T; k = k + 1) begin cwe = 1; ca = k; cd = h[k]; @(negedge clk); end
        cwe = 0;
        // feed samples with random bubbles; flush with zeros
        n = 0;
        while (n < NS + LAT) begin
            gap = ($random & 3) == 0;
            iv = !gap; x = (n < NS) ? xs[n] : 0;
            @(posedge clk); #1;
            if (iv) begin
                if (n - LAT >= 0 && n - LAT < NS) begin
                    if (y !== ref_y(n - LAT)) begin errs = errs + 1;
                        if (errs < 8) $display("FAIL n=%0d y=%0d exp %0d", n - LAT, y, ref_y(n - LAT)); end
                    nout = nout + 1;
                end
                n = n + 1;
            end
            @(negedge clk);
        end
        if (errs == 0 && nout == NS) $display("PASS"); else $display("FAIL errs=%0d nout=%0d", errs, nout);
        $finish;
    end
endmodule
