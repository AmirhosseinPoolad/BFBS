// Self-checking TB (4 rows x 8 lanes): random FP8 tiles incl. subnormals, cancellation and NaNs.
// The reference sums exact products in double precision (all sums fit in 53 bits) and rounds to
// binary32 through its own scaling and nearest-even logic.
`timescale 1ns/1ps
module tb_fp8_matmul;
    localparam R = 4, L = 8;
    logic clk = 0, rst = 1, we = 0, xv = 0, xf = 0, xl = 0, xr, yv; logic [9:0] ws = 0, xb = 0; logic [1:0] wr = 0, yr; logic [0:0] ww = 0; logic [31:0] wd = 0, y; logic [63:0] x = 0;
    always #5 clk = ~clk;
    fp8_matmul #(.ROWS(R), .LANES(L)) dut(.clk(clk), .rst(rst), .w_we(we), .w_slice(ws), .w_row(wr), .w_word(ww), .w_data(wd),
        .x_valid(xv), .x_first(xf), .x_last(xl), .x_base(xb), .x(x), .x_ready(xr), .y_valid(yv), .y_row(yr), .y(y));
    logic [7:0] w [0:4*64*8-1]; logic [7:0] xs [0:64*8-1];
    function real dec(input logic [7:0] v);
        real m; int e;
        begin
            e = v[6:3]; m = v[2:0];
            if (e == 0) m = m / 512.0; else begin m = (8.0 + m) / 1024.0; while (e > 0) begin m = m * 2; e--; end end   // 2^(e-7) (1+f/8)
            dec = v[7] ? -m : m;
        end
    endfunction
    function [31:0] f32(input real r);
        real a, f; longint k; int e;
        begin
            if (r == 0) f32 = 0;
            else begin
                a = r < 0 ? -r : r; e = 127;
                while (a >= 2) begin a = a / 2; e++; end
                while (a < 1) begin a = a * 2; e--; end
                a = a * 8388608.0; k = $rtoi(a); if ($itor(k) > a) k--; f = a - k;
                if (f > 0.5 || (f == 0.5 && k[0])) k++;
                if (k == 16777216) begin k = 8388608; e++; end
                f32 = {r < 0, e[7:0], k[22:0]};
            end
        end
    endfunction
    function logic [7:0] rnd(input int mode);
        logic [7:0] v; v = $random;
        if (mode == 1) v[6:3] = 0; if (mode == 2) v[6:3] = 4'd14; if (mode != 3 && &v[6:0]) v[0] = 0;
        return v;
    endfunction
    real s [0:R-1]; logic bad [0:R-1]; logic [31:0] e; int errors = 0, n = 0, len, base, c; logic [7:0] a, b;
    initial begin
        repeat (20) @(negedge clk); rst = 0;
        for (int t = 0; t < 150; t++) begin
            len = 1 + ($random & 31); base = $random & 511;
            for (int i = 0; i < len*L; i++) xs[i] = rnd(t % 4);
            for (int r = 0; r < R; r++) for (int i = 0; i < len*L; i++) w[r*512+i] = rnd(t % 3);
            if (t % 5 == 0 && len > 1) for (int r = 0; r < R; r++) for (int i = 0; i < L; i++) begin w[r*512+L+i] = w[r*512+i]; xs[L+i] = xs[i] ^ 8'h80; end
            for (int r = 0; r < R; r++) begin
                s[r] = 0; bad[r] = 0;
                for (int i = 0; i < len*L; i++) begin a = xs[i]; b = w[r*512+i]; if (&a[6:0] || &b[6:0]) bad[r] = 1; else s[r] = s[r] + dec(a) * dec(b); end
                for (int i = 0; i < len*L; i += 4) begin
                    we = 1; ws = base + i / L; wr = r; ww = (i / 4) & 1; wd = {w[r*512+i+3], w[r*512+i+2], w[r*512+i+1], w[r*512+i]}; @(negedge clk);
                end
            end
            we = 0;
            for (int i = 0; i < len; i++) begin
                while (!xr) @(negedge clk);
                xv = 1; xf = (i == 0); xl = (i == len-1); xb = base; for (int k = 0; k < L; k++) x[8*k +: 8] = xs[i*L+k];
                @(negedge clk); xv = 0; xl = 0; if ($random & 1) begin x = 'x; @(negedge clk); end
            end
            c = 0;
            for (int g = 0; g < 60 && c < R; g++) begin
                if (yv) begin
                    e = bad[c] ? 32'h7fc00000 : f32(s[c]);
                    if (yr !== c[1:0] || y !== e) begin errors++; if (errors < 6) $display("t%0d r%0d %h exp %h (%f)", t, c, y, e, s[c]); end
                    c++; n++;
                end
                @(negedge clk);
            end
            if (c != R) errors++;
        end
        if (errors == 0 && n == 600) $display("PASS (%0d results)", n); else $display("FAIL %0d errors n=%0d", errors, n);
        $finish;
    end
endmodule
