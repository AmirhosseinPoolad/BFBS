// Self-checking TB: two 40x24 random frames with input gaps through real Gabor kernels (computed
// here from the Gabor formula, quantized to 8 bits) against a direct 2D correlation.
`timescale 1ns/1ps
module tb_gabor_bank;
    localparam W = 40, H = 24, K = 9;
    logic clk = 0, rst = 1, cwe = 0, iv = 0, sof = 0, ov; logic [1:0] cs = 0, oo; logic signed [7:0] cf = 0; logic [7:0] px = 0; logic [15:0] om, oe;
    always #5 clk = ~clk;
    gabor_bank dut(.clk(clk), .rst(rst), .width_m1(11'd39), .coef_we(cwe), .coef_sel(cs), .coef(cf), .in_valid(iv), .in_sof(sof), .in_pix(px),
                   .out_valid(ov), .out_orient(oo), .out_mag(om), .out_energy(oe));
    integer ker [0:3][0:80]; integer img [0:W*H-1];
    integer qm [$], qo [$], qe [$]; integer errors = 0, n = 0;
    real th, xr, yr, x, y, g;
    integer s [0:3]; integer best, bo, en, t;
    always @(posedge clk) if (ov) begin
        if (qm.size() == 0) errors++;
        else begin
            if (int'(om) !== qm[0] || int'(oo) !== qo[0] || int'(oe) !== qe[0]) begin errors++; if (errors < 5) $display("n%0d %0d %0d %0d exp %0d %0d %0d", n, om, oo, oe, qm[0], qo[0], qe[0]); end
            void'(qm.pop_front()); void'(qo.pop_front()); void'(qe.pop_front());
        end
        n++;
    end
    initial begin
        repeat (20) @(negedge clk); rst = 0;
        for (int f = 0; f < 4; f++) begin
            th = f * 3.14159265358979 / 4;
            for (int i = 0; i < 81; i++) begin
                x = (i % 9) - 4; y = (i / 9) - 4; xr = x * $cos(th) + y * $sin(th); yr = -x * $sin(th) + y * $cos(th);
                g = $exp(-(xr*xr + 0.25*yr*yr) / (2*2.5*2.5)) * $cos(2*3.14159265358979*xr/5.0) * 127;
                ker[f][i] = $rtoi(g);
                @(negedge clk); cwe = 1; cs = f; cf = ker[f][i];
            end
        end
        @(negedge clk); cwe = 0;
        for (int fr = 0; fr < 2; fr++) begin
            for (int i = 0; i < W*H; i++) img[i] = (fr == 1) ? ((((i % W) + (i / W)) % 5 < 2) ? 255 : ($random & 15)) : ($random & 255);
            for (int r = 8; r < H; r++) for (int c = 8; c < W; c++) begin
                best = -1; en = 0;
                for (int f = 0; f < 4; f++) begin
                    t = 0;
                    for (int i = 0; i < 81; i++) t += ker[f][i] * img[(r-8+i/9)*W + c-8+i%9];
                    if (t < 0) t = -t;
                    s[f] = t; en += t;
                end
                bo = 0; for (int f = 1; f < 4; f++) if (s[f] > s[bo]) bo = f;
                best = s[bo] >> 4; if (best > 65535) best = 65535;
                en = en >> 6; if (en > 65535) en = 65535;
                qm.push_back(best); qo.push_back(bo); qe.push_back(en);
            end
            for (int i = 0; i < W*H; i++) begin
                @(negedge clk); iv = 1; sof = (i == 0); px = img[i];
                if (($random & 7) == 0) begin @(negedge clk); iv = 0; px = 'x; end
            end
            @(negedge clk); iv = 0;
        end
        repeat (30) @(negedge clk);
        if (errors == 0 && n == 2*(W-8)*(H-8)) $display("PASS (%0d windows)", n); else $display("FAIL %0d errors, %0d windows", errors, n);
        $finish;
    end
endmodule
