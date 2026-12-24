// Self-checking TB (16 modes): an impulse and noise burst through decaying modes with random
// frequencies, bit-exact against a 64-bit integer model; also checks that the sound decays.
`timescale 1ns/1ps
module tb_modal_synth;
    localparam M = 16;
    logic clk = 0, rst = 1, cwe = 0, iv = 0, ov; logic signed [17:0] cf = 0; logic signed [15:0] f = 0; logic signed [23:0] au;
    always #5 clk = ~clk;
    modal_synth #(.MODES(M)) dut(.clk(clk), .rst(rst), .coef_we(cwe), .coef(cf), .in_valid(iv), .force_in(f), .out_valid(ov), .audio(au));
    longint a1 [0:M-1], a2 [0:M-1], b [0:M-1], y1 [0:M-1], y2 [0:M-1], s, mix; longint q [$];
    int errors = 0, n = 0, peak = 0, tail = 0, v; real r, w;
    always @(posedge clk) if (ov) begin
        if (q.size() == 0 || longint'(au) !== q[0]) begin errors++; if (errors < 5) $display("n%0d %0d exp %0d", n, au, q[0]); end
        void'(q.pop_front()); v = au < 0 ? -au : au;
        if (v > peak) peak = v; if (n > 5800 && v > tail) tail = v; n++;
    end
    task shift(input longint c); cwe = 1; cf = c; @(negedge clk); cwe = 0; endtask
    initial begin
        repeat (20) @(negedge clk); rst = 0;
        for (int m = 0; m < M; m++) begin
            w = 0.05 + 0.15*m; r = 0.997 - 0.0005*m;
            a1[m] = $rtoi(2*r*$cos(w)*65536); a2[m] = $rtoi(r*r*65536); b[m] = 20000 - 900*m; y1[m] = 0; y2[m] = 0;
            shift(b[m]); shift(a2[m]); shift(a1[m]);
        end
        for (int i = 0; i < 6000; i++) begin
            f = (i == 0) ? 32000 : (i > 100 && i < 400) ? ($random % 8000) : 0; iv = 1;
            mix = 0;
            for (int m = 0; m < M; m++) begin
                s = ((a1[m]*y1[m]) >>> 14) - ((a2[m]*y2[m]) >>> 14) + ((b[m]*f) >>> 14);
                y2[m] = y1[m]; y1[m] = s >>> 2; mix += y1[m];
            end
            if (mix > 8388607) mix = 8388607; if (mix < -8388608) mix = -8388608;
            q.push_back(mix);
            @(negedge clk); if (i % 9 == 4) begin iv = 0; f = 'x; @(negedge clk); end
        end
        iv = 0; repeat (20) @(negedge clk);
        if (errors == 0 && n == 6000 && peak > 100000 && tail * 20 < peak) $display("PASS (peak %0d tail %0d)", peak, tail); else $display("FAIL %0d errors n=%0d peak %0d tail %0d", errors, n, peak, tail);
        $finish;
    end
endmodule
