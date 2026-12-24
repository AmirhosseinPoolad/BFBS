// Self-checking TB (8 channels): bit-exact comparison with a behavioural model over 1500 frames of
// a noisy tone, plus a physical check that the recovered amplitude and phase match the tone.
`timescale 1ns/1ps
module tb_lockin_array;
    localparam CH = 8;
    logic clk = 0, rst = 1, frame = 0, tw = 0, gw = 0, rd = 0, rv; logic [CH-1:0] sdi = 0; logic [31:0] freq = 32'h0A3D70A4;
    logic [9:0] wa = 0; logic signed [15:0] wd = 0; logic [31:0] ri, rq;
    always #5 clk = ~clk;
    lockin_array #(.CH(CH)) dut(.clk(clk), .rst(rst), .sdi(sdi), .frame(frame), .freq(freq), .tab_we(tw), .gain_we(gw), .waddr(wa), .wdata(wd), .rd(rd), .rd_valid(rv), .rd_i(ri), .rd_q(rq));
    integer tab [0:1023], gain [0:CH-1], smp [0:CH-1];
    longint y [0:CH-1][0:1][0:1]; longint in, d, p; logic [31:0] acc = 0; int errors = 0; real a, ph, am, pe; int x, k;
    real pi = 3.14159265358979;
    initial begin
        repeat (20) @(negedge clk);
        for (int i = 0; i < 1024; i++) begin tab[i] = $rtoi(32767.0 * $sin(2*pi*i/1024)); tw = 1; wa = i; wd = tab[i]; @(negedge clk); end
        tw = 0;
        for (int c = 0; c < CH; c++) begin gain[c] = 32767 - 1500*c; gw = 1; wd = gain[c]; @(negedge clk); end
        gw = 0; rst = 0; @(negedge clk);
        for (int c = 0; c < CH; c++) for (int q = 0; q < 2; q++) for (int o = 0; o < 2; o++) y[c][q][o] = 0;
        for (int f = 0; f < 1500; f++) begin
            for (int c = 0; c < CH; c++) smp[c] = $rtoi((4000.0 + 2000*c) * $sin(2*pi*(f*freq/4294967296.0) + 0.3*c)) + ($random % 1000);
            for (int b = 15; b >= 0; b--) begin
                for (int c = 0; c < CH; c++) sdi[c] = smp[c][b];
                frame = (b == 15); @(negedge clk);
            end
            frame = 0; repeat (f % 3 == 0 ? 6 : 5) @(negedge clk);
            for (int c = 0; c < CH; c++) begin
                x = (smp[c] * gain[c]) >>> 15;
                for (int q = 0; q < 2; q++) begin
                    k = (acc[31:22] + (q ? 0 : 256)) & 1023;
                    in = x * tab[k];
                    for (int o = 0; o < 2; o++) begin d = in - (y[c][q][o] >>> 6); in = y[c][q][o] >>> 6; y[c][q][o] = y[c][q][o] + d; end
                end
            end
            acc = acc + freq;
            if (f % 100 == 99) begin
                repeat (4) @(negedge clk);
                rd = 1; @(negedge clk); rd = 0;
                for (int c = 0; c < CH; c++) begin
                    p = y[c][0][1] >>> 6; d = y[c][1][1] >>> 6;
                    if (!rv || ri !== p[31:0] || rq !== d[31:0]) begin errors++; if (errors < 5) $display("f%0d c%0d %h %h exp %h %h", f, c, ri, rq, p[31:0], d[31:0]); end
                    if (f == 1499) begin
                        am = 2.0 * $sqrt(1.0*p*p + 1.0*d*d) / 32767.0; a = (4000.0 + 2000*c) * gain[c] / 32768.0;
                        ph = $atan2(1.0*p, 1.0*d); pe = ph - 0.3*c; 
                        if (am < 0.9*a || am > 1.1*a || pe > 0.1 || pe < -0.1) begin errors++; $display("c%0d amp %f exp %f phase err %f", c, am, a, pe); end
                    end
                    @(negedge clk);
                end
                if (rv) errors++;
            end
        end
        if (errors == 0) $display("PASS"); else $display("FAIL %0d errors", errors);
        $finish;
    end
endmodule
