// Self-checking TB for ima_adpcm: 16 channels of test audio (sines of different frequencies
// and amplitudes, full-scale square waves that drive the predictor into clamping, silence and
// noise) interleaved round-robin with occasional idle cycles; every code vs a behavioural model
// of the IMA ADPCM reference encoder (per-channel predictor/index), plus a clr in the middle.
`timescale 1ns/1ps
module tb_ima_adpcm;
    localparam NCH = 16, NS = 1500;
    reg clk = 0, rst = 1, in_valid = 0, clr = 0; reg [3:0] in_ch = 0; reg [15:0] in_pcm = 0;
    wire out_valid; wire [3:0] out_ch, out_code;
    always #5 clk = ~clk;
    ima_adpcm dut(.clk(clk), .rst(rst), .in_valid(in_valid), .in_ch(in_ch), .in_pcm(in_pcm), .clr(clr),
                  .out_valid(out_valid), .out_ch(out_ch), .out_code(out_code));

    integer steps [0:88];
    integer pred [0:NCH-1], idx [0:NCH-1];
    integer exp_code [0:NCH*NS*2-1]; integer exp_ch [0:NCH*NS*2-1];
    integer nexp = 0, nout = 0, errors = 0, s, c, k, smp, d, st, code, vp;
    integer itab [0:7];
    real pi;

    function integer enc(input integer ch, input integer x);
        begin
            st = steps[idx[ch]]; d = x - pred[ch]; code = 0;
            if (d < 0) begin code = 8; d = -d; end
            vp = st >> 3;
            if (d >= st) begin code = code | 4; d = d - st; vp = vp + st; end
            st = st >> 1;
            if (d >= st) begin code = code | 2; d = d - st; vp = vp + st; end
            st = st >> 1;
            if (d >= st) begin code = code | 1; vp = vp + st; end
            if (code & 8) pred[ch] = pred[ch] - vp; else pred[ch] = pred[ch] + vp;
            if (pred[ch] > 32767) pred[ch] = 32767; if (pred[ch] < -32768) pred[ch] = -32768;
            idx[ch] = idx[ch] + itab[code & 7];
            if (idx[ch] < 0) idx[ch] = 0; if (idx[ch] > 88) idx[ch] = 88;
            enc = code;
        end
    endfunction

    always @(posedge clk) begin
        #1;
        if (out_valid) begin
            if (out_code !== exp_code[nout][3:0] || out_ch !== exp_ch[nout][3:0]) begin
                errors = errors + 1;
                if (errors < 10) $display("out %0d ch %0d: code %0d exp ch %0d code %0d", nout, out_ch, out_code, exp_ch[nout], exp_code[nout]);
            end
            nout = nout + 1;
        end
    end

    initial begin
        pi = 3.14159265358979;
        $readmemh("steps.hex", steps);
        itab[0] = -1; itab[1] = -1; itab[2] = -1; itab[3] = -1; itab[4] = 2; itab[5] = 4; itab[6] = 6; itab[7] = 8;
        for (c = 0; c < NCH; c = c + 1) begin pred[c] = 0; idx[c] = 0; end
        repeat (3) @(negedge clk); rst = 0;
        repeat (NCH + 3) @(negedge clk);
        for (s = 0; s < NS; s = s + 1) begin
            if (s == 700) begin
                @(negedge clk); in_valid = 0; clr = 1; @(negedge clk); clr = 0; repeat (NCH + 4) @(negedge clk);
                for (c = 0; c < NCH; c = c + 1) begin pred[c] = 0; idx[c] = 0; end
            end
            for (c = 0; c < NCH; c = c + 1) begin
                case (c % 4)
                    0: smp = $rtoi(30000.0 * $sin(2.0 * pi * s * (c + 1) / 97.0));
                    1: smp = ((s / (5 + c)) % 2) ? 32767 : -32768;
                    2: smp = (s % 300 < 100) ? 0 : $rtoi(8000.0 * $sin(2.0 * pi * s / 23.0)) + ($random % 500);
                    default: smp = ($random % 20000);
                endcase
                @(negedge clk);
                in_valid = ($urandom % 10 != 0);
                if (in_valid) begin
                    in_ch = c; in_pcm = smp;
                    exp_code[nexp] = enc(c, smp); exp_ch[nexp] = c; nexp = nexp + 1;
                end else c = c - 1;
            end
        end
        @(negedge clk); in_valid = 0;
        repeat (6) @(negedge clk);
        if (errors == 0 && nout == nexp) $display("PASS (%0d samples encoded)", nout);
        else $display("FAIL %0d errors, %0d/%0d outputs", errors, nout, nexp);
        $finish;
    end
endmodule
