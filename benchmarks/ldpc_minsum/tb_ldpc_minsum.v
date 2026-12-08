// Self-checking TB for ldpc_minsum at Z = 32 (n = 192): 7 noisy frames (AWGN, sigma 0.5..1.2)
// from gen_vectors.py, which encodes with the QC code and runs a bit-exact offset min-sum
// model. For every frame the success flag, iteration count and all decoded bits must match
// (frames that fail to converge are checked too).
`timescale 1ns/1ps
module tb_ldpc_minsum;
    localparam Z = 32, NV = 6 * Z, IMAX = 20, AW = 5, RW = 3;
    reg clk = 0, rst = 1;
    always #5 clk = ~clk;
    reg llr_we = 0, start = 0; reg [AW-1:0] llr_addr = 0; reg [47:0] llr_data = 0; reg [RW-1:0] rd_addr = 0;
    wire done, ok; wire [4:0] iters; wire [31:0] rd_data;
    ldpc_minsum #(.Z(Z), .IMAX(IMAX), .AW(AW), .RW(RW)) dut(.clk(clk), .rst(rst), .llr_we(llr_we),
        .llr_addr(llr_addr), .llr_data(llr_data), .start(start), .done(done), .ok(ok), .iters(iters),
        .rd_addr(rd_addr), .rd_data(rd_data));
    reg [31:0] fv [0:100000];
    integer nf, f, p, b, w, errors, nok;
    initial begin
        $readmemh("frames_32.hex", fv);
        nf = fv[0]; p = 1; errors = 0; nok = 0;
        repeat (3) @(negedge clk); rst = 0;
        for (f = 0; f < nf; f = f + 1) begin
            for (b = 0; b < NV / 8; b = b + 1) begin
                llr_we = 1; llr_addr = b;
                for (w = 0; w < 8; w = w + 1) llr_data[6*w +: 6] = fv[p + 2 + 8*b + w];
                @(negedge clk);
            end
            llr_we = 0; start = 1; @(negedge clk); start = 0;
            @(negedge clk); while (!done) @(negedge clk);
            if (ok !== fv[p][0] || iters !== fv[p + 1]) begin
                errors = errors + 1; $display("FAIL frame %0d: ok %0d iters %0d, exp %0d %0d", f, ok, iters, fv[p], fv[p + 1]);
            end
            for (w = 0; w < NV / 32; w = w + 1) begin
                rd_addr = w; @(negedge clk);
                if (rd_data !== fv[p + 2 + NV + w]) begin
                    errors = errors + 1; $display("FAIL frame %0d word %0d: %h exp %h", f, w, rd_data, fv[p + 2 + NV + w]);
                end
            end
            $display("frame %0d: ok %0d after %0d iterations", f, ok, iters);
            nok = nok + ok;
            p = p + 2 + NV + NV / 32;
        end
        if (errors == 0) $display("PASS (%0d frames, %0d converged, bit-exact vs model)", nf, nok);
        else $display("FAIL: %0d errors", errors);
        $finish;
    end
endmodule
