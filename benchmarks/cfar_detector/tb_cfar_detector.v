// Self-checking TB for cfar_detector: range lines of exponential-like clutter with a clutter
// edge and injected point targets (some closely spaced), all three CFAR modes and two alphas;
// every valid output (det, CUT, range) is compared with a model computing the reference sums
// directly from the line, and every injected strong target must be detected in CA mode.
`timescale 1ns/1ps
module tb_cfar_detector;
    localparam NREF = 32, NG = 4, L = 2 * (NREF + NG) + 1, CUT = NREF + NG, LEN = 400, NL = 12;
    reg clk = 0, rst = 1, sop = 0; reg [15:0] x = 0, alpha = 0; reg [1:0] mode = 0;
    wire out_valid, det; wire [15:0] cut_out, range;
    always #5 clk = ~clk;
    cfar_detector dut(.clk(clk), .rst(rst), .sop(sop), .x(x), .alpha(alpha), .mode(mode),
                      .out_valid(out_valid), .det(det), .cut_out(cut_out), .range(range));

    integer line [0:NL-1][0:LEN-1];
    integer tgt [0:NL-1][0:LEN-1];
    integer ln, i, k, errors = 0, nout = 0, ndet = 0, nt = 0, nhit = 0, cl, cr;
    integer slead, slag, ssel, nsel, r, e_det;
    reg [38:0] l39, r39;

    always @(posedge clk) begin
        #1;
        if (out_valid) begin
            r = range;                         // CUT index in line `cl`
            slead = 0; slag = 0;
            for (k = 1; k <= NREF; k = k + 1) begin slead = slead + line[cl][r + NG + k]; slag = slag + line[cl][r - NG - k]; end
            case (mode)
                1: begin ssel = (slead > slag) ? slead : slag; nsel = NREF; end
                2: begin ssel = (slead < slag) ? slead : slag; nsel = NREF; end
                default: begin ssel = slead + slag; nsel = 2 * NREF; end
            endcase
            l39 = line[cl][r] * 256 * nsel; r39 = alpha * ssel;
            e_det = l39 > r39;
            if (cut_out !== line[cl][r] || det !== e_det) begin
                errors = errors + 1;
                if (errors < 10) $display("line %0d range %0d: cut %0d det %b exp cut %0d det %0d", cl, r, cut_out, det, line[cl][r], e_det);
            end
            if (det) ndet = ndet + 1;
            if (tgt[cl][r] && mode == 0) begin nt = nt + 1; if (det) nhit = nhit + 1; end
            nout = nout + 1;
        end
    end

    initial begin
        for (ln = 0; ln < NL; ln = ln + 1)
            for (i = 0; i < LEN; i = i + 1) begin
                line[ln][i] = 200 + ($urandom % 400) * (1 + ($urandom % 4 == 0)) + ((i > 200) ? 1500 : 0);
                tgt[ln][i] = 0;
                if (i % 97 == 50 || i == 300 || i == 304) begin line[ln][i] = line[ln][i] + 12000 + ($urandom % 2000); tgt[ln][i] = 1; end
            end
        repeat (3) @(negedge clk); rst = 0;
        for (ln = 0; ln < NL; ln = ln + 1) begin
            mode = ln % 3; alpha = (ln < 6) ? 16'd1024 : 16'd1600;   // 4.0 / 6.25
            for (i = 0; i < LEN; i = i + 1) begin
                @(negedge clk); sop = (i == 0); x = line[ln][i]; cl = ln;
            end
            // a short gap of junk cells between lines (not part of any line)
        end
        @(negedge clk); sop = 1; x = 0; @(negedge clk); sop = 0;
        repeat (5) @(negedge clk);
        if (errors == 0 && nhit == nt && nt > 0) $display("PASS (%0d cells, %0d detections, %0d/%0d targets in CA mode)", nout, ndet, nhit, nt);
        else $display("FAIL %0d errors, targets %0d/%0d", errors, nhit, nt);
        $finish;
    end
endmodule
