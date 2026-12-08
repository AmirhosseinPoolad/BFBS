// Self-checking TB for black_scholes: 4 scenario engines, a book of 40 random European calls
// and puts (S 20..300, K 0.7..1.3 S, T 0.03..3 y, sigma 0.08..0.6, signed quantities), and
// scenarios with spot/vol/rate shifts. Each scenario's portfolio value is compared with a
// double-precision Black-Scholes reference (normal CDF by Abramowitz-Stegun 26.2.17, error
// < 1e-7) on the quantized inputs: |hw - ref| <= 2e-5 * sum(|qty| * S) + 0.01.
`timescale 1ns/1ps
module tb_black_scholes;
    localparam NS = 4, SW = 2, BAW = 6, NOPT = 40;
    reg clk = 0, rst = 1;
    always #5 clk = ~clk;
    reg book_we = 0, sc_we = 0, start = 0;
    reg [BAW-1:0] book_addr = 0; reg [2:0] book_word = 0; reg [31:0] book_data = 0;
    reg [SW-1:0] sc_idx = 0, rd_idx = 0; reg [1:0] sc_sel = 0; reg [31:0] sc_data = 0;
    wire busy; wire [63:0] rd_data;
    black_scholes #(.NS(NS), .SW(SW), .BAW(BAW)) dut(.clk(clk), .rst(rst), .book_we(book_we),
        .book_addr(book_addr), .book_word(book_word), .book_data(book_data), .sc_we(sc_we), .sc_idx(sc_idx),
        .sc_sel(sc_sel), .sc_data(sc_data), .nopt(NOPT[BAW:0]), .start(start), .busy(busy),
        .rd_idx(rd_idx), .rd_data(rd_data));

    integer qs [0:NOPT-1], qk [0:NOPT-1], qt [0:NOPT-1], qg [0:NOPT-1], qn [0:NOPT-1], pt [0:NOPT-1];
    integer sds [0:NS-1], sdv [0:NS-1], srt [0:NS-1];
    integer seed, i, e, errors;
    real S, K, T, sg, r, d1, d2, c, p, val, scale, hw, worst, err;

    function real phi(input real x);         // standard normal CDF
        real t, y, ax;
        begin
            ax = (x < 0) ? -x : x;
            t = 1.0 / (1.0 + 0.2316419 * ax);
            y = 1.0 - 0.3989422804014327 * $exp(-ax*ax/2) *
                t * (0.319381530 + t * (-0.356563782 + t * (1.781477937 + t * (-1.821255978 + t * 1.330274429))));
            phi = (x < 0) ? 1.0 - y : y;
        end
    endfunction
    function real rnd(input real lo, input real hi);
        rnd = lo + (hi - lo) * ({$random(seed)} % 100000) / 100000.0;
    endfunction

    task wr(input integer kind, input integer a, input integer w, input integer d);
        begin
            @(negedge clk);
            if (kind == 0) begin book_we = 1; book_addr = a; book_word = w; book_data = d; end
            else begin sc_we = 1; sc_idx = a; sc_sel = w; sc_data = d; end
            @(negedge clk); book_we = 0; sc_we = 0;
        end
    endtask

    initial begin
        seed = 3; errors = 0; worst = 0;
        repeat (3) @(negedge clk); rst = 0;
        for (i = 0; i < NOPT; i = i + 1) begin
            S = rnd(20, 300); qs[i] = $rtoi(S * 65536.0);
            qk[i] = $rtoi(S * rnd(0.7, 1.3) * 65536.0);
            qt[i] = $rtoi(rnd(0.03, 3.0) * 16777216.0);
            qg[i] = $rtoi(rnd(0.08, 0.6) * 268435456.0);
            qn[i] = $random(seed) % 101; pt[i] = {$random(seed)} % 2;
            wr(0, i, 0, qs[i]); wr(0, i, 1, qk[i]); wr(0, i, 2, qt[i]); wr(0, i, 3, qg[i]);
            wr(0, i, 4, (pt[i] << 16) | (qn[i] & 16'hffff));
        end
        sds[0] = 0;     sdv[0] = 0;                  srt[0] = $rtoi(0.03 * 268435456.0);
        sds[1] = 6554;  sdv[1] = 0;                  srt[1] = $rtoi(0.03 * 268435456.0);
        sds[2] = -9830; sdv[2] = $rtoi(0.05 * 268435456.0); srt[2] = $rtoi(0.01 * 268435456.0);
        sds[3] = 0;     sdv[3] = -$rtoi(0.03 * 268435456.0); srt[3] = $rtoi(0.06 * 268435456.0);
        for (e = 0; e < NS; e = e + 1) begin
            wr(1, e, 0, sds[e] & 16'hffff); wr(1, e, 1, sdv[e]); wr(1, e, 2, srt[e]);
        end
        @(negedge clk); start = 1; @(negedge clk); start = 0;
        @(negedge clk); while (busy) @(negedge clk);
        for (e = 0; e < NS; e = e + 1) begin
            val = 0; scale = 0;
            for (i = 0; i < NOPT; i = i + 1) begin
                S = (qs[i] * (65536.0 + sds[e]) / 65536.0) / 65536.0;
                K = qk[i] / 65536.0; T = qt[i] / 16777216.0;
                sg = (qg[i] + sdv[e]) / 268435456.0; r = srt[e] / 268435456.0;
                d1 = ($ln(S / K) + (r + sg*sg/2) * T) / (sg * $sqrt(T)); d2 = d1 - sg * $sqrt(T);
                c = S * phi(d1) - K * $exp(-r*T) * phi(d2);
                p = c - S + K * $exp(-r*T);
                val = val + qn[i] * (pt[i] ? p : c);
                scale = scale + ((qn[i] < 0) ? -qn[i] : qn[i]) * S;
            end
            rd_idx = e; @(negedge clk); @(negedge clk); @(negedge clk);
            hw = $signed(rd_data) / 65536.0;
            err = (hw - val) / scale; if (err < 0) err = -err;
            if (err > worst) worst = err;
            $display("scenario %0d: hw %f ref %f (rel to book %e)", e, hw, val, err);
            if ((hw - val > 2e-5 * scale + 0.01) || (val - hw > 2e-5 * scale + 0.01)) begin
                errors = errors + 1; $display("FAIL scenario %0d", e);
            end
        end
        if (errors == 0) $display("PASS (%0d options x %0d scenarios, worst error %e of book notional)", NOPT, NS, worst);
        else $display("FAIL: %0d errors", errors);
        $finish;
    end
endmodule
