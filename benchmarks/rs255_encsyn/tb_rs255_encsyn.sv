// Self-checking TB for rs255_encsyn. For each of NCW random messages: encode through the DUT
// (random input gaps), check the pass-through and the parity against a reference long division
// of m(x) x^16 by g(x) (g rebuilt from its roots in the TB), and that the codeword vanishes at
// alpha^0..alpha^15. Then inject 0..10 random symbol errors, run the syndrome checker and compare
// all 16 syndromes (read back through syn_sel) and syn_err with direct evaluation r(alpha^j).
`timescale 1ns/1ps
module tb_rs255_encsyn;
    localparam int N = 255, K = 239, NP = 16, NCW = 60;
    reg clk = 0, rst = 1;
    always #5 clk = ~clk;

    reg        enc_in_valid, dec_in_valid;
    reg  [7:0] enc_in_sym, dec_in_sym;
    reg  [3:0] syn_sel;
    wire       enc_in_ready, enc_out_valid, enc_out_last, syn_valid, syn_err;
    wire [7:0] enc_out_sym, syn_val;

    rs255_encsyn dut(.clk(clk), .rst(rst), .enc_in_valid(enc_in_valid), .enc_in_sym(enc_in_sym),
        .enc_in_ready(enc_in_ready), .enc_out_valid(enc_out_valid), .enc_out_sym(enc_out_sym),
        .enc_out_last(enc_out_last), .dec_in_valid(dec_in_valid), .dec_in_sym(dec_in_sym),
        .syn_valid(syn_valid), .syn_err(syn_err), .syn_sel(syn_sel), .syn_val(syn_val));

    reg [7:0] expt [0:254], msg [0:K-1], cw [0:N-1], rx [0:N-1], gpoly [0:NP], rem [0:N-1], esyn [0:NP-1];
    integer seed, c, i, j, nout, errors, nerr, last_seen, nsyn, saw_err;

    function [7:0] gmul(input [7:0] a, input [7:0] b);
        integer k; reg [7:0] x; begin
            gmul = 0; x = a;
            for (k = 0; k < 8; k = k + 1) begin
                if (b[k]) gmul = gmul ^ x;
                x = {x[6:0], 1'b0} ^ (x[7] ? 8'h1d : 8'h00);
            end
        end
    endfunction
    function [7:0] gpow(input integer e);   // alpha^e from the table
        gpow = expt[e % 255];
    endfunction

    // capture encoder output
    always @(posedge clk) if (enc_out_valid) begin
        if (nout < N) cw[nout] = enc_out_sym;
        if (enc_out_last !== (nout == N - 1)) begin
            errors = errors + 1;
            if (errors < 10) $display("FAIL cw%0d: last flag at symbol %0d", c, nout);
        end
        nout = nout + 1;
    end
    always @(posedge clk) if (syn_valid) begin nsyn = nsyn + 1; saw_err = syn_err; end

    initial begin
        seed = 11; errors = 0;
        enc_in_valid = 0; dec_in_valid = 0; enc_in_sym = 0; dec_in_sym = 0; syn_sel = 0;
        expt[0] = 1;
        for (i = 1; i < 255; i = i + 1) expt[i] = gmul(expt[i-1], 2);
        // g(x) = prod (x + alpha^i), coefficient index = degree
        for (i = 0; i <= NP; i = i + 1) gpoly[i] = 0;
        gpoly[0] = 1;
        for (i = 0; i < NP; i = i + 1)
            for (j = i + 1; j >= 0; j = j - 1)
                gpoly[j] = (j > 0 ? gpoly[j-1] : 8'd0) ^ gmul(gpoly[j], gpow(i));
        repeat (3) @(negedge clk); rst = 0;
        for (c = 0; c < NCW; c = c + 1) begin
            for (i = 0; i < K; i = i + 1)
                msg[i] = (c == 0) ? 8'd0 : (c == 1) ? 8'hff : (c == 2) ? i[7:0] : $random(seed);
            // encode
            nout = 0; i = 0;
            while (i < K) begin
                enc_in_valid = ($random(seed) & 3) != 0;
                enc_in_sym = msg[i];
                #1;
                if (enc_in_valid && enc_in_ready) i = i + 1;   // accepted at the coming edge
                @(negedge clk);
            end
            enc_in_valid = 0;
            while (nout < N) @(negedge clk);
            repeat (2) @(negedge clk);
            if (nout != N) begin errors = errors + 1; $display("FAIL cw%0d: %0d output symbols", c, nout); end
            // reference parity: remainder of m(x) x^16 / g(x); rem[k] = coeff of x^(N-1-k)
            for (i = 0; i < N; i = i + 1) rem[i] = (i < K) ? msg[i] : 8'd0;
            for (i = 0; i < K; i = i + 1)
                if (rem[i] != 0) begin
                    reg [7:0] q; q = rem[i];
                    for (j = 0; j <= NP; j = j + 1) rem[i + j] = rem[i + j] ^ gmul(q, gpoly[NP - j]);
                end
            for (i = 0; i < N; i = i + 1)
                if (cw[i] !== (i < K ? msg[i] : rem[i])) begin
                    errors = errors + 1;
                    if (errors < 10) $display("FAIL cw%0d sym %0d: got %h exp %h", c, i, cw[i], i < K ? msg[i] : rem[i]);
                end
            // inject errors
            for (i = 0; i < N; i = i + 1) rx[i] = cw[i];
            nerr = (c < 3) ? 0 : {$random(seed)} % 11;
            for (i = 0; i < nerr; i = i + 1) begin
                j = {$random(seed)} % N;
                rx[j] = rx[j] ^ (8'd1 + {$random(seed)} % 255);
            end
            // reference syndromes r(alpha^j) = sum rx[k] alpha^(j (N-1-k))
            for (j = 0; j < NP; j = j + 1) begin
                esyn[j] = 0;
                for (i = 0; i < N; i = i + 1) esyn[j] = esyn[j] ^ gmul(rx[i], gpow(j * (N - 1 - i)));
            end
            nsyn = 0;
            i = 0;
            while (i < N) begin
                dec_in_valid = ($random(seed) & 3) != 0;
                dec_in_sym = rx[i];
                if (dec_in_valid) i = i + 1;
                @(negedge clk);
            end
            dec_in_valid = 0;
            @(negedge clk);
            if (nsyn != 1) begin errors = errors + 1; $display("FAIL cw%0d: %0d syn_valid pulses", c, nsyn); end
            last_seen = 0;
            for (j = 0; j < NP; j = j + 1) begin
                syn_sel = j; #1;
                if (syn_val !== esyn[j]) begin
                    errors = errors + 1;
                    if (errors < 10) $display("FAIL cw%0d S%0d: got %h exp %h", c, j, syn_val, esyn[j]);
                end
                if (esyn[j] != 0) last_seen = 1;
                if (nerr == 0 && esyn[j] != 0) begin errors = errors + 1; $display("FAIL cw%0d: codeword S%0d != 0", c, j); end
            end
            @(negedge clk);                       // realign after the #1 readout steps
            if (saw_err !== last_seen[0]) begin
                errors = errors + 1; $display("FAIL cw%0d: syn_err %0d exp %0d", c, saw_err, last_seen);
            end
        end
        $display("%0d codewords encoded and checked", NCW);
        if (errors == 0) $display("PASS"); else $display("FAIL (%0d errors)", errors);
        $finish;
    end
endmodule
