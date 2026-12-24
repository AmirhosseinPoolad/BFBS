// Self-checking TB (4 lanes, 2^14-bit partitions): inserts 300 random strings, then looks up
// inserted and fresh strings on all lanes concurrently. Each answer must match a reference filter
// built with the same hash equations; inserted strings must all hit; clear must empty the filter.
`timescale 1ns/1ps
module tb_url_bloom;
    localparam L = 4, K = 8, AW = 8, DW = 64, PW = 14;
    logic clk = 0, rst = 1, clear = 0, ready, ins = 0; logic [L-1:0] iv = 0, il = 0, ov, oh; logic [8*L-1:0] ib = 0; logic [31:0] ni;
    always #5 clk = ~clk;
    url_bloom #(.LANES(L), .AW(AW)) dut(.clk(clk), .rst(rst), .clear(clear), .ready(ready), .in_valid(iv), .in_last(il), .in_byte(ib), .insert(ins), .out_valid(ov), .out_hit(oh), .n_inserted(ni));
    logic flt [0:(K<<PW)-1];
    logic [7:0] ub [0:1023][0:31]; int ul [0:1023];
    int errors = 0, hits = 0, looks = 0; logic exp [0:L*2048-1]; int wp [0:L-1], rp [0:L-1];
    function automatic logic probe(input int u, input logic set);
        logic [31:0] h1, h2, a, d, g; logic r;
        h1 = 32'h811C9DC5; h2 = 32'h5BD1E995; r = 1;
        for (int i = 0; i < ul[u]; i++) begin h1 = (h1 ^ ub[u][i]) * 32'h01000193; h2 = (h2 ^ ub[u][i]) * 32'h01000193; end
        a = h1 ^ (h1 >> 15); d = (h2 ^ (h2 >> 15)) | 1;
        for (int k = 0; k < K; k++) begin g = a + k * d; if (set) flt[(k << PW) + (g >> 18)] = 1; else r &= flt[(k << PW) + (g >> 18)]; end
        return r;
    endfunction
    for (genvar l = 0; l < L; l++) begin : chk
        always @(posedge clk) if (ov[l]) begin
            if (rp[l] >= wp[l] || oh[l] !== exp[l*2048 + rp[l]]) begin errors++; if (errors < 6) $display("lane %0d #%0d hit %b exp %b", l, rp[l], oh[l], exp[l*2048 + rp[l]]); end
            rp[l] = rp[l] + 1;
            looks++; hits += oh[l];
        end
    end
    int cur [0:L-1], pos [0:L-1], sent; logic e;
    task lookups(input int first, input int count);
        sent = 0; for (int l = 0; l < L; l++) cur[l] = -1;
        for (int g = 0; g < 100000; g++) begin
            for (int l = 0; l < L; l++) begin
                iv[l] = 0; il[l] = 0;
                if (cur[l] < 0 && sent < count && ($random & 3)) begin
                    cur[l] = first + sent; pos[l] = 0; sent++; e = probe(cur[l], 0);
                    exp[l*2048 + wp[l]] = e; wp[l] = wp[l] + 1;
                end
                if (cur[l] >= 0 && ($random & 7)) begin
                    iv[l] = 1; ib[8*l +: 8] = ub[cur[l]][pos[l]]; pos[l]++; il[l] = (pos[l] == ul[cur[l]]); if (il[l]) cur[l] = -1;
                end
            end
            @(negedge clk);
            if (sent == count && cur[0] < 0 && cur[1] < 0 && cur[2] < 0 && cur[3] < 0) break;
        end
        iv = 0; repeat (15) @(negedge clk);
    endtask
    initial begin
        for (int l = 0; l < L; l++) begin wp[l] = 0; rp[l] = 0; end
        for (int i = 0; i < (K << PW); i++) flt[i] = 0;
        for (int u = 0; u < 1024; u++) begin ul[u] = 1 + ($random & 31); if (ul[u] < 4) ul[u] = 4; if (ul[u] > 32) ul[u] = 32; for (int i = 0; i < 32; i++) ub[u][i] = $random; end
        repeat (20) @(negedge clk); rst = 0; clear = 1; @(negedge clk); clear = 0;
        while (!ready) @(negedge clk);
        for (int u = 0; u < 300; u++) begin
            for (int i = 0; i < ul[u]; i++) begin iv = 1; ib[7:0] = ub[u][i]; il = (i == ul[u]-1); ins = il[0]; @(negedge clk); end
            iv = 0; il = 0; ins = 0; void'(probe(u, 1)); while (!ready) @(negedge clk);
        end
        repeat (3) @(negedge clk);
        if (ni !== 300) errors++;
        lookups(0, 300); if (hits != 300) begin errors++; $display("false negatives: %0d", hits); end
        lookups(300, 700); if (hits > 340) errors++;
        for (int i = 0; i < (K << PW); i++) flt[i] = 0;
        clear = 1; @(negedge clk); clear = 0; while (!ready) @(negedge clk); repeat (3) @(negedge clk);
        hits = 0; lookups(0, 100);
        if (hits != 0 || ni !== 0) errors++;
        if (errors == 0 && looks == 1100) $display("PASS (%0d lookups)", looks); else $display("FAIL %0d errors, %0d lookups", errors, looks);
        $finish;
    end
endmodule
