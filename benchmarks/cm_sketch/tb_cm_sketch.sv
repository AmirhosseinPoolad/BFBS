// Self-checking TB for cm_sketch. A software model of all LANES x D x W counters (same H3
// constants, regenerated here) is updated with every ingested key. Phases: skewed key stream
// with random lane valids (incl. the same key on many lanes and in consecutive cycles, which
// exercises RMW forwarding) -> query every tracked key + unseen keys: the estimate must equal
// the model min-of-merged-sums and be >= the true count -> clear -> all-zero queries ->
// a second stream and query round. total_count is checked too.
`timescale 1ns/1ps
module tb_cm_sketch;
    localparam int LANES = 8, D = 4, LOGW = 15, W = 1 << LOGW, CW = 32, KW = 32, NK = 300;
    logic clk = 0, rst = 1, q_valid = 0, clear = 0;
    logic [LANES-1:0] upd_valid = '0; logic [LANES*KW-1:0] upd_key = '0; logic [KW-1:0] q_key = '0;
    logic q_res_valid, busy; logic [CW+2:0] q_estimate; logic [47:0] total_count;
    always #5 clk = ~clk;
    cm_sketch dut(.*);

    logic [LOGW-1:0] H [D][KW];
    logic [31:0] mdl [LANES*D*W];
    logic [31:0] keys [NK]; int truec [NK];
    longint total;
    int errors = 0, nq = 0;

    function automatic logic [LOGW-1:0] hh(int r, logic [KW-1:0] k);
        logic [LOGW-1:0] h = '0;
        for (int i = 0; i < KW; i++) if (k[i]) h ^= H[r][i];
        return h;
    endfunction

    task automatic stream(int cycles);
        for (int c = 0; c < cycles; c++) begin
            @(posedge clk);
            for (int l = 0; l < LANES; l++) begin
                int idx; logic v; logic [KW-1:0] k;
                v = ($urandom % 4) != 0;
                idx = ($urandom % 4 == 0) ? ($urandom % NK) : ($urandom % 8);   // skewed: 8 hot keys
                if (c % 97 < 5) idx = 3;                                         // bursts of one key
                k = keys[idx];
                upd_valid[l] <= v; upd_key[l*KW +: KW] <= k;
                if (v) begin
                    truec[idx]++; total++;
                    for (int r = 0; r < D; r++) mdl[(l*D + r)*W + hh(r, k)]++;
                end
            end
        end
        @(posedge clk); upd_valid <= '0;
        repeat (6) @(posedge clk);
    endtask

    task automatic query(logic [KW-1:0] k, int tc);
        longint exp, s;
        exp = -1;
        for (int r = 0; r < D; r++) begin
            s = 0;
            for (int l = 0; l < LANES; l++) s += mdl[(l*D + r)*W + hh(r, k)];
            if (exp < 0 || s < exp) exp = s;
        end
        @(posedge clk); q_valid <= 1; q_key <= k;
        @(posedge clk); q_valid <= 0;
        while (!q_res_valid) @(posedge clk);
        nq++;
        if (q_estimate !== (CW+3)'(exp) || q_estimate < tc) begin
            errors++;
            if (errors < 10) $display("key %h: est %0d model %0d true %0d", k, q_estimate, exp, tc);
        end
    endtask

    task automatic query_all();
        for (int i = 0; i < NK; i++) query(keys[i], truec[i]);
        for (int i = 0; i < 50; i++) query($urandom, 0);
        if (total_count !== 48'(total)) begin errors++; $display("total %0d exp %0d", total_count, total); end
    endtask

    initial begin
        logic [63:0] s;
        s = 64'h9E37_79B9_7F4A_7C15;
        for (int r = 0; r < D; r++)
            for (int i = 0; i < KW; i++) begin
                s ^= s << 13; s ^= s >> 7; s ^= s << 17;
                H[r][i] = s[LOGW+20:21];
            end
        for (int i = 0; i < LANES*D*W; i++) mdl[i] = 0;
        for (int i = 0; i < NK; i++) begin keys[i] = $urandom; truec[i] = 0; end
        total = 0;
        repeat (3) @(posedge clk); rst <= 0;
        // memories start undefined: clear first
        @(posedge clk); clear <= 1; @(posedge clk); clear <= 0;
        @(posedge clk); while (busy) @(posedge clk);
        stream(3000);
        query_all();
        // clear and check zero
        @(posedge clk); clear <= 1; @(posedge clk); clear <= 0;
        @(posedge clk); while (busy) @(posedge clk);
        for (int i = 0; i < LANES*D*W; i++) mdl[i] = 0;
        for (int i = 0; i < NK; i++) truec[i] = 0;
        total = 0;
        for (int i = 0; i < 20; i++) query(keys[i], 0);
        stream(1500);
        query_all();
        if (errors == 0) $display("PASS (%0d queries)", nq);
        else $display("FAIL %0d errors", errors);
        $finish;
    end
endmodule
