// Self-checking TB for tcam_classifier: ACL-like rules (IP prefixes, exact/wildcard ports and
// protocol, some invalid entries), keys derived from rules (random don't-care bits) plus random
// keys, back-to-back lookups, then a second phase after rewriting/invalidating rules.
// Reference: lowest-index valid rule with ((key ^ value) & mask) == 0.
// The entry count is TB_ENTRIES (default 512 for a fast sim; the RTL default 4096 can be checked
// with iverilog -DTB_ENTRIES=4096).
`timescale 1ns/1ps
`ifndef TB_ENTRIES
`define TB_ENTRIES 512
`endif
module tb_tcam_classifier;
    localparam E = `TB_ENTRIES, KW = 104, AW = 16, IW = $clog2(E), NQ = 3000;
    reg clk = 0, rst = 1;
    always #5 clk = ~clk;

    reg           wr_word_en, wr_commit, wr_valid, key_valid;
    reg  [2:0]    wr_sel;
    reg  [31:0]   wr_word;
    reg  [IW-1:0] wr_idx;
    reg  [AW-1:0] wr_action;
    reg  [KW-1:0] key;
    wire          res_valid, res_hit;
    wire [IW-1:0] res_idx;
    wire [AW-1:0] res_action;

    tcam_classifier #(.ENTRIES(E), .KW(KW), .AW(AW)) dut(.clk(clk), .rst(rst),
        .wr_word_en(wr_word_en), .wr_sel(wr_sel), .wr_word(wr_word), .wr_commit(wr_commit),
        .wr_idx(wr_idx), .wr_valid(wr_valid), .wr_action(wr_action),
        .key_valid(key_valid), .key(key), .res_valid(res_valid), .res_hit(res_hit),
        .res_idx(res_idx), .res_action(res_action));

    reg [KW-1:0] rv [0:E-1], rm [0:E-1];
    reg          rvld [0:E-1];
    reg [AW-1:0] ract [0:E-1];
    reg          exp_hit [0:NQ-1];
    reg [IW-1:0] exp_idx [0:NQ-1];
    reg [AW-1:0] exp_act [0:NQ-1];
    integer seed, i, e, w, nq, nr, errors, nhit, phase;
    reg [KW-1:0] k, rnd;

    function [31:0] pmask(input integer len);
        pmask = (len == 0) ? 32'd0 : ~((32'd1 << (32 - len)) - 1);
    endfunction

    task make_rule(input integer idx);
        reg [31:0] smk, dmk; reg [15:0] spm, dpm; reg [7:0] prm;
        begin
            smk = pmask($random(seed) % 33 < 0 ? 0 : ($random(seed) & 31) + 1);
            dmk = pmask(8 + ($random(seed) % 25 + 24) % 25);
            spm = ($random(seed) & 3) ? 16'h0 : 16'hffff;
            dpm = ($random(seed) & 3) == 0 ? 16'h0 : 16'hffff;
            prm = ($random(seed) & 1) ? 8'hff : 8'h00;
            rm[idx] = {smk, dmk, spm, dpm, prm};
            rnd = {$random(seed), $random(seed), $random(seed), $random(seed)};
            rv[idx] = rnd & rm[idx];
            rvld[idx] = ($random(seed) & 15) != 0;
            ract[idx] = $random(seed);
        end
    endtask

    task prog_rule(input integer idx);   // value/mask words, then commit
        begin
            for (w = 0; w < 8; w = w + 1) begin
                wr_word_en = 1; wr_sel = w;
                wr_word = (w < 4) ? ({24'd0, rv[idx]} >> (32 * w)) : ({24'd0, rm[idx]} >> (32 * (w - 4)));
                @(negedge clk);
            end
            wr_word_en = 0;
            wr_commit = 1; wr_idx = idx; wr_valid = rvld[idx]; wr_action = ract[idx];
            @(negedge clk);
            wr_commit = 0;
        end
    endtask

    task ref_lookup(input [KW-1:0] kk, input integer q);
        begin
            exp_hit[q] = 0; exp_idx[q] = 0; exp_act[q] = 0;
            for (e = E - 1; e >= 0; e = e - 1)
                if (rvld[e] && (((kk ^ rv[e]) & rm[e]) == 0)) begin
                    exp_hit[q] = 1; exp_idx[q] = e; exp_act[q] = ract[e];
                end
        end
    endtask

    // checker
    always @(posedge clk) if (res_valid) begin
        if (res_hit !== exp_hit[nr] || (exp_hit[nr] && (res_idx !== exp_idx[nr] || res_action !== exp_act[nr]))) begin
            errors = errors + 1;
            if (errors < 10) $display("FAIL q%0d: got hit %0d idx %0d act %h, exp %0d %0d %h", nr,
                res_hit, res_idx, res_action, exp_hit[nr], exp_idx[nr], exp_act[nr]);
        end
        nhit = nhit + exp_hit[nr];
        nr = nr + 1;
    end

    task lookups(input integer n);
        integer j;
        begin
            for (j = 0; j < n; j = j + 1) begin
                if (($random(seed) & 3) != 0) begin       // key built from a random rule
                    e = {$random(seed)} % E;
                    rnd = {$random(seed), $random(seed), $random(seed), $random(seed)};
                    k = rv[e] | (rnd & ~rm[e]);
                end else
                    k = {$random(seed), $random(seed), $random(seed), $random(seed)};
                ref_lookup(k, nq);
                key_valid = ($random(seed) & 7) != 0;
                key = k;
                if (key_valid) nq = nq + 1;
                @(negedge clk);
            end
            key_valid = 0;
            repeat (10) @(negedge clk);
        end
    endtask

    initial begin
        seed = 2024; errors = 0; nq = 0; nr = 0; nhit = 0;
        wr_word_en = 0; wr_commit = 0; wr_valid = 0; key_valid = 0; wr_sel = 0; wr_word = 0;
        wr_idx = 0; wr_action = 0; key = 0;
        for (i = 0; i < E; i = i + 1) make_rule(i);
        repeat (3) @(negedge clk); rst = 0;
        for (i = 0; i < E; i = i + 1) prog_rule(i);
        lookups(NQ / 2);
        // phase 2: rewrite / invalidate a quarter of the rules
        for (i = 0; i < E / 4; i = i + 1) begin
            e = {$random(seed)} % E;
            make_rule(e);
            prog_rule(e);
        end
        lookups(NQ / 2 - 20);
        if (nr != nq) begin errors = errors + 1; $display("FAIL: %0d results for %0d lookups", nr, nq); end
        $display("%0d lookups, %0d hits, %0d entries", nq, nhit, E);
        if (errors == 0) $display("PASS"); else $display("FAIL (%0d errors)", errors);
        $finish;
    end
endmodule
