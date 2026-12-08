// Self-checking TB for groupby_agg: three queries (hot keys with back-to-back repeats,
// uniform keys over the full domain, negative/extreme values), random lane valids and
// output stalls. A behavioural reference accumulates SUM/COUNT/MIN/MAX per key and every
// emitted record (and the absence of records for empty groups) is checked.
`timescale 1ns/1ps
module tb_groupby_agg;
    localparam LANES = 4, KEYW = 15, NK = 1 << KEYW;
    reg clk = 0, rst = 1;
    always #5 clk = ~clk;

    reg  [LANES-1:0]           in_valid;
    reg  [LANES-1:0][KEYW-1:0] in_key;
    reg  [LANES-1:0][31:0]     in_val;
    reg                        flush, out_ready;
    wire in_ready, out_valid, out_last, done;
    wire [63:0] out_data;

    groupby_agg dut(.clk(clk), .rst(rst), .in_valid(in_valid), .in_key(in_key), .in_val(in_val),
        .in_ready(in_ready), .flush(flush), .out_valid(out_valid), .out_ready(out_ready),
        .out_data(out_data), .out_last(out_last), .done(done));

    reg signed [63:0] rsum [0:NK-1];
    reg        [31:0] rcnt [0:NK-1];
    reg signed [31:0] rmin [0:NK-1], rmax [0:NK-1];
    reg               seen [0:NK-1];
    integer seed, i, l, q, errors, nrec, ngroups, ntup, beat, mode;
    reg [KEYW-1:0] k, ok_key, last_key;
    reg [63:0] b0, b1;
    reg signed [31:0] v;

    task clear_ref; begin
        for (i = 0; i < NK; i = i + 1) begin rsum[i] = 0; rcnt[i] = 0; rmin[i] = 0; rmax[i] = 0; seen[i] = 0; end
    end endtask

    function [KEYW-1:0] gen_key(input integer m);
        integer r;
        begin
            r = $random(seed);
            if (m == 0) gen_key = (r & 7) == 0 ? (r >>> 4) : ((r >>> 4) & 15) * 977;  // hot keys
            else gen_key = r;
        end
    endfunction

    // reference update on accepted tuples
    always @(posedge clk) if (!rst && in_ready) begin
        for (l = 0; l < LANES; l = l + 1) if (in_valid[l]) begin
            k = in_key[l]; v = in_val[l]; ntup = ntup + 1;
            rsum[k] = rsum[k] + v;
            if (rcnt[k] == 0 || v < rmin[k]) rmin[k] = v;
            if (rcnt[k] == 0 || v > rmax[k]) rmax[k] = v;
            rcnt[k] = rcnt[k] + 1;
        end
    end

    // output checker
    always @(posedge clk) if (!rst && out_valid && out_ready) begin
        if (beat == 0) b0 = out_data;
        else if (beat == 1) b1 = out_data;
        else begin
            k = b0[63:48];
            if (!out_last) begin errors = errors + 1; $display("FAIL: out_last missing"); end
            if (seen[k]) begin errors = errors + 1; $display("FAIL: key %0d twice", k); end
            seen[k] = 1; nrec = nrec + 1;
            if (nrec > 1 && k <= last_key) begin errors = errors + 1; $display("FAIL: key order"); end
            last_key = k;
            if (b0[47:0] !== rsum[k][47:0] || b1[63:32] !== rcnt[k] || b1[31:0] !== rmin[k] ||
                out_data[63:32] !== rmax[k] || rcnt[k] == 0) begin
                errors = errors + 1;
                $display("FAIL key %0d: got sum %0d cnt %0d min %0d max %0d, exp %0d %0d %0d %0d", k,
                    $signed(b0[47:0]), b1[63:32], $signed(b1[31:0]), $signed(out_data[63:32]),
                    rsum[k], rcnt[k], rmin[k], rmax[k]);
            end
        end
        beat = (beat == 2) ? 0 : beat + 1;
    end

    always @(posedge clk) out_ready <= ($random(seed) % 4) != 0;

    initial begin
        seed = 7; errors = 0; beat = 0;
        in_valid = 0; in_key = 0; in_val = 0; flush = 0; out_ready = 1;
        clear_ref;
        repeat (3) @(posedge clk); rst = 0;
        for (q = 0; q < 3; q = q + 1) begin
            mode = (q == 1) ? 1 : 0;
            ntup = 0; nrec = 0;
            wait (in_ready); @(negedge clk);
            for (i = 0; i < 6000; i = i + 1) begin
                for (l = 0; l < LANES; l = l + 1) begin
                    in_valid[l] = ($random(seed) % 5) != 0;
                    in_key[l]   = gen_key(mode);
                    in_val[l]   = (q == 2) ? (($random(seed) & 1) ? 32'h7fffffff - ($random(seed) & 3)
                                                                   : 32'h80000000 + ($random(seed) & 3))
                                           : ($random(seed) % 100000);
                end
                @(negedge clk);
            end
            in_valid = 0;
            flush = 1; @(negedge clk); flush = 0;
            @(posedge done); @(negedge clk);
            ngroups = 0;
            for (i = 0; i < NK; i = i + 1) begin
                if (rcnt[i] != 0) ngroups = ngroups + 1;
                if (rcnt[i] != 0 && !seen[i]) begin
                    errors = errors + 1; if (errors < 10) $display("FAIL key %0d missing", i);
                end
            end
            $display("query %0d: %0d tuples, %0d groups, %0d records", q, ntup, ngroups, nrec);
            clear_ref;
        end
        if (errors == 0) $display("PASS"); else $display("FAIL (%0d errors)", errors);
        $finish;
    end
endmodule
