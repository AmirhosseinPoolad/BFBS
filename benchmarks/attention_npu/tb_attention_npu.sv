// Self-checking bench for attention_npu. It replays the scripts written by gen_vectors.py, whose
// expected results come from the Python reference model, on an 8-lane 4-head and a 16-lane 2-head
// instance. Two larger geometries, selected by a macro, cover the datapath widths of the default size:
//   NPU_C64  64 lanes, 4 heads (D = 256):   full 64x64 arrays, 64-term softmax
//   NPU_D1K  16 lanes, 64 heads (D = 1024): full accumulator, layer-norm and weight-RAM depth
// Simulated clocks of 16384 PEs are expensive, so there weights, X and LN parameters are loaded straight
// into the RAM banks and the result is compared there; one token per layer is also read back through
// the host port.
//
// Script line {op[95:92], a[91:64], d[63:0]}:
//   0 end                      1 host write {sel, addr} = a[25:0], data d
//   2 fill weights, 3 fill X   (mode = d[35:32], seed = d[31:0], see value()/recall_x())
//   4 run, causal = d[8], seq_len = d[7:0]        8 the same with host accesses and starts while busy
//   9 two runs, the second (d[24:16]) started in the done clock of the first (d[8:0])
//   5 read X word a, compare with d               6 start, then reset after d clocks
//   7 read token a in one burst, compare its checksum with d
`timescale 1ns/1ps
module npu_player #(parameter int C = 8, parameter int H = 4, parameter int NL = 1, parameter int RUNS = 1,
                    parameter int CHECKS = 1, parameter int EARLIES = 0, parameter bit BACKDOOR = 0, parameter VEC = "") (
    output logic finished, output int errors);
    localparam int LC = $clog2(C), LH = $clog2(H), LD = LC + LH, D = C * H, HAW = LH + LD + 2 + LC - 3;

    logic clk = 0, rst = 1, wr_en = 0, rd_en = 0, start = 0, causal = 0;
    logic [1:0] wr_sel = 0;
    logic [HAW-1:0] wr_addr = 0;
    logic [63:0] wr_data = 0;
    logic [LC+LD-4:0] rd_addr = 0;
    logic [LC:0] seq_len = 0;
    wire rd_valid, busy, done;
    wire [63:0] rd_data;
    always #5 clk = ~clk;

    attention_npu #(.C(C), .H(H)) dut (.*);

    logic [95:0] script [0:NL-1];
    initial $readmemh(VEC, script);

    // operand generator, identical to gen_vectors.py
    function automatic logic [31:0] mix(input logic [31:0] seed, input logic [31:0] idx);
        logic [31:0] x;
        x = seed + idx * 32'h9E3779B1;
        x = x ^ (x >> 16); x = x * 32'h85EBCA6B;
        x = x ^ (x >> 13); x = x * 32'hC2B2AE35;
        mix = x ^ (x >> 16);
    endfunction
    function automatic logic [7:0] value(input logic [35:0] g, input logic [31:0] idx);
        logic [31:0] h;
        h = mix(g[31:0], idx);
        case (g[35:32])
            4'd0: value = h[7:0];
            4'd1: value = 8'({3'b0, h[4:0]}) - 8'd16;
            4'd2: value = h[0] ? 8'd127 : 8'h80;
            4'd3: value = 8'h80;
            4'd6: value = {7'b0, h[0]};
            default: value = 8'd0;
        endcase
    endfunction
    function automatic logic [7:0] weight(input logic [35:0] g, input int h, input int word, input int lane);
        if (g[35:32] == 4'd5)
            weight = (h == 0 && (word == C + lane || word == D + lane || word == 2*D + 2*C + lane ||
                                 word == 3*D + 3*C + lane)) ? 8'd127 : 8'd0;
        else weight = value(g, (h * 4 * D + word) * C + lane);
    endfunction
    function automatic logic [7:0] activation(input logic [35:0] g, input int n, input int d);
        int k, w; logic s;
        if (g[35:32] == 4'd5 || g[35:32] == 4'd7) begin
            w = (g[35:32] == 4'd7) ? n / 2 : (3 * n + 1) % C;
            k = (5 * ((d < C) ? n : w) + 3) % C;
            s = (d < 2 * C) ? ^(k & (d % C)) : mix(g[31:0], n * D + d) & 1'b1;
            activation = (d >= 3 * C) ? 8'd0 : s ? -8'd60 : 8'd60;
        end else activation = value(g, n * D + d);
    endfunction

    // weight and activation fill through the RAM banks
    event fill, fillx, peek;
    logic [C-1:0][63:0] sig;                // checksum of every token, straight from the X banks
    logic [35:0] fill_g;
    if (BACKDOOR) begin : g_bd
        for (genvar h = 0; h < H; h++) begin : g_h
            for (genvar i = 0; i < C; i++) begin : g_i
                always @(fill) for (int w = 0; w < 4 * D; w++)
                    dut.g_head[h].g_lane[i].u_lane.wmem[w] = weight(fill_g, h, w, i);
            end
        end
        for (genvar n = 0; n < C; n++) begin : g_n
            for (genvar b = 0; b < 8; b++) begin : g_b
                always @(fillx) for (int g = 0; g < D / 8; g++)
                    dut.g_tok[n].u_lane.g_x[b].xmem[g] = activation(fill_g, n, 8 * g + b);
            end
            always @(peek) begin
                sig[n] = 0;
                for (int g = 0; g < D / 8; g++)
                    sig[n] = {sig[n][62:0], sig[n][63]} ^
                             {dut.g_tok[n].u_lane.g_x[7].xmem[g], dut.g_tok[n].u_lane.g_x[6].xmem[g],
                              dut.g_tok[n].u_lane.g_x[5].xmem[g], dut.g_tok[n].u_lane.g_x[4].xmem[g],
                              dut.g_tok[n].u_lane.g_x[3].xmem[g], dut.g_tok[n].u_lane.g_x[2].xmem[g],
                              dut.g_tok[n].u_lane.g_x[1].xmem[g], dut.g_tok[n].u_lane.g_x[0].xmem[g]};
            end
        end
    end

    task automatic host_wr(input logic [1:0] sel, input logic [HAW-1:0] a, input logic [63:0] d);
        wr_en <= 1; wr_sel <= sel; wr_addr <= a; wr_data <= d; @(posedge clk); wr_en <= 0;
    endtask
    logic [63:0] rq;
    int lat;
    task automatic host_rd(input logic [LC+LD-4:0] a);
        rd_en <= 1; rd_addr <= a; @(posedge clk); rd_en <= 0; lat = 0;
        do begin @(posedge clk); #1; lat++; end while (!rd_valid && lat < 10);
        rq = rd_data;
        if (lat != 2) begin errors++; $display("FAIL C=%0d read latency %0d", C, lat); end
    endtask

    int runs = 0, checks = 0, cycles, done_n = 0, first_cycles = 0, earlies = 0, aborts = 0;
    logic abuse;
    always @(posedge clk) if (done) done_n++;

    // one layer; called one time unit after a clock edge, so start is sampled by the next edge, and left in
    // the done clock
    task automatic layer(input logic [8:0] mode);
        cycles = 0;
        start = 1; causal = mode[8]; seq_len = mode[LC:0]; @(posedge clk); #1;
        // the mode inputs are only sampled with start
        start = 0; causal = ~mode[8]; seq_len = ~mode[LC:0];
        if (!busy || done) begin errors++; $display("FAIL C=%0d run %0d not started", C, runs); end
        while (busy && cycles < 40 * D + 2000) begin
            if (abuse) begin
                wr_en <= 1; wr_sel <= $random; wr_addr <= $random; wr_data <= {$random, $random};
                rd_en <= $random; rd_addr <= $random; start <= $random;
            end
            @(posedge clk); #1; cycles++;
            if (BACKDOOR && cycles % 250 == 0) begin $display("clock %0d of the run", cycles); $fflush; end
            if (abuse && rd_valid) begin errors++; $display("FAIL C=%0d read served while busy", C); end
        end
        // busy has just fallen; whatever the host drives now would be accepted, so take it back first
        wr_en = 0; rd_en = 0; start = 0;
        if (busy || !done) begin errors++; $display("FAIL C=%0d no done after %0d clocks", C, cycles); end
        if (first_cycles == 0) first_cycles = cycles;
        else if (cycles != first_cycles) begin errors++; $display("FAIL C=%0d run length %0d", C, cycles); end
        runs++;
    endtask

    // A run, or two with the second started in the done clock of the first. The word of X that is written
    // last (last token, first feature of the last tile) is read in the done clock; the burst read of that
    // token compares it later.
    localparam int LAST = (H - 1) * C / 8;
    logic [63:0] early;
    logic early_v = 0;
    task automatic run(input logic [63:0] d, input logic chained);
        int n0;
        n0 = done_n;
        layer(d[8:0]);
        if (chained) layer(d[24:16]);
        rd_en = 1; rd_addr = (LC+LD-3)'((C - 1) * (D / 8) + LAST); @(posedge clk); #1; rd_en = 0;
        if (done || busy) begin errors++; $display("FAIL C=%0d run %0d done longer than a clock", C, runs); end
        repeat (2) @(posedge clk); #1;
        if (!rd_valid) begin errors++; $display("FAIL C=%0d run %0d no data for the read in the done clock", C, runs); end
        early = rd_data; early_v = 1;
        if (done_n != n0 + 1 + chained || done || busy) begin errors++; $display("FAIL C=%0d done count", C); end
    endtask

    logic [95:0] l;
    logic [63:0] w;
    int pc, bad;
    initial begin
        finished = 0; errors = 0; abuse = 0;
        repeat (5) @(posedge clk); rst <= 0; @(posedge clk);
        l = script[0];
        for (pc = 0; l[95:92] != 0; pc++) begin
            l = script[pc];
            case (l[95:92])
                4'd0: ;
                4'd1: if (BACKDOOR && l[89:88] == 2'd2) dut.gbmem[l[64 +: LD]] = l[31:0];
                      else host_wr(l[89:88], l[64 +: HAW], l[63:0]);
                4'd2: if (BACKDOOR) begin fill_g = l[35:0]; ->fill; @(posedge clk); end
                      else for (int h = 0; h < H; h++) for (int a = 0; a < 4 * D; a++) for (int g = 0; g < C / 8; g++) begin
                          for (int b = 0; b < 8; b++) w[8*b +: 8] = weight(l[35:0], h, a, 8 * g + b);
                          host_wr(2'd0, HAW'((h * 4 * D + a) * (C / 8) + g), w);
                      end
                4'd3: if (BACKDOOR) begin fill_g = l[35:0]; ->fillx; @(posedge clk); end
                      else for (int n = 0; n < C; n++) for (int g = 0; g < D / 8; g++) begin
                          for (int b = 0; b < 8; b++) w[8*b +: 8] = activation(l[35:0], n, 8 * g + b);
                          host_wr(2'd1, HAW'(n * (D / 8) + g), w);
                      end
                4'd4, 4'd8: begin abuse = l[95]; #1 run(l[63:0], 1'b0); abuse = 0; end
                4'd9: begin #1 run(l[63:0], 1'b1); end
                4'd5: begin
                    host_rd(l[64 +: LC+LD-3]); checks++;
                    if (rq !== l[63:0]) begin
                        errors++;
                        if (errors < 20) $display("FAIL C=%0d run %0d token %0d word %0d: %h expected %h", C, runs,
                            l[64 +: LC+LD-3] / (D / 8), l[64 +: LC+LD-3] % (D / 8), rq, l[63:0]);
                    end
                end
                4'd6: begin
                    aborts++;
                    start <= 1; causal <= 1; seq_len <= C; @(posedge clk); start <= 0;
                    repeat (l[15:0]) @(posedge clk);
                    #1 if (!busy) begin errors++; $display("FAIL C=%0d idle at abort %0d", C, l[15:0]); end
                    rst = 1; @(posedge clk); #1; rst = 0;
                    if (busy || done) begin errors++; $display("FAIL C=%0d busy after reset", C); end
                end
                4'd7: begin
                    checks++;
                    if (BACKDOOR) begin
                        ->peek; #1;
                        if (sig[l[64 +: LC]] !== l[63:0]) begin errors++; $display("FAIL C=%0d token %0d checksum %h expected %h",
                                                                C, l[64 +: LC], sig[l[64 +: LC]], l[63:0]); end
                    end
                    if (!BACKDOOR || l[64 +: LC] == LC'(C - 7)) begin
                        // one read per clock; the data of read g is on the port after clock g + 2
                        w = 0; bad = 0;
                        for (int g = 0; g < D / 8 + 2; g++) begin
                            rd_en <= (g < D / 8); rd_addr <= (LC+LD-3)'(l[64 +: LC] * (D / 8) + g);
                            @(posedge clk); #1;
                            if (rd_valid !== (g >= 2)) bad++;
                            if (g >= 2) w = {w[62:0], w[63]} ^ rd_data;
                            if (early_v && l[64 +: LC] == LC'(C - 1) && g == LAST + 2) begin
                                early_v = 0; earlies++;
                                if (rd_data !== early) begin errors++; $display("FAIL C=%0d run %0d read in the done clock %h, later %h",
                                                                               C, runs, early, rd_data); end
                            end
                        end
                        rd_en <= 0; @(posedge clk); #1; if (rd_valid) bad++;
                        if (w !== l[63:0] || bad != 0) begin errors++; $display("FAIL C=%0d run %0d token %0d burst checksum %h expected %h, %0d valid errors",
                                                                C, runs, l[64 +: LC], w, l[63:0], bad); end
                    end
                end
                default: begin errors++; $display("FAIL bad script line"); end
            endcase
        end
        if (runs != RUNS || checks != CHECKS || (!BACKDOOR && earlies != EARLIES)) begin
            errors++; $display("FAIL C=%0d %0d runs, %0d checks, %0d reads in the done clock", C, runs, checks, earlies);
        end
        $display("C=%0d H=%0d: %0d runs of %0d clocks, %0d aborts, %0d result checks, %0d reads in the done clock, %0d errors",
                 C, H, runs, first_cycles, aborts, checks, earlies, errors);
        finished = 1;
    end
endmodule

module tb_attention_npu;
`ifdef NPU_C64
    wire f0; wire [31:0] e0;
    npu_player #(.C(64), .H(4), .NL(661), .RUNS(2), .CHECKS(128), .BACKDOOR(1), .VEC("vec_c64h4.hex")) p0 (.finished(f0), .errors(e0));
    wire fin = f0;
    wire [31:0] err = e0;
`elsif NPU_D1K
    wire f0; wire [31:0] e0;
    npu_player #(.C(16), .H(64), .NL(2101), .RUNS(2), .CHECKS(32), .BACKDOOR(1), .VEC("vec_c16h64.hex")) p0 (.finished(f0), .errors(e0));
    wire fin = f0;
    wire [31:0] err = e0;
`else
    wire f0, f1; wire [31:0] e0, e1;
    npu_player #(.C(8),  .H(4), .NL(3007), .RUNS(114), .CHECKS(1934), .EARLIES(111), .VEC("vec_c8h4.hex"))  p0 (.finished(f0), .errors(e0));
    npu_player #(.C(16), .H(2), .NL(2588), .RUNS(42), .CHECKS(2037), .EARLIES(39), .VEC("vec_c16h2.hex")) p1 (.finished(f1), .errors(e1));
    wire fin = f0 && f1;
    wire [31:0] err = e0 + e1;
`endif
    initial begin
        fork
            wait (fin === 1'b1);
            #20_000_000;
        join_any
        if (fin !== 1'b1) $display("FAIL timeout");
        else if (err == 0) $display("PASS");
        else $display("FAIL %0d errors", err);
        $finish;
    end
endmodule
