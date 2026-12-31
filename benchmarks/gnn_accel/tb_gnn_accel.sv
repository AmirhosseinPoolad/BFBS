// Self-checking bench for gnn_accel. A player per configuration runs a script written by gen_vectors.py (line format
// there); every expected word and checksum comes from the Python model. In every clock the player also checks rd_valid,
// rd_data, busy and done, and that no request waits longer than one round of the other PEs.
// The normal run takes the full script of the 4-PE configuration (every operation, limit and host case) and short scripts
// (cut_*.hex) of the reset sweep, the two wider configurations and the default size. GNN_EXTENDED takes the full scripts
// of all five: a reset in every clock, long random programs, all 32768 nodes and rows of 32768 edges.
`timescale 1ns/1ps
module gnn_player #(
    parameter int LP = 2, LS = 4, LK = 1, LV = 6, LB = 2, LE = 6, LW = 9, LL = 3, NL = 1000, CHECKS = 1, DIRECT = 0,
    parameter bit FULL = 1,                             // script: 1 VEC, 0 CUT
    parameter string VEC = "", CUT = "", NAME = ""
) (
    input logic go, output logic fin, output int errors
);
    localparam int A0 = LV + LB + LS - 3, A1 = LP + LE, A3 = LW + LK + LS - 3, A4 = LL + LB + LS - 1, P = 1 << LP, WPB = 1 << (LS - 3);
    localparam int M0 = A0 > A1 ? A0 : A1, M1 = A3 > A4 ? A3 : A4, HA = M0 > M1 ? M0 : M1;
    logic clk = 0, rst = 1, wr_en = 0, rd_en = 0, start = 0;
    logic [2:0] wr_sel = 0;
    logic [HA-1:0] wr_addr = 0;
    logic [63:0] wr_data = 0;
    logic [A0-1:0] rd_addr = 0;
    logic [LV:0] nodes = 0;
    logic [LL-1:0] layers = 0;
    wire rd_valid, busy, done;
    wire [63:0] rd_data;
    always #5 clk = ~clk && go && !fin;

    gnn_accel #(.LP(LP), .LS(LS), .LK(LK), .LV(LV), .LB(LB), .LE(LE), .LW(LW), .LL(LL)) dut (.*);

    logic [95:0] script [0:NL-1];
    int n_reads = 0, n_runs = 0, n_resets = 0, n_noise = 0, n_sums = 0, slack_lo = 1 << 30, slack_hi = 1 << 30;
    longint clocks = 0, wait_clocks = 0;

    task automatic bad(input string what);
        errors++;
        if (errors <= 10) $display("%s: %s, clock %0d, line %0d", NAME, what, clocks, pc);
    endtask

    // ---- reads on their way ----
    logic [5:1] e_v = 0;
    logic [5:1][63:0] e_d = 0;
    logic i_v = 0;
    logic [63:0] i_d = 0;
    int waits [P];
    int pc = 0;

    // one clock: what is set up now is taken at the edge; afterwards the outputs of the new clock are looked at
    task automatic tick;
        logic was_rst, was_busy;
        was_rst = rst; was_busy = busy;
        @(posedge clk); #1;
        clocks++;
        e_v = was_rst ? 5'd0 : {e_v[4:1], i_v}; e_d = {e_d[4:1], i_d};
        wr_en = 0; rd_en = 0; start = 0; i_v = 0; rst = 0;
        if (rd_valid !== e_v[5]) bad("rd_valid");
        else if (rd_valid) begin
            n_reads++;
            if (rd_data !== e_d[5]) begin
                bad("wrong features");
                if (errors <= 10) $display("  %h, expected %h", rd_data, e_d[5]);
            end
        end
        if (done !== (was_busy && !busy && !was_rst)) bad("done");
        if (busy === 1'bx) bad("busy unknown");
        for (int p = 0; p < P; p++) begin
            waits[p] = dut.req[p] && !dut.gnt[p] ? waits[p] + 1 : 0;
            if (waits[p] != 0) wait_clocks++;
            if (waits[p] == P) bad("a request waits too long");
        end
    endtask

    function automatic logic [31:0] mix(input logic [31:0] seed, input logic [31:0] idx);
        logic [31:0] x;
        x = seed + idx * 32'h9E3779B1;
        x = x ^ (x >> 16); x = x * 32'h85EBCA6B;
        x = x ^ (x >> 13); x = x * 32'hC2B2AE35;
        mix = x ^ (x >> 16);
    endfunction

    // ---- straight into and out of the memories, without clocks (see fill() and signature() in gen_vectors.py) ----
    event fill, sign;
    logic [2:0] f_sel;
    logic [3:0] f_mode;
    logic [27:0] f_n;
    int f_words;                                        // words per node in the sum
    logic [31:0] f_seed, sig;
    if (DIRECT) begin : g_direct
        for (genvar b = 0; b < P; b++) begin : g_b
            for (genvar u = 0; u < 2; u++) begin : g_u
                for (genvar w = 0; w < WPB; w++) begin : g_w
                    always @(fill) if (f_sel == 0 && dut.cur == u)
                        for (int i = (b << (LB+LS-3)) + w; i < (f_n << (LB+LS-3)); i += (i >> (LS-3)) % (1 << LB) == (1 << LB) - 1 ?
                                 ((P - 1) << (LB+LS-3)) + WPB : WPB)
                            dut.g_bank[b].u_mem.g_buf[u].g_w[w].u_ram.mem[{i[LB+LS-3+LP +: LV-LP], i[LS-3 +: LB]}] =
                                {mix(f_seed, 2*i), mix(f_seed, 2*i + 1)};
                    always @(sign) if (dut.cur == u)
                        for (int i = (b << (LB+LS-3)) + w; i < (f_n << (LB+LS-3)); i += (i >> (LS-3)) % (1 << LB) == (1 << LB) - 1 ?
                                 ((P - 1) << (LB+LS-3)) + WPB : WPB) if ((i >> (LS-3)) % (1 << LB) < f_words) begin
                            logic [63:0] q;
                            q = dut.g_bank[b].u_mem.g_buf[u].g_w[w].u_ram.mem[{i[LB+LS-3+LP +: LV-LP], i[LS-3 +: LB]}];
                            sig = sig + mix(7, q[31:0] ^ i) + mix(8, q[63:32] ^ i);
                        end
                end
            end
            always @(fill) begin
                logic [31:0] h, g;
                if (f_sel == 1) for (int i = 0; i < (1 << LE); i++) begin
                    h = mix(f_seed, 2*((b << LE) + i)); g = mix(f_seed, 2*((b << LE) + i) + 1);
                    dut.g_pe[b].u_pe.u_edge.mem[i] = f_mode == 0 ? {h[15:0], g[LV-1:0]} : {b % 2 ? 16'h7fff : 16'h8000, LV'(b)};
                end
                if (f_sel == 2) for (int i = b; i < f_n; i += P) begin
                    h = mix(f_seed, 2*i); g = mix(f_seed, 2*i + 1);
                    dut.g_pe[b].u_pe.u_row.mem[i >> LP] = {(LE+1)'(h[3:0] % 13), g[LE-1:0]};
                end
            end
        end
    end

    task automatic offer_start(input logic [27:0] a);
        {layers, nodes} = {a[24 +: LL], a[LV:0]}; start = 1;
    endtask
    // accesses that must have no effect
    task automatic noise;
        wr_en = 1; wr_sel = 3'($urandom); wr_addr = $urandom; wr_data = {$urandom, $urandom};
        rd_en = $urandom; rd_addr = $urandom; start = $urandom; nodes = $urandom; layers = $urandom;
        n_noise++;
    endtask
    task automatic run(input logic [27:0] a, input logic noisy, input logic timed, input logic [31:0] hi, input logic [31:0] lo);
        longint start_clock, elapsed;
        offer_start(a);
        tick;
        start_clock = clocks;
        if (!busy) bad("not busy after start");
        while (busy && clocks - start_clock <= 64'(hi)) begin
            if (noisy) noise;
            tick;
        end
        elapsed = clocks - start_clock;
        if (busy) begin bad("run does not end"); rst = 1; tick; end
        else if (timed) begin
            if (elapsed < 64'(lo) || elapsed > 64'(hi))
                bad($sformatf("run took %0d clocks, expected [%0d,%0d]", elapsed, lo, hi));
            else begin
                if (elapsed - 64'(lo) < 64'(slack_lo)) slack_lo = int'(elapsed - 64'(lo));
                if (64'(hi) - elapsed < 64'(slack_hi)) slack_hi = int'(64'(hi) - elapsed);
            end
        end
        n_runs++;
    endtask

    // one line; loads take one clock each
    logic [95:0] last_run = 0;
    logic [63:0] rd_exp;
    task automatic line(input logic [95:0] s);
        logic [27:0] a;
        logic [63:0] d;
        a = s[91:64]; d = s[63:0];
        case (s[95:92])
            4'd1, 4'd2: begin wr_en = 1; wr_sel = a[27:25]; wr_addr = a[24:0]; wr_data = d; if (s[92]) tick; end
            4'd3, 4'd7: begin rd_en = 1; rd_addr = a[A0-1:0]; i_v = 1; i_d = d; if (s[95:92] == 4'd3) tick; end
            4'd4, 4'd13: begin
                repeat (5) tick;                        // reads and writes under way still use the memories
                {f_sel, f_mode, f_n, f_seed} = {a[27:25], d}; f_words = a[7:0]; sig = 0;
                if (s[95:92] == 4'd4) -> fill; else -> sign;
                #1;
                if (s[95:92] == 4'd13) begin n_sums++; if (sig !== d[31:0]) bad("wrong signature"); end
            end
            4'd5, 4'd6: begin last_run = s; run(a, s[95:92] == 4'd6, 1'b1, d[63:32], d[31:0]); end
            4'd8: begin
                offer_start(a); tick;
                for (int i = 0; i < d[31:0]; i++) tick;
                noise; rst = 1; tick; n_resets++;
                if (busy) bad("busy after reset");
            end
            4'd11: for (int i = 0; i < d[31:0]; i++) tick;
            4'd12: begin noise; rst = 1; tick; n_resets++; if (busy) bad("busy after reset"); end
            4'd14: begin
                for (int i = 1; i <= int'(a); i++) begin rd_en = 1; rd_addr = $urandom; i_v = 1; i_d = 64'hx; tick; end
                e_v = 0; noise; rst = 1; tick; n_resets++;
            end
            default: bad("unknown line");
        endcase
    endtask

    initial begin
        fin = 0; errors = 0;
        for (int p = 0; p < P; p++) waits[p] = 0;
        if (FULL) $readmemh(VEC, script); else $readmemh(CUT, script);
        wait (go);
        tick;
        while (script[pc][95:92] != 0 && errors < 20) begin
            if (^script[pc] === 1'bx) begin bad("script damaged"); errors += 20; end
            else if (script[pc][95:92] == 4'd9) begin
                int l0, n;
                logic [63:0] d;
                d = script[pc][63:0]; n = script[pc][91:64]; l0 = pc;
                for (int off = d[31:0]; off <= d[47:32] && errors < 20; off += d[63:48]) begin
                    line({4'd8, last_run[91:64], 32'd0, 32'(off)});
                    for (int i = 1; i <= n; i++) begin pc = l0 + i; line(script[pc]); end
                    if (errors != 0) $display("  reset %0d clocks after the start", off);
                end
                pc++;
            end else begin line(script[pc]); pc++; end
        end
        repeat (8) tick;
        if (errors == 0 && pc != NL - 1) bad("script ends early");
        if (n_reads + n_sums != CHECKS) bad("wrong number of words compared");
        $display("%s: %0d runs, %0d words compared, %0d resets, %0d accesses while busy, %0d clocks of waiting for a bank, least distance to the time limits %0d and %0d, %0d clocks, %0d errors",
                 NAME, n_runs, n_reads + n_sums, n_resets, n_noise, wait_clocks, slack_lo, slack_hi, clocks, errors);
        $fflush;
        fin = 1;
    end
endmodule

module tb_gnn_accel;
`include "tb_sizes.svh"
`ifdef GNN_EXTENDED
    localparam bit X = 1;
`else
    localparam bit X = 0;
`endif
    logic [4:0] go = 0;                                 // one configuration after the other
    wire  [4:0] fin;
    int         e [5];
    // resets in every clock of short programs
    gnn_player #(.LP(2), .LS(4), .LK(2), .LV(5), .LB(1), .LE(4), .LW(5), .LL(1), .NL(X ? NL_R : NL_RS), .CHECKS(X ? CHECKS_R : CHECKS_RS),
                 .FULL(X), .VEC("vec_r.hex"), .CUT("cut_r.hex"), .NAME("4 PEs, 16x4, resets")) u_r (.go(go[0]), .fin(fin[0]), .errors(e[0]));
    gnn_player #(.LP(2), .LS(4), .LK(1), .LV(6), .LB(2), .LE(6), .LW(9), .LL(3), .NL(NL_A), .CHECKS(CHECKS_A),
                 .VEC("vec_a.hex"), .NAME("4 PEs, 16x2")) u_a (.go(go[1]), .fin(fin[1]), .errors(e[1]));
    gnn_player #(.LP(5), .LS(4), .LK(3), .LV(7), .LB(1), .LE(5), .LW(6), .LL(1), .NL(X ? NL_C : NL_CS), .CHECKS(X ? CHECKS_C : CHECKS_CS),
                 .FULL(X), .VEC("vec_c.hex"), .CUT("cut_c.hex"), .NAME("32 PEs, 16x8")) u_c (.go(go[2]), .fin(fin[2]), .errors(e[2]));
    gnn_player #(.LP(3), .LS(5), .LK(2), .LV(7), .LB(3), .LE(7), .LW(9), .LL(2), .NL(X ? NL_B : NL_BS), .CHECKS(X ? CHECKS_B : CHECKS_BS),
                 .FULL(X), .VEC("vec_b.hex"), .CUT("cut_b.hex"), .NAME("8 PEs, 32x4")) u_b (.go(go[3]), .fin(fin[3]), .errors(e[3]));
    // the default size
    gnn_player #(.LP(4), .LS(5), .LK(2), .LV(15), .LB(3), .LE(15), .LW(11), .LL(3), .NL(X ? NL_D : NL_DS), .CHECKS(X ? CHECKS_D : CHECKS_DS), .DIRECT(1),
                 .FULL(X), .VEC("vec_d.hex"), .CUT("cut_d.hex"), .NAME("defaults")) u_d (.go(go[4]), .fin(fin[4]), .errors(e[4]));
    initial begin
        #1;
        for (int i = 0; i < 5; i++) begin
            go[i] = 1;
            wait (fin[i]);
            if (e[i] != 0) begin $display("FAIL: %0d errors", e[i]); $finish; end
            #1;
        end
        if (e[0] + e[1] + e[2] + e[3] + e[4] == 0) $display("PASS");
        else $display("FAIL");
        $finish;
    end
endmodule
