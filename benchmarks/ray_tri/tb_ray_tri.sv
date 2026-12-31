// Self-checking bench for ray_tri. A player per configuration runs a script and compares every result with the one of the
// Python model; line formats and scenes are in gen_vectors.py. The three arithmetic units are also run alone on
// operands at the ends of the number range. In every clock: a result not taken stays, none comes that is not expected.
// The normal run takes the arithmetic units and short scripts (cut_*.hex) of three sizes: 4 units x 8 batches with every
// scene, 2 x 256 for long lists, and the default size. RAY_EXTENDED takes the full scripts of all five sizes, with a
// reset in every clock of a program.
`timescale 1ns/1ps
module ray_player #(
    parameter int LU = 2, LB = 3, LT = 5, LF = 3, NL = 1, NR = 1, FILL = 0,
    parameter bit FULL = 1,                             // script and results: 1 VEC and RES, 0 CUT and CUTRES
    parameter string VEC = "", RES = "", CUT = "", CUTRES = "", NAME = ""
) (
    input logic go, output logic fin, output int errors
);
    localparam int AW = LB + LU, P = 1 << LU;
    logic clk = 0, rst = 1;
    logic tri_valid = 0, ray_valid = 0, res_ready = 0;
    logic [AW-1:0] tri_addr = 0;
    logic [95:0] tri_data = 0, ray_data = 0;
    wire ray_ready, res_valid, res_hit;
    wire [31:0] res_t, res_u, res_v;
    wire [AW-1:0] res_tri;
    wire [LT-1:0] res_tag;
    always #5 clk = ~clk && go && !fin;

    ray_tri #(.LU(LU), .LB(LB), .LT(LT), .LF(LF)) dut (.*);

    logic [127:0] script [0:NL-1];
    logic [167:0] want [0:NR-1];
    longint clocks = 0, t_mark = 0, t_last = 0;
    int pc = 0, nr = 0, checked = 0, skipped = 0, resets = 0, stalled = 0, held = 0, timed = 0, pct = 100;

    task automatic bad(input string what);
        errors++;
        if (errors <= 10) $display("%s: %s, clock %0d, line %0d, result %0d", NAME, what, clocks, pc + 1, nr);
    endtask

    // one clock: the inputs set up now are taken at the edge; the outputs are looked at before it
    wire [97+AW+LT-1:0] now = {res_hit, res_t, res_u, res_v, res_tri, res_tag};
    logic [97+AW+LT-1:0] old = 0;
    logic old_v = 0;
    logic ray_took;
    task automatic tick;
        res_ready = pct == 100 || (pct != 0 && int'($urandom % 100) < pct);
        #1;
        ray_took = ray_valid && ray_ready && !rst;
        if (ray_valid && !ray_ready) held++;
        if (clocks != 0 && (res_valid === 1'bx || ray_ready === 1'bx)) bad("unknown valid or ready");     // known after one clock of rst
        if (old_v && (!res_valid || now !== old)) bad("a waiting result changed");
        if (res_valid && res_ready && !rst) begin
            if (nr >= NR) bad("too many results");
            else begin
                if ({7'd0, res_hit, res_t, res_u, res_v, 32'(res_tri), 32'(res_tag)} !== want[nr]) begin
                    bad("wrong result");
                    if (errors <= 10) $display("  %h %h %h %h %h %h, expected %h", res_hit, res_t, res_u, res_v, res_tri, res_tag, want[nr]);
                end
                checked++;
            end
            nr++;
            t_last = clocks + 1;
        end
        if (res_valid && !res_ready) stalled++;
        old_v = res_valid && !res_ready && !rst; old = now;
        @(posedge clk); #1;
        clocks++;
        tri_valid = 0; rst = 0;
        if (ray_took) ray_valid = 0;
        if (!ray_valid) ray_data = {$urandom, $urandom, $urandom};
        tri_data = {$urandom, $urandom, $urandom};
    endtask

    function automatic logic [31:0] mix(input logic [31:0] seed, input logic [31:0] idx);
        logic [31:0] x;
        x = seed + idx * 32'h9E3779B1;
        x = x ^ (x >> 16); x = x * 32'h85EBCA6B;
        x = x ^ (x >> 13); x = x * 32'hC2B2AE35;
        mix = x ^ (x >> 16);
    endfunction
    function automatic logic [95:0] rand3(input logic [31:0] seed, input logic [31:0] idx);
        for (int k = 0; k < 3; k++) rand3[32*k +: 32] = (mix(seed, idx + k) & 32'h83ffffff) + (32'd123 << 23);
    endfunction
    event fill;
    logic [31:0] f_seed;
    if (FILL) begin : g_fill
        for (genvar u = 0; u < P; u++) begin : g_u
            always @(fill) for (int b = 0; b < (1 << LB); b++) begin
                dut.g_u[u].u_unit.u_v0.mem[b]  = rand3(f_seed, (b*P + u)*9);
                dut.g_u[u].u_unit.u_e1.mem[b]  = rand3(f_seed, (b*P + u)*9 + 3);
                dut.g_u[u].u_unit.u_e2.mem[b]  = rand3(f_seed, (b*P + u)*9 + 6);
                dut.g_u[u].u_unit.u_e2b.mem[b] = rand3(f_seed, (b*P + u)*9 + 6);
            end
        end
    end

    task automatic line(input logic [127:0] s);
        logic [27:0] a;
        logic [95:0] d;
        longint t0;
        a = s[123:96]; d = s[95:0];
        case (s[127:124])
            4'd1, 4'd2: begin tri_valid = 1; tri_addr = a[AW-1:0]; tri_data = d; if (s[124]) tick; end
            4'd3: begin
                ray_valid = 1; ray_data = d; t0 = clocks;
                while (ray_valid && clocks - t0 < 20000) tick;
                if (ray_valid) begin bad("ray not taken"); ray_valid = 0; errors += 20; end
            end
            4'd4: for (int i = 0; i < d[31:0]; i++) tick;
            4'd5: pct = d[31:0];
            4'd6: begin
                rst = 1; tri_valid = 1; tri_addr = $urandom; ray_valid = 1; tick;
                ray_valid = 0; resets++;
                if (nr > a) bad("too many results");
                skipped += a - nr; nr = a;
                if (res_valid) bad("result after reset");
                if (!ray_ready) bad("not ready after reset");
            end
            4'd7: t_mark = clocks;
            4'd8: begin
                t0 = clocks;
                while (nr < a && clocks - t0 < 40000) tick;
                if (nr != a) begin bad("results missing"); errors += 20; end
                if (d != 0) begin
                    timed++;
                    if (t_last - t_mark != longint'(d[31:0])) begin
                        bad("wrong time");
                        $display("  %0d clocks, expected %0d", t_last - t_mark, d[31:0]);
                    end
                end
            end
            4'd10: begin                                // a beat that must not be taken for a clocks; line 3 with it follows
                ray_valid = 1; ray_data = d;
                for (int i = 0; i < a; i++) begin
                    tick;
                    if (ray_took) begin bad("ray taken without a free place"); i = a; end
                end
            end
            4'd9: begin f_seed = d[31:0]; #1; -> fill; #1; end
            default: bad("unknown line");
        endcase
    endtask

    initial begin
        fin = 0; errors = 0;
        if (FULL) begin $readmemh(VEC, script); $readmemh(RES, want); end
        else begin $readmemh(CUT, script); $readmemh(CUTRES, want); end
        wait (go);
        tick;
        while (script[pc][127:124] != 0 && errors < 20) begin
            if (^script[pc] === 1'bx) begin bad("script damaged"); errors += 20; end
            else begin line(script[pc]); pc++; end
        end
        if (errors == 0 && (pc != NL - 1 || nr != NR || int'(script[pc][123:96]) != NR || checked + skipped != NR)) bad("script or results end early");
        $display("%s: %0d results compared, %0d times checked, %0d resets that dropped %0d results, %0d clocks with a result waiting, %0d with a ray waiting, %0d clocks, %0d errors",
                 NAME, checked, timed, resets, skipped, stalled, held, clocks, errors);
        $fflush;
        fin = 1;
    end
endmodule

// products, sums and quotients one per clock
module fp_player #(parameter int NL = 1) (input logic go, output logic fin, output int errors);
    logic clk = 0;
    logic [99:0] vec [0:NL-1];
    logic [31:0] a = 0, b = 0;
    wire [31:0] y [3];
    int n [3];
    always #5 clk = ~clk && go && !fin;
    rt_mul u_mul (.clk, .a, .b, .y(y[0]));
    rt_add u_add (.clk, .a, .b, .y(y[1]));
    rt_div u_div (.clk, .a(a[30:0]), .b(b[30:0]), .y(y[2][30:0]));
    assign y[2][31] = 1'b0;
    initial begin
        int lat [3];
        lat[0] = 4; lat[1] = 7; lat[2] = 29;
        fin = 0; errors = 0;
        for (int k = 0; k < 3; k++) n[k] = 0;
        $readmemh("vec_fp.hex", vec);
        wait (go);
        for (int i = 0; i < NL + 40; i++) begin
            if (i < NL) {a, b} = vec[i][95:32];
            @(posedge clk); #1;
            for (int k = 0; k < 3; k++) if (i + 1 >= lat[k] && i + 1 - lat[k] < NL && vec[i+1-lat[k]][97:96] === 2'(k)) begin
                n[k]++;
                if (y[k] !== vec[i+1-lat[k]][31:0]) begin
                    errors++;
                    if (errors <= 10) $display("unit %0d: %h %h gives %h, expected %h", k, vec[i+1-lat[k]][95:64], vec[i+1-lat[k]][63:32], y[k], vec[i+1-lat[k]][31:0]);
                end
            end
        end
        if (n[0] + n[1] + n[2] != NL) begin errors++; $display("arithmetic units: vectors missing"); end
        $display("arithmetic units: %0d products, %0d sums, %0d quotients, %0d errors", n[0], n[1], n[2], errors);
        fin = 1;
    end
endmodule

module tb_ray_tri;
`include "tb_sizes.svh"
`ifdef RAY_EXTENDED
    localparam bit X = 1;
`else
    localparam bit X = 0;
`endif
    logic [5:0] go = 0;                                 // one after the other
    wire  [5:0] fin;
    int         e [6];
    fp_player #(.NL(NL_FP)) u_fp (.go(go[0]), .fin(fin[0]), .errors(e[0]));
    ray_player #(.LU(2), .LB(3), .LT(5), .LF(3), .NL(X ? NL_A : NL_AS), .NR(X ? NR_A : NR_AS), .FULL(X), .VEC("vec_a.hex"), .RES("res_a.hex"),
                 .CUT("cut_a.hex"), .CUTRES("cutres_a.hex"),
                 .NAME("4 units x 8")) u_a (.go(go[1]), .fin(fin[1]), .errors(e[1]));
    if (X) begin : g_more
        ray_player #(.LU(1), .LB(1), .LT(1), .LF(1), .NL(NL_B), .NR(NR_B), .VEC("vec_b.hex"), .RES("res_b.hex"),
                     .NAME("2 units x 2")) u_b (.go(go[2]), .fin(fin[2]), .errors(e[2]));
        ray_player #(.LU(4), .LB(4), .LT(8), .LF(6), .NL(NL_C), .NR(NR_C), .VEC("vec_c.hex"), .RES("res_c.hex"),
                     .NAME("16 units x 16")) u_c (.go(go[3]), .fin(fin[3]), .errors(e[3]));
    end else begin : g_skip
        assign fin[3:2] = '1, e[2] = 0, e[3] = 0;
    end
    // long lists of batches
    ray_player #(.LU(1), .LB(8), .LT(3), .LF(3), .NL(X ? NL_E : NL_ES), .NR(X ? NR_E : NR_ES), .FULL(X), .VEC("vec_e.hex"), .RES("res_e.hex"),
                 .CUT("cut_e.hex"), .CUTRES("cutres_e.hex"),
                 .NAME("2 units x 256")) u_e (.go(go[4]), .fin(fin[4]), .errors(e[4]));
    // the default size
    ray_player #(.LU(7), .LB(10), .LT(8), .LF(6), .NL(X ? NL_D : NL_DS), .NR(X ? NR_D : NR_DS), .FILL(1), .FULL(X), .VEC("vec_d.hex"), .RES("res_d.hex"),
                 .CUT("cut_d.hex"), .CUTRES("cutres_d.hex"),
                 .NAME("defaults")) u_d (.go(go[5]), .fin(fin[5]), .errors(e[5]));
    initial begin
        #1;
        for (int i = 0; i < 6; i++) begin
            go[i] = 1;
            wait (fin[i]);
            if (e[i] != 0) begin $display("FAIL: %0d errors", e[i]); $finish; end
            #1;
        end
        $display("PASS");
        $finish;
    end
endmodule
