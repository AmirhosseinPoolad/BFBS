// Self-checking TB: 160 programs (a loop, stack overflow, jump into push data, memory limit, and
// random bytecode mixing all supported instructions) with storage persisting between programs.
// Halt status, remaining gas, stack, memory and return range must match a Python EVM model.
`timescale 1ns/1ps
module tb_evm_core;
    logic clk = 0, rst = 1, cwe = 0, ewe = 0, st = 0, busy, done, dm = 0; logic [12:0] ca = 0, ro; logic [7:0] cd = 0; logic [13:0] cs = 0, rl;
    logic [31:0] ed = 0, gi = 0, gl, dd; logic [3:0] stat; logic [10:0] sp; logic [8:0] mw; logic [9:0] da = 0; logic [2:0] dw = 0;
    always #5 clk = ~clk;
    evm_core dut(.clk(clk), .rst(rst), .code_we(cwe), .code_addr(ca), .code_data(cd), .code_size(cs), .env_we(ewe), .env_data(ed), .start(st), .gas_in(gi),
        .busy(busy), .done(done), .status(stat), .gas_left(gl), .sp_out(sp), .mem_words(mw), .ret_off(ro), .ret_len(rl), .dbg_mem(dm), .dbg_addr(da), .dbg_word(dw), .dbg_data(dd));
    int f, r, errors = 0, n, k; logic [255:0] v, w, g; int len, gas, es, eg, esp, em, ero, erl, ns, by, progs = 0;
    task rdw(input logic m, input int a, output logic [255:0] x);
        dm = m; da = a; for (int i = 0; i < 10; i++) begin dw = i; @(negedge clk); if (i >= 1 && i < 9) x[32*(i-1) +: 32] = dd; end
    endtask
    initial begin
        f = $fopen("vectors.txt", "r");
        repeat (3) @(negedge clk); rst = 0;
        r = $fscanf(f, "%h %h", v, w);
        for (int i = 0; i < 16; i++) begin ewe = 1; ed = (i < 8) ? v[32*i +: 32] : w[32*(i-8) +: 32]; @(negedge clk); end ewe = 0;
        while (busy) @(negedge clk);
        while ($fscanf(f, "%h %h %h %h %h %h %h %h %h", len, gas, es, eg, esp, em, ero, erl, ns) == 9) begin
            for (int i = 0; i < len; i++) begin r = $fscanf(f, "%h", by); cwe = 1; ca = i; cd = by; @(negedge clk); end
            cwe = 0; cs = len; gi = gas; st = 1; @(negedge clk); st = 0; n = 0;
            while (!done && n < 400000) begin @(negedge clk); n++; end
            k = errors;
            if (stat !== es || gl !== eg || sp !== esp || mw !== em || ro !== ero || rl !== erl) begin errors++; $display("prog %0d: st %0d gas %0d sp %0d mw %0d ret %0d+%0d exp %0d %0d %0d %0d %0d+%0d", progs, stat, gl, sp, mw, ro, rl, es, eg, esp, em, ero, erl); end
            for (int i = 0; i < ns; i++) begin r = $fscanf(f, "%h", v); rdw(0, esp - 1 - i, g); if (g !== v) begin errors++; if (errors < 20) $display("prog %0d stack-%0d %h exp %h", progs, i, g, v); end end
            for (int i = 0; i < em; i++) begin r = $fscanf(f, "%h", v); rdw(1, i, g); if (g !== v) begin errors++; if (errors < 20) $display("prog %0d mem %0d %h exp %h", progs, i, g, v); end end
            progs++; if (errors > 20) break;
        end
        if (errors == 0 && progs == 160) $display("PASS (%0d programs)", progs); else $display("FAIL %0d errors, %0d programs", errors, progs);
        $finish;
    end
endmodule
