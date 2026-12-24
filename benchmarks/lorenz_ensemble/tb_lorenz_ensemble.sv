// Self-checking TB (4 members): 3000 steps, state and spread checked bit for bit after steps 1, 2,
// 10, 500 and 3000 against NumPy float32 evaluating the same expressions. Because the system is
// chaotic a single wrong rounding would change every later checkpoint.
`timescale 1ns/1ps
module tb_lorenz_ensemble;
    logic clk = 0, rst = 1, pw = 0, sw = 0, step = 0; logic [1:0] sel = 0, mb = 0; logic [31:0] d = 0, q, ts, sp;
    always #5 clk = ~clk;
    lorenz_ensemble #(.M(4)) dut(.clk(clk), .rst(rst), .par_we(pw), .st_we(sw), .sel(sel), .member(mb), .din(d), .step(step), .dout(q), .t_step(ts), .spread(sp));
    logic [31:0] v [0:80]; int errors = 0, p = 16, done = 0, tgt;
    initial begin
        $readmemh("vectors.hex", v);
        repeat (3) @(negedge clk); rst = 0;
        for (int i = 0; i < 4; i++) begin pw = 1; sel = i; d = v[i]; @(negedge clk); end
        pw = 0;
        for (int i = 0; i < 12; i++) begin sw = 1; mb = i / 3; sel = i % 3; d = v[4+i]; @(negedge clk); end
        sw = 0;
        for (int c = 0; c < 5; c++) begin
            tgt = c == 0 ? 1 : c == 1 ? 2 : c == 2 ? 10 : c == 3 ? 500 : 3000;
            step = 1; while (done < tgt) begin @(negedge clk); done++; end step = 0;
            repeat (5) @(negedge clk);
            for (int i = 0; i < 12; i++) begin mb = i / 3; sel = i % 3; @(negedge clk); if (q !== v[p] || ^q === 1'bx) begin errors++; if (errors < 9) $display("step %0d m%0d s%0d %h exp %h", tgt, mb, sel, q, v[p]); end p++; end
            if (sp !== v[p] || ts !== tgt) begin errors++; $display("step %0d spread %h exp %h", tgt, sp, v[p]); end p++;
        end
        if (errors == 0) $display("PASS (3000 steps)"); else $display("FAIL %0d errors", errors);
        $finish;
    end
endmodule
