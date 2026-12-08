// Self-checking TB for rv_manycore: a 4x4 torus (override with -DTB_R=3 -DTB_C=5) runs the
// SPMD C program sw/prog.c (clang rv32im; sieve, byte/half arrays, sort, RV32M incl.
// divide-by-zero/overflow, then east and south systolic shifts over the blocking mailboxes).
// Every core's halt result is compared with the host-compiled reference (sw/expected_RxC.txt).
`timescale 1ns/1ps
`ifndef TB_R
`define TB_R 4
`define TB_C 4
`define TB_EXP "sw/expected_4x4.txt"
`endif
module tb_rv_manycore;
    localparam R = `TB_R, C = `TB_C, N = R * C;
    reg clk = 0, run = 0, im_we = 0;
    always #5 clk = ~clk;
    reg [10:0] im_addr = 0; reg [31:0] im_data = 0; reg [10:0] rd_core = 0;
    wire [32:0] rd_data; wire all_halted;
    rv_manycore #(.R(R), .C(C)) dut(.clk(clk), .run(run), .im_we(im_we), .im_addr(im_addr),
        .im_data(im_data), .rd_core(rd_core), .rd_data(rd_data), .all_halted(all_halted));
    reg [31:0] prog [0:2047];
    reg [31:0] expv [0:N-1];
    integer i, errors, cyc;
    initial begin
        for (i = 0; i < 2048; i = i + 1) prog[i] = 32'h00000013;
        $readmemh("sw/prog.hex", prog);
        $readmemh(`TB_EXP, expv);
        errors = 0;
        for (i = 0; i < 2048; i = i + 1) begin
            @(negedge clk); im_we = 1; im_addr = i; im_data = prog[i];
        end
        @(negedge clk); im_we = 0;
        repeat (3) @(negedge clk);
        run = 1; cyc = 0;
        while (!all_halted && cyc < 400000) begin @(negedge clk); cyc = cyc + 1; end
        $display("%0d cores halted after %0d clocks", N, cyc);
        for (i = 0; i < N; i = i + 1) begin
            rd_core = i; @(negedge clk); @(negedge clk);
            if (rd_data !== {1'b1, expv[i]}) begin
                errors = errors + 1;
                $display("FAIL core %0d (%0d,%0d): got %h exp %h", i, i / C, i % C, rd_data, expv[i]);
            end
        end
        if (errors == 0) $display("PASS (%0dx%0d torus, all results match host reference)", R, C);
        else $display("FAIL: %0d errors", errors);
        $finish;
    end
endmodule
