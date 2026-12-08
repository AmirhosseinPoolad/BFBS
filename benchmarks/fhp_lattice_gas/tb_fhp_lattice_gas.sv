// Self-checking TB for fhp_lattice_gas: loads a random lattice (30% particle density, 5%
// obstacles), runs 1, 7 and 40 steps and after each run reads the whole lattice back through
// the shift chain in loop-back mode (sh_in = sh_out, so the state is preserved), comparing it
// with the Python reference (gen_vectors.py, vec<R>x<C>/{init,exp}.hex).
// Lattice size: TB_ROWS x TB_COLS (default 16x16; the RTL default 256x256 is too slow for iverilog).
`timescale 1ns/1ps
`ifndef TB_ROWS
`define TB_ROWS 16
`endif
`ifndef TB_COLS
`define TB_COLS 16
`endif
module tb_fhp_lattice_gas;
    localparam R = `TB_ROWS, C = `TB_COLS, N = R * C, NRUN = 3;
    reg clk = 0, rst = 1;
    always #5 clk = ~clk;

    reg        sh_en, run;
    reg  [6:0] sh_in;
    reg [15:0] steps;
    wire [6:0] sh_out;
    wire       busy;
    reg        loop;

    fhp_lattice_gas #(.ROWS(R), .COLS(C)) dut(.clk(clk), .rst(rst), .sh_en(sh_en), .sh_in(loop ? sh_out : sh_in),
        .sh_out(sh_out), .run(run), .steps(steps), .busy(busy));

    reg [7:0] init [0:N-1];
    reg [7:0] expv [0:NRUN*N-1];
    integer i, k, errors, nruns [0:NRUN-1];

    initial begin
        nruns[0] = 1; nruns[1] = 7; nruns[2] = 40;
        $readmemh($sformatf("vec%0dx%0d/init.hex", R, C), init);
        $readmemh($sformatf("vec%0dx%0d/exp.hex", R, C), expv);
        errors = 0; sh_en = 0; run = 0; sh_in = 0; steps = 0; loop = 0;
        repeat (3) @(negedge clk); rst = 0;
        for (i = 0; i < N; i = i + 1) begin sh_en = 1; sh_in = init[i]; @(negedge clk); end
        sh_en = 0;
        for (k = 0; k < NRUN; k = k + 1) begin
            run = 1; steps = nruns[k]; @(negedge clk); run = 0;
            while (busy) @(negedge clk);
            repeat (2) @(negedge clk);
            loop = 1;
            for (i = 0; i < N; i = i + 1) begin
                if (sh_out !== expv[k*N + i][6:0]) begin
                    errors = errors + 1;
                    if (errors < 10) $display("FAIL run %0d shift %0d: got %h exp %h", k, i, sh_out, expv[k*N + i]);
                end
                sh_en = 1; @(negedge clk);
            end
            sh_en = 0; loop = 0;
            $display("checkpoint %0d (%0d steps) checked", k, nruns[k]);
        end
        if (errors == 0) $display("PASS"); else $display("FAIL (%0d errors)", errors);
        $finish;
    end
endmodule
