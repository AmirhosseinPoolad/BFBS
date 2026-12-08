`timescale 1ns/1ps
// Loads sw/prog.hex (built by sw/build.sh), runs it, and compares every MMIO output
// with sw/expected.txt (the same C program compiled and run on the host).
module tb;
    logic clk = 0; always #5 clk = ~clk;
    logic rst = 1, host_we = 0; logic [13:0] host_addr = 0; logic [31:0] host_data = 0;
    logic [31:0] io_out, exit_code; logic io_valid, halted;
    rv32i_core dut(.*);
    logic [31:0] prog [16384]; logic [31:0] exp_v [64];
    int nexp, got = 0, errs = 0, fd;
    initial begin
        for (int i = 0; i < 16384; i++) prog[i] = 32'h0000_0013;   // nop
        $readmemh("sw/prog.hex", prog);
        fd = $fopen("sw/expected.txt", "r"); nexp = 0;
        while ($fscanf(fd, "%h\n", exp_v[nexp]) == 1) nexp++;
        $fclose(fd);
        @(negedge clk);
        for (int i = 0; i < 1024; i++) begin host_we = 1; host_addr = i; host_data = prog[i]; @(negedge clk); end
        host_we = 0; @(negedge clk); rst = 0;
    end
    always @(posedge clk) if (!rst && io_valid) begin
        if (got >= nexp || io_out !== exp_v[got]) begin
            errs++; $display("FAIL output %0d: %h exp %h", got, io_out, exp_v[got]);
        end
        got++;
    end
    initial begin
        wait (halted === 1'b1); @(posedge clk);
        $display("halted after %0d cycles, exit %h, %0d outputs", dut.cycles, exit_code, got);
        if (errs == 0 && got == nexp && exit_code == 32'h600D) $display("PASS");
        else $display("FAIL errs=%0d got=%0d/%0d exit=%h", errs, got, nexp, exit_code);
        $finish;
    end
    initial begin #50_000_000 $display("FAIL timeout pc=%h", dut.pc); $finish; end
endmodule
