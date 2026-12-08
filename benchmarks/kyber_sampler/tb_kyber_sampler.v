// Self-checking TB for kyber_sampler: G = 2 seeds (32 lanes = two Kyber-1024 matrices).
// Expected NTT-domain matrix coefficients come from gen_vectors.py (hashlib SHAKE128 + FIPS 203
// SampleNTT); every coefficient pair of every lane is read back and compared. A second run
// with the same seeds checks restart.
`timescale 1ns/1ps
module tb_kyber_sampler;
    localparam G = 2, NL = 16 * G;
    reg clk = 0, rst = 1;
    always #5 clk = ~clk;
    reg seed_we = 0, start = 0;
    reg [5:0] seed_grp = 0; reg [2:0] seed_word = 0; reg [31:0] seed_data = 0;
    reg [9:0] rd_lane = 0; reg [6:0] rd_addr = 0;
    wire busy, done; wire [23:0] rd_data;
    kyber_sampler #(.G(G)) dut(.clk(clk), .rst(rst), .seed_we(seed_we), .seed_grp(seed_grp),
        .seed_word(seed_word), .seed_data(seed_data), .start(start), .busy(busy), .done(done),
        .rd_lane(rd_lane), .rd_addr(rd_addr), .rd_data(rd_data));
    reg [31:0] seeds [0:8*G-1];
    reg [23:0] expv [0:128*NL-1];
    integer i, l, a, errors, run, cyc;
    initial begin
        $readmemh("seeds.hex", seeds); $readmemh("exp.hex", expv);
        errors = 0;
        repeat (3) @(negedge clk); rst = 0;
        for (i = 0; i < 8*G; i = i + 1) begin
            seed_we = 1; seed_grp = i / 8; seed_word = i % 8; seed_data = seeds[i];
            @(negedge clk);
        end
        seed_we = 0;
        for (run = 0; run < 2; run = run + 1) begin
            start = 1; @(negedge clk); start = 0;
            cyc = 0;
            @(negedge clk);
            while (!done) begin @(negedge clk); cyc = cyc + 1; end
            $display("run %0d: all %0d lanes done after %0d clocks", run, NL, cyc);
            for (l = 0; l < NL; l = l + 1)
                for (a = 0; a < 128; a = a + 1) begin
                    rd_lane = l; rd_addr = a;
                    @(negedge clk); @(negedge clk);
                    if (rd_data !== expv[128*l + a]) begin
                        errors = errors + 1;
                        if (errors < 10) $display("FAIL lane %0d pair %0d: got %h exp %h", l, a, rd_data, expv[128*l + a]);
                    end
                end
        end
        if (errors == 0) $display("PASS (%0d lanes x 256 coefficients, 2 runs)", NL);
        else $display("FAIL: %0d errors", errors);
        $finish;
    end
endmodule
