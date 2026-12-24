// Self-checking TB: 64 vectors (4 keys x 16 messages, the first being the reference vector of the
// SipHash paper's test set) generated with OpenSSL's SIPHASH MAC; {key, message, hash} per line.
`timescale 1ns/1ps
module tb_siphash_pipe;
    reg clk = 0, rst = 1, key_we = 0, in_valid = 0; reg [127:0] data = 0;
    wire out_valid; wire [63:0] hash; wire [19:0] bucket;
    always #5 clk = ~clk;
    siphash_pipe dut(.clk(clk), .rst(rst), .key_we(key_we), .in_valid(in_valid), .data(data),
                     .out_valid(out_valid), .hash(hash), .bucket(bucket));
    reg [319:0] vec [0:63];
    integer i, j, n = 0, errors = 0;
    always @(posedge clk) if (out_valid) begin
        if (hash !== vec[n][63:0] || bucket !== vec[n][19:0]) begin errors = errors + 1; $display("%0d: %h exp %h", n, hash, vec[n][63:0]); end
        n = n + 1;
    end
    initial begin
        $readmemh("vectors.hex", vec);
        repeat (30) @(negedge clk); rst = 0;
        for (i = 0; i < 4; i = i + 1) begin
            key_we = 1; data = vec[16*i][319:192]; @(negedge clk); key_we = 0;
            for (j = 0; j < 16; j = j + 1) begin
                in_valid = 1; data = vec[16*i+j][191:64]; @(negedge clk);
                if (j % 5 == 2) begin in_valid = 0; data = {4{$random}}; @(negedge clk); end
            end
            in_valid = 0;
        end
        repeat (40) @(negedge clk);
        if (errors == 0 && n == 64) $display("PASS (%0d hashes)", n); else $display("FAIL %0d errors, n=%0d", errors, n);
        $finish;
    end
endmodule
