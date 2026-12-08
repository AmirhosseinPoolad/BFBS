// Self-checking TB for aes_keysearch: 4 cores. Searches from gen_vectors.py (AES from the
// Python cryptography package): FIPS-197 C.1 (key at offset 0), a random key hidden at offset
// 37 (core 1, 10th key), and a range that does not contain the key (no hit allowed). The
// reported core and recovered key must match.
`timescale 1ns/1ps
module tb_aes_keysearch;
    localparam NC = 4, CW = 2;
    reg clk = 0, rst = 1;
    always #5 clk = ~clk;
    reg cfg_we = 0, start = 0; reg [3:0] cfg_sel = 0; reg [31:0] cfg_data = 0;
    reg [CW-1:0] rd_core = 0; reg [2:0] rd_word = 0;
    wire busy, found; wire [31:0] rd_data;
    aes_keysearch #(.NC(NC), .CW(CW)) dut(.clk(clk), .rst(rst), .cfg_we(cfg_we), .cfg_sel(cfg_sel),
        .cfg_data(cfg_data), .start(start), .busy(busy), .found(found), .rd_core(rd_core), .rd_word(rd_word), .rd_data(rd_data));
    reg [31:0] v [0:3*19-1];
    integer s, i, c, w, errors;
    initial begin
        $readmemh("vec.hex", v); errors = 0;
        repeat (3) @(negedge clk); rst = 0;
        for (s = 0; s < 3; s = s + 1) begin
            for (i = 0; i < 13; i = i + 1) begin
                cfg_we = 1; cfg_sel = i; cfg_data = v[19*s + i]; @(negedge clk);
            end
            cfg_we = 0; start = 1; @(negedge clk); start = 0;
            @(negedge clk); while (busy) @(negedge clk);
            if (found !== v[19*s + 13][0]) begin errors = errors + 1; $display("FAIL search %0d: found %0d", s, found); end
            for (c = 0; c < NC; c = c + 1) begin
                rd_core = c; rd_word = 4; @(negedge clk);
                if (rd_data[0] !== (v[19*s + 13][0] && c == v[19*s + 14])) begin
                    errors = errors + 1; $display("FAIL search %0d core %0d: hit %0d", s, c, rd_data[0]);
                end
                if (rd_data[0])
                    for (w = 0; w < 4; w = w + 1) begin
                        rd_word = w; @(negedge clk);
                        if (rd_data !== v[19*s + 15 + w]) begin errors = errors + 1; $display("FAIL search %0d key word %0d: %h exp %h", s, w, rd_data, v[19*s + 15 + w]); end
                    end
            end
            $display("search %0d: found %0d", s, found);
        end
        if (errors == 0) $display("PASS (FIPS-197 vector, hidden key recovered, miss case)");
        else $display("FAIL: %0d errors", errors);
        $finish;
    end
endmodule
