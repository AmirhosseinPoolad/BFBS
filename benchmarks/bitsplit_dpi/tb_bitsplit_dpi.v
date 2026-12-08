// Self-checking TB for bitsplit_dpi: 4 tiles (64 random patterns of 1..12 bytes over a small
// alphabet) and 3 ports, tables built by gen_vectors.py (binary Aho-Corasick per bit, with
// failure-function outputs). Three packet streams with embedded pattern occurrences and idle
// gaps are fed in parallel; per port/tile match-position counts and pattern-hit bitmaps are
// compared with a naive string-search reference. A second pass after clr checks clearing.
`timescale 1ns/1ps
module tb_bitsplit_dpi;
    localparam NT = 4, TW = 2, NP = 3, PW = 2;
    reg clk = 0;
    always #5 clk = ~clk;
    reg tbl_we = 0, root_we = 0, clr = 0;
    reg [TW-1:0] tbl_tile = 0, rd_tile = 0; reg [2:0] tbl_bit = 0; reg [7:0] tbl_state = 0;
    reg [31:0] tbl_data = 0; reg [NP-1:0] in_v = 0, in_sof = 0; reg [8*NP-1:0] in_b = 0;
    reg [PW-1:0] rd_port = 0;
    wire [31:0] rd_data;
    bitsplit_dpi #(.NT(NT), .TW(TW), .NP(NP), .PW(PW)) dut(.clk(clk), .tbl_we(tbl_we), .root_we(root_we),
        .tbl_tile(tbl_tile), .tbl_bit(tbl_bit), .tbl_state(tbl_state), .tbl_data(tbl_data), .clr(clr),
        .in_v(in_v), .in_sof(in_sof), .in_b(in_b), .rd_port(rd_port), .rd_tile(rd_tile), .rd_data(rd_data));
    reg [31:0] tbl [0:NT*8*256-1];
    reg [15:0] roots [0:NT*8-1];
    reg [31:0] strm [0:65535];
    reg [31:0] expv [0:NP*NT-1];
    integer i, p, len, errors, pass;
    initial begin
        $readmemh("tables.hex", tbl); $readmemh("roots.hex", roots);
        $readmemh("stream.hex", strm); $readmemh("exp.hex", expv);
        errors = 0; len = strm[0];
        for (i = 0; i < NT*8*256; i = i + 1) begin
            @(negedge clk); tbl_we = 1; tbl_tile = i / 2048; tbl_bit = (i / 256) % 8; tbl_state = i % 256; tbl_data = tbl[i];
        end
        @(negedge clk); tbl_we = 0;
        for (i = 0; i < NT*8; i = i + 1) begin
            @(negedge clk); root_we = 1; tbl_tile = i / 8; tbl_bit = i % 8; tbl_data = roots[i];
        end
        @(negedge clk); root_we = 0;
        for (pass = 0; pass < 2; pass = pass + 1) begin
            @(negedge clk); clr = 1; @(negedge clk); clr = 0;
            for (i = 0; i < len; i = i + 1) begin
                for (p = 0; p < NP; p = p + 1) begin
                    in_v[p] = strm[1 + i*NP + p][9]; in_sof[p] = strm[1 + i*NP + p][8];
                    in_b[8*p +: 8] = strm[1 + i*NP + p][7:0];
                end
                @(negedge clk);
            end
            in_v = 0; in_sof = 0;
            repeat (4) @(negedge clk);
            for (p = 0; p < NP; p = p + 1)
                for (i = 0; i < NT; i = i + 1) begin
                    rd_port = p; rd_tile = i; @(negedge clk); @(negedge clk); @(negedge clk);
                    if (rd_data !== expv[p*NT + i]) begin
                        errors = errors + 1;
                        $display("FAIL pass %0d port %0d tile %0d: got %h exp %h", pass, p, i, rd_data, expv[p*NT + i]);
                    end
                end
        end
        if (errors == 0) $display("PASS (%0d ports x %0d tiles, %0d stream cycles, 2 passes)", NP, NT, len);
        else $display("FAIL: %0d errors", errors);
        $finish;
    end
endmodule
