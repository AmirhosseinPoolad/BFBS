// Self-checking TB for sha256d_miner with vectors from gen_vectors.py (Python hashlib reference):
// (0) Bitcoin genesis block header, 2400 nonces around nonce 2083236893 with the real
//     difficulty-1 test (H7 == 0, H6 <= 0x00ffffff): exactly the genesis nonce must be found;
// (1) same range with a 1/256 share mask: the exact set of 12 golden nonces;
// (2) a random header scanning across the 2^32 nonce wrap with a 1/128 mask and a target.
`timescale 1ns/1ps
module tb_sha256d_miner;
    localparam int NC = 4;
    logic clk = 0, rst = 1, cfg_we = 0, start = 0; logic [3:0] cfg_addr = 0; logic [31:0] cfg_data = 0;
    logic busy; logic [NC-1:0] found; logic [NC*32-1:0] found_nonce;
    always #5 clk = ~clk;
    sha256d_miner dut(.*);
    logic [31:0] mid [8], tail [3], mask, target, base, gl [64], got [256];
    int ncyc, ng, ngot, errors = 0;
    `include "vectors.svh"

    task automatic cfg(input logic [3:0] a, input logic [31:0] d);
        @(posedge clk); #1; cfg_we = 1; cfg_addr = a; cfg_data = d; @(posedge clk); #1; cfg_we = 0;
    endtask

    always @(posedge clk) if (!rst) for (int c = 0; c < NC; c++) if (found[c]) begin
        got[ngot] = found_nonce[c*32 +: 32]; ngot = ngot + 1;
    end

    initial begin
        repeat (3) @(posedge clk); rst = 0;
        for (int t = 0; t < NT; t++) begin
            get_test(t);
            for (int i = 0; i < 8; i++) cfg(i, mid[i]);
            for (int i = 0; i < 3; i++) cfg(8 + i, tail[i]);
            cfg(11, mask); cfg(12, target); cfg(13, base); cfg(14, ncyc);
            ngot = 0;
            @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;
            @(posedge clk); while (busy) @(posedge clk);
            repeat (3) @(posedge clk);
            // sort what we got and compare with the expected (sorted) list
            for (int i = 0; i < ngot; i++) for (int j = 0; j + 1 < ngot - i; j++)
                if (got[j] > got[j+1]) begin logic [31:0] x; x = got[j]; got[j] = got[j+1]; got[j+1] = x; end
            if (ngot != ng) begin errors++; $display("test %0d: %0d golden nonces, expected %0d", t, ngot, ng); end
            for (int i = 0; i < ng && i < ngot; i++)
                if (got[i] !== gl[i]) begin errors++; $display("test %0d: nonce %0d = %h, expected %h", t, i, got[i], gl[i]); end
            $display("test %0d: %0d golden nonces found", t, ngot);
        end
        if (errors == 0) $display("PASS");
        else $display("FAIL %0d errors", errors);
        $finish;
    end
endmodule
