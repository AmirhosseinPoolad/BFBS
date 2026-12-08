`timescale 1ns/1ps
module tb;
    reg clk = 0; always #5 clk = ~clk;
    reg rst = 1; reg [63:0] d = 0; reg [7:0] k = 0; reg v = 0, l = 0;
    wire [31:0] fcs, fc, ec; wire fv, ok;
    crc32_eth64 dut(clk, rst, d, k, v, l, fcs, fv, ok, fc, ec);
    reg [7:0] buf_ [0:255];
    integer errs = 0, n, i, j;
    // reference bitwise CRC
    function [31:0] ref_crc(input integer len);
        integer a, b; reg [31:0] c;
        begin c = 32'hFFFFFFFF;
            for (a = 0; a < len; a = a + 1) begin c = c ^ buf_[a];
                for (b = 0; b < 8; b = b + 1) c = c[0] ? (c >> 1) ^ 32'hEDB88320 : c >> 1; end
            ref_crc = ~c; end
    endfunction
    task send(input integer len);
        begin
            for (i = 0; i < len; i = i + 8) begin
                d = 0; k = 0;
                for (j = 0; j < 8; j = j + 1) if (i + j < len) begin d[8*j +: 8] = buf_[i+j]; k[j] = 1; end
                v = 1; l = (i + 8 >= len); @(posedge clk); #1;
            end
            v = 0; l = 0; @(posedge clk); #1;
        end
    endtask
    reg [31:0] r;
    initial begin
        repeat (2) @(posedge clk); #1 rst = 0;
        // "123456789" -> CBF43926
        for (i = 0; i < 9; i = i + 1) buf_[i] = "1" + i;
        send(9);
        if (fcs !== 32'hCBF43926) begin errs = errs + 1; $display("FAIL check value %h", fcs); end
        // random frames of many lengths, generate then check with appended FCS
        for (n = 1; n <= 70; n = n + 3) begin
            for (i = 0; i < n; i = i + 1) buf_[i] = $random;
            send(n); r = ref_crc(n);
            if (fcs !== r) begin errs = errs + 1; $display("FAIL len %0d %h vs %h", n, fcs, r); end
            {buf_[n+3], buf_[n+2], buf_[n+1], buf_[n]} = r;
            send(n + 4);
            if (!ok) begin errs = errs + 1; $display("FAIL residue len %0d", n); end
            buf_[0] = buf_[0] ^ 8'h10; send(n + 4);
            if (ok) begin errs = errs + 1; $display("FAIL corrupted frame accepted len %0d", n); end
        end
        if (errs == 0 && ec == 49 && fc == 73) $display("PASS"); else $display("FAIL errs=%0d ec=%0d fc=%0d", errs, ec, fc);
        $finish;
    end
endmodule
