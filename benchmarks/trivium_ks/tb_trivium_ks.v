// Self-checking TB for trivium_ks: a direct model of the Trivium specification (state s1..s288
// set in parallel, 4*288 blank rounds, z_i = t1+t2+t3) gives the expected keystream; 4 random
// key/IV pairs (plus all-zero and all-one) x 2000 keystream bits each; re-init mid-stream.
`timescale 1ns/1ps
module tb_trivium_ks;
    reg clk = 0, rst = 1, init = 0; reg [79:0] key = 0, iv = 0;
    wire ks, ks_valid;
    always #5 clk = ~clk;
    trivium_ks dut(.clk(clk), .rst(rst), .init(init), .key(key), .iv(iv), .ks(ks), .ks_valid(ks_valid));

    reg s [1:288];
    reg t1, t2, t3, zz;
    integer i, k, n, errors = 0, total = 0;

    task ref_init(input [79:0] kk, input [79:0] vv);
        begin
            for (i = 1; i <= 288; i = i + 1) s[i] = 0;
            for (i = 1; i <= 80; i = i + 1) begin s[i] = kk[i-1]; s[93+i] = vv[i-1]; end
            s[286] = 1; s[287] = 1; s[288] = 1;
            for (k = 0; k < 1152; k = k + 1) ref_step;
        end
    endtask
    task ref_step;
        begin
            t1 = s[66] ^ s[93]; t2 = s[162] ^ s[177]; t3 = s[243] ^ s[288];
            zz = t1 ^ t2 ^ t3;
            t1 = t1 ^ (s[91] & s[92]) ^ s[171];
            t2 = t2 ^ (s[175] & s[176]) ^ s[264];
            t3 = t3 ^ (s[286] & s[287]) ^ s[69];
            for (i = 93; i >= 2; i = i - 1) s[i] = s[i-1];   s[1] = t3;
            for (i = 177; i >= 95; i = i - 1) s[i] = s[i-1]; s[94] = t1;
            for (i = 288; i >= 179; i = i - 1) s[i] = s[i-1]; s[178] = t2;
        end
    endtask

    task run(input [79:0] kk, input [79:0] vv, input integer nbits);
        begin
            ref_init(kk, vv);
            @(negedge clk); key = kk; iv = vv; init = 1; @(negedge clk); init = 0;
            n = 0;
            while (n < nbits) begin
                @(posedge clk); #1;
                if (ks_valid) begin
                    ref_step;
                    if (ks !== zz) begin errors = errors + 1; if (errors < 10) $display("key %h bit %0d: %b exp %b", kk, n, ks, zz); end
                    n = n + 1; total = total + 1;
                end
            end
        end
    endtask

    initial begin
        repeat (3) @(negedge clk); rst = 0;
        run(80'h0, 80'h0, 2000);
        run({80{1'b1}}, {80{1'b1}}, 2000);
        run({$random, $random, $random}, {$random, $random, $random}, 2000);
        run(80'h0123456789ABCDEF0123, 80'hFEDCBA98765432100011, 2000);
        run({$random, $random, $random}, {$random, $random, $random}, 300);   // re-init mid-stream
        run({$random, $random, $random}, {$random, $random, $random}, 2000);
        if (errors == 0) $display("PASS (%0d keystream bits)", total);
        else $display("FAIL %0d errors", errors);
        $finish;
    end
endmodule
