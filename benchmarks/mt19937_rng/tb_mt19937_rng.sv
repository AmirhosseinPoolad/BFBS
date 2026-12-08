// Self-checking TB for mt19937_rng: an array-based reference of the original mt19937ar.c
// (init_genrand + genrand_int32) is compared word by word for 3 seeds (20000 outputs each,
// random en gaps); also the published std::mt19937 values for the default seed 5489:
// output #1 = 3499211612 and output #10000 = 4123659995.
`timescale 1ns/1ps
module tb_mt19937_rng;
    logic clk = 0, rst = 1, seed_we = 0, en = 0; logic [31:0] seed = 0;
    logic busy, out_valid; logic [31:0] out;
    always #5 clk = ~clk;
    mt19937_rng dut(.*);

    logic [31:0] mt [624]; int mti, errors = 0, nout;
    task automatic ref_seed(logic [31:0] s);
        mt[0] = s;
        for (int i = 1; i < 624; i++) mt[i] = 32'd1812433253 * (mt[i-1] ^ (mt[i-1] >> 30)) + i;
        mti = 624;
    endtask
    function automatic logic [31:0] ref_next();
        logic [31:0] y;
        if (mti >= 624) begin
            for (int k = 0; k < 624; k++) begin
                y = (mt[k] & 32'h8000_0000) | (mt[(k+1) % 624] & 32'h7FFF_FFFF);
                mt[k] = mt[(k+397) % 624] ^ (y >> 1) ^ (y[0] ? 32'h9908_B0DF : 0);
            end
            mti = 0;
        end
        y = mt[mti]; mti++;
        y ^= (y >> 11); y ^= (y << 7) & 32'h9D2C_5680; y ^= (y << 15) & 32'hEFC6_0000; y ^= (y >> 18);
        return y;
    endfunction

    task automatic run(logic [31:0] s, int n);
        logic [31:0] e;
        ref_seed(s);
        @(negedge clk); seed_we = 1; seed = s; @(negedge clk); seed_we = 0;
        while (busy) @(negedge clk);
        nout = 0;
        while (nout < n) begin
            en = ($urandom % 5) != 0;
            @(posedge clk); #1;
            if (out_valid) begin
                e = ref_next();
                if (out !== e) begin errors++; if (errors < 10) $display("seed %0d out #%0d: %0d exp %0d", s, nout + 1, out, e); end
                if (s == 5489 && nout == 0 && out !== 32'd3499211612) begin errors++; $display("first output %0d", out); end
                if (s == 5489 && nout == 9999 && out !== 32'd4123659995) begin errors++; $display("10000th output %0d", out); end
                nout++;
            end
            @(negedge clk);
        end
        en = 0;
    endtask

    initial begin
        repeat (3) @(posedge clk); rst = 0;
        run(5489, 20000);
        run(32'hDEADBEEF, 20000);
        run(0, 20000);
        if (errors == 0) $display("PASS (3 seeds x 20000 outputs)");
        else $display("FAIL %0d errors", errors);
        $finish;
    end
endmodule
