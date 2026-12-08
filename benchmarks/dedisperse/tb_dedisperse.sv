// Self-checking TB for dedisperse: noise filterbank data (random 8-bit power) with injected
// dispersed pulses (a pulse at DM trial d0 arriving at each channel with the dispersion delay of
// the table). Every spectrum after the buffer fills: all 32 latched DM sums, best DM, best sum
// and trigger vs a model; for pulse spectra the best DM must be the injected one.
`timescale 1ns/1ps
module tb_dedisperse;
    localparam int NCH = 128, ND = 32, NSPEC = 1350;
    `include "delays.svh"
    logic clk = 0, rst = 1, sos = 0; logic [7:0] x = 0; logic [14:0] threshold = 15'd13000; logic [4:0] rd_dm = 0;
    logic [14:0] rd_sum, best_sum; logic out_valid, trigger; logic [4:0] best_dm;
    always #5 clk = ~clk;
    dedisperse dut(.*);

    logic [7:0] fb [NSPEC][NCH];
    int pulses_dm [NSPEC];
    int errors = 0, nchk = 0, nspec_out = 0, ndet = 0;

    initial begin
        for (int t = 0; t < NSPEC; t++) begin pulses_dm[t] = -1; for (int c = 0; c < NCH; c++) fb[t][c] = 8'(60 + $urandom % 40); end
        // pulses: arrival at the top channel at time t0 with DM trial d0 -> channel c at t0 + dly(d0, c)
        for (int p = 0; p < 6; p++) begin
            int t0, d0; t0 = 1040 + p * 45 - 1032 + 20; d0 = (p * 7 + 3) % ND;
            t0 = 40 + p * 45;
            for (int c = 0; c < NCH; c++) if (t0 + dly(d0, c) < NSPEC) fb[t0 + dly(d0, c)][c] = 8'd250;
            // aligned to the lowest channel: S_d(t) sums x_c(t - DMAX + dly) -> pulse peak at t = t0 + DMAX
            if (t0 + DMAX < NSPEC) pulses_dm[t0 + DMAX] = d0;
        end
        repeat (3) @(negedge clk); rst = 0;
        for (int t = 0; t < NSPEC; t++) for (int c = 0; c < NCH; c++) begin
            @(negedge clk); sos = (c == 0); x = fb[t][c];
            if (c == 3 && t > DMAX) begin
                // outputs of spectrum t-1 are valid now (latched at its end)
                int tt, bd; int s [ND]; int bs;
                tt = t - 1;
                for (int d = 0; d < ND; d++) begin
                    s[d] = 0;
                    for (int cc = 0; cc < NCH; cc++) s[d] += fb[tt - DMAX + dly(d, cc)][cc];
                end
                bd = 0; bs = s[0];
                for (int d = 1; d < ND; d++) if (s[d] > bs) begin bs = s[d]; bd = d; end
                for (int d = 0; d < ND; d++) if (dut.sums[d*15 +: 15] !== 15'(s[d])) begin
                    errors++; if (errors < 10) $display("t %0d dm %0d: %0d exp %0d", tt, d, dut.sums[d*15 +: 15], s[d]);
                end
                if (best_dm !== bd || best_sum !== 15'(bs) || trigger !== (bs > threshold)) begin
                    errors++; if (errors < 10) $display("t %0d: best %0d/%0d trig %b exp %0d/%0d", tt, best_dm, best_sum, trigger, bd, bs);
                end
                if (pulses_dm[tt] >= 0) begin
                    ndet++;
                    if (best_dm !== pulses_dm[tt] || !trigger) begin errors++; $display("pulse at t %0d: detected dm %0d trig %b, injected %0d", tt, best_dm, trigger, pulses_dm[tt]); end
                end
                nchk++;
            end
        end
        if (errors == 0 && ndet >= 5) $display("PASS (%0d spectra checked, %0d pulses detected)", nchk, ndet);
        else $display("FAIL %0d errors, %0d pulses", errors, ndet);
        $finish;
    end
endmodule
