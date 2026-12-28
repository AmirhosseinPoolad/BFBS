// Self-checking testbench for cic_decimator.
//  - Every result is compared bit for bit with a direct-form model: the input bits are convolved with
//    the impulse response of four length-R boxcars, rounded, and convolved with the 31 coefficients read
//    from coef.hex. Clip flag, number of results, and latency from the completing sample are checked too.
//  - Stimuli: random bits, long runs (FIR overshoot, both signs), constant and alternating inputs, with a
//    sample in every clock and with random gaps, at all rates in both modes; restarts and resets at
//    arbitrary times, including while the FIR is busy.
//  - Sine waves through a behavioural 2nd-order sigma-delta modulator: passband gain, stopband rejection
//    and signal-to-noise ratio of the DUT output. The gain is relative to the tone in the bitstream, so the
//    modulator's own frequency response does not count.
`timescale 1ns/1ps
module tb_cic_decimator;
    localparam NMAX = 1 << 19;
    localparam LAT_BYP = 8, LAT_FIR = 29;   // clock edges from taking the sample to seeing the result
    reg clk = 0, rst = 1;
    always #5 clk = ~clk;
    reg cfg_valid = 0, cfg_bypass = 0, mod_valid = 0, mod_data = 0;
    reg [2:0] cfg_rate = 0;
    wire out_valid, out_ovf;
    wire signed [17:0] out_data;
    cic_decimator dut(.clk(clk), .rst(rst), .cfg_valid(cfg_valid), .cfg_rate(cfg_rate), .cfg_bypass(cfg_bypass),
        .mod_valid(mod_valid), .mod_data(mod_data), .out_valid(out_valid), .out_data(out_data), .out_ovf(out_ovf));

    integer errors = 0, checks = 0, clip_hi = 0, clip_lo = 0, clip_byp = 0;
    task fail(input [8*40-1:0] what, input integer a, b);
        begin
            errors = errors + 1;
            if (errors <= 10) $display("FAIL @%0t %0s: got %0d expected %0d", $time, what, a, b);
        end
    endtask

    // ------------------------------------------------------------ model
    reg         bits [0:NMAX-1];           // input since the last restart
    integer     n;                         // number of samples since the last restart
    integer     m_r, m_byp;                // rate and mode
    integer     h_r = 0;                   // rate that h was built for
    reg  signed [63:0] h [0:1023], g [0:1023];
    reg  signed [15:0] cf [0:15];
    integer     cic [0:65535];             // settled CIC results
    integer     ncic;
    integer     e_data [0:63], e_time [0:63], e_ovf [0:63];     // expected results not yet seen
    integer     e_in, e_out;
    integer     cycle = 0;

    task build_h;                          // coefficients of ((1 + z + .. + z^(R-1)))^4
        integer i, j, t;
        if (m_r != h_r) begin
            h_r = m_r;
            for (i = 0; i < 4*m_r; i = i + 1) h[i] = i == 0;
            for (t = 0; t < 4; t = t + 1) begin
                for (i = 0; i < 4*m_r; i = i + 1) begin
                    g[i] = 0;
                    for (j = 0; j < m_r; j = j + 1) if (i >= j) g[i] = g[i] + h[i-j];
                end
                for (i = 0; i < 4*m_r; i = i + 1) h[i] = g[i];
            end
        end
    endtask
    reg signed [63:0] y;
    task expect_result(input signed [63:0] v, input integer lat);
        begin
            e_ovf[e_in % 64] = 0; e_data[e_in % 64] = v;
            if (v > 131071)  begin e_data[e_in % 64] = 131071;  e_ovf[e_in % 64] = 1; end
            if (v < -131072) begin e_data[e_in % 64] = -131072; e_ovf[e_in % 64] = 1; end
            e_time[e_in % 64] = cycle + lat;
            e_in = e_in + 1;
            if (e_in - e_out > 60) fail("results missing", e_out, e_in);
        end
    endtask
    task model_sample(input bitv);
        integer i;
        begin
            bits[n] = bitv; n = n + 1;
            if (n % m_r == 0 && n >= 4*m_r) begin
                y = 0;
                for (i = 0; i <= 4*m_r - 4; i = i + 1)
                    y = bits[n - 4 - i] ? y + h[i] : y - h[i];
                // full scale R^4 becomes 2^17, rounding half up
                y = (y * 262144 + m_r*m_r*m_r*m_r) >>> (1 + 4*$clog2(m_r));
                if (m_byp) expect_result(y, LAT_BYP);
                else begin
                    cic[ncic] = y > 131071 ? 131071 : y; ncic = ncic + 1;
                    if (ncic >= 31 && ncic % 2 == 1) begin
                        y = 16384;
                        for (i = 0; i < 31; i = i + 1) y = y + cf[i < 16 ? i : 30 - i] * cic[ncic - 1 - i];
                        expect_result(y >>> 15, LAT_FIR);
                    end
                end
            end
        end
    endtask

    // ------------------------------------------------------------ checker
    integer cap = 0, ncap = 0;             // record results for the sine tests
    integer rec [0:4095];
    always @(posedge clk) begin
      // Sample the registered output before reset or configuration takes effect on this edge.
      if (e_out < e_in && cycle == e_time[e_out % 64]) begin
        if (out_valid !== 1'b1) fail("missing result at deadline", out_valid, 1);
        else begin
            checks = checks + 1;
            if (out_data !== e_data[e_out % 64]) fail("data", out_data, e_data[e_out % 64]);
            if (out_ovf !== e_ovf[e_out % 64])   fail("overflow flag", out_ovf, e_ovf[e_out % 64]);
            if (out_ovf && m_byp) clip_byp = clip_byp + 1;
            if (out_ovf && !m_byp && out_data > 0) clip_hi = clip_hi + 1;
            if (out_ovf && !m_byp && out_data < 0) clip_lo = clip_lo + 1;
        end
        e_out = e_out + 1;
      end else if (out_valid === 1'b1) fail("unexpected result", out_data, 0);
      else if (out_valid !== 1'b0 && cycle > 1) fail("out_valid is X", 0, 0);
      if (out_valid === 1'b1 && cap && ncap < 4096) begin rec[ncap] = out_data; ncap = ncap + 1; end
      cycle = cycle + 1;
    end

    // ------------------------------------------------------------ stimulus; all inputs change after negedge
    integer gap;                           // chance in percent that a clock carries no sample
    task sample(input bitv);
        begin
            while ($urandom_range(99) < gap) begin mod_valid = 0; mod_data = $urandom; @(negedge clk); end
            mod_valid = 1; mod_data = bitv;
            model_sample(bitv);
            @(negedge clk);
            mod_valid = 0;
        end
    endtask
    task forget; begin n = 0; ncic = 0; e_in = 0; e_out = 0; end endtask
    // restart through the configuration port, with a sample that must be ignored
    task restart(input integer rate, input integer byp);
        begin
            cfg_valid = 1; cfg_rate = rate; cfg_bypass = byp; mod_valid = 1; mod_data = $urandom;
            // a result that leaves on this very edge is still sampled by the checker, so forget after it
            @(posedge clk); #1 forget;
            m_r = rate > 5 ? 256 : 8 << rate; m_byp = byp; build_h;
            @(negedge clk);
            cfg_valid = 0; mod_valid = 0; cfg_rate = $urandom; cfg_bypass = $urandom;
        end
    endtask
    task flush;                            // let the last results out and check that none is missing
        begin
            repeat (40) @(negedge clk);
            checks = checks + 1;
            if (e_in != e_out) fail("number of results", e_out, e_in);
        end
    endtask

    // kind 0 random bits, 1 random runs, 2 ones, 3 zeros, 4 alternating, 5 the sign pattern of the FIR
    task traffic(input integer kind, input integer count);
        integer i, run, val;
        begin
            run = 0; val = 0;
            for (i = 0; i < count; i = i + 1) begin
                if (kind == 1 && run == 0) begin run = 1 + $urandom_range(m_r * 12); val = !val; end
                run = run - 1;
                case (kind)
                    0: sample($urandom);
                    1: sample(val);
                    2: sample(1'b1);
                    3: sample(1'b0);
                    4: sample(i);
                    default: begin
                        val = (i / m_r) % 31;
                        sample(cf[val < 16 ? val : 30 - val] < 0 ? (i / (31*m_r)) & 1 : ~(i / (31*m_r)) & 1);
                    end
                endcase
            end
        end
    endtask

    task restart_boundary(input integer byp, input integer offset);
        integer due;
        begin
            gap = 0;
            restart(0, byp);
            traffic(2, 8 * (byp ? 4 : 34));      // schedule exactly one positive full-scale result
            if (e_in != 1) fail("boundary setup result count", e_in, 1);
            due = e_time[0];
            repeat ((byp ? LAT_BYP : LAT_FIR) - 1 + offset) @(negedge clk);
            if (cycle != due + offset) fail("configuration edge", cycle, due + offset);
            restart(0, byp);
            traffic(3, 8 * (byp ? 4 : 34));      // fresh history must give a negative result
            flush;
            if (e_out != 1) fail("first result after restart", e_out, 1);
        end
    endtask

    task reset_over_config;
        begin
            gap = 0;
            restart(0, 0);
            traffic(2, 34*8 + 15);                // one FIR result in flight
            rst = 1; cfg_valid = 1; cfg_rate = 0; cfg_bypass = 1; mod_valid = 1; mod_data = 1;
            @(posedge clk); #1 forget;
            m_r = 256; m_byp = 0; build_h;
            @(negedge clk); rst = 0; cfg_valid = 0; mod_valid = 0;
            traffic(3, 36*256);                   // no configuration between reset and these samples
            flush;
            if (e_out != 2) fail("settled FIR results after reset", e_out, 2);
        end
    endtask

    // ------------------------------------------------------------ sine through a sigma-delta modulator
    real pi, u, w1, w2, fb, bs, bc, si, co, dc, amp, sig, res, gain, snr;
    // f: frequency relative to the CIC output rate, fout its bin in NP results
    task tone(input integer rate, input real a, input integer num, input integer np);
        integer i, total; real f, ph;
        begin
            restart(rate, 0); gap = 0; w1 = 0; w2 = 0; ncap = 0; bs = 0; bc = 0;
            f = num; f = f / (2*np);                          // num whole periods in 2*np CIC samples
            total = (2*np + 34) * m_r; cap = 1;
            for (i = 0; i < total; i = i + 1) begin
                u  = a * $sin(2*pi*f*i/m_r);
                fb = w2 >= 0 ? 1.0 : -1.0;
                sample(w2 >= 0);
                if (i >= 17*m_r && i < (17 + 2*np)*m_r) begin     // whole periods of the tone
                    bs = bs + fb * $sin(2*pi*f*i/m_r) / (np*m_r); bc = bc + fb * $cos(2*pi*f*i/m_r) / (np*m_r);
                end
                w2 = w2 + w1 - 2*fb;                          // two delaying integrators, stable for |u| < 0.8
                w1 = w1 + u - fb;
            end
            flush; cap = 0;
            dc = 0; si = 0; co = 0;
            for (i = 0; i < np; i = i + 1) dc = dc + rec[i] / 131072.0 / np;
            for (i = 0; i < np; i = i + 1) begin
                ph = 2*pi*num*i/np;
                si = si + (rec[i]/131072.0 - dc) * $sin(ph) * 2 / np; co = co + (rec[i]/131072.0 - dc) * $cos(ph) * 2 / np;
            end
            sig = (si*si + co*co) / 2; res = 0;
            for (i = 0; i < np; i = i + 1) begin
                ph = 2*pi*num*i/np;
                res = res + (rec[i]/131072.0 - dc - si*$sin(ph) - co*$cos(ph)) ** 2 / np;
            end
            gain = 10*$log10(sig * 2 / (bs*bs + bc*bc)); snr = 10*$log10(sig / res);
            checks = checks + 1;
            if (ncap < np) fail("too few sine results", ncap, np);
            $display("R=%0d f=%0.4f of the CIC output rate: gain %0.3f dB, SNR %0.1f dB (tone in the bitstream %0.3f dB of the modulator input)",
                     m_r, f, gain, snr, 10*$log10((bs*bs + bc*bc) / (a*a)));
        end
    endtask

    integer r, b, t, q;
    initial begin
        pi = 3.14159265358979; gap = 0;
        $readmemh("coef.hex", cf);
        forget; m_r = 256; m_byp = 0; build_h;
        repeat (4) @(negedge clk);
        rst = 0;
        traffic(0, 256*36); flush;                            // state after reset: R = 256, FIR in use
        for (b = 0; b < 2; b = b + 1)
            for (r = 0; r < 8; r = r + 1) begin
                q = r > 5 ? 256 : 8 << r;
                gap = 0;  restart(r, b); traffic(0, q*(r < 5 ? 90 : 40) + 3); flush;
                gap = 40; restart(r, b); traffic(1, q*(r < 4 ? 150 : 50)); flush;
                gap = 0;  restart(r, b); traffic(1, q*(r < 4 ? 400 : 60)); traffic(0, q*3); flush;
                restart(r, b); traffic(2, q*38); traffic(3, q*38); traffic(4, q*38); flush;
                if (r < 4) begin restart(r, b); traffic(5, q*31*6); flush; end
            end
        // restarts and resets at arbitrary times
        for (t = 0; t < 300; t = t + 1) begin
            r = $urandom_range(2); gap = $urandom_range(2) == 0 ? 50 : 0;
            restart(r, $urandom_range(3) == 0);
            traffic($urandom_range(1), $urandom_range(m_r * 50));
            repeat ($urandom_range(25)) @(negedge clk);
            if ($urandom_range(9) == 0) begin
                rst = 1; mod_valid = 1; @(posedge clk); #1 forget; m_r = 256; m_byp = 0; build_h;
                repeat (2) @(negedge clk); rst = 0; mod_valid = 0;
                if (t % 3 == 0) begin traffic(0, 256*35); flush; end
            end
        end
        restart(0, 0); flush;
        // signal quality; the design gives +-0.07 dB in the passband
        tone(3, 0.5, 21, 512);                                // f = 0.0205
        if (gain < -0.1 || gain > 0.1) fail("passband gain (mdB)", gain*1000, 0);
        if (snr < 80) fail("SNR", snr, 80);
        tone(3, 0.5, 201, 512);                               // f = 0.196, passband edge
        if (gain < -0.1 || gain > 0.1) fail("passband edge gain (mdB)", gain*1000, 0);
        tone(3, 0.5, 359, 512);                               // f = 0.351, would alias to 0.149
        if (gain > -60) fail("stopband gain (dB)", gain, -60);
        tone(0, 0.5, 201, 512);                               // shortest rate
        if (gain < -0.1 || gain > 0.1) fail("passband edge gain (mdB)", gain*1000, 0);

        for (b = 0; b < 2; b = b + 1)
            for (t = -1; t <= 1; t = t + 1) restart_boundary(b, t);
        reset_over_config;

        if (clip_hi == 0 || clip_lo == 0 || clip_byp == 0) fail("clipping not reached", clip_hi, clip_lo);
        $display("%0d checks, clips: FIR high %0d, FIR low %0d, bypass %0d", checks, clip_hi, clip_lo, clip_byp);
        if (errors == 0 && checks > 8000) $display("PASS"); else $display("FAIL: %0d errors, %0d checks", errors, checks);
        $finish;
    end
    initial begin #400000000; $display("FAIL: timeout"); $finish; end
endmodule
