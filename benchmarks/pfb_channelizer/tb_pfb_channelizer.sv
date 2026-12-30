// Self-checking bench for pfb_channelizer.
// Four configurations run one after the other, the last one with the default parameters. Each run resets the
// design for one clock, feeds a stream and compares every output beat with
//   - a bit-exact model that works on whole frames in arrays (twiddle factors from $cos/$sin),
//   - for some channels, the defining sums evaluated directly in double precision,
//   - the clock at which the beat has to appear, and the number of beats.
// Saturation flags are compared with the model, including the number of clocks they are set for.
// FULL_SUITE = 0 (default): all four configurations with shorter lists: fewer random runs, every saturation source alone in four streams
// with idle clocks (fewer once each of its components has been alone), which pins the clock of its flag, resets at every fifth pipeline offset, at the default
// parameters the largest filter sums and one tone.
// FULL_SUITE = 1: everything.
`timescale 1ns/1ps
module pfb_harness #(parameter int N = 64, T = 8, FULL = 1, ID = 0, QUICK = 0) (input logic go, output logic fin, output integer errors, output integer checks);
    localparam int M = N / 4, LN = $clog2(N), LM = LN - 2;
    localparam int LAT = 13 + $clog2(T) + 3 * LM + 5 * (LM / 2) - 2;
    localparam int MAXF = 40, MAXB = MAXF * M;
    logic clk = 0, rst = 0, coef_we = 0, in_valid = 0, ovf_clr = 0;
    logic [$clog2(N*T)-1:0] coef_addr = 0;
    logic [17:0]  coef_data = 0;
    logic [LN-1:0] fft_shift = 0;
    logic [127:0] in_data = 0;
    logic         out_valid, out_sof;
    logic [LM-1:0] out_index;
    logic [143:0] out_data;
    logic [2:0]   ovf;
    if (N == 1024 && T == 8) begin : g_d        // default parameters, not overridden
        pfb_channelizer dut (.*);
    end else begin : g_d
        pfb_channelizer #(.N(N), .T(T)) dut (.*);
    end
    always #5 if (go && !fin) clk = ~clk;

    // ---- model ----
    integer h [0:N*T-1];
    integer xr [0:MAXB*4-1], xi [0:MAXB*4-1];
    integer er [0:MAXB*4-1], ei [0:MAXB*4-1];   // expected output by frame and channel
    reg     fsat [0:MAXB-1];                    // filter saturates in this beat
    integer cr [0:N-1], ci [0:N-1];             // round(65536 exp(-2 pi j k / N))
    integer ur [0:N-1], ui [0:N-1];             // working frame, [4*position + lane]
    integer n_fft, n_out, n_fir, nof;           // saturated beats / events
    real    pi2;
    longint v0, v1;

    // x / 2^s to the nearest integer, ties to even, limited to b bits; counts what it limits in ns
    integer ns;
    function automatic integer rnd(input longint x, input integer s, input integer b);
        longint q, rm, half, lim;
        q = x >>> s; rm = x - (q <<< s); half = (64'sd1 <<< s) / 2; lim = 64'sd1 <<< (b - 1);
        if (s > 0 && (rm > half || (rm == half && q[0]))) q = q + 1;
        if (q > lim - 1) begin q = lim - 1; ns = ns + 1; end
        else if (q < -lim) begin q = -lim; ns = ns + 1; end
        return q;
    endfunction

    // Saturations by source: butterfly levels and twiddle multiplications in the order of the data path, then
    // the filter (NS) and the output rounding (NS+1). mark: one bit per beat and component of a frame.
    localparam int NS = LN + LM / 2;
    integer src, src_beats [0:NS-1];
    reg [8*M-1:0] mark [0:NS+1];
    reg [7:0]     cm;
    integer lone [0:8*NS+15];                   // beats of this stream in which only this component saturates
    integer seen [0:8*NS+15];                   // the same, summed over the streams that can tell
    integer single;                             // the only source that saturates, -1 none, -2 several
    integer nrun [0:NS];                        // streams run so far in which this source is the only one

    // butterfly between entries p and q of the working frame, lower input times -j if rot
    task automatic fly(input integer p, input integer q, input integer rot, input integer s);
        longint ar, ai, br, bi; integer n0;
        begin
            ar = ur[p]; ai = ui[p]; n0 = ns;
            br = rot ? ui[q] : ur[q]; bi = rot ? -ur[q] : ui[q];
            ur[p] = rnd(ar + br, s, 22); if (ns != n0) mark[src][2*p]   = 1'b1; n0 = ns;
            ui[p] = rnd(ai + bi, s, 22); if (ns != n0) mark[src][2*p+1] = 1'b1; n0 = ns;
            ur[q] = rnd(ar - br, s, 22); if (ns != n0) mark[src][2*q]   = 1'b1; n0 = ns;
            ui[q] = rnd(ai - bi, s, 22); if (ns != n0) mark[src][2*q+1] = 1'b1;
        end
    endtask
    // entry p times exp(-2 pi j e / N)
    task automatic turn(input integer p, input integer e);
        longint a, b, c, s; integer n0;
        begin
            n0 = ns;
            a = ur[p]; b = ui[p]; c = cr[e]; s = ci[e];
            ur[p] = rnd(a * c - b * s, 16, 22); if (ns != n0) mark[src][2*p]   = 1'b1; n0 = ns;
            ui[p] = rnd(a * s + b * c, 16, 22); if (ns != n0) mark[src][2*p+1] = 1'b1;
        end
    endtask

    integer brv [0:M-1];
    task automatic model(input integer beats);
        integer f, n, i, l, b, g, k, p, w, q, r;
        longint sr, si;
        begin
            n_fir = 0; n_fft = 0; n_out = 0;
            for (i = 0; i < NS; i = i + 1) src_beats[i] = 0;
            for (i = 0; i < 8 * NS + 16; i = i + 1) lone[i] = 0;
            for (f = 0; f * M < beats; f = f + 1) begin
                // filter; the last frame may be incomplete and is then not looked at
                for (i = 0; i <= NS + 1; i = i + 1) mark[i] = '0;
                for (n = 0; n < N; n = n + 1) begin
                    sr = 0; si = 0;
                    for (i = 0; i < T; i = i + 1) if (f - T + 1 + i >= 0) begin
                        k = (f - T + 1 + i) * N + n;
                        v0 = h[i * N + n]; sr = sr + v0 * xr[k]; si = si + v0 * xi[k];
                    end
                    if (n % 4 == 0) ns = 0;
                    i = ns; ur[n] = rnd(sr, 13, 22); mark[NS][2*n]   = ns != i;
                    i = ns; ui[n] = rnd(si, 13, 22); mark[NS][2*n+1] = ns != i;
                    if (n % 4 == 3) begin
                        fsat[f * M + n / 4] = ns != 0;
                        if (ns != 0 && f * M + n / 4 < beats) n_fir = n_fir + 1;
                    end
                end
                ns = 0; src = 0;
                w = 0;                          // butterfly level
                for (b = M; b > 1; b = b / 4) begin
                    for (l = 0; l < 4; l = l + 1) begin
                        src = 3 * (w / 2);
                        for (g = 0; g < M; g = g + b)
                            for (i = 0; i < b / 2; i = i + 1) fly(4 * (g + i) + l, 4 * (g + i + b / 2) + l, 0, fft_shift[w]);
                        src = 3 * (w / 2) + 1;
                        for (g = 0; g < M; g = g + b / 2)
                            for (i = 0; i < b / 4; i = i + 1) fly(4 * (g + i) + l, 4 * (g + i + b / 4) + l, (g / (b / 2)) % 2, fft_shift[w+1]);
                        src = 3 * (w / 2) + 2;
                        if (b > 4) for (p = 0; p < M; p = p + 1) begin
                            i = p % b; k = i / (b / 4);             // 0..3 = {k1, k2}
                            turn(4 * p + l, ((i % (b / 4)) * (k / 2 + 2 * (k % 2))) * (N / b));
                        end
                    end
                    w = w + 2;
                end
                for (p = 0; p < M; p = p + 1) begin
                    q = brv[p];
                    src = NS - 3;
                    for (l = 1; l < 4; l = l + 1) turn(4 * p + l, l * q);
                    src = NS - 2;
                    fly(4 * p, 4 * p + 2, 0, fft_shift[w]);     fly(4 * p + 1, 4 * p + 3, 0, fft_shift[w]);
                    src = NS - 1;
                    fly(4 * p, 4 * p + 1, 0, fft_shift[w + 1]); fly(4 * p + 2, 4 * p + 3, 1, fft_shift[w + 1]);
                end
                n_fft = n_fft + ns;
                for (p = 0; p < M; p = p + 1) begin
                    q = brv[p]; ns = 0;
                    // places 0..3 hold outputs 0, 2, 1, 3 of the last DFT
                    for (r = 0; r < 4; r = r + 1) begin
                        k = 4 * p + (r == 1 ? 2 : r == 2 ? 1 : r);
                        i = ns; er[f * N + q + r * M] = rnd(ur[k], 4, 18); mark[NS+1][8*p+2*r]   = ns != i;
                        i = ns; ei[f * N + q + r * M] = rnd(ui[k], 4, 18); mark[NS+1][8*p+2*r+1] = ns != i;
                    end
                    if (ns != 0) n_out = n_out + 1;
                end
                for (i = 0; i <= NS + 1; i = i + 1) if (mark[i] != 0) for (p = 0; p < M; p = p + 1) begin
                    cm = mark[i][8*p +: 8];
                    if (cm != 0 && i < NS) src_beats[i] = src_beats[i] + 1;
                    if ($countones(cm) == 1) for (k = 0; k < 8; k = k + 1) if (cm[k]) lone[8*i+k] = lone[8*i+k] + 1;
                end
            end
            single = -1;
            for (i = 0; i < NS; i = i + 1) if (src_beats[i] != 0) single = (single == -1) ? i : -2;
        end
    endtask

    // the defining sums for frame f, channel k, in output units; compares with the outputs seen
    integer gr [0:MAXB*4-1], gi [0:MAXB*4-1];
    real    worst;
    task automatic direct(input integer f, input integer k);
        integer n, i, j;
        real a, b, yr, yi, sc, d;
        begin
            a = 0.0; b = 0.0; sc = 1.0 / 131072.0;
            for (i = 0; i < LN; i = i + 1) if (fft_shift[i]) sc = sc / 2.0;
            for (n = 0; n < N; n = n + 1) begin
                yr = 0.0; yi = 0.0;
                for (i = 0; i < T; i = i + 1) if (f - T + 1 + i >= 0) begin
                    j = (f - T + 1 + i) * N + n;
                    yr = yr + $itor(h[i*N+n]) * $itor(xr[j]); yi = yi + $itor(h[i*N+n]) * $itor(xi[j]);
                end
                d = -pi2 * ((n * k) % N) / N;
                a = a + yr * $cos(d) - yi * $sin(d); b = b + yr * $sin(d) + yi * $cos(d);
            end
            d = $sqrt((a * sc - gr[f*N+k]) ** 2 + (b * sc - gi[f*N+k]) ** 2);
            if (d > worst) worst = d;
            checks = checks + 1;
            if (!(d < 2.0)) fail("direct sum", f * N + k);
        end
    endtask

    task automatic fail(input [8*20-1:0] what, input integer at);
        begin
            errors = errors + 1;
            if (errors <= 25) $display("ERROR N=%0d T=%0d run %0d: %0s at %0d (time %0t)", N, T, runs, what, at, $time);
        end
    endtask

    // ---- monitor, on the falling edge ----
    integer runs = 0, ocnt = 0, icnt = 0, cyc = 0, watch = 0;
    integer when_in [0:MAXB-1];
    integer sat_clk [0:2];
    integer j, r0;
    always @(negedge clk) begin
        cyc = cyc + 1;
        for (j = 0; j < 3; j = j + 1) if (ovf[j] === 1'b1) sat_clk[j] = sat_clk[j] + 1;
        if (out_valid !== 1'b0 && watch) begin
            checks = checks + 1;
            if (out_valid !== 1'b1 || ocnt + 2 * M - 1 >= icnt) fail("unexpected output", ocnt);
            else begin
                if (out_index !== LM'(ocnt % M) || out_sof !== (ocnt % M == 0)) fail("index", ocnt);
                if (cyc - when_in[ocnt + 2 * M - 1] != LAT) fail("latency", ocnt);
                for (r0 = 0; r0 < 4; r0 = r0 + 1) begin
                    j = (ocnt / M) * N + ocnt % M + r0 * M;
                    gr[j] = $signed(out_data[36*r0 +: 18]); gi[j] = $signed(out_data[36*r0+18 +: 18]);
                    if (out_data[36*r0 +: 18] !== 18'(er[j]) || out_data[36*r0+18 +: 18] !== 18'(ei[j])) fail("data", j);
                end
            end
            ocnt = ocnt + 1;
        end else if (watch && out_sof !== 1'b0) fail("sof without valid", ocnt);
    end

    // ---- stimulus ----
    task tick; @(posedge clk); #1; endtask

    integer seed, gseed;                        // data and idle clocks have their own random streams
    function automatic integer pick(input integer lo, input integer hi);
        pick = lo + ($urandom(seed) >> 1) % (hi - lo + 1);
    endfunction
    function automatic integer sample(input integer kind, input integer t, input integer im);
        // kinds: 0 noise, 1 zero, 2..10 constants (re, im each from {-32768, 0, 32767}), 11 random extremes,
        // 12 small noise, 13 extremes that change sign from beat to beat and lane to lane (im opposite),
        // 14 noise at noise/256 of full scale,
        // 15 energy of lane p_l that the butterflies before a twiddle multiplication collect in one entry
        integer b; real a;
        case (kind)
        0: return $signed(16'($urandom(seed)));
        1: return 0;
        11: return ($urandom(seed) & 32'h100) ? 32767 : -32768;
        12: return $signed(16'($urandom(seed))) >>> 6;
        13: return ((t / 4 + t + im) % 2) ? 32767 : -32768;
        14: return ($signed(16'($urandom(seed))) * noise) >>> 8;
        15: begin
            b = (t / 4) % M;
            if (t % 4 != p_l || (p_g && b % (M / 4) != p_n)) return 0;
            a = pi2 * (0.125 + 0.25 * p_q + (p_g ? p_k * (b / (M / 4)) / 4.0 : 1.0 * p_k * b / M));
            return $rtoi(p_a * (im ? $sin(a) : $cos(a)));
        end
        default: return (im ? (kind - 2) / 3 : (kind - 2) % 3) == 0 ? -32768 : (im ? (kind - 2) / 3 : (kind - 2) % 3) == 1 ? 0 : 32767;
        endcase
    endfunction

    integer noise;
    real    p_a;                                // kind 15: amplitude, lane, quadrant, bin, and for the first
    integer p_l, p_q, p_k, p_n, p_g;            // twiddles (p_g = 1) the place in the quarter block

    task load_coefs(input integer kind);        // 0 random, 1 all maximum, 2 all minimum, 3 prototype filter, 4 signs by tap
        integer n; real a, b;
        begin
            for (n = 0; n < N * T; n = n + 1) begin
                case (kind)
                0: h[n] = $signed(18'($urandom(seed))) >>> 2;
                1: h[n] = 131071;
                2: h[n] = -131072;
                3: begin                        // windowed sinc, one channel wide
                    a = (n + 0.5 - N * T / 2.0) / N;
                    b = 0.35875 - 0.48829 * $cos(pi2 * (n + 0.5) / (N * T)) + 0.14128 * $cos(2.0 * pi2 * (n + 0.5) / (N * T))
                        - 0.01168 * $cos(3.0 * pi2 * (n + 0.5) / (N * T));
                    h[n] = $rtoi($floor(131071.0 * b * $sin(pi2 / 2.0 * a) / (pi2 / 2.0 * a) + 0.5));
                end
                default: h[n] = (n / N) % 2 ? 131071 : -131072;
                endcase
            end
            for (n = 0; n < N * T; n = n + 1) begin coef_we = 1; coef_addr = n; coef_data = 18'(h[n]); tick; end
            coef_we = 0; tick;
        end
    endtask

    task set_beat(input integer b);
        integer l;
        for (l = 0; l < 4; l = l + 1) in_data[32*l +: 32] = {16'(xi[4*b+l]), 16'(xr[4*b+l])};
    endtask

    // one-clock reset (with in_valid high: that beat must be ignored), then beats with gaps
    task feed(input integer beats, input integer gap);      // gap: 0 none, else percentage of idle clocks; 101 = long pauses
        integer b, g;
        begin
            rst = 1; in_valid = 1; in_data = {4{32'h7fff8000}}; tick;
            rst = 0; watch = 1; ocnt = 0; icnt = 0;
            sat_clk[0] = 0; sat_clk[1] = 0; sat_clk[2] = 0;
            for (b = 0; b < beats; b = b + 1) begin
                g = 0;
                if (gap > 100) g = (b % 23 == 11) ? LAT + $urandom(gseed) % 4 : 0;
                else while (gap > 0 && $urandom(gseed) % 100 < gap) g = g + 1;
                in_valid = 0; in_data = {4{$urandom(seed)}};
                repeat (g) tick;
                in_valid = 1; set_beat(b); when_in[b] = cyc + 1; icnt = b + 1;
                tick;
            end
            in_valid = 0;
        end
    endtask

    task drain; begin repeat (LAT + 5) tick; end endtask

    task fill(input integer kind, input integer beats, input integer data_beats);   // zeros after data_beats
        integer t;
        for (t = 0; t < 4 * beats; t = t + 1) begin
            xr[t] = t < 4 * data_beats ? sample(kind, t, 0) : 0; xi[t] = t < 4 * data_beats ? sample(kind, t, 1) : 0;
        end
    endtask

    // complete run; the last T+1 frames are silent, so nothing that may saturate is still on its way at the end
    integer hit [0:2];
    task full_run(input integer kind, input integer frames, input integer gap, input integer clr);
        integer beats, f, i;
        begin
            runs = runs + 1; beats = (frames + T + 1) * M;
            if (kind >= 0) begin fill(kind, beats, frames * M); model(beats); end      // else already there
            ovf_clr = clr;
            feed(beats, gap); drain;
            checks = checks + 4;
            if (ocnt != beats - 2 * M + 1) fail("output count", ocnt);
            if (clr) begin                      // each flag is up for one clock per saturated beat
                if (sat_clk[0] != n_fir) fail("filter flag clocks", sat_clk[0]);
                if ((sat_clk[1] != 0) != (n_fft != 0)) fail("fft flag", sat_clk[1]);
                if (sat_clk[2] != n_out) fail("output flag clocks", sat_clk[2]);
                if (single >= 0) begin
                    if (sat_clk[1] != src_beats[single]) fail("fft flag clocks, src", single);
                    for (i = 0; i < 8; i = i + 1) seen[8*single+i] = seen[8*single+i] + lone[8*single+i];
                end
                for (i = 8 * NS; i < 8 * NS + 16; i = i + 1) seen[i] = seen[i] + lone[i];
                if (ovf !== 3'b000) fail("flags held clear", ovf);
            end else begin
                if (ovf !== {n_out != 0, n_fft != 0, n_fir != 0}) fail("flags", ovf);
                if (n_fir + n_fft + n_out != 0) begin
                    ovf_clr = 1; tick; ovf_clr = 0; tick;
                    if (ovf !== 3'b000) fail("flags after clear", ovf);
                end
            end
            ovf_clr = 0;
            if (n_fir != 0) hit[0] = hit[0] + 1;
            if (n_fft != 0) hit[1] = hit[1] + 1;
            if (n_out != 0) hit[2] = hit[2] + 1;
            watch = 0;
            if (n_fir + n_fft + n_out == 0) begin       // the defining sums know no saturation
                for (i = 0; i < 6; i = i + 1) direct(pick(0, frames + T - 2), pick(0, N - 1));
                direct(T, 0); direct(0, N - 1);
            end
        end
    endtask

    // complex tone at channel position k0 + off/64
    task tone(input integer k0, input integer off, input integer amp);
        integer t, f, k, d; real a, p, pk;
        begin
            runs = runs + 1;
            for (t = 0; t < (2 * T + 2) * N; t = t + 1) begin
                a = pi2 * ((t * (64 * k0 + off)) % (64 * N)) / (64.0 * N);
                xr[t] = $rtoi($floor(amp * $cos(a) + 0.5)); xi[t] = $rtoi($floor(amp * $sin(a) + 0.5));
            end
            fft_shift = '1; model((2 * T + 2) * M);
            feed((2 * T + 2) * M, 0); drain; watch = 0;
            if (ocnt != 2 * T * M + 1) fail("output count", ocnt);
            for (f = T; f < 2 * T; f = f + 1) begin
                pk = 1.0 * gr[f*N+k0] * gr[f*N+k0] + 1.0 * gi[f*N+k0] * gi[f*N+k0];
                checks = checks + 1;
                // on the centre: the amplitude within 3%; the filter adds up to N there
                if (off == 0 && ($sqrt(pk) < 0.97 * amp || $sqrt(pk) > 1.03 * amp)) fail("tone level", f);
                for (k = 0; k < N; k = k + 1) begin
                    d = (k - k0 + N) % N; if (d > N / 2) d = N - d;
                    p = 1.0 * gr[f*N+k] * gr[f*N+k] + 1.0 * gi[f*N+k] * gi[f*N+k];
                    // two or more channels away: more than 70 dB down
                    if (d >= 2) begin checks = checks + 1; if (p > pk * 1.0e-7 + 4.0) fail("tone leaks", k); end
                end
            end
        end
    endtask

    integer i, k, j0, j1, j2;
    initial begin
        for (i = 0; i < 8 * NS + 16; i = i + 1) seen[i] = 0;
        for (i = 0; i <= NS; i = i + 1) nrun[i] = 0;
        fin = 0; errors = 0; checks = 0; seed = 1234 + ID; gseed = 77 + ID; pi2 = 8.0 * $atan(1.0); worst = 0.0;
        hit[0] = 0; hit[1] = 0; hit[2] = 0;
        for (i = 0; i < N; i = i + 1) begin
            cr[i] = $rtoi($floor(65536.0 * $cos(pi2 * i / N) + 0.5)); ci[i] = $rtoi($floor(-65536.0 * $sin(pi2 * i / N) + 0.5));
        end
        for (i = 0; i < M; i = i + 1) begin brv[i] = 0; for (k = 0; k < LM; k = k + 1) if (i & (1 << k)) brv[i] = brv[i] + (M >> (k + 1)); end
        wait (go);
        load_coefs(0);                          // before any reset
        fft_shift = '1;               full_run(0, 3, 0, 0);
        fft_shift = LN'($urandom(seed)); full_run(12, 3, 40, 0);
        if (FULL) begin
            for (i = 0; i < (QUICK ? 10 : T == 8 ? 40 : 16); i = i + 1) begin
                fft_shift = LN'($urandom(seed)); if (i % 4 == 0) load_coefs(0);
                full_run(i % 3 == 0 ? 12 : i % 3 == 1 ? 0 : 11, pick(1, T + 3), i % 5 == 0 ? 0 : i % 5 == 1 ? 101 : pick(5, 90), i % 2);
            end
            for (i = 0; i < LN; i = i + 1) begin fft_shift = LN'(1) << i; full_run(12, 2, 0, 0); end
        end
        // Every saturation source on its own, and in it every component on its own: noise in which few values
        // saturate. Noise grows by sqrt(2) with each butterfly level that does not divide and shrinks by it with
        // each one that does, so it peaks where the scaling starts. The default run stops at four streams per source at the latest: one may
        // not show a flag taken from the wrong clock.
        if (FULL && T == 8) begin
            load_coefs(1);
            for (i = 0; i < 4000; i = i + 1) begin
                k = i % (NS + 1);               // k = NS: filter
                j2 = -1;                        // a component still missing
                for (j0 = 0; j0 < 8; j0 = j0 + 1) begin
                    if (seen[8*k+j0] == 0 && !(k == NS - 3 && j0 < 2)) j2 = j0;
                    if (k == NS - 1 && seen[8*NS+8+j0] == 0) j2 = j0;       // output rounding goes with the last level
                end
                if (QUICK && nrun[k] >= 4) for (j0 = 0; j0 < 8; j0 = j0 + 1) if (seen[8*k+j0] != 0 && (k != NS - 1 || seen[8*NS+8] + seen[8*NS+9] + seen[8*NS+10]
                    + seen[8*NS+11] + seen[8*NS+12] + seen[8*NS+13] + seen[8*NS+14] + seen[8*NS+15] != 0)) j2 = -1;     // then one component is enough
                if (j2 >= 0) begin
                    j0 = k == NS ? -1 : k >= NS - 3 ? LN - 2 + (k == NS - 1) : 2 * (k / 3) + (k % 3 != 0);
                    if (k == NS - 3) j0 = LN - 3;                           // the twiddles follow this level
                    fft_shift = '1; for (j1 = 0; j1 <= j0; j1 = j1 + 1) fft_shift[j1] = 1'b0;
                    noise = $rtoi(256.0 * 2.45 / 2.0 ** ((j0 + 1) / 2.0) / pick(260, 340) * 100.0);
                    // a value with both components just below full scale, turned by about 45 degrees
                    p_g = k == 2; p_l = j2 / 2; p_q = pick(0, 3); p_k = pick(1, p_g ? 3 : M - 1); p_n = pick(1, M / 4 - 1);
                    p_a = 1.41421356 * 16384.0 / (1 << (j0 + 1)) * pick(80, 99) / 100.0;
                    fill(k == 2 || k == NS - 3 ? 15 : 14, (2 * T + 3) * M, (T + 2) * M); model((2 * T + 3) * M);
                    // idle clocks between the beats: a flag taken from the wrong clock then changes the count
                    if (single == k || k == NS) begin nrun[k] = nrun[k] + 1; full_run(-1, T + 2, 30, 1); end
                end
            end
            // lane 0 has no twiddle before the last DFT
            for (i = 0; i < 8 * NS + 16; i = i + 1) if (!QUICK && seen[i] == 0 && i / 2 != 4 * (NS - 3)) fail("lone saturation", i);
            if (QUICK) for (i = 0; i < NS + 2; i = i + 1) begin
                k = 0;
                for (j0 = 0; j0 < 8; j0 = j0 + 1) k = k + seen[8*i+j0];
                if (k == 0) fail("source never alone", i);
            end
        end
        // extremes of the filter sums, both components and signs, and of the butterflies
        for (k = 1; k <= 4; k = k + 1) if (k != 3 && (FULL || k != 2)) begin
            load_coefs(k);
            for (i = 2; i <= 13; i = i + 1) if ((FULL && !(QUICK && k == 1 && i[0])) || i == 8 || (!(QUICK && k == 1) && i == 11) || (!(QUICK && k == 4 && !FULL) && i == 13)) begin
                fft_shift = i[0] ? '1 : FULL ? LN'($urandom(seed)) : '0;
                full_run(i, T, 0, i[1]);
            end
        end
        load_coefs(3);
        if (T >= 8) begin tone(N / 4 + 3, 0, 30000); if (!QUICK || FULL) tone(N - 5, 16, 30000); end     // fewer taps make no useful filter
        if (T >= 8 && FULL) begin tone(0, 0, 30000); tone(N / 2, -16, 20000); end
        // one-clock resets while beats are at every place of the pipeline; the next stream starts at once
        load_coefs(0); fft_shift = '1;
        for (i = 0; i < (FULL ? LAT + 12 : 3); i = i + (QUICK && FULL ? 5 : 1)) begin
            runs = runs + 1;
            fill(0, 3 * M, 3 * M); model(3 * M);
            feed(2 * M + (FULL ? i : 29 * i), 0);
            if (i % 2) repeat (pick(1, LAT)) tick;
            fill(0, 3 * M, 3 * M); model(3 * M);
            watch = 0;
            feed(3 * M, i % 3 == 2 ? 30 : 0); drain;
            checks = checks + 1; if (ocnt != M + 1) fail("count after reset", ocnt);
            watch = 0;
        end
        for (i = 0; i < 3; i = i + 1) if (hit[i] == 0 && (i > 0 || T > 4)) fail("flag never raised", i);
        // with T <= 4 the filter cannot saturate
        $display("N=%0d T=%0d: %0d runs, %0d clocks, %0d checks, %0d errors, saturating runs %0d/%0d/%0d, direct sums within %0.2f LSB",
                 N, T, runs, cyc, checks, errors, hit[0], hit[1], hit[2], worst);
        fin = 1;
    end
endmodule

module tb_pfb_channelizer #(parameter bit FULL_SUITE = 0);
    logic [3:0] go = 0, fin;
    integer e [0:3], c [0:3];
    pfb_harness #(.N(64),   .T(8), .FULL(1), .ID(0), .QUICK(!FULL_SUITE)) h0 (.go(go[0]), .fin(fin[0]), .errors(e[0]), .checks(c[0]));
    pfb_harness #(.N(64),   .T(3), .FULL(1), .ID(1), .QUICK(!FULL_SUITE)) h1 (.go(go[1]), .fin(fin[1]), .errors(e[1]), .checks(c[1]));
    pfb_harness #(.N(256),  .T(2), .FULL(0), .ID(2), .QUICK(!FULL_SUITE)) h2 (.go(go[2]), .fin(fin[2]), .errors(e[2]), .checks(c[2]));
    pfb_harness #(.N(1024), .T(8), .FULL(0), .ID(3), .QUICK(!FULL_SUITE)) h3 (.go(go[3]), .fin(fin[3]), .errors(e[3]), .checks(c[3]));
    integer i, te = 0, tc = 0;
    initial begin
        for (i = 0; i < 4; i = i + 1) begin
            go[i] = 1; #1;
            wait (fin[i]);
            te = te + e[i]; tc = tc + c[i];
        end
        if (te == 0) $display("PASS: %0d checks", tc); else $display("FAIL: %0d errors in %0d checks", te, tc);
        $finish;
    end
    initial begin #2000000000; $display("FAIL: timeout"); $finish; end
endmodule
