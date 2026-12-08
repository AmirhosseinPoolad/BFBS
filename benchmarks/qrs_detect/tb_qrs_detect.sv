// Self-checking TB for qrs_detect: 3 minutes of synthetic 200 Hz ECG (P-QRS-T complexes with
// varying RR, baseline wander, noise, a run of low-amplitude beats and a pause that exercise
// search-back, an ectopic early beat). A bit-exact behavioural model of the filters and
// decision rules predicts every detection (time, RR, amplitude, search-back flag); in addition
// >= 97% of the true beats after the learning phase must be detected within the filter delay window.
`timescale 1ns/1ps
module tb_qrs_detect;
    localparam int NS = 36000;
    logic clk = 0, rst = 1; logic signed [11:0] x = 0;
    logic qrs_valid, qrs_sb; logic [31:0] qrs_time; logic [15:0] qrs_rr; logic [23:0] qrs_amp, thr1_out;
    always #5 clk = ~clk;
    qrs_detect dut(.*);

    longint xs [NS+64], lp [NS+64], av [NS+64], hv [NS+64], qv [NS+64], mv [NS+64];   // index + 64, zero history
    int beats [400]; int nbeats = 0;
    longint et [2000], err_ [2000], ea [2000]; int esb [2000]; int ne = 0, nd = 0, errors = 0;


    task automatic model();
        longint s, M, d, e, spki, npki, lmax, last, sbpk, sbt, thr1, thr2, rrsum, rravg, rrlim, pk, qt, qa, rrc;
        longint rrl [8]; int nrr, have, sbv, cand, refr, isq, sbf;
        s = 0; M = 0; spki = 0; npki = 0; lmax = 0; last = 0; have = 0; sbv = 0; sbpk = 0; sbt = 0; rrsum = 0; nrr = 0;
        for (int n = 0; n < NS; n++) begin
            lp[n+64] = 2 * lp[n-1+64] - lp[n-2+64] + xs[n+64] - 2 * xs[n-6+64] + xs[n-12+64];
            av[n+64] = lp[n+64] >>> 3;
            s = s + av[n+64] - av[n-32+64];
            hv[n+64] = (32 * av[n-16+64] - s) >>> 5;
            d = 2 * hv[n+64] + hv[n-1+64] - hv[n-3+64] - 2 * hv[n-4+64];
            e = d >>> 3;
            qv[n+64] = (e * e) >> 8;
            M = M + qv[n+64] - qv[n-30+64];
            mv[n+64] = (M >> 5) > 64'hFFFFFF ? 64'hFFFFFF : (M >> 5);
            // decision at T = n
            thr1 = npki + ((spki - npki) >>> 2); thr2 = thr1 >>> 1;
            rravg = rrsum >> 3; rrlim = rravg + (rravg >> 1) + (rravg >> 3) + (rravg >> 5);
            cand = n >= 400 && mv[n-1+64] > mv[n-2+64] && mv[n-1+64] >= mv[n+64];
            refr = have && (n - 1 - last) < 40;
            pk = mv[n-1+64];
            isq = cand && !refr && pk > thr1;
            sbf = n >= 400 && nrr == 8 && (n - last) > rrlim && sbv && sbpk > thr2;
            if (n < 400) begin
                if (mv[n+64] > lmax) lmax = mv[n+64];
                if (n == 399) begin spki = lmax >>> 1; npki = lmax >>> 3; end
            end
            if (isq || sbf) begin
                qt = isq ? n - 1 : sbt; qa = isq ? pk : sbpk;
                spki = isq ? spki - (spki >>> 3) + (qa >>> 3) : spki - (spki >>> 2) + (qa >>> 2);
                rrc = qt - last; if (rrc > 65535) rrc = 65535;
                if (have) begin
                    rrsum = rrsum + rrc - (nrr == 8 ? rrl[7] : 0);
                    for (int k = 7; k > 0; k--) rrl[k] = rrl[k-1]; rrl[0] = rrc;
                    if (nrr != 8) nrr++;
                end
                et[ne] = qt; err_[ne] = have ? rrc : 0; ea[ne] = qa; esb[ne] = !isq; ne++;
                last = qt; have = 1; sbv = 0;
            end else if (cand && !refr) begin
                npki = npki - (npki >>> 3) + (pk >>> 3);
                if (!sbv || pk > sbpk) begin sbv = 1; sbpk = pk; sbt = n - 1; end
            end
        end
    endtask

    always @(posedge clk) begin
        #1;
        if (qrs_valid) begin
            if (nd >= ne || qrs_time !== et[nd][31:0] || qrs_rr !== err_[nd][15:0] || qrs_amp !== ea[nd][23:0] || qrs_sb !== esb[nd][0]) begin
                errors++;
                if (errors < 10) $display("det %0d: t %0d rr %0d amp %0d sb %b exp t %0d rr %0d amp %0d sb %0d", nd, qrs_time, qrs_rr, qrs_amp, qrs_sb, et[nd], err_[nd], ea[nd], esb[nd]);
            end
            nd++;
        end
    end

    initial begin
        real pi, v, tt, amp; int t0, rr, found, nsb;
        pi = 3.14159265358979;
        for (int n = 0; n < NS + 64; n++) begin xs[n] = 0; lp[n] = 0; av[n] = 0; hv[n] = 0; qv[n] = 0; mv[n] = 0; end
        // beat times
        t0 = 100;
        while (t0 < NS - 300) begin
            beats[nbeats++] = t0;
            rr = 150 + $urandom % 50;
            if (nbeats == 60) rr = 95;                                 // ectopic early beat
            if (nbeats == 120) rr = 330;                               // pause
            t0 += rr;
        end
        for (int b = 0; b < nbeats; b++) begin
            amp = (b == 140 || b == 160) ? 330.0 : (b >= 80 && b < 90) ? 500.0 : 900.0 + ($urandom % 200);   // low-amplitude run
            for (int k = -60; k <= 100; k++) begin
                int n; n = beats[b] + k;
                if (n < 0 || n >= NS) continue;
                tt = k;
                v = 0.0;
                v += 0.12 * amp * $exp(-((tt + 40.0) * (tt + 40.0)) / 80.0);              // P
                v += -0.15 * amp * $exp(-((tt + 4.0) * (tt + 4.0)) / 3.0);                // Q
                v += amp * $exp(-(tt * tt) / 6.0);                                          // R
                v += -0.25 * amp * $exp(-((tt - 5.0) * (tt - 5.0)) / 4.0);                // S
                v += 0.3 * amp * $exp(-((tt - 55.0) * (tt - 55.0)) / 250.0);              // T
                xs[n+64] += longint'(v);
            end
        end
        for (int n = 0; n < NS; n++) begin
            xs[n+64] += longint'(250.0 * $sin(2.0 * pi * n / 670.0)) + int'($urandom % 41) - 20;
            if (xs[n+64] > 2047) xs[n+64] = 2047; if (xs[n+64] < -2048) xs[n+64] = -2048;
        end
        model();
        repeat (70) @(negedge clk); rst = 0;
        for (int n = 0; n < NS; n++) begin x = xs[n+64]; @(negedge clk); end
        x = 0; repeat (20) @(negedge clk);
        found = 0; nsb = 0;
        for (int b = 2; b < nbeats; b++) begin                 // beats 0,1: 2 s learning phase
            int hit; hit = 0;
            for (int k = 0; k < ne; k++) if (et[k] >= beats[b] && et[k] <= beats[b] + 40) hit = 1;
            found += hit; if (!hit) $display("missed beat %0d at %0d", b, beats[b]);
        end
        for (int k = 0; k < ne; k++) nsb += esb[k];
        $display("%0d beats, %0d detections (%0d search-back), %0d beats found", nbeats - 2, ne, nsb, found);
        if (errors == 0 && nd == ne && nsb > 0 && found * 100 >= (nbeats - 2) * 97) $display("PASS");
        else $display("FAIL %0d errors, %0d/%0d detections", errors, nd, ne);
        $finish;
    end
endmodule
