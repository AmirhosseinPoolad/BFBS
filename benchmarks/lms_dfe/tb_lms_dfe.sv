// Self-checking testbench for lms_dfe.
//  - A symbol-level integer model of the recursions in the header of lms_dfe.sv (plain sums over 16 + 8
//    taps, one step per symbol) predicts every y, error and label; latency and number of results are
//    checked, and after every run all 24 taps are read back and compared.
//  - The signals are QAM symbols sent through half-symbol-spaced multipath channels with noise. Besides
//    the bit-exact comparison the equalizer has to do its job: after training the symbol errors must be
//    zero and the residual error small, while the same signal without adaptation gives many errors.
//  - Other cases: random full-scale samples with large steps (saturation of y, error and taps), input
//    gaps, mode changes per symbol, tap writes, reconfiguration with and without initialisation, both
//    idle ports competing, reset in the middle of a symbol.
`timescale 1ns/1ps
module tb_lms_dfe;
    localparam LAT = 16;
    logic clk = 0, rst = 1;
    always #5 clk = ~clk;
    logic cfg_valid = 0, cfg_ready, cfg_init = 0, tap_valid = 0, tap_ready, tap_we = 0, tap_rvalid;
    logic [1:0] cfg_qam = 0, in_mode = 0;
    logic [3:0] cfg_mu_ffe = 0, cfg_mu_dfe = 0, cfg_start = 0;
    logic [4:0] tap_addr = 0;
    logic [47:0] tap_wdata = 0, tap_rdata;
    logic in_valid = 0, in_ready, out_valid;
    logic signed [13:0] in_x0_re = 0, in_x0_im = 0, in_x1_re = 0, in_x1_im = 0;
    logic [5:0] in_ref = 0, out_sym;
    logic signed [15:0] out_y_re, out_y_im, out_e_re, out_e_im;
    lms_dfe dut (.*);

    int errors = 0, checks = 0, cycle = 0;
    task automatic err(input string s);
        errors = errors + 1;
        if (errors <= 12) begin $display("FAIL @%0t: %s", $time, s); $fflush; end
    endtask

    // ------------------------------------------------------------------ model
    // index 0 real, 1 imaginary; histories: age 0 is the newest
    longint w [0:23][0:1];                 // taps, 22 fraction bits; 0..15 feed-forward, 16.. feedback
    longint xh [0:19][0:1];                // samples, 13 fraction bits
    longint dh [0:10][0:1];                // decisions, 13 fraction bits
    longint eh [0:1][0:1];                 // errors of the last two symbols
    int     levels, mu [0:1];
    int     sat_y = 0, sat_e = 0, sat_t = 0;
    typedef struct packed { logic signed [63:0] yr, yi, er, ei; logic signed [31:0] sym, t; } exp_t;
    logic [319:0] q [$];                   // expected results, exp_t as plain bits
    int     sent, got, sym_err, cnt_err, b2b = 0, last_acc = -100;
    int     sent_sym [0:7];                // labels of what was really transmitted, for error counting
    real    mse;
    logic   counting = 0;

    function automatic longint clip(input longint v, input int bits);
        longint m;
        m = (64'sd1 <<< (bits - 1));
        clip = v >= m ? m - 1 : v < -m ? -m : v;
    endfunction
    function automatic longint rshift(input longint v, input int s);       // divide by 2^s, half up
        rshift = (v + (64'sd1 <<< (s - 1))) >>> s;
    endfunction
    // level number nearest to v and its value: L cells of width 2/L
    function automatic int cell_of(input longint v);
        int c;
        cell_of = 0;
        for (c = 1; c < levels; c++) if (v >= -8192 + c * (16384 / levels)) cell_of = c;
    endfunction
    function automatic longint centre(input int c);
        centre = -8192 + (2*c + 1) * (8192 / levels);
    endfunction
    function automatic int gray(input int c); gray = c ^ (c / 2); endfunction
    function automatic int ungray(input int g);
        ungray = 0;
        for (int c = 0; c < levels; c++) if (gray(c) == g) ungray = c;
    endfunction

    task automatic model_init(input int start);
        for (int k = 0; k < 24; k++) begin w[k][0] = k == start ? 64'sd4194304 : 0; w[k][1] = 0; end
        for (int k = 0; k < 20; k++) begin xh[k][0] = 0; xh[k][1] = 0; end
        for (int k = 0; k < 11; k++) begin dh[k][0] = 0; dh[k][1] = 0; end
        for (int k = 0; k < 2; k++)  begin eh[k][0] = 0; eh[k][1] = 0; end
    endtask

    longint ur, ui, s0, s1, vr, vi, dr, di, e0, e1, t0;
    exp_t ex;
    task automatic model_symbol(input longint a0, a1, b0, b1, input int mode, input int lab);
        int cr, ci, m;
        // time moves on: the new samples and nothing yet for the decision
        for (int k = 19; k >= 2; k--) begin xh[k][0] = xh[k-2][0]; xh[k][1] = xh[k-2][1]; end
        xh[1][0] = a0; xh[1][1] = a1; xh[0][0] = b0; xh[0][1] = b1;
        // filter with w(n)
        s0 = 0; s1 = 0;
        for (int k = 0; k < 24; k++) begin
            vr = k < 16 ? xh[k][0] : dh[k-16][0]; vi = k < 16 ? xh[k][1] : dh[k-16][1];
            ur = w[k][0] >>> 6; ui = w[k][1] >>> 6;
            s0 = s0 + ur*vr - ui*vi; s1 = s1 + ur*vi + ui*vr;
        end
        ex.yr = clip(rshift(s0, 16), 16); ex.yi = clip(rshift(s1, 16), 16);
        if (ex.yr != rshift(s0, 16) || ex.yi != rshift(s1, 16)) sat_y++;
        // w(n+1) from e(n-2); before the decision is entered, dh[0] is d(n-1)
        for (int k = 0; k < 24; k++) begin
            vr = k < 16 ? xh[k+4][0] : dh[k-16+2][0]; vi = k < 16 ? xh[k+4][1] : dh[k-16+2][1];
            m = 4 + mu[k / 16];
            t0 = w[k][0] + rshift(eh[1][0]*vr + eh[1][1]*vi, m); w[k][0] = clip(t0, 24); if (w[k][0] != t0) sat_t++;
            t0 = w[k][1] + rshift(eh[1][1]*vr - eh[1][0]*vi, m); w[k][1] = clip(t0, 24); if (w[k][1] != t0) sat_t++;
        end
        cr = cell_of(ex.yr); ci = cell_of(ex.yi);
        ex.sym = gray(cr) * 8 + gray(ci);
        dr = centre(mode == 2 ? ungray((lab & 63) / 8 % levels) : cr);
        di = centre(mode == 2 ? ungray((lab & 63) % levels) : ci);
        e0 = clip(dr - ex.yr, 16); e1 = clip(di - ex.yi, 16);
        if (e0 != dr - ex.yr || e1 != di - ex.yi) sat_e++;
        ex.er = e0; ex.ei = e1;
        ex.t = cycle + LAT;
        q.push_back(ex);
        for (int k = 10; k >= 1; k--) begin dh[k][0] = dh[k-1][0]; dh[k][1] = dh[k-1][1]; end
        dh[0][0] = dr; dh[0][1] = di;
        eh[1][0] = eh[0][0]; eh[1][1] = eh[0][1];
        eh[0][0] = mode == 1 || mode == 2 ? e0 : 0; eh[0][1] = mode == 1 || mode == 2 ? e1 : 0;
    endtask

    // ------------------------------------------------------------------ checker
    exp_t g; int ti [$]; int lb;
    always @(posedge clk) begin
        if (out_valid === 1'b1) begin
            if (q.size() == 0) err("unexpected result");
            else begin
                g = q.pop_front(); got = got + 1; checks = checks + 1;
                if (out_y_re !== 16'(g.yr) || out_y_im !== 16'(g.yi))
                    err($sformatf("y: got %0d %0d expected %0d %0d", out_y_re, out_y_im, g.yr, g.yi));
                if (out_e_re !== 16'(g.er) || out_e_im !== 16'(g.ei)) 
                    err($sformatf("error: got %0d %0d expected %0d %0d (y %0d %0d)", out_e_re, out_e_im, g.er, g.ei, out_y_re, out_y_im));
                if (out_sym !== 6'(g.sym)) err($sformatf("label: got %h expected %h", out_sym, g.sym));
                if (cycle != g.t) err($sformatf("latency: at %0d expected %0d", cycle, g.t));
            end
            if (ti.size() > 0) begin
                lb = ti.pop_front();
                if (counting) begin
                    cnt_err = cnt_err + 1;
                    if (out_sym != lb) sym_err = sym_err + 1;
                    mse = mse + (1.0*out_e_re*out_e_re + 1.0*out_e_im*out_e_im) / 67108864.0;
                end
            end
        end else if (out_valid !== 1'b0 && cycle > 2) err("out_valid is X");
        // one request at a time in idle: configuration, then tap access, then a new symbol
        if (!rst && cfg_valid && cfg_ready && (tap_ready || in_ready)) err("another request accepted together with cfg");
        if (!rst && tap_valid && tap_ready && in_ready) err("a symbol accepted together with a tap access");
        cycle = cycle + 1;
    end

    // ------------------------------------------------------------------ drivers (inputs change after negedge)
    int gap = 0;                           // percentage of symbols that are held back
    int spacing [0:31], in_flight = 0;     // clocks between symbols; accepted while the one before is in progress
    initial for (int i = 0; i < 32; i++) spacing[i] = 0;
    task automatic send(input int a0, a1, b0, b1, input int mode, input int lab, input int truth);
        // k idle clocks give a spacing of max(8, k + 1)
        if ($urandom_range(99) < gap) repeat ($urandom_range(29, 8)) @(negedge clk);
        in_x0_re = a0; in_x0_im = a1; in_x1_re = b0; in_x1_im = b1; in_mode = mode; in_ref = lab; in_valid = 1;
        #1;
        while (!in_ready) begin @(negedge clk); #1; end
        if (cycle - last_acc < 8) err("symbols accepted less than 8 clocks apart");
        if (cycle - last_acc == 8) b2b = b2b + 1;
        if (cycle - last_acc < 32) spacing[cycle - last_acc] = spacing[cycle - last_acc] + 1;
        if (cycle - last_acc > 8 && q.size() > 0) in_flight = in_flight + 1;
        last_acc = cycle;
        model_symbol(a0, a1, b0, b1, mode, lab); ti.push_back(truth); sent = sent + 1;
        @(negedge clk);
        in_valid = 0; in_x0_re = $urandom; in_x1_im = $urandom; in_ref = $urandom; in_mode = $urandom;
    endtask
    task automatic drain;
        repeat (30) @(negedge clk);
        checks = checks + 1;
        if (q.size() != 0) begin err($sformatf("%0d results missing", q.size())); q.delete(); ti.delete(); end
    endtask
    task automatic configure(input int qam, mf, md, input logic init, input int start);
        cfg_valid = 1; cfg_qam = qam; cfg_mu_ffe = mf; cfg_mu_dfe = md; cfg_init = init; cfg_start = start; #1;
        while (!cfg_ready) begin @(negedge clk); #1; end
        @(negedge clk);
        cfg_valid = 0; cfg_qam = $urandom; cfg_mu_ffe = $urandom; cfg_mu_dfe = $urandom; cfg_start = $urandom;
        levels = qam == 0 ? 2 : qam == 1 ? 4 : 8; mu[0] = mf; mu[1] = md;
        if (init) model_init(start);
    endtask
    task automatic tap_write(input int a, input longint re, im);
        tap_valid = 1; tap_we = 1; tap_addr = a; tap_wdata = {24'(re), 24'(im)}; #1;
        while (!tap_ready) begin @(negedge clk); #1; end
        @(negedge clk); tap_valid = 0; tap_we = 0;
        if (a < 24) begin w[a][0] = re; w[a][1] = im; end
    endtask
    logic [47:0] want;
    task automatic check_taps;
        for (int a = 0; a < 32; a++) begin
            tap_valid = 1; tap_we = 0; tap_addr = a; #1;
            while (!tap_ready) begin @(negedge clk); #1; end
            @(negedge clk); tap_valid = 0; tap_addr = $urandom;
            @(negedge clk);
            want = a < 24 ? {24'(w[a][0]), 24'(w[a][1])} : 48'd0; checks = checks + 1;
            if (tap_rvalid !== 1'b1 || tap_rdata !== want) err($sformatf("tap %0d: got %h expected %h", a, tap_rdata, want));
            @(negedge clk);
            if (tap_rvalid !== 1'b0) err("tap_rvalid not a pulse");
        end
    endtask

    // ------------------------------------------------------------------ channel
    real hr [0:15], hi [0:15], sr [0:15], si [0:15];       // T/2-spaced impulse response, sent samples
    int  lh [0:31];
    real pi = 3.14159265358979, nr, ni, r1, r2, th, sigma, xr [0:1], xi [0:1];
    task automatic channel(input int kind);
        for (int k = 0; k < 16; k++) begin hr[k] = 0; hi[k] = 0; end
        case (kind)
            0: begin hr[2] = 0.60; hr[3] = 0.42; hi[3] = 0.10; hr[4] = -0.10; hi[5] = 0.12; hr[1] = 0.15; end
            1: begin                       // strong echoes 2 and 5 symbols after the main path
                hr[2] = 0.45; hr[3] = 0.33; hr[1] = 0.10; hi[2] = 0.10;
                hr[6] = -0.16; hi[6] = 0.12; hr[7] = -0.12; hi[7] = 0.09; hr[12] = 0.10; hi[13] = -0.08;
            end
            default: begin hr[2] = 0.70; hr[3] = 0.50; hr[1] = 0.08; hr[4] = 0.05; hi[4] = -0.04; end
        endcase
        for (int k = 0; k < 16; k++) begin sr[k] = 0; si[k] = 0; end
        for (int k = 0; k < 32; k++) lh[k] = 0;
    endtask
    // One symbol through the channel. The pulse is one symbol wide, i.e. both half-symbol samples carry it.
    // `delay`: age of the symbol that the equalizer output should reproduce.
    task automatic channel_symbol(input int mode, input int delay);
        int cr, ci;
        cr = $urandom_range(levels - 1); ci = $urandom_range(levels - 1);
        for (int k = 31; k >= 1; k--) lh[k] = lh[k-1];
        lh[0] = gray(cr) * 8 + gray(ci);
        for (int s = 0; s < 2; s++) begin
            for (int k = 15; k >= 1; k--) begin sr[k] = sr[k-1]; si[k] = si[k-1]; end
            sr[0] = s == 0 ? centre(cr) / 8192.0 : 0.0; si[0] = s == 0 ? centre(ci) / 8192.0 : 0.0;
            r1 = ($urandom_range(999999) + 1) / 1000001.0; r2 = $urandom_range(999999) / 1000000.0;
            nr = sigma * $sqrt(-2 * $ln(r1)) * $cos(2*pi*r2); ni = sigma * $sqrt(-2 * $ln(r1)) * $sin(2*pi*r2);
            for (int k = 0; k < 16; k++) begin nr = nr + hr[k]*sr[k] - hi[k]*si[k]; ni = ni + hr[k]*si[k] + hi[k]*sr[k]; end
            xr[s] = nr; xi[s] = ni;
        end
        send(clip($rtoi(xr[0]*8192), 14), clip($rtoi(xi[0]*8192), 14), clip($rtoi(xr[1]*8192), 14),
             clip($rtoi(xi[1]*8192), 14), mode, mode == 2 ? lh[delay] | ($urandom_range(1) && levels < 8 ? 6'o44 : 0) : $urandom, lh[delay]);
    endtask
    task automatic start_count; drain; sym_err = 0; cnt_err = 0; mse = 0; counting = 1; endtask

    // train, continue decision directed and require a clean result; then compare with no adaptation
    task automatic link(input int qam, input int kind, input real noise, input int ntrain, input int mf, input int md, input real limit);
        int e_eq, n_eq; real m_eq;
        channel(kind); sigma = noise;
        configure(qam, mf, md, 1'b1, 6);
        repeat (ntrain) channel_symbol(2, 3);
        configure(qam, mf + 2 > 15 ? 15 : mf + 2, md + 2 > 15 ? 15 : md + 2, 1'b0, 0);    // finer steps, keep the taps
        repeat (ntrain / 4) channel_symbol(2, 3);
        start_count;
        repeat (1500) channel_symbol(1, 3);
        drain; counting = 0; e_eq = sym_err; n_eq = cnt_err; m_eq = mse / cnt_err;
        check_taps;
        checks = checks + 2;
        if (n_eq != 1500 || e_eq != 0) err($sformatf("%0d symbol errors in %0d after training", e_eq, n_eq));
        if (m_eq > limit) err($sformatf("mean squared error %f above %f", m_eq, limit));
        configure(qam, mf, md, 1'b1, 4);
        start_count;
        repeat (400) channel_symbol(0, 3);
        drain; counting = 0; check_taps;
        $display("QAM setting %0d, channel %0d: 0 expected and %0d found symbol errors in %0d, MSE %0.1f dB; without adaptation %0d errors in %0d",
                 qam, kind, e_eq, n_eq, 10*$log10(m_eq), sym_err, cnt_err);
        $fflush;
        checks = checks + 1;
        if (sym_err < 20) err("the channel is too easy for the test to mean anything");
    endtask

    function automatic int full(input int dummy);
        case ($urandom_range(3)) 0: full = 8191; 1: full = -8192; default: full = $urandom_range(16383) - 8192; endcase
    endfunction

    initial begin
        sent = 0; got = 0; sigma = 0;
        levels = 2; mu[0] = 6; mu[1] = 6; model_init(4);
        repeat (3) @(negedge clk);
        rst = 0;
        repeat (20) begin @(negedge clk); if (cfg_ready && cycle < 15) err("ready during initialisation"); end
        check_taps;                                          // state after reset
        repeat (40) send(full(0), full(0), full(0), full(0), $urandom_range(3), $urandom, 0);
        drain; check_taps;

        // equalization
        link(0, 0, 0.03, 1500, 5, 5, 0.012);
        link(1, 0, 0.01, 4000, 5, 5, 0.004);
        link(2, 2, 0.003, 8000, 5, 5, 0.0010);
        gap = 30;
        link(1, 1, 0.008, 5000, 5, 5, 0.004);
        link(3, 1, 0.002, 9000, 5, 5, 0.0010);
        gap = 0;

        // random samples, taps, modes and settings, bit-exact only
        for (int t = 0; t < 120; t++) begin
            gap = t % 3 == 0 ? 60 : 0;
            configure($urandom_range(3), $urandom_range(t % 2 ? 15 : 3), $urandom_range(t % 2 ? 15 : 3), $urandom_range(3) == 0, $urandom_range(15));
            if (t % 4 == 1) for (int a = 0; a < 32; a++)
                tap_write(a, $urandom_range(16777215) - 8388608, $urandom_range(16777215) - 8388608);
            repeat ($urandom_range(60) + 1) send(full(0), full(0), full(0), full(0), $urandom_range(3), $urandom, 0);
            // both idle ports requested while symbols are still in progress: nothing may be lost
            if (t % 5 == 0) begin
                fork
                    tap_write(t % 24, 1000*t, -1000*t);
                    begin
                        cfg_valid = 1; cfg_qam = 1; cfg_mu_ffe = 3; cfg_mu_dfe = 4; cfg_init = 0; #1;
                        while (!cfg_ready) begin @(negedge clk); #1; end
                        @(negedge clk); cfg_valid = 0; levels = 4; mu[0] = 3; mu[1] = 4;
                    end
                join
                repeat (10) send(full(0), full(0), full(0), full(0), 1, 0, 0);
            end
            drain; check_taps;
            // reset at a random moment
            if (t % 6 == 5) begin
                gap = 0;
                repeat ($urandom_range(4) + 1) send(full(0), full(0), full(0), full(0), 1, 0, 0);
                repeat ($urandom_range(24)) @(negedge clk);
                rst = 1; @(posedge clk); #1 q.delete(); ti.delete();
                @(negedge clk); rst = 0;
                levels = 2; mu[0] = 6; mu[1] = 6; model_init(4);
                repeat (10) send(full(0), full(0), full(0), full(0), 1, 0, 0);
                drain; check_taps;
            end
        end

        // every start tap; the first symbols then meet cleared history
        for (int t = 0; t < 16; t++) begin
            configure(t % 4, 3, 2, 1'b1, t); check_taps;
            repeat (12) send(full(0), full(0), full(0), full(0), 1 + t % 2, $urandom, 0);
            drain; check_taps;
        end
        // configuration, tap write and a new symbol requested together in idle, also in pairs: served in
        // this order
        for (int t = 0; t < 36; t++) begin
            fork
                if (t < 24) configure(t % 3, t % 12, 11 - t % 12, t % 2, 5 + t % 4);
                if (t < 12 || t >= 24) tap_write(t % 24, 2000000, -700000);
                send(full(0), full(0), full(0), full(0), 1, 0, 0);
            join
            repeat (12) send(full(0), full(0), full(0), full(0), 1, 0, 0);
            drain; check_taps;
        end
        // reset at every clock of two consecutive symbols and their tail, and during the initialisation
        for (int t = 0; t < 45; t++) begin
            configure(1, 1, 1, 1'b0, 0);
            repeat (3) send(full(0), full(0), full(0), full(0), 1, 0, 0);
            repeat (t) @(negedge clk);
            in_valid = t % 2;                              // must be ignored during reset
            rst = 1; @(posedge clk); #1 q.delete(); ti.delete();
            @(negedge clk); rst = 0; in_valid = 0;
            if (t % 5 == 0) begin repeat (t / 5) @(negedge clk); rst = 1; @(negedge clk); rst = 0; end
            levels = 2; mu[0] = 6; mu[1] = 6; model_init(4);
            repeat (6) send(full(0), full(0), full(0), full(0), 1, 0, 0);
            drain; check_taps;
        end

        $display("%0d symbols, %0d back to back; saturations: y %0d, error %0d, taps %0d; %0d checks",
                 sent, b2b, sat_y, sat_e, sat_t, checks);
        $write("spacing 9..30:");
        for (int i = 9; i <= 30; i++) begin
            $write(" %0d", spacing[i]);
            if (spacing[i] < 50) err($sformatf("only %0d symbols follow the one before after %0d clocks", spacing[i], i));
        end
        $display("; %0d symbols accepted more than 8 clocks after one still in progress", in_flight);
        if (sat_y == 0 || sat_e == 0 || sat_t == 0 || b2b < 10000) err("coverage goal missed");
        if (errors == 0 && checks > 30000) $display("PASS"); else $display("FAIL: %0d errors, %0d checks", errors, checks);
        $finish;
    end
    initial begin #100000000; $display("FAIL: timeout"); $finish; end
endmodule
