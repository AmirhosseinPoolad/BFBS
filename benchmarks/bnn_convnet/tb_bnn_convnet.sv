// Self-checking testbench for bnn_convnet. Several network sizes run side by side. A behavioural
// model evaluates every neuron from the definition (count of matching bits over the whole input
// vector) and the outputs of every layer are compared, not only the final result.
`timescale 1ns/1ps

module tb_bnn_convnet #(parameter EXTENDED = 0) ();
    // Small layers with default F2 through F4 and F5 reduced from 256 to 32.
    bnn_bench #(.W(8), .FC(32), .CLASSES(10), .F2(4), .F3(4), .F4(32), .F5(32), .FAST(1), .FULL(1),
                .SHORT(!EXTENDED), .TAIL0(200), .TAIL(EXTENDED ? 310 : 0)) a ();
    // Folds too large for the full pixel rate: every FIFO in front of a folded layer fills up.
    bnn_bench #(.W(16), .FC(64), .CLASSES(5), .F2(8), .F3(16), .F4(64), .F5(8), .FAST(0), .SHORT(!EXTENDED)) b ();
    // All six convolutions run in parallel across channels. Layers 6..8 use 16, 16 and 2 folds.
    bnn_bench #(.W(8), .FC(16), .CLASSES(2), .F2(1), .F3(1), .F4(1), .F5(1), .FAST(1), .SHORT(!EXTENDED), .TAIL(EXTENDED ? 170 : 0)) c ();

    bnn_wide_layer_bench wide ();
    integer errors, checks;
    initial begin
        wait (wide.finished);
        if (wide.errors != 0) $fatal(1, "FAIL default layer 5: %0d errors", wide.errors);
        wait (a.finished && b.finished && c.finished);
        // Two complete images produce 4324 transfers across the eleven observed streams.
        if (!EXTENDED && (a.checks != 4324 || b.checks != 4324 || c.checks != 4324))
            $fatal(1, "FAIL incomplete short run: a=%0d b=%0d c=%0d", a.checks, b.checks, c.checks);
        errors = a.errors + b.errors + c.errors;
        checks = a.checks + b.checks + c.checks;
        if (errors == 0) $display("PASS (%0d layer outputs and results, %0d default layer 5 bits compared)",
                                  checks, wide.checks);
        else $fatal(1, "FAIL: %0d errors", errors);
        $finish;
    end
    initial begin
        #60_000_000 $fatal(1, "FAIL: timeout a=%0d b=%0d c=%0d wide=%0d",
                             a.finished, b.finished, c.finished, wide.finished);
    end
endmodule

module bnn_bench #(
    parameter W = 8, FC = 32, CLASSES = 10, F2 = 4, F3 = 4, F4 = 32, F5 = 32,
    parameter FAST = 1,             // folds sustain one pixel per clock
    parameter FULL = 0,             // more networks, resets and the blocked result port
    parameter TAIL0 = 0,            // resets at TAIL0 .. TAIL-1 clocks after the last pixel
    parameter TAIL = 0,
    parameter SHORT = 0             // one random network and two images only
);
    localparam SCW = $clog2(FC + 1), CLW = $clog2(CLASSES);
    localparam MW  = (4*W > FC) ? 4*W : FC;                 // widest activation vector
    localparam MI  = (36*W > FC) ? 36*W : FC;               // widest neuron input
    localparam NT  = 11, QD = 65536;

    reg clk = 0, rst = 1;
    always begin #5 clk = ~clk; wait (!finished); end
    reg         cfg_valid = 0;
    reg  [3:0]  cfg_layer = 0;
    reg  [9:0]  cfg_neuron = 0;
    reg  [6:0]  cfg_word = 0;
    reg  [63:0] cfg_data = 0;
    reg         s_valid = 0, m_ready = 0;
    reg  [23:0] s_data = 0;
    wire        s_ready, m_valid;
    wire [CLW-1:0] m_class;
    wire [SCW-1:0] m_score, m_margin;

    generate if (W == 192) begin : g
        bnn_convnet dut (.*);                               // all parameters at their defaults
    end else begin : g
        bnn_convnet #(.W(W), .FC(FC), .CLASSES(CLASSES), .F2(F2), .F3(F3), .F4(F4), .F5(F5)) dut (.*);
    end endgenerate

    integer errors = 0, checks = 0;
    reg finished = 0;
    task fail(input [8*40-1:0] what, input integer x);
        begin
            errors = errors + 1;
            if (errors <= 10) $display("FAIL W=%0d t=%0t: %0s (%0d)", W, $time, what, x);
            if (errors == 1000) begin $display("FAIL: giving up"); $finish; end
        end
    endtask

    // ------------------------------------------------------------------ network
    // Layer l: inputs ni, neurons nn, spatial size sz of the input (1 = fully connected).
    function integer nn(input integer l);
        nn = (l < 2) ? W : (l < 4) ? 2*W : (l < 6) ? 4*W : (l < 8) ? FC : CLASSES;
    endfunction
    function integer ni(input integer l);
        ni = (l == 0) ? 27 : (l < 3) ? 9*W : (l < 5) ? 18*W : (l == 5) ? 36*W : (l == 6) ? 4*W : FC;
    endfunction
    reg [MI-1:0]       wt [0:8][0:1023];
    integer            th [0:8][0:1023];

    function integer isqrt(input integer x);
        integer r;
        begin r = 0; while ((r + 1) * (r + 1) <= x) r = r + 1; isqrt = r; end
    endfunction

    task random_net;
        integer l, n, k, s;
        begin
            for (l = 0; l < 9; l = l + 1) begin
                s = isqrt(ni(l));
                for (n = 0; n < nn(l); n = n + 1) begin
                    for (k = 0; k < MI; k = k + 32) wt[l][n] = (wt[l][n] << 32) | $urandom;
                    k = $urandom % 40;
                    if (l == 0) th[l][n] = (k == 0) ? -8192 : (k == 1) ? 8191 : $signed($urandom % 3001) - 1500;
                    else        th[l][n] = (k == 0) ? 0 : (k == 1) ? ni(l) + 1
                                         : ni(l) / 2 + ($urandom % (s + 1)) - s / 2;
                end
            end
        end
    endtask

    // Extreme sums: with a constant image every neuron sees either all or none of its inputs
    // match, and its threshold is right at or right above that count.
    task extreme_net(input integer white);
        integer l, n, k;
        reg [MI-1:0] v, nx;
        begin
            for (l = 0; l < 9; l = l + 1) begin
                if (l > 0) begin        // input vector of this layer: the previous outputs, repeated
                    v = 0;
                    for (k = 0; k < ni(l) / nn(l-1); k = k + 1) v = v | (nx << (k * nn(l-1)));
                end
                nx = 0;
                for (n = 0; n < nn(l); n = n + 1) begin
                    k = $urandom % 4;
                    if (l == 0) begin
                        wt[l][n] = k[1] ? {27{1'b1}} : 0;
                        th[l][n] = (white ? (k[1] ? 6885 : -6885) : 0) + k[0];
                    end else begin
                        wt[l][n] = k[1] ? v : ~v;
                        th[l][n] = (k[1] ? ni(l) : 0) + k[0];
                    end
                    if (!k[0]) nx = nx | ({{(MI-1){1'b0}}, 1'b1} << n);
                end
            end
        end
    endtask

    task cfg(input integer l, input integer n, input integer w, input [63:0] d);
        begin
            cfg_valid <= 1; cfg_layer <= l; cfg_neuron <= n; cfg_word <= w; cfg_data <= d;
            @(posedge clk);
        end
    endtask

    reg partial = 1;                // extreme networks must be loaded exactly as computed

    // Neurons in a scattered order, stray writes to unused layers in between.
    task load;
        integer l, n, k, m, words;
        reg [MI-1:0] v, prev;
        begin
            for (l = 0; l < 9; l = l + 1) begin
                words = (ni(l) + 63) / 64;
                for (k = 0; k < nn(l); k = k + 1) begin
                    n = (nn(l) - 1 - k) ^ ((l == 8) ? 0 : 1);
                    // Every 16th neuron repeats its predecessor except for one word.
                    if (partial && k % 16 == 15) begin
                        m = $urandom % words;
                        v = prev; v = v ^ (((wt[l][n] ^ prev) >> (64*m)) & {64{1'b1}}) << (64*m);
                        wt[l][n] = v;
                        cfg(l, $urandom, m, v >> (64*m));
                    end else begin
                        v = wt[l][n];
                        for (m = 0; m < words; m = m + 1) begin cfg(l, $urandom, m, v[63:0]); v = v >> 64; end
                    end
                    prev = wt[l][n];
                    cfg(l, n, 127, (l == 8) ? $urandom : th[l][n]);
                    if ($urandom % 8 == 0 && words < 127) cfg(l, n, words + $urandom % (127 - words), $urandom);
                    if ($urandom % 8 == 0) cfg(9 + $urandom % 7, n, $urandom % words, {$urandom, $urandom});
                    if ($urandom % 16 == 0) begin cfg_valid <= 0; cfg_data <= $urandom; @(posedge clk); end
                end
            end
            cfg_valid <= 0;
        end
    endtask

    // ------------------------------------------------------------------ reference model
    reg [23:0]   img [0:1023];
    reg [MW-1:0] ex [0:NT-1][0:QD-1];                       // expected outputs per tap
    integer      ew [0:NT-1], er [0:NT-1];
    reg [MW-1:0] cur [0:1023], nxt [0:1023];
    integer      ones [0:NT-1], bits [0:NT-1];

    task put(input integer tap, input [MW-1:0] v);
        begin ex[tap][ew[tap] % QD] = v; ew[tap] = ew[tap] + 1; end
    endtask

    task conv(input integer l, input integer tap, input integer size);
        integer x, y, r, c, n, k, sum, ch, o;
        reg [MI-1:0] v, mask;
        reg [MW-1:0] q;
        reg [26:0] w27;
        integer px [0:26];
        begin
            ch = (l == 0) ? 3 : nn(l-1);
            o = 0;
            mask = ~({MI{1'b1}} << ni(l)); if (ni(l) == MI) mask = {MI{1'b1}};
            for (y = 0; y + 2 < size; y = y + 1) for (x = 0; x + 2 < size; x = x + 1) begin
                v = 0; q = 0;
                if (l > 0) for (r = 2; r >= 0; r = r - 1) for (c = 2; c >= 0; c = c - 1)
                    v = (v << ch) | cur[(y + r) * size + x + c];
                else for (r = 0; r < 3; r = r + 1) for (c = 0; c < 3; c = c + 1) for (k = 0; k < 3; k = k + 1)
                    px[(3*r + c)*3 + k] = (img[(y + r) * 32 + x + c] >> (8*k)) & 255;
                for (n = 0; n < nn(l); n = n + 1) begin
                    if (l == 0) begin
                        sum = 0; w27 = wt[0][n];
                        for (k = 0; k < 27; k = k + 1) if (w27[k]) sum = sum + px[k]; else sum = sum - px[k];
                    end else sum = $countones(~(v ^ wt[l][n]) & mask);
                    q[n] = (sum >= th[l][n]);
                end
                nxt[o] = q; o = o + 1; put(tap, q);
                ones[tap] = ones[tap] + $countones(q); bits[tap] = bits[tap] + nn(l);
            end
            for (k = 0; k < o; k = k + 1) cur[k] = nxt[k];
        end
    endtask

    task pool(input integer tap, input integer size);
        integer x, y;
        begin
            for (y = 0; y < size / 2; y = y + 1) for (x = 0; x < size / 2; x = x + 1) begin
                nxt[y * (size/2) + x] = cur[2*y*size + 2*x] | cur[2*y*size + 2*x + 1]
                                      | cur[(2*y+1)*size + 2*x] | cur[(2*y+1)*size + 2*x + 1];
                put(tap, nxt[y * (size/2) + x]);
            end
            for (x = 0; x < size * size / 4; x = x + 1) cur[x] = nxt[x];
        end
    endtask

    integer hist [0:1023];
    integer ties = 0;
    task model;
        integer l, n, best, bi, sec;
        integer sc [0:1023];
        reg [MW-1:0] v, q;
        begin
            conv(0, 0, 32); conv(1, 1, 30); pool(2, 28);
            conv(2, 3, 14); conv(3, 4, 12); pool(5, 10);
            conv(4, 6, 5);  conv(5, 7, 3);
            for (l = 6; l < 9; l = l + 1) begin
                v = cur[0]; q = 0;
                for (n = 0; n < nn(l); n = n + 1) begin
                    sc[n] = 0;
                    sc[n] = $countones(~(v ^ wt[l][n][MW-1:0]) & ({MW{1'b1}} >> (MW - ni(l))));
                    if (l < 8) q[n] = (sc[n] >= th[l][n]);
                end
                if (l < 8) begin
                    put(l + 2, q); cur[0] = q;
                    ones[l+2] = ones[l+2] + $countones(q); bits[l+2] = bits[l+2] + nn(l);
                end
            end
            best = -1; bi = 0;
            for (n = CLASSES - 1; n >= 0; n = n - 1) if (sc[n] >= best) begin best = sc[n]; bi = n; end
            sec = 0;
            for (n = 0; n < CLASSES; n = n + 1) if (n != bi && sc[n] > sec) sec = sc[n];
            if (sec == best) ties = ties + 1;
            hist[bi] = hist[bi] + 1;
            put(10, (bi << (2*SCW)) | (best << SCW) | (best - sec));
        end
    endtask

    // ------------------------------------------------------------------ monitors
    task got(input integer tap, input [MW-1:0] v);
        begin
            checks = checks + 1;
            if (er[tap] >= ew[tap]) fail("unexpected output of tap", tap);
            else if (v !== ex[tap][er[tap] % QD]) fail("wrong output of tap", tap);
            er[tap] = er[tap] + 1;
        end
    endtask
    integer cyc = 0, low = 0, accepted = 0, stall_m = 0;
    reg held = 0;
    reg [CLW+2*SCW-1:0] hm;
    always @(posedge clk) begin
        cyc <= cyc + 1;
        m_ready <= (stall_m == 0) || (stall_m > 0 && $urandom % (stall_m + 1) == 0);
        if (!rst) begin
            if (g.dut.v0)  got(0, g.dut.d0);
            if (g.dut.v1)  got(1, g.dut.d1);
            if (g.dut.pv1) got(2, g.dut.pd1);
            if (g.dut.v2)  got(3, g.dut.d2);
            if (g.dut.v3)  got(4, g.dut.d3);
            if (g.dut.pv3) got(5, g.dut.pd3);
            if (g.dut.v4)  got(6, g.dut.d4);
            if (g.dut.v5)  got(7, g.dut.d5);
            if (g.dut.v6)  got(8, g.dut.d6);
            if (g.dut.v7)  got(9, g.dut.d7);
            if (m_valid && m_ready) got(10, {m_class, m_score, m_margin});
            if (held && (!m_valid || {m_class, m_score, m_margin} !== hm)) fail("result changed while waiting", 0);
            held = m_valid && !m_ready; hm = {m_class, m_score, m_margin};
            if (!s_ready) low = low + 1;
            if (s_valid && s_ready) accepted = accepted + 1;
        end else held = 0;
    end

    // ------------------------------------------------------------------ stimulus
    integer gap = 0;                // percent of clocks without a pixel
    task flush;
        integer t;
        begin for (t = 0; t < NT; t = t + 1) begin er[t] = 0; ew[t] = 0; end end
    endtask

    // Smooth random pictures, noise, or a constant one.
    task picture(input integer kind);
        integer k, x, y, ax, ay, bx, by, c0;
        begin
            ax = $urandom % 16; ay = $urandom % 16; bx = $urandom % 32; by = $urandom % 32; c0 = $urandom;
            for (k = 0; k < 1024; k = k + 1) begin
                x = k % 32; y = k / 32;
                case (kind)
                    0: img[k] = 24'h000000;
                    1: img[k] = 24'hFFFFFF;
                    2: img[k] = $urandom;
                    default: begin
                        img[k][7:0]   = ax * x + ay * y + c0;
                        img[k][15:8]  = ((x - bx) * (x - bx) + (y - by) * (y - by) < 100) ? 230 : 40 + $urandom % 32;
                        img[k][23:16] = (((x / (1 + ax)) + (y / (1 + ay))) & 1) ? 200 : 20;
                    end
                endcase
            end
        end
    endtask

    task send(input integer npix);  // first npix pixels of the picture
        integer k;
        begin
            for (k = 0; k < npix; k = k + 1) begin
                while (gap != 0 && $urandom % 100 < gap) begin s_valid <= 0; s_data <= $urandom; @(posedge clk); end
                s_valid <= 1; s_data <= img[k];
                @(posedge clk);
                while (!s_ready) @(posedge clk);
            end
            s_valid <= 0; s_data <= $urandom;
        end
    endtask

    task drain;
        integer t, n;
        begin
            n = 0;
            while (er[10] != ew[10] && n < 400000) begin @(posedge clk); n = n + 1; end
            repeat (40) @(posedge clk);
            for (t = 0; t < NT; t = t + 1) if (er[t] != ew[t]) fail("outputs missing at tap", t);
        end
    endtask

    task images(input integer n, input integer kind);
        integer k;
        for (k = 0; k < n; k = k + 1) begin picture(kind); model; send(1024); end
    endtask

    // Progress, about every two seconds of run time.
    always @(posedge clk) if (cyc % 16384 == 1) begin
        $display("W=%0d clock %0d: %0d pixels, %0d compared, %0d errors", W, cyc, accepted, checks, errors);
        $fflush;
    end

    // Clocks in which a folded layer holds a vector while its FIFO has no room, with the fold
    // counter past 0: the layer was stopped in the middle of a vector.
    integer mid [2:8];
    always @(posedge clk) if (!rst) begin
        if (g.dut.u_win2.win_valid && g.dut.u_win2.stall && g.dut.u_win2.u_fold.fold != 0) mid[2] = mid[2] + 1;
        if (g.dut.u_win3.win_valid && g.dut.u_win3.stall && g.dut.u_win3.u_fold.fold != 0) mid[3] = mid[3] + 1;
        if (g.dut.u_win4.win_valid && g.dut.u_win4.stall && g.dut.u_win4.u_fold.fold != 0) mid[4] = mid[4] + 1;
        if (g.dut.u_win5.win_valid && g.dut.u_win5.stall && g.dut.u_win5.u_fold.fold != 0) mid[5] = mid[5] + 1;
        if (g.dut.u_fold6.valid && g.dut.u_fold6.stall && g.dut.u_fold6.fold != 0) mid[6] = mid[6] + 1;
        if (g.dut.u_fold7.valid && g.dut.u_fold7.stall && g.dut.u_fold7.fold != 0) mid[7] = mid[7] + 1;
        if (g.dut.u_fold8.valid && g.dut.u_fold8.stall && g.dut.u_fold8.fold != 0) mid[8] = mid[8] + 1;
    end

    // With a slow consumer the classifier is stopped again and again after it has scored class
    // LASTC, the last one whose score is still on the way when the FIFO reaches its limit.
    localparam GC = ((FC + 5) / 6 + 5) / 6, LASTC = 6 + (($clog2(GC) + 1) >> 1);
    integer slow = 0, slow_n = 0, slow_last = 0;
    always @(posedge clk) if (!rst && slow != 0 && m_valid && m_ready) begin
        slow_n = slow_n + 1;
        if (m_class == LASTC && m_margin != 0) slow_last = slow_last + 1;
    end

    integer i, r, c1;
    initial begin
        for (i = 0; i < NT; i = i + 1) begin ones[i] = 0; bits[i] = 0; end
        for (i = 0; i < 1024; i = i + 1) hist[i] = 0;
        for (i = 2; i < 9; i = i + 1) mid[i] = 0;
        flush;
        @(posedge clk); rst <= 0;

        random_net; load;
        picture(3); model;
        c1 = cyc; send(1024); images(SHORT ? 1 : 3, 3);
        if (FAST && low != 0) fail("pixel port stopped at full speed", low);
        if (FAST && cyc - c1 != (SHORT ? 2048 : 4096)) fail("pixel rate", cyc - c1);
        drain;

        if (!SHORT) begin
            for (r = FULL ? 0 : 1; r < (FULL ? 4 : 3); r = r + 1) begin
                if (r > 0) begin random_net; load; end
                gap = (r == 1) ? 30 : (r == 2) ? 90 : 0;
                stall_m = (r == 3) ? 2000 : 3;
                images(1, 2); images(FULL ? 3 : 1, 3);
                drain;
            end
            // Results not taken: the whole chain fills up and stops the pixel port. Then they are
            // taken slowly, one in about 1500 clocks, and at last without a pause. Half of the
            // neurons in front of the classifier always fire, which class LASTC matches: it wins
            // most images by a margin.
            gap = 0;
            if (FULL) begin
            for (i = 0; i < FC; i = i + 2) th[7][i] = 0;
            wt[8][LASTC] = {MI{1'b1}};
            partial = 0; load; partial = 1;
            stall_m = -1;
            fork : fill
                images(90, 3);
                begin
                    repeat (1500) begin repeat (64) @(posedge clk); end
                    c1 = accepted; repeat (3000) @(posedge clk);
                    if (accepted != c1) fail("network did not fill up", accepted - c1);
                    slow = 1; stall_m = 1500;
                    repeat (60000) @(posedge clk);
                    slow = 0; stall_m = 0;
                end
            join
            drain;
            $display("W=%0d slow consumer: %0d results, class %0d won %0d; clocks stopped inside a fold, layers 2..8: %0d %0d %0d %0d %0d %0d %0d",
                     W, slow_n, LASTC, slow_last, mid[2], mid[3], mid[4], mid[5], mid[6], mid[7], mid[8]);
            if (slow_n < 20 || slow_last < 10) fail("too few results in the slow phase", slow_last);
            for (i = 6; i < 9; i = i + 1) if (mid[i] == 0) fail("never stopped inside a fold: layer", i);
            end
            stall_m = 0;
            // Extreme sums.
            for (r = 0; r < 4; r = r + 1) begin
                extreme_net(r & 1); partial = 0; load;
                images(1, r & 1); drain;
            end
            // One-clock resets while images are inside; the next picture starts at once.
            random_net; partial = 1; load;
            for (r = 0; r < (FULL ? 16 : 5); r = r + 1) begin
                stall_m = (r & 1) ? 5 : 0;
                images(r % 3, 2);
                picture(3); model; send(1 + $urandom % 1024);
                if (r % 3 == 0) repeat ($urandom % 1500) @(posedge clk);
                rst <= 1; s_valid <= 1; @(posedge clk);
                rst <= 0; s_valid <= 0; flush;
                images(1, 3);
                if (r % 2 == 0) drain;
                else begin images(1, 2); drain; end
            end
        end
        // One-clock reset at every offset from TAIL0 after the last pixel, until the result is out. What a
        // reset leaves behind disturbs the next image, which starts at once and is compared up to
        // the next reset.
        stall_m = 0; gap = 0;
        for (r = TAIL0; r < TAIL; r = r + 1) begin
            picture(3); model; send(1024);
            repeat (r) @(posedge clk);
            if (r == TAIL - 1 && er[10] != ew[10]) fail("reset sweep ends before the result", er[10]);
            rst <= 1; s_valid <= 1; @(posedge clk);
            rst <= 0; s_valid <= 0; flush;
        end
        if (TAIL != 0) begin images(2, 2); drain; end
        for (i = 0; i < 10; i = i + 1)
            if (i != 2 && i != 5 && (ones[i] * 100 < bits[i] * 15 || ones[i] * 100 > bits[i] * 85))
                fail("activations not balanced at tap", i);
        $display("W=%0d FC=%0d: %0d clocks, %0d compared, %0d errors, ties %0d, classes %0d %0d %0d",
                 W, FC, cyc, checks, errors, ties, hist[0], hist[1], hist[2]);
        finished = 1;
    end
endmodule

// Default layer 5 uses three PEs, each producing 256 consecutive neurons. The
// input has a contiguous run of ones at its low end. Intersecting that run
// with each PE's weight pattern gives its match count. The upper rows of PE 2
// invert the last weight word to expose aliasing across the fold midpoint.
module bnn_wide_layer_bench;
    localparam INPUTS = 6912, OUTPUTS = 768, FOLDS = 256, VECTORS = 7;
    reg clk = 0, rst = 1, c_we = 0, go = 0, finished = 0;
    reg [9:0] c_neuron = 0;
    reg [6:0] c_word = 0;
    reg [63:0] c_data = 0;
    reg [7:0] fold = 0;
    reg [INPUTS-1:0] in = 0;
    wire out_valid;
    wire [OUTPUTS-1:0] out;
    bnn_layer #(.IN(INPUTS), .OUT(OUTPUTS), .F(FOLDS)) dut (.*);
    always begin #5 clk = ~clk; wait (!finished); end

    integer threshold [0:OUTPUTS-1];
    integer run_length [0:VECTORS-1];
    integer received = 0, checks = 0, errors = 0;
    integer neuron, run, expected_count;
    always @(negedge clk) if (!rst && out_valid) begin
        if (received >= VECTORS) $fatal(1, "FAIL default layer 5: unexpected vector %0d", received);
        run = run_length[received];
        for (neuron = 0; neuron < OUTPUTS; neuron = neuron + 1) begin
            case (neuron / FOLDS)
                0: expected_count = run;                        // all weights positive
                1: expected_count = INPUTS - run;               // all weights negative
                2: begin
                    expected_count = (run >= INPUTS/2) ? run - INPUTS/2 : INPUTS/2 - run;
                    if (neuron >= 2*FOLDS + FOLDS/2) begin
                        // Flipping the last word gains a match per zero and loses one per one.
                        expected_count = expected_count + 64;
                        if (run > INPUTS - 64)
                            expected_count = expected_count - 2*(run - (INPUTS - 64));
                    end
                end
            endcase
            checks = checks + 1;
            if (out[neuron] !== (expected_count >= threshold[neuron])) begin
                if (errors < 4)
                    $display("FAIL default layer 5 vector=%0d neuron=%0d expected_count=%0d threshold=%0d got=%b",
                             received, neuron, expected_count, threshold[neuron], out[neuron]);
                errors = errors + 1;
            end
        end
        received = received + 1;
    end

    integer pe, word_idx, slot, dest, vec;
    initial begin
        run_length[0] = 4095;
        run_length[1] = 4096;
        run_length[2] = 4097;
        run_length[3] = INPUTS - 1;
        run_length[4] = INPUTS;
        run_length[5] = 0;
        run_length[6] = 1;
        repeat (2) @(negedge clk);
        rst = 0;
        c_we = 1;
        for (pe = 0; pe < OUTPUTS/FOLDS; pe = pe + 1) begin
            // The staging register retains these weights across neuron commits.
            for (word_idx = 0; word_idx < INPUTS/64; word_idx = word_idx + 1) begin
                c_word = word_idx;
                c_data = {64{pe == 0 || (pe == 2 && word_idx >= INPUTS/128)}};
                @(negedge clk);
            end
            for (slot = 0; slot < FOLDS; slot = slot + 1) begin
                if (pe == 2 && slot == FOLDS/2) begin
                    c_word = INPUTS/64 - 1;
                    c_data = 0;
                    @(negedge clk);
                end
                dest = pe * FOLDS + slot;
                case (slot % 10)
                    0: threshold[dest] = 0;
                    1: threshold[dest] = 1;
                    2: threshold[dest] = 4095;
                    3: threshold[dest] = 4096;
                    4: threshold[dest] = 4097;
                    5: threshold[dest] = INPUTS - 1;
                    6: threshold[dest] = INPUTS;
                    7: threshold[dest] = INPUTS + 1;
                    8: threshold[dest] = INPUTS/2;
                    9: threshold[dest] = INPUTS/2 + 1;
                endcase
                c_neuron = dest;
                c_word = 127;
                c_data = threshold[dest];
                @(negedge clk);
            end
        end
        c_we = 0;
        rst = 1;
        @(negedge clk);
        rst = 0;
        for (vec = 0; vec < VECTORS; vec = vec + 1) begin
            in = {INPUTS{1'b1}} >> (INPUTS - run_length[vec]);
            for (slot = 0; slot < FOLDS; slot = slot + 1) begin
                if (slot == 127 || slot == 255) begin
                    go = 0;
                    repeat (3) @(negedge clk);
                end
                go = 1;
                fold = slot;
                @(negedge clk);
            end
        end
        go = 0;
        repeat (32) @(negedge clk);
        @(posedge clk);
        if (received != VECTORS || checks != VECTORS * OUTPUTS) errors = errors + 1;
        $display("Default layer 5: %0d vectors, %0d bits compared, %0d errors", received, checks, errors);
        finished = 1;
    end
endmodule
