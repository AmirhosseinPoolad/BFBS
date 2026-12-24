// Self-checking testbench for scaler_poly.
//   u_def    default parameters: golden.hex (gen_golden.py), directed tests, random traffic
//   u_wide   8 x 6 taps, u_tall 6 x 8 taps, u_min 2 x 2 taps, each with the fewest line buffers allowed
// Every output pixel (data, user, last) is compared with a model that evaluates the definition of the
// scaler on a stored picture. The stream driver damages frames on purpose; the picture given to the
// model is what the documented repair must produce.
`timescale 1ns/1ps
module tb_scaler_poly;
    logic clk = 0;
    always #5 clk = ~clk;
    wire [3:0] done;                            // a finished bench gets no more clocks
    wire [31:0] e0, e1, e2, e3;
    scaler_bench #(.ID(0), .FULL(1), .NRAND(240), .SEED(11)) u_def (.clk(clk && done[0] !== 1'b1), .done(done[0]), .errs(e0));
    scaler_bench #(.ID(1), .MAX_W(64), .TAPS_H(8), .TAPS_V(6), .LINES(7), .NRAND(120), .SEED(22))
        u_wide (.clk(clk && done[1] !== 1'b1), .done(done[1]), .errs(e1));
    scaler_bench #(.ID(2), .MAX_W(32), .TAPS_H(2), .TAPS_V(2), .LINES(3), .NRAND(120), .SEED(33))
        u_min (.clk(clk && done[2] !== 1'b1), .done(done[2]), .errs(e2));
    scaler_bench #(.ID(3), .MAX_W(64), .TAPS_H(6), .TAPS_V(8), .LINES(9), .NRAND(120), .SEED(44))
        u_tall (.clk(clk && done[3] !== 1'b1), .done(done[3]), .errs(e3));
    initial begin
        fork
            wait (&done);
            begin
                repeat (6000000) @(posedge clk);
                $display("timeout, done=%b", done);
            end
        join_any
        if (&done && e0 + e1 + e2 + e3 == 0) $display("PASS");
        else $display("FAIL errors %0d %0d %0d %0d done %b", e0, e1, e2, e3, done);
        $finish;
    end
endmodule

module scaler_bench #(
    parameter int ID = 0, FULL = 0, NRAND = 100, SEED = 1,
    parameter int MAX_W = 4096, TAPS_H = 4, TAPS_V = 4, LINES = 6
) (input logic clk, output logic done, output logic [31:0] errs);
    localparam int PIX = 1 << 16, EXPN = 1 << 17;

    logic        rst = 1, cfg_we = 0, busy, s_valid = 0, s_ready, s_user = 0, s_last = 0;
    logic        m_valid, m_ready = 0, m_user, m_last;
    logic [11:0] cfg_addr = 0;
    logic [31:0] cfg_wdata = 0, cfg_rdata;
    logic [29:0] s_data = 0, m_data;

    if (ID == 0) begin : g                      // really the defaults
        scaler_poly dut (.*);
    end else begin : g
        scaler_poly #(.MAX_W(MAX_W), .TAPS_H(TAPS_H), .TAPS_V(TAPS_V), .LINES(LINES)) dut (.*);
    end

    int seed = SEED;
    function automatic int rnd(input int lo, input int hi);
        rnd = lo + int'($unsigned($random(seed)) % (hi - lo + 1));
    endfunction

    int nerr = 0;
    assign errs = nerr;
    task fail(input string s);
        nerr++;
        if (nerr <= 20) $display("[%0d] ERROR at %0t: %s", ID, $time, s);
        if (nerr == 1000) begin $display("FAIL stopped after 1000 errors"); $finish; end
    endtask

    // ------------------------------------------------------------ model
    int cmodel [0:4095];                        // {axis, bank, tap[2:0], phase[5:0]}
    int iw, ih, ow, oh, hs, hi, vs, vi, hb, vb; // settings of the next frame
    logic [29:0] img [0:PIX-1];
    int mid [0:3*PIX-1];
    logic [31:0] ex [0:EXPN-1];
    int ewr = 0, erd = 0;
    int cov_mid_sat = 0, cov_hi = 0, cov_lo = 0;

    function automatic int clampi(input longint v, input longint lo, input longint hi_);
        clampi = v < lo ? lo : v > hi_ ? hi_ : v;
    endfunction
    // floor((v + 2^(sh-1)) / 2^sh) without relying on an arithmetic shift
    function automatic longint rdiv(input longint v, input int sh);
        longint n, d;
        d = longint'(1) << sh;
        n = v + d / 2;
        rdiv = n >= 0 ? n / d : -((-n + d - 1) / d);
    endfunction

    task model;
        longint pos, acc, r;
        int c, ph, i;
        logic [31:0] w;
        for (int x = 0; x < ow; x++) begin
            pos = longint'(hi) + longint'(x) * longint'(hs);
            ph = (pos >> 14) & 63;
            c = (pos - (pos & 20'hfffff)) / (1 << 20);
            for (int y = 0; y < ih; y++) for (int k = 0; k < 3; k++) begin
                acc = 0;
                for (int t = 0; t < TAPS_H; t++) begin
                    i = clampi(c - TAPS_H/2 + 1 + t, 0, iw - 1);
                    acc += longint'(cmodel[hb*512 + t*64 + ph]) * longint'((img[y*iw + i] >> (10*k)) & 1023);
                end
                r = rdiv(acc, 12);
                if (r > 8191 || r < -8192) cov_mid_sat++;
                mid[3*(y*ow + x) + k] = clampi(r, -8192, 8191);
            end
        end
        for (int y = 0; y < oh; y++) begin
            pos = longint'(vi) + longint'(y) * longint'(vs);
            ph = (pos >> 14) & 63;
            c = (pos - (pos & 20'hfffff)) / (1 << 20);
            for (int x = 0; x < ow; x++) begin
                w = 0;
                for (int k = 0; k < 3; k++) begin
                    acc = 0;
                    for (int t = 0; t < TAPS_V; t++) begin
                        i = clampi(c - TAPS_V/2 + 1 + t, 0, ih - 1);
                        acc += longint'(cmodel[1024 + vb*512 + t*64 + ph]) * longint'(mid[3*(i*ow + x) + k]);
                    end
                    r = rdiv(acc, 16);
                    if (r > 1023) cov_hi++;
                    if (r < 0) cov_lo++;
                    w |= clampi(r, 0, 1023) << (10*k);
                end
                w[31] = x == 0 && y == 0;
                w[30] = x == ow - 1;
                push_exp(w);
            end
        end
    endtask
    task end_model;                             // called behind model: one more frame
        nmodel++;
        fend[nmodel % 4096] = ewr;
    endtask
    task push_exp(input logic [31:0] w);
        if (ewr - erd >= EXPN) begin $display("bench queue too small"); nerr++; end
        ex[ewr % EXPN] = w;
        ewr++;
    endtask

    // ------------------------------------------------------------ output checker
    int sink_p = 100;                           // percent of clocks with m_ready high
    int nout = 0;
    logic hold_v = 0;
    logic [31:0] hold_d, e;
    longint cyc = 0, t_out = 0;
    always @(posedge clk) begin
        cyc <= cyc + 1;
        m_ready <= rnd(1, 100) <= sink_p;
        hold_v <= !rst && m_valid && !m_ready;
        hold_d <= {m_user, m_last, m_data};
        if (!rst) begin
            if (hold_v && (!m_valid || hold_d !== {m_user, m_last, m_data})) fail("output changed while stalled");
            if (m_valid === 1'bx) fail("m_valid unknown");
            if (m_valid && m_ready) begin
                t_out <= cyc;
                nout <= nout + 1;
                if (erd == ewr) fail("unexpected output pixel");
                else begin
                    e = ex[erd % EXPN];
                    if (e !== {m_user, m_last, m_data})
                        fail($sformatf("pixel %0d got %h expected %h", nout, {m_user, m_last, m_data}, e));
                    erd = erd + 1;
                end
            end
        end
    end

    // ------------------------------------------------------------ busy
    // From two clocks after the first pixel of a frame was accepted until its last pixel is out.
    int nmodel = 0, naccept = 0, nacc_d = 0, cov_busy = 0;
    int fend [0:4095];                          // fend[n]: value of ewr behind the n-th frame since reset
    always @(posedge clk) begin
        if (rst) begin
            naccept = 0; nacc_d = 0;
        end else begin
            if (nacc_d != 0 && erd < fend[nacc_d % 4096]) begin
                cov_busy++;
                if (busy !== 1'b1) fail("busy low with a frame inside");
            end
            nacc_d = naccept;
            if (s_valid && s_ready && s_user) naccept++;
        end
    end

    // ------------------------------------------------------------ driver
    int src_p = 100;                            // percent of clocks with s_valid high
    int nsent = 0;                              // frames since reset
    logic [3:0] flags = 0;                      // expected sticky status
    int cov_flag [0:3];
    longint t_in = 0;
    int stall;

    task wr(input logic [11:0] a, input logic [31:0] d);
        cfg_we <= 1; cfg_addr <= a; cfg_wdata <= d;
        @(posedge clk);
        cfg_we <= 0;
    endtask
    task rd(input logic [11:0] a, output logic [31:0] d);
        cfg_addr <= a;
        repeat (2) @(posedge clk);
        #1 d = cfg_rdata;
        @(posedge clk);
    endtask
    task coef(input int axis, input int bank, input int t, input int ph, input int v);
        cmodel[axis*1024 + bank*512 + t*64 + ph] = v;
        wr({1'b1, axis[0], bank[0], t[2:0], ph[5:0]}, v);
    endtask
    task beat(input logic [29:0] d, input logic u, input logic l);
        while (rnd(1, 100) > src_p) @(posedge clk);
        s_valid <= 1; s_data <= d; s_user <= u; s_last <= l;
        @(posedge clk);
        stall = 0;
        while (!s_ready && stall < 200000) begin @(posedge clk); stall++; end
        if (!s_ready) begin                     // more than twice the largest two frames of any test
            fail("input stalled for 200000 clocks");
            $display("FAIL design hangs");
            $finish;
        end
        s_valid <= 0; s_user <= rnd(0, 1); s_last <= rnd(0, 1); s_data <= $random(seed);
        t_in = cyc;
    endtask

    // All pixels of the last frame but one have been accepted, so it must start as soon as the pipeline
    // has worked off at most two frames: far less than the limit.
    task wait_started;
        logic [31:0] q;
        int t;
        t = 0;
        rd(7, q);
        while (q[31:16] != nsent[15:0] && t < 100000) begin rd(7, q); t++; end
        if (q[31:16] != nsent[15:0]) begin
            fail($sformatf("frame %0d has not started, count is %0d", nsent, q[31:16]));
            $display("FAIL design hangs");
            $finish;
        end
    endtask
    task settings;                              // write once the previous frame has started
        wait_started;
        wr(0, (ih - 1) << 16 | (iw - 1));
        wr(1, (oh - 1) << 16 | (ow - 1));
        wr(2, hs); wr(3, hi); wr(4, vs); wr(5, vi); wr(6, vb << 1 | hb);
    endtask

    // Sends img as one frame. bad: percent of lines damaged. cut_y/cut_x: stop before that pixel
    // (cut_y = ih: complete frame); a cut frame must be followed by another one.
    int scribble = 0;                           // percent of frames whose registers are overwritten midway
    int cov_scribble = 0, cov_open = 0;
    int one_kind = 0, one_line = -1;            // damage of a single chosen line
    int before_cut = 0;                         // damage of the line before the cut: 1 short, 2 long
    logic open_end = 0;                         // last line of the frame long and without any last
    task overwrite;
        wait_started;
        for (int a = 0; a < 7; a++) wr(a, $random(seed));
        cov_scribble++;
    endtask
    task send(input int bad, input int cut_y, input int cut_x, input int stray);
        logic [29:0] held;
        int n, sx, sy;
        logic stop;
        stop = 0;
        // the model needs the repaired picture first; decisions are stored per line
        for (int y = 0; y < ih; y++) begin
            lkind[y] = 0;
            if (rnd(1, 100) <= bad) lkind[y] = rnd(1, 2);
            if (iw == 1 && lkind[y] == 1) lkind[y] = 2;
            if (y == cut_y) lkind[y] = 0;
            llen[y] = lkind[y] == 1 ? rnd(1, iw - 1) : iw;
            if (open_end && y == ih - 1) begin lkind[y] = 2; llen[y] = iw; end
            if (y == one_line) begin
                lkind[y] = one_kind; llen[y] = one_kind == 1 ? rnd(1, iw - 1) : iw;
            end
            if (before_cut != 0 && y == cut_y - 1) begin
                lkind[y] = before_cut; llen[y] = before_cut == 1 ? rnd(1, iw - 1) : iw;
            end
            lext[y] = lkind[y] == 2 ? rnd(before_cut == 2 ? 2 : 1, 5) : 0;
        end
        sy = rnd(1, 100) <= scribble ? rnd(0, ih - 1) : -1;
        sx = rnd(sy == 0 ? 1 : 0, iw);          // before pixel sx of line sy; never before the first one
        held = 0;
        for (int y = 0; y < ih; y++) for (int x = 0; x < iw; x++) begin
            raw[y*iw + x] = img[y*iw + x];
            if (y > cut_y || (y == cut_y && x >= cut_x) || x >= llen[y]) img[y*iw + x] = held;
            else held = img[y*iw + x];
        end
        model; end_model;
        for (int y = 0; y < ih && !stop; y++) begin
            for (int x = 0; x < llen[y] && !stop; x++) begin
                if (y == cut_y && x == cut_x) stop = 1;
                else begin
                    if (y == sy && x == sx) overwrite;
                    beat(raw[y*iw + x], x == 0 && y == 0, lkind[y] != 2 && x == llen[y] - 1);
                    if (x == 0 && y == 0) nsent++;
                end
            end
            if (!stop) begin
                if (lkind[y] == 1) begin flags[0] = 1; cov_flag[0]++; end
                if (lkind[y] == 2) begin
                    flags[1] = 1; cov_flag[1]++;
                    // without the final last the next user ends the line
                    n = (y == cut_y - 1 && cut_x == 0 && cut_y < ih) || (open_end && y == ih - 1) ? lext[y] - 1 : lext[y];
                    for (int k = 0; k < n; k++) beat($random(seed), 0, k == lext[y] - 1);
                end
            end
        end
        if (open_end) cov_open++;
        if (cut_y < ih) begin flags[2] = 1; cov_flag[2]++; end
        else for (int k = 0; k < stray; k++) begin
            flags[3] = 1; cov_flag[3]++;
            beat($random(seed), 0, rnd(0, 1));
        end
    endtask
    logic [29:0] raw [0:PIX-1];
    int lkind [0:4095], llen [0:4095], lext [0:4095];

    task drain;                                 // everything out, flags as expected
        logic [31:0] q;
        int t;
        t = 0;
        repeat (8) @(posedge clk);
        while (busy && t < 150000) begin @(posedge clk); t++; end
        if (busy) begin
            fail("busy stuck");
            $display("FAIL design hangs");
            $finish;
        end
        if (erd != ewr) begin fail($sformatf("%0d pixels missing", ewr - erd)); erd = ewr; end
        rd(7, q);
        if (q[3:0] !== flags) fail($sformatf("status %b expected %b", q[3:0], flags));
        if (q[31:16] !== nsent[15:0]) fail("frame count");
        for (int k = 0; k < 4; k++) begin       // each bit is cleared by its own 1 only
            wr(7, 1 << k);
            flags[k] = 0;
            rd(7, q);
            if (q[3:0] !== flags) fail("status bit clear");
        end
        rd(7, q);
        if (q[3:0] !== 0) fail("status not cleared");
    endtask

    task centre;                                // usual centre-aligned geometry
        hs = ((longint'(iw) << 20) + ow/2) / ow;
        vs = ((longint'(ih) << 20) + oh/2) / oh;
        if (hs > 'hffffff) hs = 'hffffff;
        if (vs > 'hffffff) vs = 'hffffff;
        hi = (hs - (1 << 20)) / 2;
        vi = (vs - (1 << 20)) / 2;
    endtask
    task random_img(input int kind);
        for (int i = 0; i < iw*ih; i++)
            img[i] = kind == 0 ? $random(seed) : kind == 1 ? {3{rnd(0, 1) ? 10'h3ff : 10'h0}} : {10'(3*i), 10'(1023 - i), 10'(7*i)};
    endtask
    // kind 0: linear interpolation in the two middle taps, 1: any value, 2: extremes, 3: overshooting
    task random_coefs(input int axis, input int bank, input int kind);
        int n, v;
        n = axis ? TAPS_V : TAPS_H;
        for (int p = 0; p < 64; p++) for (int t = 0; t < n; t++) begin
            case (kind)
                0: v = t == n/2 - 1 ? 16384 - 256*p : t == n/2 ? 256*p : 0;
                1: v = rnd(-32768, 32767);
                2: v = rnd(0, 1) ? 32767 : -32768;
                default: v = 16384 / n + rnd(-4000, 4000);
            endcase
            coef(axis, bank, t, p, v);
        end
        // taps the hardware does not have must not alias onto existing ones
        if (n < 8) wr({1'b1, axis[0], bank[0], 3'(n), 6'(rnd(0, 63))}, $random(seed));
    endtask

    task reset;
        rst <= 1; s_valid <= 0;
        @(posedge clk);                         // one clock must be enough
        ewr = erd; nsent = 0; nmodel = 0; flags = 0;
        rst <= 0;
        @(posedge clk);
    endtask

    // ------------------------------------------------------------ tests
    localparam int GOLDN = 3944;
    logic [31:0] gold [0:GOLDN-1];
    logic more;
    int gp, base, n0, hb1, vb1, a, b;
    longint t0;
    logic [31:0] q;

    initial begin
        done = 0;
        for (int i = 0; i < 4; i++) cov_flag[i] = 0;
        repeat (5) @(posedge clk);
        reset;
        // registers
        hb = 0; vb = 0;
        iw = 7; ih = 300; ow = 30; oh = 4000; hs = 'habcdef; hi = -5; vs = 'h123456; vi = 'hfffff0;
        hb = 1; vb = 1;
        settings;
        rd(0, q); if (q !== {16'd299, 16'd6}) fail("IN_SIZE");
        rd(1, q); if (q !== {16'd3999, 16'd29}) fail("OUT_SIZE");
        rd(2, q); if (q !== hs) fail("H_STEP");
        rd(3, q); if (q !== hi) fail("H_INIT");
        rd(4, q); if (q !== vs) fail("V_STEP");
        rd(5, q); if (q !== vi) fail("V_INIT");
        rd(6, q); if (q !== 3) fail("BANK");
        hb = 0; vb = 0;
        reset;
        for (int k = 0; k < 8; k++) begin rd(k, q); if (q !== 0) fail("register after reset"); end

        if (FULL) begin
            // golden cases: the file, not the model, supplies the expected pixels
            $readmemh("golden.hex", gold);
            gp = 1;
            for (int n = 0; n < gold[0]; n++) begin
                iw = gold[gp]; ih = gold[gp+1]; ow = gold[gp+2]; oh = gold[gp+3];
                hs = gold[gp+4]; hi = gold[gp+5]; vs = gold[gp+6]; vi = gold[gp+7];
                gp += 8;
                for (int k = 0; k < 2; k++) for (int p = 0; p < 64; p++) for (int t = 0; t < 4; t++) begin
                    coef(k, 0, t, p, gold[gp]);
                    gp++;
                end
                settings;
                for (int i = 0; i < iw*ih; i++) img[i] = gold[gp + i];
                gp += iw*ih;
                n0 = ewr;
                send(0, ih, 0, 0);
                for (int i = 0; i < ow*oh; i++) begin           // the model must agree with the file too
                    if (ex[(n0 + i) % EXPN][29:0] !== gold[gp + i][29:0]) fail("model differs from golden.hex");
                    ex[(n0 + i) % EXPN][29:0] = gold[gp + i][29:0];
                end
                gp += ow*oh;
                drain;
            end
            if (gp != GOLDN) fail("golden.hex length");

            // 1:1 with unity coefficients returns the input picture, at one pixel per clock
            random_coefs(0, 0, 0); random_coefs(1, 0, 0);
            iw = 200; ih = 40; ow = 200; oh = 40;
            centre; settings; random_img(0);
            n0 = ewr; t0 = cyc;
            send(0, ih, 0, 0);
            for (int i = 0; i < iw*ih; i++) if (ex[(n0 + i) % EXPN][29:0] !== img[i]) fail("identity");
            if (t_in - t0 > ih*(iw + TAPS_H + 2) + 50) fail("input slower than documented");
            drain;
            if (t_out - t0 > (ih + 3)*(iw + TAPS_H + 2) + 50) fail("output slower than documented");
            // enlargement: bounded by one output pixel per clock; reduction: by the input
            iw = 60; ih = 20; ow = 200; oh = 100;
            centre; settings; random_img(0); t0 = cyc;
            send(0, ih, 0, 0); drain;
            if (t_out - t0 > oh*(ow + 2) + 4*(ow + 6) + 100) fail("enlargement slower than documented");
            iw = 200; ih = 60; ow = 80; oh = 25;
            centre; settings; random_img(0); t0 = cyc;
            send(0, ih, 0, 0); drain;
            if (t_out - t0 > (ih + 2)*(iw + TAPS_H + 2) + 100) fail("reduction slower than documented");

            // full width and height
            random_coefs(0, 1, 3); random_coefs(1, 1, 3);
            hb = 1; vb = 1;
            iw = 4096; ih = 7; ow = 1500; oh = 5;     centre; settings; random_img(0); send(0, ih, 0, 0);
            iw = 1300; ih = 5; ow = 4096; oh = 9;     centre; settings; random_img(0); send(0, ih, 0, 0);
            iw = 4096; ih = 4; ow = 4096; oh = 3;     centre; settings; random_img(0); send(0, ih, 0, 0);
            iw = 3; ih = 4096; ow = 5; oh = 1100;     centre; settings; random_img(0); send(0, ih, 0, 0);
            iw = 2; ih = 700; ow = 3; oh = 4096;      centre; settings; random_img(0); send(0, ih, 0, 0);
            // largest step over the full range
            iw = 4096; ih = 5; ow = 256; oh = 2;      centre; hs = 'hffffff; settings; random_img(0); send(0, ih, 0, 0);
            iw = 2; ih = 4096; ow = 2; oh = 256;      centre; vs = 'hffffff; settings; random_img(0); send(0, ih, 0, 0);
            drain;
        end

        // sink stopped for long: the input must stall, nothing may be lost
        random_coefs(0, 0, 3); random_coefs(1, 0, 3);
        hb = 0; vb = 0;
        iw = 20; ih = 30; ow = 30; oh = 30;
        centre; settings; random_img(0);
        sink_p = 0;
        fork
            send(0, ih, 0, 0);
            begin
                repeat (3000) @(posedge clk);
                if (s_ready || !m_valid) fail("no backpressure");
                sink_p = 100;
            end
        join
        drain;

        // reset at arbitrary points, then a clean frame
        for (int n = 0; n < 200; n++) begin
            iw = rnd(3, 20); ih = rnd(3, 20); ow = rnd(3, 20); oh = rnd(3, 20);
            centre; settings; random_img(0);
            sink_p = rnd(20, 100);
            n0 = rnd(0, ih*iw - 1);
            model; end_model;                   // what comes out before the reset must be right too
            for (int i = 0; i < n0; i++) beat(img[i], i == 0, i % iw == iw - 1);
            repeat (rnd(0, 3) ? rnd(0, 12) : rnd(0, 150)) @(posedge clk);
            reset;
            settings; random_img(0);
            send(0, ih, 0, 0);
            drain;
        end

        // Frame cut directly after a damaged line: the rest must repeat the last pixel that was used,
        // not one that was dropped.
        for (int n = 0; n < 16; n++) begin
            iw = rnd(2, 12); ih = rnd(3, 10); ow = rnd(2, 12); oh = rnd(3, 10);
            hb = 0; vb = 0;
            centre; settings; random_img(0);
            before_cut = 1 + n % 2;
            send(0, rnd(1, ih - 1), 0, 0);
            before_cut = 0;
            settings; random_img(0);
            send(0, ih, 0, 0);
            drain;
        end

        // One kind of damage at a time; drain compares the flags, so a flag raised by the wrong repair shows.
        for (int n = 0; n < 48; n++) begin
            iw = rnd(2, 12); ih = rnd(2, 10); ow = rnd(2, 12); oh = rnd(2, 10);
            src_p = rnd(0, 1) ? 100 : 50;
            centre; settings; random_img(0);
            one_kind = n % 8 == 1 ? 1 : n % 8 == 2 ? 2 : 0;
            one_line = one_kind != 0 ? (n % 16 < 8 ? rnd(0, ih - 1) : ih - 1) : -1;
            case (n % 8)
                0, 1, 2: send(0, ih, 0, 0);                             // none, a short line, a long line
                3: send(0, ih, 0, rnd(1, 5));                           // pixels between frames
                4, 5, 6: send(0, rnd(0, ih - 1), rnd(1, iw - 1), 0);    // cut inside a line
                7: begin open_end = 1; send(0, ih, 0, 0); open_end = 0; end
            endcase
            one_line = -1; one_kind = 0;
            if (n % 8 > 3) begin                // the frame that ends the damaged one
                if (n % 8 != 4) iw = 1;         // its first pixel is also the last of its line
                if (n % 8 == 6) ih = 1;
                centre; settings; random_img(0);
                send(0, ih, 0, 0);
            end
            drain;
        end
        src_p = 100;

        // random frames
        scribble = 40;
        a = 0; b = 0; hb1 = 0; vb1 = 0;
        for (int n = 0; n < NRAND; n++) begin
            more = n < NRAND - 1 && rnd(0, 5) != 0;     // another frame follows without a drain
            if (n % 8 == 0) begin
                src_p = rnd(0, 2) ? 100 : rnd(10, 90);
                sink_p = rnd(0, 2) ? 100 : rnd(10, 90);
            end
            if (rnd(0, 3)) begin
                a = rnd(1, 24); b = rnd(1, 24);
                iw = rnd(0, 3) ? rnd(1, 30) : rnd(1, 4);  ih = rnd(0, 3) ? a : rnd(1, 4);
                ow = rnd(0, 3) ? rnd(1, 30) : rnd(1, 4);  oh = rnd(0, 3) ? b : rnd(1, 4);
                centre;
                if (rnd(0, 3) == 0) begin
                    hs = rnd(0, 'hffffff); vs = rnd(0, 'hffffff);
                    if (rnd(0, 1)) begin hs = hs >> 5; vs = vs >> 5; end
                end
                if (rnd(0, 3) == 0) begin
                    hi = rnd(-(1 << 24), (1 << 24) - 1); vi = rnd(-(1 << 24), (1 << 24) - 1);
                end
            end
            // Load a bank that neither of the last two frames used, while they are being processed.
            // The bank is free only once the previous frame has started, which settings waits for.
            settings;
            if (rnd(0, 5) == 0) begin
                if (hb == hb1) begin random_coefs(0, 1 - hb, rnd(0, 3)); cov_load += busy; end
                if (vb == vb1) begin random_coefs(1, 1 - vb, rnd(0, 3)); cov_load += busy; end
                hb1 = hb; vb1 = vb;
                hb = 1 - hb; vb = 1 - vb;
                wr(6, vb << 1 | hb);
            end else begin hb1 = hb; vb1 = vb; end
            random_img(rnd(0, 2));
            if (more && iw*ih > 1 && rnd(0, 3) == 0) begin
                a = rnd(0, ih - 1);
                if (a == 0 && iw == 1) a = 1;
                b = rnd(a == 0 ? 1 : 0, iw - 1);
                send(rnd(0, 1) ? 30 : 0, a, b, 0);
            end else begin
                open_end = more && rnd(0, 5) == 0;
                send(rnd(0, 1) ? 30 : 0, ih, 0, open_end || rnd(0, 2) ? 0 : rnd(1, 5));
                open_end = 0;
            end
            if (!more) drain;
        end
        drain;
        $display("[%0d] %0d pixels compared, %0d errors; repairs: short line %0d, long line %0d, short frame %0d, stray %0d",
                 ID, erd, nerr, cov_flag[0], cov_flag[1], cov_flag[2], cov_flag[3]);
        $display("[%0d] saturated: intermediate %0d, high %0d, low %0d; bank loads while busy %0d, registers overwritten %0d, open last lines %0d, busy checked %0d",
                 ID, cov_mid_sat, cov_hi, cov_lo, cov_load, cov_scribble, cov_open, cov_busy);
        if (!cov_flag[0] || !cov_flag[1] || !cov_flag[2] || !cov_flag[3] || !cov_mid_sat || !cov_hi || !cov_lo || !cov_load || !cov_scribble || !cov_open || !cov_busy)
            fail("coverage hole");
        done = 1;
    end
    int cov_load = 0;
endmodule
