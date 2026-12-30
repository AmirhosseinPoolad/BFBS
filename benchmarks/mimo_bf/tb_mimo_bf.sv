// Self-checking testbench for mimo_bf.
// bf_env wraps one DUT of any size with stimulus, a model and checkers. The model works on the accepted input
// beats and weight writes only: x = mantissa * 2^exponent, y = sum w*x, set number = vector / bundle, powers in
// a [group][pass][beam] table; it knows nothing about panels, passes in time or buffers. Every output beat and
// every report word is compared; missing, surplus or unstable words are errors.
// Runs: four small sizes (random traffic, corner cases, resets, blocked outputs, timing), one of them also with the
// largest allowed power sum, then the default size with the scene of gen_scene.py (expected values from Python)
// and random traffic. In the default run most weights of the two large sizes are copied into the memories, the third size
// gets fewer random symbols and resets, and the power sum starts close to its limit. +extended runs the long selection:
// all weights of the small sizes through the port, 2^17 - 1 vectors in one sum, every weight set of the default size.
`timescale 1ns/1ps

module bf_env #(
    parameter int PA = 2, NPAN = 4, NB = 4, NSET = 64, NGRP = 4, IDEPTH = 16, ODEPTH = 32,
    parameter int ID = 0
) (
    input logic clk
);
    localparam int NA = PA*NPAN, OB = NB/NPAN, TS = NSET - NGRP*(NPAN-1), NBEAM = NB*NPAN;
    localparam int KW = $clog2(NA), BW = $clog2(NB), PW = $clog2(NPAN), GW = $clog2(NGRP), AW = 1 + $clog2(NSET);
    localparam int LATENCY = 2*NPAN + $clog2(PA) + 14;

    logic                rst = 1, wr_en = 0, in_valid = 0, in_last = 0, in_bank = 0, in_meas = 0, in_wlast = 0;
    logic [AW-1:0]       wr_set = 0;
    logic [BW-1:0]       wr_beam = 0;
    logic [KW-1:0]       wr_ant = 0;
    logic [31:0]         wr_data = 0;
    logic [PA*21-1:0]    in_data = 0;
    logic [5:0]          in_bundle = 0;
    logic [4:0]          in_shift = 0;
    logic [GW-1:0]       in_group = 0;
    logic                out_ready = 1, rpt_ready = 1;
    wire                 in_ready, out_valid, out_last, rpt_valid, rpt_last;
    wire [OB*32-1:0]     out_data;
    wire [OB-1:0]        out_ovf;
    wire [GW+PW+BW-1:0]  rpt_beam;
    wire [47:0]          rpt_power;
    mimo_bf #(.PA(PA), .NPAN(NPAN), .NB(NB), .NSET(NSET), .NGRP(NGRP), .IDEPTH(IDEPTH), .ODEPTH(ODEPTH)) dut (.*);

    int errors = 0, checks = 0;
    task automatic err(input string s);
        errors++;
        if (errors <= 20) $display("env %0d @%0t ERROR %s", ID, $time, s);
        if (errors == 1000) begin $display("FAIL: env %0d stopped after 1000 errors", ID); $finish; end
    endtask

    // ------------------------------------------------------------ model
    logic [31:0] wm [0:2*NSET*NB*NA-1];
    int          xr [0:NA-1], xi [0:NA-1];
    logic [OB*33:0]         eo [$];         // expected output beats
    logic [GW+PW+BW+48:0]   er [$];         // expected report words
    longint      pw [0:NGRP*NBEAM-1];
    logic [47:0] maxp = 0;                  // largest power reported
    bit          grp_used [0:NGRP-1];
    int          m_beat = 0, m_vec = 0;
    bit          m_first = 1;
    int          c_bank, c_bundle, c_shift, c_meas, c_group, c_wlast;
    int          inflight [0:1];            // symbols of a bank from first input beat to last output beat
    int          obank [$];
    int          n_vec = 0, n_out = 0, n_rpt = 0, n_win = 0, n_sat = 0, n_exact = 0, n_tie = 0, n_tsmax = 0, n_empty = 0;
    int          t = 0, t_last = 0, n_nrdy = 0;
    longint      re_max = 0, re_min = 0, im_max = 0, im_min = 0;    // range of the exact sums
    // the largest sums are NA*2^31 less a few LSB of a sample; both parts must have been there with both signs
    localparam longint RANGE = longint'(NA) * 64'sh7fff_0000;
    task automatic check_range();
        checks++;
        if (re_max < RANGE || re_min > -RANGE || im_max < RANGE || im_min > -RANGE)
            err($sformatf("coverage: sums not driven to full scale, re %0d..%0d im %0d..%0d", re_min, re_max, im_min, im_max));
    endtask
    int limit = 60*NGRP*NBEAM + 20000;                          // clocks without progress; two reports at 95% stall fit in
    task automatic hang(input string s);
        err(s);
        $display("FAIL: env %0d stopped: %s", ID, s);
        $finish;
    endtask

    task automatic model_vector();
        int     set, base, wr, wi, cr, ci, pa;
        longint yr, yi, qr, qi, q;
        logic [OB*33:0] w;
        for (int p = 0; p < NPAN; p++) begin
            if (p == 0) begin
                set = m_vec / (c_bundle == 0 ? 64 : c_bundle);
                if (set >= TS) begin set = TS - 1; n_tsmax++; end
            end else set = TS + c_group*(NPAN-1) + p - 1;
            w = '0;
            if (p == 0 || c_meas != 0) for (int b = 0; b < NB; b++) begin
                base = ((c_bank*NSET + set)*NB + b)*NA;
                yr = 0; yi = 0;
                for (int a = 0; a < NA; a++) begin
                    wr = $signed(wm[base+a][31:16]);
                    wi = $signed(wm[base+a][15:0]);
                    yr += longint'(wr)*xr[a] - longint'(wi)*xi[a];
                    yi += longint'(wr)*xi[a] + longint'(wi)*xr[a];
                end
                if (yr > re_max) re_max = yr;
                if (yr < re_min) re_min = yr;
                if (yi > im_max) im_max = yi;
                if (yi < im_min) im_min = yi;
                if (c_shift == 0) begin qr = yr; qi = yi; end
                else begin
                    qr = (yr + (64'sd1 <<< (c_shift-1))) >>> c_shift;
                    qi = (yi + (64'sd1 <<< (c_shift-1))) >>> c_shift;
                end
                cr = qr > 32767 ? 32767 : qr < -32768 ? -32768 : int'(qr);
                ci = qi > 32767 ? 32767 : qi < -32768 ? -32768 : int'(qi);
                if (p == 0) begin
                    w[33*(b%OB) +: 33] = {(cr != qr) || (ci != qi), cr[15:0], ci[15:0]};
                    if (cr != qr || ci != qi) n_sat++; else n_exact++;
                    if (b % OB == OB-1) begin
                        w[OB*33] = 0;
                        eo.push_back(w);
                    end
                end
                if (c_meas != 0) begin              // Icarus 12 gets "+=" on an array element wrong here
                    q  = longint'(cr)*cr + longint'(ci)*ci;
                    pa = (c_group*NPAN + p)*NB + b;
                    pw[pa] = pw[pa] + q;
                end
            end
        end
        if (c_meas != 0) grp_used[c_group] = 1;
        n_vec++;
    endtask

    task automatic model_window();
        longint best, v;
        int     bid, n, ties;
        logic [GW+PW+BW-1:0] id;
        best = 0; bid = 0; n = 0; ties = 0;
        for (int g = 0; g < NGRP; g++) if (grp_used[g]) begin
            n++;
            for (int i = 0; i < NBEAM; i++) begin
                id = g*NBEAM + i;
                v  = pw[g*NBEAM + i];
                er.push_back({1'b0, id, v[47:0]});
                if (i >= NB) begin
                    if (v == best && v != 0) ties = 1;
                    if (v > best) begin best = v; bid = g*NBEAM + i; ties = 0; end
                end
                pw[g*NBEAM + i] = 0;
            end
            grp_used[g] = 0;
        end
        id = bid;
        er.push_back({1'b1, id, best[47:0]});
        n_win++;
        n_tie += ties;
        if (n == 0) n_empty++;
    endtask

    task automatic model_reset();
        eo.delete(); er.delete(); obank.delete();
        m_beat = 0; m_vec = 0; m_first = 1;
        inflight[0] = 0; inflight[1] = 0;
        for (int i = 0; i < NGRP*NBEAM; i++) pw[i] = 0;
        for (int g = 0; g < NGRP; g++) grp_used[g] = 0;
    endtask

    logic                   ov = 0, rv = 0;
    logic [OB*33:0]         ow, op, oe;
    logic [GW+PW+BW+48:0]   rw, rp, re;
    logic [20:0]            sm;
    bit                     timing = 0;     // expect full rate and exact latency
    int                     t_vec [$];
    always @(posedge clk) begin
        t = t + 1;
        if (wr_en) wm[((int'(wr_set))*NB + wr_beam)*NA + wr_ant] = wr_data;
        if (rst) begin
            if (in_ready !== 0) err("in_ready during reset");
            model_reset();
            ov = 0; rv = 0;
            t_vec.delete();
        end else begin
            // input
            if (in_valid && in_ready) begin
                if (m_first && m_beat == 0) begin
                    c_bank = in_bank; c_bundle = in_bundle; c_shift = in_shift;
                    c_meas = in_meas; c_group = in_group; c_wlast = in_wlast;
                    m_vec = 0;
                    inflight[c_bank]++;
                    obank.push_back(c_bank);
                end
                for (int i = 0; i < PA; i++) begin
                    sm = in_data[21*i +: 21];
                    xr[m_beat*PA + i] = $signed(sm[17:9]) * (1 << sm[20:18]);
                    xi[m_beat*PA + i] = $signed(sm[8:0])  * (1 << sm[20:18]);
                end
                m_first = 0;
                m_beat++;
                if (m_beat == NPAN) begin
                    model_vector();
                    m_beat = 0;
                    m_vec++;
                    t_vec.push_back(t);
                    if (in_last) begin
                        oe = eo.pop_back();
                        oe[OB*33] = 1;
                        eo.push_back(oe);
                        m_first = 1;
                        if (c_wlast != 0) model_window();
                    end
                end
            end
            if (in_valid && !in_ready) n_nrdy++;
            // output
            ow[OB*33] = out_last;
            for (int i = 0; i < OB; i++) ow[33*i +: 33] = {out_ovf[i], out_data[32*i +: 32]};
            if (ov && (!out_valid || ow !== op)) err("output changed while stalled");
            ov = out_valid && !out_ready;
            op = ow;
            if (out_valid === 1'bx) err("out_valid is X");
            if (out_valid && out_ready) begin
                if (n_out % NPAN == 0 && t_vec.size() != 0) begin
                    t_last = t_vec.pop_front();
                    if (timing) begin
                        checks++;
                        if (t - t_last != LATENCY) err($sformatf("latency %0d, expected %0d", t - t_last, LATENCY));
                    end
                end
                n_out++;
                checks++;
                if (eo.size() == 0) err("surplus output beat");
                else begin
                    oe = eo.pop_front();
                    if (ow !== oe) err($sformatf("output beat %0d got %h expected %h", n_out-1, ow, oe));
                    if (oe[OB*33]) inflight[obank.pop_front()]--;
                end
            end
            // report
            rw = {rpt_last, rpt_beam, rpt_power};
            if (rv && (!rpt_valid || rw !== rp)) err("report changed while stalled");
            rv = rpt_valid && !rpt_ready;
            rp = rw;
            if (rpt_valid === 1'bx) err("rpt_valid is X");
            if (rpt_valid && rpt_ready) begin
                n_rpt++;
                checks++;
                if (rpt_power > maxp) maxp = rpt_power;
                if (er.size() == 0) err("surplus report word");
                else begin
                    re = er.pop_front();
                    if (rw !== re) err($sformatf("report word %0d got %h expected %h", n_rpt-1, rw, re));
                end
            end
        end
    end

    // ------------------------------------------------------------ stimulus, driven at the falling edge
    int  p_gap = 0, p_ostall = 0, p_rstall = 0, p_wr = 0;       // percent
    int  xmode = 0;                                             // sample pattern
    int  hot = 0;                                               // the only antenna with a signal in pattern 5
    bit  abort = 0;
    int  n_wr = 0, bk;
    always @(negedge clk) begin
        out_ready <= ($urandom % 100) >= p_ostall;
        rpt_ready <= ($urandom % 100) >= p_rstall;
        if (p_wr != 0) begin
            // weight update of a bank that is not in use (it may be needed from the next clock on)
            bk = $urandom % 2;
            wr_en <= 0;
            if (inflight[bk] == 0 && ($urandom % 100) < p_wr) begin
                wr_en   <= 1;
                n_wr++;
                wr_set  <= bk*NSET + ($urandom % 4 != 0 ? $urandom % 4 : $urandom % NSET);
                wr_beam <= $urandom; wr_ant <= $urandom; wr_data <= $urandom;
            end
        end
    end

    function automatic logic [20:0] sample(input int a);
        case (xmode)
            0: sample = $urandom;
            1: sample = {3'd7, 9'h100, 9'h100};                 // -32768 - 32768i
            2: sample = a % 2 ? {3'd7, 9'h100, 9'h0ff} : {3'd7, 9'h0ff, 9'h100};
            3: sample = 21'd0;
            5: sample = (a == hot) ? $urandom | 21'h100201 : 21'd0;
            default: begin sample = $urandom; sample[20] = 0; end
        endcase
    endfunction

    // n beats; a symbol if n is a multiple of NPAN
    task automatic beats(input int n, input int bank, input int bundle, input int shift, input int meas, input int grp,
                         input int wlast);
        logic [PA*21-1:0] d;
        bit ok;
        int w;
        for (int i = 0; i < n && !abort; i++) begin
            @(negedge clk);
            while (($urandom % 100) < p_gap && !abort) begin in_valid = 0; in_data = 'x; @(negedge clk); end
            hot = (i / NPAN) % NA;
            for (int k = 0; k < PA; k++) d[21*k +: 21] = sample((i % NPAN)*PA + k);
            in_valid = 1;
            in_data  = d;
            // in_last counts on the last beat of a vector only, the symbol fields on the first beat of a symbol only
            in_last  = (i % NPAN == NPAN-1) ? (i == n-1) : $urandom;
            if (i == 0) begin
                in_bank = bank; in_bundle = bundle; in_shift = shift; in_meas = meas; in_group = grp; in_wlast = wlast;
            end else begin
                in_bank = $urandom; in_bundle = $urandom; in_shift = $urandom; in_meas = $urandom; in_group = $urandom;
                in_wlast = $urandom;
            end
            ok = 0;
            w  = 0;
            while (!ok && !abort) begin
                @(posedge clk);
                ok = in_ready;
                w++;
                if (w > limit) hang("input stuck");
            end
        end
        @(negedge clk) in_valid = 0;
    endtask

    // all expected beats have come out, the input may go on
    task automatic flush(input string what);
        int n;
        n = 0;
        while (eo.size() != 0 && n < limit) begin @(posedge clk); n++; end
        if (eo.size() != 0) hang({"output missing: ", what});
        repeat (20) @(posedge clk);
    endtask

    task automatic drain(input string what);
        int n;
        n = 0;
        while ((eo.size() != 0 || er.size() != 0) && n < limit) begin @(posedge clk); n++; end
        if (eo.size() != 0 || er.size() != 0) hang({"output missing: ", what});
        repeat (4*NPAN + 40) @(posedge clk);                    // surplus words would show up here
        checks++;
        if (out_valid || rpt_valid) err({"not idle: ", what});
    endtask

    task automatic reset();
        @(negedge clk) rst = 1;
        repeat (1 + $urandom % 3) @(negedge clk);
        rst = 0;
    endtask

    // weights that give the largest sums with x = -32768-32768i: im > 0, im < 0, re > 0, re < 0
    function automatic logic [31:0] full_scale(input int n);
        case (n % 4)
            0: full_scale = 32'h8000_8000;
            1: full_scale = 32'h7fff_7fff;
            2: full_scale = 32'h8000_7fff;
            default: full_scale = 32'h7fff_8000;
        endcase
    endfunction

    // back-door copy of the model's weights into the DUT
    event copy;
    genvar gp, gb, ga;
    generate for (gp = 0; gp < NPAN; gp = gp + 1) begin : g_cp
        for (gb = 0; gb < NB; gb = gb + 1) begin : g_cb
            for (ga = 0; ga < PA; ga = ga + 1) begin : g_ca
                always @(copy) for (int s = 0; s < 2*NSET; s++)
                    dut.g_pan[gp].g_b[gb].u.g_a[ga].u.mem[s] = wm[(s*NB + gb)*NA + PA*gp + ga];
            end
        end
    end endgenerate
    task automatic copy_weights();
        @(negedge clk);
        -> copy;
        @(negedge clk);
    endtask

    // a power sum that is under way is raised by the same amount in the DUT (the buffer in use) and in the model
    logic [47:0] jump = 0;
    int          jgrp = 0;
    event        raise;
    generate for (gb = 0; gb < NB; gb = gb + 1) begin : g_pw
        always @(raise) for (int p = 0; p < NPAN; p++)
            if (dut.wbuf) dut.g_beam[gb].u_p.mem1[jgrp*NPAN + p] = dut.g_beam[gb].u_p.mem1[jgrp*NPAN + p] + jump;
            else          dut.g_beam[gb].u_p.mem0[jgrp*NPAN + p] = dut.g_beam[gb].u_p.mem0[jgrp*NPAN + p] + jump;
    end endgenerate
    task automatic raise_power(input int grp, input longint by);
        @(negedge clk);
        jgrp = grp; jump = by[47:0];
        -> raise;
        for (int i = 0; i < NBEAM; i++) pw[grp*NBEAM + i] = pw[grp*NBEAM + i] + by;
        @(negedge clk);
    endtask

    // mode 0 random, 1 all -32768-32768i, 2 -32768 / 32767 alternating by antenna, 3 pairs of equal sweep beams,
    // 4 all 32767, 5 full scale of all four kinds, rotating over beams and sets
    task automatic load(input int bank, input int lo, input int hi, input int mode, input bit port = 1);
        logic [31:0] v;
        for (int s = lo; s <= hi; s++) for (int b = 0; b < NB; b++) for (int a = 0; a < NA; a++) begin
            case (mode)
                0: v = $urandom;
                1: v = 32'h8000_8000;
                2: v = a % 2 ? 32'h7fff_8000 : 32'h8000_7fff;
                3: v = 32'h0100_0000 * (a + 1) + b/2;
                5: v = full_scale(b + s);
                default: v = 32'h7fff_0000;
            endcase
            if (port) begin
                @(negedge clk);
                wr_en = 1; wr_set = bank*NSET + s; wr_beam = b; wr_ant = a; wr_data = v;
            end else wm[((bank*NSET + s)*NB + b)*NA + a] = v;
        end
        if (port) @(negedge clk) wr_en = 0;
        else copy_weights();
    endtask

    task automatic random_symbols(input int n, input int maxvec);
        int len;
        for (int i = 0; i < n && !abort; i++) begin
            len = ($urandom % 4 == 0) ? 1 : 1 + $urandom % maxvec;
            xmode = ($urandom % 3 == 0) ? 4 : 0;
            beats(len*NPAN, $urandom, ($urandom % 3 == 0) ? 1 : 1 + $urandom % 8,
                  ($urandom % 4 == 0) ? $urandom % 32 : 14 + $urandom % 10,
                  $urandom % 4 != 0, $urandom, $urandom % 3 == 0);
        end
    endtask

    // reset at a random point under load, then new traffic
    task automatic reset_under_load(input int clocks);
        fork
            random_symbols(1000, 6);
            begin
                repeat (clocks) @(posedge clk);
                @(negedge clk);
                abort = 1; rst = 1;
            end
        join
        repeat (1 + $urandom % 3) @(negedge clk);
        abort = 0; rst = 0;
        p_ostall = 0; p_rstall = 0; p_gap = 0;
        random_symbols(3, 6);
        beats(NPAN, 0, 1, 18, 1, 0, 1);
        drain("after reset");
    endtask

    // reset at every clock from the first beat to the middle of the second report, then a window on another group
    task automatic reset_sweep(input int step);
        xmode = 0;
        for (int c = 1; c <= 6*NPAN + 40 + 3*NBEAM/2; c += step) begin
            fork
                begin
                    beats(NPAN, 0, 1, 18, 1, c % 2, 1);
                    beats(2*NPAN, 1, 1, 18, 1, c % 2, 1);
                    beats(NPAN, 1, 1, 18, 1, c % 2, 0);
                end
                begin
                    repeat (c) @(posedge clk);
                    @(negedge clk);
                    abort = 1; rst = 1;
                end
            join
            @(negedge clk);
            abort = 0; rst = 0;
            beats(NPAN, 1, 1, 18, 1, 1 - c % 2, 1);
            beats(NPAN, 0, 1, 18, 1, c % 2, 1);
            drain("reset sweep");
        end
    endtask

    // Everything that does not depend on the size. d > 1: weights copied except two sets, 1/d of the random symbols and of
    // the resets under load, every step-th reset offset
    task automatic suite(input int d, input int step);
        int n0, n1;
        bit brief;
        brief = d > 1;
        reset();
        load(0, 0, NSET-1, 0, !brief);
        load(1, 0, NSET-1, 0, !brief);
        if (brief) begin load(0, 0, 0, 0); load(1, NSET-1, NSET-1, 0); end
        // latency and rate: one symbol without gaps
        for (int i = 0; i < 2; i++) begin
            timing = 1; n_nrdy = 0;
            beats(((ODEPTH >= 8*NPAN) ? 40 : 1)*NPAN, i, 3, 18, 1, 1, 1);
            drain("timing");
            timing = 0;
            checks++;
            if (n_nrdy != 0) err("input was stalled at the full rate");
        end
        // random traffic at several stall levels, with weight updates of the idle bank
        random_symbols(40/d, 12);
        drain("random, free running");
        p_gap = 40; p_wr = 60; random_symbols(40/d, 6);
        p_gap = 0; p_ostall = 60; p_rstall = 60; random_symbols(40/d, 8);
        p_gap = 20; p_ostall = 30; p_rstall = 95; random_symbols(25/d, 8);
        p_gap = 80; p_ostall = 0; p_rstall = 0; random_symbols(30/d, 3);
        beats(NPAN, 0, 1, 18, 1, 0, 1);
        drain("random, stalls");
        p_gap = 0; p_wr = 0; @(negedge clk); wr_en = 0;
        // a weight written together with the first beat of a symbol, idle pipeline
        for (int i = 0; i < 6; i++) begin
            fork
                beats(NPAN, 0, 1, 16, 1, 0, 0);
                begin
                    @(negedge clk);
                    wr_en = 1; wr_set = 0; wr_beam = i; wr_ant = (i % 2) ? i/2 : NA - 1 - i/2; wr_data = $urandom;
                    @(negedge clk) wr_en = 0;
                end
            join
            drain("weight with first beat");
        end
        // more vectors than traffic weight sets; bundle 0 = 64
        beats((TS + 6)*NPAN, 1, 1, 17, 1, 0, 0);
        if (!brief) beats(130*NPAN, 0, 0, 17, 0, 0, 1);
        // windows without measurements, zero powers, equal powers
        beats(2*NPAN, 0, 1, 17, 0, 1, 1);
        beats(NPAN, 0, 1, 17, 0, 0, 1);
        xmode = 3; beats(3*NPAN, 0, 1, 0, 1, NGRP-1, 1);
        drain("empty windows");
        load(0, TS, NSET-1, 3, !brief);
        xmode = 4; beats(5*NPAN, 0, 1, 12, 1, 0, 0); beats(3*NPAN, 0, 1, 12, 1, NGRP-1, 1);
        drain("equal powers");
        // blocked beam output: input stops, nothing is lost
        xmode = 0; p_ostall = 100;
        fork
            beats(IDEPTH + ODEPTH + 8*NPAN, 1, 2, 18, 1, 1, 1);
            begin
                repeat (8*(IDEPTH + ODEPTH) + 200) @(posedge clk);
                checks++;
                if (in_ready) err("input still open behind a blocked output");
                p_ostall = 0;
            end
        join
        drain("blocked output");
        // blocked report: one window is reported, one waits, the third may not start
        p_rstall = 100;
        repeat (4) @(posedge clk);
        n0 = n_out;
        n1 = n_win;
        fork
            for (int i = 0; i < 4; i++) beats(NPAN, 0, 1, 18, 1, i % NGRP, 1);
            begin
                repeat (40*NPAN + 300) @(posedge clk);
                checks++;
                if (n_out != n0 + 2*NPAN) err($sformatf("%0d beats behind a blocked report", n_out - n0));
                p_rstall = 0;
            end
        join
        drain("blocked report");
        checks++;
        if (n_win != n1 + 4) err("windows");
        // extreme operands, partly cancelling, at the shifts around the largest sum
        load(0, 0, 3, 1, !brief);   load(0, TS, TS + NPAN - 2, 2, !brief);
        load(1, 0, 3, 2, !brief);   load(1, TS, TS + NPAN - 2, 1, !brief);
        for (int m = 1; m <= 2; m++) for (int k = 0; k < 2; k++) for (int s = 14 + KW; s <= 18 + KW; s++) begin
            xmode = m;
            beats(4*NPAN, k, 1, s, 1, 0, 1);
        end
        drain("extreme operands");
        // largest sums: real and imaginary part, both signs
        load(0, 0, 3, 5, !brief);   load(0, TS, TS + NPAN - 2, 5, !brief);
        xmode = 1;
        for (int s = 14 + KW; s <= 18 + KW; s++) beats(4*NPAN, 0, 1, s, 1, 0, 1);
        drain("full scale");
        load(0, 0, NSET-1, 0, !brief); load(1, 0, 3, 0, !brief);
        for (int i = 0; i < 25/d; i++) begin
            p_ostall = (i % 3) * 40; p_rstall = (i % 2) * 50; p_gap = (i % 4) * 10;
            reset_under_load(1 + $urandom % (40*NPAN));
        end
        reset_sweep(step);
        check_range();
        $display("env %0d: PA=%0d NPAN=%0d NB=%0d NSET=%0d NGRP=%0d: %0d checks %0d errors; %0d vectors %0d windows (%0d empty, %0d tied) %0d saturated %0d exact beams, %0d at last set, %0d live weight writes",
                 ID, PA, NPAN, NB, NSET, NGRP, checks, errors, n_vec, n_win, n_empty, n_tie, n_sat, n_exact, n_tsmax, n_wr);
        if (n_empty < 2 || n_tie < 1 || n_sat < 50 || n_exact < 50 || n_tsmax < 5 || n_wr < 100) err("coverage");
    endtask
endmodule


module tb_mimo_bf;
    logic clk = 0;
    always #5 clk = ~clk;

    // only the size under test is clocked
    logic [5:1] on = '0;
    wire clk1 = clk && on[1], clk2 = clk && on[2], clk3 = clk && on[3], clk4 = clk && on[4], clk5 = clk && on[5];
    bf_env #(.ID(1), .PA(2), .NPAN(4), .NB(4),  .NSET(64),  .NGRP(4),  .IDEPTH(16),  .ODEPTH(32))  e1 (.clk(clk1));
    bf_env #(.ID(2), .PA(1), .NPAN(4), .NB(8),  .NSET(16),  .NGRP(2),  .IDEPTH(8),   .ODEPTH(8))   e2 (.clk(clk2));
    bf_env #(.ID(3), .PA(4), .NPAN(8), .NB(8),  .NSET(128), .NGRP(8),  .IDEPTH(64),  .ODEPTH(64))  e3 (.clk(clk3));
    bf_env #(.ID(4), .PA(1), .NPAN(4), .NB(4),  .NSET(8),   .NGRP(2),  .IDEPTH(16),  .ODEPTH(64))  e4 (.clk(clk4));
    bf_env #(.ID(5), .PA(8), .NPAN(8), .NB(16), .NSET(512), .NGRP(32), .IDEPTH(512), .ODEPTH(512)) e5 (.clk(clk5));

    logic [31:0]  sw [0:10239];
    logic [167:0] sx [0:575];
    logic [67:0]  sy [0:575];
    logic [59:0]  sp [0:128];
    int           total = 0, bad = 0, ny = 0, np = 0;
    bit           extended;
    bit           scene = 0;
    // scene outputs against the Python results, next to the comparison with the model in bf_env
    always @(posedge clk5) if (scene) begin
        if (e5.out_valid && e5.out_ready) begin
            if (ny > 575 || {1'b0, e5.out_last, e5.out_ovf[1], e5.out_data[63:32], e5.out_ovf[0], e5.out_data[31:0]} !== sy[ny]) begin
                bad++;
                if (bad < 10) $display("scene: output beat %0d wrong", ny);
            end
            ny++;
        end
        if (e5.rpt_valid && e5.rpt_ready) begin
            if (np > 128 || e5.rpt_power !== sp[np][47:0] || e5.rpt_last !== (np == 128)
                || e5.rpt_beam !== (np == 128 ? sp[np][59:48] : 12'(31*128 + np))) begin
                bad++;
                if (bad < 10) $display("scene: report word %0d wrong", np);
            end
            np++;
        end
    end

    task automatic scene_test();
        bit ok;
        int set, w;
        $readmemh("scene_w.hex", sw);
        $readmemh("scene_x.hex", sx);
        $readmemh("scene_y.hex", sy);
        $readmemh("scene_p.hex", sp);
        e5.reset();
        // sets 0..2 of the traffic beams and 505..511 of the sweep; in the default run the last and a part of the first go through the port
        if (!extended) begin
            for (int i = 0; i < 9216; i++) if (i >= 1024 || i % 7 != 0) begin
                set = i / 1024;
                e5.wm[(512 + (set < 3 ? set : 502 + set))*1024 + i % 1024] = sw[i];
            end
            e5.copy_weights();
        end
        for (int i = 0; i < 10240; i++) begin
            set = i / 1024;
            if (extended || (set == 0 && i % 7 == 0) || set == 9) begin
                @(negedge clk5);
                e5.wr_en = 1; e5.wr_set = 512 + (set < 3 ? set : 502 + set);
                e5.wr_beam = (i / 64) % 16; e5.wr_ant = i % 64; e5.wr_data = sw[i];
            end
        end
        @(negedge clk5) e5.wr_en = 0;
        scene = 1;
        e5.timing = 1;
        for (int i = 0; i < 576; i++) begin
            @(negedge clk5);
            e5.in_valid = 1; e5.in_data = sx[i]; e5.in_last = (i % 288 == 287);
            e5.in_bank = 1; e5.in_bundle = 12; e5.in_shift = 15; e5.in_meas = 1; e5.in_group = 31;
            e5.in_wlast = (i >= 288);
            ok = 0;
            w  = 0;
            while (!ok) begin
                @(posedge clk5);
                ok = e5.in_ready;
                w++;
                if (w > e5.limit) e5.hang("input stuck in the scene");
            end
        end
        @(negedge clk5) e5.in_valid = 0;
        e5.drain("scene");
        e5.timing = 0;
        scene = 0;
        total += ny + np;
        if (ny != 576 || np != 129) begin bad++; $display("scene: %0d beats %0d report words", ny, np); end
        if (e5.n_nrdy != 0) begin bad++; $display("scene: input stalled"); end
        $display("scene: %0d beats, %0d report words, %0d errors, strongest beam %0d", ny, np, bad, sp[128][59:48]);
    endtask

    task automatic default_random();
        for (int i = 0; i < 1024*1024; i++) e5.wm[i] = $urandom;
        e5.copy_weights();
        // every traffic set of both banks, more vectors than sets
        e5.beats(295*8, 0, 1, 21, 1, 0, 0);
        e5.beats(295*8, 1, 1, 21, 1, 31, 1);
        // every sweep group of both banks, stalls
        e5.p_gap = 10; e5.p_ostall = 20; e5.p_rstall = 10;
        for (int g = 0; g < 32; g++) e5.beats(8*(1 + g % 3), g, 2, 18 + g % 6, 1, g, g % 16 == 15);
        for (int g = 0; g < 32; g++) e5.beats(8*(1 + g % 2), g + 1, 2, 18 + g % 6, 1, g, g == 31);
        e5.drain("default size, all weight sets");
        // extreme operands
        e5.p_gap = 0; e5.p_ostall = 0; e5.p_rstall = 0;
        for (int i = 0; i < 1024*1024; i++)
            e5.wm[i] = i >= 512*1024 ? 32'h8000_8000 : i % 2 ? 32'h7fff_8000 : 32'h8000_7fff;
        e5.copy_weights();
        for (int m = 1; m <= 2; m++) for (int k = 0; k < 2; k++) for (int s = 20; s <= 24; s++) begin
            e5.xmode = m;
            e5.beats(8, k, 1, s, 1, 3, s == 24);
        end
        e5.drain("default size, extreme operands");
        // largest sums: real and imaginary part, both signs
        for (int i = 0; i < 1024*1024; i++) e5.wm[i] = e5.full_scale((i/1024) + (i/64) % 16);
        e5.copy_weights();
        e5.xmode = 1;
        for (int s = 20; s <= 24; s++) e5.beats(4*8, s, 1, s, 1, 3, s == 24);
        e5.drain("default size, full scale");
        e5.check_range();
        e5.reset_under_load(333);
        $display("env 5 (default size): %0d checks %0d errors, %0d vectors %0d windows", e5.checks, e5.errors, e5.n_vec, e5.n_win);
    endtask

    // the short form: the last traffic sets and their limit, both FIFOs filled, weight writes in service, some sweep groups
    task automatic default_brief();
        for (int i = 0; i < 1024*1024; i++) e5.wm[i] = $urandom;
        e5.copy_weights();
        // behind a blocked output 512 beats collect in each FIFO, while the bank that is not used gets new weights through the port.
        // One antenna at a time has a signal. After the first vector of the symbol the vectors up to set 279 are skipped
        e5.p_wr = 90; e5.xmode = 5;
        fork
            e5.beats(134*8, 0, 1, 14, 0, 0, 0);
            begin
                do @(posedge clk5); while (!(e5.m_vec == 1 && e5.m_beat == 0));
                e5.p_gap = 100;
                e5.flush("default size, before the jump of the set number");
                @(negedge clk5);
                e5.dut.tset = 280; e5.m_vec = 280;
                e5.p_ostall = 100;
                @(negedge clk5);
                e5.p_gap = 0;
                repeat (1100) @(posedge clk5);
                e5.checks++;
                if (e5.in_ready || e5.eo.size() < 1024) e5.err("default size: FIFOs not filled behind a blocked output");
                e5.p_ostall = 0;
            end
        join
        e5.p_wr = 0; @(negedge clk5); e5.wr_en = 0;
        e5.drain("default size, FIFOs");
        // the bank written in service, sweep groups with each bit of the number
        e5.xmode = 0; e5.p_ostall = 20; e5.p_rstall = 10;
        e5.beats(4*8, 1, 1, 21, 1, 0, 0);
        for (int i = 0; i < 6; i++) e5.beats(8, i, 1, 20 + i % 3, 1, (i < 5) ? 1 << i : 31, i == 5);
        e5.drain("default size, sweep groups");
        // largest sums: real and imaginary part, both signs
        e5.p_ostall = 0; e5.p_rstall = 0;
        for (int k = 0; k < 2; k++) for (int i = 0; i < 1024*8; i++)
            e5.wm[(512*k + ((i < 1024) ? 0 : 308 + i/1024))*1024 + i % 1024] = e5.full_scale(i/1024 + (i/64) % 16);
        e5.copy_weights();
        e5.xmode = 1;
        for (int s = 20; s <= 24; s++) e5.beats(8, s, 1, s, 1, 3, s == 24);
        e5.drain("default size, full scale");
        e5.check_range();
        // reset under load, then a window with two groups
        fork
            e5.random_symbols(1000, 6);
            begin
                repeat (150) @(posedge clk5);
                @(negedge clk5);
                e5.abort = 1; e5.rst = 1;
            end
        join
        @(negedge clk5);
        e5.abort = 0; e5.rst = 0; e5.xmode = 0;
        e5.beats(8, 1, 1, 20, 1, 2, 0);
        e5.beats(8, 0, 1, 20, 1, 9, 1);
        e5.drain("default size, after reset");
        $display("env 5 (default size): %0d checks %0d errors, %0d vectors %0d windows, %0d at last set, %0d live weight writes",
                 e5.checks, e5.errors, e5.n_vec, e5.n_win, e5.n_tsmax, e5.n_wr);
        if (e5.n_wr < 300 || e5.n_tsmax < 5) e5.err("coverage");
    endtask

    // 2^17 - 1 vectors at the largest power per vector; in the default run all but 48 of them are added to the stored sums
    task automatic long_sum();
        e4.reset();
        e4.load(0, 0, 7, 4);
        e4.xmode = 1;
        if (extended) e4.beats(4*131071, 0, 0, 0, 1, 1, 1);
        else begin
            e4.beats(4*24, 0, 0, 0, 1, 1, 0);
            e4.flush("long power sum, before the jump");
            e4.raise_power(1, 64'sd131023 <<< 31);
            e4.beats(4*24, 0, 0, 0, 1, 1, 1);
        end
        e4.drain("long power sum");
        $display("long sum: %0d checks %0d errors, largest %h", e4.checks, e4.errors, e4.maxp);
        if (e4.maxp != 48'hffff_8000_0000) begin bad++; $display("long sum: not at the limit"); end
    endtask

    initial begin
        extended = $test$plusargs("extended");
        on = 5'b00001; e1.suite(1, 1);
        on = 5'b00010; e2.suite(1, extended ? 1 : 9);
        on = 5'b00100; e3.suite(extended ? 1 : 10, extended ? 1 : 59);
        on = 5'b01000; e4.suite(1, 1);
        long_sum();
        on = 5'b10000;
        if (!extended) e5.limit = 4000;                         // the short form has at most 1100 blocked clocks and 903 report words
        scene_test();
        if (extended) default_random(); else default_brief();
        total += e1.checks + e2.checks + e3.checks + e4.checks + e5.checks;
        bad   += e1.errors + e2.errors + e3.errors + e4.errors + e5.errors;
        if (bad == 0 && total > 1000) $display("PASS (%0d checks)", total);
        else $display("FAIL: %0d errors in %0d checks", bad, total);
        $finish;
    end
    initial begin
        #(64'd25_000_000);              // the run takes about 10 ms
        $display("FAIL: timeout");
        $finish;
    end
endmodule
