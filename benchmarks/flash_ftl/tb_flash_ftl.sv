`timescale 1ns/1ps
// Self-checking bench of flash_ftl. Each ftl_env holds the engine, a model of the flash channels that stores what was programmed and
// enforces the rules of NAND flash, and a model of what the host must see. Prints PASS only if every check in every size passed.
module ftl_env #(
    parameter int ID = 1, CH = 2, BLK = 16, PG = 8, LPNS = 160, T = 8, TW = 4, EW = 16, GC_LO = 2, RSV = 1, WL_TH = 4
) (input logic tclk);
    localparam int CHW = $clog2(CH), BW = $clog2(BLK), PW = $clog2(PG), LW = $clog2(LPNS), SW = $clog2(T);
    localparam int IW = (LW > EW) ? LW : EW, NB = CH*BLK, NP = CH*BLK*PG, NT = 1 << TW, EMAX = (1 << EW) - 1;
    localparam int QD = 4;

    logic on = 0;
    wire  clk = tclk && on;
    logic rst = 1;
    logic h_valid = 0, h_ready, hc_valid, hc_ready = 0;
    logic [1:0] h_op = 0;
    logic [LW-1:0] h_lpn = 0;
    logic [TW-1:0] h_tag = 0, hc_tag, fc_tag;
    logic [2:0] hc_status, fc_op;
    logic [CH-1:0] fl_ready = 0;
    logic fc_valid, fc_ctl, fr_valid = 0, fr_ctl = 0, fr_fail = 0;
    logic [CHW-1:0] fc_ch, fr_ch = 0;
    logic [BW-1:0] fc_blk;
    logic [PW-1:0] fc_page;
    logic [IW-1:0] fc_info;
    logic [SW-1:0] fc_slot, fr_slot = 0;
    logic [EW-1:0] fr_ec = 0;
    logic cfg_valid = 0, cfg_ready, cfg_we = 0, cfg_rvalid;
    logic [15:0] cfg_addr = 0;
    logic [31:0] cfg_wdata = 0, cfg_rdata;

    flash_ftl #(.CH(CH), .BLK(BLK), .PG(PG), .LPNS(LPNS), .T(T), .TW(TW), .EW(EW), .GC_LO(GC_LO), .RSV(RSV), .WL_TH(WL_TH)) dut (.*);

    int  checks = 0, errs = 0;
    longint now = 0;
    task automatic err(input string s, input longint a = 0, input longint b = 0);
        errs++;
        if (errs <= 20) $display("env %0d @%0t ERROR %s (%0d, %0d)", ID, $time, s, a, b);
        if (errs == 200) begin $display("FAIL (too many errors)"); $finish; end
    endtask
    `define CHK(c, s, a, b) begin checks++; if (!(c)) err(s, a, b); end

    // ---------------------------------------------------------------- what the host must see
    int       r_st  [0:LPNS-1];                    // 0 nothing, 1 data, 2 lost
    int       r_ver [0:LPNS-1];
    int       loc   [0:LPNS-1];                    // physical page of the valid data, -1: none
    int       lw    [0:LPNS-1];                    // writes and trims at work
    longint   lostt [0:LPNS-1];
    int       t_op [0:NT-1], t_lpn [0:NT-1], t_ver [0:NT-1], t_ppn [0:NT-1], t_rd [0:NT-1], t_rver [0:NT-1];
    longint   t_acc [0:NT-1];
    bit       t_busy [0:NT-1];
    int       n_out = 0, ver = 1;
    int       wlc [0:CH-1];                        // static levelling runs
    int       cv [0:NB-1];                         // valid pages per block
    bit       gone [0:CH-1];                       // channel has given up

    task automatic setloc(input int l, input int p);
        if (loc[l] >= 0) cv[loc[l] / PG]--;
        loc[l] = p;
        if (p >= 0) cv[p / PG]++;
    endtask

    // ---------------------------------------------------------------- flash
    int  n_lpn [0:NP-1], n_ver [0:NP-1];
    int  wptr  [0:NB-1];                           // next page to program, PG + 1: not erased
    bit  mark  [0:NB-1], bfail [0:NB-1];           // marked bad; a program or erase failed
    int  fec   [0:NB-1];
    int  b_lpn [0:CH-1], b_ver [0:CH-1], b_src [0:CH-1];
    bit  b_v   [0:CH-1];
    int  qn [0:CH-1], tmr [0:CH-1], lastc [0:CH-1];
    logic [63:0] fq [0:CH*QD-1];                   // {op, blk, page, info, ctl, slot, tag}
    int  pf_prog = 0, pf_erase = 0, pf_read = 0;   // per 10000
    int  ef_free = 0;                              // erases fail only in channels with at least this many free blocks
    int  lat = 3, dep = 2, rgap = 0;               // latency spread, commands held per channel, percent of clocks without ready
    int  hstall = 0, hgap = 0;
    int  rot = 0, lastf = 0;
    bit  freeze = 0;                               // no answers
    int  hp [0:CH-1];                              // host pages programmed per channel since the reset
    // counts since the reset, and over the run
    int  c_host, c_move, c_erase, c_mark;
    int  k_read = 0, k_un = 0, k_lost = 0, k_ref = 0, k_range = 0, k_trim = 0, k_wr = 0, k_pfh = 0, k_pfg = 0, k_ef = 0, k_glost = 0, k_race = 0, k_stale = 0,
         k_wl = 0, k_ret = 0, k_few = 0, k_none = 0, k_rst = 0, k_same = 0, k_dead = 0, k_move = 0, k_erase = 0, k_window = 0, k_live = 0, k_early = 0, k_rscan = 0, k_ropen = 0, k_rgc = 0, k_wake = 0;

    function automatic int rnd(input int n); rnd = int'($urandom % n); endfunction

    // host write that has programmed page p and is not answered yet; the engine may already move the page on
    function automatic int pend_tag(input int p);
        pend_tag = -1;
        for (int i = 0; i < NT; i++) if (t_busy[i] && t_op[i] == 1 && t_ppn[i] == p) pend_tag = i;
    endfunction

    function automatic int n_fr(input int c);
        n_fr = 0;
        for (int b = c*BLK; b < (c+1)*BLK; b++) if (x_st[b] == 0) n_fr++;
    endfunction
    // a write that has programmed its page, or a trim, is at work on page l: the engine may have replaced the old data already
    function automatic bit replaced(input int l);
        replaced = 0;
        for (int i = 0; i < NT; i++) if (t_busy[i] && t_lpn[i] == l && (t_op[i] > 1 || (t_op[i] == 1 && t_ppn[i] != -1))) replaced = 1;
    endfunction

    task automatic flash_exec(input int c, input logic [63:0] w);
        int op, b, p, info, tag, pp, bb, l;
        bit ctl, f;
        op = w[63:61]; b = w[60:46]; p = w[45:36]; info = w[35:16]; ctl = w[15]; tag = w[7:0];
        bb = c*BLK + b; pp = bb*PG + p;
        f  = 0;
        case (op)
            0: begin                                // READ
                `CHK(wptr[bb] <= PG && p < wptr[bb], "read of a page that is not programmed", pp, wptr[bb])
                `CHK(!mark[bb], "read of a block marked bad", pp, 0)
                f = rnd(10000) < pf_read;
                l = n_lpn[pp];
                if (ctl) begin
                    b_v[c] = !f; b_lpn[c] = l; b_ver[c] = n_ver[pp]; b_src[c] = pp;
                    if (f && l >= 0 && loc[l] == pp) begin
                        setloc(l, -1); r_st[l] = 2; lostt[l] = now; k_glost++;
                    end else if (f && pend_tag(pp) >= 0) begin
                        t_ppn[pend_tag(pp)] = -2; k_early++;
                    end
                end else begin
                    `CHK(t_busy[tag] && t_op[tag] == 0 && l == t_lpn[tag], "read: wrong page", l, t_lpn[tag])
                    t_rd[tag] = f ? 2 : 1; t_rver[tag] = n_ver[pp];
                end
            end
            1: begin                                // PROGRAM
                `CHK(!mark[bb] && !(bfail[bb] && ctl), "program in a bad block", bb, 0)
                `CHK(wptr[bb] == p, "program out of order or without erase", p, wptr[bb])
                f = rnd(10000) < pf_prog;
                wptr[bb] = p + 1;
                if (ctl) begin
                    `CHK(b_v[c] && info == b_lpn[c], "relocation without data or with a wrong logical page", info, b_lpn[c])
                    n_lpn[pp] = f ? -1 : b_lpn[c]; n_ver[pp] = b_ver[c];
                    if (f) k_pfg++;
                    else if (loc[b_lpn[c]] == b_src[c]) setloc(b_lpn[c], pp);
                    else begin
                        l = pend_tag(b_src[c]);
                        if (l >= 0) begin t_ppn[l] = pp; k_early++; end
                        else k_race++;              // written or trimmed by the host in the meantime
                    end
                end else begin
                    `CHK(t_busy[tag] && t_op[tag] == 1 && info == t_lpn[tag], "program: wrong page", info, t_lpn[tag])
                    n_lpn[pp] = f ? -1 : t_lpn[tag]; n_ver[pp] = t_ver[tag]; t_ppn[tag] = f ? -1 : pp;
                    if (f) k_pfh++;
                end
                if (f) bfail[bb] = 1;
            end
            2: begin                                // ERASE
                `CHK(!mark[bb] && !bfail[bb], "erase of a bad block", bb, 0)
                `CHK(info == ((fec[bb] == EMAX) ? EMAX : fec[bb] + 1), "erase count", info, fec[bb])
                for (int i = 0; i < PG; i++) begin
                    l = n_lpn[bb*PG + i];
                    if (l >= 0 && loc[l] == bb*PG + i) begin
                        if (replaced(l)) k_stale++;  // the answer to the host is still under way
                        else err("erase of valid data", l, bb*PG + i);
                    end
                    n_lpn[bb*PG + i] = -1;
                end
                checks++;
                f = rnd(10000) < pf_erase && n_fr(c) >= ef_free;
                fec[bb]  = info;
                wptr[bb] = f ? PG + 1 : 0;
                if (f) begin bfail[bb] = 1; k_ef++; end
            end
            3: f = mark[bb];                        // CHECK
            4: begin                                // MARK
                `CHK(bfail[bb] && !mark[bb], "mark of a good block", bb, 0)
                for (int i = 0; i < PG; i++) begin
                    l = n_lpn[bb*PG + i];
                    if (l >= 0 && loc[l] == bb*PG + i && !replaced(l)) err("valid data in a block marked bad", l, bb);
                end
                mark[bb] = 1;
            end
            default: err("flash operation", op, 0);
        endcase
        fr_valid <= 1; fr_ch <= CHW'(c); fr_ctl <= ctl; fr_slot <= w[8 +: SW]; fr_fail <= f;
        fr_ec    <= (op == 3) ? EW'(fec[bb]) : EW'($urandom);
        if (op != 3 && !ctl && op > 1) err("host slot with an own operation", op, 0);
    endtask

    logic        p_hv = 0;                          // answer port in the clock before
    logic [TW+2:0] p_h = 0;
    always @(posedge clk) begin
        now++;
        fr_valid <= 0; fr_fail <= $urandom; fr_ctl <= $urandom; fr_slot <= $urandom; fr_ch <= $urandom;
        if (rst) begin
            for (int c = 0; c < CH; c++) begin qn[c] = 0; tmr[c] = 0; b_v[c] = 0; lastc[c] = -10; end
            for (int l = 0; l < LPNS; l++) begin r_st[l] = 0; loc[l] = -1; lw[l] = 0; end
            for (int i = 0; i < NT; i++) t_busy[i] = 0;
            for (int b = 0; b < NB; b++) begin cv[b] = 0; bfail[b] = mark[b]; end
            for (int c = 0; c < CH; c++) begin wlc[c] = 0; hp[c] = 0; gone[c] = 0; end
            n_out = 0; c_host = 0; c_move = 0; c_erase = 0; c_mark = 0; p_hv = 0;
            fl_ready <= '0;
        end else begin
            int c, d, g;
            // commands
            if (fc_valid) begin
                c = int'(fc_ch);
                `CHK(fl_ready[c], "command without fl_ready", c, 0)
                `CHK(now - lastc[c] >= 3, "commands too close", c, now - lastc[c])
                lastc[c] = int'(now);
                fq[c*QD + qn[c]] = {fc_op, 15'(fc_blk), 10'(fc_page), 20'(fc_info), fc_ctl, 7'(fc_slot), 8'(fc_tag)};
                if (qn[c] == 0) tmr[c] = rnd(lat);
                qn[c]++;
                lastf = int'(now);
                case (fc_op)
                    1: if (fc_ctl) begin c_move++; k_move++; end else begin c_host++; hp[c]++; end
                    2: begin c_erase++; k_erase++; end
                    4: c_mark++;
                    default: ;
                endcase
            end
            // one answer per clock
            g = -1;
            for (int i = 0; i < CH; i++) begin
                d = (rot + i) % CH;
                if (qn[d] > 0 && !(fc_valid && int'(fc_ch) == d && qn[d] == 1)) begin
                    if (tmr[d] > 0) tmr[d]--;
                    else if (g < 0) g = d;
                end
            end
            if (g >= 0 && !freeze) begin
                flash_exec(g, fq[g*QD]);
                for (int i = 1; i < QD; i++) fq[g*QD + i - 1] = fq[g*QD + i];
                qn[g]--;
                tmr[g] = rnd(lat);
                rot = (g + 1) % CH;
            end
            for (int i = 0; i < CH; i++)
                if (!fl_ready[i] || (fc_valid && int'(fc_ch) == i)) fl_ready[i] <= qn[i] < dep && rnd(100) >= rgap;

            // host port
            if (h_valid && h_ready) begin
                int t;
                t = int'(h_tag);
                t_busy[t] = 1; t_op[t] = int'(h_op); t_lpn[t] = int'(h_lpn); t_rd[t] = 0; t_ppn[t] = -1; t_acc[t] = now;
                if (int'(h_lpn) < LPNS && h_op != 0) begin
                    if (lw[h_lpn] > 0) k_same++;
                    lw[h_lpn]++;
                end
                if (h_op == 1) t_ver[t] = ver++;
                n_out++;
            end
            if (p_hv) `CHK(hc_valid && {hc_tag, hc_status} == p_h, "answer not held", hc_valid, 0)
            p_hv = hc_valid && !hc_ready;
            p_h  = {hc_tag, hc_status};
            if (hc_valid && hc_ready) answer(int'(hc_tag), int'(hc_status));
        end
    end

    task automatic answer(input int t, input int s);
        int l;
        `CHK(t_busy[t], "answer without a command", t, s)
        l = t_lpn[t];
        t_busy[t] = 0;
        n_out--;
        if (l >= LPNS) begin `CHK(s == 4, "status out of range", l, s) k_range++; end
        else if (t_op[t] == 0) begin
            case (s)
                0: begin
                    if (r_st[l] == 2 && t_rd[t] == 1 && t_acc[t] <= lostt[l] + 200) begin checks++; k_window++; end
                    else `CHK(t_rd[t] == 1 && r_st[l] == 1 && t_rver[t] == r_ver[l], "read data", l, t_rver[t])
                    k_read++;
                end
                1: begin `CHK(r_st[l] == 0, "written page reported empty", l, r_st[l]) k_un++; end
                2: begin `CHK(t_rd[t] == 2 || (r_st[l] == 2 && t_rd[t] == 0), "data reported lost", l, r_st[l]) k_lost++; end
                default: err("status of a read", l, s);
            endcase
        end else if (t_op[t] == 1) begin
            lw[l]--;
            if (s == 0) begin
                `CHK(t_ppn[t] != -1, "write answered without a program", l, 0)
                if (t_ppn[t] == -2) begin setloc(l, -1); r_st[l] = 2; lostt[l] = now; end    // lost in a move before the answer
                else begin setloc(l, t_ppn[t]); r_st[l] = 1; end
                r_ver[l] = t_ver[t]; k_wr++;
            end else begin
                `CHK(s == 3, "status of a write", l, s)
                k_ref++;
            end
        end else begin
            lw[l]--;
            `CHK(s == 0, "status of a trim", l, s)
            setloc(l, -1); r_st[l] = 0; k_trim++;
        end
    endtask
    always @(negedge clk) hc_ready <= rnd(100) >= hstall;

    // ---------------------------------------------------------------- choice of blocks, worked out again from the block table
    // (the table itself is compared with the flash model through the register port, task dump)
    for (genvar c = 0; c < CH; c++) begin : g_pol
        int  ps = 0, m0 = 0;
        bit  wlm = 0;
        always @(posedge clk) begin
            int s;
            s = int'(dut.g_unit[c].u.st);
            if (rst) begin ps = 0; wlm = 0; end
            else begin
                if (s == 4 && ps != 4) begin        // scan starts: fewest valid pages of a closed block now
                    m0 = PG;
                    for (int b = 0; b < BLK; b++)
                        if (dut.g_unit[c].u.info[b][EW+PW+2 -: 2] == 2 && !dut.g_unit[c].u.info[b][EW+PW] && int'(dut.g_unit[c].u.cnt[b]) < m0)
                            m0 = int'(dut.g_unit[c].u.cnt[b]);
                end
                if (ps == 5) policy(c, s, m0, wlm);
                if (s == 24 && ps != 24) begin k_dead++; gone[c] = 1; `CHK(dut.g_unit[c].u.n_free == 0, "channel given up with free blocks", c, 0) end
                ps = s;
            end
        end
    end
    logic [BW-1:0] w_a [0:CH-1], w_v [0:CH-1];
    logic [1:0]    w_job [0:CH-1];
    logic [4:0]    w_st [0:CH-1];
    wire [CH-1:0] victim_read;
    for (genvar c = 0; c < CH; c++) begin : g_tap
        assign victim_read[c] = dut.g_unit[c].u.s_go && dut.g_unit[c].u.job == dut.g_unit[c].u.J_GC;
        assign w_a[c] = dut.g_unit[c].u.a_blk;
        assign w_v[c] = dut.g_unit[c].u.v_blk;
        assign w_job[c] = dut.g_unit[c].u.job;
        assign w_st[c] = dut.g_unit[c].u.st;
    end
    // copy of the block table, kept from its write port
    int  x_st [0:NB-1], x_ec [0:NB-1], x_cnt [0:NB-1], x_chg [0:NB-1];         // x_chg: changes of x_cnt
    initial for (int b = 0; b < NB; b++) x_chg[b] = 0;
    bit  x_ret [0:NB-1];
    for (genvar c = 0; c < CH; c++) begin : g_copy
        always @(posedge clk) if (!rst) begin
            if (dut.g_unit[c].u.st == 1) x_cnt[c*BLK + int'(dut.g_unit[c].u.i_wa)] <= 0;
            if (dut.g_unit[c].u.e1) begin
                x_cnt[c*BLK + int'(dut.g_unit[c].u.e1_blk)] <= x_cnt[c*BLK + int'(dut.g_unit[c].u.e1_blk)] + (dut.g_unit[c].u.e1_inc ? 1 : -1);
                x_chg[c*BLK + int'(dut.g_unit[c].u.e1_blk)] <= x_chg[c*BLK + int'(dut.g_unit[c].u.e1_blk)] + 1;
            end
            if (dut.g_unit[c].u.i_we) begin
                x_st [c*BLK + int'(dut.g_unit[c].u.i_wa)] <= int'(dut.g_unit[c].u.i_wd[EW+PW+2 -: 2]);
                x_ret[c*BLK + int'(dut.g_unit[c].u.i_wa)] <= dut.g_unit[c].u.i_wd[EW+PW];
                x_ec [c*BLK + int'(dut.g_unit[c].u.i_wa)] <= int'(dut.g_unit[c].u.i_wd[EW-1:0]);
            end
        end
    end
    task automatic policy(input int c, input int s, input int m0, inout bit wlm);
        int lo, hi, cold, mx, nf, nr, nc, v, a, th, m1;
        bit wl;
        lo = 1 << 30; hi = -1; cold = 1 << 30; mx = 0; nf = 0; nr = 0; nc = 0;
        for (int b = c*BLK; b < (c+1)*BLK; b++) begin
            if (x_st[b] == 0) begin nf++; if (x_ec[b] < lo) lo = x_ec[b]; if (x_ec[b] > hi) hi = x_ec[b]; end
            if (x_st[b] == 2) begin if (x_ret[b]) nr++; else begin nc++; if (x_ec[b] < cold) cold = x_ec[b]; end end
            if (x_st[b] != 3 && x_ec[b] > mx) mx = x_ec[b];
        end
        a  = c*BLK + int'(w_a[c]);
        v  = c*BLK + int'(w_v[c]);
        th = int'(dut.wl_th);
        case (int'(w_job[c]))
            0: begin
                `CHK(x_st[a] == 0 && x_ec[a] == lo, "host block is not the least worn free block", a, lo)
                `CHK(nf > RSV, "host block from the reserve", nf, 0)
            end
            1: `CHK(x_st[a] == 0 && x_ec[a] == hi, "relocation block is not the most worn free block", a, hi)
            default: begin
                `CHK(nr > 0 || nf <= GC_LO, "collection without need", nf, nr)
                wl = nr == 0 && th != 0 && !wlm && nc > 0 && mx - cold > th;
                if (nr > 0) begin `CHK(x_st[v] == 2 && x_ret[v] && s == 10, "retired block not taken first", v, s) k_ret++; end
                else begin
                    if (wl) begin `CHK(x_st[v] == 2 && x_ec[v] == cold && s == 10, "coldest block not taken", v, cold) k_wl++; wlc[c]++; end
                    else if (nc == 0 || m0 == PG) begin
                        k_none++;
                        m1 = PG;                    // a page may have become invalid during the scan
                        for (int b = c*BLK; b < (c+1)*BLK; b++) if (x_st[b] == 2 && !x_ret[b] && x_cnt[b] < m1) m1 = x_cnt[b];
                        if (m1 == PG) `CHK(s == 2, "collection with nothing to gain", v, s)
                    end else begin
                        `CHK(x_st[v] == 2 && !x_ret[v] && s == 10 && int'(few(c, v)) <= m0, "not the block with the fewest valid pages", few(c, v), m0)
                        k_few++;
                    end
                    wlm = wl;
                end
            end
        endcase
    endtask
    logic [PW:0] w_few [0:CH-1];
    for (genvar c = 0; c < CH; c++) begin : g_few assign w_few[c] = dut.g_unit[c].u.cnt[dut.g_unit[c].u.v_blk]; end
    function automatic int few(input int c, input int v); few = int'(w_few[c]); endfunction

    // ---------------------------------------------------------------- stimulus, driven at the falling edge
    int  tnext = 0;
    task automatic stop(input string s);
        err(s, n_out, 0);
        $display("FAIL (stopped)");
        $finish;
        #1000;
    endtask
    task automatic send(input int op, input int l);
        while (rnd(100) < hgap) @(negedge clk);
        while (t_busy[tnext]) begin tnext = (tnext + 1) % NT; if (t_busy[tnext]) @(negedge clk); end
        h_valid = 1; h_op = 2'(op); h_lpn = LW'(l); h_tag = TW'(tnext);
        tnext = (tnext + 1) % NT;
        #1;
        for (int w = 0; !h_ready; w++) begin
            if (w == 300000) stop("command not taken");
            @(negedge clk); #1;
        end
        @(negedge clk);
        h_valid = 0; h_op = 2'($urandom); h_lpn = LW'($urandom); h_tag = TW'($urandom);
    endtask
    task automatic drain();
        longint t0;
        t0 = now;
        while (n_out > 0 && now - t0 < 300000) @(negedge clk);
        if (n_out > 0) stop("commands without an answer");
    endtask
    // no flash command for longer than two scans, counted from the last answer or command
    task automatic quiet();
        longint t0;
        drain();
        t0 = now;
        while ((now - lastf < 3*BLK + 40*CH + 20*lat + 200 || now - t0 < 3*BLK + 40*CH + 20*lat + 200) && now - t0 < 1000000) @(negedge clk);
        `CHK(now - t0 < 1000000, "never quiet", 0, 0)
    endtask
    task automatic rd(input int a, output int d);
        cfg_valid = 1; cfg_we = 0; cfg_addr = 16'(a); #1;
        while (!cfg_ready) begin @(negedge clk); #1; end
        @(negedge clk);
        cfg_valid = 0; cfg_addr = $urandom; cfg_wdata = $urandom;
        while (!cfg_rvalid) @(negedge clk);
        d = int'(cfg_rdata);
    endtask
    task automatic wr(input int a, input int d);
        cfg_valid = 1; cfg_we = 1; cfg_addr = 16'(a); cfg_wdata = d; #1;
        while (!cfg_ready) begin @(negedge clk); #1; end
        @(negedge clk);
        cfg_valid = 0; cfg_we = 0;
    endtask
    task automatic wait_ready();
        longint t0;
        t0 = now;
        while (!h_ready && now - t0 < LPNS + NB*(lat + 40) + 1000) @(negedge clk);
        `CHK(h_ready, "not ready after a reset", 0, 0)
    endtask
    // registers and block table against the models; the design has to be quiet: no block is left that should have been collected
    task automatic dump();
        int d, nf, ng, nv, op, few;
        rd(0, d); `CHK(d >> CH == 1, "ready bit", d, 0)
        rd(2, d); `CHK(d == c_host, "count of host pages", d, c_host)
        rd(3, d); `CHK(d == c_move, "count of relocated pages", d, c_move)
        rd(4, d); `CHK(d == c_erase, "count of erases", d, c_erase)
        rd(5, d); `CHK(d == c_mark, "count of marks", d, c_mark)
        for (int c = 0; c < CH; c++) begin
            nf = 0; ng = 0; nv = 0; op = 0; few = PG;
            for (int b = c*BLK; b < (c+1)*BLK; b++) begin
                rd(32768 + b, d);
                `CHK(int'(d[28:16]) == cv[b], "valid pages of a block", d[28:16], cv[b])
                `CHK(int'(d[15:0]) == fec[b], "erase count of a block", d[15:0], fec[b])
                `CHK((d[31:30] == 3) == mark[b], "bad block", b, d[31:30])
                if (d[31:30] == 0) begin nf++; `CHK(cv[b] == 0, "free block with data", b, cv[b]) end
                if (d[31:30] == 1) begin op++; `CHK(wptr[b] <= PG, "open block not erased", b, wptr[b]) end
                if (d[31:30] != 3 && !d[29]) ng++;
                `CHK(!d[29] || bfail[b], "retired block without a failure", b, 0)
                `CHK(gone[c] || bfail[b] == mark[b], "failed block not marked", b, 0)
                if (d[31:30] == 2 && cv[b] < few) few = cv[b];
                nv += cv[b];
            end
            `CHK(op <= 2, "open blocks", op, 0)
            `CHK(gone[c] || nf > GC_LO || few == PG, "collection stopped too early", nf, few)
            rd(64 + 4*c, d);     `CHK(d == nf, "free blocks", d, nf)
            rd(64 + 4*c + 1, d); `CHK(d == ng, "good blocks", d, ng)
            rd(64 + 4*c + 2, d); `CHK(d == nv, "valid pages of a channel", d, nv)
            rd(64 + 4*c + 3, d); `CHK(d[15:0] == 16'(wlc[c]), "levelling runs", d[15:0], wlc[c])
        end
    endtask
    task automatic read_all(input int step = 1);
        for (int l = 0; l < LPNS; l += step) send(0, l);
        drain();
    endtask
    // random commands; hot: percent of the writes that go to the first eighth
    task automatic traffic(input int n, input int prd, input int ptrim, input int hot);
        int k, l, o;
        for (int i = 0; i < n; i++) begin
            k = rnd(100);
            o = (k < prd) ? 0 : (k < prd + ptrim) ? 2 + rnd(2) : 1;
            l = (rnd(100) < hot) ? rnd((LPNS + 7) / 8) : rnd(LPNS);
            if (rnd(200) == 0 && LPNS < (1 << LW)) l = LPNS + rnd((1 << LW) - LPNS);
            send(o, l);
            if (rnd(10) == 0) send(rnd(3), l);
        end
        drain();
    endtask
    task automatic reset(input int n);
        rst = 1; k_rst++;
        repeat (n) @(negedge clk);
        rst = 0;
        h_valid = 0; cfg_valid = 0;
    endtask
    task automatic init(input int bad);
        for (int b = 0; b < NB; b++) begin
            mark[b] = 0; bfail[b] = 0; fec[b] = 0; wptr[b] = PG + 1;
            if (rnd(100) < bad) begin mark[b] = 1; bfail[b] = 1; end
        end
        for (int p = 0; p < NP; p++) n_lpn[p] = -1;
        for (int i = 0; i < NT; i++) t_busy[i] = 0;
        on = 1;
        @(negedge clk);
        reset(1);
        wait_ready();
    endtask
    task automatic spread(output int s);
        int lo, hi;
        s = 0;
        for (int c = 0; c < CH; c++) begin
            lo = 1 << 30; hi = 0;
            for (int b = c*BLK; b < (c+1)*BLK; b++) if (!mark[b] && !bfail[b]) begin
                if (fec[b] < lo) lo = fec[b];
                if (fec[b] > hi) hi = fec[b];
            end
            if (hi - lo > s) s = hi - lo;
        end
    endtask
    // ---------------------------------------------------------------- directed tests
    // registers, unmapped addresses, the largest numbers, one read at a time
    task automatic regs();
        int d;
        rd(1, d); `CHK(d == WL_TH, "wear threshold after a reset", d, WL_TH)
        wr(1, EMAX); rd(1, d); `CHK(d == EMAX, "wear threshold", d, EMAX)
        wr(0, 5); wr(2, 7); wr(32769, 3); wr(65, 9);
        rd(1, d); `CHK(d == EMAX, "wear threshold changed by another address", d, EMAX)
        rd(6, d); `CHK(d == 0, "address 6", d, 0)
        rd(8, d); `CHK(d == 0, "address 8", d, 0)
        rd(1 << 14, d); `CHK(d == 0, "address 4000h", d, 0)
        if (CH < 16) begin rd(64 + 4*CH, d); `CHK(d == 0, "channel that does not exist", d, 0) end
        rd(64 + 128, d); `CHK(d == 0, "address c0h", d, 0)
        // a second access held at the port while a read is at work
        wr(1, 3);
        for (int i = 0; i < 2; i++) begin
            cfg_valid = 1; cfg_we = 0; cfg_addr = (i == 0) ? 16'd1 : 16'h8001; #1;
            `CHK(cfg_ready, "register port not ready", i, 0)
            @(negedge clk);
            cfg_we = 1; cfg_addr = 1; cfg_wdata = 5 + i; d = -1; #1;
            `CHK(!cfg_ready, "register port ready during a read", i, 0)
            while (!cfg_ready) begin @(negedge clk); if (cfg_rvalid) d = int'(cfg_rdata); #1; end
            if (i == 0) `CHK(d == 3, "read overtaken by a write", d, 3)
            else        `CHK(int'(d[15:0]) == fec[1] && d[31:30] == ((mark[1]) ? 3 : 0) || d[31:30] == 1, "table read with a write behind it", d, fec[1])
            @(negedge clk);
            cfg_valid = 0; cfg_we = 0;
            rd(1, d); `CHK(d == 5 + i, "write held during a read", d, 5 + i)
        end
        wr(1, WL_TH);
    endtask
    // Hold a second read until accepted. Compare replies in request order, then
    // reset once with a valid reply and once with a table read still outstanding.
    task automatic register_reads();
        int table_word, threshold, requests, replies, stalls, d;
        init(0);
        quiet();
        // Fresh medium, no host traffic. An erased block is open and empty.
        table_word = ((wptr[1] == 0) ? (1 << 30) : 0) | fec[1];
        threshold = 7;
        wr(1, threshold);
        requests = 0; replies = 0; stalls = 0;
        cfg_valid = 1; cfg_we = 0; cfg_addr = 16'h8001;
        repeat (32) begin
            @(posedge clk);
            if (cfg_valid && cfg_ready) requests++;
            else if (cfg_valid && requests == 1) stalls++;
            @(negedge clk);
            if (cfg_rvalid) begin
                case (replies)
                    0: `CHK(cfg_rdata === table_word, "first queued register read", cfg_rdata, table_word)
                    1: `CHK(cfg_rdata === threshold, "second queued register read", cfg_rdata, threshold)
                    default: err("extra register response", replies, cfg_rdata);
                endcase
                replies++;
            end
            if (requests == 1) cfg_addr = 16'd1;
            if (requests == 2) cfg_valid = 0;
        end
        `CHK(requests == 2 && replies == 2, "register request and reply counts", requests, replies)
        `CHK(stalls > 0, "second register read never stalled", stalls, 0)

        rd(1, d);
        reset(1);
        `CHK(cfg_rvalid === 1'b0, "register reply survived reset", cfg_rvalid, 0)
        wait_ready();
        cfg_valid = 1; cfg_we = 0; cfg_addr = 16'h8001;
        @(posedge clk);
        `CHK(cfg_ready === 1'b1, "table read before reset not accepted", cfg_ready, 1)
        @(negedge clk);
        cfg_valid = 0;
        `CHK(cfg_rvalid === 1'b0, "table read already completed before reset", cfg_rvalid, 0)
        reset(1);
        repeat (16) begin
            `CHK(cfg_rvalid === 1'b0, "reply for reset-cancelled table read", cfg_rvalid, 0)
            @(negedge clk);
        end
        rd(1, d);
        `CHK(d === WL_TH, "first register read after reset", d, WL_TH)
    endtask
    // Cancel a table read at three successive clocks and immediately request a
    // different block on the same channel. Its NAND erase count survives reset.
    task automatic table_read_restart();
        int last_block, replies, word_read;
        last_block = BLK - 1;
        init(0);
        quiet();
        fec[last_block] = 19;
        reset(1);
        wait_ready();
        quiet();
        for (int delay_clocks = 0; delay_clocks < 3; delay_clocks++) begin
            rd(32768 + last_block, word_read);
            `CHK(word_read[15:0] === 16'(fec[last_block]), "pre-reset erase count", word_read[15:0], fec[last_block])
            `CHK(fec[0] != fec[last_block], "cancelled read needs a distinct erase count", fec[0], fec[last_block])
            cfg_valid = 1; cfg_we = 0; cfg_addr = 16'h8000;
            @(posedge clk);
            `CHK(cfg_ready === 1'b1, "pre-reset table request stalled", delay_clocks, cfg_ready)
            @(negedge clk);
            cfg_valid = 0;
            repeat (delay_clocks) @(negedge clk);
            `CHK(cfg_rvalid === 1'b0, "table read completed before cancellation", delay_clocks, cfg_rvalid)
            freeze = 1;
            reset(1);
            `CHK(cfg_rvalid === 1'b0, "cancelled read replied on reset", delay_clocks, cfg_rvalid)
            cfg_valid = 1; cfg_we = 0; cfg_addr = 16'(32768 + last_block);
            @(posedge clk);
            `CHK(cfg_ready === 1'b1, "first register request after reset stalled", delay_clocks, cfg_ready)
            @(negedge clk);
            cfg_valid = 0;
            replies = 0;
            repeat (16) begin
                if (cfg_rvalid === 1'b1) begin
                    replies++;
                    `CHK(cfg_rdata[15:0] === 16'(fec[last_block]), "stale erase count after read cancellation", cfg_rdata[15:0], fec[last_block])
                    $display("table restart offset %0d, reply %0d, erase count %0d expected %0d",
                             delay_clocks, replies, cfg_rdata[15:0], fec[last_block]);
                end
                @(negedge clk);
            end
            `CHK(replies == 1, "reply count after read cancellation", delay_clocks, replies)
            freeze = 0;
            wait_ready();
            quiet();
        end
    endtask

    // The map may finish clearing while the flash is still checking blocks.
    task automatic stalled_restart();
        logic [CH-1:0] checked;
        int replies, early_ready, status_word, prior_empty;
        bit accepted_early;
        init(0);
        quiet();
        freeze = 1;
        reset(1);
        checked = '0;
        replies = 0;
        early_ready = 0;
        repeat (LPNS + 32) begin
            @(posedge clk);
            if (fc_valid && fc_ctl && fc_op == 3 && fc_blk == 0)
                checked[fc_ch] = 1'b1;
            if (fr_valid) replies++;
            if (h_ready !== 1'b0) early_ready++;
            @(negedge clk);
        end
        `CHK(checked === '1, "missing startup CHECK", checked, CH)
        `CHK(replies == 0, "unexpected flash reply during stall", replies, 0)
        `CHK(early_ready == 0, "host ready before flash replied", early_ready, 0)
        rd(0, status_word);
        `CHK(status_word === 0, "controller status during startup stall", status_word, 0)
        prior_empty = k_un;
        h_valid = 1; h_op = 0; h_lpn = 0; h_tag = 0;
        @(posedge clk);
        accepted_early = h_ready === 1'b1;
        `CHK(!accepted_early, "host read accepted before flash replied", accepted_early, 0)
        @(negedge clk);
        if (accepted_early) h_valid = 0;
        freeze = 0;
        wait_ready();
        if (!accepted_early) begin
            @(negedge clk);
            h_valid = 0;
        end
        drain();
        `CHK(k_un == prior_empty + 1 && n_out == 0, "read completions after restart", k_un - prior_empty, n_out)
        $display("startup CHECK mask %h, frozen replies %0d, early ready clocks %0d, status %h, early accept %b, completed reads %0d",
                 checked, replies, early_ready, status_word, accepted_early, k_un - prior_empty);
    endtask

    // fresh device: writes go round the channels, T commands and one in the input register are taken
    task automatic round_robin();
        int n0;
        repeat (4*BLK + 100*lat + 200) @(negedge clk);       // host blocks open
        for (int l = 0; l < CH*(PG/2); l++) send(1, l);
        drain();
        for (int c = 0; c < CH; c++) `CHK(hp[c] == PG/2, "writes of a channel", c, hp[c])
        quiet();
        freeze = 1;
        fork
            begin : more
                for (int l = 0; l < T + 1; l++) send(l % 2, l);
                h_valid = 1; h_op = 0; h_lpn = LW'(T + 1); h_tag = TW'(tnext);
            end
            repeat (40*T + 200) @(negedge clk);
        join
        #1;
        `CHK(n_out == T + 1 && !h_ready, "commands taken", n_out, T + 1)
        h_valid = 0;
        freeze = 0;
        drain();
    endtask
    // one map access takes 7 clocks: reads of empty pages, answers always taken
    task automatic map_rate(input int n);
        longint t0;
        int hs, hg;
        quiet();
        hs = hstall; hg = hgap; hstall = 0; hgap = 0;
        for (int l = 0; l < LPNS; l++) if (l < n) send(2, l);
        quiet();
        t0 = now;
        for (int l = 0; l < n; l++) send(0, l);
        drain();
        `CHK(now - t0 <= 7*n + 20 && now - t0 >= 7*n - 7, "clocks for reads of empty pages", now - t0, 7*n)
        hstall = hs; hgap = hg;
    endtask
    // reads of the block table while the host is at work: state and erase count as in the copy of the table before or after the read
    task automatic live(input int n);
        int d, b, s0, e0, v0, g0;
        for (int i = 0; i < n; i++) begin
            b = rnd(NB);
            s0 = x_st[b]; e0 = x_ec[b]; v0 = x_cnt[b]; g0 = x_chg[b];
            rd(32768 + b, d);
            if (s0 == x_st[b] && e0 == x_ec[b]) `CHK(int'(d[31:30]) == s0 && int'(d[15:0]) == e0, "block table under load", b, d)
            if (g0 == x_chg[b]) begin `CHK(int'(d[28:16]) == v0, "valid pages under load", b, d[28:16]) k_live++; end
        end
    endtask
    // Fill to the last page. Nothing may have failed: the number of pages is known
    task automatic capacity();
        int sum, w0, f0, g, hg;
        quiet();
        for (int l = 0; l < LPNS; l++) send(2, l);
        quiet();
        sum = 0;
        for (int c = 0; c < CH; c++) begin
            g = 0;
            for (int b = c*BLK; b < (c+1)*BLK; b++) if (!mark[b]) g++;
            if (g > GC_LO + 3) sum += (g - GC_LO - 3)*PG;
        end
        `CHK(sum < LPNS, "size of the capacity test", sum, LPNS)
        w0 = k_wr; f0 = k_ref;
        for (int l = 0; l < LPNS; l++) send(1, l);
        drain();
        `CHK(k_wr - w0 == sum && k_ref - f0 == LPNS - sum, "pages taken before the first refusal", k_wr - w0, sum)
        read_all();
        for (int i = 0; i < 40; i++) begin                  // full: a write is refused, after a trim one is taken
            int l, x;
            l = rnd(LPNS);
            while (r_st[l] != 0) l = (l + 1) % LPNS;        // empty: an overwritten page would leave room behind
            w0 = k_wr; f0 = k_ref;
            send(1, l); drain();
            `CHK(k_ref == f0 + 1, "write into a full device", l, k_ref - f0)
            x = rnd(LPNS);
            while (r_st[x] != 1) x = (x + 1) % LPNS;
            send(2, x); drain();
            send(1, l); drain();
            `CHK(k_wr == w0 + 1, "write after a trim", l, k_wr - w0)
            if (i % 8 == 0) begin send(1, l); send(1, (l + 1) % LPNS); drain(); end
        end
        quiet(); dump(); read_all();
    endtask
    // full device, overwritten through trims, so that every collection meets blocks that are nearly full
    task automatic churn(input int n);
        int x;
        for (int i = 0; i < n; i++) begin
            x = rnd(LPNS);
            send(2, x);
            send(1, x);
        end
        drain();
    endtask
    // erase counts: with levelling the spread stays near the threshold, without it grows
    task automatic wear(input int n, input int th, input int lo, input int hi);
        int s;
        wr(1, th);
        for (int l = 0; l < LPNS; l++) send(1, l);
        for (int i = 0; i < n; i++) send(1, rnd(8));
        quiet();
        spread(s);
        `CHK(s >= lo && s <= hi, "spread of the erase counts", s, hi)
        $display("env %0d: threshold %0d, spread of the erase counts %0d", ID, th, s);
        dump(); read_all();
        wr(1, WL_TH);
    endtask
    // one-clock reset d clocks after the start of a run, with something offered at each port in the reset clock, then a checked run of n writes
    // to the first m pages, long enough for collections if n is large
    task automatic reset_at(input int d, input int kind, input int n, input int m);
        int v;
        fork
            begin : run
                // with d = 0 the reset comes at once: the disable below would run before this block starts
                for (int i = 0; d > 0 && i < 100000; i++) send((rnd(4) == 0) ? 0 : 1, rnd(m));
            end
            begin
                repeat (d) @(negedge clk);
                disable run;
            end
        join
        case (int'(w_st[rnd(CH)]))
            2:       ;
            4, 5:    k_rscan++;
            6, 7, 8: k_ropen++;
            default: k_rgc++;
        endcase
        h_valid   = kind[0]; h_op = 1; h_lpn = LW'(rnd(LPNS)); h_tag = $urandom;
        cfg_valid = kind[1]; cfg_we = kind[2]; cfg_addr = kind[2] ? 1 : $urandom; cfg_wdata = WL_TH + 1;
        reset(1);
        for (int i = 0; i < 4; i++) begin @(negedge clk); `CHK(!hc_valid && !cfg_rvalid && (!fc_valid || fc_op == 3), "output after a reset", i, fc_op) end
        wait_ready();
        rd(1, v); `CHK(v == WL_TH, "threshold after a reset", v, WL_TH)
        for (int l = 0; l < m; l++) send(0, l);             // nothing is left
        for (int i = 0; i < n; i++) send(1, rnd(m));
        quiet(); dump();
        for (int l = 0; l < m; l++) send(0, l);
        drain();
    endtask
    // answers held back for so long that collections go on behind them
    task automatic held_answers(input int n, input int m);     // n rounds on the first m pages
        int hs, l;
        l = 0;
        hs = hstall;
        for (int i = 0; i < n; i++) begin
            for (int k = 0; k < 3*T; k++) send(1, rnd(m));
            fork
                for (int k = 0; k < T; k++) begin           // often the same page again: the order of the answers counts
                    if (rnd(2) == 0) l = rnd(m);
                    send((rnd(3) == 0) ? 0 : 1, l);
                end
                begin
                    repeat (rnd(200)) @(negedge clk);
                    hstall = 100;
                    repeat (60*PG + 4*BLK) @(negedge clk);
                    hstall = hs;
                end
            join
            drain();
        end
    endtask
    // the first closed block of channel c with the fewest valid pages, -1: none
    function automatic int fewest(input int c);
        int m;
        fewest = -1;
        m = PG + 1;
        for (int b = c*BLK; b < (c+1)*BLK; b++) if (x_st[b] == 2 && cv[b] < m) begin m = cv[b]; fewest = b; end
    endfunction
    // Channels that wait because all their closed blocks are full: a page of an open block becomes invalid, which starts a scan without a result, and
    // d map accesses later one of the first closed block, while the scan is past it. The collection must not be forgotten
    task automatic wake_up(input int d);
        int bb, a, b, k;
        for (int l = 0; l < LPNS; l++) if (r_st[l] != 1) send(1, l);
        quiet();
        for (int c = 0; c < CH; c++) begin
            bb = fewest(c);
            a = -1; b = -1;
            if (!gone[c] && n_fr(c) <= GC_LO && bb >= 0) if (cv[bb] == PG)
                for (int l = 0; l < LPNS; l++) if (loc[l] >= 0) begin
                    k = loc[l] / PG;
                    if (x_st[k] == 1 && k / BLK == c) a = l;
                    if (k == bb) b = l;
                end
            if (a >= 0 && b >= 0) begin
                send(2, a);
                for (int i = 0; i < d; i++) send(0, (a + 1 + i) % LPNS == b ? a : (a + 1 + i) % LPNS);
                send(2, b);
                quiet();
                bb = fewest(c);
                `CHK(n_fr(c) > GC_LO || cv[bb] == PG, "collection forgotten", c, d)
                k_wake++;
            end
        end
    endtask
    // Reads crowd in front of one channel, those of the pages of its next victim last, while writes make it collect: an erase or a bad mark must wait
    // for the reads queued before it
    task automatic crowd(input int n);
        int c, bb, k, x;
        for (int l = 0; l < LPNS; l++) send(1, l);
        for (int i = 0; i < n; i++) begin
            c  = rnd(CH);
            bb = fewest(c);
            k  = 0;
            x  = rnd(LPNS);
            for (int j = 0; j < LPNS && k < T/2; j++) begin
                if (loc[x] >= 0 && loc[x] / PG / BLK == c && loc[x] / PG != bb) begin send(0, x); k++; end
                x = (x + 1) % LPNS;
            end
            for (int l = 0; l < LPNS; l++) if (bb >= 0 && loc[l] / PG == bb && loc[l] >= 0 && k < T - 4) begin send(0, l); k++; end
            for (int j = 0; j < 8; j++) send(1, rnd(LPNS));
        end
        drain();
    endtask
    // Erases fail in a full device whose pages are replaced through trims, until a channel is short of free blocks and all its closed blocks are full of valid pages: a scan without a
    // result. Trims must then start the collections again
    task automatic starve();
        int n, k0;
        for (int l = 0; l < LPNS; l++) send(1, l);
        k0 = k_none;
        pf_erase = 3000; ef_free = 3;
        n = 0;
        while (k_none == k0 && n < 300) begin churn(20); n++; end
        `CHK(k_none > k0, "no scan without a result", n, k_dead)
        pf_erase = 0; ef_free = 0;
        quiet(); dump();
        for (int i = 0; i < 60; i++) wake_up(i % 8);
        dump();
        for (int i = 0; i < LPNS; i++) if (rnd(3) > 0) send(2, i);
        quiet(); dump();
        traffic(3000, 30, 5, 30);
        quiet(); dump(); read_all();
    endtask
    function automatic int good(input int c);
        good = 0;
        for (int b = c*BLK; b < (c+1)*BLK; b++) if (!mark[b] && !bfail[b]) good++;
    endfunction
    // blocks fail until every channel has given up or has too few good blocks to take a page; what was written stays readable
    task automatic wear_out();
        int f0, d, n, left, m;
        pf_prog = 100;                                      // blocks fail while many are free: they are emptied and marked all the same
        traffic(600, 20, 10, 30);
        pf_prog = 0;
        quiet(); dump();
        f0 = 0;
        for (int b = 0; b < NB; b++) f0 += int'(mark[b]);
        `CHK(f0 > 0, "no block failed", f0, 0)
        pf_prog = 300; pf_erase = 1000;
        n = 0;
        left = CH;
        while (left > 0 && n < 400) begin
            traffic(200, 20, 10, 30);
            n++;
            left = 0;
            for (int c = 0; c < CH; c++) if (!gone[c] && good(c) > GC_LO + 3) left++;
        end
        `CHK(left == 0, "channels still working", left, n)
        pf_prog = 0; pf_erase = 0;
        quiet();
        f0 = k_ref;
        for (int l = 0; l < 50; l++) send(1, rnd(LPNS));
        drain();
        `CHK(k_ref == f0 + 50, "write to a device without space", k_ref - f0, 50)
        quiet(); dump();
        m = 1 << CH;
        for (int c = 0; c < CH; c++) begin
            if (gone[c]) m += 1 << c;
            rd(64 + 4*c + 3, d); `CHK(d[16] == gone[c], "dead bit", c, d)
        end
        rd(0, d); `CHK(d == m, "dead channels", d, m)
        read_all();
    endtask
    // Exhaust the relocation space with valid data in every retired host block.
    // A warm reset must forget the channel failure and map, while keeping NAND marks.
    task automatic exhausted_reset(input bit trim_before_reset = 0);
        int status_before, status_after, prior_reads, prior_empty, d, marks;
        int prior_trims, prior_refused, nand_checks, other_commands, victim_reads;
        bit [NB-1:0] checked_blocks;
        init(0);
        quiet();
        for (int l = 0; l < CH; l++) send(1, l);
        drain();
        for (int c = 0; c < CH; c++)
            `CHK(hp[c] == 1, "initial programs per channel", hp[c], 1)
        pf_prog = 10000; pf_erase = 10000;
        for (int l = CH; l < 2*CH; l++) send(1, l);
        quiet();
        rd(0, status_before);
        `CHK(status_before === (2 << CH) - 1, "expected all relocation channels exhausted", status_before, CH)
        marks = c_mark;
        `CHK(marks > 0, "no NAND bad-block marks before reset", marks, 0)
        prior_reads = k_read;
        for (int l = 0; l < CH; l++) send(0, l);
        drain();
        `CHK(k_read == prior_reads + CH, "read from exhausted channels", k_read - prior_reads, CH)

        if (trim_before_reset) begin
            prior_trims = k_trim;
            for (int l = 0; l < CH; l++) send(2, l);
            quiet();
            `CHK(k_trim == prior_trims + CH, "trim completions on exhausted channels", k_trim-prior_trims, CH)
        end
        pf_prog = 0; pf_erase = 0;
        reset(1);
        if (trim_before_reset) begin
            // With only the relocation reserve left, format checks every block.
            // No host request or live mapping justifies a victim scan afterward.
            checked_blocks = '0;
            nand_checks = 0;
            other_commands = 0;
            victim_reads = 0;
            repeat (LPNS + NB*(lat+40) + 1000) begin
                @(posedge clk);
                if (fc_valid) begin
                    if (fc_op === 3'd3) begin
                        nand_checks++;
                        checked_blocks[int'(fc_ch)*BLK + int'(fc_blk)] = 1;
                    end else other_commands++;
                end
                for (int c = 0; c < CH; c++)
                    if (victim_read[c] !== 1'b0) victim_reads++;
            end
            @(negedge clk);
            // Reset clears transient failures. Persistent NAND marks determine
            // the surviving blocks visible to the newly formatted controller.
            for (int c = 0; c < CH; c++)
                `CHK(good(c) == 1, "surviving NAND blocks after format", c, good(c))
            `CHK(nand_checks == NB && (&checked_blocks), "format checks per block", nand_checks, NB)
            `CHK(other_commands == 0, "unexpected NAND command during idle restart", other_commands, 0)
            `CHK(victim_reads == 0, "victim table activity after trim and format", victim_reads, 0)
            $display("trimmed device restart: %0d NAND checks, %0d other commands, %0d victim reads",
                     nand_checks, other_commands, victim_reads);
        end
        wait_ready();
        rd(0, status_after);
        `CHK(status_after === (1 << CH), "exhausted channel status after reset", status_after, 1 << CH)
        for (int c = 0; c < CH; c++) begin
            rd(64 + 4*c + 3, d);
            `CHK(d === 0, "channel failure and wear count after reset", c, d)
        end
        prior_empty = k_un;
        for (int l = 0; l < CH; l++) send(0, l);
        drain();
        `CHK(k_un == prior_empty + CH && n_out == 0, "cleared map after exhaustion", k_un - prior_empty, CH)
        if (trim_before_reset) begin
            prior_refused = k_ref;
            send(1, 0);
            drain();
            `CHK(k_ref == prior_refused+1, "write on reserve-only device", k_ref-prior_refused, 1)
        end
        quiet(); dump();
        $display("exhausted status %h, post-reset status %h, marks %0d, recovered empty reads %0d",
                 status_before, status_after, marks, k_un - prior_empty);
    endtask

    // Keep one heavily worn NAND block through two controller resets. Rewriting a
    // single logical page leaves reclaimable cold blocks on the first collection.
    task automatic wear_restart();
        int baseline, erases, programs, before_runs, after_runs, reads;
        init(0);
        quiet();
        fec[BLK-1] = 100;
        for (int epoch = 0; epoch < 2; epoch++) begin
            baseline = 0;
            for (int b = 0; b < BLK; b++) baseline += fec[b];
            reset(1);
            wait_ready();
            rd(67, before_runs);
            `CHK(before_runs === 0, "wear counter at startup", epoch, before_runs)
            erases = 0;
            programs = 0;
            // Each host block is erased on opening. Stop once channel zero has
            // opened BLK-GC_LO blocks, the first time it is due for collection.
            while (erases < BLK-GC_LO && programs < 2*CH*BLK*PG) begin
                send(1, 0);
                drain();
                programs++;
                erases = -baseline;
                for (int b = 0; b < BLK; b++) erases += fec[b];
            end
            quiet();
            `CHK(erases == BLK-GC_LO, "first collection erase boundary", erases, BLK-GC_LO)
            rd(67, after_runs);
            `CHK(after_runs === 1, "first collection must level the cold block", epoch, after_runs)
            reads = k_read;
            send(0, 0); drain();
            `CHK(k_read == reads + 1, "latest page after wear leveling", epoch, k_read - reads)
            dump();
            $display("wear restart epoch %0d: channel 0 erases %0d, writes %0d, leveling runs %0d",
                     epoch, erases, programs, after_runs);
        end
    endtask

    // Reset on successive clocks after the host accepts a trim. Hold NAND
    // replies so the register port observes the old block before startup can
    // rebuild it. The NAND model supplies its address and physical capacity.
    task automatic trim_reset_sweep();
        int block_id, before_word, restart_word, rebuilt_word, empty_before;
        int prior_trims, completed, interrupted;
        interrupted = 0;
        completed = 0;
        for (int offset = 0; offset <= 16; offset++) begin
            init(0);
            quiet();
            for (int l = 0; l < CH*PG; l++) begin
                send(1, l);
                drain();
            end
            quiet();
            if (loc[0] < 0) stop("missing physical page for trim");
            block_id = loc[0] / PG;
            rd(32768 + block_id, before_word);
            `CHK(cv[block_id] == PG && before_word[28:16] === 13'(PG), "trim requires a full block", before_word[28:16], PG)
            prior_trims = k_trim;
            send(2, 0);
            repeat (offset) @(negedge clk);
            if (k_trim == prior_trims && n_out == 1) interrupted++;
            else if (k_trim == prior_trims + 1 && n_out == 0) completed++;
            else stop("unexpected trim completion count");

            freeze = 1;
            reset(1);
            rd(32768 + block_id, restart_word);
            `CHK(h_ready === 1'b0 && fr_valid === 1'b0, "startup did not stall", offset, h_ready)
            `CHK(!$isunknown(restart_word[28:16]) && restart_word[28:16] <= PG, "over-capacity block during restart (offset, count)", offset, restart_word[28:16])
            freeze = 0;
            wait_ready();
            rd(32768 + block_id, rebuilt_word);
            `CHK(rebuilt_word[28:16] === 13'd0, "block count after format", offset, rebuilt_word[28:16])
            empty_before = k_un;
            send(0, 0);
            drain();
            `CHK(k_un == empty_before + 1, "formatted page must read empty", offset, k_un-empty_before)
        end
        `CHK(interrupted > 0 && completed > 0 && interrupted+completed == 17, "trim completion boundary coverage", interrupted, completed)
        $display("trim reset sweep: %0d outstanding, %0d completed", interrupted, completed);
    endtask

    // Reuse a previously full block so its unallocated tail holds defined stale
    // reverse-map entries. Only the pages allocated in this format need lookup.
    task automatic partial_retirement(input int prior_pages);
        int channel, block_no, last_page, programmed, inspected, reads, failures;
        int clocks, failed_at, marked_at, mark_count;
        bit [PG-1:0] seen;
        bit marked;
        init(0);
        quiet();
        for (int b = 0; b < NB; b++) if (b % BLK != 0) fec[b] = 30;
        reset(1);
        wait_ready();
        for (int l = 0; l < CH*PG; l++) begin send(1, CH*PG+l); drain(); end
        quiet();
        reset(1);
        wait_ready();
        programmed = CH * prior_pages;
        for (int l = 0; l < programmed; l++) begin send(1, l); drain(); end

        channel = -1; block_no = -1; last_page = -1;
        inspected = 0; seen = '0; marked = 0;
        failed_at = -1; marked_at = -1;
        failures = k_pfh;
        pf_prog = 10000;
        send(1, programmed);
        for (clocks = 0; clocks < 8192 && !marked; clocks++) begin
            @(posedge clk);
            if (channel < 0 && fc_valid && !fc_ctl && fc_op == 1) begin
                channel = int'(fc_ch);
                block_no = int'(fc_blk);
                last_page = int'(fc_page);
            end
            if (fr_valid && !fr_ctl && fr_fail) failed_at = clocks;
            if (dut.m_done && !dut.m_host && !dut.m_wr &&
                int'(dut.m_old[BW+PW +: CHW]) == channel &&
                int'(dut.m_old[PW +: BW]) == block_no) begin
                inspected++;
                seen[dut.m_old[PW-1:0]] = 1'b1;
            end
            if (fc_valid && fc_op == 4) begin
                marked = 1;
                marked_at = clocks;
                `CHK(int'(fc_ch) === channel && int'(fc_blk) === block_no, "MARK on failed block", fc_ch, fc_blk)
            end
            @(negedge clk);
            if (k_pfh != failures) pf_prog = 0;
        end
        pf_prog = 0;
        `CHK(k_pfh == failures+1 && block_no == 0 && last_page == prior_pages, "retirement setup", block_no, last_page)
        `CHK(marked && failed_at >= 0 && marked_at > failed_at, "MARK after failed program", failed_at, marked_at)
        `CHK(inspected == prior_pages+1, "number of retired page lookups", inspected, prior_pages+1)
        for (int p = 0; p < PG; p++)
            `CHK(seen[p] == (p <= last_page), "retired page lookup coverage", p, seen[p])
        quiet();
        rd(5, mark_count);
        `CHK(mark_count === 1, "retired block mark count", mark_count, 1)
        reads = k_read;
        for (int l = 0; l <= programmed; l++) begin send(0, l); drain(); end
        `CHK(k_read-reads == programmed+1, "readbacks after retirement", k_read-reads, programmed+1)
        dump();
        $display("retired block %0d channel %0d last page %0d lookups %0d mask %h clocks to MARK %0d readbacks %0d",
                 block_no, channel, last_page, inspected, seen, marked_at-failed_at, k_read-reads);
    endtask

    // Invalidate the first page of a closed block on the edge that starts a
    // victim scan. The old full count can be read on that scan. With only the
    // relocation reserve left, collection must eventually reclaim the block.
    task automatic trim_on_collection_start();
        int pages, trims, reads, empty, collisions, block_word, free_blocks, moves;
        int elapsed;
        pages = 2*PG-1;
        lat = 1; rgap = 0; hgap = 0; hstall = 0;
        init(0);
        quiet();
        pf_erase = 10000;
        for (int l = 0; l < pages; l++) begin send(1, l); drain(); end
        if (loc[0] != BLK*PG || hp[1] != PG || hp[0] != PG-1)
            stop("expected a full block zero on channel one");

        // Hold the final failed erase's MARK response. Release it while the
        // shared map processes the trim, so both events reach the same edge.
        elapsed = 0;
        while (!(fc_valid && fc_op == 4 && fc_ch == 1 && int'(fc_blk) == BLK-2) &&
               elapsed < 16*BLK*BLK) begin
            @(negedge clk);
            elapsed++;
        end
        if (elapsed == 16*BLK*BLK) stop("missing final NAND mark");
        freeze = 1; pf_erase = 0;
        trims = k_trim;
        send(2, 0);
        for (elapsed = 0; elapsed < 32 && dut.m_st != dut.M_OUT; elapsed++) @(negedge clk);
        if (elapsed == 32) stop("trim did not reach map output");
        freeze = 0;
        collisions = 0;
        repeat (12) begin
            @(posedge clk);
            if (dut.g_unit[1].u.ev && !dut.ev_inc && dut.ev_blk == 0 &&
                dut.g_unit[1].u.st == dut.g_unit[1].u.C_IDLE) begin
                @(negedge clk);
                if (dut.g_unit[1].u.st == dut.g_unit[1].u.C_SCAN &&
                    dut.g_unit[1].u.job == dut.g_unit[1].u.J_GC) collisions++;
            end
        end
        @(negedge clk);
        quiet();
        `CHK(collisions == 1, "trim on collection start", collisions, 1)
        `CHK(k_trim == trims+1 && c_mark == BLK-2, "completed trim and NAND marks", k_trim-trims, c_mark)
        rd(32768+BLK, block_word);
        rd(68, free_blocks);
        rd(3, moves);
        `CHK(block_word[31:30] === 2'd0 && block_word[28:16] === 13'd0, "victim state and live count", block_word[31:30], block_word[28:16])
        `CHK(moves === PG-1, "programs to relocate surviving pages", moves, PG-1)
        `CHK(free_blocks === 1, "free blocks after reclaim", free_blocks, 1)
        reads = k_read; empty = k_un;
        for (int l = 0; l < pages; l++) send(0, l);
        drain();
        `CHK(k_read-reads == pages-1 && k_un-empty == 1, "readbacks after trim", k_read-reads, k_un-empty)
        dump();
        $display("collection startup trim: %0d collisions, %0d marks, %0d moves, victim state %0d valid %0d, free %0d, readbacks %0d/%0d",
                 collisions, c_mark, moves, block_word[31:30], block_word[28:16], free_blocks, k_read-reads, k_un-empty);
    endtask

    task automatic reach(input string s, input int n);
        if (n == 0) err({"never happened: ", s});
    endtask
    task automatic report();
        $display("env %0d: CH=%0d BLK=%0d PG=%0d LPNS=%0d T=%0d EW=%0d GC_LO=%0d RSV=%0d: %0d checks %0d errors, %0d clocks", ID, CH, BLK, PG, LPNS, T, EW, GC_LO, RSV, checks, errs, now);
        $display("env %0d: writes %0d refused %0d trims %0d reads %0d empty %0d lost %0d range %0d; same page waiting %0d; resets %0d", ID, k_wr, k_ref, k_trim, k_read, k_un, k_lost, k_range, k_same, k_rst);
        $display("env %0d: relocated %0d, overtaken by the host %0d, lost %0d; runs: fewest %0d coldest %0d retired %0d none %0d; erases %0d; failures: host page %0d relocation %0d erase %0d; channels dead %0d; windows %0d %0d %0d",
                 ID, k_move, k_race, k_glost, k_few, k_wl, k_ret, k_none, k_erase, k_pfh, k_pfg, k_ef, k_dead, k_stale, k_window, k_early);
        $display("env %0d: table reads under load %0d; resets in a scan %0d, while a block is opened %0d, in a collection %0d", ID, k_live, k_rscan, k_ropen, k_rgc);
    endtask
endmodule

module tb_flash_ftl;
    logic clk = 0;
    always #5 clk = ~clk;
    ftl_env #(.ID(1)) e1 (.tclk(clk));
`ifdef SMALL
`ifndef FLASH_FTL_EXTENDED
`define FLASH_FTL_EXTENDED
`endif
`endif
`ifdef FLASH_FTL_EXTENDED
    ftl_env #(.ID(2), .CH(4), .BLK(32), .PG(16), .LPNS(1300), .T(32), .TW(6), .GC_LO(4), .RSV(2), .WL_TH(6)) e2 (.tclk(clk));
    ftl_env #(.ID(3), .BLK(8), .PG(4), .LPNS(64), .T(4), .TW(3), .EW(4), .GC_LO(1), .WL_TH(2)) e3 (.tclk(clk));
    ftl_env #(.ID(4), .CH(16), .BLK(16), .PG(32), .LPNS(4096), .T(16), .TW(8), .EW(12), .GC_LO(3), .RSV(3), .WL_TH(5)) e4 (.tclk(clk));
    ftl_env #(.ID(5), .CH(8), .BLK(1024), .PG(128), .LPNS(917504), .T(32), .TW(8), .EW(16), .GC_LO(6), .RSV(2), .WL_TH(32)) e5 (.tclk(clk));
    initial begin
        int checks, errs;
        // size 1: rules, resets
        e1.init(5);
        e1.round_robin(); e1.regs(); e1.dump();
        e1.map_rate(100);
        e1.traffic(12000, 40, 10, 50); e1.quiet(); e1.dump(); e1.read_all();
        e1.lat = 40; e1.dep = 3; e1.rgap = 80; e1.hstall = 70; e1.hgap = 30;
        e1.traffic(5000, 40, 10, 80); e1.quiet(); e1.dump(); e1.read_all();
        e1.lat = 2; e1.dep = 4; e1.rgap = 0; e1.hstall = 95; e1.hgap = 0;
        e1.traffic(3000, 60, 10, 30); e1.quiet(); e1.dump();
        e1.hstall = 0;
        e1.wear(12000, 4, 0, 9); e1.wear(12000, 0, 20, 100000);
        fork e1.traffic(6000, 30, 10, 50); e1.live(3000); join
        for (int d = 0; d < 100; d++) e1.reset_at(17*d, d, 250, 100);
        e1.traffic(3000, 40, 10, 50); e1.quiet(); e1.dump(); e1.read_all();
        e1.pf_read = 2000; e1.held_answers(400, 160); e1.pf_read = 0; e1.quiet(); e1.dump(); e1.read_all();
        e1.reach("coldest block", e1.k_wl); e1.reach("move overtaken by the host", e1.k_race); e1.reach("same page waiting", e1.k_same);
        e1.reach("table read under load", e1.k_live);
        e1.reach("reset in a scan", e1.k_rscan); e1.reach("reset in a collection", e1.k_rgc); e1.reach("page out of range", e1.k_range);
        e1.report(); e1.on = 0;
        // size 2: failures of every kind, up to the end of the device
        e2.init(0);
        e2.round_robin(); e2.regs();
        e2.traffic(15000, 40, 5, 50); e2.quiet(); e2.dump(); e2.read_all();
        e2.pf_read = 100;
        e2.traffic(15000, 40, 5, 50); e2.quiet(); e2.dump(); e2.read_all();
        e2.held_answers(100, 1300); e2.quiet(); e2.dump(); e2.read_all();
        e2.pf_prog = 8; e2.pf_erase = 20; e2.lat = 12; e2.rgap = 30;
        e2.traffic(25000, 40, 5, 50); e2.quiet(); e2.dump(); e2.read_all();
        for (int d = 0; d < 30; d++) e2.reset_at(1000 + 331*d, d, 100, 1000);
        e2.traffic(5000, 40, 5, 50); e2.quiet(); e2.dump();
        e2.pf_read = 0; e2.pf_prog = 0;
        e2.starve();
        e2.init(0);                                // a new device
        e2.lat = 60; e2.dep = 1; e2.pf_prog = 10; e2.crowd(1500); e2.pf_prog = 0; e2.lat = 12; e2.dep = 2; e2.quiet(); e2.dump(); e2.read_all();
        e2.init(0);
        e2.wear_out();
        e2.reach("host page failed", e2.k_pfh); e2.reach("relocated page failed", e2.k_pfg); e2.reach("erase failed", e2.k_ef);
        e2.reach("retired block", e2.k_ret); e2.reach("page lost in a move", e2.k_glost); e2.reach("lost data reported", e2.k_lost);
        e2.reach("scan without a result", e2.k_none); e2.reach("channel given up", e2.k_dead);
        e2.reach("page trimmed during a scan without a result", e2.k_wake);
        e2.report(); e2.on = 0;
        // size 3: the smallest, more logical pages than space, erase counts at their end
        e3.init(0);
        e3.round_robin(); e3.regs(); e3.map_rate(60);
        for (int d = 0; d < 900; d++) e3.reset_at(d, d, 60, 24);
        e3.pf_read = 3000; e3.held_answers(2000, 24); e3.pf_read = 0;
        for (int l = 0; l < 64; l++) e3.send(2, l);
        e3.quiet(); e3.dump();
        e3.reach("old page erased before the answer", e3.k_stale); e3.reach("read answered after the page was lost", e3.k_window);
        e3.capacity(); e3.churn(3000); e3.quiet(); e3.dump(); e3.read_all();
        e3.wear(3000, 2, 0, 15);
        e3.report(); e3.on = 0;
        // size 4: 16 channels
        e4.init(3);
        e4.round_robin(); e4.regs(); e4.map_rate(1000);
        e4.traffic(30000, 30, 5, 60); e4.quiet(); e4.dump(); e4.read_all();
        e4.lat = 100; e4.dep = 3; e4.hstall = 50; e4.pf_read = 20; e4.pf_prog = 10; e4.pf_erase = 20;
        e4.traffic(15000, 60, 5, 60); e4.quiet(); e4.dump(); e4.read_all();
        e4.report(); e4.on = 0;
`ifndef SMALL
        // default size: every logical page written, then overwritten until all channels collect
        e5.init(1);
        e5.round_robin(); e5.regs(); e5.map_rate(500);
        e5.lat = 2; e5.dep = 4;
        for (int l = 0; l < 917504; l++) e5.send(1, l);
        e5.traffic(250000, 10, 3, 60);
        e5.quiet(); e5.dump(); e5.read_all(7);
        e5.report(); e5.on = 0;
`endif
        e1.register_reads();
        e1.stalled_restart(); e1.quiet();
        e1.exhausted_reset();
        e1.table_read_restart();
        e1.wear_restart(); e1.trim_reset_sweep();
        e1.partial_retirement(2); e1.partial_retirement(e1.PG-2);
        e1.exhausted_reset(1); e1.trim_on_collection_start(); e1.on = 0;
        checks = e1.checks + e2.checks + e3.checks + e4.checks + e5.checks;
        errs   = e1.errs + e2.errs + e3.errs + e4.errs + e5.errs;
        if (errs == 0) $display("PASS (%0d checks)", checks);
        else           $display("FAIL (%0d errors)", errs);
        $finish;
    end

`else
    // Keep the default channel count, command slots and tag width while reducing
    // format time. The extended suite also fills the complete default device.
    ftl_env #(.ID(6), .CH(8), .BLK(16), .PG(16), .LPNS(1536), .T(32), .TW(8))
        e8 (.tclk(clk));
    ftl_env #(.ID(2), .CH(4), .BLK(32), .PG(16), .LPNS(1300), .T(32), .TW(6), .GC_LO(4), .RSV(2), .WL_TH(6)) e2 (.tclk(clk));
    ftl_env #(.ID(3), .BLK(8), .PG(4), .LPNS(64), .T(4), .TW(3), .EW(4), .GC_LO(1), .WL_TH(2)) e3 (.tclk(clk));

    initial begin
        int checks, errs;
        int last_page, lower_page, reads, writes, trims, empty, invalid;
        e8.init(0);
        e8.round_robin();
        e8.regs();
        e8.hstall = 60;
        e8.rgap = 35;
        last_page = e8.LPNS - 1;
        lower_page = last_page ^ (1 << (e8.LW - 1));
        e8.tnext = e8.NT - 2;
        reads = e8.k_read;
        writes = e8.k_wr;
        trims = e8.k_trim;
        empty = e8.k_un;
        invalid = e8.k_range;
        e8.send(1, lower_page);
        e8.send(1, last_page);
        e8.send(0, last_page);
        e8.send(0, lower_page);
        e8.send(1, last_page);
        e8.send(0, last_page);
        e8.send(2, last_page);
        e8.send(0, last_page);
        e8.send(0, lower_page);
        e8.send(0, e8.LPNS);
        e8.quiet();
        if (e8.k_read - reads != 4 || e8.k_wr - writes != 3 ||
            e8.k_trim - trims != 1 || e8.k_un - empty != 1 ||
            e8.k_range - invalid != 1 || e8.n_out != 0)
            e8.err("completion counts at logical address boundary", last_page, e8.n_out);
        e8.dump();
        e8.report();
        e8.on = 0;

        e1.lat = 2;
        e1.dep = 4;
        e1.register_reads();
        e1.stalled_restart();
        e1.quiet();
        e1.exhausted_reset();
        e1.table_read_restart();
        e1.wear_restart();
        e1.trim_reset_sweep();
        e1.partial_retirement(2); e1.partial_retirement(e1.PG-2);
        e1.exhausted_reset(1); e1.trim_on_collection_start();

        // The random workload of size 1 in short: collections under traffic, slow channels with read failures and held
        // answers, static levelling on and off, table reads under load, resets during collections.
        e1.lat = 2; e1.dep = 4; e1.rgap = 0; e1.hgap = 0; e1.hstall = 0;
        e1.init(5);
        e1.round_robin(); e1.regs(); e1.dump();
        e1.map_rate(100);
        e1.traffic(3000, 40, 10, 50); e1.quiet(); e1.dump(); e1.read_all();
        e1.lat = 40; e1.dep = 3; e1.rgap = 80; e1.hstall = 70; e1.hgap = 30; e1.pf_read = 200;
        e1.traffic(2000, 40, 10, 80); e1.quiet(); e1.dump(); e1.read_all();
        e1.lat = 2; e1.dep = 4; e1.rgap = 0; e1.hstall = 0; e1.hgap = 0; e1.pf_read = 0;
        e1.wear(12000, 4, 0, 9); e1.wear(12000, 0, 20, 100000);
        fork e1.traffic(2000, 30, 10, 50); e1.live(1000); join
        for (int d = 0; d < 100; d += 5) e1.reset_at(17*d, d, 250, 100);
        e1.traffic(1000, 40, 10, 50); e1.quiet(); e1.dump(); e1.read_all();
        e1.reach("coldest block", e1.k_wl); e1.reach("move overtaken by the host", e1.k_race); e1.reach("same page waiting", e1.k_same);
        e1.reach("page lost in a move", e1.k_glost); e1.reach("lost data reported", e1.k_lost); e1.reach("page out of range", e1.k_range);
        e1.reach("table read under load", e1.k_live); e1.reach("reset in a collection", e1.k_rgc);
        e1.report(); e1.on = 0;

        // size 2 in short: failures of every kind, reads queued before an erase or a mark, a device worn out
        e2.init(0);
        e2.pf_read = 100; e2.pf_prog = 8; e2.pf_erase = 20; e2.lat = 12; e2.rgap = 30;
        e2.traffic(6000, 40, 5, 50); e2.quiet(); e2.dump(); e2.read_all();
        e2.pf_read = 0; e2.pf_prog = 0; e2.pf_erase = 0;
        e2.starve();
        e2.init(0);                                // a new device
        e2.lat = 60; e2.dep = 1; e2.pf_prog = 10; e2.crowd(300); e2.pf_prog = 0; e2.lat = 12; e2.dep = 2; e2.quiet(); e2.dump(); e2.read_all();
        e2.init(0);
        e2.wear_out();
        e2.reach("host page failed", e2.k_pfh); e2.reach("relocated page failed", e2.k_pfg); e2.reach("erase failed", e2.k_ef);
        e2.reach("retired block", e2.k_ret); e2.reach("channel given up", e2.k_dead);
        e2.reach("scan without a result", e2.k_none); e2.reach("page trimmed during a scan without a result", e2.k_wake);
        e2.report(); e2.on = 0;
        // size 3 in short: the smallest, more logical pages than space, erase counts at their end
        e3.init(0);
        e3.round_robin(); e3.regs();
        e3.capacity(); e3.churn(3000); e3.quiet(); e3.dump(); e3.read_all();
        e3.wear(3000, 2, 0, 15);
        e3.report(); e3.on = 0;
        checks = e1.checks + e2.checks + e3.checks + e8.checks;
        errs   = e1.errs + e2.errs + e3.errs + e8.errs;
        if (errs == 0) $display("PASS (%0d checks)", checks);
        else           $display("FAIL (%0d errors)", errs);
        $finish;
    end
`endif
endmodule
