// Self-checking testbench for vector_search.
//
// Each environment holds one instance and a model that is driven only by the transfers at the ports. When a search starts, the model
// scores every slot of the lists from the elements it was given (sum of products, or sum of squared differences) and picks the best ones by
// repeated search for the minimum. All ready and valid outputs and all data are compared in every clock, so the order of
// searches and insertions and the documented times are checked too. gen_vs.py supplies clustered vectors with an index and the answers.
// The default run takes every test, with fewer random indexes. At the default size most of its vectors are copied into the memories, and
// the clearing and the scans of the whole memory step over the rows between the first and the last 16. +extended runs the long selection,
// in which everything goes through the ports and no row is left out.
`timescale 1ns/1ps

module vs_env #(
    parameter int ID = 0,
    parameter int E  = 2,
    parameter int W  = 8,
    parameter int AD = 32,
    parameter int CM = 4,
    parameter int K  = 4,
    parameter int NL = 8
) (
    input logic clk
);
    localparam int EB  = $clog2(E);
    localparam int FIX = E + K + $clog2(W) + EB + 7;        // clocks after the last address until the first result
    localparam int G   = W/4;
    localparam int LB  = $clog2(NL);

    logic        rst = 0, cfg_valid = 0, cfg_ready, cfg_we = 0, cfg_rvalid, l_valid = 0, l_ready, q_valid = 0, q_ready, m_valid, m_ready = 0, m_hit, m_last;
    logic [16:0] cfg_addr = 0;
    logic [31:0] cfg_wdata = 0, cfg_rdata, m_slot;
    logic [63:0] l_data = 0, q_data = 0;
    logic [47:0] m_score;

    vector_search #(.E(E), .W(W), .AD(AD), .CM(CM), .K(K), .NL(NL)) dut (.*);

    int checks = 0, errors = 0;
    task automatic err(input string s);
        errors++;
        if (errors <= 20) $display("env %0d @%0t ERROR %s", ID, $time, s);
        if (errors == 1000) begin $display("FAIL: env %0d stopped after 1000 errors", ID); $finish; end
    endtask

    // ---------------------------------------------------------------- model state
    shortint     mx [0:E*AD*W-1];               // elements, placed by ex()
    logic        live [0:E*AD-1];
    logic [7:0]  tag [0:E*AD-1];
    int          lbase [0:NL-1], lrows [0:NL-1];
    int          beats = 0, crows = 0;
    logic        up = 0, idle = 0, lastv = 0, lmid = 0, qmid = 0, rb = 0, wb = 0;
    logic [1:0]  full = 0;
    int          lcnt = 0, qcnt = 0, lslot = 0;
    longint      now = 0, tclr = 0, tidle = 0, tv = 0;
    logic        act = 0;                       // a search is under way
    shortint     qx [0:2*W*CM-1];
    logic [63:0] qh [0:1];
    int          nres = 0, oi = 0;
    int          rslot [0:K-1];
    longint      rscore [0:K-1];
    logic [2:1]  rv = 0;
    logic [31:0] rd [1:2];
    longint      smax = 0, smin = 0;
    // reach counters
    int n_ivf = 0, n_flat = 0, n_none = 0, n_short = 0, n_tie = 0, n_stall = 0, n_del = 0, n_ins = 0, n_passed = 0, n_few = 0, n_empty = 0, n_filt = 0, n_lw = 0, n_qw = 0;
    int n_hold [0:3][0:3];                      // clocks with a write held at the host port: [BEATS, CROWS, CLEAR, list table][cause]
    initial for (int i = 0; i < 16; i++) n_hold[i / 4][i % 4] = 0;

    // place of element j of slot s
    function automatic int ex(input int s, input int j);
        ex = ((s / E)*(beats + 1) + j / W)*E*W + (s % E)*W + j % W;
    endfunction

    // the best k of the live slots in the given rows, appended to the candidates; m: 1 = tags count
    localparam int NC = E*AD*((E*AD <= 1024) ? K : 2);      // small sizes: every list of a query may be the whole memory
    int     cs [0:NC-1];
    longint ck [0:NC-1];
    int     nc;
    task automatic scan(input int r0, input int nr, input logic tags);
        longint a, d;
        logic [63:0] h;
        h = qh[rb];
        for (int s = r0*E; s < (r0 + nr)*E; s++) if (live[s]) begin
            if (!tags || ((tag[s] ^ h[39:32]) & h[47:40]) == 0) begin
                a = 0;
                for (int j = 0; j < W*(beats + 1); j++)
                    if (h[48]) begin d = longint'(qx[int'(rb)*W*CM + j]) - longint'(mx[ex(s, j)]); a = a + d*d; end
                    else a = a - longint'(qx[int'(rb)*W*CM + j]) * longint'(mx[ex(s, j)]);
                if (nc == NC) err("bench: too many candidates");
                else begin cs[nc] = s; ck[nc] = a; nc++; end
            end else n_filt++;
        end
    endtask
    task automatic best(input int k);
        int b;
        nres = 0;
        while (nres < k && nres < nc) begin
            b = nres;
            for (int i = nres + 1; i < nc; i++) if (ck[i] < ck[b] || (ck[i] == ck[b] && cs[i] < cs[b])) b = i;
            rslot[nres] = cs[b]; rscore[nres] = ck[b];
            cs[b] = cs[nres]; ck[b] = ck[nres];
            if (nres > 0 && rscore[nres] == rscore[nres-1]) n_tie++;
            nres++;
        end
    endtask

    task automatic search();
        logic [63:0] h;
        int k, p, np, l, nl;
        int pl [0:K-1];
        longint t;
        h = qh[rb];
        k = int'(h[23:16]) + 1;
        np = int'(h[31:24]) + 1;
        t = now;
        if (h[49]) begin
            n_ivf++;
            nc = 0;
            scan(0, crows, 0);
            best(np);
            p = nres;
            for (int i = 0; i < p; i++) pl[i] = rslot[i];
            t = t + 5 + crows*(beats + 1) + FIX - 2 + ((p == np) ? p - 1 : p) + 1;
            if (p < np) n_few++;
        end else begin
            n_flat++;
            p = 1; pl[0] = int'(h[15:0]);
        end
        nc = 0; nl = 0;
        for (int i = 0; i < p; i++) begin
            l = pl[i];
            scan(lbase[l], lrows[l], 1);
            nl += lrows[l];
            if (lrows[l] == 0) n_empty++;
        end
        best(k);
        tv = (p == 0) ? t + 3 + EB - 1 + 0 : t + 5*p + nl*(beats + 1) + FIX - ((nres == 0) ? 1 : 0);
        if (nres == 0) n_none++;
        else if (nres < k) n_short++;
        for (int i = 0; i < nres; i++) begin
            if (rscore[i] > smax) smax = rscore[i];
            if (rscore[i] < smin) smin = rscore[i];
        end
        oi = 0;
    endtask

    // ---------------------------------------------------------------- monitor and model, one step per clock
    logic e_lr, e_qr, e_cr, e_mv, e_start, e_idle, e_last;
    int   nlast;
    always @(posedge clk) begin
        nlast   = (beats + 1)*G - 1;
        e_idle  = !act && now >= tidle;
        e_start = e_idle && !lmid && full[rb] && (lastv || !l_valid);
        e_lr    = lmid || (e_idle && !(full[rb] && lastv));
        e_qr    = !full[wb];
        e_cr    = e_idle && !lmid && full == 0 && !qmid && !l_valid && !q_valid;
        e_mv    = act && now >= tv;
        e_last  = oi + 1 >= nres;
        if (up) begin
            checks++;
            if (l_ready !== e_lr) err($sformatf("l_ready %b", l_ready));
            if (q_ready !== e_qr) err($sformatf("q_ready %b", q_ready));
            if (cfg_ready !== e_cr) err($sformatf("cfg_ready %b", cfg_ready));
            if (m_valid !== e_mv) err($sformatf("m_valid %b", m_valid));
            if (cfg_rvalid !== rv[2]) err($sformatf("cfg_rvalid %b", cfg_rvalid));
            if (rv[2]) begin
                checks++;
                if (cfg_rdata !== rd[2]) err($sformatf("read %h expected %h", cfg_rdata, rd[2]));
            end
            if (e_mv) begin
                checks++;
                if (nres == 0) begin
                    if ({m_hit, m_last, m_slot, m_score} !== {1'b0, 1'b1, 32'd0, 48'd0}) err($sformatf("empty answer: %b %b %0d %h", m_hit, m_last, m_slot, m_score));
                end else if ({m_hit, m_last, m_slot, m_score} !== {1'b1, e_last, 32'(rslot[oi]), 48'(rscore[oi])})
                    err($sformatf("result %0d of %0d: hit %b last %b slot %0d score %h, expected slot %0d score %h", oi, nres, m_hit, m_last, m_slot, m_score, rslot[oi], 48'(rscore[oi])));
            end
        end
        if (e_mv && !m_ready) n_stall++;
        if (l_valid && !e_lr) n_lw++;
        if (q_valid && !e_qr) n_qw++;
        if (up && cfg_valid && cfg_we && !e_cr && (act || now >= tidle) && (cfg_addr[16] || cfg_addr < 3)) begin
            int w;
            w = cfg_addr[16] ? 3 : int'(cfg_addr);
            if (qmid)             n_hold[w][0]++;       // query partly loaded
            if (full != 0 && !act) n_hold[w][1]++;      // query waiting
            if (act)              n_hold[w][2]++;       // search
            if (lmid)             n_hold[w][3]++;       // inside a vector
        end

        // host port
        rv = {rv[1], 1'b0};
        rd[2] = rd[1];
        if (cfg_valid && e_cr && !cfg_we) begin
            rv[1] = 1;
            rd[1] = cfg_addr[16] ? {16'(lrows[cfg_addr % NL]), 16'(lbase[cfg_addr % NL])} : (cfg_addr == 0) ? beats : (cfg_addr == 1) ? crows : 0;
        end
        // search
        if (e_start) begin
            search();
            act = 1;
            lastv = 0;
        end else if (e_mv && m_ready) begin
            if (e_last) begin
                act = 0; tidle = now + 2;
                full[rb] = 0; rb = !rb;
            end else oi++;
        end
        // vectors
        if (l_valid && e_lr) begin
            if (!lmid) begin
                if (full != 0) n_passed++;
                lslot = int'(l_data[31:0]);
                tag[lslot] = l_data[39:32];
                live[lslot] = !l_data[63];
                lcnt = 0;
                if (l_data[63]) begin lastv = 1; n_del++; end else lmid = 1;
            end else begin
                for (int i = 0; i < 4; i++) mx[ex(lslot, 4*lcnt + i)] = l_data[16*i +: 16];
                if (lcnt == nlast) begin lmid = 0; lastv = 1; n_ins++; end else lcnt++;
            end
        end
        // queries
        if (q_valid && e_qr) begin
            if (!qmid) begin qh[wb] = q_data; qmid = 1; qcnt = 0; end
            else begin
                for (int i = 0; i < 4; i++) qx[int'(wb)*W*CM + 4*qcnt + i] = q_data[16*i +: 16];
                if (qcnt == nlast) begin full[wb] = 1; wb = !wb; qmid = 0; end else qcnt++;
            end
        end
        if (cfg_valid && e_cr && cfg_we && !rst) begin
            if (cfg_addr[16]) begin lbase[cfg_addr % NL] = int'(cfg_wdata[15:0]); lrows[cfg_addr % NL] = int'(cfg_wdata[31:16]); end
            else if (cfg_addr == 0) beats = int'(cfg_wdata % CM);
            else if (cfg_addr == 1) crows = int'(cfg_wdata % (2*AD));
            else if (cfg_addr == 2) begin
                tidle = now + AD + 1;
                for (int s = 0; s < E*AD; s++) live[s] = 0;
            end
        end
        if (rst) begin
            up = 1; act = 0; lastv = 0; lmid = 0; qmid = 0; rb = 0; wb = 0; full = 0; rv = 0; beats = 0; crows = 0;
            tidle = now + AD + 1;
            for (int s = 0; s < E*AD; s++) live[s] = 0;
        end
        now++;
    end

    // ---------------------------------------------------------------- drivers (inputs change at the falling edge)
    int   p_ready = 100, lgap = 0, qgap = 0;    // percent
    logic abort = 0;
    always @(negedge clk) m_ready = ($urandom % 100) < p_ready;

    task automatic host(input logic we, input int a, input logic [31:0] d);
        if (!abort) begin
            cfg_valid = 1; cfg_we = we; cfg_addr = 17'(a); cfg_wdata = d;
            do @(posedge clk); while (cfg_ready !== 1'b1 && !abort);
            @(negedge clk) cfg_valid = 0;
            cfg_we = $urandom; cfg_addr = $urandom; cfg_wdata = $urandom;
        end
    endtask
    task automatic list(input int l, input int b, input int r); host(1, 65536 + l, {16'(r), 16'(b)}); endtask

    task automatic lword(input logic [63:0] d);
        while (($urandom % 100) < lgap) @(negedge clk);
        if (!abort) begin
            l_valid = 1; l_data = d;
            do @(posedge clk); while (l_ready !== 1'b1 && !abort);
            @(negedge clk) l_valid = 0;
            l_data = {$urandom, $urandom};
        end
    endtask
    task automatic qword(input logic [63:0] d);
        while (($urandom % 100) < qgap) @(negedge clk);
        if (!abort) begin
            q_valid = 1; q_data = d;
            do @(posedge clk); while (q_ready !== 1'b1 && !abort);
            @(negedge clk) q_valid = 0;
            q_data = {$urandom, $urandom};
        end
    endtask

    // kind 0: any elements, 1: small ones (many equal scores), 2: all -32768, 3: all 32767, 4: extremes at random, 5: zero but the last one
    function automatic logic [63:0] elems(input int kind, input logic last);
        case (kind)
            0: elems = {$urandom, $urandom};
            1: for (int i = 0; i < 4; i++) elems[16*i +: 16] = 16'($signed(int'($urandom % 3) - 1));
            2: elems = {4{16'h8000}};
            3: elems = {4{16'h7fff}};
            4: for (int i = 0; i < 4; i++) elems[16*i +: 16] = ($urandom % 2) ? 16'h7fff : 16'h8000;
            default: elems = last ? {16'h4000 + 16'($urandom % 4), 48'd0} : 64'd0;
        endcase
    endfunction
    task automatic insert(input int s, input logic [7:0] t, input int kind);
        lword({24'($urandom) & 24'h7fffff, t, 32'(s)});
        for (int i = 0; i < (beats + 1)*G && !abort; i++) lword(elems(kind, i == (beats + 1)*G - 1));
    endtask
    task automatic remove(input int s); lword({1'b1, 23'($urandom), 8'($urandom), 32'(s)}); endtask
    task automatic query(input int l, input int k, input int np, input logic [7:0] tv0, input logic [7:0] tm, input logic l2, input logic ivf, input int kind);
        qword({14'($urandom), ivf, l2, tm, tv0, 8'(np - 1), 8'(k - 1), 16'(l)});
        for (int i = 0; i < (beats + 1)*G && !abort; i++) qword(elems(kind, i == (beats + 1)*G - 1));
    endtask
    task automatic drain();
        do @(negedge clk); while (act || full != 0 || qmid || lmid || now < tidle + 3);
    endtask
    task automatic pulse_rst();
        rst = 1;
        @(negedge clk) rst = 0;
    endtask

    task automatic start_up();
        repeat (3) @(negedge clk);
        pulse_rst();
        for (int i = 0; i < 6; i++) host(0, i, 0);
        host(1, 0, $urandom); host(0, 0, 0);
        host(1, 1, AD); host(0, 1, 0);
        host(1, 1, AD - 1); host(0, 1, 0);
        host(1, 3, 5); host(1, 256, 7); host(1, 32768, 3);
        for (int i = 0; i < 4; i++) host(0, i, 0);
        for (int i = 0; i < NL; i++) list(i, i % AD, (AD < 32768) ? AD : 0);
        for (int i = 0; i < NL; i++) host(0, 65536 + i, 0);
        for (int i = 0; i < NL; i++) list(i, 0, 0);
    endtask

    // Random index: NL lists of random size behind the centroids, then insertions, deletions, queries and pauses side by side
    task automatic random_runs(input int n, input int nq);
        int rows, r, c, kind;
        for (int i = 0; i < n; i++) begin
            drain();
            c = (i % 3 == 0) ? CM : 1 + $urandom % CM;
            host(1, 2, 0);
            host(1, 0, c - 1);
            rows = AD / c;
            r = 1 + $urandom % ((NL/E > 1) ? NL/E : 1);         // rows of centroids
            if (r > rows) r = rows;
            if (i % 4 == 1) r = (NL/E < rows) ? NL/E : rows;
            host(1, 1, r);
            c = r;
            for (int l = 0; l < NL; l++) begin
                r = (l == NL - 1 || $urandom % 4 == 0) ? rows - c : $urandom % (rows/4 + 2);
                if (r > rows - c) r = rows - c;
                if (i % 5 == 4) list(l, 0, rows);               // every list is the whole memory
                else begin list(l, (r == 0) ? 0 : c, r); c += r; end
            end
            kind = i % 5 % 3;                                   // 0, 1, 2
            if (kind == 2) kind = 4;
            lgap = 0; qgap = 0; p_ready = 100;
            for (int s = 0; s < E*rows; s++) if ($urandom % 8 != 0) insert(s, $urandom, kind);
            for (int m = 0; m < 3; m++) begin
                p_ready = (m == 0) ? 100 : (m == 1) ? 50 : 15;
                qgap    = (m == 1) ? 70 : 0;
                lgap    = (m == 0) ? 0 : (m == 1) ? 60 : 97;
                fork
                    for (int j = 0; j < nq; j++)
                        query($urandom % NL, 1 + $urandom % K, 1 + $urandom % K, $urandom, ($urandom % 2) ? 8'(1 << ($urandom % 8)) : ($urandom % 4 == 0) ? 8'hff : 8'h00,
                              $urandom, $urandom % 3 != 0, kind);
                    for (int j = 0; j < 3*nq; j++)
                        if ($urandom % 3 == 0) remove($urandom % (E*rows)); else insert($urandom % (E*rows), $urandom, kind);
                join
            end
            p_ready = 100; qgap = 0; lgap = 0;
            drain();
        end
    endtask

    // largest scores of both metrics and signs at the longest vectors, against slots in every engine
    task automatic extremes();
        drain();
        host(1, 2, 0); host(1, 0, CM - 1); host(1, 1, 1);
        for (int s = 0; s < 4*E && s < E*(AD/CM); s++) insert(s, 8'(s), 2 + (s % 7) % 4);
        for (int l = 0; l < NL; l++) list(l, 0, (AD/CM < 4) ? AD/CM : 4);
        for (int i = 0; i < 16; i++) query(0, K, 1, 0, 0, i[0], i[3], 2 + (i >> 1) % 4);
        // the farthest vectors as the only ones, so that the largest scores come out
        for (int v = 2; v < 4; v++) begin
            drain();
            host(1, 2, 0);
            for (int s = 0; s < E; s++) insert(s, 0, v);
            query(0, K, 1, 0, 0, 1, 0, 5 - v);
            query(0, K, 1, 0, 0, 0, 0, 5 - v);
        end
        drain();
        checks++;
        if (smax != longint'(W*CM)*65535*65535 || smin != -(longint'(W*CM) << 30)) err("the extreme scores did not occur");
    endtask

    // no centroid, fewer than asked for, nothing left by the filter, every bit of the mask, an empty list
    task automatic corners();
        drain();
        host(1, 2, 0); host(1, 0, 0); host(1, 1, 0);
        for (int l = 0; l < NL; l++) list(l, 1, 2);
        query(1, K, 2, 0, 0, 1, 1, 0);                      // CROWS = 0
        query(1, K, 2, 0, 0, 1, 0, 0);                      // nothing live
        drain();
        host(1, 1, 1);
        query(0, K, K, 0, 0, 0, 1, 0);                      // no centroid is live
        for (int s = E; s < 3*E; s++) insert(s, 8'(1 << (s % 8)), 0);
        query(0, K, K, 0, 0, 0, 1, 0);
        insert(0, 0, 0);
        query(0, K, K, 0, 0, 0, 1, 0);                      // one centroid
        query(0, K, 1, 0, 0, 0, 1, 0);
        for (int b = 0; b < 8; b++) begin
            query(1, K, 1, 8'(1 << b), 8'(1 << b), b[0], 0, 0);
            query(1, K, 1, 0, 8'(1 << b), b[0], 0, 0);
            query(1, 1, 1, 8'(1 << b), 8'hff, b[0], 1, 0);
        end
        drain();
        list(2, 0, 0);
        query(2, 1, 1, 0, 0, 0, 0, 0);
        query(1, 1, 1, 0, 0, 0, 0, 0);                      // straight behind an empty one
        drain();
        // a vector written or deleted straight before a search, and CLEAR straight after an insertion
        for (int i = 0; i < 24; i++) begin
            fork
                query(1, K, 1, 0, 0, i[0], 0, 0);
                begin
                    repeat (i % (G + 4)) @(negedge clk);
                    if (i % 3 == 2) remove(E + i % (2*E)); else insert(E + i % (2*E), 0, 0);
                    if (i % 4 == 3) insert(E + (i + 1) % (2*E), 0, 0);
                end
            join
            drain();
        end
        for (int i = 0; i < 6; i++) begin
            insert(i % 2 ? E*AD - 1 - i : i, 0, 0);
            repeat (i / 2) @(negedge clk);
            host(1, 2, 0);
            list(3, 0, AD);
            query(3, K, 1, 0, 0, 1, 0, 0);
            drain();
        end
    endtask

    // one-clock reset at every clock of a run; memories keep the list table only; then a new index at once
    task automatic reset_sweep(input int len, input int inc);
        for (int d = 1; d <= len; d += inc) begin
            drain();
            host(1, 0, CM - 1); host(1, 1, 1);
            for (int l = 0; l < NL; l++) list(l, 1, 2);
            for (int s = 0; s < 3*E; s++) if (s != 1) insert(s, 0, 0);
            fork
                while (!abort) query(0, K, 2, 0, 0, $urandom, d[0], 0);
                begin
                    repeat (d % 7) @(negedge clk);
                    while (!abort) begin insert($urandom % (3*E), 0, 0); repeat ($urandom % 40) if (!abort) @(negedge clk); end
                end
                begin
                    p_ready = d[1] ? 100 : 40;
                    repeat (d) @(negedge clk);
                    rst = 1; abort = 1;
                    @(negedge clk) rst = 0;
                end
            join
            abort = 0;
            cfg_valid = 0; l_valid = 0; q_valid = 0;
            p_ready = 100;
            // BEATS is 0 again; a query that waits for the end of the sweep, then vectors
            if (d % 3 == 0) begin query(1, K, 1, 0, 0, 1, 0, 0); insert(E, 0, 0); end
            if (d % 3 == 1) begin insert(E + 1, 0, 0); query(1, K, 1, 0, 0, 1, 0, 0); end
            if (d % 3 == 2) begin query(0, K, 2, 0, 0, 0, 1, 0); drain(); host(0, 0, 0); host(0, 1, 0); end      // registers at 0
            query(2, K, 1, 0, 0, 0, 0, 0);
        end
        drain();
    endtask

    // list table: a write taken in the clock before a reset counts, one offered together with the reset does not
    task automatic reset_writes();
        for (int i = 0; i < 8; i++) begin
            drain();
            list(3, 1 + i % 2, 1);
            rst = 1; cfg_valid = (i < 6); cfg_we = 1; cfg_addr = 17'h10003; cfg_wdata = {16'd1, 16'd4};
            repeat (1 + i % 3) @(negedge clk);
            rst = 0; cfg_valid = 0;
            host(0, 17'h10003, 0);
            for (int s = 0; s < 5*E; s++) insert(s, 0, 0);
            query(3, K, 1, 0, 0, i[0], 0, 0);
        end
        drain();
    endtask

    // a read taken one or two clocks before a reset, or offered together with it, gives no answer
    task automatic reset_reads();
        for (int i = 0; i < 12; i++) begin
            drain();
            cfg_valid = 1; cfg_we = 0; cfg_addr = i[0] ? 17'h10003 : 17'd1;
            @(negedge clk) cfg_valid = (i / 2) % 3 == 2;
            if ((i / 2) % 3 == 1) @(negedge clk);
            pulse_rst();
            cfg_valid = 0;
            repeat (4) @(negedge clk);
            host(0, 17'h10003, 0);
        end
        drain();
    endtask

    // a register write offered together with a reset is lost, and a reset during the clearing starts it again
    task automatic reset_regs();
        for (int i = 0; i < 12; i++) begin
            drain();
            rst = 1; cfg_valid = 1; cfg_we = 1; cfg_addr = 17'(i % 2); cfg_wdata = i[0] ? 32'(1 + i) : 32'(CM - 1);
            @(negedge clk) rst = 0;
            cfg_valid = 0;
            if (i >= 4) begin
                repeat (i * AD / 12) @(negedge clk);
                pulse_rst();
            end
            host(0, 0, 0); host(0, 1, 0);
        end
        drain();
    endtask

    // Writes that are offered while the design is at work and held until they are taken: they must not act on what is under way. Each is
    // followed by searches that depend on the new value. ph 0: a query is being loaded, 1: a query waits for the end of a vector,
    // 2: a search runs and the next query comes in, 3: a vector is being transferred
    task automatic held_writes(input int n);
        int w, ph, d, l;
        for (int i = 0; i < n; i++) begin
            w  = i % 4;
            ph = (i / 4) % 4;
            d  = i / 16;
            if (w == 0) ph = 2*(ph % 2);                        // BEATS may change only while no vector is live
            l  = d % E;
            drain();
            host(1, 2, 0); host(1, 0, (w == 0 && d % 2 == 0) ? 0 : CM - 1); host(1, 1, 1);
            for (int j = 0; j < NL; j++) list(j, 1, 2);
            if (w != 0) for (int s = 0; s < 3*E; s++) insert(s, 0, 0);
            drain();
            fork
                begin                                           // queries
                    if (ph == 1) while (!lmid) @(negedge clk);
                    if (ph != 3) query(l, K, K, 0, 0, i[4], w == 1 || i[5], 0);
                    if (ph == 2) query(l, K, K, 0, 0, i[4], w == 1 || !i[5], 0);
                end
                if (ph == 1) begin                              // a vector that stops until the query is complete
                    lword({24'd0, 8'd0, 32'(E + l)});
                    while (full == 0) @(negedge clk);
                    repeat (d + 3) @(negedge clk);
                    for (int j = 0; j < (beats + 1)*G; j++) lword(elems(0, 0));
                end else if (ph == 3) insert(E + l, 0, 0);
                begin                                           // the write
                    case (ph)
                        0:       while (!qmid) @(negedge clk);
                        1:       while (full == 0) @(negedge clk);
                        2:       while (!act) @(negedge clk);
                        default: while (!lmid) @(negedge clk);
                    endcase
                    repeat (d % ((ph == 2) ? 16 : 3)) @(negedge clk);
                    case (w)
                        0:       host(1, 0, (d % 2 == 0) ? CM - 1 : 0);
                        1:       host(1, 1, 0);
                        2:       host(1, 2, 0);
                        default: list(l, 2, 1);
                    endcase
                end
            join
            drain();
            host(0, (w == 3) ? 65536 + l : w, 0);
            query(l, K, K, 0, 0, i[4], 0, 0);
            query(l, K, K, 0, 0, i[4], 1, 0);
        end
        drain();
    endtask

    // the index of gen_vs.py; needs E = 4, W = 16, CM >= 2, K >= 8, NL >= 8
    task automatic reference();
        logic [63:0] rf [0:3369];                      // all words of the file
        int p, nl, nv, nq, k, bad, h0;
        for (int i = 0; i < 3370; i++) rf[i] = 64'hx;
        $readmemh("vs_ref.hex", rf);
        nl = int'(rf[0][15:0]); nv = int'(rf[0][31:16]); nq = int'(rf[0][47:32]);
        checks++;
        if (rf[rf[0][63:48]] !== {32'h600dc0de, 16'd0, rf[0][63:48]}) err("vs_ref.hex is damaged");
        drain();
        host(1, 2, 0); host(1, 0, 1); host(1, 1, 2);
        p = 1;
        for (int l = 0; l < nl; l++) begin host(1, 65536 + l, rf[p][31:0]); p++; end
        for (int v = 0; v < nv; v++) for (int i = 0; i < 9; i++) begin lword(rf[p]); p++; end
        drain();
        bad = 0; k = 0;
        for (int i = 0; i < nq; i++) begin
            h0 = p;
            fork
                for (int j = 0; j < 9; j++) qword(rf[h0 + j]);
                begin
                    p = h0 + 9;
                    for (int j = 0; j <= int'(rf[h0][23:16]); j++) begin
                        do @(posedge clk); while (!(m_valid && m_ready));
                        checks++; k++;
                        if ({m_last, m_slot[14:0], m_score} !== rf[p]) begin bad++; err($sformatf("query %0d result %0d differs from python", i, j)); end
                        p++;
                    end
                end
            join
        end
        drain();
        $display("env %0d: index of %0d lists and %0d vectors, %0d queries, %0d results, %0d wrong", ID, nl, nv, nq, k, bad);
    endtask

    // full size: the elements of some rows at both ends of the memory
    task automatic full_size();
        int c, rows;
        drain();
        for (int m = 0; m < 2; m++) begin
            c = m ? CM : 6;                                     // 1024 and 384 elements
            rows = AD / c;
            host(1, 2, 0); host(1, 0, c - 1); host(1, 1, 3);
            p_ready = m ? 100 : 40;
            for (int l = 0; l < NL; l++) list(l, (l % 2) ? rows - 1 - l % 5 : 3 + l % 7, 1 + l % ((l % 2) ? 1 + l % 5 : 4));
            for (int s = 0; s < 3*E; s++) insert(s, $urandom, 0);
            for (int i = 0; i < 12*E; i++) begin
                insert(3*E + i, $urandom, 0);
                if (i < 6*E) insert(E*rows - 1 - i, $urandom, 0);
            end
            fork
                for (int i = 0; i < 12; i++) query($urandom % NL, (i % 2) ? K : 1 + $urandom % K, 1 + $urandom % K, $urandom, (i % 3 == 0) ? 8'h01 : 8'h00, i[0], i % 4 != 0, 0);
                for (int i = 0; i < 24; i++) if (i % 3 == 0) remove($urandom % (12*E)); else insert(E*rows - 1 - $urandom % (6*E), $urandom, 0);
            join
        end
        extremes();
        // every row of the memory once
        host(1, 2, 0); host(1, 0, 0); list(NL - 1, 0, AD);
        for (int i = 0; i < 200; i++) insert($urandom % (E*AD), 0, 0);
        query(NL - 1, K, 1, 0, 0, 1, 0, 0);
        query(NL - 1, K, 1, 0, 0, 0, 0, 0);
        drain();
        // reset in the middle of such a scan; the list table stays, the old vectors must not be found
        query(NL - 1, K, 1, 0, 0, 1, 0, 0);
        repeat (AD/2) @(negedge clk);
        pulse_rst();
        for (int i = 0; i < 20; i++) insert($urandom % (E*AD), 0, 0);
        query(NL - 1, K, 1, 0, 0, 1, 0, 0);
        drain();
    endtask

    // shortcuts for the default size: vectors copied into rows pr0 .. pr0+pnr-1, live bits of the rows between cleared
    int   pr0 = 0, pnr = 0;
    event ev_put, ev_wipe;
    genvar ge, gg;
    generate for (ge = 0; ge < E; ge = ge + 1) begin : g_put
        for (gg = 0; gg < G; gg = gg + 1) begin : g_w
            always @(ev_put) for (int a = pr0*(beats + 1); a < (pr0 + pnr)*(beats + 1); a++)
                for (int i = 0; i < 4; i++) dut.g_eng[ge].eng.g_mem[gg].mem[a][16*i +: 16] = mx[(a*E + ge)*W + 4*gg + i];
        end
        longint l2;
        always @(ev_put) for (int r = pr0; r < pr0 + pnr; r++) begin
            l2 = 0;
            for (int j = 0; j < W*(beats + 1); j++) l2 = l2 + longint'(mx[ex(r*E + ge, j)]) * longint'(mx[ex(r*E + ge, j)]);
            dut.g_eng[ge].eng.slots[r] = {live[r*E + ge], tag[r*E + ge], l2[30 + $clog2(W*CM) : 0]};
        end
        always @(ev_wipe) for (int r = 16; r < AD - 16; r++) dut.g_eng[ge].eng.slots[r] = '0;
    end endgenerate
    task automatic put_rows(input int r0, input int nr, input int kind);
        logic [63:0] d;
        for (int s = r0*E; s < (r0 + nr)*E; s++) begin
            live[s] = 1; tag[s] = $urandom;
            for (int j = 0; j < W*(beats + 1); j += 4) begin
                d = elems(kind, 0);
                for (int i = 0; i < 4; i++) mx[ex(s, j + i)] = d[16*i +: 16];
            end
        end
        pr0 = r0; pnr = nr;
        ->ev_put;
        @(negedge clk);
    endtask
    // the clearing goes on with the last 16 rows after the first 16
    task automatic skip_clear();
        while (!(dut.state == 0 && dut.swp == 16)) @(negedge clk);
        ->ev_wipe;
        dut.swp = AD - 16;
        tidle = tidle - (AD - 32);
        @(negedge clk);
    endtask
    // the same for a scan of the whole memory with one clock per row; no vector is live in the rows between
    task automatic skip_scan();
        while (!(dut.state == 7 && dut.srow == 16)) @(negedge clk);
        dut.srow = dut.srow + (AD - 32); dut.sa = dut.sa + (AD - 32); dut.left = dut.left - (AD - 32);
        tv = tv - (AD - 32);
        @(negedge clk);
    endtask
    task automatic scan_all(input int l, input logic l2);
        fork
            query(l, K, 1, 0, 0, l2, 0, 0);
            skip_scan();
        join
    endtask

    // full size, short form
    task automatic full_brief();
        int rows, b, n;
        repeat (3) @(negedge clk);
        pulse_rst();
        skip_clear();
        for (int i = 0; i < 4; i++) host(0, i, 0);
        host(1, 1, AD); host(0, 1, 0);
        for (int i = 0; i <= LB; i++) list((1 << i) - 1, 77*i, i + 1);
        for (int i = 0; i <= LB; i++) host(0, 65536 + (1 << i) - 1, 0);
        for (int i = 0; i < LB; i++) host(1, 65536 + (1 << i), $urandom);
        for (int i = 0; i < LB; i++) host(0, 65536 + (1 << i), 0);
        host(1, 1, AD - 1); host(0, 1, 0);
        // 128 elements, two rows of centroids; the lists 0 .. 31 lie at both ends of the memory and in rows with one bit of the number set
        host(1, 0, 1); host(1, 1, 2);
        rows = AD/2;
        for (int l = 0; l < 32; l++) begin
            b = (l < 8) ? 2 + l : (l < 17) ? 16 << (l - 8) : (l < 24) ? rows - 1 - l % 4 : 2 + l % 5;
            n = (l < 17) ? 1 : 1 + l % 2;
            list(l, b, (l == 5) ? 0 : n);
        end
        put_rows(0, 10, 0);
        for (int i = 0; i < 9; i++) put_rows(16 << i, 1, 0);
        put_rows(rows - 4, 4, 0);
        p_ready = 40;
        fork
            begin
                query(0, K, K, 0, 0, 1, 1, 0);                      // every list
                query(17 + $urandom % 4, K, 1, 0, 8'h01, 0, 0, 0);
            end
            begin
                insert(E*rows - 1, $urandom, 0); remove(3); insert(2*E + 5, $urandom, 0); insert(E*(rows - 2) + 8, $urandom, 0);
                remove(E*rows - 2);
            end
        join
        drain();
        p_ready = 100;
        // 1024 elements: the largest scores, with one vector that came through the port
        host(1, 2, 0); skip_clear();
        host(1, 0, CM - 1); list(0, 0, 2);
        put_rows(0, 1, 3);
        insert(E + 9, 0, 2);
        query(0, K, 1, 0, 0, 1, 0, 2);
        query(0, K, 1, 0, 0, 0, 0, 2);
        drain();
        checks++;
        if (smax != longint'(W*CM)*65535*65535 || smin != -(longint'(W*CM) << 30)) err("the extreme scores did not occur");
        // 64 elements: the whole memory, then a reset during such a scan; the old vectors must not be found
        host(1, 2, 0); skip_clear();
        host(1, 0, 0); list(NL - 1, 0, AD); list(NL - 2, 1, AD - 1);
        // all K = 32 results from one engine, which needs every cell of its chain
        for (int i = 0; i < 32; i++) begin
            n = ((i < 16) ? i : AD - 32 + i)*E + 5;
            live[n] = 1; tag[n] = $urandom;
            for (int j = 0; j < W; j++) mx[ex(n, j)] = $urandom;
        end
        pr0 = 0;       pnr = 16; ->ev_put; @(negedge clk);
        pr0 = AD - 16; pnr = 16; ->ev_put; @(negedge clk);
        scan_all(NL - 1, 1);
        drain();
        // one more vector in every engine, each in another row; none of them may be left after the reset below
        for (int i = 0; i < 16; i++) insert(((i % 2) ? AD - 1 - i : i)*E + i % E, $urandom, 0);
        scan_all(NL - 2, 0);                                        // all rows but the first
        drain();
        query(NL - 1, K, 1, 0, 0, 1, 0, 0);
        while (!act) @(negedge clk);
        repeat (40) @(negedge clk);
        pulse_rst();
        skip_clear();
        insert(E*AD - 7, 0, 0); insert(4, 0, 0);
        scan_all(NL - 1, 1);
        drain();
        // index with centroids up to row 63: the lists 21, 53, .. 1013 have every pattern in the upper five bits of the number, so a
        // wrong bit names another list of the set; one row each, from the last row of the memory downwards, with many equal scores
        host(1, 2, 0); skip_clear();
        host(1, 1, NL/E);
        for (int i = 0; i < 32; i++) begin
            n = 32*i + 21;
            live[n] = 1; tag[n] = $urandom;
            for (int j = 0; j < W; j++) mx[ex(n, j)] = int'($urandom % 3) - 1;
            list(n, AD - 1 - 511*i, 1);
        end
        pr0 = 0; pnr = NL/E; ->ev_put; @(negedge clk);
        for (int i = 0; i < 32; i++) put_rows(AD - 1 - 511*i, 1, 1);
        query(0, K, K, 0, 0, 0, 1, 5);
        drain();
        host(1, 1, NL/E - 1);                                       // without the last centroid
        query(0, 20, 5, 8'h02, 8'h02, 1, 1, 0);
        drain();
        // 1024 random elements in the last rows, one vector through the port
        host(1, 2, 0); skip_clear();
        host(1, 0, CM - 1); list(NL/2 + 1, AD/CM - 2, 2);
        put_rows(AD/CM - 2, 2, 0);
        insert(E*(AD/CM - 1) + 7, 0, 0);
        query(NL/2 + 1, K, 1, 0, 0, 1, 0, 0);
        drain();
    endtask

    task automatic report(input int cov);
        drain();
        repeat (6) @(negedge clk);
        $display("env %0d: E=%0d W=%0d AD=%0d CM=%0d K=%0d NL=%0d: %0d checks %0d errors; %0d index and %0d list searches, %0d without result, %0d short, %0d with few centroids, %0d empty lists",
                 ID, E, W, AD, CM, K, NL, checks, errors, n_ivf, n_flat, n_none, n_short, n_few, n_empty);
        $display("env %0d: %0d insertions, %0d deletions, %0d before a waiting query; %0d ties, %0d filtered; waits: output %0d vectors %0d queries %0d; scores %0d .. %0d",
                 ID, n_ins, n_del, n_passed, n_tie, n_filt, n_stall, n_lw, n_qw, smin, smax);
        $display("env %0d: clocks with a write held, by query loaded/waiting/search/vector: BEATS %0d %0d %0d %0d, CROWS %0d %0d %0d %0d, CLEAR %0d %0d %0d %0d, list table %0d %0d %0d %0d",
                 ID, n_hold[0][0], n_hold[0][1], n_hold[0][2], n_hold[0][3], n_hold[1][0], n_hold[1][1], n_hold[1][2], n_hold[1][3],
                 n_hold[2][0], n_hold[2][1], n_hold[2][2], n_hold[2][3], n_hold[3][0], n_hold[3][1], n_hold[3][2], n_hold[3][3]);
        if (cov) for (int i = 0; i < 16; i++) if (i != 3 && n_hold[i / 4][i % 4] == 0) err("coverage of held writes");
        if (cov) if (n_none < 5 || n_short < 5 || n_few < ((K > 2) ? 5 : 2) || n_empty < 5 || n_passed < 20 || n_tie < 20 || n_filt < 20 || n_stall < 100 || n_lw < 100 || n_qw < 100) err("coverage");
    endtask
endmodule

module tb_vector_search;
    logic clk = 0;
    logic [5:0] on = 6'b000001;                  // only one instance is clocked at a time
    always #5 clk = !clk;
    wire clk1 = clk & on[0], clk2 = clk & on[1], clk3 = clk & on[2], clk4 = clk & on[3], clk5 = clk & on[4], clk6 = clk & on[5];

    vs_env #(.ID(1), .E(2),  .W(8),  .AD(32),    .CM(4),  .K(4),  .NL(8))    e1 (.clk(clk1));
    vs_env #(.ID(2), .E(4),  .W(4),  .AD(64),    .CM(1),  .K(2),  .NL(16))   e2 (.clk(clk2));     // smallest W and K, one clock per vector
    vs_env #(.ID(3), .E(4),  .W(16), .AD(256),   .CM(4),  .K(8),  .NL(16))   e3 (.clk(clk3));
    vs_env #(.ID(4), .E(16), .W(64), .AD(16384), .CM(16), .K(32), .NL(1024)) e4 (.clk(clk4));     // the defaults of the design
    vs_env #(.ID(5), .E(8),  .W(8),  .AD(32),    .CM(8),  .K(16), .NL(16))   e5 (.clk(clk5));
    vs_env #(.ID(6), .E(2),  .W(4),  .AD(4),     .CM(4),  .K(16), .NL(8))    e6 (.clk(clk6));     // CM = AD, NL = E*AD, K above the number of slots

    task automatic sw(input logic [5:0] n);
        @(negedge clk);
        #1 on = n;
        @(negedge clk);
    endtask

    int checks, errors;
    bit extended;
    initial begin
        extended = $test$plusargs("extended");
        e1.start_up();
        e1.random_runs(extended ? 30 : 8, 12);
        e1.extremes();
        e1.corners();
        e1.reset_sweep(240, 1);
        e1.reset_writes();
        e1.reset_reads();
        e1.reset_regs();
        e1.held_writes(extended ? 256 : 96);
        e1.report(1);

        sw(6'b000010);
        e2.start_up();
        e2.random_runs(extended ? 20 : 6, 12);
        e2.extremes();
        e2.corners();
        e2.reset_sweep(120, extended ? 1 : 3);
        e2.held_writes(extended ? 128 : 32);
        e2.report(1);

        sw(6'b000100);
        e3.start_up();
        e3.reference();
        e3.random_runs(extended ? 8 : 2, extended ? 10 : 4);
        e3.extremes();
        e3.report(0);

        sw(6'b010000);
        e5.start_up();
        e5.random_runs(extended ? 12 : 1, extended ? 10 : 4);
        e5.extremes();
        e5.corners();
        e5.held_writes(extended ? 64 : 4);
        e5.report(0);

        sw(6'b100000);
        e6.start_up();
        e6.random_runs(extended ? 40 : 5, 10);
        e6.extremes();
        e6.report(0);

        sw(6'b001000);
        if (extended) begin
            e4.start_up();
            e4.full_size();
        end else e4.full_brief();
        e4.report(0);

        checks = e1.checks + e2.checks + e3.checks + e4.checks + e5.checks + e6.checks;
        errors = e1.errors + e2.errors + e3.errors + e4.errors + e5.errors + e6.errors;
        if (errors == 0) $display("PASS (%0d checks)", checks);
        else             $display("FAIL: %0d errors in %0d checks", errors, checks);
        $finish;
    end
    initial begin
        #100ms;
        $display("FAIL: timeout");
        $finish;
    end
endmodule
