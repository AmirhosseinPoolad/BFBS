// Self-checking bench for lpm_router.
//
// Reference: a plain list of routes. Every lookup is answered by a scan over the whole list, and the nodes the trie
// needs are derived from the list alone (a node exists where at least one route continues), which predicts
// NO_SPACE and nodes_used. The model follows the configuration pins, not the design.
//
// Checked in every clock: result valid exactly LATENCY clocks after each lookup and at no other time, tag, hit, next
// hop, length; cfg_ready and lk_ready; held response; at each response status, next hop, route and node counts.
// While an update is under way a result may equal the table before or after it, nothing else, and for a key that
// is looked up repeatedly the change happens once. As soon as the response is out only the new table counts.
//
// The default run has every operation and status in all four sizes, every prefix length of both families, every level filled
// in the size with the 4-bit root, a node with all its uses in the other three, and fewer random operations and reset
// instants than the long run; every clock of a short insert and delete is still hit by a reset, apart from the wait for the
// lookups under way. At the default size the first level of 512 nodes is filled up to the refusal, and the bench presets the
// middle of the memories and moves the clearing after the reset over it. The long run (about an hour) does everything in every
// size, with nothing preset:
//   iverilog -g2012 -s tb_lpm_router -Ptb_lpm_router.EXTENDED=1 -o lpm.vvp lpm_router.sv tb_lpm_router.sv && vvp -n lpm.vvp
`timescale 1ns/1ps

module lpm_bench #(
    parameter int ROOT_W = 8,
    parameter int NB_A   = 4,
    parameter int NB_B   = 4,
    parameter int NB_C   = 3,
    parameter int NH_W   = 10,
    parameter int TAG_W  = 8,
    parameter int ID     = 0,
    parameter int BIG    = 0,        // default-size run: directed parts only
    parameter int RESETS = 0,        // sweep of one-clock resets, 1: every clock, n: every n-th (n odd)
    parameter bit FAST   = 0,        // the short selection
    parameter int KDENSE = 1,        // FAST: the IPv6 level that gets a node with all its uses, 0: none
    parameter int OPS    = 1000,     // random operations per phase
    parameter int M      = 1024      // routes the model can hold
) (
    output logic done,
    output int   errs,
    output int   checks
);
    localparam int LEVELS  = (128 - ROOT_W) / 4;
    localparam int LATENCY = 2 * LEVELS + 4;
    localparam int MAXNB   = (NB_A >= NB_B && NB_A >= NB_C) ? NB_A : (NB_B >= NB_C) ? NB_B : NB_C;
    localparam int CLEAR   = (ROOT_W + 2 > MAXNB + 5) ? (1 << (ROOT_W + 2)) : (1 << (MAXNB + 5));
    localparam int OPLIMIT = 4 * (1 << ROOT_W) + 2000;

    logic             clk, rst;
    logic             lk_valid, lk_ready, lk_v6;
    logic [127:0]     lk_key;
    logic [TAG_W-1:0] lk_tag;
    logic             res_valid, res_hit;
    logic [TAG_W-1:0] res_tag;
    logic [NH_W-1:0]  res_nh;
    logic [7:0]       res_len;
    logic             cfg_valid, cfg_ready;
    logic [2:0]       cfg_addr;
    logic [31:0]      cfg_data;
    logic             rsp_valid;
    logic [2:0]       rsp_status;
    logic [NH_W-1:0]  rsp_nh;
    logic [21:0]      routes_v4, routes_v6, nodes_used;

    lpm_router #(.ROOT_W(ROOT_W), .NB_A(NB_A), .NB_B(NB_B), .NB_C(NB_C), .NH_W(NH_W), .TAG_W(TAG_W)) dut (.*);

    initial begin
        clk = 1'b0;
        while (done !== 1'b1) #5 clk = ~clk;
    end

    task automatic fail(input string what);
        errs = errs + 1;
        if (errs <= 12) $display("[%0d] ERROR t=%0t %s", ID, $time, what);
    endtask

    function automatic logic [127:0] mask(input int n);
        mask = (n <= 0) ? 128'd0 : ({128{1'b1}} << (128 - n));
    endfunction
    function automatic int cap(input int k);                          // nodes of level k
        int last_bit;
        last_bit = ROOT_W + 4 * k;
        cap = 1 << ((last_bit > 64) ? NB_C : (last_bit > 32) ? NB_B : NB_A);
    endfunction
    function automatic logic [127:0] rnd128();
        rnd128 = {$urandom, $urandom, $urandom, $urandom};
    endfunction
    function automatic int rnd(input int n);
        rnd = int'($urandom & 32'h7fffffff) % n;
    endfunction

    // -------------------------------------------------------------------------------------------------- model
    logic [127:0]    mp [0:M-1];
    logic [127:0]    mm [0:M-1];
    logic            mf [0:M-1];
    int              ml [0:M-1];
    logic [NH_W-1:0] mn [0:M-1];
    int              mcount, m4, m6, mnodes;
    int              used [0:63];
    logic            miss [0:63];

    logic [127:0]    w_prefix;                                        // prefix words as written on the pins
    logic            pend;                                            // command taken, no response yet
    int              pend_age;
    logic            p_chg, p_del, p_f;
    logic [127:0]    p_p, p_m;
    int              p_l, p_idx, p_stat;
    logic [NH_W-1:0] p_n, p_get;

    int              n_stat [0:4];
    int              n_old, n_new, n_same, n_hot;

    function automatic int find_route(input logic f, input logic [127:0] p, input int l);
        find_route = -1;
        for (int i = 0; i < mcount; i++)
            if (ml[i] == l && mf[i] == f && mp[i] == p) find_route = i;
    endfunction

    // does a route other than `skip` need the node of level k on the path of p?
    function automatic logic node_needed(input int k, input logic f, input logic [127:0] p, input int skip);
        logic [127:0] mk;
        int above;
        above = ROOT_W + 4 * (k - 1);
        mk = mask(above);
        node_needed = 1'b0;
        for (int i = 0; i < mcount && !node_needed; i++)
            if (i != skip && ml[i] > above && mf[i] == f && ((mp[i] ^ p) & mk) == 128'd0) node_needed = 1'b1;
    endfunction

    task automatic take_command(input logic [31:0] d);
        logic [1:0] op;
        logic room;
        op     = d[1:0];
        p_f    = d[2];
        p_l    = int'(d[15:8]);
        p_n    = d[16 +: NH_W];
        p_chg  = 1'b0;
        p_del  = 1'b0;
        p_get  = '0;
        p_m    = mask(p_l);
        p_p    = w_prefix & p_m;
        p_idx  = -1;
        pend   = 1'b1;
        pend_age = 0;
        for (int k = 0; k < 64; k++) miss[k] = 1'b0;
        if (op == 2'd3 || p_l > (p_f ? 128 : 32)) p_stat = 4;
        else begin
            p_idx = find_route(p_f, p_p, p_l);
            if (op == 2'd0) begin
                p_chg = 1'b1;
                if (p_idx >= 0) p_stat = 1;
                else begin
                    room = 1'b1;
                    for (int k = 1; k <= LEVELS; k++)
                        if (p_l > ROOT_W + 4 * (k - 1)) begin
                            miss[k] = !node_needed(k, p_f, p_p, -1);
                            if (miss[k] && used[k] == cap(k)) room = 1'b0;
                        end
                    p_stat = room ? 0 : 3;
                    p_chg  = room;
                    if (room && mcount == M) begin
                        fail("model list full");
                        p_chg = 1'b0;
                    end
                end
            end else if (p_idx < 0) p_stat = 2;
            else begin
                p_stat = 0;
                if (op == 2'd1) begin
                    p_chg = 1'b1;
                    p_del = 1'b1;
                end else p_get = mn[p_idx];
            end
        end
    endtask

    task automatic commit();
        if (p_chg && p_del) begin
            for (int k = 1; k <= LEVELS; k++)
                if (p_l > ROOT_W + 4 * (k - 1) && !node_needed(k, p_f, p_p, p_idx)) begin
                    used[k] = used[k] - 1;
                    mnodes  = mnodes - 1;
                end
            mcount = mcount - 1;
            mp[p_idx] = mp[mcount];
            mm[p_idx] = mm[mcount];
            mf[p_idx] = mf[mcount];
            ml[p_idx] = ml[mcount];
            mn[p_idx] = mn[mcount];
            if (p_f) m6 = m6 - 1; else m4 = m4 - 1;
        end else if (p_chg && p_idx >= 0) begin
            mn[p_idx] = p_n;
        end else if (p_chg) begin
            for (int k = 1; k <= LEVELS; k++)
                if (miss[k]) begin
                    used[k] = used[k] + 1;
                    mnodes  = mnodes + 1;
                end
            mp[mcount] = p_p;
            mm[mcount] = p_m;
            mf[mcount] = p_f;
            ml[mcount] = p_l;
            mn[mcount] = p_n;
            mcount = mcount + 1;
            if (p_f) m6 = m6 + 1; else m4 = m4 + 1;
        end
    endtask

    int s_best;
    task automatic scan(input logic f, input logic [127:0] key, input int skip);
        int bl;
        s_best = -1;
        bl = -1;
        for (int i = 0; i < mcount; i++)
            if (ml[i] > bl && ((key ^ mp[i]) & mm[i]) == 128'd0 && mf[i] == f && i != skip) begin
                s_best = i;
                bl = ml[i];
            end
    endtask

    // ------------------------------------------------------------------------------------------------ monitor
    logic             rv [0:255];
    logic             rf [0:255];
    logic [127:0]     rk [0:255];
    logic [TAG_W-1:0] rt [0:255];
    int               cyc, clear_cnt;
    logic             started;
    logic [2:0]       last_stat;
    logic [NH_W-1:0]  last_nh;
    logic             hot_on, hot_f, hot_new;
    logic [127:0]     hot_key;

    task automatic check_result();
        int               x;
        logic             oh, nh_, is_old, is_new;
        logic [NH_W-1:0]  on, nn;
        int               ol, nl;
        x = (cyc - LATENCY) & 255;
        if (res_valid !== rv[x]) fail($sformatf("res_valid %b, expected %b", res_valid, rv[x]));
        else if (rv[x]) begin
            checks = checks + 1;
            scan(rf[x], rk[x], -1);
            oh = (s_best >= 0);
            on = oh ? mn[s_best] : '0;
            ol = oh ? ml[s_best] : 0;
            nh_ = oh; nn = on; nl = ol;
            if (pend && p_chg && p_f == rf[x] && ((rk[x] ^ p_p) & p_m) == 128'd0) begin
                if (p_del) begin
                    if (s_best == p_idx) begin
                        scan(rf[x], rk[x], p_idx);
                        nh_ = (s_best >= 0);
                        nn  = nh_ ? mn[s_best] : '0;
                        nl  = nh_ ? ml[s_best] : 0;
                    end
                end else if (!oh || p_l >= ol) begin
                    nh_ = 1'b1; nn = p_n; nl = p_l;
                end
            end
            is_old = (res_hit === oh)  && (res_nh === on) && (res_len === 8'(ol));
            is_new = (res_hit === nh_) && (res_nh === nn) && (res_len === 8'(nl));
            if (!is_old && !is_new)
                fail($sformatf("v6=%b key=%h hit=%b nh=%h len=%0d, table %b %h %0d, pending %b %h %0d",
                               rf[x], rk[x], res_hit, res_nh, res_len, oh, on, ol, nh_, nn, nl));
            if (res_tag !== rt[x]) fail("res_tag");
            if (is_old && is_new) n_same = n_same + 1;
            else if (is_old) n_old = n_old + 1;
            else if (is_new) n_new = n_new + 1;
            if (hot_on && pend && is_old != is_new && rf[x] == hot_f && rk[x] == hot_key) begin
                n_hot = n_hot + 1;
                if (is_new) hot_new = 1'b1;
                else if (hot_new) fail("result went back to the old table");
            end
        end
    endtask

    always @(posedge clk) begin
        cyc = cyc + 1;
        if (rst) begin
            started   = 1'b1;
            clear_cnt = 0;
            pend      = 1'b0;
            mcount = 0; m4 = 0; m6 = 0; mnodes = 0;
            w_prefix  = '0;
            last_stat = 3'd0;
            last_nh   = '0;
            for (int i = 0; i < 256; i++) rv[i] = 1'b0;
            for (int i = 0; i < 64; i++) used[i] = 0;
        end else if (started) begin
            // response
            if (rsp_valid === 1'b1) begin
                checks = checks + 1;
                if (!pend) fail("response without a command");
                else begin
                    if (rsp_status !== 3'(p_stat)) fail($sformatf("status %0d, expected %0d (v6=%b len=%0d p=%h)",
                                                                  rsp_status, p_stat, p_f, p_l, p_p));
                    if (rsp_nh !== p_get) fail($sformatf("rsp_nh %h, expected %h", rsp_nh, p_get));
                    n_stat[p_stat] = n_stat[p_stat] + 1;
                    commit();
                    if (routes_v4 !== 22'(m4) || routes_v6 !== 22'(m6) || nodes_used !== 22'(mnodes))
                        fail($sformatf("counts %0d %0d %0d, expected %0d %0d %0d", routes_v4, routes_v6, nodes_used,
                                       m4, m6, mnodes));
                end
                pend      = 1'b0;
                hot_new   = 1'b0;
                last_stat = 3'(p_stat);
                last_nh   = p_get;
            end else begin
                if (rsp_valid !== 1'b0) fail("rsp_valid unknown");
                if (rsp_status !== last_stat || rsp_nh !== last_nh) fail("response not held");
                if (pend) begin
                    pend_age = pend_age + 1;
                    if (pend_age == OPLIMIT) fail("no response");
                end
            end
            // ready outputs
            if (lk_ready !== (clear_cnt >= CLEAR)) fail("lk_ready");
            if (cfg_ready !== (clear_cnt >= CLEAR && !pend)) fail("cfg_ready");
            if (clear_cnt < CLEAR) begin
                clear_cnt = clear_cnt + 1;
                if (routes_v4 !== 22'd0 || routes_v6 !== 22'd0 || nodes_used !== 22'd0) fail("counts after reset");
            end
            check_result();
            // inputs taken at this edge
            rv[cyc & 255] = lk_valid && (lk_ready === 1'b1);
            rf[cyc & 255] = lk_v6;
            rk[cyc & 255] = lk_key;
            rt[cyc & 255] = lk_tag;
            if (cfg_valid && cfg_ready === 1'b1)
                case (cfg_addr)
                    3'd0: w_prefix[127:96] = cfg_data;
                    3'd1: w_prefix[95:64]  = cfg_data;
                    3'd2: w_prefix[63:32]  = cfg_data;
                    3'd3: w_prefix[31:0]   = cfg_data;
                    3'd4: take_command(cfg_data);
                    default: ;
                endcase
        end
    end

    // ----------------------------------------------------------------------------------------- lookup stimulus
    int           rate;                                               // percent of clocks with a random lookup
    logic         dir_v, dir_f;
    logic [127:0] dir_key;
    logic [127:0] seed [0:7];
    logic [127:0] g_key;
    logic         g_f;
    int           g_i, g_b;

    task automatic pick_key();
        g_f   = 1'($urandom);
        g_key = rnd128();
        g_i   = rnd(100);
        if (hot_on && g_i < 50) begin
            g_f   = hot_f;
            g_key = hot_key;
        end else if (pend && g_i < 65) begin                          // the prefix being changed
            g_f   = p_f;
            g_key = p_p | (g_key & ~p_m);
        end else if (mcount > 0 && g_i < 92) begin                    // under a route, or one bit off
            g_b   = rnd(mcount);
            g_f   = mf[g_b];
            g_key = mp[g_b] | (g_key & ~mm[g_b]);
            if (g_i < 75 && ml[g_b] > 0) begin
                g_b = 128 - 1 - rnd(ml[g_b]);
                g_key[g_b] = ~g_key[g_b];
            end
        end else if (g_i < 97) g_key = (seed[rnd(8)] & mask(24)) | (g_key & ~mask(24));
    endtask

    always @(posedge clk) begin
        lk_tag <= TAG_W'($urandom);
        if (dir_v) begin
            lk_valid <= 1'b1;
            lk_v6    <= dir_f;
            lk_key   <= dir_key;
        end else if (rnd(100) < rate) begin
            pick_key();
            lk_valid <= 1'b1;
            lk_v6    <= g_f;
            lk_key   <= g_key;
        end else if (!FAST || lk_valid !== 1'b0) begin                // short run: one random address per gap
            lk_valid <= 1'b0;
            lk_v6    <= 1'($urandom);
            lk_key   <= {4{$urandom}};
        end
    end

    // ------------------------------------------------------------------------------------------------- driver
    task automatic wr(input logic [2:0] a, input logic [31:0] d);
        int n;
        logic ok;
        @(negedge clk);
        cfg_valid = 1'b1;
        cfg_addr  = a;
        cfg_data  = d;
        ok = 1'b0;
        for (n = 0; n < OPLIMIT + 10 && !ok; n++) begin
            @(posedge clk);
            ok = (cfg_ready === 1'b1);
        end
        if (!ok) fail("write not taken");
        @(negedge clk);
        cfg_valid = 1'b0;
    endtask

    // op with the prefix words that matter; the bits beyond the length are random
    task automatic send(input logic [1:0] op, input logic f, input logic [127:0] p, input int l, input int n);
        logic [127:0] v;
        v = (p & mask(l)) | (rnd128() & ~mask(l));
        wr(3'd0, v[127:96]);
        if (f) begin
            wr(3'd1, v[95:64]);
            wr(3'd2, v[63:32]);
            wr(3'd3, v[31:0]);
        end
        wr(3'd4, ({16'd0, 16'(n)} << 16) | {16'd0, 8'(l), 5'($urandom), f, op});
    endtask
    task automatic idle();                                            // response of the last command seen
        int n;
        for (n = 0; n < OPLIMIT + 10 && pend; n++) @(negedge clk);
        if (pend) fail("engine stuck");
    endtask
    task automatic op_wait(input logic [1:0] op, input logic f, input logic [127:0] p, input int l, input int n);
        send(op, f, p, l, n);
        idle();
    endtask
    task automatic look(input logic f, input logic [127:0] k);        // one lookup per clock when called in a row
        dir_v   = 1'b1;
        dir_f   = f;
        dir_key = k;
        @(negedge clk);
        dir_v   = 1'b0;
    endtask
    task automatic flush();
        repeat (LATENCY + 4) @(negedge clk);
    endtask
    task automatic wait_clear();
        int n;
        for (n = 0; n < CLEAR + 10 && !(cfg_ready === 1'b1); n++) @(negedge clk);
        if (cfg_ready !== 1'b1) fail("not ready after reset");
    endtask
    // one clock; called at a negedge. A write offered in that clock must not be taken
    task automatic pulse_reset();
        rst = 1'b1;
        cfg_valid = 1'b1;
        cfg_addr  = 3'(rnd(5));
        cfg_data  = {16'($urandom), 8'(rnd(33)), 8'd0};
        @(negedge clk);
        rst = 1'b0;
        cfg_valid = 1'b0;
    endtask

    // every key that leaves the address after i bits, and the address itself
    task automatic ladder(input logic f, input logic [127:0] a);
        for (int i = 0; i <= (f ? 128 : 32); i++)
            look(f, (i == 128) ? a : (a ^ (128'd1 << (127 - i))) ^ (rnd128() & ~mask(i + 1)));
        look(f, a);
    endtask

    // all prefix lengths of one address, inserted and removed in different orders
    task automatic all_lengths(input logic f, input int step, input int order);
        logic [127:0] a;
        int n, l;
        a = rnd128();
        n = f ? 128 : 32;
        for (int i = 0; i <= n; i += (FAST && i < 8) ? 1 : step) begin
            l = (order == 0) ? i : (order == 1) ? n - i : (i * 37) % (n + 1);
            op_wait(2'd0, f, a, l, l * 5 + 3);
            if ((!BIG && !FAST) || (i % 16) == 0) ladder(f, a);
        end
        ladder(f, a);
        for (int i = 0; i <= n; i += (FAST && i < 8) ? 1 : step) begin
            l = (order == 0) ? i : (order == 1) ? n - i : (i * 37) % (n + 1);
            op_wait(2'd2, f, a, l, $urandom);
            op_wait(2'd0, f, a, l, l * 7 + 1);
        end
        ladder(f, a);
        for (int i = 0; i <= n; i += (FAST && i < 8) ? 1 : step) begin
            l = (order == 0) ? n - i : (order == 1) ? n - i : (i * 53) % (n + 1);
            op_wait(2'd1, f, a, l, $urandom);
            if ((!BIG && !FAST) || (i % 16) == 0) ladder(f, a);
        end
        flush();
    endtask

    // first illegal length, largest length and command 3 for both families; unused addresses change nothing
    task automatic illegal();
        logic [127:0] a;
        int lim;
        a = rnd128();
        for (int f = 0; f < 2; f++) begin
            lim = f ? 128 : 32;
            op_wait(2'd0, 1'(f), a, lim, 21);
            op_wait(2'd0, 1'(f), a, 0, 22);
            for (int o = 0; o < 3; o++) begin
                op_wait(2'(o), 1'(f), a, lim + 1, 23 + o);
                op_wait(2'(o), 1'(f), a, 255, 26 + o);
                op_wait(2'(o), 1'(f), a, 160, 29 + o);
            end
            op_wait(2'd3, 1'(f), a, lim, 32);
            op_wait(2'd3, 1'(f), a, 0, 33);
            look(1'(f), a);
            look(1'(f), ~a);
            for (int w = 5; w < 8; w++) begin                         // the get must still find the route
                for (int i = 0; i < 4; i++) wr(3'(i), a[127 - 32 * i -: 32]);
                wr(3'(w), $urandom);
                wr(3'd4, {16'd0, 8'(lim), 5'd0, 1'(f), 2'd2});
                idle();
                if (p_stat != 0) fail("illegal: route not found by the model");
            end
            op_wait(2'd1, 1'(f), a, lim, 0);
            op_wait(2'd1, 1'(f), a, 0, 0);
        end
        flush();
    endtask

    task automatic clear_table();
        for (int n = 0; n < 2 * M + 10 && mcount > 0; n++) begin
            g_d = rnd(mcount);
            op_wait(2'd1, mf[g_d], mp[g_d], ml[g_d], $urandom);
        end
        if (mcount != 0 || mnodes != 0 || nodes_used !== 22'd0) fail("table not empty");
        flush();
    endtask
    int g_d;

    // take every node of level k, one more must be refused; then use the last nodes again
    task automatic fill_level(input logic f, input int k, input int slow);
        int above, c, l;
        logic strict;                                                 // the table starts empty, so the refusal point is known
        logic [127:0] base, p;
        strict = (mcount == 0);
        above = ROOT_W + 4 * (k - 1);
        c     = cap(k);
        base  = rnd128();
        for (int i = 0; i <= c; i++) begin
            p = base ^ (128'(i) << (128 - above));
            l = above + ((BIG && FAST) ? 4 : 1 + (i & 3));          // /+4 changes the fewest entries
            op_wait(2'd0, f, p, l, i * 3 + k);
            if (strict && i == c - 1 && used[k] != c) fail("fill: level not full");
            if (strict && i == c && p_stat != 3) fail("fill: expected NO_SPACE");
        end
        for (int i = 0; i <= c; i += slow) look(f, base ^ (128'(i) << (128 - above)));
        p = base ^ (128'(c / 2) << (128 - above));
        op_wait(2'd1, f, p, above + ((BIG && FAST) ? 4 : 1 + ((c / 2) & 3)), 0);
        op_wait(2'd0, f, base ^ (128'(c) << (128 - above)), above + 4, 77);
        // the path number c may need one more node in the level above; if that level is full, the path of p must fit
        if (p_stat == 3 && used[k] < c) op_wait(2'd0, f, p, above + 4, 78);
        if (strict && (p_stat != 0 || used[k] != c)) fail("fill: freed node not used again");
        look(f, base ^ (128'(c) << (128 - above)));
        look(f, p);
        flush();
    endtask

    // One node with every use it can have: the 30 routes that end in it and up to 16 nodes below it, set up and
    // taken away in mixed order, all entries looked up after each step, some commands given twice. Starts and ends with an empty table.
    task automatic dense_node(input logic f, input int k, input int order);
        int above, nch, n, i, x, len;
        logic last;
        logic [127:0] base, p;
        if (mcount != 0) fail("dense: table not empty");
        above = ROOT_W + 4 * (k - 1);
        last  = (above + 4 == (f ? 128 : 32));                        // no level below
        nch   = last ? 0 : (cap(k + 1) < 16) ? cap(k + 1) : 16;
        n     = 30 + nch;                                             // 30, 32, 34, 38 or 46
        base  = rnd128();
        for (int q = 0; q < 2 * n; q++) begin
            if (q < n)           i = (q * 29 + 11) % n;
            else if (order == 0) i = (q * 7 + 5) % n;
            else if (order == 1) i = q - n;                           // the nodes below go last
            else                 i = 2 * n - 1 - q;                   // the nodes below go first
            if (i < 30) begin                                         // i + 2 = {1, bits after the path}
                len = $clog2(i + 3) - 1;
                x   = i + 2 - (1 << len);
                p   = 128'(x) << (128 - above - len);
            end else begin
                len = 5 + (i & 3);
                x   = ((i - 30) * 5) & 15;
                p   = (128'(x) << (124 - above)) | (~base & mask(above + 8) & ~mask(above + 4));
            end
            p = p | (base & mask(above));
            op_wait((q < n) ? 2'd0 : 2'd1, f, p, above + len, i * 5 + k);
            if (p_stat != 0) fail("dense: refused");
            if (q % 8 == 7 || q == n - 1) begin                       // again: a new next hop, or nothing left to delete
                op_wait((q < n) ? 2'd0 : 2'd1, f, p, above + len, i * 5 + k + 1);
                if (p_stat != ((q < n) ? 1 : 2)) fail("dense: status of the repeated command");
            end
            if (n_dense < mcount) n_dense = mcount;
            for (int e = 0; e < 16; e++) begin
                p = (base & mask(above)) | (128'(e) << (124 - above));
                look(f, p | (rnd128() & ~mask(above + 4)));
                look(f, p | (~base & ~mask(above + 4)));
            end
        end
        if (mcount != 0 || mnodes != 0) fail("dense: table not empty at the end");
        flush();
    endtask
    int n_dense;                                                      // most uses of one node

    task automatic random_route(output logic f, output logic [127:0] p, output int l);
        int t;
        f = 1'($urandom);
        t = rnd(8);
        p = seed[f ? t : (t & 3)];
        case (rnd(8))
            0: l = rnd(ROOT_W + 1);
            1, 2: l = rnd(33);
            3: l = 128 - rnd(6);
            4: l = 48 + 8 * rnd(3);
            default: l = rnd(129);
        endcase
        if (!f && l > 32) l = 32 - (l & 15);
        if (FAST && ROOT_W > 8 && l < ROOT_W - 8) l = l + ROOT_W - 8; // the shorter ones take up to 131000 clocks
        if (l > 0 && rnd(3) != 0) begin
            t = 127 - rnd(l);
            p[t] = ~p[t];
        end
        if (l > 6 && rnd(3) != 0) p = p ^ (128'($urandom & 63) << (128 - l));
        p = p & mask(l);
    endtask

    task automatic random_ops(input int n, input int p_ins);
        logic f, fresh;
        logic [127:0] p;
        int l, x, i;
        for (int q = 0; q < n; q++) begin
            random_route(f, p, l);
            x = rnd(100);
            i = (mcount > 0) ? rnd(mcount) : 0;
            fresh = (mcount == 0) || pend || (rnd(12) == 0);
            if (rnd(8) == 0) rate = (rnd(3) == 0) ? 100 : rnd(101);
            // a fixed key inside the prefix, asked for during the whole update
            if (rnd(2) == 0) begin
                idle();
                flush();
            end
            if (x >= p_ins && !fresh) begin
                f = mf[i]; p = mp[i]; l = ml[i];
            end
            if (!pend) begin
                hot_f   = f;
                hot_key = p | (rnd128() & ~mask(l));
                hot_on  = 1'b1;
            end else hot_on = 1'b0;
            if (x < p_ins)            send(2'd0, f, p, l, $urandom);
            else if (x < 86)          send(2'd1, f, p, l, $urandom);
            else if (x < 92)          send(2'd2, f, p, l, $urandom);
            else if (x < 94)          send(2'd3, f, p, l, $urandom);
            else if (x < 96)          send(2'(rnd(3)), 1'b0, p, 33 + rnd(223), $urandom);
            else if (x < 98)          send(2'(rnd(3)), 1'b1, p, 129 + rnd(127), $urandom);
            else if (mcount > 0)      send(2'd0, mf[i], mp[i], ml[i], $urandom);      // next hop change
            if (rnd(10) == 0) wr(3'(5 + rnd(3)), $urandom);
            if (rnd(4) != 0) idle();
        end
        idle();
        hot_on = 1'b0;
        flush();
    endtask

    // a one-clock reset in every clock of a long insert or delete, lookups running
    task automatic reset_sweep();
        logic [127:0] a;
        logic f, busy;
        int off, l;
        for (int kind = 0; kind < 5; kind++) begin
            busy = 1'b1;
            for (off = 0; busy; off += RESETS) begin
                rate = 100;
                if (mcount != 0) fail("sweep: table not empty");
                a = rnd128();
                f = (kind != 2);
                l = (kind == 2) ? 32 : (kind == 3) ? 1 : (kind == 4) ? 0 : 128;
                op_wait(2'd0, f, a, 3, 5);
                op_wait(2'd0, !f, a, 0, 6);
                op_wait(2'd0, 1'b1, a, 125, 9);
                if (kind == 1) op_wait(2'd0, f, ~a, l, 12);
                // the reset finds a next hop or an error status in the held response
                op_wait(2'd2, 1'b1, a, (off & 1) ? 125 : 124, 0);
                send((kind == 1) ? 2'd1 : 2'd0, f, (kind == 1) ? ~a : a, l, 11);
                repeat (off) @(negedge clk);
                busy = pend || (off < 20);
                pulse_reset();
                n_reset = n_reset + 1;
                if ((off & 7) == 5) begin                             // again while the memories are being cleared
                    repeat (1 + rnd(CLEAR - 1)) @(negedge clk);
                    pulse_reset();
                    n_reset = n_reset + 1;
                end
                // the prefix words are cleared: this command is ::/125 or 0.0.0.0/30
                wait_clear();
                ladder(f, a);
                if ((off & 1) == 0) wr(3'd4, {16'd7, 8'(f ? 125 : 30), 5'd0, f, 2'd0});
                idle();
                if ((off & 3) == 0) fill_level(1'b1, 1 + rnd(LEVELS), 1);
                else begin
                    op_wait(2'd0, f, a, l, 3);
                    ladder(f, a);
                end
                rate = 100;
                idle();
                flush();
                // the next round starts from an empty table, reached by a reset in a quiet clock or by deletes
                if ((off & 7) == 3) clear_table();
                else begin
                    pulse_reset();
                    wait_clear();
                end
            end
        end
    endtask

    // Short run: the last slot of every level is in use and every free stack holds one node twice when the reset comes, then
    // the same routes must be new and get nodes of their own. The first node taken after a clearing is the last of its level.
    task automatic clear_check();
        logic [127:0] a, ones;
        ones = '1;
        a = rnd128() & ~mask(1);                                      // another root entry, so no node in common
        rate = 20;
        pulse_reset();
        wait_clear();
        op_wait(2'd0, 1'b1, ones, 128, 1);
        op_wait(2'd0, 1'b1, a, 128, 2);
        op_wait(2'd1, 1'b1, ones, 128, 0);                            // the freed nodes are the next to be taken
        for (int l = ROOT_W; l <= 128; l += 4) op_wait(2'd0, 1'b1, ones, l, l + 3);
        pulse_reset();
        wait_clear();
        for (int l = ROOT_W; l <= 128; l += 4) begin
            op_wait(2'd0, 1'b1, ones, l, l + 5);
            if (p_stat != 0) fail("clear check: route not new");
        end
        op_wait(2'd0, 1'b1, a, 128, 4);
        ladder(1'b1, ones);
        ladder(1'b1, a);
        flush();
        pulse_reset();
        wait_clear();
    endtask

    // Short run: a one-clock reset in every clock of an insert and a delete just below the root and of a new default route,
    // apart from the middle of the wait for the lookups under way. Starts and ends with an empty table.
    task automatic reset_fine();
        logic [127:0] a;
        int l, total;
        rate = 20;
        for (int kind = 0; kind < 3; kind++) begin
            l = (kind == 2) ? 0 : ROOT_W + 4;
            total = 0;
            for (int off = -1; off <= total; off++) begin             // -1: no reset, counts the clocks
                if (off == total - LATENCY + 2) off = total - 4;
                a = rnd128();
                if (kind == 1 || (off & 3) == 0) begin
                    op_wait(2'd0, 1'b1, a, l, 11);
                    look(1'b1, a);
                    if (kind != 1) op_wait(2'd1, 1'b1, a, l, 0);
                end
                send((kind == 1) ? 2'd1 : 2'd0, 1'b1, a, l, 12);
                if (off < 0) begin
                    for (total = 0; total < OPLIMIT && pend; total++) @(negedge clk);
                end else begin
                    repeat (off) @(negedge clk);
                    if (pend != (off < total)) fail("reset sweep: length of the update");
                end
                pulse_reset();
                n_reset = n_reset + 1;
                wait_clear();
                op_wait(2'd2, 1'b1, a, l, 0);
                look(1'b1, a);
            end
        end
        flush();
    endtask

    // Short run at the default size: the design clears the first and the last 1000 or more addresses of every memory, what it
    // would write in between is preset, and the sweep is moved over that part. CLEAR clocks become 2048.
    logic preset = 1'b0;
    if (BIG && FAST) begin : g_preset
        initial begin
            wait (preset);
            for (int i = 1024; i < (2 << ROOT_W) - 1000; i++) dut.root_ent[i]  = '0;
            for (int i = 1024; i < (4 << ROOT_W) - 1000; i++) dut.root_slot[i] = '0;
        end
        for (genvar k = 1; k <= LEVELS; k++) begin : g_lv
            localparam int NB = (ROOT_W + 4 * k > 64) ? NB_C : (ROOT_W + 4 * k > 32) ? NB_B : NB_A;
            initial begin
                wait (preset);
                for (int i = 1024; i < (16 << NB) - 1000; i++) dut.g_lv[k].ent[i]  = '0;
                for (int i = 1024; i < (32 << NB) - 1000; i++) dut.g_lv[k].slot[i] = '0;
                for (int i = 1024; i < (1 << NB) - 1000; i++) begin
                    dut.g_lv[k].cnt[i] = '0;
                    dut.g_lv[k].stk[i] = NB'(i);
                end
            end
        end
    end
    task automatic skip_clearing();
        repeat (1024) @(negedge clk);
        preset = 1'b1;
        #1;
        dut.sweep = dut.sweep - 2048;                                 // through zero to the last addresses
        clear_cnt = clear_cnt + CLEAR - 2048;
    endtask

    int n_reset;
    initial begin
        done = 1'b0; errs = 0; checks = 0; started = 1'b0; cyc = 0; pend = 1'b0; clear_cnt = 0;
        n_old = 0; n_new = 0; n_same = 0; n_hot = 0; n_reset = 0; n_dense = 0;
        mcount = 0;
        for (int i = 0; i < 5; i++) n_stat[i] = 0;
        for (int i = 0; i < 8; i++) seed[i] = rnd128();
        for (int i = 4; i < 8; i++) seed[i] = (seed[i] & ~mask(12 * i)) | (seed[i - 4] & mask(12 * i));
        rate = FAST ? 25 : 100; dir_v = 1'b0; dir_f = 1'b0; dir_key = '0; hot_on = 1'b0; hot_new = 1'b0; hot_f = 1'b0; hot_key = '0;
        cfg_valid = 1'b0; cfg_addr = 3'd0; cfg_data = 32'd0;
        rst = 1'b1;
        @(negedge clk);
        rst = 1'b0;
        // writes and lookups while not ready must be ignored
        repeat (5) @(negedge clk);
        for (int i = 0; i < 5; i++) begin
            cfg_valid = 1'b1; cfg_addr = 3'(i); cfg_data = (i == 4) ? 32'h0055_0804 : 32'hffff_ffff;
            @(negedge clk);
        end
        cfg_valid = 1'b0;
        if (BIG && FAST) skip_clearing();
        wait_clear();
        op_wait(2'd0, 1'b0, 128'd0, 32, 1);                           // 0.0.0.0/32
        look(1'b0, 128'd0);
        look(1'b0, {8'd1, 120'd0});
        op_wait(2'd1, 1'b0, 128'd0, 32, 1);
        illegal();

        if (BIG && FAST) begin
            // one clearing of the memories only; the first level of 512 nodes is filled up to the refusal
            rate = 5;
            all_lengths_big();
            dense_node(1'b0, 1, 0);
            rate = 5;
            fill_level(1'b1, 13, 1);
            if (n_stat[3] < 1) fail("default size: level not filled");
            rate = 20;
            random_ops(OPS, 50);
        end else if (BIG) begin
            rate = 20;
            all_lengths_big();
            // the deepest level first, it leaves room above; the later fills meet nodes that are in use already
            rate = 1;
            fill_level(1'b1, LEVELS, 1);
            fill_level(1'b1, 13, 1);
            fill_level(1'b0, 1, 1);
            if (n_stat[3] < 3) fail("default size: levels not filled");
            rate = 0;
            for (int i = 0; i < mcount; i += 5) look(mf[i], mp[i] | (rnd128() & ~mm[i]));
            flush();
            pulse_reset();
            wait_clear();
            rate = 20;
            dense_node(1'b0, 1, 0);
            dense_node(1'b1, 1, 1);
            dense_node(1'b1, 13, 2);
            dense_node(1'b1, LEVELS - 1, 0);
            random_ops(OPS, 70);
        end else if (FAST) begin
            // lengths far below ROOT_W take thousands of clocks, so all of them are left to the sizes with a small root
            rate = 40;
            all_lengths(1'b0, (ID == 2) ? 3 : 1, (ID == 2) ? 2 : ID);
            all_lengths(1'b1, (ID == 1) ? 11 : (ID == 2) ? 10 : 7, (3 - ID) % 3);
            // every level is filled with the 4-bit root, where the levels are smallest
            for (int k = 1; k <= LEVELS; k++) if (ID == 1 || k == 1 + ID || k == LEVELS || (ID == 0 && k == 14)) begin
                rate = rnd(101);
                fill_level(1'b1, k, 1);
                // emptied by deletes or, where the clearing is short, by a reset
                if (k % 4 == 2 || ROOT_W > 8) clear_table();
                else begin
                    pulse_reset();
                    wait_clear();
                end
                if (ROOT_W + 4 * k <= 32) begin
                    fill_level(1'b0, k, 1);
                    clear_table();
                end
            end
            random_ops(OPS, 70);
            random_ops(OPS, 30);
            clear_table();
            if (RESETS != 0) begin
                reset_sweep();
                clear_check();
                reset_fine();
            end
            for (int k = 1; k <= LEVELS; k++) begin
                rate = rnd(101);
                if (k == KDENSE || (k == LEVELS && ID == 0)) dense_node(1'b1, k, k % 3);
                if (k == 1 + ID && ID == 2) dense_node(1'b0, k, (k + 1) % 3);
            end
        end else begin
            for (int o = 0; o < 3; o++) begin
                all_lengths(1'b0, 1, o);
                if (o == ID % 3) all_lengths(1'b1, 1, o);
            end
            for (int k = 1; k <= LEVELS; k++) begin
                rate = rnd(101);
                fill_level(1'b1, k, 1);
                clear_table();
                if (ROOT_W + 4 * k <= 32) begin
                    fill_level(1'b0, k, 1);
                    clear_table();
                end
            end
            for (int o = 0; o < 3; o++) begin
                random_ops(OPS, 70);
                random_ops(OPS, 30);
                random_ops(OPS, 50);
            end
            clear_table();
            if (RESETS != 0) reset_sweep();
            for (int k = 1; k <= LEVELS; k++) begin
                rate = rnd(101);
                dense_node(1'b1, k, k % 3);
                if (ROOT_W + 4 * k <= 32) dense_node(1'b0, k, (k + 1) % 3);
            end
        end
        idle();
        flush();
        for (int i = 0; i < 5; i++) if (n_stat[i] == 0) fail($sformatf("status %0d never seen", i));
        // a node with 16 below it needs a level of at least 16 nodes
        if ((!FAST || KDENSE != 0) && n_dense != ((MAXNB >= 4) ? 46 : 30 + (1 << MAXNB))) fail("no node had all its uses");
        if (n_old == 0 || n_new == 0 || n_hot == 0) fail("no lookup saw an update in progress");
        $display("[%0d] ROOT_W=%0d NB=%0d/%0d/%0d NH_W=%0d: checks=%0d errors=%0d status=%0d/%0d/%0d/%0d/%0d during updates old=%0d new=%0d hot=%0d resets=%0d uses=%0d clocks=%0d",
                 ID, ROOT_W, NB_A, NB_B, NB_C, NH_W, checks, errs, n_stat[0], n_stat[1], n_stat[2], n_stat[3], n_stat[4],
                 n_old, n_new, n_hot, n_reset, n_dense, cyc);
        done = 1'b1;
    end

    // default size: lengths from /4 on for both families, the slow short ones once
    task automatic all_lengths_big();
        logic [127:0] a;
        for (int f = 0; f < 2; f++) begin
            a = rnd128();
            for (int l = 0; l <= (f ? 128 : 32); l += (l == 0 && FAST) ? 8 : (l < 4) ? 4 : 1) op_wait(2'd0, 1'(f), a, l, l * 7 + 2);
            ladder(1'(f), a);
            for (int l = (f ? 128 : 32); l > 8; l -= 3) op_wait(2'd1, 1'(f), a, l, 0);
            ladder(1'(f), a);
            for (int l = 0; l <= (f ? 128 : 32); l++)
                if (find_route(1'(f), a & mask(l), l) >= 0) op_wait(2'd1, 1'(f), a, l, 0);
            ladder(1'(f), a);
        end
        flush();
    endtask
endmodule

module tb_lpm_router #(parameter bit EXTENDED = 0);
    localparam bit F = !EXTENDED;

    logic [3:0] done;
    int errs [0:3];
    int checks [0:3];

    lpm_bench #(.ID(0), .ROOT_W(8), .NB_A(4), .NB_B(4), .NB_C(3), .NH_W(10), .OPS(F ? 50 : 300), .FAST(F), .KDENSE(12)) b0
        (.done(done[0]), .errs(errs[0]), .checks(checks[0]));
    lpm_bench #(.ID(1), .ROOT_W(4), .NB_A(1), .NB_B(3), .NB_C(2), .NH_W(16), .TAG_W(3), .OPS(F ? 40 : 200), .RESETS(F ? 101 : 1), .FAST(F),
                .KDENSE(0)) b1
        (.done(done[1]), .errs(errs[1]), .checks(checks[1]));
    lpm_bench #(.ID(2), .ROOT_W(12), .NB_A(3), .NB_B(1), .NB_C(5), .NH_W(1), .TAG_W(12), .OPS(F ? 25 : 200), .FAST(F),
                .KDENSE(15)) b2
        (.done(done[2]), .errs(errs[2]), .checks(checks[2]));
    lpm_bench #(.ID(3), .ROOT_W(16), .NB_A(13), .NB_B(12), .NB_C(9), .NH_W(10), .BIG(1), .OPS(F ? 20 : 60), .M(9600),
                .FAST(F)) b3
        (.done(done[3]), .errs(errs[3]), .checks(checks[3]));

    int e;
    initial begin
        fork
            wait (&done);
            #1_000_000_000;
        join_any
        e = errs[0] + errs[1] + errs[2] + errs[3];
        if (!(&done)) $display("FAIL: timeout, done=%b errors=%0d", done, e);
        else if (e != 0) $display("FAIL: %0d errors", e);
        else $display("PASS: %0d checks", checks[0] + checks[1] + checks[2] + checks[3]);
        $finish;
    end
endmodule
