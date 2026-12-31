// Self-checking testbench for kv_store.
// kv_harness wraps one kv_store configuration with a driver, a reference model and checkers:
//  - every response is compared with a dictionary indexed by key number (hit, value, tag, order)
//  - rsp_full is accepted only for a PUT/ADD of an absent key that waited PATIENCE clocks
//  - with rsp_ready high: latency is always 11, GET/DEL never wait, PUT/ADD wait <= PATIENCE clocks
//  - audit(): snapshot of the key RAMs and the stash; every entry must be in a bucket its hash
//    selects (masks from ref.hex), be known to the model and appear once, and the counts must agree
//  - placement rules: a new entry takes the lowest free way of the emptier bucket; a moved entry
//    displaces from the table it was not displaced from itself; moves serve the stash in turn
//  - resets are one clock long, one task sweeps them over the positions of requests in flight. Every reset finds all
//    valid bits set to 1 by the testbench, so a place the sweep leaves out shows up as an unknown entry
//  - directed(): cases built from keys at chosen buckets (gen_ref.py) in all configurations, the default size
//    included. The comparators, forwarding paths and enables exist once per place or per stash entry, so the cases
//    run at every place and every stash entry. near_*[] record that a comparison met two values differing in one bit
//    only, while a false match would change a response; the other arrays record per place or stash entry that a
//    case was reached. coverage() requires all of them
// Runs: small store (8 buckets per table, 4 stash entries), a 32-bit-key 2-way store, a small store with the ways
// and stash of the default size, a store of 2 buckets per table whose hash masks (parameter SEED) let keys that
// differ in any single bit share a bucket of one table, a twin of it with which they do in both tables, and the default
// 262144-entry store. The ordinary run puts 24000 entries
// into the default store. Define KV_STORE_EXTENDED for long random runs and for a default store that is filled
// until it refuses keys.
`timescale 1ns/1ns

// The directed tasks and coverage() are written for stores of 64 places and the 160 keys of ref.hex:
// with other sizes some of their expected counts do not apply.
module kv_harness #(
    parameter int KEY_W = 64, VAL_W = 64, LGB = 3, WAYS = 4, STASH = 4, PATIENCE = 16,
    parameter int NK    = 160,      // keys known to the model
    parameter int BIG   = 0,        // keys computed from the number instead of read from ref.hex
    parameter int SEED0 = 1,
    parameter int SEC   = 0,        // section of ref.hex with this configuration's keys at chosen buckets
    parameter logic [63:0] SEED = 64'h9E3779B97F4A7C15
) ();
    localparam int NB = 1 << LGB, NE = 2*WAYS*NB, QN = 64;
    localparam int WW = $clog2(WAYS), NP = 2*WAYS, CAP = NP + STASH;
    // Keys at chosen buckets: G+0..17 bucket X in both tables, H+0..11 bucket X in table 0 and ~X in table 1,
    // N+j*NP+i bucket X^2^j in both tables (i < NP). ANY is never stored; its key changes from use to use.
    localparam int NX = 150, G = NK, H = NK + 18, N = NK + 30, ANY = NK + NX, NT = NK + NX + 1;
    localparam logic [63:0] KM  = 64'hD6E8FEB86659FD93;     // odd; KM * KMI = 1 mod 2^64
    localparam logic [63:0] KMI = 64'hCFEE444D8B59A89B;

    logic clk = 0, run = 0, rst = 1;
    always #5 if (run) clk = ~clk;

    logic             req_valid = 0, req_ready, rsp_valid, rsp_ready = 1, rsp_hit, rsp_full;
    logic [1:0]       req_op = 0;
    logic [KEY_W-1:0] req_key = 0;
    logic [VAL_W-1:0] req_value = 0, rsp_value;
    logic [7:0]       req_tag = 0, rsp_tag;
    logic [LGB+$clog2(WAYS)+1:0] entries;
    logic [$clog2(STASH):0]      stash_used;

    kv_store #(.KEY_W(KEY_W), .VAL_W(VAL_W), .LGB(LGB), .WAYS(WAYS), .STASH(STASH),
               .PATIENCE(PATIENCE), .SEED(SEED)) dut (.*);

    integer errors = 0, checks = 0, seed = SEED0;
    task fail(input [8*64-1:0] what, input [63:0] got, input [63:0] exp);
        begin
            errors = errors + 1;
            if (errors <= 20) $display("ERROR %m %0t: %0s got %0h expected %0h", $time, what, got, exp);
            if (errors == 100) begin $display("FAIL stopped after 100 errors"); $finish; end
        end
    endtask

    // ------------------------------------------------------------ reference model
    logic [63:0]      ref_mem [0:951];
    logic [KEY_W-1:0] key_tab [0:159];
    logic [KEY_W-1:0] xkey    [0:NX];         // keys NK..NK+NX
    logic             present [0:NT-1];
    logic [VAL_W-1:0] value   [0:NT-1];
    integer           stored;

    // Big store: the first half are consecutive integers, the rest is scattered over 64 bits.
    function automatic [63:0] big_key(input integer i);
        big_key = (i < NK/2) ? 64'(i) : 64'(i) * KM;
    endfunction
    // First guess for the number of a key, to save the search; it only counts if the key agrees.
    integer guess [0:4095];
    function automatic [11:0] fold(input logic [KEY_W-1:0] k);
        logic [63:0] x;
        x = 64'(k);
        fold = x[11:0] ^ x[23:12] ^ x[35:24] ^ x[47:36] ^ x[59:48] ^ 12'(x[63:60]);
    endfunction
    function automatic [KEY_W-1:0] key_of(input integer k);
        key_of = (k >= NK) ? xkey[k - NK] : (BIG != 0) ? KEY_W'(big_key(k)) : key_tab[k];
    endfunction
    function automatic integer key_num(input logic [KEY_W-1:0] k);
        logic [63:0] x;
        key_num = -1;
        if (^k !== 1'bx && key_of(guess[fold(k)]) === k) key_num = guess[fold(k)];
        else begin
            for (int i = 0; i < NX; i++) if (xkey[i] === k) key_num = NK + i;
            if (BIG != 0) begin
                x = 64'(k);
                if (x >= NK/2) x = x * KMI;
                if (x < NK && big_key(int'(x)) == 64'(k)) key_num = int'(x);
            end else
                for (int i = 0; i < NK; i++) if (key_tab[i] === k) key_num = i;
        end
    endfunction
    function automatic integer ref_hash(input integer t, input logic [KEY_W-1:0] k);
        logic [63:0] m;
        ref_hash = 0;
        for (int b = 0; b < LGB; b++) begin
            m = ref_mem[(SEC == 3 ? 940 : SEC == 4 ? 942 : 0) + t*LGB + b] >> (64 - KEY_W);
            if (^(m[KEY_W-1:0] & k)) ref_hash = ref_hash + (1 << b);
        end
    endfunction
    task model_clear;
        begin
            for (int i = 0; i < NT; i++) present[i] = 0;
            stored = 0;
        end
    endtask

    // ------------------------------------------------------------ requests in flight
    logic [1:0]       q_op   [0:QN-1];
    integer           q_key  [0:QN-1], q_cyc [0:QN-1], q_wait [0:QN-1];
    logic [VAL_W-1:0] q_val  [0:QN-1];
    logic [7:0]       q_tag  [0:QN-1];
    integer           q_wp = 0, q_rp = 0, cyc = 0, waited = 0, max_wait = 0;
    integer           n_req = 0, n_rsp = 0, n_full = 0;
    integer           bp = 0;                    // response stall probability, percent
    integer           quiet = 0;                 // clocks since rsp_ready was last low

    task issue(input [1:0] op, input integer k, input [VAL_W-1:0] v);
        begin
            req_valid <= 1;
            req_op    <= op;
            req_key   <= key_of(k);
            req_value <= v;
            req_tag   <= 8'(n_req * 37 + 5);
            waited = 0;
            @(posedge clk);
            while (req_ready !== 1) begin
                waited = waited + 1;
                if (waited > 100000) begin
                    fail("request never accepted", 0, 1);
                    $display("FAIL"); $finish;
                end
                @(posedge clk);
            end
            if (quiet > 40 + waited && waited > ((op == 1 || op == 2) ? PATIENCE : 0))
                fail("wait for req_ready", waited, PATIENCE);
            if (waited > max_wait) max_wait = waited;
            q_op[q_wp % QN] = op;  q_key[q_wp % QN] = k; q_val[q_wp % QN] = v;
            q_tag[q_wp % QN] = 8'(n_req * 37 + 5);
            q_cyc[q_wp % QN] = cyc; q_wait[q_wp % QN] = waited;
            q_wp = q_wp + 1;
            n_req = n_req + 1;
            req_valid <= 0;
        end
    endtask
    task idle(input integer n);
        repeat (n) @(posedge clk);
    endtask
    task drain;
        integer lim;
        begin
            lim = 0;
            while (q_rp != q_wp && lim < 5000) begin @(posedge clk); lim = lim + 1; end
            if (q_rp != q_wp) fail("responses missing", q_wp - q_rp, 0);
            idle(4);
        end
    endtask
    task settle;                                 // wait until the stash is empty
        integer lim;
        begin
            drain;
            lim = 0;
            while (stash_used != 0 && lim < 20000) begin @(posedge clk); lim = lim + 1; end
            if (stash_used !== 0) fail("stash does not drain", stash_used, 0);
            idle(4);
        end
    endtask
    integer n_rst = 0;
    logic poison = 0;                            // sets all valid bits, see g_snap
    integer ones = 0;                            // registers the next reset finds at all ones, set by the testbench
    task reset(input integer len);               // one clock must be enough
        begin
            n_rst = n_rst + 1;
            rst <= 1; req_valid <= 1; req_op <= 2'(n_rst);     // a request offered in the reset clock is dropped too
            #1 poison = 1; #1 poison = 0;
            if (ones == 1) begin dut.entries = '1; dut.claimed = '1; dut.stash_used = '1; dut.st_busy = '1; end
            if (ones == 2) begin dut.init_idx = '1; dut.pending = '1; end
            ones = 0;
            idle(len);
            req_valid <= 0;
            q_wp = 0; q_rp = 0;
            model_clear;
            rst <= 0;
            @(posedge clk);
        end
    endtask

    logic                r_hit, r_full, held = 0;
    logic [VAL_W+9:0]    held_rsp;
    integer              qi, qk;
    always @(posedge clk) begin
        cyc <= cyc + 1;
        rsp_ready <= ($unsigned($random(seed)) % 100) >= bp;
        quiet <= (rsp_ready && !rst) ? quiet + 1 : 0;
        if (rst) held <= 0;
        else begin
            if (held && (rsp_valid !== 1 || {rsp_tag, rsp_hit, rsp_full, rsp_value} !== held_rsp))
                fail("stalled response changed", 0, 1);
            held     <= rsp_valid && !rsp_ready;
            held_rsp <= {rsp_tag, rsp_hit, rsp_full, rsp_value};
            if (rsp_valid && rsp_ready) begin
                if (q_rp == q_wp) fail("unexpected response", 1, 0);
                else begin
                    qi = q_rp % QN; qk = q_key[qi];
                    checks = checks + 1;
                    n_rsp = n_rsp + 1;
                    if (rsp_tag !== q_tag[qi]) fail("tag", rsp_tag, q_tag[qi]);
                    if (rsp_hit !== present[qk]) fail("hit", rsp_hit, present[qk]);
                    if (rsp_value !== (present[qk] ? value[qk] : VAL_W'(0)))
                        fail("value", rsp_value, present[qk] ? value[qk] : 0);
                    if (rsp_full !== 1'b0) begin
                        n_full = n_full + 1;
                        if (rsp_full !== 1 || q_op[qi] == 0 || q_op[qi] == 3 || present[qk] ||
                            q_wait[qi] < PATIENCE) fail("rsp_full", rsp_full, 0);
                    end
                    if (quiet > 40 && cyc - q_cyc[qi] != 11) fail("latency", cyc - q_cyc[qi], 11);
                    if ((q_op[qi] == 1 || (q_op[qi] == 2 && !present[qk])) && !rsp_full) begin
                        if (!present[qk]) stored = stored + 1;
                        present[qk] = 1; value[qk] = q_val[qi];
                    end
                    if (q_op[qi] == 3 && present[qk]) begin present[qk] = 0; stored = stored - 1; end
                    q_rp = q_rp + 1;
                end
            end
        end
    end

    // ------------------------------------------------------------ audit of the stored state
    logic [KEY_W:0] snap [0:NE-1];
    logic           snap_go = 0, seen [0:NT-1];
    for (genvar p = 0; p < 2*WAYS; p++) begin : g_snap
        always @(posedge snap_go) for (int b = 0; b < NB; b++) snap[p*NB + b] = dut.g_place[p].u_ram.mem[b];
        always @(posedge poison) for (int b = 0; b < NB; b++) dut.g_place[p].u_ram.mem[b] = {1'b1, ~KEY_W'(b)};
    end
    // The places of bucket pb[0] in table 0 and pb[1] in table 1, without passing a clock.
    logic [KEY_W:0]         pk [0:NP-1];
    integer                 pb [0:1], at [0:NP-1];
    logic                   peek_go = 0;
    for (genvar p = 0; p < NP; p++) begin : g_peek
        always @(posedge peek_go) pk[p] = dut.g_place[p].u_ram.mem[pb[p/WAYS]];
    end
    task peek(input integer b0, b1);
        begin pb[0] = b0; pb[1] = b1; #1 peek_go = 1; #1 peek_go = 0; end
    endtask
    task audit_key(input logic [KEY_W-1:0] k, input integer t, input integer b, output integer n);
        begin
            n = key_num(k);
            if (n < 0) fail("unknown key stored", 64'(k), 0);
            else begin
                if (!present[n]) fail("deleted key stored", n, 0);
                if (seen[n]) fail("key stored twice", n, 0);
                seen[n] = 1;
                if (t < 2 && ref_hash(t, k) != b) fail("key in wrong bucket", b, ref_hash(t, k));
            end
        end
    endtask
    task audit;                                  // call with no request in flight
        integer cnt, scnt, n;
        begin
            @(negedge clk);
            snap_go = 1; #1 snap_go = 0;
            for (int i = 0; i < NT; i++) seen[i] = 0;
            cnt = 0; scnt = 0;
            for (int i = 0; i < NE; i++) begin
                if (snap[i][KEY_W] === 1'b1) begin
                    cnt = cnt + 1;
                    audit_key(snap[i][KEY_W-1:0], i / (WAYS*NB), i % NB, n);
                end else if (snap[i][KEY_W] !== 1'b0) fail("valid bit unknown", i, 0);
            end
            for (int s = 0; s < STASH; s++)
                if (dut.st_v[s]) begin
                    scnt = scnt + 1;
                    audit_key(dut.st_key[s], 2, 0, n);
                end
            checks = checks + 1;
            if (cnt + scnt != stored) fail("entries found", cnt + scnt, stored);
            if (entries !== stored) fail("entries output", entries, stored);
            if (stash_used !== scnt) fail("stash_used output", stash_used, scnt);
            if (dut.claimed !== scnt) fail("stash room claimed", dut.claimed, scnt);
            if (dut.pending !== 0) fail("responses counted as pending", dut.pending, 0);
            if (scnt == 0 && dut.st_busy !== 0) fail("move under way without entry", dut.st_busy, 0);
            @(posedge clk);
        end
    endtask

    // ------------------------------------------------------------ rules for displaced entries
    // The table an entry was last displaced from is recorded here per key, not taken from the design.
    integer from_tab [0:NT-1], turn [0:STASH-1], n_other = 0, kn;
    always @(posedge clk) if (!rst && !dut.init) begin
        if (dut.evict) begin
            if (dut.move5) begin
                kn = key_num(dut.s5.key);
                n_other = n_other + 1;
                if (kn < 0) fail("moved key unknown", 64'(dut.s5.key), 0);
                else if (int'(dut.k5.p) / WAYS != 1 - from_tab[kn])
                    fail("move displaces from table", int'(dut.k5.p) / WAYS, 1 - from_tab[kn]);
            end
            kn = key_num(dut.c5[dut.k5.p]);
            if (kn < 0) fail("displaced key unknown", 64'(dut.c5[dut.k5.p]), 0);
            else from_tab[kn] = int'(dut.k5.p) / WAYS;
        end
        // Moves started for other entries since this one was filled or had its turn.
        for (int s = 0; s < STASH; s++) begin
            if (!dut.st_v[s] || dut.st_busy[s] || (dut.mv_go && int'(dut.mv_slot) == s)) turn[s] = 0;
            else if (dut.mv_go) begin
                turn[s] = turn[s] + 1;
                if (turn[s] == STASH) fail("stash entry passed over", s, 0);
            end
        end
    end else for (int s = 0; s < STASH; s++) turn[s] = 0;

    // An entry written without displacing another takes the lowest free way of the emptier bucket, table 0 first.
    integer u0, u1, l0, l1;
    logic [WAYS*WAYS+NP:0]   occ = 0;              // {entries in table 0} * (WAYS+1) + {in table 1}: numbers of entries in the two buckets at such a write
    logic [NP-1:0]         only_free = 0;        // the place written was the only free one
    always @(posedge clk) if (!rst && !dut.init && dut.place && !dut.evict) begin
        u0 = 0; u1 = 0; l0 = -1; l1 = -1;
        for (int w = WAYS - 1; w >= 0; w--) begin
            if (dut.v5[w]) u0 = u0 + 1; else l0 = w;
            if (dut.v5[WAYS+w]) u1 = u1 + 1; else l1 = w;
        end
        if (int'(dut.k5.p) != ((u1 < u0) ? WAYS + l1 : l0)) fail("place of a new entry", dut.k5.p, (u1 < u0) ? WAYS + l1 : l0);
        occ[u0*(WAYS+1) + u1] = 1;
        if (u0 + u1 == NP - 1) only_free[dut.k5.p] = 1;
    end

    // ------------------------------------------------------------ events reached inside the design
    integer c_putev = 0, c_mvev = 0, c_mvok = 0, c_mvgone = 0, c_late = 0, c_vic = 0;
    integer c_f5 = 0, c_f6 = 0, c_f7 = 0, c_sget = 0, c_sput = 0, c_sdel = 0, c_ref = 0, c_norsv = 0, c_disp = 0;
    always @(posedge clk) if (!rst && !dut.init) begin
        if (dut.evict && dut.new5)                             c_putev  <= c_putev + 1;
        if (dut.evict && dut.move5)                            c_mvev   <= c_mvev + 1;
        if (dut.move5 && !dut.evict)                           c_mvok   <= c_mvok + 1;
        if (dut.s5.mov && !dut.hit_st)                         c_mvgone <= c_mvgone + 1;
        if (dut.s5.mov && dut.hit_st && dut.mv_late)           c_late   <= c_late + 1;
        if (dut.s5.mov && dut.hit_st &&                        // held by a displaced value, not by a PUT
            ((dut.s6_sw && !dut.s6_new && dut.s6_slot == dut.hit_s) ||
             (dut.s7_sw && !dut.s7_new && dut.s7_slot == dut.hit_s) ||
             (dut.s8_sw && !dut.s8_new && dut.s8_slot == dut.hit_s))) c_disp <= c_disp + 1;
        if (dut.d_push && dut.vic_m && dut.s4.ext)             c_vic    <= c_vic + 1;
        if (dut.k5.we && dut.s4.ext && dut.eq5)                c_f5     <= c_f5 + 1;
        if (dut.k6.we && dut.s4.ext && dut.eq6)                c_f6     <= c_f6 + 1;
        if (dut.k7.we && dut.s4.ext && dut.eq7)                c_f7     <= c_f7 + 1;
        if (dut.s5.ext && dut.hit_st && dut.s5.op == 0)        c_sget   <= c_sget + 1;
        if (dut.s5.ext && dut.hit_st && dut.s5.op == 1)        c_sput   <= c_sput + 1;
        if (dut.s5.ext && dut.hit_st && dut.s5.op == 3)        c_sdel   <= c_sdel + 1;
        if (dut.refuse)                                        c_ref    <= c_ref + 1;
        if (dut.ins5 && !dut.s5.rsv && !dut.refuse)            c_norsv  <= c_norsv + 1;
    end

    // Only a PUT or ADD waits while a response can be accepted, and without room it is admitted after exactly PATIENCE such
    // clocks; clocks without room for the response do not count.
    integer rw = 0, c_nocred = 0;
    always @(posedge clk)
        if (rst || dut.init || !req_valid) rw <= 0;
        else if (!req_ready) begin
            if (dut.credit) begin
                rw <= rw + 1;
                if (req_op == 0 || req_op == 3 || rw >= PATIENCE) fail("request kept waiting", rw, PATIENCE);
            end else if (!dut.room && (req_op == 1 || req_op == 2)) c_nocred <= c_nocred + 1;
        end else begin
            if ((req_op == 1 || req_op == 2) && !dut.room && rw != PATIENCE) fail("clocks waited for stash room", rw, PATIENCE);
            rw <= 0;
        end

    // One-bit neighbours met by the comparisons, see the head of the file. Recorded while the constructed cases run.
    logic mon = 0;
    function automatic logic one_bit(input logic [63:0] x);      // $onehot is unreliable in the Icarus version used
        one_bit = (x != 0) && ((x & (x - 64'd1)) == 0);
    endfunction
    function automatic logic [3:0] slice(input logic [63:0] x);  // the 16-bit part that holds all ones of x
        slice = (x == 0) ? 4'd0 : {x[47:0] == 0, {x[63:48], x[31:0]} == 0, {x[63:32], x[15:0]} == 0, x[63:16] == 0};
    endfunction
    logic [1:0][KEY_W-1:0]         col0 = 0;                          // key bits that take no part in the table's hash
    // Per place; second index: the key compared comes from the RAM or the write 1, 2 or 3 clocks ahead.
    logic [NP-1:0][3:0][KEY_W-1:0] near_key = 0;
    logic [NP-1:0][3:0][3:0]       near_sl = 0;
    logic [NP-1:0][LGB-1:0]        near_i5 = 0, near_i6 = 0, near_i7 = 0;
    logic [NP*LGB-1:0]             near_vic = 0;
    logic [NP-1:0][WW:0]           near_p5 = 0, near_p6 = 0, near_p7 = 0;
    logic [NP-1:0][11:0]           young = 0;          // two writes ahead to the place, valid bits differ: {pair, newer bit, insert}
    logic [NP-1:0][2:0]            vic_src = 0;        // read of the entry being displaced, its key from RAM, k6, k7
    logic [NP-1:0][3:0]            ev_src = 0;         // displaced key from RAM, k5, k6, k7
    logic [NP-1:0]                 vic_put = 0, vic_mov = 0;           // places displaced from
    // Per stash entry
    logic [STASH-1:0][KEY_W-1:0]   near_st = 0;
    logic [STASH-1:0]              gone_del = 0, gone_mov = 0;         // left by DEL or move, next request asks for its key
    logic [STASH-1:0]              gone_rep = 0;       // moved and replaced by a displaced one, next request asks for it
    logic [STASH-1:0]              vic_sl = 0;         // filled by a displaced entry, next request asks for it
    logic [STASH-1:0]              go_pop = 0;         // move started in the clock the entry is deleted
    logic [3*STASH-1:0]            late1 = 0;          // move held back by the value write in stage 6, 7 or 8 alone
    logic [4*STASH-1:0]            st_op = 0;          // hit by GET, PUT, ADD, DEL
    logic [2*STASH-1:0]            from_use = 0;       // moved entry displaces another; table it came from
    logic [NP-1:0][3:0]            tab_op = 0;         // per place: hit by GET, PUT, ADD, DEL
    integer                        c_both = 0, c_bothp = 0;   // stash room reserved and returned in one clock, by a request or a freed entry
    // OR over the values found by resets
    logic [LGB+WW+1:0]             or_ent = 0;
    logic [$clog2(STASH):0]        or_claim = 0, or_used = 0;
    logic [STASH-1:0]              or_busy = 0, or_stv = 0;
    logic [LGB-1:0]                or_idx = 0;
    logic [4:0]                    or_pend = 0;
    localparam int NR = 21;
    logic [NR-1:0]             rst_set = 0;           // control registers that held a set value in a reset clock
    for (genvar p = 0; p < NP; p++) begin : g_near
        localparam int T = p / WAYS;
        logic             w5, w6, w7, sv, here;
        logic [1:0]       src, src_r;                  // youngest write ahead to this place and bucket, 0: none
        logic [KEY_W-1:0] dx;
        logic [LGB-1:0]   e5, e6, e7;
        logic [WW:0]      p5, p6, p7;
        always @(posedge clk) if (mon && !rst && !dut.init) begin
            e5 = dut.k5.idx ^ dut.i4[T]; e6 = dut.k6.idx ^ dut.i4[T]; e7 = dut.k7.idx ^ dut.i4[T];
            p5 = dut.k5.p ^ (WW+1)'(p);  p6 = dut.k6.p ^ (WW+1)'(p);  p7 = dut.k7.p ^ (WW+1)'(p);
            w5 = dut.k5.we && p5 == 0 && e5 == 0;
            w6 = dut.k6.we && p6 == 0 && e6 == 0;
            w7 = dut.k7.we && p7 == 0 && e7 == 0;
            src = w5 ? 2'd1 : w6 ? 2'd2 : w7 ? 2'd3 : 2'd0;
            if (dut.evict && dut.new5 && int'(dut.k5.p) == p) ev_src[p][src_r] = 1;
            src_r = src;
            if (dut.s4.ext) begin
                sv = w5 ? dut.k5.v : w6 ? dut.k6.v : w7 ? dut.k7.v : dut.g_place[p].q_v;
                dx = (w5 ? dut.k5.key : w6 ? dut.k6.key : w7 ? dut.k7.key : dut.g_place[p].q_k) ^ dut.s4.key;
                if (sv && one_bit(dx)) near_key[p][src] = near_key[p][src] | dx;
                if (sv && KEY_W == 64) near_sl[p][src] = near_sl[p][src] | slice(64'(dx));
                here = dut.g_place[p].q_v && dut.g_place[p].q_k == dut.s4.key && src == 0;    // the request's key is at place p
                if (here && dut.k5.we && p5 == 0 && one_bit(e5)) near_i5[p] = near_i5[p] | e5;
                if (here && dut.k6.we && p6 == 0 && one_bit(e6)) near_i6[p] = near_i6[p] | e6;
                if (here && dut.k7.we && p7 == 0 && one_bit(e7)) near_i7[p] = near_i7[p] | e7;
                if (here && dut.k5.we && e5 == 0 && one_bit(p5)) near_p5[p] = near_p5[p] | p5;
                if (here && dut.k6.we && e6 == 0 && one_bit(p6)) near_p6[p] = near_p6[p] | p6;
                if (here && dut.k7.we && e7 == 0 && one_bit(p7)) near_p7[p] = near_p7[p] | p7;
                if (here && dut.evict && dut.s4.op == 0 && p5 == 0 && one_bit(e5)) near_vic[p*LGB +: LGB] = near_vic[p*LGB +: LGB] | e5;
                if (w5 && w6 && dut.k5.v != dut.k6.v)        young[p][{2'd0, dut.k5.v, dut.s4.op != 0}] = 1;
                if (!w5 && w6 && w7 && dut.k6.v != dut.k7.v) young[p][{2'd1, dut.k6.v, dut.s4.op != 0}] = 1;
                if (w5 && !w6 && w7 && dut.k5.v != dut.k7.v) young[p][{2'd2, dut.k5.v, dut.s4.op != 0}] = 1;
                if (dut.evict && dut.new5 && w5 && dut.s4.op == 0 && dut.s4.key == dut.c5[p]) vic_src[p][w6 ? 1 : w7 ? 2 : 0] = 1;
            end
            if (dut.s5.ext && dut.hit_tab && int'(dut.hit_p) == p) tab_op[p][dut.s5.op] = 1;
        end else src_r = 0;
    end
    wire l6 = dut.s6_sw && dut.s6_slot == dut.hit_s, l7 = dut.s7_sw && dut.s7_slot == dut.hit_s,
         l8 = dut.s8_sw && dut.s8_slot == dut.hit_s;
    logic again;
    always @(posedge clk) if (mon && !rst && !dut.init) begin
        again = dut.s4.ext && dut.st_v[dut.d_slot] && dut.st_key[dut.d_slot] == dut.s4.key;
        if (dut.s4.ext)
            for (int s = 0; s < STASH; s++)
                if (dut.st_v[s] && one_bit(dut.st_key[s] ^ dut.s4.key)) near_st[s] = near_st[s] | (dut.st_key[s] ^ dut.s4.key);
        if (dut.evict && dut.new5)  vic_put[dut.k5.p] = 1;
        if (dut.evict && dut.move5) vic_mov[dut.k5.p] = 1;
        if (dut.s5.mov && dut.hit_st && one_bit({l8, l7, l6})) late1[3*int'(dut.hit_s) +: 3] = late1[3*int'(dut.hit_s) +: 3] | {l8, l7, l6};
        if (dut.d_pop && dut.del5 && again) gone_del[dut.d_slot] = 1;
        if (dut.d_pop && dut.move5 && again) gone_mov[dut.d_slot] = 1;
        if (dut.evict && dut.move5 && again && dut.s4.op == 0) gone_rep[dut.d_slot] = 1;
        if (dut.evict && dut.new5 && dut.s4.ext && dut.s4.op == 0 && dut.s4.key == dut.c5[dut.k5.p]) vic_sl[dut.d_slot] = 1;
        if (dut.mv_go && dut.d_pop && dut.mv_slot == dut.d_slot) go_pop[dut.mv_slot] = 1;
        if (dut.s5.ext && dut.hit_st) st_op[4*int'(dut.hit_s) + int'(dut.s5.op)] = 1;
        if (dut.evict && dut.move5) from_use[2*int'(dut.hit_s) + int'(dut.st_from[dut.hit_s])] = 1;
        if (dut.fire && dut.is_ins && dut.room) begin
            if (dut.s5.ext && dut.s5.rsv && !dut.evict) c_both = c_both + 1;
            if (dut.d_pop) c_bothp = c_bothp + 1;
        end
    end
    always @(posedge clk) if (rst === 1 && mon) begin
        or_ent = or_ent | dut.entries; or_claim = or_claim | dut.claimed; or_used = or_used | dut.stash_used;
        or_busy = or_busy | dut.st_busy; or_stv = or_stv | dut.st_v; or_pend = or_pend | dut.pending;
        if (dut.init) or_idx = or_idx | dut.init_idx;
    end
    always @(posedge clk) if (rst === 1)
        rst_set <= rst_set | {(req_valid && req_ready) === 1, dut.s1.ext === 1, dut.s2.ext === 1, dut.s3.ext === 1, dut.s4.ext === 1, dut.s5.ext === 1,
                              dut.s1.mov === 1, dut.s2.mov === 1, dut.s3.mov === 1, dut.s4.mov === 1, dut.s5.mov === 1,
                              dut.s6_ext === 1, dut.s7_ext === 1, dut.s8_ext === 1, dut.s9_ext === 1,
                              &dut.st_v === 1, |dut.st_busy === 1, dut.entries >= CAP,
                              dut.pending === 16 && rsp_valid === 1, dut.u_rsp.wp[3:0] !== 0 && dut.u_rsp.rp[3:0] !== 0,
                              |dut.init_idx === 1 && dut.init === 1};
    function automatic integer cnt(input logic [4*NP*KEY_W-1:0] x);      // ones in x
        cnt = 0; for (int i = 0; i < 4*NP*KEY_W; i++) if (x[i]) cnt = cnt + 1;
    endfunction
    logic [4*NP*KEY_W-1:0] want_key;
    logic [WAYS*WAYS+NP:0]   want_occ;
    task coverage;
        begin
            for (int t = 0; t < 2; t++) for (int b = 0; b < KEY_W; b++)
                if (ref_hash(t, KEY_W'(1) << b) == 0) col0[t] = col0[t] | (KEY_W'(1) << b);
            // A key bit that takes part in a table's hash cannot be the only difference within one of its buckets.
            for (int p = 0; p < NP; p++) for (int s = 0; s < 4; s++) want_key[(4*p + s)*KEY_W +: KEY_W] = (p < WAYS) ? col0[0] : col0[1];
            if (near_key !== want_key) fail("key neighbours per place", cnt(near_key), cnt(want_key));
            if (SEC == 3 && (col0[0] | col0[1]) !== '1) fail("key bits with a neighbour in a bucket", cnt(col0[0] | col0[1]), KEY_W);
            // At the default size all key bits take part; there differences within 16 bits are required.
            if (BIG != 0 && near_sl !== '1) fail("keys differing in 16 bits per place", cnt(near_sl), 16*NP);
            if (near_st !== '1) fail("key neighbours in the stash", cnt(near_st), STASH*KEY_W);
            if (near_i5 !== '1 || near_i6 !== '1 || near_i7 !== '1) fail("bucket neighbours in forwarding",
                cnt(near_i5) + cnt(near_i6) + cnt(near_i7), 3*NP*LGB);
            if (near_vic !== '1) fail("bucket neighbours of a displaced entry", cnt(near_vic), NP*LGB);
            if (near_p5 !== '1 || near_p6 !== '1 || near_p7 !== '1) fail("place neighbours in forwarding",
                cnt(near_p5) + cnt(near_p6) + cnt(near_p7), 3*NP*(WW+1));
            if (young !== '1) fail("two writes ahead to one place", cnt(young), 12*NP);
            if (vic_src !== '1) fail("read of an entry being displaced", cnt(vic_src), 3*NP);
            if (ev_src !== '1) fail("sources of the displaced key", cnt(ev_src), 4*NP);
            if (vic_put !== '1 || vic_mov !== '1) fail("places displaced from", cnt(vic_put) + cnt(vic_mov), 2*NP);
            if (only_free !== '1) fail("only free place", cnt(only_free), NP);
            if (tab_op !== '1) fail("hits per place and operation", cnt(tab_op), 4*NP);
            want_occ = '1; want_occ[WAYS*WAYS+NP] = 0;
            if (occ !== want_occ) fail("fill of the two buckets", cnt(occ), cnt(want_occ));
            if (gone_del !== '1 || gone_mov !== '1 || gone_rep !== '1) fail("request for an entry leaving the stash",
                cnt(gone_del) + cnt(gone_mov) + cnt(gone_rep), 3*STASH);
            if (vic_sl !== '1) fail("request for an entry entering the stash", cnt(vic_sl), STASH);
            if (go_pop !== '1) fail("move started while the entry is deleted", cnt(go_pop), STASH);
            if (late1 !== '1) fail("value write that holds a move back", cnt(late1), 3*STASH);
            if (st_op !== '1) fail("hits per stash entry and operation", cnt(st_op), 4*STASH);
            if (from_use !== '1) fail("tables a stash entry came from", cnt(from_use), 2*STASH);
            if (c_both == 0 || c_bothp == 0) fail("stash room reserved and returned in one clock", c_both, c_bothp);
            if (c_nocred < 2*PATIENCE) fail("insert waiting while responses are stalled", c_nocred, 2*PATIENCE);
            if (rst_set !== '1) fail("registers set in a reset clock", rst_set, {NR{1'b1}});
            if (or_ent !== '1 || or_claim !== '1 || or_used !== '1 || or_busy !== '1 || or_stv !== '1 || or_idx !== '1 || or_pend !== '1)
                fail("register bits set in a reset clock", cnt({or_ent, or_claim, or_used, or_busy, or_stv, or_idx, or_pend}), 0);
            $display("%m: %0d key bits, %0d 16-bit parts per place; stash %0d, bucket %0d, victim %0d, place %0d; reserved and returned %0d/%0d",
                     cnt(near_key), cnt(near_sl), cnt(near_st), cnt(near_i5) + cnt(near_i6) + cnt(near_i7), cnt(near_vic),
                     cnt(near_p5) + cnt(near_p6) + cnt(near_p7), c_both, c_bothp);
            $display("%m: evict put %0d move %0d, move ok %0d key gone %0d value late %0d (displaced %0d), victim forward %0d",
                     c_putev, c_mvev, c_mvok, c_mvgone, c_late, c_disp, c_vic);
            $display("%m: forward %0d/%0d/%0d, stash hit get %0d put %0d del %0d, refused %0d, admitted without room %0d",
                     c_f5, c_f6, c_f7, c_sget, c_sput, c_sdel, c_ref, c_norsv);
            if (c_putev == 0 || c_mvev == 0 || c_mvok == 0 || c_mvgone == 0 || c_late == 0 || c_vic == 0 ||
                c_f5 == 0 || c_f6 == 0 || c_f7 == 0 || c_sget == 0 || c_sput == 0 || c_sdel == 0 ||
                c_ref == 0 || c_norsv == 0 || n_other == 0 ||
                (STASH > 2 && c_disp == 0)) fail("case never reached", 0, 1);
        end
    endtask

    // ------------------------------------------------------------ stimulus
    function automatic integer rnd(input integer n);
        rnd = $unsigned($random(seed)) % n;
    endfunction
    function automatic [VAL_W-1:0] rval(input integer dummy);
        rval = VAL_W'({$random(seed), $random(seed)});
    endfunction

    // n operations on keys lo..lo+nk-1; ops are drawn with weights (percent) for GET, PUT, ADD.
    task traffic(input integer n, lo, nk, wget, wput, wadd, gap);
        integer r;
        begin
            for (int i = 0; i < n; i++) begin
                if (rnd(100) < gap) idle(1 + rnd(8));
                r = rnd(100);
                issue(r < wget ? 2'd0 : r < wget+wput ? 2'd1 : r < wget+wput+wadd ? 2'd2 : 2'd3,
                      lo + rnd(nk), rval(0));
            end
        end
    endtask

    task start;
        begin
            $readmemh("ref.hex", ref_mem);
            for (int i = 0; i < 160; i++) key_tab[i] = KEY_W'(ref_mem[30 + i]);
            for (int i = 0; i < NX; i++) xkey[i] = KEY_W'(ref_mem[190 + NX*SEC + i]);
            xkey[NX] = '0;
            for (int i = 0; i < 4096; i++) guess[i] = 0;
            if (BIG == 0) for (int i = 0; i < 160; i++) guess[fold(key_tab[i])] = i;
            for (int i = 0; i < NX; i++) guess[fold(xkey[i])] = NK + i;
            run = 1;
            reset(1);
        end
    endtask

    task random_rounds(input integer n);
        integer lo, nk, g, p;
        begin
            for (int r = 0; r < n; r++) begin
                case (r % 4) 0: bp = 0; 1: bp = 30; 2: bp = 0; default: bp = 85; endcase
                case (rnd(4))
                    0: begin lo = 0;       nk = NK; end            // whole universe, more than capacity
                    1: begin lo = 0;       nk = 12 + rnd(24); end  // colliding keys
                    2: begin lo = rnd(NK-6); nk = 1 + rnd(6); end  // a few hot keys
                    default: begin lo = rnd(NK/2); nk = NK/2; end
                endcase
                g = (rnd(2) == 0) ? 0 : 40;
                case (rnd(4))
                    0: traffic(800, lo, nk, 25, 45, 10, g);       // growing
                    1: traffic(800, lo, nk, 10, 20, 20, g);       // shrinking
                    2: traffic(800, lo, nk, 5, 80, 10, g);        // almost only writes
                    default: traffic(800, lo, nk, 60, 15, 5, g);
                endcase
                if (r % 5 == 4) begin                              // reset in full flight
                    reset((r % 10 == 4) ? 1 : 1 + rnd(3));
                    traffic(20, 0, NK, 100, 0, 0, 0);              // everything is gone
                end
                drain;
                audit;
                if (r % 3 == 0) all_room;
            end
            bp = 0;
        end
    endtask

    // Empty the store by deletes. All stash room must be available again: STASH inserts in a row are
    // accepted without a wait. A reservation lost on the way would only show as slower inserts.
    task all_room;
        begin
            bp = 0;
            for (int i = 0; i < NK; i++) issue(2'd3, i, 0);
            settle; idle(50); audit;
            if (stored != 0) fail("not empty after deletes", stored, 0);
            for (int i = 0; i < STASH; i++) begin
                issue(2'd1, 34 + i, rval(0));
                if (waited != 0) fail("insert waits without displaced entries", waited, 0);
            end
            drain;
        end
    endtask

    // Keys 0..13 share both buckets: 2*WAYS of them fit into the tables, STASH more stay in the
    // stash for good, and the rest must be refused. Other keys still find their free places.
    task colliding_keys;
        integer f0, cap;
        begin
            reset(1); idle(60);
            cap = 2*WAYS + STASH; f0 = n_full;
            for (int i = 0; i < 14; i++) begin issue(2'd1, i, VAL_W'(1000 + i)); idle(30); end
            drain; audit;
            if (stored != cap) fail("colliding keys stored", stored, cap);
            if (n_full - f0 != 14 - cap) fail("colliding keys refused", n_full - f0, 14 - cap);
            if (stash_used !== STASH) fail("stash not full", stash_used, STASH);
            for (int i = 0; i < 14; i++) issue(2'd0, i, 0);
            for (int i = 40; i < 60; i++) issue(2'd2, i, VAL_W'(i));   // each waits, then a free place
            drain; audit;
            if (stored != cap + 20) fail("free places not used", stored, cap + 20);
            traffic(600, 0, 14, 40, 40, 20, 20);                   // updates and refusals, no deletes
            drain; audit;
            if (stored != cap + 20) fail("entries lost", stored, cap + 20);
            for (int i = 0; i < 14; i++) begin                     // deletes let the stash drain
                issue(2'd3, i, 0); idle(20 + rnd(20));
            end
            settle; audit;
            if (stored != 20) fail("left after deletes", stored, 20);
        end
    endtask

    // Single inserts into a store without displaced entries: the place is known in advance.
    task placement;
        integer h0, h1, o0, o1, f0, f1, where, k, n;
        begin
            reset(1); idle(60);
            n = 0;
            for (int i = 0; i < 400; i++) begin
                k = 34 + rnd(NK - 34);
                if (present[k] || stored > NE/2) issue(2'd3, k, 0);
                else begin
                    settle;
                    @(negedge clk); snap_go = 1; #1 snap_go = 0;
                    h0 = ref_hash(0, key_tab[k]); h1 = ref_hash(1, key_tab[k]);
                    o0 = 0; o1 = 0; f0 = -1; f1 = -1;
                    for (int w = 0; w < WAYS; w++) begin
                        if (snap[w*NB + h0][KEY_W])        o0 = o0 + 1; else if (f0 < 0) f0 = w;
                        if (snap[(WAYS+w)*NB + h1][KEY_W]) o1 = o1 + 1; else if (f1 < 0) f1 = w;
                    end
                    @(posedge clk);
                    issue(2'd2, k, rval(0));
                    if (o0 < WAYS || o1 < WAYS) begin
                        drain;
                        @(negedge clk); snap_go = 1; #1 snap_go = 0;
                        where = (o1 < o0) ? (WAYS+f1)*NB + h1 : f0*NB + h0;
                        if (snap[where] !== {1'b1, key_tab[k]}) fail("not in the expected place", k, where);
                        checks = checks + 1; n = n + 1;
                        @(posedge clk);
                    end
                end
            end
            settle; audit;
            if (n < 100) fail("too few placement checks", n, 100);
        end
    endtask

    // One-clock reset with one insert or a burst at every distance into the pipeline. Nothing accepted
    // before may answer, be stored or change the counts afterwards.
    task reset_sweep;
        begin
            for (int d = 0; d < 28; d++) begin
                for (int i = 0; i < ((d < 14) ? 1 : 14); i++) issue(2'd1, i, rval(0));
                idle(d % 14);
                reset(1);
                for (int i = 0; i < 14; i++) issue(2'd0, i, 0);
                drain; audit;
            end
        end
    endtask

    // A key whose value is still on its way to the stash meets a move. Keys c..c+R-1 share both buckets, so
    // 2*WAYS fit and moves rotate the rest. DEL k, PUT k, PUT j in a row: if k was in the stash and j displaces
    // it again, the move started for the old stash entry reaches the decision 1 to 3 clocks after j.
    localparam int R = (STASH == 2) ? NP + 1 : NP + 2;    // resident keys
    task displaced_moved(input integer rounds, c);
        integer k, j;
        begin
            if (BIG == 0) fresh;                           // the default store is empty here and its sweep is long
            for (int i = 0; i < R; i++) begin issue(2'd1, c + i, rval(0)); idle(30); end
            for (int n = 0; n < rounds; n++) begin
                k = c + rnd(R); j = c + 12 + (n % 2);
                issue(2'd3, k, 0);
                issue(2'd1, k, rval(0));
                issue(2'd1, j, rval(0));
                idle(1 + rnd(4));
                issue(2'd3, j, 0);
                idle(rnd(4));
                if (n % (BIG != 0 ? 100 : 25) == 24) begin
                    for (int i = 0; i < 14; i++) issue(2'd0, c + i, 0);
                    drain; audit;
                    if (stored != R) fail("keys stored", stored, R);
                end
            end
        end
    endtask

    // One key at a time until several are refused. Refused means both buckets really are full.
    task fill_small;
        integer f0, h0, h1, full;
        begin
            reset(1); idle(60);
            for (int i = 34; i < NK; i++) begin
                f0 = n_full;
                issue(2'd1, i, rval(0));
                drain;
                if (n_full != f0) begin
                    @(negedge clk); snap_go = 1; #1 snap_go = 0;
                    h0 = ref_hash(0, key_tab[i]); h1 = ref_hash(1, key_tab[i]);
                    full = 1;
                    for (int w = 0; w < WAYS; w++)
                        if (!snap[w*NB + h0][KEY_W] || !snap[(WAYS+w)*NB + h1][KEY_W]) full = 0;
                    if (!full) fail("refused with a free place", i, 0);
                    checks = checks + 1;
                    @(posedge clk);
                end
            end
            audit;
            $display("%m: %0d entries in %0d places and %0d stash entries", stored, NE, STASH);
            if (stored < NE*85/100) fail("store refuses too early", stored, NE*85/100);
            for (int i = 0; i < NK; i++) issue(2'd0, i, 0);
            drain;
        end
    endtask

    // ------------------------------------------------------------ cases built from keys at chosen buckets
    // One-clock reset, exact length of the sweep, empty store afterwards.
    task fresh;
        integer n;
        begin
            reset(1);
            n = 0;
            while (req_ready !== 1 && n < 2*NB + 20) begin @(posedge clk); n = n + 1; end
            if (n != NB) fail("length of the reset sweep", n, NB);
            quiet = 0;
            audit;
        end
    endtask
    task get_absent(input logic [KEY_W-1:0] k);
        begin xkey[NX] = k; issue(2'd0, ANY, 0); end
    endtask
    task spacer(input integer n);                // requests that write nothing
        repeat (n) get_absent(KEY_W'({$random(seed), $random(seed)}));
    endtask
    task clear_chosen;
        begin
            for (int i = 0; i < NX; i++) if (i < N - NK + LGB*NP) issue(2'd3, NK + i, 0);
            settle; idle(10);
        end
    endtask
    task take_snap;
        begin @(negedge clk); snap_go = 1; #1 snap_go = 0; @(posedge clk); end
    endtask
    // Place an insert issued n - 6 clocks from now displaces from, if both buckets are full. Call it right after a clock edge.
    function automatic integer victim(input integer n);
        logic [15:0] x;
        x = dut.lfsr;
        for (int i = 0; i < n; i++) x = {1'b0, x[15:1]} ^ (x[0] ? 16'hB400 : 16'h0);
        victim = int'({x[0], x[1 +: WW]});
    endfunction
    task wait_victim(input integer n, input logic [NP-1:0] want, output integer p);
        integer lim;
        begin
            lim = 0; p = victim(n);
            while (!want[p] && lim < 2000) begin @(posedge clk); p = victim(n); lim = lim + 1; end
        end
    endtask
    // at[p]: the chosen key at place p of bucket b0 of table 0 or b1 of table 1, all of them taken
    task get_at(input integer b0, b1);
        begin
            peek(b0, b1);
            for (int p = 0; p < NP; p++) begin
                at[p] = key_num(pk[p][KEY_W-1:0]);
                if (pk[p][KEY_W] !== 1 || at[p] < NK) begin fail("place not taken by a chosen key", p, 0); at[p] = G; end
            end
        end
    endtask

    // For every place p and index bit j: a write to place p of bucket X, and 1, 2 and 3 clocks later a read of the key
    // at place p of bucket X^2^j. All places of these buckets are taken, so addresses that differ in one bit are too.
    integer nat [0:15*NP-1];
    task near_buckets;
        integer x, p, j;
        logic [NP-1:0] want;
        begin
            clear_chosen;
            x = ref_hash(0, key_of(G));
            for (int i = 0; i < LGB*NP; i++) issue(2'd1, N + i, rval(0));
            for (int i = 0; i < NP; i++) issue(2'd1, G + i, rval(0));
            settle; audit;
            for (int b = 0; b < LGB; b++) begin
                get_at(x ^ (1 << b), x ^ (1 << b)); @(posedge clk);
                for (int i = 0; i < NP; i++) nat[b*NP + i] = at[i];
            end
            get_at(x, x); @(posedge clk);
            for (int a = 0; a < NP; a++) for (int b = 0; b < LGB; b++) begin
                issue(2'd3, at[a], 0);       for (int d = 0; d < 3; d++) issue(2'd0, nat[((b + d) % LGB)*NP + a], 0);
                issue(2'd1, at[a], rval(0)); for (int d = 0; d < 3; d++) issue(2'd0, nat[((b + d) % LGB)*NP + a], 0);
            end
            idle(20);
            // The same for an entry displaced from bucket X one clock ahead of the read; it returns to its place.
            for (int n = 0; n < 2*NP*LGB && near_vic !== '1; n++) begin
                for (int i = 0; i < NP; i++) want[i] = (near_vic[i*LGB +: LGB] !== '1);
                wait_victim(6, want, p);
                j = 0; for (int b = LGB - 1; b >= 0; b--) if (!near_vic[p*LGB + b]) j = b;
                issue(2'd1, G + NP, rval(0)); issue(2'd0, nat[j*NP + p], 0); issue(2'd3, G + NP, 0); idle(16);
            end
            for (int i = 0; i < NX; i++) if (present[NK + i]) issue(2'd0, NK + i, 0);
            drain; audit;
            if (stored != (LGB + 1)*NP || stash_used !== 0) fail("keys stored", stored, (LGB + 1)*NP);
        end
    endtask

    // All places of bucket X in both tables taken: a write to place a, and 1, 2 and 3 clocks later a read of the key at
    // place b, for all a and b. Then one insert for every number of entries in the two buckets.
    task near_places;
        integer x, old [0:NP-1];
        begin
            clear_chosen;
            x = ref_hash(0, key_of(G));
            for (int j = 0; j < NP; j++) issue(2'd1, G + j, rval(0));
            settle; audit; get_at(x, x); @(posedge clk);
            for (int a = 0; a < NP; a++) for (int b = 0; b < NP - 1; b++) begin
                issue(2'd3, at[a], 0);       for (int d = 0; d < 3; d++) issue(2'd0, at[(a + 1 + (b + d) % (NP-1)) % NP], 0);
                issue(2'd1, at[a], rval(0)); for (int d = 0; d < 3; d++) issue(2'd0, at[(a + 1 + (b + d) % (NP-1)) % NP], 0);
            end
            drain;
            for (int p = 0; p < NP; p++) old[p] = at[p];
            get_at(x, x); @(posedge clk);
            for (int p = 0; p < NP; p++) if (at[p] != old[p]) fail("key not back at its place", at[p], old[p]);
            for (int o0 = 0; o0 <= WAYS; o0++) for (int o1 = 0; o1 <= WAYS; o1++) if (o0 + o1 < NP) begin
                for (int p = 0; p < NP; p++) if (p < WAYS ? p >= o0 : p - WAYS >= o1) issue(2'd3, at[p], 0);
                issue(2'd2, G + NP, rval(0)); issue(2'd0, G + NP, 0); issue(2'd3, G + NP, 0);
                for (int p = 0; p < NP; p++) if (p < WAYS ? p >= o0 : p - WAYS >= o1) issue(2'd1, at[p], rval(0));
                idle(8); get_at(x, x); @(posedge clk);
            end
            for (int j = 0; j < NP; j++) begin issue(2'd2, G + j, rval(0)); issue(2'd0, G + j, 0); end
            drain; audit;
            if (stored != NP || stash_used !== 0) fail("keys stored", stored, NP);
        end
    endtask

    // Keys whose buckets differ between the tables. At every place p: two or three writes to p in the clocks ahead of a
    // read, of an insert that needs the place, and of an insert that displaces the entry just written there.
    task forwards;
        integer x, y, p, a, b, c, old [0:NP-1];
        logic [NP-1:0] want;
        begin
            clear_chosen;
            x = ref_hash(0, key_of(H)); y = ref_hash(1, key_of(H)); b = H + NP; c = H + NP + 1;
            for (int j = 0; j < NP; j++) issue(2'd1, H + j, rval(0));
            settle; audit; get_at(x, y); @(posedge clk);
            for (int i = 0; i < NP; i++) old[i] = at[i];
            for (int v = 0; v < 4; v++) begin
                want = '1;
                while (want != 0) begin
                    wait_victim(6 + ((v == 3) ? 3 : 2 + v), want, p);
                    if (!want[p]) for (int i = 0; i < NP; i++) if (want[i]) p = i;
                    want[p] = 0; a = at[p];
                    issue(2'd3, a, 0); if (v == 3) spacer(1);
                    issue(2'd1, b, rval(0)); if (v < 3) spacer(v);
                    issue(2'd1, c, rval(0)); issue(2'd0, b, 0); issue(2'd3, c, 0);     // c displaces b from place p
                    idle(16);
                    issue(2'd3, b, 0); issue(2'd1, a, rval(0)); issue(2'd0, a, 0); idle(8);
                end
                for (int q = 0; q < NP; q++) begin
                    a = at[q];
                    issue(2'd3, a, 0); issue(2'd1, b, rval(0)); if (v == 3) spacer(1);
                    issue(2'd3, b, 0); if (v < 3) spacer(v);
                    issue(2'd1, a, rval(0)); issue(2'd0, a, 0); spacer(3);
                    issue(2'd3, a, 0); if (v == 3) spacer(1);
                    issue(2'd1, a, rval(0)); if (v < 3) spacer(v);
                    issue(2'd0, a, 0); spacer(3);
                    issue(2'd3, a, 0); issue(2'd1, a, rval(0)); if (v == 3) spacer(1);
                    issue(2'd3, a, 0); if (v < 3) spacer(v);
                    issue(2'd0, a, 0); issue(2'd2, a, rval(0)); issue(2'd0, a, 0); spacer(3);
                end
            end
            drain; audit; get_at(x, y); @(posedge clk);
            for (int i = 0; i < NP; i++) if (at[i] != old[i]) fail("key not back at its place", at[i], old[i]);
            if (stored != NP || stash_used !== 0) fail("keys stored", stored, NP);
        end
    endtask

    // Two keys more than the tables and the stash can hold; then every stash entry against a request whose key
    // differs in one bit. Requests in every clock keep the stash as it is.
    task full_group;
        integer f0;
        begin
            clear_chosen;
            f0 = n_full;
            for (int j = 0; j < CAP + 2; j++) begin issue(2'd1, G + j, rval(0)); idle(30); end
            drain; audit;
            if (stash_used !== STASH) fail("stash not full", stash_used, STASH);
            if (n_full - f0 != 2) fail("keys refused", n_full - f0, 2);
            for (int j = 0; j < 12; j++) issue(2'd0, G + j % CAP, 0);
            for (int s = 0; s < STASH; s++) for (int b = 0; b < KEY_W; b++) get_absent(dut.st_key[s] ^ (KEY_W'(1) << b));
            for (int j = 0; j < CAP + 2; j++) issue(2'd0, G + j, 0);
            issue(2'd2, G + CAP, rval(0)); issue(2'd2, G + CAP + 1, rval(0));     // one of them may be stored, see below
            issue(2'd1, G, rval(0)); issue(2'd0, G, 0);            // no room: still an update, or a free place
            issue(2'd2, N, rval(0)); issue(2'd0, N, 0);
            for (int j = 0; j < CAP; j++) begin
                issue(2'd3, G + j, 0); issue(2'd0, G + j, 0); issue(2'd2, G + j, rval(0)); idle(20);
            end
            drain; audit;
            if (stored != CAP + 1) fail("keys stored", stored, CAP + 1);
            // The same wait while the responses are stalled for longer than PATIENCE.
            f0 = n_full;
            bp = 100; idle(3);
            for (int j = 0; j < 16; j++) issue(2'd0, G + j, 0);
            fork
                issue(2'd1, G + CAP, rval(0));
                begin idle(2*PATIENCE + 5); bp = 0; end
            join
            drain;
            if (n_full - f0 != 1) fail("keys refused after the stall", n_full - f0, 1);
        end
    endtask

    // For every place: reads of its key changed in one bit, for all bits that do not move it to another bucket of the
    // table, long after and 1, 2 and 3 clocks after the write. At the default size there is no such bit; there the
    // change lies within one of the four 16-bit parts of the key.
    task probe(input logic [KEY_W-1:0] k);
        integer n;
        begin n = key_num(k); if (n >= 0) issue(2'd0, n, 0); else get_absent(k); end
    endtask
    task near_keys;
        integer x, nd;
        logic [KEY_W-1:0] a, dv [0:KEY_W-1];
        begin
            clear_chosen;
            x = ref_hash(0, key_of(G));
            for (int j = 0; j < NP; j++) issue(2'd1, G + j, rval(0));
            settle; get_at(x, x); @(posedge clk);
            for (int p = 0; p < NP; p++) begin
                nd = 0;
                for (int b = 0; b < KEY_W; b++) if (ref_hash(p / WAYS, KEY_W'(1) << b) == 0) begin dv[nd] = KEY_W'(1) << b; nd = nd + 1; end
                if (BIG != 0) for (int s = 0; s < 4; s++) begin dv[nd] = KEY_W'(ref_mem[944 + 4*(p / WAYS) + s]); nd = nd + 1; end
                a = key_of(at[p]);
                spacer(4);
                for (int i = 0; i < nd; i++) probe(a ^ dv[i]);
                for (int i = 0; i < nd; i++) begin
                    issue(2'd3, at[p], 0); issue(2'd1, at[p], rval(0));
                    for (int d = 0; d < 3; d++) probe(a ^ dv[(i + d) % nd]);
                end
            end
            for (int p = 0; p < NP; p++) for (int o = 0; o < 4; o++) issue(2'(o), at[p], rval(0));
            drain; audit;
        end
    endtask

    // Every stash entry in turn, with the tables full. Requests in every clock keep the stash as it is; one clock
    // without a request starts the move of the entry whose turn it is.
    function automatic integer slot_key(input integer s);
        slot_key = key_num(dut.st_key[s]);
        if (dut.st_v[s] !== 1 || slot_key < 0) begin
            errors = errors + 1; slot_key = G;
            if (errors <= 20) $display("ERROR %m %0t: stash entry not taken got %0d expected %0d", $time, dut.st_v[s], 1);
        end
    endfunction
    task to_slot(input integer s);               // until the next move is that of entry s
        integer lim;
        begin
            lim = 0;
            while (int'(dut.mv_ptr) != s && lim < 3*STASH) begin idle(1); spacer(2); lim = lim + 1; end
            spacer(9);
        end
    endtask
    task stash_slots;
        integer x, k, v, p, f;
        begin
            clear_chosen;
            x = ref_hash(0, key_of(G));
            for (int j = 0; j < CAP; j++) begin issue(2'd1, G + j, rval(0)); idle(30); end
            for (int n = 0; n < 2000 && from_use !== '1; n++) idle(1);
            spacer(9);
            // Delete it and ask for it in the next clock; put it back, and ask for the entry it displaces into this place.
            for (int s = 0; s < STASH; s++) begin
                k = slot_key(s);
                issue(2'd3, k, 0); issue(2'd0, k, 0); spacer(8);
                p = victim(6); peek(x, x); v = key_num(pk[p][KEY_W-1:0]);
                issue(2'd1, k, rval(0));
                if (v >= 0) issue(2'd0, v, 0); else fail("place not taken by a chosen key", p, 0);
                issue(2'd0, k, 0); spacer(9);
            end
            // A move starts in the clock the entry is deleted.
            for (int s = 0; s < STASH; s++) begin
                to_slot(s); k = slot_key(s);
                issue(2'd3, k, 0); spacer(4); idle(1); spacer(9);
                issue(2'd1, k, rval(0)); issue(2'd0, k, 0); spacer(9);
            end
            // It moves to a place just freed and is deleted in the clock after.
            for (int s = 0; s < STASH; s++) begin
                to_slot(s); k = slot_key(s);
                peek(x, x); v = key_num(pk[s % NP][KEY_W-1:0]);
                if (v < 0) begin fail("place not taken by a chosen key", s, 0); v = G; end
                issue(2'd3, v, 0); idle(1); issue(2'd3, k, 0); spacer(9);
                issue(2'd1, k, rval(0)); issue(2'd0, k, 0); spacer(9);
                issue(2'd1, v, rval(0)); issue(2'd0, v, 0); spacer(9);
            end
            // A PUT to it 1, 2 or 3 clocks ahead of its move, which must not take the old value. In the last round an ADD,
            // which changes nothing, and a read right behind the move. Another entry is taken out to have room for the PUT.
            for (int d = 0; d < 4; d++) for (int s = 0; s < STASH; s++) begin
                f = (s + 1) % STASH; v = slot_key(f);
                issue(2'd3, v, 0); spacer(9);
                to_slot(s); k = slot_key(s);
                if (d < 3) begin issue(2'd1, k, rval(0)); spacer(d); idle(1); spacer(8); end
                else begin issue(2'd2, k, rval(0)); issue(2'd0, k, 0); spacer(6); idle(1); issue(2'd0, k, 0); spacer(8); end
                issue(2'd0, k, 0); issue(2'd0, slot_key(s), 0);
                issue(2'd1, v, rval(0)); issue(2'd0, v, 0); spacer(9);
            end
            for (int j = 0; j < CAP; j++) issue(2'd0, G + j, 0);
            drain; audit;
            if (stored != CAP) fail("keys stored", stored, CAP);
        end
    endtask

    // Responses not taken: exactly 16 requests are accepted, then none.
    task stalled;
        integer n;
        begin
            bp = 100; req_op <= 0; idle(3);
            n = 0;
            for (int j = 0; j < 60; j++) begin
                @(negedge clk);
                if (req_ready === 1 && n < 30) begin issue(2'd0, G + n % 18, 0); n = n + 1; end
            end
            if (n != 16) fail("requests accepted without a response taken", n, 16);
            @(posedge clk);
        end
    endtask
    task stalled_full;
        begin
            stalled; bp = 0; drain;
            stalled; bp = 0; drain;
        end
    endtask

    // One-clock resets while moves are in all stages, behind a burst, with a full response FIFO, and in the sweep.
    task reset_states(input integer n);
        for (int r = 0; r < n; r++) begin
            for (int j = 0; j < CAP; j++) begin issue(2'd1, G + j, rval(0)); idle(8); end
            case (r % 3)
                0: idle(20 + r);
                1: begin idle(20); for (int j = 0; j < 14; j++) issue(2'd0, G + j, 0); idle((r / 3) % 5); end
                default: begin drain; stalled; end                 // all ones in the counters too
            endcase
            if (r % 3 == 2) begin                                  // the next reset meets the sweep
                ones = 1; reset(1); idle((NB > 8) ? 5 : (r / 3) % NB); ones = 2;
            end
            fresh;
            bp = 0; idle(3);
            for (int j = 0; j < 18; j++) issue(2'd0, G + j, 0);
            drain; audit;
        end
    endtask

    task directed(input integer resets, moves);
        begin
            fresh; mon = 1;
            near_buckets;
            near_places;
            forwards;
            full_group;
            near_keys;
            stash_slots;
            for (int j = 0; j < 12; j++) issue(2'd1, G + j, rval(0));
            drain;
            stalled_full;
            bp = 30; traffic(1000, G, 18, 35, 35, 10, 20); bp = 0; drain; audit;
            clear_chosen; audit;
            reset_states(resets);
            displaced_moved(moves, G);
            clear_chosen; audit;
        end
    endtask

    task run_tiny;
        begin start; directed(18, 500); coverage; run = 0; end
    endtask

    task run_small(input integer rounds, moves);
        begin
            start;
            random_rounds(rounds);
            placement;
            reset_sweep;
            if (KEY_W == 64) displaced_moved(moves, 0);
            if (KEY_W == 64 && 2*WAYS + STASH < 14) colliding_keys;
            fill_small;
            directed(18, (KEY_W == 64) ? 100 : 300);
            coverage;
            run = 0;
        end
    endtask

    // Upper bits of the entry count: the counter is set by the testbench, eight inserts carry into the next bit.
    task count_high;
        integer v;
        for (int r = 0; r < 3; r++) begin
            v = (r == 0) ? 65532 : (r == 1) ? 131068 : 262140;
            @(negedge clk); force dut.entries = v; @(posedge clk); #1 release dut.entries;
            for (int j = 0; j < 8; j++) issue(2'd1, G + j, rval(0));
            settle; checks = checks + 1;
            if (entries !== v + 8) fail("entries after eight inserts", entries, v + 8);
            for (int j = 0; j < 8; j++) issue(2'd3, G + j, 0);
            settle;
            if (entries !== v) fail("entries after eight deletes", entries, v);
            @(negedge clk); force dut.entries = stored; @(posedge clk); #1 release dut.entries;
        end
    endtask

    // Default size, 24000 of the 262144 places: insert, read stored and absent keys, mixed traffic,
    // delete, read again; then the directed cases.
    task run_part;
        integer c0, n;
        begin
            start;
            n = 0;
            while (req_ready !== 1 && n < 2*NB) begin @(posedge clk); n = n + 1; end
            if (n < NB - 4 || n > NB + 4) fail("length of the reset sweep", n, NB);
            quiet = 0; c0 = cyc;
            for (int j = 0; j < 24000; j++) issue(2'd1, (j % 2 == 0) ? j/2 : NK/2 + j/2, 64'(j + 1) * KM);
            if (cyc - c0 > 24040) fail("insert rate at low load", cyc - c0, 24040);
            drain;
            if (stored != 24000) fail("keys stored", stored, 24000);
            c0 = cyc;
            for (int j = 0; j < 13000; j++) begin issue(2'd0, j, 0); issue(2'd0, NK/2 + j, 0); end
            if (cyc - c0 != 26000) fail("clocks for the read pass", cyc - c0, 26000);
            traffic(8000, 0, 18000, 40, 25, 5, 10);
            for (int j = 0; j < 13000; j++) if (j % 3 != 0) issue(2'd3, j, 0);
            settle; audit;
            for (int j = 0; j < 18000; j += 2) issue(2'd0, j, 0);
            drain;
            directed(3, 200);
            count_high;
            coverage;
            run = 0;
        end
    endtask

    // Default size, filled until keys are refused.
    task run_big;
        integer c0, i, n, f0;
        begin
            start;
            n = 0;
            while (req_ready !== 1 && n < 2*NB) begin @(posedge clk); n = n + 1; end
            if (n < NB - 4 || n > NB + 4) fail("length of the reset sweep", n, NB);
            quiet = 0;
            // Fill with alternating sequential and scattered keys until 20 keys are refused.
            f0 = 0; i = 0; c0 = cyc;
            while (n_full < 20 && i < NK) begin
                issue(2'd1, (i % 2 == 0) ? i/2 : NK/2 + i/2, {32'(i), ~32'(i)});
                i = i + 1;
                if (f0 == 0 && n_full > 0) begin
                    f0 = stored;
                    $display("%m: first refusal at %0d entries (%0d.%0d %%), %0d clocks", stored,
                             stored / 2622, (stored % 2622) / 263, cyc - c0);
                end
                if (i == 100000) begin
                    $display("%m: 100000 inserts in %0d clocks", cyc - c0);
                    if (cyc - c0 > 100100) fail("insert rate at low load", cyc - c0, 100100);
                end
            end
            drain; audit;
            $display("%m: %0d entries stored, %0d refused, %0d clocks", stored, n_full, cyc - c0);
            if (f0 < NE*9/10) fail("refused below 90 percent", f0, NE*9/10);
            // Read every key ever used, plus unknown ones, at one per clock.
            c0 = cyc;
            for (int j = 0; j < NK; j++) issue(2'd0, j, 0);
            if (cyc - c0 != NK) fail("clocks for the read pass", cyc - c0, NK);
            drain;
            // Mixed traffic on the full store, then empty two thirds and read again.
            traffic(30000, 0, NK, 40, 25, 5, 10);
            drain; audit;
            for (int j = 0; j < NK; j++) if (j % 3 != 0) issue(2'd3, j, 0);
            traffic(30000, 0, NK, 30, 40, 10, 0);
            settle; audit;
            for (int j = 0; j < NK; j += 5) issue(2'd0, j, 0);
            drain;
            directed(3, 200);
            count_high;
            coverage;
            run = 0;
        end
    endtask
endmodule

module tb_kv_store;
    kv_harness #(.SEED0(11)) u_small ();
    kv_harness #(.KEY_W(32), .VAL_W(16), .LGB(4), .WAYS(2), .STASH(2), .PATIENCE(12), .SEED0(12), .SEC(1)) u_narrow ();
    kv_harness #(.STASH(8), .PATIENCE(32), .SEED0(14)) u_deep ();
    kv_harness #(.LGB(1), .SEED0(15), .SEC(3), .SEED(64'hC6C661ECDF348872)) u_tiny ();
    kv_harness #(.LGB(1), .SEED0(16), .SEC(4), .SEED(64'h00002401106842C1)) u_twin ();
    kv_harness #(.LGB(15), .WAYS(4), .STASH(8), .PATIENCE(256), .NK(264000), .BIG(1), .SEED0(13), .SEC(2)) u_big ();
    integer err;
    task report(input [8*8-1:0] name, input integer req, rsp, full, wt, chk, er);
        $display("%0s: %0d requests, %0d responses, %0d refused, longest wait %0d, %0d checks, %0d errors",
                 name, req, rsp, full, wt, chk, er);
    endtask
    initial begin
`ifdef KV_STORE_EXTENDED
        u_small.run_small(60, 2000);
`else
        u_small.run_small(6, 500);
`endif
        report("small", u_small.n_req, u_small.n_rsp, u_small.n_full, u_small.max_wait, u_small.checks, u_small.errors);
`ifdef KV_STORE_EXTENDED
        u_narrow.run_small(60, 2000);
`else
        u_narrow.run_small(6, 500);
`endif
        report("narrow", u_narrow.n_req, u_narrow.n_rsp, u_narrow.n_full, u_narrow.max_wait, u_narrow.checks, u_narrow.errors);
`ifdef KV_STORE_EXTENDED
        u_deep.run_small(20, 2000);
`else
        u_deep.run_small(5, 500);
`endif
        report("deep", u_deep.n_req, u_deep.n_rsp, u_deep.n_full, u_deep.max_wait, u_deep.checks, u_deep.errors);
        u_tiny.run_tiny;
        report("tiny", u_tiny.n_req, u_tiny.n_rsp, u_tiny.n_full, u_tiny.max_wait, u_tiny.checks, u_tiny.errors);
        u_twin.run_tiny;
        report("twin", u_twin.n_req, u_twin.n_rsp, u_twin.n_full, u_twin.max_wait, u_twin.checks, u_twin.errors);
`ifdef KV_STORE_EXTENDED
        u_big.run_big;
`else
        u_big.run_part;
`endif
        report("big", u_big.n_req, u_big.n_rsp, u_big.n_full, u_big.max_wait, u_big.checks, u_big.errors);
        err = u_small.errors + u_narrow.errors + u_deep.errors + u_tiny.errors + u_twin.errors + u_big.errors;
        if ((u_tiny.near_key | u_twin.near_key) !== '1) begin
            $display("FAIL a key bit was not decided alone at some place");
            err = err + 1;
        end
`ifdef KV_STORE_EXTENDED
        if (u_small.n_rsp < 48000 || u_narrow.n_rsp < 48000 || u_deep.n_rsp < 16000 ||
            u_tiny.n_rsp < 9600 || u_twin.n_rsp < 9600 || u_big.n_rsp < 750000) begin
`else
        if (u_small.n_rsp < 15800 || u_narrow.n_rsp < 11300 || u_deep.n_rsp < 15700 ||
            u_tiny.n_rsp < 9600 || u_twin.n_rsp < 9600 || u_big.n_rsp < 85000) begin
`endif
            $display("too few responses");
            err = err + 1;
        end
        if (err == 0) $display("PASS"); else $display("FAIL %0d errors", err);
        $finish;
    end
    initial begin
        #200000000;
        $display("FAIL timeout");
        $finish;
    end
endmodule
