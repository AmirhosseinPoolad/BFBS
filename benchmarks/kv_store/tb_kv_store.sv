// Self-checking testbench for kv_store.
// kv_harness wraps one kv_store configuration with a driver, a reference model and checkers:
//  - every response is compared with a dictionary indexed by key number (hit, value, tag, order)
//  - rsp_full is accepted only for a PUT/ADD of an absent key that waited PATIENCE clocks
//  - with rsp_ready high: latency is always 11, GET/DEL never wait, PUT/ADD wait <= PATIENCE clocks
//  - audit(): snapshot of the key RAMs and the stash; every entry must be in a bucket its hash
//    selects (masks from ref.hex), be known to the model and appear once, and the counts must agree
//  - placement rules: a new entry takes the lowest free way of the emptier bucket; a moved entry
//    displaces from the table it was not displaced from itself; moves serve the stash in turn
//  - resets are one clock long, one task sweeps them over the positions of requests in flight
// Runs: small store (8 buckets per table, 4 stash entries), a 32-bit-key 2-way store, a small store
// with the ways and stash of the default size, and the default 262144-entry store, which is filled until it refuses keys.
`timescale 1ns/1ns

// The directed tasks and coverage() are written for stores of 64 places and the 160 keys of ref.hex:
// with other sizes some of their expected counts do not apply.
module kv_harness #(
    parameter int KEY_W = 64, VAL_W = 64, LGB = 3, WAYS = 4, STASH = 4, PATIENCE = 16,
    parameter int NK    = 160,      // keys known to the model
    parameter int BIG   = 0,        // keys computed from the number instead of read from ref.hex
    parameter int SEED0 = 1
) ();
    localparam int NB = 1 << LGB, NE = 2*WAYS*NB, QN = 64;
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
               .PATIENCE(PATIENCE)) dut (.*);

    integer errors = 0, checks = 0, seed = SEED0;
    task fail(input [8*40-1:0] what, input [63:0] got, input [63:0] exp);
        begin
            errors = errors + 1;
            if (errors <= 20) $display("ERROR %m %0t: %0s got %0h expected %0h", $time, what, got, exp);
        end
    endtask

    // ------------------------------------------------------------ reference model
    logic [63:0]      ref_mem [0:189];
    logic [KEY_W-1:0] key_tab [0:159];
    logic             present [0:NK-1];
    logic [VAL_W-1:0] value   [0:NK-1];
    integer           stored;

    // Big store: the first half are consecutive integers, the rest is scattered over 64 bits.
    function automatic [63:0] big_key(input integer i);
        big_key = (i < NK/2) ? 64'(i) : 64'(i) * KM;
    endfunction
    function automatic integer key_num(input logic [KEY_W-1:0] k);
        logic [63:0] x;
        key_num = -1;
        if (BIG != 0) begin
            x = 64'(k);
            if (x >= NK/2) x = x * KMI;
            if (x < NK) key_num = int'(x);
        end else
            for (int i = 0; i < NK; i++) if (key_tab[i] === k) key_num = i;
    endfunction
    function automatic integer ref_hash(input integer t, input logic [KEY_W-1:0] k);
        logic [63:0] m;
        ref_hash = 0;
        for (int b = 0; b < LGB; b++) begin
            m = ref_mem[t*LGB + b] >> (64 - KEY_W);
            if (^(m[KEY_W-1:0] & k)) ref_hash = ref_hash + (1 << b);
        end
    endfunction
    task model_clear;
        begin
            for (int i = 0; i < NK; i++) present[i] = 0;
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
            req_key   <= (BIG != 0) ? KEY_W'(big_key(k)) : key_tab[k];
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
            if (quiet > 40 && waited > ((op == 1 || op == 2) ? PATIENCE : 0))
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
    task reset(input integer len);               // one clock must be enough
        begin
            rst <= 1; req_valid <= 0;
            idle(len);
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
    logic           snap_go = 0, seen [0:NK-1];
    for (genvar p = 0; p < 2*WAYS; p++) begin : g_snap
        always @(posedge snap_go) for (int b = 0; b < NB; b++) snap[p*NB + b] = dut.g_place[p].u_ram.mem[b];
    end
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
            for (int i = 0; i < NK; i++) seen[i] = 0;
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
            @(posedge clk);
        end
    endtask

    // ------------------------------------------------------------ rules for displaced entries
    // The table an entry was last displaced from is recorded here per key, not taken from the design.
    integer from_tab [0:NK-1], turn [0:STASH-1], n_other = 0, kn;
    always @(posedge clk) if (!rst && !dut.init) begin
        if (BIG == 0 && dut.evict) begin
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

    // ------------------------------------------------------------ events reached inside the design
    integer c_putev = 0, c_mvev = 0, c_mvok = 0, c_mvgone = 0, c_late = 0, c_vic = 0;
    integer c_f5 = 0, c_f6 = 0, c_f7 = 0, c_sget = 0, c_sput = 0, c_sdel = 0, c_ref = 0, c_norsv = 0, c_disp = 0;
    always @(posedge clk) if (!rst && BIG == 0) begin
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
    task coverage;
        begin
            $display("%m: evict put %0d move %0d, move ok %0d key gone %0d value late %0d (displaced %0d), victim forward %0d",
                     c_putev, c_mvev, c_mvok, c_mvgone, c_late, c_disp, c_vic);
            $display("%m: forward %0d/%0d/%0d, stash hit get %0d put %0d del %0d, refused %0d, admitted without room %0d",
                     c_f5, c_f6, c_f7, c_sget, c_sput, c_sdel, c_ref, c_norsv);
            if (c_putev == 0 || c_mvev == 0 || c_mvok == 0 || c_mvgone == 0 || c_late == 0 || c_vic == 0 ||
                c_f5 == 0 || c_f6 == 0 || c_f7 == 0 || c_sget == 0 || c_sput == 0 || c_sdel == 0 ||
                c_ref == 0 || c_norsv == 0 || n_other == 0 ||
                (KEY_W == 64 && c_disp == 0)) fail("case never reached", 0, 1);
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

    // A key whose value is still on its way to the stash meets a move. Keys 0..9 share both buckets, so
    // 2*WAYS fit and moves rotate the rest. DEL k, PUT k, PUT j in a row: if k was in the stash and j displaces
    // it again, the move started for the old stash entry reaches the decision 1 to 3 clocks after j.
    task displaced_moved(input integer rounds);
        integer k, j;
        begin
            reset(1); idle(60);
            for (int i = 0; i < 10; i++) begin issue(2'd1, i, rval(0)); idle(30); end
            for (int n = 0; n < rounds; n++) begin
                k = rnd(10); j = 12 + (n % 2);
                issue(2'd3, k, 0);
                issue(2'd1, k, rval(0));
                issue(2'd1, j, rval(0));
                idle(1 + rnd(4));
                issue(2'd3, j, 0);
                idle(rnd(4));
                if (n % 25 == 24) begin
                    for (int i = 0; i < 14; i++) issue(2'd0, i, 0);
                    drain; audit;
                    if (stored != 10) fail("keys stored", stored, 10);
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

    task run_small(input integer rounds);
        begin
            start;
            random_rounds(rounds);
            placement;
            reset_sweep;
            if (KEY_W == 64) displaced_moved(2000);
            if (KEY_W == 64 && 2*WAYS + STASH < 14) colliding_keys;
            fill_small;
            coverage;
            run = 0;
        end
    endtask

    // Default size.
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
            run = 0;
        end
    endtask
endmodule

module tb_kv_store;
    kv_harness #(.SEED0(11)) u_small ();
    kv_harness #(.KEY_W(32), .VAL_W(16), .LGB(4), .WAYS(2), .STASH(2), .PATIENCE(12), .SEED0(12)) u_narrow ();
    kv_harness #(.STASH(8), .PATIENCE(32), .SEED0(14)) u_deep ();
    kv_harness #(.LGB(15), .WAYS(4), .STASH(8), .PATIENCE(256), .NK(264000), .BIG(1), .SEED0(13)) u_big ();
    integer err;
    task report(input [8*8-1:0] name, input integer req, rsp, full, wt, chk, er);
        $display("%0s: %0d requests, %0d responses, %0d refused, longest wait %0d, %0d checks, %0d errors",
                 name, req, rsp, full, wt, chk, er);
    endtask
    initial begin
        u_small.run_small(60);
        report("small", u_small.n_req, u_small.n_rsp, u_small.n_full, u_small.max_wait, u_small.checks, u_small.errors);
        u_narrow.run_small(60);
        report("narrow", u_narrow.n_req, u_narrow.n_rsp, u_narrow.n_full, u_narrow.max_wait, u_narrow.checks, u_narrow.errors);
        u_deep.run_small(20);
        report("deep", u_deep.n_req, u_deep.n_rsp, u_deep.n_full, u_deep.max_wait, u_deep.checks, u_deep.errors);
        u_big.run_big;
        report("big", u_big.n_req, u_big.n_rsp, u_big.n_full, u_big.max_wait, u_big.checks, u_big.errors);
        err = u_small.errors + u_narrow.errors + u_deep.errors + u_big.errors;
        if (u_small.n_rsp < 48000 || u_narrow.n_rsp < 48000 || u_deep.n_rsp < 16000 ||
            u_big.n_rsp < 750000) begin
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
