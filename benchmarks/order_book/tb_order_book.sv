// Self-checking testbench for order_book. Four sizes run the same tests: 4 orders per side with
// narrow fields, 8, 16 with wide fields, and the default 128. Each instance draws its random
// numbers from seeds of its own, so it behaves the same alone and next to the others.
//
// The reference is a list of orders in no particular order with arrival numbers. The constructed
// tests are aimed at single places of the sorted arrays: every id bit and price bit is the only
// difference in a comparison at every place of both sides, and orders are inserted, removed,
// changed and read out at every place. Coverage of this is counted in the model and required.
// Events, best bid/offer records, cmd_ready and, without stalls, all latencies are compared.
//
// Every cmd_type, command, reject and expiry reason and a reset is also met directly behind a last
// event that waits for ev_ready, with the latency after it; required by coverage_waiting.
//
// Default run: all of this at all sizes, with some of the variants of the reset test (side, what
// follows the reset, stalls, books full or not). +FULL: all of them, at 128 full books for three kinds
// of command only, and five times the random traffic.
`timescale 1ns/1ps

module tb_order_book;
    integer total;
    ob_bench #(.DEPTH(4), .IW(9), .PW(7), .QW(5), .SEED(11), .ROUNDS(12), .RUN(250)) b4 ();
    ob_bench #(.DEPTH(8), .SEED(22), .ROUNDS(12), .RUN(250)) b8 ();
    ob_bench #(.DEPTH(16), .IW(40), .PW(30), .QW(24), .SEED(33), .ROUNDS(8), .RUN(180)) b16 ();
    ob_bench #(.DEFAULT(1), .SEED(44), .ROUNDS(6), .RUN(110)) b128 ();
    initial begin
        if ($test$plusargs("FULL")) #60_000_000; else #4_000_000;
        $display("FAIL: timeout, finished %0d %0d %0d %0d", b4.finished, b8.finished, b16.finished, b128.finished);
        $finish;
    end
    initial begin
        wait (b4.finished && b8.finished && b16.finished && b128.finished);
        total = b4.errors + b8.errors + b16.errors + b128.errors;
        if (total == 0) $display("PASS (%0d commands, %0d events compared)",
                                 b4.ncmd + b8.ncmd + b16.ncmd + b128.ncmd, b4.nev + b8.nev + b16.nev + b128.nev);
        else $display("FAIL: %0d errors", total);
        $finish;
    end
endmodule

module ob_bench #(parameter DEFAULT = 0, DEPTH = 128, IW = 32, PW = 24, QW = 20, SEED = 1, ROUNDS = 10, RUN = 100);
    localparam LG = $clog2(DEPTH), SW = QW + LG;
    localparam NEW = 0, CANCEL = 1, REPLACE = 2, PURGE = 3;
    localparam LIMIT = 0, IOC = 1, FOK = 2, POST = 3, MARKET = 4;
    localparam E_ACC = 0, E_TRD = 1, E_RST = 2, E_FIL = 3, E_EXP = 4, E_REJ = 5, E_CAN = 6,
               E_MOD = 7, E_PUR = 8;
    localparam integer MAXQ = (1 << QW) - 1;
    localparam [PW-1:0] PONES = {PW{1'b1}};

    reg finished = 0;
    reg clk = 0, rst = 1;
    always #5 if (!finished) clk = ~clk;

    reg           cmd_valid = 0, cmd_side = 0, ev_ready = 0;
    reg  [1:0]    cmd_op = 0;
    reg  [2:0]    cmd_type = 0;
    reg  [IW-1:0] cmd_id = 0;
    reg  [PW-1:0] cmd_price = 0;
    reg  [QW-1:0] cmd_qty = 0;
    wire          cmd_ready, ev_valid, ev_last, ev_side, bbo_valid;
    wire [3:0]    ev_type, ev_reason;
    wire [IW-1:0] ev_id, ev_maker;
    wire [PW-1:0] ev_price, bid_price, ask_price;
    wire [QW-1:0] ev_qty, ev_maker_left;
    wire [SW-1:0] bid_qty, ask_qty;
    wire [LG:0]   bid_orders, ask_orders;

    generate if (DEFAULT) begin : g
        order_book dut (.*);                    // all parameters at their defaults
    end else begin : g
        order_book #(.DEPTH(DEPTH), .ID_W(IW), .PR_W(PW), .QT_W(QW)) dut (.*);
    end endgenerate

    integer errors = 0, ncmd = 0, nev = 0, nbbo = 0;
    reg [8*12-1:0] part = "start";              // test under way, for messages
    task fail(input [8*32-1:0] what);
        begin
            errors = errors + 1;
            if (errors <= 10) $display("FAIL depth %0d t=%0t cmd %0d %0s: %0s", DEPTH, $time, ncmd, part, what);
            if (errors == 100) begin $display("FAIL: giving up after %0d errors", errors); $finish; end
        end
    endtask

    // Random numbers: one sequence for the commands, one for ev_ready.
    integer seed = SEED, seed_r = SEED + 1000;
    function [31:0] rnd(input integer n);       // 0 .. n-1, any 32 bits for n = 0
        begin rnd = $urandom(seed); if (n != 0) rnd = rnd % n; end
    endfunction
    function [IW-1:0] rnd_id(input integer dummy);
        reg [63:0] x;
        begin x[31:0] = rnd(0); x[63:32] = rnd(0); rnd_id = x[IW-1:0]; end
    endfunction

    // ------------------------------------------------------------------ reference model
    // The order to trade with is found by scanning for the best price and then the lowest
    // arrival number. rk is the place of each order; only stimulus and coverage use it.
    localparam NS = 2 * DEPTH;
    reg           u [0:NS-1], sd [0:NS-1];
    reg  [IW-1:0] oid [0:NS-1];
    reg  [PW-1:0] pr [0:NS-1];
    integer       qt [0:NS-1], arr [0:NS-1], rk [0:NS-1];
    integer       cnt [0:1];
    integer       arrival = 0, top = 0;     // orders are in slots below top
    reg           near = 0;                 // count near misses, for the tests that aim at them

    localparam EW = 4 + 4 + 1 + 1 + IW + PW + QW + IW + QW;
    localparam BW = 2 * (PW + SW + LG + 1);
    reg [EW-1:0] eq [0:4095];
    reg [BW-1:0] bq [0:4095];
    integer      et [0:4095], bt [0:4095];      // clock in which event and record are due
    integer ew = 0, er = 0, bw = 0, br = 0;
    integer hold_from = 0, hold_to = 0;         // ev_ready is 0 in the clocks from .. to - 1
    integer t_acc = 0, tev = 0;                 // clock of the command, of its latest event

    // Coverage. The words have an entry per place, bid side first; see coverage().
    integer c_type [0:8], c_reason [0:8], c_full [0:1], c_rtype [0:7], c_keep, c_lose, c_retrade, c_fokhit,
            c_sweep, c_bigsum, c_part, c_nearpr, c_rst;
    // Commands behind a waiting last event: by side and cmd_type, side and command, side and reason, side
    // and last event, last event before and command; PURGE with orders on the book; resets.
    integer w_new [0:15], w_op [0:7], w_reason [0:31], w_end [0:31], w_pair [0:63], w_purge;
    reg [5:0] w_rst [0:3];
    reg [IW-1:0] v_id [0:NS-1], v_id1 [0:NS-1], v_id0 [0:NS-1];
    reg [PW-1:0] v_mask [0:NS-1], v_level [0:NS-1], v_eq1 [0:NS-1], v_eq0 [0:NS-1], v_pr1 [0:NS-1], v_pr0 [0:NS-1];
    reg [QW-1:0] v_qt1 [0:NS-1], v_qt0 [0:NS-1];
    reg          v_ins [0:NS-1], v_del [0:NS-1], v_set [0:NS-1];

    function one_id(input [IW-1:0] x);  one_id = (x != 0) && ((x & (x - 1'b1)) == 0); endfunction
    function one_pr(input [PW-1:0] x);  one_pr = (x != 0) && ((x & (x - 1'b1)) == 0); endfunction

    task ev(input integer ty, input integer rs, input last, input s, input [IW-1:0] i,
            input [PW-1:0] p, input integer q, input [IW-1:0] mk, input integer ml);
        begin
            eq[ew & 4095] = {ty[3:0], rs[3:0], last, s, i, p, q[QW-1:0], mk, ml[QW-1:0]};
            et[ew & 4095] = tev;
            ew = ew + 1; c_type[ty] = c_type[ty] + 1; c_reason[rs] = c_reason[rs] + 1;
        end
    endtask

    function integer best(input s);         // index of the order with priority, -1 if none
        integer k, b;
        begin
            b = -1;
            for (k = 0; k < top; k = k + 1) if (u[k] && sd[k] == s) begin
                if (b < 0) b = k;
                else if (pr[k] == pr[b]) begin if (arr[k] < arr[b]) b = k; end
                else if (s ? (pr[k] < pr[b]) : (pr[k] > pr[b])) b = k;
            end
            best = b;
        end
    endfunction

    function integer find(input [IW-1:0] i);
        integer k;
        begin
            find = -1;
            for (k = 0; k < top; k = k + 1) if (u[k] && oid[k] == i) find = k;
        end
    endfunction

    function integer at(input s, input integer place);      // order at a place of a side
        integer k;
        begin
            at = -1;
            for (k = 0; k < top; k = k + 1) if (u[k] && sd[k] == s && rk[k] == place) at = k;
        end
    endfunction

    // Quantity on side s that an order on the other side with limit p could take.
    function integer avail(input s, input [PW-1:0] p);
        integer k;
        begin
            avail = 0;
            for (k = 0; k < top; k = k + 1)
                if (u[k] && sd[k] == s && (s ? pr[k] <= p : pr[k] >= p)) avail = avail + qt[k];
        end
    endfunction

    task remove(input integer k);
        integer j;
        begin
            u[k] = 0; cnt[sd[k]] = cnt[sd[k]] - 1;
            while (top > 0 && !u[top-1]) top = top - 1;
            for (j = 0; j < top; j = j + 1) if (u[j] && sd[j] == sd[k] && rk[j] > rk[k]) rk[j] = rk[j] - 1;
        end
    endtask

    task enter(input s, input integer ty, input [IW-1:0] i, input [PW-1:0] p, input integer q);
        integer b, f, n, k, a, j, x;
        reg stop;
        begin
            ev(E_ACC, 0, 0, s, i, p, q, 0, 0);
            n = 0; stop = 0;
            a = avail(~s, p);
            if (ty == FOK) begin
                if (near) for (k = 0; k < top; k = k + 1) if (u[k] && sd[k] != s) begin
                    x = sd[k] * DEPTH + rk[k];
                    if (a < q && a + qt[k] >= q && one_pr(pr[k] ^ p) && (s ? pr[k] < p : pr[k] > p))
                        v_mask[x] = v_mask[x] | (pr[k] ^ p);
                    if (a == q && pr[k] == p) begin v_eq1[x] = v_eq1[x] | p; v_eq0[x] = v_eq0[x] | ~p; end
                end
                if (a == q) c_fokhit = c_fokhit + 1;
                tev = tev + LG + ((a < q) ? 0 : 2);
            end
            if (ty == FOK && a < q)        begin tev = tev + 3; ev(E_EXP, 6, 1, s, i, p, q, 0, 0); stop = 1; end
            else if (ty == POST && a != 0) begin tev = tev + 1; ev(E_EXP, 7, 1, s, i, p, q, 0, 0); stop = 1; end
            if (!stop) begin
                b = best(~s);
                while (b >= 0 && q > 0 && (ty == MARKET || (s ? pr[b] >= p : pr[b] <= p))) begin
                    f = (qt[b] < q) ? qt[b] : q;
                    q = q - f; qt[b] = qt[b] - f; n = n + 1; tev = tev + 2;
                    ev(E_TRD, 0, 0, s, i, pr[b], f, oid[b], qt[b]);
                    if (qt[b] == 0) remove(b); else c_part = c_part + 1;
                    b = best(~s);
                end
                if (n > c_sweep) c_sweep = n;
                tev = tev + 3;
                if (q == 0)                         ev(E_FIL, 0, 1, s, i, p, 0, 0, 0);
                else if (ty != LIMIT && ty != POST) ev(E_EXP, 5, 1, s, i, p, q, 0, 0);
                else if (cnt[s] == DEPTH) begin
                    ev(E_EXP, 8, 1, s, i, p, q, 0, 0); c_full[s] = c_full[s] + 1;
                end else begin
                    k = 0; while (u[k]) k = k + 1;
                    rk[k] = 0;
                    for (j = 0; j < top; j = j + 1) if (u[j] && sd[j] == s) begin
                        if (s ? pr[j] <= p : pr[j] >= p) rk[k] = rk[k] + 1; else rk[j] = rk[j] + 1;
                    end
                    if (cnt[s] == DEPTH - 1) v_ins[s * DEPTH + rk[k]] = 1;
                    u[k] = 1; if (k >= top) top = k + 1;
                    sd[k] = s; oid[k] = i; pr[k] = p; qt[k] = q;
                    arr[k] = arrival; arrival = arrival + 1; cnt[s] = cnt[s] + 1;
                    ev(E_RST, 0, 1, s, i, p, q, 0, 0);
                end
            end
        end
    endtask

    task model(input integer op, input s, input integer ty, input [IW-1:0] i, input [PW-1:0] p,
               input integer q);
        integer k, n, x, behind, prev;
        reg [SW-1:0] q0, q1;
        reg [PW-1:0] p0, p1;
        begin
            tev = t_acc + 4;
            behind = (hold_to >= tev);                  // the engine stands until that event is taken
            if (behind) begin
                tev = hold_to + 1; prev = eq[(ew - 1) & 4095][EW-1 -: 4];
                if (op == PURGE && cnt[0] + cnt[1] != 0) w_purge = w_purge + 1;
            end
            k = find(i);
            if (near && k < 0 && (op == CANCEL || (op == REPLACE && q != 0)))
                for (n = 0; n < top; n = n + 1) if (u[n] && one_id(oid[n] ^ i)) begin
                    x = sd[n] * DEPTH + rk[n]; v_id[x] = v_id[x] | (oid[n] ^ i);
                end
            if (k >= 0 && (op == CANCEL || (op == REPLACE && p == pr[k] && q != 0 && q <= qt[k]))) begin
                x = sd[k] * DEPTH + rk[k];
                v_id1[x] = v_id1[x] | i;     v_id0[x] = v_id0[x] | ~i;
                v_pr1[x] = v_pr1[x] | pr[k]; v_pr0[x] = v_pr0[x] | ~pr[k];
                if (op == CANCEL) begin
                    v_qt1[x] = v_qt1[x] | qt[k][QW-1:0]; v_qt0[x] = v_qt0[x] | ~qt[k][QW-1:0];
                    if (cnt[sd[k]] == DEPTH) v_del[x] = 1;
                end else if (q != qt[k]) v_set[x] = 1;
            end
            case (op)
                NEW:
                    if (q == 0)      ev(E_REJ, 1, 1, s, i, p, q, 0, 0);
                    else if (ty > 4) ev(E_REJ, 2, 1, s, i, p, q, 0, 0);
                    else if (k >= 0) ev(E_REJ, 3, 1, s, i, p, q, 0, 0);
                    else             enter(s, ty, i, p, q);
                CANCEL:
                    if (k < 0) ev(E_REJ, 4, 1, s, i, p, q, 0, 0);
                    else begin ev(E_CAN, 0, 1, sd[k], i, pr[k], qt[k], 0, 0); remove(k); end
                REPLACE:
                    if (q == 0)     ev(E_REJ, 1, 1, s, i, p, q, 0, 0);
                    else if (k < 0) ev(E_REJ, 4, 1, s, i, p, q, 0, 0);
                    else if (p == pr[k] && q <= qt[k]) begin
                        qt[k] = q; ev(E_MOD, 0, 1, sd[k], i, p, q, 0, 0); c_keep = c_keep + 1;
                    end else begin
                        remove(k); n = c_type[E_TRD];
                        enter(sd[k], LIMIT, i, p, q); c_lose = c_lose + 1;
                        if (c_type[E_TRD] != n) begin c_retrade = c_retrade + 1; c_rtype[ty] = c_rtype[ty] + 1; end
                    end
                default: begin
                    ev(E_PUR, 0, 1, s, i, p, cnt[0] + cnt[1], 0, 0);
                    clear_model;
                end
            endcase
            if (behind) begin
                if (op == NEW) w_new[8*s+ty] = w_new[8*s+ty] + 1;
                w_op[4*s+op] = w_op[4*s+op] + 1; w_pair[4*prev+op] = w_pair[4*prev+op] + 1;
                x = 16 * s + eq[(ew - 1) & 4095][EW-5 -: 4]; w_reason[x] = w_reason[x] + 1;
                x = 16 * s + eq[(ew - 1) & 4095][EW-1 -: 4]; w_end[x] = w_end[x] + 1;
            end
            // Best price of each side, total at that price.
            p0 = 0; p1 = 0; q0 = 0; q1 = 0;
            for (n = 0; n < top; n = n + 1) if (u[n]) begin
                if (sd[n]) begin
                    if (q1 == 0 || pr[n] < p1) begin p1 = pr[n]; q1 = qt[n]; end
                    else if (pr[n] == p1) q1 = q1 + qt[n];
                end else begin
                    if (q0 == 0 || pr[n] > p0) begin p0 = pr[n]; q0 = qt[n]; end
                    else if (pr[n] == p0) q0 = q0 + qt[n];
                end
            end
            if (near) for (n = 0; n < top; n = n + 1) if (u[n]) begin
                x = sd[n] * DEPTH + rk[n];
                if (one_pr(pr[n] ^ (sd[n] ? p1 : p0))) v_level[x] = v_level[x] | (pr[n] ^ (sd[n] ? p1 : p0));
            end
            if (q0 > MAXQ || q1 > MAXQ) c_bigsum = c_bigsum + 1;
            bq[bw & 4095] = {p0, q0, cnt[0][LG:0], p1, q1, cnt[1][LG:0]};
            bt[bw & 4095] = tev + LG + 1;
            bw = bw + 1;
        end
    endtask

    task clear_model;
        integer k;
        begin for (k = 0; k < NS; k = k + 1) u[k] = 0; cnt[0] = 0; cnt[1] = 0; top = 0; end
    endtask

    // ------------------------------------------------------------------ monitors
    integer stall = 0;              // average ev_ready gap, 0 = always ready
    reg timed = 1;                  // no stalls: every latency is checked
    integer cyc, nacc = 0, nlast = 0, lastmark = 0;
    reg held = 0, pv = 0;
    reg  [EW-1:0] hev;
    wire [EW-1:0] cur = {ev_type, ev_reason, ev_last, ev_side, ev_id, ev_price, ev_qty, ev_maker, ev_maker_left};
    wire [BW-1:0] bbo = {bid_price, bid_qty, bid_orders, ask_price, ask_qty, ask_orders};
    reg  [EW-1:0] elog [0:4095];
    reg  [BW-1:0] blast;
    always @(posedge clk) begin
        cyc = $time / 10;
        ev_ready <= ((stall == 0) || ($urandom(seed_r) % (stall + 1) == 0)) && !(cyc + 1 >= hold_from && cyc + 1 < hold_to);
        if (!rst) begin
            // The engine takes a command exactly when the last event of the one before is out.
            if (ev_valid && !held && ev_last) nlast = nlast + 1;
            if (cmd_ready !== (nacc == nlast)) begin
                fail("cmd_ready"); if (errors <= 10) $display("  got  %b\n  want %b", cmd_ready, nacc == nlast);
            end
            if (cmd_valid && cmd_ready) nacc = nacc + 1;
            if (ev_valid !== 1'b0 && ev_valid !== 1'b1) fail("ev_valid unknown");
            if (bbo_valid !== 1'b0 && bbo_valid !== 1'b1) fail("bbo_valid unknown");
            if (held && (!ev_valid || cur !== hev)) fail("event changed while waiting");
            if (ev_valid && !held && timed && er < ew && cyc != et[er & 4095]) begin
                fail("event latency"); if (errors <= 10) $display("  got  %0d\n  want %0d", cyc, et[er & 4095]);
            end
            held = ev_valid && !ev_ready; hev = cur;
            if (ev_valid && ev_ready) begin
                if (er >= ew) fail("unexpected event");
                else if (cur !== eq[er & 4095]) begin
                    fail("event mismatch");
                    if (errors <= 10) $display("  got  %h\n  want %h", cur, eq[er & 4095]);
                end
                elog[er & 4095] = cur; er = er + 1; nev = nev + 1;
            end
            if (bbo_valid) begin
                if (br >= bw) fail("unexpected bbo");
                else begin
                    if (bbo !== bq[br & 4095]) begin
                        fail("bbo mismatch");
                        if (errors <= 10) $display("  got  %h\n  want %h", bbo, bq[br & 4095]);
                    end
                    if (timed && cyc != bt[br & 4095]) begin
                        fail("bbo latency"); if (errors <= 10) $display("  got  %0d\n  want %0d", cyc, bt[br & 4095]);
                    end
                end
                br = br + 1; nbbo = nbbo + 1; blast = bbo;
            end
        end else begin held = 0; nacc = 0; nlast = 0; end
    end

    // ------------------------------------------------------------------ driving
    task send(input integer op, input s, input integer ty, input [IW-1:0] i, input [PW-1:0] p,
              input integer q);
        begin
            cmd_op <= op; cmd_side <= s; cmd_type <= ty; cmd_id <= i; cmd_price <= p; cmd_qty <= q;
            cmd_valid <= 1;
            @(posedge clk);
            while (!cmd_ready) @(posedge clk);
            t_acc = $time / 10;
            cmd_valid <= 0; cmd_id <= rnd_id(0); cmd_price <= rnd(0); cmd_qty <= rnd(0);
            cmd_op <= rnd(0); cmd_type <= rnd(0); cmd_side <= rnd(0);
            model(op, s, ty, i, p, q & MAXQ);
            ncmd = ncmd + 1;
        end
    endtask

    task drain;                     // everything announced by the model must arrive
        integer n;
        begin
            n = 0;
            while ((er != ew || br != bw) && n < 5000) begin @(posedge clk); n = n + 1; end
            if (er != ew) fail("missing events");
            if (br != bw) fail("missing bbo");
            repeat (3) @(posedge clk);
        end
    endtask

    task set_stall(input integer n);
        begin drain; stall = n; timed = 0; repeat (3) @(posedge clk); timed = (n == 0); end
    endtask

    task do_reset(input integer len);   // a valid command offered in every reset clock is lost
        begin
            rst <= 1; cmd_valid <= 1; cmd_op <= NEW; cmd_type <= LIMIT; cmd_qty <= 3;
            repeat (len) @(posedge clk);
            rst <= 0; cmd_valid <= 0;
            clear_model; er = 0; ew = 0; br = 0; bw = 0; c_rst = c_rst + 1;
        end
    endtask

    // One lot, fill or kill, at the most generous price: any order left at any place of the side
    // asked turns "not enough liquidity" into something else.
    task empty(input s);
        send(NEW, ~s, FOK, 7, s ? PONES : {PW{1'b0}}, 1);
    endtask

    // ------------------------------------------------------------------ results worked out by hand
    integer lp;
    task lit(input integer ty, input integer rs, input s, input [IW-1:0] i, input [PW-1:0] p,
             input integer q, input [IW-1:0] mk, input integer ml);
        reg [EW-1:0] w;
        begin
            w = {ty[3:0], rs[3:0], ty >= 2, s, i, p, q[QW-1:0], mk, ml[QW-1:0]};
            if (elog[lp & 4095] !== w) begin
                fail("directed event"); if (errors <= 10) $display("  got  %h\n  want %h", elog[lp & 4095], w);
            end
            lp = lp + 1;
        end
    endtask
    task litbbo(input [PW-1:0] bp, input [SW-1:0] bqy, input integer bn, input [PW-1:0] ap,
                input [SW-1:0] aq, input integer an);
        reg [BW-1:0] w;
        begin
            drain; w = {bp, bqy, bn[LG:0], ap, aq, an[LG:0]};
            if (er != lp) fail("directed event count");
            if (blast !== w) begin fail("directed bbo"); if (errors <= 10) $display("  got  %h\n  want %h", blast, w); end
        end
    endtask

    task directed;                  // prices up to 120, quantities up to 31, at most 4 orders a side
        begin
            part = "directed"; lp = er;
            send(NEW, 1, LIMIT, 1, 105, 10);  drain; lit(E_ACC,0,1,1,105,10,0,0); lit(E_RST,0,1,1,105,10,0,0);
            send(NEW, 1, LIMIT, 2, 103, 20);  drain; lit(E_ACC,0,1,2,103,20,0,0); lit(E_RST,0,1,2,103,20,0,0);
            send(NEW, 1, LIMIT, 3, 103, 5);   drain; lit(E_ACC,0,1,3,103,5,0,0);  lit(E_RST,0,1,3,103,5,0,0);
            send(NEW, 1, LIMIT, 4, 104, 7);   drain; lit(E_ACC,0,1,4,104,7,0,0);  lit(E_RST,0,1,4,104,7,0,0);
            litbbo(0, 0, 0, 103, 25, 4);
            // Sweep of two levels, older order first.
            send(NEW, 0, LIMIT, 5, 104, 30);  drain; lit(E_ACC,0,0,5,104,30,0,0);
            lit(E_TRD,0,0,5,103,20,2,0); lit(E_TRD,0,0,5,103,5,3,0); lit(E_TRD,0,0,5,104,5,4,2);
            lit(E_FIL,0,0,5,104,0,0,0);
            litbbo(0, 0, 0, 104, 2, 2);
            send(NEW, 0, LIMIT, 6, 104, 8);   drain; lit(E_ACC,0,0,6,104,8,0,0);
            lit(E_TRD,0,0,6,104,2,4,0); lit(E_RST,0,0,6,104,6,0,0);
            litbbo(104, 6, 1, 105, 10, 1);
            // Reduced quantity keeps priority, increased quantity loses it.
            send(REPLACE, 1, 7, 6, 104, 4);   drain; lit(E_MOD,0,0,6,104,4,0,0);
            send(NEW, 0, LIMIT, 7, 104, 3);   drain; lit(E_ACC,0,0,7,104,3,0,0); lit(E_RST,0,0,7,104,3,0,0);
            send(REPLACE, 0, 0, 6, 104, 5);   drain; lit(E_ACC,0,0,6,104,5,0,0); lit(E_RST,0,0,6,104,5,0,0);
            litbbo(104, 8, 2, 105, 10, 1);
            send(NEW, 1, IOC, 8, 104, 4);     drain; lit(E_ACC,0,1,8,104,4,0,0);
            lit(E_TRD,0,1,8,104,3,7,0); lit(E_TRD,0,1,8,104,1,6,4); lit(E_FIL,0,1,8,104,0,0,0);
            // Fill or kill one lot above and exactly at the liquidity.
            send(NEW, 0, FOK, 9, 105, 11);    drain; lit(E_ACC,0,0,9,105,11,0,0); lit(E_EXP,6,0,9,105,11,0,0);
            litbbo(104, 4, 1, 105, 10, 1);
            send(NEW, 0, FOK, 9, 105, 10);    drain; lit(E_ACC,0,0,9,105,10,0,0);
            lit(E_TRD,0,0,9,105,10,1,0); lit(E_FIL,0,0,9,105,0,0,0);
            litbbo(104, 4, 1, 0, 0, 0);
            send(NEW, 1, POST, 11, 104, 2);   drain; lit(E_ACC,0,1,11,104,2,0,0); lit(E_EXP,7,1,11,104,2,0,0);
            send(NEW, 1, POST, 11, 106, 2);   drain; lit(E_ACC,0,1,11,106,2,0,0); lit(E_RST,0,1,11,106,2,0,0);
            send(NEW, 0, MARKET, 12, 1, 5);   drain; lit(E_ACC,0,0,12,1,5,0,0);
            lit(E_TRD,0,0,12,106,2,11,0); lit(E_EXP,5,0,12,1,3,0,0);
            // A replaced order that now crosses trades at the resting price.
            send(NEW, 1, LIMIT, 13, 110, 3);  drain; lit(E_ACC,0,1,13,110,3,0,0); lit(E_RST,0,1,13,110,3,0,0);
            send(REPLACE, 1, 4, 6, 111, 4);   drain; lit(E_ACC,0,0,6,111,4,0,0);
            lit(E_TRD,0,0,6,110,3,13,0); lit(E_RST,0,0,6,111,1,0,0);
            litbbo(111, 1, 1, 0, 0, 0);
            send(NEW, 0, LIMIT, 6, 100, 9);   drain; lit(E_REJ,3,0,6,100,9,0,0);
            send(CANCEL, 1, 0, 6, 9, 9);      drain; lit(E_CAN,0,0,6,111,1,0,0);
            send(CANCEL, 1, 0, 6, 9, 9);      drain; lit(E_REJ,4,1,6,9,9,0,0);
            send(REPLACE, 1, 0, 6, 9, 9);     drain; lit(E_REJ,4,1,6,9,9,0,0);
            send(REPLACE, 1, 0, 6, 9, 0);     drain; lit(E_REJ,1,1,6,9,0,0,0);
            send(NEW, 1, 5, 6, 9, 9);         drain; lit(E_REJ,2,1,6,9,9,0,0);
            send(NEW, 1, 5, 6, 9, 0);         drain; lit(E_REJ,1,1,6,9,0,0,0);
            send(NEW, 1, LIMIT, 20, PONES, MAXQ); drain;
            lit(E_ACC,0,1,20,PONES,MAXQ,0,0); lit(E_RST,0,1,20,PONES,MAXQ,0,0);
            send(NEW, 0, LIMIT, 21, 0, 1);    drain; lit(E_ACC,0,0,21,0,1,0,0); lit(E_RST,0,0,21,0,1,0,0);
            litbbo(0, 1, 1, PONES, MAXQ, 1);
            send(PURGE, 1, 0, 77, 5, 6);      drain; lit(E_PUR,0,1,77,5,2,0,0);
            litbbo(0, 0, 0, 0, 0, 0);
        end
    endtask

    // ------------------------------------------------------------------ constructed tests
    reg [IW-1:0] ida [0:NS-1];      // ids that differ from each other and from each other's complement
    task make_ids;
        integer k, j;
        reg ok;
        begin
            for (k = 0; k < NS; k = k + 1) begin
                ok = 0;
                while (!ok) begin
                    ida[k] = rnd_id(0); ok = (ida[k] != 7) && (~ida[k] != 7);
                    for (j = 0; j < k; j = j + 1) if (ida[j] == ida[k] || ida[j] == ~ida[k]) ok = 0;
                end
            end
        end
    endtask

    // A side full of orders at one price, the lowest (e = 0) or the highest: order k is at place k.
    task one_price(input s, input e);
        integer k, b, tot;
        integer q [0:DEPTH-1];
        reg [PW-1:0] p;
        begin
            part = "one_price"; p = {PW{e}}; tot = 0;
            send(PURGE, s, rnd(8), 0, 0, 0);
            for (k = 0; k < DEPTH; k = k + 1) begin
                q[k] = 1 + rnd(MAXQ / DEPTH - 1); tot = tot + q[k];
                send(NEW, s, LIMIT, ida[k] ^ {IW{e}}, p, q[k]);
            end
            send(NEW, s, LIMIT, 7, p, 1);                           // no room
            for (k = 0; k < DEPTH; k = k + 1)                       // each order found, nothing changes
                send(REPLACE, rnd(2), rnd(8), ida[k] ^ {IW{e}}, p, q[k]);
            if (s == e) begin
                for (b = 0; b < PW; b = b + 1)                      // limit one bit too demanding for all
                    send(NEW, ~s, FOK, 7, p ^ (1 << b), 1);
                send(CANCEL, 0, 0, ida[DEPTH-1] ^ {IW{e}}, 0, 0);
                for (b = 0; b < PW; b = b + 1) begin                // best price one bit from all others
                    send(NEW, s, POST, 7, p ^ (1 << b), 1 + rnd(MAXQ));
                    send(CANCEL, rnd(2), rnd(8), 7, 0, 0);
                end
                send(NEW, s, LIMIT, ida[DEPTH-1] ^ {IW{e}}, p, q[DEPTH-1]);
            end
            send(NEW, ~s, FOK, 7, p, tot + 1);
            send(NEW, ~s, FOK, 7, p, tot);                          // needs and takes every order
            empty(s);
        end
    endtask

    // New orders enter in front and the last one is removed, so that all orders wander through all
    // places. The ids are L ^ (1 << bit) for a few L, and each L is looked up at every step.
    localparam NG = 2 * ((DEPTH + 2 * IW - 1) / (2 * IW)) + 2;     // more than are in the book at a time
    function near_live(input [IW-1:0] i);       // absent, and one bit away from a resting id
        integer k;
        begin
            near_live = 0;
            for (k = 0; k < NS; k = k + 1) if (u[k] && one_id(oid[k] ^ i)) near_live = 1;
            if (find(i) >= 0) near_live = 0;
        end
    endfunction
    task wander(input s);
        integer c, g, top;
        reg [IW-1:0] l [0:NG-1];
        reg [PW-1:0] p, half;
        begin
            part = "wander"; top = DEPTH + 2 * IW; half = 1 << (PW - 1);
            send(PURGE, s, 0, 0, 0, 0);
            // Groups far apart: no looked-up id is in the book. With few id bits they are chosen by trial.
            for (g = 0; g < NG; g = g + 2) begin l[g] = rnd_id(0); l[g+1] = ~l[g]; end
            for (c = 0; c < top; c = c + 1) begin
                if (c >= DEPTH) send(CANCEL, 0, 0, oid[at(s, DEPTH - 1)], 0, 0);
                // Prices rise through the lower half of the range, then through the upper half.
                p = (c < IW) ? (half / IW) * c + rnd(half / IW) :
                    half + (half / (top - IW)) * (c - IW) + rnd(half / (top - IW));
                send(NEW, s, LIMIT, l[(c / IW) % NG] ^ ({{IW-1{1'b0}}, 1'b1} << (c % IW)), s ? ~p : p, 1 + rnd(MAXQ));
                if (c >= DEPTH - 1)
                    for (g = 0; g < NG; g = g + 1) if (near_live(l[g]))
                        send((g & 1) ? CANCEL : REPLACE, rnd(2), rnd(8), l[g], p, 1);
            end
            send(CANCEL, 0, 0, oid[at(s, 0)], 0, 0);                // the next PURGE counts DEPTH - 1
        end
    endtask

    // At every place of a full side: change the quantity, remove the order, insert a new one at
    // another place. Two passes with complementary quantities, then all orders are read by trading.
    task each_place(input s);
        integer i, pass, k, t;
        reg [QW-1:0] r [0:DEPTH-1];
        reg [IW-1:0] x;
        reg [PW:0] lo, hi;
        begin
            part = "each_place";
            send(PURGE, s, 0, 0, 0, 0);
            for (i = 0; i < DEPTH; i = i + 1) begin
                r[i] = 1 + rnd(MAXQ - 1);
                k = (i * 5 + 3) % DEPTH;
                send(NEW, s, LIMIT, ida[i], (PONES / (DEPTH + 1)) * (k + 1), MAXQ);
            end
            for (pass = 0; pass < 2; pass = pass + 1)
                for (i = 0; i < DEPTH; i = i + 1) begin
                    k = at(s, i); x = oid[k];
                    send(REPLACE, rnd(2), rnd(8), x, pr[k], pass ? ~r[i] & MAXQ : r[i]);
                    send(CANCEL, rnd(2), rnd(8), x, rnd(0), rnd(0));
                    t = (i * 3 + 1) % DEPTH;                        // the place wanted
                    lo = (t == 0)         ? (s ? 0 : PONES) : pr[at(s, t - 1)];
                    hi = (t == DEPTH - 1) ? (s ? PONES : 0) : pr[at(s, t)];
                    send(NEW, s, POST, ~x, (pass && t != 0) ? lo : (lo + hi) >> 1, MAXQ);
                end
            // The complemented ids of the first pass return in the second one.
            while (cnt[s] != 0)                                     // MARKET with a price that would not trade
                send(NEW, ~s, (cnt[s] & 1) ? MARKET : LIMIT, 7, (cnt[s] & 1) ^ s ? PONES : 0, MAXQ);
            empty(s);
        end
    endtask

    // Each bit of a quantity and of a price decides alone, at place 0.
    task each_bit(input s);
        integer b, m, j;
        reg [PW-1:0] x, pw, pb;     // pw does not cross pb
        begin
            part = "each_bit"; pb = 50;
            send(PURGE, 0, 0, 0, 0, 0);
            for (b = 0; b < QW; b = b + 1) begin
                m = 1 << b;
                send(NEW, s, LIMIT, 1, pb, MAXQ ^ m);
                send(NEW, ~s, FOK, 2, pb, MAXQ);                    // short by this bit
                send(REPLACE, 0, LIMIT, 1, pb, MAXQ);               // more: enters again
                send(REPLACE, 0, LIMIT, 1, pb, MAXQ ^ m);           // less: in place
                send(NEW, s, LIMIT, 3, pb, m);
                send(NEW, ~s, IOC, 2, pb, MAXQ);                    // m is left for the second order
                send(NEW, s, LIMIT, 1, pb, MAXQ);
                send(NEW, ~s, LIMIT, 2, pb, MAXQ ^ m);              // m stays in the book
                send(NEW, ~s, FOK, 2, pb, m);                       // exact
            end
            for (b = 0; b < PW; b = b + 1) for (j = (DEPTH > 16) ? b % 2 : 0; j < 2; j = j + ((DEPTH > 16) ? 2 : 1)) begin
                x = rnd(0); if (j) x = ~x;
                pb = x; pb[b] = s; pw = x; pw[b] = ~s;              // side s at pb, other side at pw
                send(NEW, s, LIMIT, 1, pb, 5);
                send(NEW, ~s, j ? POST : LIMIT, 2, pw, 4);          // no trade
                send(REPLACE, 0, 0, 2, pw ^ (1 << ((b + 1) % PW)), 4); // same quantity, other price
                send(PURGE, 0, 0, 0, 0, 0);
                send(NEW, s, LIMIT, 1, pb, 5);
                send(REPLACE, 0, 0, 1, pw, 5);
                send(NEW, ~s, j ? POST : IOC, 2, pw, 5);            // trades or would trade
                send(PURGE, 0, 0, 0, 0, 0);
            end
        end
    endtask

    // Totals of exactly one bit above the width of a quantity.
    task big_total(input s);
        integer n, k;
        begin
            part = "big_total";
            send(PURGE, 0, 0, 0, 0, 0);
            for (n = 2; n <= DEPTH; n = n * 2) begin
                while (cnt[s] < n) begin
                    k = 0; while (find(ida[k]) >= 0) k = k + 1;
                    send(NEW, s, LIMIT, ida[k], 60, 1 << (QW - 1));
                end
                send(NEW, ~s, FOK, 7, 60, MAXQ);                    // leaves one lot of the second order
                send(CANCEL, 0, 0, oid[at(s, 0)], 0, 0);
            end
        end
    endtask

    // Both sides full of largest quantities at one price each. What an order meets when its side is
    // full, reasons that apply at the same time, REPLACE with every cmd_type.
    task both_full;
        integer k, s;
        reg [IW-1:0] x;
        reg [PW-1:0] pb [0:1];
        begin
            part = "both_full"; pb[0] = PONES >> 1; pb[1] = ~pb[0];
            send(PURGE, 0, 0, 0, 0, 0);
            for (k = 0; k < NS; k = k + 1) send(NEW, k & 1, LIMIT, ida[k], pb[k & 1], MAXQ);
            drain; lp = er; litbbo(pb[0], DEPTH * MAXQ, DEPTH, pb[1], DEPTH * MAXQ, DEPTH);
            for (s = 0; s < 2; s = s + 1) begin
                send(NEW, s, LIMIT, 7, pb[s], 5);                   // full
                send(NEW, s, POST, 7, pb[s], 5);                    // full
                send(NEW, s, POST, 7, pb[1-s], 5);                  // would trade, and full
                send(NEW, s, FOK, 7, pb[s], 5);                     // no liquidity, and full
                send(NEW, s, IOC, 7, pb[s], 5);
                send(NEW, s, 5 + s, ida[2], pb[s], 0);              // quantity, type, id
                send(NEW, s, 6 + s, ida[2], pb[s], 5);              // type, id
                send(NEW, s, 5, 7, pb[1-s], 5);
                send(NEW, s, LIMIT, ida[NS-1-s], pb[1-s], 5);       // id, on either side
                send(NEW, s, LIMIT, ida[s], pb[1-s], 5);
                send(REPLACE, s, 0, 7, pb[s], 0);                   // quantity, unknown id
                send(REPLACE, s, 0, ida[s+2], pb[s], 0);
                send(CANCEL, s, 7, 7, pb[s], 0);
                x = oid[at(s, 0)];
                send(NEW, 1-s, FOK, 7, pb[s], MAXQ);                // takes the oldest order
                send(NEW, s, LIMIT, x, pb[s], 9);              // room for one
                send(REPLACE, 1-s, 5, x, pb[s] ^ 1, 9);        // moves on a full side
                send(REPLACE, 1-s, 2, x, pb[s], 9);
                for (k = 0; k < 8; k = k + 1) begin                 // trades, whatever cmd_type says
                    send(REPLACE, k, k, x, pb[1-s], 1 + k);
                    send(NEW, s, LIMIT, x, pb[s], 9);
                end
                // Trades, and the rest finds the side full: only the maker's side has room.
                while (qt[at(1-s, 0)] != MAXQ || cnt[1-s] == DEPTH) send(NEW, s, IOC, 7, pb[1-s], qt[at(1-s, 0)]);
                k = at(1-s, 0); send(REPLACE, 0, 0, oid[k], pr[k], 3);
                for (k = 1; k < cnt[1-s]; k = k + 1) if (DEPTH <= 16) send(REPLACE, 0, 0, oid[at(1-s, k)], pb[1-s], 3);
                if (DEPTH <= 16) send(NEW, s, LIMIT, 7, pb[1-s], 3 * cnt[1-s] + 2);
                while (cnt[1-s] < DEPTH) begin                      // fill up again
                    k = 0; while (find(ida[2*k + 1 - s]) >= 0) k = k + 1;
                    send(NEW, 1-s, LIMIT, ida[2*k + 1 - s], pb[1-s], MAXQ);
                end
            end
        end
    endtask

    // Nothing of a book that was emptied may be found again: not by quantity, by id or by price.
    task stale(input first, input ids);
        integer k;
        begin
            empty(first); empty(~first);
            if (ids) for (k = 0; k < NS; k = k + 1) send(CANCEL, 0, 0, ida[k], 0, 0);
            for (k = 0; k < 4; k = k + 1) send(NEW, k & 1, LIMIT, ida[k], (k & 1) ? ~(PONES >> 1) : PONES >> 1, 2 + k);
            send(PURGE, 1, 3, 1, 2, 3);
        end
    endtask

    task emptied;
        integer v, k;
        begin
            both_full;
            drain; lp = er; send(PURGE, 1, 0, 7, 8, 9);
            drain; lit(E_PUR, 0, 1, 7, 8, 2 * DEPTH, 0, 0); litbbo(0, 0, 0, 0, 0, 0);
            part = "purged"; stale(0, 1);
            for (v = 0; v < 2; v = v + 1) begin
                part = "reset_full";
                // Both sides full, reset while all orders of side v move up.
                for (k = 0; k < NS; k = k + 1) send(NEW, k & 1, LIMIT, ida[k], (k & 1) ? ~(PONES >> 1) : PONES >> 1, MAXQ);
                send(NEW, ~v, MARKET, 7, 0, MAXQ);
                repeat (4) @(posedge clk);
                do_reset(1);
                stale(v, DEPTH <= 16);
                // Reset while the orders move down for a new one in front that fills the side.
                for (k = 0; k < DEPTH - 1; k = k + 1) send(NEW, v, LIMIT, ida[k], 50, MAXQ);
                send(NEW, v, LIMIT, 7, v ? 49 : 51, MAXQ);
                repeat (5) @(posedge clk);
                do_reset(1);
                stale(v, 0);
            end
        end
    endtask

    // One-clock reset at every offset into every kind of command, up to and beyond its last record.
    // Then both sides are asked for one lot, at once or after the pipelines have run dry.
    task reset_sweep(input integer kind, input s, input integer v, input integer full, input past);
        integer o, n, len, m, hi, i0;
        reg [PW-1:0] own, opp;
        begin
            part = "reset"; own = s ? 60 : 50; opp = s ? 50 : 60; len = 1;
            for (o = 0; o <= len; o = o + 1) begin
                m = full ? DEPTH - 1 : (DEPTH > 16) ? 1 : 2; hi = (m < 3) ? m : 3;
                for (n = 0; n < 2 * m; n = n + 1) send(NEW, n & 1, LIMIT, 16 + n, (n & 1) ? 60 : 50, 2);
                i0 = 16 + s;                                        // oldest order of side s
                if (v == 3) set_stall(1);
                case (kind)
                    0: send(NEW, s, LIMIT, 1, s ? 59 : 51, 3);
                    1: send(NEW, s, LIMIT, 1, opp, 2 * hi + 1);
                    2: send(NEW, s, FOK, 1, opp, 2 * hi);
                    3: send(NEW, s, FOK, 1, opp, 2 * m + 1);
                    4: send(CANCEL, 0, 0, i0, 0, 0);
                    5: send(CANCEL, 0, 0, i0 + 2 * m - 2, 0, 0);
                    6: send(REPLACE, 0, 0, i0, own, 1);
                    7: send(REPLACE, 0, 0, i0, opp, 3);
                    8: send(PURGE, 0, 0, 0, 0, 0);
                    9: send(NEW, s, MARKET, 1, 0, 5);
                    10: send(NEW, s, POST, 1, opp, 5);
                    default: send(NEW, s, LIMIT, i0, opp, 5);
                endcase
                len = tev - t_acc + (past ? LG + 3 : 1) + ((v == 3) ? 6 : 0);
                repeat (o) @(posedge clk);
                do_reset(1); stall = 0; timed = 1;
                if (v == 1) begin
                    repeat (LG + 14) @(posedge clk);                // the monitor sees anything left over
                    if (ev_valid !== 0 || cmd_ready !== 1) fail("state after reset");
                    send(CANCEL, s, 0, 2, 5, 5);                    // one event only, unlike the command cut short
                end
                empty(v[1] ^ o[0]); empty(~v[1] ^ o[0]);
                if (DEPTH <= 16) begin
                    send(NEW, s, LIMIT, 1, 55, 1); send(NEW, ~s, LIMIT, i0, 55, 1);
                end
            end
        end
    endtask

    // ------------------------------------------------------------------ random traffic
    function [IW-1:0] live_id(input integer dummy);     // id of a random resting order
        integer k, n;
        begin
            n = rnd(NS); live_id = rnd_id(0);
            for (k = 0; k < NS; k = k + 1) if (u[(n + k) % NS]) begin
                live_id = oid[(n + k) % NS]; k = NS;
            end
        end
    endfunction

    // mode 0 balanced, 1 build up without crossing, 2 aggressive, 3 cancel and replace heavy
    task random_cmd(input integer mode, input [PW-1:0] mid, input integer spread, input integer qmax);
        integer op, ty, q, r, k, a;
        reg s;
        reg [IW-1:0] i, one;
        reg [PW-1:0] p;
        begin
            r = rnd(100); s = rnd(2); one = 1;
            case (mode)
                1:       op = (r < 90) ? NEW : (r < 95) ? CANCEL : REPLACE;
                3:       op = (r < 30) ? NEW : (r < 60) ? CANCEL : REPLACE;
                default: op = (r < 75) ? NEW : (r < 85) ? CANCEL : REPLACE;
            endcase
            r = rnd(100);
            if (mode == 1) ty = (r < 80) ? LIMIT : POST;
            else           ty = (r < 40) ? LIMIT : (r < 55) ? IOC : (r < 75) ? FOK : (r < 88) ? POST :
                                (r < 98) ? MARKET : 5 + rnd(3);
            q = 1 + rnd(qmax);
            if (rnd(50) == 0) q = 0;
            if (mode == 2) begin q = q * (1 + rnd(6)); if (q > MAXQ) q = MAXQ; end
            p = mid + rnd(spread);
            if (mode == 1) p = s ? mid + spread + rnd(spread) : mid - rnd(spread);
            // Prices equal to that of a resting order or different in a single bit.
            k = rnd(NS);
            if (rnd(8) == 0 && u[k]) begin
                p = pr[k]; c_nearpr = c_nearpr + 1;
                if (rnd(4) != 0) p = p ^ (1 << rnd(PW));
            end
            // New ids are random; some repeat a resting id or differ from one in a single bit.
            i = rnd_id(0); k = rnd(IW);
            if (op != NEW) begin
                i = live_id(0);
                if (rnd(12) == 0) i = i ^ (one << k);
            end else if (rnd(20) == 0) i = live_id(0) ^ (rnd(2) ? one << k : 0);
            k = find(i);
            if (op == REPLACE && k >= 0 && rnd(3) != 0) begin
                p = pr[k];                              // around the in-place conditions
                case (rnd(5))
                    4: begin p = p ^ (1 << rnd(PW)); q = qt[k]; end
                    0: q = qt[k];
                    1: q = (qt[k] < MAXQ) ? qt[k] + 1 : qt[k];
                    2: q = 1 + rnd(qt[k]);
                    default: p = rnd(2) ? p + 1 : p - 1;
                endcase
            end
            if (op == NEW && ty == FOK) begin           // around the available quantity
                a = avail(~s, p);
                if (a > 0 && a < MAXQ && rnd(4) != 0) q = a + rnd(2);
            end
            send(op, s, ty, i, p, q);
        end
    endtask

    task traffic(input integer rounds);
        integer round, n, mode, gap, spread, qmax;
        reg [PW-1:0] mid;
        begin
            part = "random"; mid = PONES >> 1;
            for (round = 0; round < rounds; round = round + 1) begin
                mode   = (round % 6 == 5) ? 3 : (round % 6 == 3) ? 2 : (round % 6 == 0) ? 1 : 0;
                if (mode == 1) mid = (PONES >> 3) + rnd(PONES - (PONES >> 2));
                spread = 1 + rnd((round & 1) ? 6 : (PW > 8) ? 200 : 12);
                qmax   = (round % 4 == 1) ? MAXQ : (round % 4 == 2) ? 3 : (MAXQ > 1000) ? 1000 : 9;
                if (mode == 1 && round % 12 == 0) qmax = MAXQ;
                set_stall((round % 3 == 2) ? 4 : (round % 12 == 7) ? 1 : 0);
                gap = (round % 5 == 4) ? 12 : 0;
                for (n = 0; n < RUN; n = n + 1) begin
                    random_cmd(mode, mid, spread, qmax);
                    if (gap != 0) repeat (rnd(gap)) @(posedge clk);
                end
                // Reset at a random point of a command, with events possibly waiting.
                if (round % 4 == 3) begin
                    set_stall(rnd(3));
                    send(NEW, round >> 2, MARKET, rnd_id(0), 0, MAXQ);
                    repeat (rnd(14)) @(posedge clk);
                    do_reset(1 + rnd(3)); stall = 0; timed = 1;
                    empty(round >> 2); empty(~(round >> 2));
                end
            end
            set_stall(0);
        end
    endtask

    // ------------------------------------------------------------------ commands behind a waiting event
    // The last event of the command before is held for w clocks from its first clock on. With w > 3
    // the next command, taken in that first clock, has to wait with everything it does.
    task hold_last(input integer w);
        begin
            while ($time / 10 + 1 < hold_to) @(posedge clk);        // the event held before is out first
            hold_from = tev; hold_to = tev + w;
        end
    endtask

    task small_book;                // bids 50 and 48, offers 60 and 62, 6 lots each
        integer k;
        for (k = 0; k < 4; k = k + 1) send(NEW, k & 1, LIMIT, 16 + k, (k & 1) ? 59 + (k + 1) / 2 + k / 3 : 50 - k, 6);
    endtask

    task first_cmd(input integer a, input s);       // one for each type of last event
        case (a)
            0: send(NEW, s, LIMIT, 1, 55, 3);                       // RESTED
            1: send(NEW, s, IOC, 1, s ? 50 : 60, 2);                // FILLED
            2: send(NEW, s, POST, 1, s ? 50 : 60, 2);               // EXPIRED
            3: send(CANCEL, s, 0, 99, 5, 5);                        // REJECTED
            4: send(CANCEL, s, 0, 18 + s, 5, 5);                    // CANCELED
            5: send(REPLACE, s, 0, 18 + s, s ? 62 : 48, 3);         // MODIFIED
            default: send(PURGE, s, 0, 3, 5, 5);                    // PURGED
        endcase
    endtask

    localparam NB = 22;
    task second_cmd(input integer b, input s);
        reg [PW-1:0] own, opp, far;
        begin
            own = s ? 60 : 50; opp = s ? 50 : 60; far = s ? 48 : 62;
            case (b)
                0:  send(NEW, s, LIMIT, 2, own, 3);                 // rests
                1:  send(NEW, s, LIMIT, 2, opp, 9);                 // trades, the rest rests
                2:  send(NEW, s, LIMIT, 2, far, 8);                 // two trades
                3:  send(NEW, s, IOC, 2, opp, 9);                   // reason 5
                4:  send(NEW, s, FOK, 2, far, 7);
                5:  send(NEW, s, FOK, 2, opp, 9);                   // reason 6
                6:  send(NEW, s, POST, 2, own, 3);
                7:  send(NEW, s, POST, 2, opp, 3);                  // reason 7
                8:  send(NEW, s, MARKET, 2, own, 20);
                9, 10, 11: send(NEW, s, b - 4, 2, opp, 5);          // reason 2
                12: send(NEW, s, LIMIT, 2, opp, 0);                 // reason 1
                13: send(NEW, s, LIMIT, 17 - s, opp, 5);            // reason 3
                14: send(CANCEL, ~s, rnd(8), 16 + s, 5, 5);
                15: send(CANCEL, s, rnd(8), 98, 5, 5);              // reason 4
                16: send(REPLACE, ~s, rnd(8), 16 + s, own, 2);      // in place
                17: send(REPLACE, ~s, rnd(8), 16 + s, 55, 6);
                18: send(REPLACE, ~s, rnd(8), 16 + s, opp, 8);      // trades
                19: send(REPLACE, s, rnd(8), 16 + s, own, 0);       // reason 1
                20: send(REPLACE, s, rnd(8), 98, own, 5);           // reason 4
                default: send(PURGE, s, rnd(8), 4, 5, 5);
            endcase
        end
    endtask

    task waiting;
        integer a, b, s, k, o;
        begin
            part = "waiting"; k = 0;
            send(PURGE, 0, 0, 0, 0, 0);
            for (s = 0; s < 2; s = s + 1) for (b = 0; b < NB; b = b + 1) for (a = 0; a < 7; a = a + 1)
                if (DEPTH <= 8 || b == NB - 1 || a == (b + 3 * s) % 6) begin
                    small_book;
                    first_cmd(a, s); hold_last(4 + k % 5); k = k + 1;
                    second_cmd(b, s);
                    send(PURGE, s, 0, 0, 0, 0);                     // counts what is left
                end
            for (s = (DEPTH > 16); s < 2; s = s + 1) begin            // a full side: reason 8, PURGE of all
                for (k = 0; k < DEPTH; k = k + 1) send(NEW, s, LIMIT, 200 + k, 50, 6);
                first_cmd(3, s); hold_last(6); send(NEW, s, LIMIT, 2, 50, 5);
                hold_last(5); send(NEW, s, POST, 2, 50, 5);
                hold_last(7); send(PURGE, s, 0, 4, 5, 5);
            end
            // Reset while the last event waits and the next command is on its way or stands still.
            part = "waiting rst";
            for (b = 0; b < 4; b = b + 1) for (o = 0; o < 6; o = o + 1) if (DEPTH <= 16 || o == 3 || ((b ^ o) & 1)) begin
                s = (b ^ (o >> 1)) & 1;
                small_book;
                first_cmd((b + o) % 7, s); hold_last(12);
                second_cmd((b == 0) ? 1 : (b == 1) ? 14 : (b == 2) ? 18 : NB - 1, s);
                repeat (o) @(posedge clk);
                #1 if (!(ev_valid === 1 && ev_last === 1 && ev_ready === 0)) fail("no event waits at the reset");
                else w_rst[b] = w_rst[b] | (1 << o);
                do_reset(1); hold_to = 0;
                if (o & 1) begin
                    repeat (LG + 14) @(posedge clk);
                    if (ev_valid !== 0 || cmd_ready !== 1) fail("state after reset");
                end
                empty(s); empty(~s);
            end
            drain;
        end
    endtask

    task coverage_waiting;          // counted in the model, for commands that found the event port blocked
        integer s, n, a;
        begin
            part = "coverage";
            for (s = 0; s < 2; s = s + 1) begin
                for (n = 0; n < 8; n = n + 1) if (w_new[8*s+n] == 0) fail("cmd_type behind waiting event");
                for (n = 1; n < 4; n = n + 1) if (w_op[4*s+n] == 0) fail("command behind waiting event");
                for (n = 1; n < 9; n = n + 1) if (w_reason[16*s+n] == 0 && (n < 8 || s == 1 || DEPTH <= 16)) fail("reason behind waiting event");
                for (n = 2; n < 9; n = n + 1) if (w_end[16*s+n] == 0) fail("result behind waiting event");
            end
            for (a = 2; a < 9; a = a + 1) for (n = 0; n < 4; n = n + 1)
                if ((DEPTH <= 8 || n == PURGE) && w_pair[4*a+n] == 0) fail("pair of commands not covered");
            if (w_purge < 12) fail("PURGE of orders not covered");
            for (n = 0; n < 4; n = n + 1) if (w_rst[n] !== ((DEPTH <= 16) ? 6'h3f : (n & 1) ? 6'h1d : 6'h2a)) fail("reset not covered");
        end
    endtask

    // ------------------------------------------------------------------ coverage and main
    integer miss [0:12];
    task coverage;
        integer n, x;
        begin
            part = "coverage";
            for (n = 0; n < 9; n = n + 1) begin
                if (c_type[n] < 1)   fail("event type not covered");
                if (c_reason[n] < 5) fail("reason not covered");
            end
            for (n = 0; n < 8; n = n + 1) if (c_rtype[n] == 0) fail("cmd_type in REPLACE");
            if (c_full[0] == 0 || c_full[1] == 0) fail("full side not covered");
            if (c_sweep != DEPTH) fail("sweep of a full side not covered");
            if (c_keep < 20 || c_lose < 20 || c_retrade < 5 || c_fokhit < 5 || c_bigsum < 5 || c_part < 20 || c_nearpr < 10)
                fail("coverage");
            for (n = 0; n < 13; n = n + 1) miss[n] = 0;
            for (x = 0; x < NS; x = x + 1) begin
                if (v_id[x]   != {IW{1'b1}}) miss[0] = miss[0] + 1;     // absent id one bit from this place
                if (v_id1[x]  != {IW{1'b1}}) miss[1] = miss[1] + 1;     // order found here, id bits 1 and 0
                if (v_id0[x]  != {IW{1'b1}}) miss[2] = miss[2] + 1;
                if (v_mask[x] != PONES)      miss[3] = miss[3] + 1;     // FOK limit one bit from this place
                if (v_eq1[x]  != PONES)      miss[4] = miss[4] + 1;     // FOK limit equal, price bits 1 and 0
                if (v_eq0[x]  != PONES)      miss[5] = miss[5] + 1;
                if (v_level[x] != PONES && x % DEPTH != 0) miss[6] = miss[6] + 1; // one bit from the best price
                if (v_pr1[x]  != PONES || v_pr0[x] != PONES) miss[7] = miss[7] + 1; // price read-out
                if (v_qt1[x]  != {QW{1'b1}}) miss[8] = miss[8] + 1;     // quantity read-out, bits 1 and 0
                if (v_qt0[x]  != {QW{1'b1}}) miss[9] = miss[9] + 1;
                if (v_ins[x] !== 1) miss[10] = miss[10] + 1;            // insert that fills the side
                if (v_del[x] !== 1) miss[11] = miss[11] + 1;            // cancel in a full side
                if (v_set[x] !== 1) miss[12] = miss[12] + 1;            // new quantity in place
            end
            for (n = 0; n < 13; n = n + 1) if (miss[n] != 0) begin
                fail("place not covered"); $display("  item %0d: %0d places", n, miss[n]);
            end
        end
    endtask

    integer n, w;
    reg full;
    initial begin
        clear_model; full = $test$plusargs("FULL");
        for (n = 0; n < 9; n = n + 1) begin c_type[n] = 0; c_reason[n] = 0; end
        for (n = 0; n < 8; n = n + 1) c_rtype[n] = 0;
        for (n = 0; n < NS; n = n + 1) begin
            v_id[n] = 0; v_id1[n] = 0; v_id0[n] = 0; v_mask[n] = 0; v_level[n] = 0; v_eq1[n] = 0; v_eq0[n] = 0;
            v_pr1[n] = 0; v_pr0[n] = 0; v_qt1[n] = 0; v_qt0[n] = 0; v_ins[n] = 0; v_del[n] = 0; v_set[n] = 0;
        end
        c_full[0] = 0; c_full[1] = 0; c_keep = 0; c_lose = 0; c_retrade = 0; c_fokhit = 0;
        for (n = 0; n < 16; n = n + 1) w_new[n] = 0;
        for (n = 0; n < 8; n = n + 1) w_op[n] = 0;
        for (n = 0; n < 32; n = n + 1) begin w_reason[n] = 0; w_end[n] = 0; end
        for (n = 0; n < 64; n = n + 1) w_pair[n] = 0;
        for (n = 0; n < 4; n = n + 1) w_rst[n] = 0;
        w_purge = 0;
        c_sweep = 0; c_bigsum = 0; c_part = 0; c_nearpr = 0; c_rst = 0;
        @(posedge clk);
        rst <= 0;
        @(posedge clk);
        directed;
        make_ids;
        near = 1;
        for (n = 0; n < 4; n = n + 1) one_price(n[0], n[1]);
        for (n = 0; n < 2; n = n + 1) wander(n);
        near = 0;
        for (n = 0; n < 2; n = n + 1) each_place(n);
        for (n = 0; n < 2; n = n + 1) begin each_bit(n); big_total(n); end
        emptied;
        for (n = 0; n < 12; n = n + 1)
            if (full) begin
                for (w = 0; w < 16; w = w + 1)
                    if (DEPTH <= 16 || w < 8 || (w < 10 && (n < 2 || n == 8))) reset_sweep(n, w[0], w[2:1], w[3], 1);
            end
            else case (DEPTH)
                4:  for (w = 0; w < 3; w = w + 1) reset_sweep(n, w[0] ^ n[1], w + n, w[0] ^ n[0], 1);
                8:  for (w = 0; w < 2; w = w + 1) reset_sweep(n, w[0] ^ n[2], 2 * w + n, w[0] ^ n[1], 1);
                16: reset_sweep(n, n[0], 1 + n[2:1], n[1:0] == 1, 1);
                default: reset_sweep(n, n[1], n[0], 0, n == 1);
            endcase
        traffic(full ? 5 * ROUNDS : ROUNDS);
        coverage;
        waiting;
        coverage_waiting;
        $display("depth %0d: %0d commands, %0d events, %0d bbo, %0d errors; trades %0d, rested %0d, in place %0d, moved %0d (%0d traded), FOK exact %0d, full %0d/%0d, longest sweep %0d, resets %0d",
                 DEPTH, ncmd, nev, nbbo, errors, c_type[E_TRD], c_type[E_RST], c_keep, c_lose, c_retrade,
                 c_fokhit, c_full[0], c_full[1], c_sweep, c_rst);
        finished = 1;
    end
endmodule
