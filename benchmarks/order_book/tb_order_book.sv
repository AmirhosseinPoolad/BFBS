// Self-checking testbench for order_book: the same tests run on a small book (8 orders per side,
// so that full sides and long sweeps are frequent) and on the default one (128 per side).
`timescale 1ns/1ps

module tb_order_book;
    integer total;
    ob_bench #(.DEPTH(8),   .ROUNDS(60), .RUN(250)) b8 ();
    ob_bench #(.DEPTH(128), .ROUNDS(14), .RUN(700)) b128 ();
    initial begin
        #6_000_000 $display("FAIL: timeout, %0d %0d", b8.finished, b128.finished);
        $finish;
    end
    initial begin
        wait (b8.finished && b128.finished);
        total = b8.errors + b128.errors;
        if (total == 0) $display("PASS (%0d commands, %0d events compared)",
                                 b8.ncmd + b128.ncmd, b8.nev + b128.nev);
        else $display("FAIL: %0d errors", total);
        $finish;
    end
endmodule

module ob_bench #(parameter DEPTH = 8, parameter ROUNDS = 10, parameter RUN = 100);
    localparam LG = $clog2(DEPTH), SW = 20 + LG;
    localparam NEW = 0, CANCEL = 1, REPLACE = 2, PURGE = 3;
    localparam LIMIT = 0, IOC = 1, FOK = 2, POST = 3, MARKET = 4;
    localparam E_ACC = 0, E_TRD = 1, E_RST = 2, E_FIL = 3, E_EXP = 4, E_REJ = 5, E_CAN = 6,
               E_MOD = 7, E_PUR = 8;

    reg clk = 0, rst = 1;
    always #5 clk = ~clk;

    reg         cmd_valid = 0, cmd_side = 0, ev_ready = 0;
    reg  [1:0]  cmd_op = 0;
    reg  [2:0]  cmd_type = 0;
    reg  [31:0] cmd_id = 0;
    reg  [23:0] cmd_price = 0;
    reg  [19:0] cmd_qty = 0;
    wire        cmd_ready, ev_valid, ev_last, ev_side, bbo_valid;
    wire [3:0]  ev_type, ev_reason;
    wire [31:0] ev_id, ev_maker;
    wire [23:0] ev_price, bid_price, ask_price;
    wire [19:0] ev_qty, ev_maker_left;
    wire [SW-1:0] bid_qty, ask_qty;
    wire [LG:0] bid_orders, ask_orders;

    generate if (DEPTH == 128) begin : g
        order_book dut (.*);                    // all parameters at their defaults
    end else begin : g
        order_book #(.DEPTH(DEPTH)) dut (.*);
    end endgenerate

    integer errors = 0, ncmd = 0, nev = 0, nbbo = 0;
    reg finished = 0;
    task fail(input [8*32-1:0] what);
        begin
            errors = errors + 1;
            if (errors <= 10) $display("FAIL depth %0d t=%0t cmd %0d: %0s", DEPTH, $time, ncmd, what);
            if (errors == 500) begin $display("FAIL: giving up after %0d errors", errors); $finish; end
        end
    endtask

    // ------------------------------------------------------------------ reference model
    // Orders in no particular order, each with an arrival number. The order to trade with is
    // found by scanning for the best price and then the lowest arrival number.
    localparam NS = 2 * DEPTH;
    reg         u [0:NS-1], sd [0:NS-1];
    reg  [31:0] oid [0:NS-1];
    reg  [23:0] pr [0:NS-1];
    integer     qt [0:NS-1], arr [0:NS-1];
    integer     cnt [0:1];
    integer     arrival = 0;

    localparam EW = 4 + 4 + 1 + 1 + 32 + 24 + 20 + 32 + 20;
    localparam BW = 2 * (24 + 28 + 9);
    reg [EW-1:0] eq [0:4095];
    reg [BW-1:0] bq [0:4095];
    integer ew = 0, er = 0, bw = 0, br = 0;

    // Coverage.
    integer c_type [0:8], c_reason [0:8], c_full [0:1], c_keep, c_lose, c_retrade, c_fokhit, c_sweep,
            c_bigsum, c_part, c_nearpr;

    task ev(input integer ty, input integer rs, input last, input s, input [31:0] i,
            input [23:0] p, input integer q, input [31:0] mk, input integer ml);
        begin
            eq[ew & 4095] = {ty[3:0], rs[3:0], last, s, i, p, q[19:0], mk, ml[19:0]};
            ew = ew + 1; c_type[ty] = c_type[ty] + 1; c_reason[rs] = c_reason[rs] + 1;
        end
    endtask

    function integer best(input s);         // index of the order with priority, -1 if none
        integer k, b;
        begin
            b = -1;
            for (k = 0; k < NS; k = k + 1) if (u[k] && sd[k] == s) begin
                if (b < 0) b = k;
                else if (pr[k] == pr[b]) begin if (arr[k] < arr[b]) b = k; end
                else if (s ? (pr[k] < pr[b]) : (pr[k] > pr[b])) b = k;
            end
            best = b;
        end
    endfunction

    function integer find(input [31:0] i);
        integer k;
        begin
            find = -1;
            for (k = 0; k < NS; k = k + 1) if (u[k] && oid[k] == i) find = k;
        end
    endfunction

    // Quantity on side s that an order on the other side with limit p could take.
    function integer avail(input s, input [23:0] p);
        integer k;
        begin
            avail = 0;
            for (k = 0; k < NS; k = k + 1)
                if (u[k] && sd[k] == s && (s ? pr[k] <= p : pr[k] >= p)) avail = avail + qt[k];
        end
    endfunction

    task enter(input s, input integer ty, input [31:0] i, input [23:0] p, input integer q);
        integer b, f, n, k, a;
        reg stop;
        begin
            ev(E_ACC, 0, 0, s, i, p, q, 0, 0);
            n = 0; stop = 0;
            a = avail(~s, p);
            if (ty == FOK && a < q)        begin ev(E_EXP, 6, 1, s, i, p, q, 0, 0); stop = 1; end
            else if (ty == POST && a != 0) begin ev(E_EXP, 7, 1, s, i, p, q, 0, 0); stop = 1; end
            if (ty == FOK && a == q) c_fokhit = c_fokhit + 1;
            if (!stop) begin
                b = best(~s);
                while (b >= 0 && q > 0 && (ty == MARKET || (s ? pr[b] >= p : pr[b] <= p))) begin
                    f = (qt[b] < q) ? qt[b] : q;
                    q = q - f; qt[b] = qt[b] - f; n = n + 1;
                    ev(E_TRD, 0, 0, s, i, pr[b], f, oid[b], qt[b]);
                    if (qt[b] == 0) begin u[b] = 0; cnt[!s] = cnt[!s] - 1; end
                    else c_part = c_part + 1;
                    b = best(~s);
                end
                if (n > c_sweep) c_sweep = n;
                if (q == 0)                         ev(E_FIL, 0, 1, s, i, p, 0, 0, 0);
                else if (ty != LIMIT && ty != POST) ev(E_EXP, 5, 1, s, i, p, q, 0, 0);
                else if (cnt[s] == DEPTH) begin
                    ev(E_EXP, 8, 1, s, i, p, q, 0, 0); c_full[s] = c_full[s] + 1;
                end else begin
                    k = 0; while (u[k]) k = k + 1;
                    u[k] = 1; sd[k] = s; oid[k] = i; pr[k] = p; qt[k] = q;
                    arr[k] = arrival; arrival = arrival + 1; cnt[s] = cnt[s] + 1;
                    ev(E_RST, 0, 1, s, i, p, q, 0, 0);
                end
            end
        end
    endtask

    task model(input integer op, input s, input integer ty, input [31:0] i, input [23:0] p,
               input integer q);
        integer k, b0, b1, q0, q1, n;
        begin
            k = find(i);
            case (op)
                NEW:
                    if (q == 0)      ev(E_REJ, 1, 1, s, i, p, q, 0, 0);
                    else if (ty > 4) ev(E_REJ, 2, 1, s, i, p, q, 0, 0);
                    else if (k >= 0) ev(E_REJ, 3, 1, s, i, p, q, 0, 0);
                    else             enter(s, ty, i, p, q);
                CANCEL:
                    if (k < 0) ev(E_REJ, 4, 1, s, i, p, q, 0, 0);
                    else begin
                        ev(E_CAN, 0, 1, sd[k], i, pr[k], qt[k], 0, 0);
                        u[k] = 0; cnt[sd[k]] = cnt[sd[k]] - 1;
                    end
                REPLACE:
                    if (q == 0)     ev(E_REJ, 1, 1, s, i, p, q, 0, 0);
                    else if (k < 0) ev(E_REJ, 4, 1, s, i, p, q, 0, 0);
                    else if (p == pr[k] && q <= qt[k]) begin
                        qt[k] = q; ev(E_MOD, 0, 1, sd[k], i, p, q, 0, 0); c_keep = c_keep + 1;
                    end else begin
                        u[k] = 0; cnt[sd[k]] = cnt[sd[k]] - 1; n = c_type[E_TRD];
                        enter(sd[k], LIMIT, i, p, q); c_lose = c_lose + 1;
                        if (c_type[E_TRD] != n) c_retrade = c_retrade + 1;
                    end
                default: begin
                    ev(E_PUR, 0, 1, s, i, p, cnt[0] + cnt[1], 0, 0);
                    clear_model;
                end
            endcase
            b0 = best(0); b1 = best(1); q0 = 0; q1 = 0;
            for (n = 0; n < NS; n = n + 1) if (u[n]) begin
                if (!sd[n] && pr[n] == pr[b0]) q0 = q0 + qt[n];
                if ( sd[n] && pr[n] == pr[b1]) q1 = q1 + qt[n];
            end
            if (q0 >= 1 << 20 || q1 >= 1 << 20) c_bigsum = c_bigsum + 1;
            bq[bw & 4095] = {(b0 < 0) ? 24'd0 : pr[b0], q0[27:0], cnt[0][8:0],
                             (b1 < 0) ? 24'd0 : pr[b1], q1[27:0], cnt[1][8:0]};
            bw = bw + 1;
        end
    endtask

    task clear_model;
        integer k;
        begin for (k = 0; k < NS; k = k + 1) u[k] = 0; cnt[0] = 0; cnt[1] = 0; end
    endtask

    // ------------------------------------------------------------------ monitors
    integer stall = 0;              // average ev_ready gap, 0 = always ready
    integer cyc = 0, t_cmd = 0, t_first = 0, t_last = 0, t_bbo = 0;
    reg first = 0, held = 0;
    reg  [EW-1:0] hev;
    wire [EW-1:0] cur = {ev_type, ev_reason, ev_last, ev_side, ev_id, ev_price, ev_qty, ev_maker, ev_maker_left};
    wire [BW-1:0] bbo = {bid_price, 28'(bid_qty), 9'(bid_orders), ask_price, 28'(ask_qty), 9'(ask_orders)};
    reg  [EW-1:0] elog [0:4095];
    reg  [BW-1:0] blast;
    always @(posedge clk) begin
        cyc = cyc + 1;
        ev_ready <= (stall == 0) || ($urandom % (stall + 1) == 0);
        if (!rst) begin
            if (ev_valid && !first) begin first = 1; t_first = cyc; end
            if (held && (!ev_valid || cur !== hev)) fail("event changed while waiting");
            held = ev_valid && !ev_ready; hev = cur;
            if (ev_valid && ev_ready) begin
                if (er >= ew) fail("unexpected event");
                else if (cur !== eq[er & 4095]) begin
                    fail("event mismatch");
                    if (errors <= 10) $display("  got  %h\n  want %h", cur, eq[er & 4095]);
                end
                elog[er & 4095] = cur; er = er + 1; nev = nev + 1;
                if (ev_last) t_last = cyc;
            end
            if (bbo_valid) begin
                if (br >= bw) fail("unexpected bbo");
                else if (bbo !== bq[br & 4095]) begin
                    fail("bbo mismatch");
                    if (errors <= 10) $display("  got  %h\n  want %h", bbo, bq[br & 4095]);
                end
                br = br + 1; nbbo = nbbo + 1; t_bbo = cyc; blast = bbo;
            end
        end else begin held = 0; end
    end

    // ------------------------------------------------------------------ stimulus
    task send(input integer op, input s, input integer ty, input [31:0] i, input [23:0] p,
              input integer q);
        begin
            cmd_op <= op; cmd_side <= s; cmd_type <= ty; cmd_id <= i; cmd_price <= p; cmd_qty <= q;
            cmd_valid <= 1;
            @(posedge clk);
            while (!cmd_ready) @(posedge clk);
            cmd_valid <= 0; cmd_id <= $urandom; cmd_price <= $urandom; cmd_qty <= $urandom;
            cmd_op <= $urandom; cmd_type <= $urandom; cmd_side <= $urandom;
            model(op, s, ty, i, p, q[19:0]);
            ncmd = ncmd + 1; t_cmd = cyc; first = 0;
        end
    endtask

    task drain;                     // everything announced by the model must arrive
        integer n;
        begin
            n = 0;
            while ((er != ew || br != bw) && n < 5000) begin @(posedge clk); n = n + 1; end
            if (er != ew) fail("missing events");
            if (br != bw) fail("missing bbo");
            repeat (5) @(posedge clk);
        end
    endtask

    // Expected results worked out by hand, compared with what the design sent.
    integer lp;
    task lit(input integer ty, input integer rs, input s, input [31:0] i, input [23:0] p,
             input integer q, input [31:0] mk, input integer ml);
        begin
            if (elog[lp & 4095] !== {ty[3:0], rs[3:0], ty >= 2, s, i, p, q[19:0], mk, ml[19:0]}) begin
                fail("directed event"); if (errors <= 10) $display("  got %h at %0d", elog[lp & 4095], lp);
            end
            lp = lp + 1;
        end
    endtask
    task litbbo(input [23:0] bp, input integer bqy, input integer bn, input [23:0] ap,
                input integer aq, input integer an);
        begin
            drain;
            if (er != lp) fail("directed event count");
            if (blast !== {bp, bqy[27:0], bn[8:0], ap, aq[27:0], an[8:0]}) fail("directed bbo");
        end
    endtask
    task lat(input integer f, input integer l);
        begin
            drain;
            if (t_first - t_cmd != f) begin fail("first event latency"); $display("  %0d", t_first - t_cmd); end
            if (t_last - t_cmd != l) begin fail("last event latency"); $display("  %0d", t_last - t_cmd); end
            if (t_bbo - t_last != LG + 1) begin fail("bbo latency"); $display("  %0d", t_bbo - t_last); end
        end
    endtask

    task directed;
        begin
            lp = er;
            send(NEW, 1, LIMIT, 1, 105, 10);  drain; lit(E_ACC,0,1,1,105,10,0,0); lit(E_RST,0,1,1,105,10,0,0);
            lat(4, 7);
            send(NEW, 1, LIMIT, 2, 103, 20);  drain; lit(E_ACC,0,1,2,103,20,0,0); lit(E_RST,0,1,2,103,20,0,0);
            send(NEW, 1, LIMIT, 3, 103, 5);   drain; lit(E_ACC,0,1,3,103,5,0,0);  lit(E_RST,0,1,3,103,5,0,0);
            send(NEW, 1, LIMIT, 4, 104, 7);   drain; lit(E_ACC,0,1,4,104,7,0,0);  lit(E_RST,0,1,4,104,7,0,0);
            litbbo(0, 0, 0, 103, 25, 4);
            // Sweep of two levels, older order first.
            send(NEW, 0, LIMIT, 5, 104, 30);  drain; lit(E_ACC,0,0,5,104,30,0,0);
            lit(E_TRD,0,0,5,103,20,2,0); lit(E_TRD,0,0,5,103,5,3,0); lit(E_TRD,0,0,5,104,5,4,2);
            lit(E_FIL,0,0,5,104,0,0,0); lat(4, 13);
            litbbo(0, 0, 0, 104, 2, 2);
            send(NEW, 0, LIMIT, 6, 104, 8);   drain; lit(E_ACC,0,0,6,104,8,0,0);
            lit(E_TRD,0,0,6,104,2,4,0); lit(E_RST,0,0,6,104,6,0,0);
            litbbo(104, 6, 1, 105, 10, 1);
            // Reduced quantity keeps priority, increased quantity loses it.
            send(REPLACE, 1, 7, 6, 104, 4);   drain; lit(E_MOD,0,0,6,104,4,0,0); lat(4, 4);
            send(NEW, 0, LIMIT, 7, 104, 3);   drain; lit(E_ACC,0,0,7,104,3,0,0); lit(E_RST,0,0,7,104,3,0,0);
            send(REPLACE, 0, 0, 6, 104, 5);   drain; lit(E_ACC,0,0,6,104,5,0,0); lit(E_RST,0,0,6,104,5,0,0);
            litbbo(104, 8, 2, 105, 10, 1);
            send(NEW, 1, IOC, 8, 104, 4);     drain; lit(E_ACC,0,1,8,104,4,0,0);
            lit(E_TRD,0,1,8,104,3,7,0); lit(E_TRD,0,1,8,104,1,6,4); lit(E_FIL,0,1,8,104,0,0,0);
            // Fill or kill one lot above and exactly at the liquidity.
            send(NEW, 0, FOK, 9, 105, 11);    drain; lit(E_ACC,0,0,9,105,11,0,0); lit(E_EXP,6,0,9,105,11,0,0);
            lat(4, 5 + LG + 2);
            litbbo(104, 4, 1, 105, 10, 1);
            send(NEW, 0, FOK, 9, 105, 10);    drain; lit(E_ACC,0,0,9,105,10,0,0);
            lit(E_TRD,0,0,9,105,10,1,0); lit(E_FIL,0,0,9,105,0,0,0); lat(4, 9 + LG + 2);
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
            send(NEW, 1, LIMIT, 20, 24'hFFFFFF, 20'hFFFFF); drain;
            lit(E_ACC,0,1,20,24'hFFFFFF,20'hFFFFF,0,0); lit(E_RST,0,1,20,24'hFFFFFF,20'hFFFFF,0,0);
            send(NEW, 0, LIMIT, 21, 0, 1);    drain; lit(E_ACC,0,0,21,0,1,0,0); lit(E_RST,0,0,21,0,1,0,0);
            litbbo(0, 1, 1, 24'hFFFFFF, 20'hFFFFF, 1);
            send(PURGE, 1, 0, 77, 5, 6);      drain; lit(E_PUR,0,1,77,5,2,0,0);
            litbbo(0, 0, 0, 0, 0, 0);
        end
    endtask

    function [31:0] live_id(input integer dummy);   // id of a random resting order
        integer k, n;
        begin
            n = $urandom % NS; live_id = $urandom;
            for (k = 0; k < NS; k = k + 1) if (u[(n + k) % NS]) begin
                live_id = oid[(n + k) % NS]; k = NS;
            end
        end
    endfunction

    // mode 0 balanced, 1 build up without crossing, 2 aggressive, 3 cancel and replace heavy
    task random_cmd(input integer mode, input [23:0] mid, input integer spread, input integer qmax);
        integer op, ty, q, r, k, a;
        reg s;
        reg [31:0] i;
        reg [23:0] p;
        begin
            r = $urandom % 100; s = $urandom;
            case (mode)
                1:       op = (r < 90) ? NEW : (r < 95) ? CANCEL : REPLACE;
                3:       op = (r < 30) ? NEW : (r < 60) ? CANCEL : REPLACE;
                default: op = (r < 75) ? NEW : (r < 85) ? CANCEL : REPLACE;
            endcase
            r = $urandom % 100;
            if (mode == 1) ty = (r < 80) ? LIMIT : POST;
            else           ty = (r < 40) ? LIMIT : (r < 55) ? IOC : (r < 75) ? FOK : (r < 88) ? POST :
                                (r < 98) ? MARKET : 5 + $urandom % 3;
            q = 1 + $urandom % qmax;
            if ($urandom % 50 == 0) q = 0;
            if (mode == 2) q = (q * (1 + $urandom % 12) > 1048575) ? 1048575 : q * (1 + $urandom % 12);
            p = mid + $urandom % spread;
            if (mode == 1) p = s ? mid + spread + $urandom % spread : mid - $urandom % spread;
            // Prices equal to that of a resting order or different in a single bit.
            k = $urandom % NS;
            if ($urandom % 8 == 0 && u[k]) begin
                p = pr[k]; c_nearpr = c_nearpr + 1;
                if ($urandom % 4 != 0) p = p ^ (24'd1 << ($urandom % 24));
            end
            // New ids are random; some repeat a resting id or differ from one in a single bit.
            i = $urandom; k = $urandom % 32;
            if (op != NEW) begin
                i = live_id(0);
                if ($urandom % 12 == 0) i = i ^ (32'd1 << k);
            end else if ($urandom % 20 == 0) i = live_id(0) ^ (($urandom & 1) ? 32'd1 << k : 32'd0);
            k = find(i);
            if (op == REPLACE && k >= 0 && $urandom % 3 != 0) begin
                p = pr[k];                              // around the in-place conditions
                case ($urandom % 5)
                    4: begin p = p ^ (24'd1 << ($urandom % 24)); q = qt[k]; end
                    0: q = qt[k];
                    1: q = (qt[k] < 1048575) ? qt[k] + 1 : qt[k];
                    2: q = 1 + $urandom % qt[k];
                    default: p = ($urandom & 1) ? p + 1 : p - 1;
                endcase
            end
            if (op == NEW && ty == FOK) begin           // around the available quantity
                a = avail(~s, p);
                if (a > 0 && a < 1048575 && $urandom % 4 != 0) q = a + $urandom % 2;
            end
            send(op, s, ty, i, p, q);
        end
    endtask

    // Both sides full of maximum quantities at one price each: widest totals, then a FOK for the
    // largest quantity, cancel of the last entry, and a purge of 2 * DEPTH orders.
    task extremes;
        integer k;
        begin
            stall = 0;
            send(PURGE, 0, 0, 0, 0, 0);
            for (k = 0; k < 2 * DEPTH; k = k + 1)
                send(NEW, k >= DEPTH, LIMIT, 1000 + k, (k >= DEPTH) ? 24'h800000 : 24'h7FFFFF, 20'hFFFFF);
            lp = ew; litbbo(24'h7FFFFF, DEPTH * 1048575, DEPTH, 24'h800000, DEPTH * 1048575, DEPTH);
            send(NEW, 0, LIMIT, 1, 5, 5);                       // side full
            send(CANCEL, 0, 0, 1000 + DEPTH - 1, 0, 0);         // last bid
            send(NEW, 0, LIMIT, 1, 24'h7FFFFE, 5);
            send(CANCEL, 0, 0, 1000 + 2 * DEPTH - 1, 0, 0);     // last ask
            send(NEW, 1, LIMIT, 2, 24'h800001, 6);
            send(NEW, 1, FOK, 4, 24'h7FFFFF, 20'hFFFFF);        // takes the oldest bid
            send(NEW, 0, LIMIT, 5, 24'h7FFFFD, 8);
            send(CANCEL, 0, 0, 1001, 0, 0);                     // now the first bid
            send(NEW, 0, LIMIT, 3, 24'h7FFFFF, 7);
            send(PURGE, 1, 0, 7, 8, 9);
            drain; lp = er - 1; lit(E_PUR, 0, 1, 7, 8, 2 * DEPTH, 0, 0);
            litbbo(0, 0, 0, 0, 0, 0);
        end
    endtask

    // One-clock reset at every offset into a command that trades with three orders, up to and
    // beyond its bbo record. The next command follows at once or after the pipelines have run dry.
    task reset_sweep;
        integer o, v;
        begin
            stall = 0;
            for (v = 0; v < 16; v = v + 1)
                for (o = 0; o < 28 + LG; o = o + 1) begin
                    for (n = 0; n < 3; n = n + 1) send(NEW, v[0], LIMIT, 50 + n, 500, 10);
                    drain;
                    if (o >= 28) stall = 2;
                    send(NEW, ~v[0], v[3] ? FOK : LIMIT, 60, 500, 25);
                    repeat (o) @(posedge clk);
                    do_reset(1);
                    stall = 0;
                    if (v[1]) begin
                        repeat (LG + 6) @(posedge clk);
                        if (ev_valid || !cmd_ready) fail("state after reset");
                    end
                    // The book must be empty. Both sides are asked, each of them first in half of
                    // the runs: the FOK timer or total of the command cut short must not count,
                    // nor end the wait early.
                    send(NEW, ~v[0] ^ v[2], FOK, 50, 500, 1);
                    lat(4, 5 + LG + 2);
                    send(NEW,  v[0] ^ v[2], FOK, 50, 500, 1);
                    drain;
                end
        end
    endtask
    task do_reset(input integer len);
        begin
            rst <= 1; cmd_valid <= 1;                           // a command offered in reset is ignored
            repeat (len) @(posedge clk);
            rst <= 0; cmd_valid <= 0;
            clear_model; er = 0; ew = 0; br = 0; bw = 0;
        end
    endtask

    integer round, n, mode, gap, spread, qmax;
    reg [23:0] mid;
    initial begin
        clear_model;
        for (n = 0; n < 9; n = n + 1) begin c_type[n] = 0; c_reason[n] = 0; end
        c_full[0] = 0; c_full[1] = 0; c_keep = 0; c_lose = 0; c_retrade = 0; c_fokhit = 0;
        c_sweep = 0; c_bigsum = 0; c_part = 0; c_nearpr = 0;
        @(posedge clk);
        rst <= 0;
        @(posedge clk);
        directed;
        extremes;
        reset_sweep;

        for (round = 0; round < ROUNDS; round = round + 1) begin
            mode   = (round % 6 == 5) ? 3 : (round % 6 == 3) ? 2 : (round % 6 == 0) ? 1 : 0;
            if (mode == 1) mid = 24'h1000 + $urandom % 24'hFF0000;
            spread = 1 + $urandom % ((round & 1) ? 6 : 200);
            qmax   = (round % 4 == 1) ? 1048575 : (round % 4 == 2) ? 3 : 1000;
            if (mode == 1) qmax = (round % 12 == 0) ? 1048575 : 1000;
            stall  = (round % 3 == 2) ? 4 : 0;
            gap    = (round % 5 == 4) ? 12 : 0;
            for (n = 0; n < RUN; n = n + 1) begin
                random_cmd(mode, mid, spread, qmax);
                if (gap != 0) repeat ($urandom % gap) @(posedge clk);
            end
            // From an empty book, fill one side to the brim and beyond, then sweep all of it with
            // one market order.
            if (round % 6 == 1) begin
                send(PURGE, 0, 0, $urandom, 0, 0);
                for (n = 0; n < DEPTH + 3; n = n + 1)
                    send(NEW, round & 2, LIMIT, $urandom, (round & 2) ? mid + 400 + $urandom % 3
                                                                      : mid - 400 - $urandom % 3, 1 + n);
                send(NEW, ~(round >> 1) & 1, MARKET, $urandom, 0, 1048575);
            end
            drain;
            // Reset at a random point of a command, with events possibly waiting.
            if (round % 4 == 3) begin
                stall = $urandom % 3;
                send(NEW, round >> 2, MARKET, $urandom, 0, 1048575);
                repeat ($urandom % 14) @(posedge clk);
                do_reset(1 + $urandom % 3);
                send(NEW, 0, MARKET, 32'h5, 0, 9); send(NEW, 1, MARKET, 32'h5, 0, 9); drain;
            end
        end

        for (n = 0; n < 9; n = n + 1) begin
            if (c_type[n] < 1)   fail("event type not covered");
            if (c_reason[n] < 5) fail("reason not covered");
        end
        if (c_full[0] == 0 || c_full[1] == 0) fail("full side not covered");
        if (c_sweep != DEPTH)   fail("sweep of a full side not covered");
        if (c_keep < 20 || c_lose < 20 || c_retrade < 5 || c_fokhit < 5 || c_bigsum < 5 || c_part < 20 || c_nearpr < 50)
            fail("coverage");
        $display("depth %0d: %0d commands, %0d events, %0d bbo, %0d errors; trades %0d, rested %0d, in place %0d, moved %0d (%0d traded), FOK exact %0d, full %0d/%0d, longest sweep %0d",
                 DEPTH, ncmd, nev, nbbo, errors, c_type[E_TRD], c_type[E_RST], c_keep, c_lose, c_retrade,
                 c_fokhit, c_full[0], c_full[1], c_sweep);
        finished = 1;
    end
endmodule
