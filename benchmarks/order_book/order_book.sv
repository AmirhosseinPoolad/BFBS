// Limit order book and matching engine for one instrument, price-time priority.
//
// Each side of the book is an array of DEPTH orders kept sorted in registers, best price first
// and oldest first within a price. An order is placed by comparing its price with all entries
// at once and shifting the tail down by one; cancels find their entry by associative lookup
// and close the gap. Incoming orders trade against entry 0 of the other side until they are
// filled, no longer cross, or the side is empty. Trades execute at the resting order's price.
//
// Commands (cmd_valid/cmd_ready), one at a time:
//   0 NEW      enter order cmd_id. cmd_side 0 buy, 1 sell. cmd_type:
//              0 LIMIT      the unfilled remainder rests in the book
//              1 IOC        the remainder expires
//              2 FOK        trades completely or expires untouched
//              3 POST_ONLY  expires if it would trade on entry, otherwise rests
//              4 MARKET     no price limit (cmd_price is only echoed), remainder expires
//   1 CANCEL   remove resting order cmd_id
//   2 REPLACE  give resting order cmd_id a new price and open quantity. With an unchanged price
//              and a quantity not above the open one it is changed in place and keeps its
//              priority. Otherwise it leaves the book and is entered again as a LIMIT order on
//              the same side, which may trade. cmd_side and cmd_type are ignored.
//   3 PURGE    remove all orders
// Prices are unsigned ticks, quantities unsigned lots. Ids are chosen by the sender and must be
// unique among resting orders.
//
// Events (ev_valid/ev_ready), in order; ev_last marks the final event of each command:
//   0 ACCEPT    NEW, or REPLACE that re-enters: ev_price and ev_qty of the order
//   1 TRADE     ev_qty at ev_price against order ev_maker, which has ev_maker_left still open
//   2 RESTED    last  ev_qty added to the book
//   3 FILLED    last  nothing left (ev_qty 0)
//   4 EXPIRED   last  ev_qty not executed, ev_reason tells why
//   5 REJECTED  last  command had no effect; price, quantity and side echo the command
//   6 CANCELED  last  price and open quantity of the removed order
//   7 MODIFIED  last  changed in place: price and new quantity
//   8 PURGED    last  ev_qty = number of orders removed
//   ev_id is the id of the command and ev_side the side of its order. ev_maker and
//   ev_maker_left are 0 except in TRADE.
//   ev_reason: 1 zero quantity, 2 unknown type, 3 id already in the book, 4 id not in the book,
//   5 remainder of IOC or MARKET, 6 FOK without enough liquidity, 7 POST_ONLY would trade,
//   8 LIMIT or POST_ONLY order found its side full (DEPTH orders). If several reject reasons
//   apply, the lowest number is reported.
//
// Best bid and offer: bbo_valid pulses once per command, $clog2(DEPTH) + 1 clocks after its last
// event was issued, with the state of the book after that command: for each side best price,
// total quantity at that price and number of orders on the side (all 0 when empty). There is no
// back-pressure on this port.
//
// Timing: the first event is issued 4 clocks after the command is taken, a trade every 2 clocks
// after that, the final event 3 clocks after the ACCEPT or last trade. FOK adds $clog2(DEPTH) + 2
// clocks after its ACCEPT. An order that may not trade expires sooner after its ACCEPT: POST_ONLY
// after 1 clock, FOK after $clog2(DEPTH) + 3.
// An event waiting for ev_ready stalls the engine. Reset is synchronous and empties the book;
// cmd_ready is not gated by it, and a command offered while rst is high is dropped.
//
// Not covered: auctions, hidden or iceberg quantity, self-trade prevention, several instruments.

module order_book #(
    parameter int DEPTH = 128,    // orders per side, power of two >= 4
    parameter int ID_W  = 32,
    parameter int PR_W  = 24,
    parameter int QT_W  = 20,     // at least $clog2(DEPTH) + 2: PURGED counts up to 2 * DEPTH
    localparam int LG   = $clog2(DEPTH),
    localparam int SM_W = QT_W + LG
) (
    input  logic            clk,
    input  logic            rst,

    input  logic            cmd_valid,
    output logic            cmd_ready,
    input  logic [1:0]      cmd_op,
    input  logic            cmd_side,
    input  logic [2:0]      cmd_type,
    input  logic [ID_W-1:0] cmd_id,
    input  logic [PR_W-1:0] cmd_price,
    input  logic [QT_W-1:0] cmd_qty,

    output logic            ev_valid,
    input  logic            ev_ready,
    output logic [3:0]      ev_type,
    output logic [3:0]      ev_reason,
    output logic            ev_last,
    output logic            ev_side,
    output logic [ID_W-1:0] ev_id,
    output logic [PR_W-1:0] ev_price,
    output logic [QT_W-1:0] ev_qty,
    output logic [ID_W-1:0] ev_maker,
    output logic [QT_W-1:0] ev_maker_left,

    output logic            bbo_valid,
    output logic [PR_W-1:0] bid_price,
    output logic [SM_W-1:0] bid_qty,
    output logic [LG:0]     bid_orders,
    output logic [PR_W-1:0] ask_price,
    output logic [SM_W-1:0] ask_qty,
    output logic [LG:0]     ask_orders
);
    localparam logic [1:0] NEW = 2'd0, CANCEL = 2'd1, REPLACE = 2'd2;
    localparam logic [2:0] LIMIT = 3'd0, FOK = 3'd2, POST_ONLY = 3'd3, MARKET = 3'd4;
    localparam logic [3:0] ACCEPT = 4'd0, TRADE = 4'd1, RESTED = 4'd2, FILLED = 4'd3,
                           EXPIRED = 4'd4, REJECTED = 4'd5, CANCELED = 4'd6, MODIFIED = 4'd7,
                           PURGED = 4'd8;
    localparam logic [3:0] R_NONE = 4'd0, R_QTY = 4'd1, R_TYPE = 4'd2, R_DUP = 4'd3,
                           R_UNKNOWN = 4'd4, R_REMAINDER = 4'd5, R_FOK = 4'd6, R_POST = 4'd7,
                           R_FULL = 4'd8;

    typedef enum logic [2:0] {
        IDLE,
        LOOKUP,     // id and price comparisons against every entry
        FETCH,      // read out the entry with the matching id
        DECIDE,     // validate, first event, cancel or in-place change
        LIQUIDITY,  // FOK: wait for the total quantity on offer
        MATCH,      // compare with the best opposite order
        EXECUTE,    // trade, or leave the matching loop
        FINISH      // rest the remainder or drop it, final event
    } state_t;
    state_t state;

    // ---------------------------------------------------------------- order in progress
    logic [1:0]      op;
    logic            side;          // side of the order; it trades against the other one
    logic [2:0]      otype;
    logic [ID_W-1:0] id;
    logic [PR_W-1:0] price;
    logic [QT_W-1:0] left;          // open quantity
    logic [3:0]      kill;          // reason to expire without trading

    // ---------------------------------------------------------------- the two sides
    // Index 0 is the bid side, 1 the ask side.
    logic [1:0]            ins, del, pop, set_top, set_hit;
    logic                  purge;
    logic [1:0]            full, top_valid, top_cross, top_cross_q, hit;
    logic [1:0][ID_W-1:0]  top_id;
    logic [1:0][PR_W-1:0]  top_price, hit_price, best_price;
    logic [1:0][QT_W-1:0]  top_qty, hit_qty;
    logic [1:0][LG:0]      orders, best_orders;
    logic [1:0][SM_W-1:0]  sum;
    logic [QT_W-1:0]       new_qty;
    logic                  bbo_start, fok_start;

    for (genvar s = 0; s < 2; s++) begin : g_side
        order_book_side #(.ASK(s), .DEPTH(DEPTH), .ID_W(ID_W), .PR_W(PR_W), .QT_W(QT_W)) u_side (
            .clk, .rst,
            .id, .price, .new_qty,
            .ins(ins[s]), .del(del[s]), .pop(pop[s]),
            .set_top(set_top[s]), .set_hit(set_hit[s]), .purge,
            .sum_cross(state == LIQUIDITY),
            .full(full[s]), .orders(orders[s]),
            .top_valid(top_valid[s]), .top_cross(top_cross[s]), .top_cross_q(top_cross_q[s]),
            .top_id(top_id[s]), .top_price(top_price[s]), .top_qty(top_qty[s]),
            .hit(hit[s]), .hit_price(hit_price[s]), .hit_qty(hit_qty[s]),
            .sum(sum[s]), .sum_price(best_price[s]), .sum_orders(best_orders[s]));
    end

    logic            opp, found, hit_side;
    logic [PR_W-1:0] h_price;
    logic [QT_W-1:0] h_qty;
    assign opp      = ~side;
    assign found    = |hit;
    assign hit_side = hit[1];
    assign h_price  = hit_price[hit_side];
    assign h_qty    = hit_qty[hit_side];

    // ---------------------------------------------------------------- decision
    logic [3:0] reject;
    logic       in_place;
    always_comb begin
        reject = R_NONE;
        if (op == NEW || op == REPLACE) begin
            if (left == '0)                                  reject = R_QTY;
            else if (op == NEW && otype > MARKET)            reject = R_TYPE;
            else if (op == NEW && found)                     reject = R_DUP;
        end
        if ((op == CANCEL || op == REPLACE) && !found && reject == R_NONE) reject = R_UNKNOWN;
    end
    assign in_place = (price == h_price) && (left <= h_qty);

    // ---------------------------------------------------------------- matching step
    logic            m_trade, m_maker_done;
    logic [QT_W-1:0] m_fill, m_left, m_maker_left;
    logic            take_all;
    assign take_all = (left >= top_qty[opp]);       // resting order is used up

    always_ff @(posedge clk) begin
        m_trade      <= top_valid[opp] && (top_cross[opp] || otype == MARKET) && left != '0;
        m_maker_done <= take_all;
        m_fill       <= take_all ? top_qty[opp] : left;
        m_left       <= take_all ? left - top_qty[opp] : '0;
        m_maker_left <= take_all ? '0 : top_qty[opp] - left;
    end

    // ---------------------------------------------------------------- control
    logic go;       // the event register can take a new event
    logic rest;     // the remainder goes into the book
    assign go        = !ev_valid || ev_ready;
    assign cmd_ready = (state == IDLE);
    assign rest      = (left != '0) && kill == R_NONE && (otype == LIMIT || otype == POST_ONLY)
                     && !full[side];

    always_comb begin
        ins     = '0;
        del     = '0;
        pop     = '0;
        set_top = '0;
        set_hit = '0;
        purge   = 1'b0;
        new_qty = left;
        if (go)
            case (state)
                DECIDE:
                    if (reject == R_NONE)
                        case (op)
                            NEW:     ;
                            CANCEL:  del[hit_side] = 1'b1;
                            REPLACE: if (in_place) set_hit[hit_side] = 1'b1;
                                     else          del[hit_side]     = 1'b1;
                            default: purge = 1'b1;
                        endcase
                EXECUTE: begin
                    new_qty = m_maker_left;
                    pop[opp]     = m_trade && m_maker_done;
                    set_top[opp] = m_trade && !m_maker_done;
                end
                FINISH: ins[side] = rest;
                default: ;
            endcase
    end

    logic [LG:0] wait_sum;          // one-hot delay matching the adder tree

    always_ff @(posedge clk)
        if (rst) begin
            state     <= IDLE;
            ev_valid  <= 1'b0;
            bbo_start <= 1'b0;
            fok_start <= 1'b0;
            wait_sum  <= '0;
        end else begin
            bbo_start <= 1'b0;
            fok_start <= 1'b0;
            wait_sum  <= {wait_sum[LG-1:0], fok_start};
            if (ev_ready) ev_valid <= 1'b0;

            case (state)
                IDLE: if (cmd_valid) begin
                    op    <= cmd_op;
                    side  <= cmd_side;
                    otype <= cmd_type;
                    id    <= cmd_id;
                    price <= cmd_price;
                    left  <= cmd_qty;
                    kill  <= R_NONE;
                    state <= LOOKUP;
                end

                LOOKUP: state <= FETCH;

                FETCH: state <= DECIDE;

                DECIDE: if (go) begin
                    ev_valid      <= 1'b1;
                    ev_reason     <= reject;
                    ev_last       <= 1'b1;
                    ev_side       <= side;
                    ev_id         <= id;
                    ev_price      <= price;
                    ev_qty        <= left;
                    ev_maker      <= '0;
                    ev_maker_left <= '0;
                    bbo_start     <= 1'b1;
                    state         <= IDLE;
                    if (reject != R_NONE)
                        ev_type <= REJECTED;
                    else if (op == NEW || (op == REPLACE && !in_place)) begin
                        ev_type   <= ACCEPT;
                        ev_last   <= 1'b0;
                        bbo_start <= 1'b0;
                        state     <= MATCH;
                        if (op == REPLACE) begin
                            ev_side <= hit_side;
                            side    <= hit_side;
                            otype   <= LIMIT;
                        end else if (otype == FOK) begin
                            fok_start <= 1'b1;
                            state     <= LIQUIDITY;
                        end else if (otype == POST_ONLY && top_cross_q[opp]) begin
                            kill  <= R_POST;
                            state <= FINISH;
                        end
                    end else if (op == REPLACE) begin
                        ev_type <= MODIFIED;
                        ev_side <= hit_side;
                    end else if (op == CANCEL) begin
                        ev_type  <= CANCELED;
                        ev_side  <= hit_side;
                        ev_price <= h_price;
                        ev_qty   <= h_qty;
                    end else begin
                        ev_type <= PURGED;
                        ev_qty  <= QT_W'(orders[0]) + QT_W'(orders[1]);
                    end
                end

                LIQUIDITY: if (wait_sum[LG]) begin
                    if (sum[opp] < SM_W'(left)) begin
                        kill  <= R_FOK;
                        state <= FINISH;
                    end else
                        state <= MATCH;
                end

                MATCH: state <= EXECUTE;

                EXECUTE:
                    if (!m_trade) state <= FINISH;
                    else if (go) begin
                        ev_valid      <= 1'b1;
                        ev_type       <= TRADE;
                        ev_reason     <= R_NONE;
                        ev_last       <= 1'b0;
                        ev_price      <= top_price[opp];
                        ev_qty        <= m_fill;
                        ev_maker      <= top_id[opp];
                        ev_maker_left <= m_maker_left;
                        left          <= m_left;
                        state         <= MATCH;
                    end

                default: if (go) begin      // FINISH
                    ev_valid      <= 1'b1;
                    ev_type       <= (left == '0) ? FILLED : rest ? RESTED : EXPIRED;
                    ev_reason     <= (left == '0 || rest) ? R_NONE
                                   : (kill != R_NONE)     ? kill
                                   : (otype == LIMIT || otype == POST_ONLY) ? R_FULL : R_REMAINDER;
                    ev_last       <= 1'b1;
                    ev_price      <= price;
                    ev_qty        <= left;
                    ev_maker      <= '0;
                    ev_maker_left <= '0;
                    bbo_start     <= 1'b1;
                    state         <= IDLE;
                end
            endcase
        end

    // ---------------------------------------------------------------- best bid and offer
    logic [LG:0] bbo_pipe;
    always_ff @(posedge clk)
        if (rst) bbo_pipe <= '0;
        else     bbo_pipe <= {bbo_pipe[LG-1:0], bbo_start};

    assign bbo_valid  = bbo_pipe[LG];
    assign bid_price  = best_price[0];
    assign bid_qty    = sum[0];
    assign bid_orders = best_orders[0];
    assign ask_price  = best_price[1];
    assign ask_qty    = sum[1];
    assign ask_orders = best_orders[1];

endmodule

// One side of the book: DEPTH orders, sorted, occupying entries 0 .. orders-1.
// At most one of ins, del, pop, set_top, set_hit and purge is active per clock. ins, del and
// set_hit rely on comparisons registered from the previous clocks, so price must have been
// stable for 1 clock, id for 1 (del, set_hit) or 2 (hit outputs), and the side unchanged.
module order_book_side #(
    parameter int ASK   = 0,      // 0: highest price is best, 1: lowest price is best
    parameter int DEPTH = 128,
    parameter int ID_W  = 32,
    parameter int PR_W  = 24,
    parameter int QT_W  = 20,
    localparam int LG   = $clog2(DEPTH),
    localparam int SM_W = QT_W + LG
) (
    input  logic            clk,
    input  logic            rst,

    input  logic [ID_W-1:0] id,
    input  logic [PR_W-1:0] price,
    input  logic [QT_W-1:0] new_qty,
    input  logic            ins,        // insert {id, price, new_qty} behind equal prices
    input  logic            del,        // remove the entry holding id
    input  logic            pop,        // remove entry 0
    input  logic            set_top,    // new quantity for entry 0
    input  logic            set_hit,    // new quantity for the entry holding id
    input  logic            purge,

    input  logic            sum_cross,  // sum: 1 entries at price or better, 0 best price level

    output logic            full,
    output logic [LG:0]     orders,
    output logic            top_valid,
    output logic            top_cross,  // entry 0 is at price or better
    output logic            top_cross_q,
    output logic [ID_W-1:0] top_id,
    output logic [PR_W-1:0] top_price,
    output logic [QT_W-1:0] top_qty,
    output logic            hit,        // id lookup, 2 clocks after id
    output logic [PR_W-1:0] hit_price,
    output logic [QT_W-1:0] hit_qty,
    output logic [SM_W-1:0] sum,        // LG + 1 clocks after the entries
    output logic [PR_W-1:0] sum_price,  // best price and order count, aligned with sum
    output logic [LG:0]     sum_orders
);
    // ---------------------------------------------------------------- entries
    logic [DEPTH-1:0] ahead_q;      // entry is at price or better: stays in front of an insert
    logic [DEPTH-1:0] match_q;      // entry holds id
    logic [DEPTH-1:0] from_hit;     // the matching entry and everything behind it

    for (genvar i = 0; i < DEPTH; i++) begin : g_entry
        logic            valid;
        logic [ID_W-1:0] e_id;
        logic [PR_W-1:0] e_price;
        logic [QT_W-1:0] e_qty;
        logic            ahead, level, up, down, load, set;

        assign ahead = valid && ((ASK != 0) ? (e_price <= price) : (e_price >= price));
        assign level = valid && (e_price == top_price);
        always_ff @(posedge clk) begin
            ahead_q[i] <= ahead;
            match_q[i] <= valid && (e_id == id);
        end

        // Neighbours: previous (better) and next (worse) entry.
        logic            pv, nv;
        logic [ID_W-1:0] p_id, n_id;
        logic [PR_W-1:0] p_price, n_price;
        logic [QT_W-1:0] p_qty, n_qty;
        if (i == 0) begin : g_first
            assign {pv, p_id, p_price, p_qty} = '0;
            assign load = ins && !ahead_q[0];
            assign down = 1'b0;
        end else begin : g_rest
            assign {pv, p_id, p_price, p_qty} = {g_entry[i-1].valid,   g_entry[i-1].e_id,
                                                 g_entry[i-1].e_price, g_entry[i-1].e_qty};
            assign load = ins && !ahead_q[i] &&  ahead_q[i-1];
            assign down = ins && !ahead_q[i] && !ahead_q[i-1];
        end
        if (i == DEPTH - 1) begin : g_last
            assign {nv, n_id, n_price, n_qty} = '0;
        end else begin : g_inner
            assign {nv, n_id, n_price, n_qty} = {g_entry[i+1].valid,   g_entry[i+1].e_id,
                                                 g_entry[i+1].e_price, g_entry[i+1].e_qty};
        end
        assign up  = pop || (del && from_hit[i]);
        assign set = (set_top && i == 0) || (set_hit && match_q[i]);

        always_ff @(posedge clk) begin
            if (rst || purge) valid <= 1'b0;
            else if (up)      valid <= nv;
            else if (down)    valid <= pv;
            else if (load)    valid <= 1'b1;

            if (up)        {e_id, e_price} <= {n_id, n_price};
            else if (down) {e_id, e_price} <= {p_id, p_price};
            else if (load) {e_id, e_price} <= {id, price};

            if (up)               e_qty <= n_qty;
            else if (down)        e_qty <= p_qty;
            else if (load || set) e_qty <= new_qty;
        end
    end

    // Prefix OR of match_q in log2(DEPTH) steps.
    logic [LG:0][DEPTH-1:0] pre;
    assign pre[0] = match_q;
    for (genvar l = 0; l < LG; l++) begin : g_pre
        assign pre[l+1] = pre[l] | (pre[l] << (1 << l));
    end
    assign from_hit = pre[LG];

    always_ff @(posedge clk)
        if (rst || purge)    orders <= '0;
        else if (ins)        orders <= orders + 1'b1;
        else if (pop || del) orders <= orders - 1'b1;

    assign full        = g_entry[DEPTH-1].valid;
    assign top_valid   = g_entry[0].valid;
    assign top_cross   = g_entry[0].ahead;
    assign top_cross_q = ahead_q[0];
    assign top_id      = g_entry[0].e_id;
    assign top_price   = g_entry[0].e_price;
    assign top_qty     = g_entry[0].e_qty;

    // ---------------------------------------------------------------- reduction trees
    // Level l has DEPTH >> l nodes. sum is the quantity adder tree, a register at every node;
    // sel is the combinational AND-OR read-out of the matching entry.
    for (genvar l = 0; l <= LG; l++) begin : g_lvl
        for (genvar n = 0; n < (DEPTH >> l); n++) begin : g_n
            logic [QT_W+l-1:0]    s;
            logic [PR_W+QT_W-1:0] sel;
            if (l == 0) begin : g_leaf
                assign sel = {g_entry[n].e_price, g_entry[n].e_qty} & {(PR_W+QT_W){match_q[n]}};
                always_ff @(posedge clk)
                    s <= (sum_cross ? ahead_q[n] : g_entry[n].level) ? g_entry[n].e_qty : '0;
            end else begin : g_inner
                assign sel = g_lvl[l-1].g_n[2*n].sel | g_lvl[l-1].g_n[2*n+1].sel;
                always_ff @(posedge clk)
                    s <= {1'b0, g_lvl[l-1].g_n[2*n].s} + {1'b0, g_lvl[l-1].g_n[2*n+1].s};
            end
        end
    end
    assign sum = g_lvl[LG].g_n[0].s;

    always_ff @(posedge clk) begin
        hit                  <= |match_q;
        {hit_price, hit_qty} <= g_lvl[LG].g_n[0].sel;
    end

    logic [LG:0][PR_W-1:0] price_d;
    logic [LG:0][LG:0]     orders_d;
    always_ff @(posedge clk) begin
        price_d  <= {price_d[LG-1:0],  top_valid ? top_price : PR_W'(0)};
        orders_d <= {orders_d[LG-1:0], orders};
    end
    assign sum_price  = price_d[LG];
    assign sum_orders = orders_d[LG];
endmodule
