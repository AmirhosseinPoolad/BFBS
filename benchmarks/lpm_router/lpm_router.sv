// lpm_router: IPv4/IPv6 longest-prefix-match engine with in-service updates.
//
// Function
//   Forwarding table lookup as done by a router for every packet: given a destination address, return the
//   next hop of the longest matching prefix. Routes are inserted, replaced, deleted and read back by a hardware
//   update engine while lookups continue at one per clock.
//
// Data structure
//   A fixed-stride multibit trie. Level 0 is a direct table on the first ROOT_W address bits, one half per
//   address family. Levels 1..LEVELS each consume 4 more bits; a node is 16 entries. Both families share the
//   nodes of the levels that cover the first 32 bits. Prefixes that end inside a node are expanded over the
//   entries they cover (controlled prefix expansion); an entry holds
//      child, ptr   node of the next level that continues here
//      r, nh        length inside the node (0 = none) and next hop of the longest route that covers this entry
//   A second memory per level holds the routes themselves, one slot per prefix that can end in the node, in heap
//   order: the slot of the r-bit string b is {1, b}. Shifting the slot index right by one gives the next
//   shorter prefix, which is how a delete finds the route that becomes visible again.
//   Each node has a use count (routes plus children). Nodes are taken from a free stack per level and go back
//   to it as soon as the count is zero. A /0 route is kept in a register per family.
//
// Lookup port
//   A lookup is taken in every clock with lk_valid and lk_ready high. lk_ready is low only during the clearing
//   after reset. IPv4 addresses are in lk_key[127:96]; the other bits are ignored. The result appears LATENCY =
//   2*LEVELS + 4 clocks later (60 for the default) and cannot be stalled: res_hit, res_nh, res_len (length of the
//   matching prefix), res_tag. Without a match res_hit, res_nh and res_len are 0.
//
// Configuration port, 32-bit writes, taken when cfg_valid and cfg_ready are high
//   address 0..3   prefix, word 0 = bits 127:96 (an IPv4 prefix is word 0); kept between commands,
//                  cleared by reset
//   address 4      command: [1:0] 0 insert, 1 delete, 2 get;  [2] 1 = IPv6;  [15:8] length;  [16 +: NH_W] next hop
//   address 5..7   no effect
//   Prefix bits beyond the length are ignored. cfg_ready is low from the clock after a command is taken until
//   the clock in which rsp_valid pulses. rsp_status and rsp_nh hold until the next response.
//      0 OK          inserted / deleted / found (rsp_nh is the stored next hop of a get, otherwise 0)
//      1 REPLACED    the route existed, its next hop was overwritten
//      2 NOT_FOUND   delete or get of a prefix that is not in the table
//      3 NO_SPACE    a level has no free node; the table is unchanged
//      4 BAD         length above 32 (IPv4) or 128 (IPv6), or command 3
//
// Consistency
//   A lookup reads one entry per level, and an update changes the route field of only one of them, once, so a lookup
//   in flight during an update returns the answer of the table before or after it. After a change the engine waits until every
//   lookup that may have seen the old contents has left the pipeline, then responds. So all results after
//   rsp_valid follow the new table, and no lookup can mix two updates.
//   The entry memories are read by the lookup in the same clock as the engine writes them; the read returns the
//   old word.
//
// Update time
//   About 3 clocks per level walked, 4 per new node, 4 per entry covered in the last node and 8 per pruned node,
//   plus LATENCY. A prefix of length n < ROOT_W covers 2^(ROOT_W-n) root entries, so very short prefixes are slow
//   (/8: about 1100 clocks, /1: about 131000 clocks with ROOT_W = 16). Lookups are never held.
//
// Reset
//   Synchronous, one clock is enough. The memories are then cleared for 2^max(ROOT_W+2, NB+5) clocks with
//   lk_ready and cfg_ready low. Nothing is taken in a clock with rst high, and lookups in flight are dropped.
//
// Parameters
//   ROOT_W   4, 8, 12 or 16
//   NB_A     log2 of the nodes per level for the levels up to /32 (shared by IPv4 and IPv6)
//   NB_B     the same for the levels up to /64
//   NB_C     the same for the levels up to /128            each 1..13
//   NH_W     next-hop index width, 1..16
//   TAG_W    width of the tag that travels with a lookup

module lpm_router #(
    parameter int ROOT_W = 16,
    parameter int NB_A   = 13,
    parameter int NB_B   = 12,
    parameter int NB_C   = 9,
    parameter int NH_W   = 10,
    parameter int TAG_W  = 8
) (
    input  logic             clk,
    input  logic             rst,
    // lookups
    input  logic             lk_valid,
    output logic             lk_ready,
    input  logic             lk_v6,
    input  logic [127:0]     lk_key,
    input  logic [TAG_W-1:0] lk_tag,
    output logic             res_valid,
    output logic [TAG_W-1:0] res_tag,
    output logic             res_hit,
    output logic [NH_W-1:0]  res_nh,
    output logic [7:0]       res_len,
    // configuration
    input  logic             cfg_valid,
    output logic             cfg_ready,
    input  logic [2:0]       cfg_addr,
    input  logic [31:0]      cfg_data,
    output logic             rsp_valid,
    output logic [2:0]       rsp_status,
    output logic [NH_W-1:0]  rsp_nh,
    // table occupancy
    output logic [21:0]      routes_v4,
    output logic [21:0]      routes_v6,
    output logic [21:0]      nodes_used
);
    localparam int LEVELS  = (128 - ROOT_W) >> 2;
    localparam int LATENCY = 2 * LEVELS + 4;
    localparam int PW_AB   = (NB_A > NB_B) ? NB_A : NB_B;
    localparam int PW      = (PW_AB > NB_C) ? PW_AB : NB_C;                      // widest node pointer
    localparam int SWEEP_W = (ROOT_W + 2 > PW + 5) ? ROOT_W + 2 : PW + 5;
    localparam int ENT_W   = 1 + PW + 5 + NH_W;                                 // child, ptr, r, nh on the engine side

    // log2 of the nodes of level k, which decides address bits ROOT_W+4k-3 .. ROOT_W+4k
    function automatic int node_bits(input int k);
        if (ROOT_W + 4 * k <= 32)      node_bits = NB_A;
        else if (ROOT_W + 4 * k <= 64) node_bits = NB_B;
        else                           node_bits = NB_C;
    endfunction

    localparam logic [1:0] OP_INS = 2'd0, OP_DEL = 2'd1, OP_GET = 2'd2;
    localparam logic [2:0] ST_OK = 3'd0, ST_REPLACED = 3'd1, ST_NOT_FOUND = 3'd2, ST_NO_SPACE = 3'd3, ST_BAD = 3'd4;

    typedef enum logic [3:0] {
        S_INIT, S_IDLE, S_DECODE, S_DEFAULT, S_WALK, S_LINK, S_SLOT, S_ANCESTOR, S_EXPAND, S_EXPAND_WR,
        S_PRUNE, S_PRUNE_WR, S_UNLINK, S_UNLINK_WR, S_DRAIN, S_RESPOND
    } state_t;

    state_t               state;
    logic [1:0]           wt;            // clocks until the memory outputs selected by lv are in e_* and f_*
    logic [SWEEP_W-1:0]   sweep;
    logic                 clearing;

    // command
    logic [127:0]         prefix;
    logic [1:0]           op;
    logic                 v6;
    logic [7:0]           len;
    logic [NH_W-1:0]      nh;

    // walk
    logic [4:0]           lv;            // level being accessed
    logic [4:0]           tgt;           // level in which the prefix ends
    logic [4:0]           r;             // its length inside that node, 1..ROOT_W or 1..4
    logic [4:0]           hr;            // length used for the slot index
    logic [ROOT_W-1:0]    span;          // entries covered by the prefix, minus one
    logic [ROOT_W-1:0]    j;             // entry within the span
    logic [4:0]           rep_r;         // route written into the covered entries
    logic [NH_W-1:0]      rep_nh;
    logic [6:0]           drain;
    logic [2:0]           status;
    logic [NH_W-1:0]      found_nh;
    logic                 at_tgt;

    // engine writes, one clock after the decision, at level lv
    logic                 ent_we, slot_we, cnt_we, push_we;
    logic [ENT_W-1:0]     ent_wd;
    logic [NH_W:0]        slot_wd;
    logic [5:0]           cnt_wd;

    // memory outputs of all levels and the registered selection
    logic [LEVELS:0][ENT_W-1:0] bus_ent;
    logic [LEVELS:0][NH_W:0]    bus_slot;
    logic [LEVELS:0][5:0]       bus_cnt;
    logic [LEVELS:0][PW-1:0]    bus_free;     // element k belongs to level k+1
    logic [LEVELS:0]            bus_empty;
    logic                 e_child;
    logic [PW-1:0]        e_ptr;
    logic [4:0]           e_r;
    logic [NH_W-1:0]      e_nh;
    logic                 s_valid;
    logic [NH_W-1:0]      s_nh;
    logic [5:0]           e_cnt;
    logic [PW-1:0]        f_id;               // next free node of level lv+1
    logic                 f_empty;

    logic                 ld_cur, pop;
    logic [PW-1:0]        ld_ptr;

    // default routes
    logic [1:0]           def_v;
    logic [1:0][NH_W-1:0] def_nh;

    assign clearing  = (state == S_INIT);
    assign lk_ready  = !clearing;
    assign cfg_ready = (state == S_IDLE);
    assign at_tgt    = (lv == tgt);

    always_ff @(posedge clk) begin
        {e_child, e_ptr, e_r, e_nh} <= bus_ent[lv];
        {s_valid, s_nh}             <= bus_slot[lv];
        e_cnt                       <= bus_cnt[lv];
        f_id                        <= bus_free[lv];
        f_empty                     <= bus_empty[lv];
    end

    // ---------------------------------------------------------------------------------------------------------
    // Update engine
    // ---------------------------------------------------------------------------------------------------------
    logic       len_bad;
    logic [7:0] len_m1;
    logic       in_root;
    assign len_bad = v6 ? (len > 8'd128) : (len > 8'd32);
    assign len_m1  = len - 8'd1;                                      // used for len >= 1 only
    assign in_root = (len <= 8'(ROOT_W));

    assign pop    = (state == S_WALK) && (wt == 2'd0) && !at_tgt && !e_child && (op == OP_INS) && !f_empty;
    assign ld_cur = ((state == S_WALK) && (wt == 2'd0) && !at_tgt && e_child) || pop;
    assign ld_ptr = e_child ? e_ptr : f_id;

    always_ff @(posedge clk) begin
        ent_we    <= 1'b0;
        slot_we   <= 1'b0;
        cnt_we    <= 1'b0;
        push_we   <= 1'b0;
        rsp_valid <= 1'b0;
        if (wt != 2'd0) wt <= wt - 2'd1;

        case (state)
            S_INIT: begin
                sweep <= sweep + 1'b1;
                if (&sweep) state <= S_IDLE;
            end

            S_IDLE: if (cfg_valid) begin
                case (cfg_addr)
                    3'd0: prefix[127:96] <= cfg_data;
                    3'd1: prefix[95:64]  <= cfg_data;
                    3'd2: prefix[63:32]  <= cfg_data;
                    3'd3: prefix[31:0]   <= cfg_data;
                    3'd4: begin
                        op    <= cfg_data[1:0];
                        v6    <= cfg_data[2];
                        len   <= cfg_data[15:8];
                        nh    <= cfg_data[16 +: NH_W];
                        state <= S_DECODE;
                    end
                    default: ;
                endcase
            end

            S_DECODE: begin
                lv     <= 5'd0;
                j      <= '0;
                status <= ST_OK;
                found_nh <= '0;
                if (in_root) begin
                    tgt  <= 5'd0;
                    r    <= len[4:0];
                    hr   <= len[4:0];
                    span <= {ROOT_W{1'b1}} >> len[4:0];
                end else begin
                    tgt  <= len_m1[6:2] - 5'((ROOT_W >> 2) - 1);
                    r    <= {3'd0, len_m1[1:0]} + 5'd1;
                    hr   <= {3'd0, len_m1[1:0]} + 5'd1;
                    span <= ROOT_W'(4'b0111 >> len_m1[1:0]);
                end
                wt <= 2'd2;
                if (len_bad || op == 2'd3) begin
                    status <= ST_BAD;
                    state  <= S_RESPOND;
                end else if (len == 8'd0) begin
                    state <= S_DEFAULT;
                end else begin
                    state <= S_WALK;
                end
            end

            S_DEFAULT: begin
                state <= S_RESPOND;
                drain <= 7'(LATENCY);
                if (op == OP_INS) begin
                    def_v[v6]  <= 1'b1;
                    def_nh[v6] <= nh;
                    status     <= def_v[v6] ? ST_REPLACED : ST_OK;
                    state      <= S_DRAIN;
                end else if (!def_v[v6]) begin
                    status <= ST_NOT_FOUND;
                end else if (op == OP_DEL) begin
                    def_v[v6] <= 1'b0;
                    state     <= S_DRAIN;
                end else begin
                    found_nh <= def_nh[v6];
                end
            end

            S_WALK: if (wt == 2'd0) begin
                if (at_tgt) begin
                    if (op == OP_INS) begin
                        slot_we <= 1'b1;
                        slot_wd <= {1'b1, nh};
                        cnt_we  <= !s_valid;
                        cnt_wd  <= e_cnt + 6'd1;
                        status  <= s_valid ? ST_REPLACED : ST_OK;
                        rep_r   <= r;
                        rep_nh  <= nh;
                        state   <= S_SLOT;
                    end else if (!s_valid) begin
                        status <= ST_NOT_FOUND;
                        state  <= S_RESPOND;
                    end else if (op == OP_DEL) begin
                        slot_we <= 1'b1;
                        slot_wd <= '0;
                        cnt_we  <= 1'b1;
                        cnt_wd  <= e_cnt - 6'd1;
                        state   <= S_SLOT;
                    end else begin
                        found_nh <= s_nh;
                        state  <= S_RESPOND;
                    end
                end else if (e_child) begin
                    lv <= lv + 5'd1;
                    wt <= 2'd2;
                end else if (op != OP_INS) begin
                    status <= ST_NOT_FOUND;
                    state  <= S_RESPOND;
                end else if (f_empty) begin
                    status <= ST_NO_SPACE;
                    state  <= S_PRUNE;
                end else begin
                    ent_we <= 1'b1;                                   // link an empty node, keep the route
                    ent_wd <= {1'b1, f_id, e_r, e_nh};
                    cnt_we <= 1'b1;
                    cnt_wd <= e_cnt + 6'd1;
                    state  <= S_LINK;
                end
            end

            S_LINK: begin
                lv    <= lv + 5'd1;
                wt    <= 2'd2;
                state <= S_WALK;
            end

            // the slot and the use count are written in this clock
            S_SLOT: begin
                wt <= 2'd2;
                if (op == OP_INS) begin
                    state <= S_EXPAND;
                end else begin
                    hr    <= hr - 5'd1;
                    state <= S_ANCESTOR;
                end
            end

            S_ANCESTOR: if (hr == 5'd0) begin
                rep_r  <= 5'd0;
                rep_nh <= '0;
                wt     <= 2'd2;
                state  <= S_EXPAND;
            end else if (wt == 2'd0) begin
                wt <= 2'd2;
                if (s_valid) begin
                    rep_r  <= hr;
                    rep_nh <= s_nh;
                    state  <= S_EXPAND;
                end else begin
                    hr <= hr - 5'd1;
                end
            end

            // an insert covers shorter routes, a delete touches only the entries that show the deleted route
            S_EXPAND: if (wt == 2'd0) begin
                ent_we <= (op == OP_INS) ? (e_r <= r) : (e_r == r);
                ent_wd <= {e_child, e_ptr, rep_r, rep_nh};
                state  <= S_EXPAND_WR;
            end

            S_EXPAND_WR: begin
                wt    <= 2'd2;
                drain <= 7'(LATENCY);
                if (j != span) begin
                    j     <= j + 1'b1;
                    state <= S_EXPAND;
                end else begin
                    j     <= '0;
                    state <= (op == OP_DEL) ? S_PRUNE : S_DRAIN;
                end
            end

            S_PRUNE: if (wt == 2'd0) begin
                if (lv != 5'd0 && e_cnt == 6'd0) begin
                    push_we <= 1'b1;
                    state   <= S_PRUNE_WR;
                end else begin
                    state   <= (status == ST_NO_SPACE) ? S_RESPOND : S_DRAIN;
                end
            end

            S_PRUNE_WR: begin
                lv    <= lv - 5'd1;
                wt    <= 2'd2;
                state <= S_UNLINK;
            end

            S_UNLINK: if (wt == 2'd0) begin
                ent_we <= 1'b1;
                ent_wd <= {1'b0, {PW{1'b0}}, e_r, e_nh};
                cnt_we <= 1'b1;
                cnt_wd <= e_cnt - 6'd1;
                state  <= S_UNLINK_WR;
            end

            S_UNLINK_WR: begin
                wt    <= 2'd2;
                state <= S_PRUNE;
            end

            S_DRAIN: begin
                drain <= drain - 7'd1;
                if (drain == 7'd0) state <= S_RESPOND;
            end

            S_RESPOND: begin
                rsp_valid  <= 1'b1;
                rsp_status <= status;
                rsp_nh     <= found_nh;
                state      <= S_IDLE;
            end

            default: state <= S_INIT;
        endcase

        // ent_we, slot_we and cnt_we need no reset: the clearing overrides them; wt is set by every command
        if (rst) begin
            state      <= S_INIT;
            sweep      <= '0;
            push_we    <= 1'b0;
            def_v      <= 2'b00;
            prefix     <= '0;
            rsp_valid  <= 1'b0;
            rsp_status <= ST_OK;
            rsp_nh     <= '0;
        end
    end

    // occupancy
    logic route_add, route_del;
    assign route_add = (state == S_SLOT && op == OP_INS && cnt_we) ||
                       (state == S_DEFAULT && op == OP_INS && !def_v[v6]);
    assign route_del = (state == S_SLOT && op == OP_DEL) ||
                       (state == S_DEFAULT && op == OP_DEL && def_v[v6]);
    always_ff @(posedge clk) begin
        if (rst) begin
            routes_v4  <= '0;
            routes_v6  <= '0;
            nodes_used <= '0;
        end else begin
            if (route_add || route_del) begin
                if (v6) routes_v6 <= routes_v6 + {{21{route_del}}, 1'b1};
                else    routes_v4 <= routes_v4 + {{21{route_del}}, 1'b1};
            end
            if (pop || push_we) nodes_used <= nodes_used + {{21{push_we}}, 1'b1};
        end
    end

    // ---------------------------------------------------------------------------------------------------------
    // Level 0: direct table on the first ROOT_W bits
    // ---------------------------------------------------------------------------------------------------------
    localparam int NB_1 = node_bits(1);
    localparam int RE_W = 1 + NB_1 + 5 + NH_W;

    // lookup side: input register, table read, merge
    logic                   i_v, i_v6;
    logic [127:0]           i_key;
    logic [TAG_W-1:0]       i_tag;
    logic                   a_v, a_hit;
    logic [127-ROOT_W:0]    a_key;
    logic [TAG_W-1:0]       a_tag;
    logic [NH_W-1:0]        a_nh;
    logic                   ra_child;
    logic [NB_1-1:0]        ra_ptr;
    logic [4:0]             ra_r;
    logic [NH_W-1:0]        ra_nh;
    logic                   m_v, m_act, m_hit;
    logic [NB_1-1:0]        m_ptr;
    logic [127-ROOT_W:0]    m_key;
    logic [TAG_W-1:0]       m_tag;
    logic [4:0]             m_r;
    logic [NH_W-1:0]        m_nh;

    // engine side
    logic [ROOT_W-1:0]      r_bits, r_idx;
    logic [ROOT_W:0]        r_ent_a;
    logic [ROOT_W+1:0]      r_slot_a;
    logic                   rb_child;
    logic [NB_1-1:0]        rb_ptr;
    logic [4:0]             rb_r;
    logic [NH_W-1:0]        rb_nh;
    logic [NH_W:0]          rb_slot;

    assign r_bits   = prefix[127 -: ROOT_W];
    assign r_idx    = at_tgt ? ((r_bits & ~span) | j) : r_bits;
    assign r_ent_a  = clearing ? sweep[ROOT_W:0] : {v6, r_idx};
    assign r_slot_a = clearing ? sweep[ROOT_W+1:0] : {v6, (ROOT_W+1)'({1'b1, r_bits} >> (5'(ROOT_W) - hr))};

    logic [RE_W-1:0] root_ent  [0:(2<<ROOT_W)-1];
    logic [NH_W:0]   root_slot [0:(4<<ROOT_W)-1];

    always_ff @(posedge clk) begin
        if (clearing || (ent_we && lv == 5'd0))
            root_ent[r_ent_a] <= clearing ? '0 : {ent_wd[ENT_W-1], ent_wd[5+NH_W +: NB_1], ent_wd[4+NH_W:0]};
        if (lv == 5'd0) {rb_child, rb_ptr, rb_r, rb_nh} <= root_ent[r_ent_a];
    end
    always_ff @(posedge clk)
        if (i_v) {ra_child, ra_ptr, ra_r, ra_nh} <= root_ent[{i_v6, i_key[127 -: ROOT_W]}];
    always_ff @(posedge clk) begin
        if (clearing || (slot_we && lv == 5'd0)) root_slot[r_slot_a] <= clearing ? '0 : slot_wd;
        if (lv == 5'd0) rb_slot <= root_slot[r_slot_a];
    end

    assign bus_ent[0]  = {rb_child, PW'(rb_ptr), rb_r, rb_nh};
    assign bus_slot[0] = rb_slot;
    assign bus_cnt[0]  = 6'd0;                                        // the root is never freed

    always_ff @(posedge clk) begin
        i_v   <= lk_valid && lk_ready && !rst;
        i_v6  <= lk_v6;
        i_key <= lk_key;
        i_tag <= lk_tag;

        a_v   <= i_v && !rst;
        a_key <= i_key[127-ROOT_W:0];
        a_tag <= i_tag;
        a_hit <= def_v[i_v6];
        a_nh  <= def_v[i_v6] ? def_nh[i_v6] : '0;

        m_v   <= a_v && !rst;
        m_key <= a_key;
        m_tag <= a_tag;
        m_act <= ra_child;
        m_ptr <= ra_ptr;
        m_hit <= a_hit || (ra_r != 5'd0);
        m_r   <= ra_r;
        m_nh  <= (ra_r != 5'd0) ? ra_nh : a_nh;
    end

    // ---------------------------------------------------------------------------------------------------------
    // Levels 1..LEVELS: 16-entry nodes
    // ---------------------------------------------------------------------------------------------------------
    for (genvar k = 1; k <= LEVELS; k++) begin : g_lv
        localparam int NB   = node_bits(k);
        localparam int LAST = (k == LEVELS) ? 1 : 0;
        localparam int NBC  = LAST ? 1 : node_bits(k + 1);            // pointer to the next level
        localparam int KW   = 128 - ROOT_W - 4 * (k - 1);             // address bits not used so far
        localparam int LE_W = (LAST ? 0 : 1 + NBC) + 3 + NH_W;

        // from the level above
        logic              p_v, p_act, p_hit;
        logic [NB-1:0]     p_ptr;
        logic [KW-1:0]     p_key;
        logic [TAG_W-1:0]  p_tag;
        logic [4:0]        p_lv, p_r;
        logic [NH_W-1:0]   p_nh;
        if (k == 1) begin : g_first
            assign p_v   = m_v;
            assign p_act = m_act;
            assign p_ptr = m_ptr;
            assign p_key = m_key;
            assign p_tag = m_tag;
            assign p_hit = m_hit;
            assign p_lv  = 5'd0;
            assign p_r   = m_r;
            assign p_nh  = m_nh;
        end else begin : g_next
            assign p_v   = g_lv[k-1].o_v;
            assign p_act = g_lv[k-1].g_down.o_act;
            assign p_ptr = g_lv[k-1].g_down.o_ptr;
            assign p_key = g_lv[k-1].g_down.o_key;
            assign p_tag = g_lv[k-1].o_tag;
            assign p_hit = g_lv[k-1].o_hit;
            assign p_lv  = g_lv[k-1].o_lv;
            assign p_r   = g_lv[k-1].o_r;
            assign p_nh  = g_lv[k-1].o_nh;
        end

        // engine side
        logic              here, parent;                             // engine at this level, at the one above
        logic [NB-1:0]     cur;                                      // node of the current path
        logic [3:0]        bits, idx;
        logic [4:0]        hidx;
        logic [NB+3:0]     ent_a;
        logic [NB+4:0]     slot_a;
        logic [NB-1:0]     cnt_a, stk_wa;
        logic [LE_W-1:0]   ent_din, ent_qa, ent_qb;
        logic [NH_W:0]     slot_q;
        logic [5:0]        cnt_q;
        logic [NB:0]       sp;                                       // free nodes of this level
        logic [NB-1:0]     sp_m1, stk_q;

        assign here   = (lv == 5'(k));
        assign parent = (lv == 5'(k - 1));
        assign bits   = prefix[KW-1 -: 4];
        assign idx    = at_tgt ? ((bits & ~span[3:0]) | j[3:0]) : bits;
        assign hidx   = 5'({1'b1, bits} >> (3'd4 - hr[2:0]));
        assign ent_a  = clearing ? sweep[NB+3:0] : {cur, idx};
        assign slot_a = clearing ? sweep[NB+4:0] : {cur, hidx};
        assign cnt_a  = clearing ? sweep[NB-1:0] : cur;
        assign sp_m1  = sp[NB-1:0] - 1'b1;
        assign stk_wa = clearing ? sweep[NB-1:0] : sp[NB-1:0];

        logic [LE_W-1:0]   ent  [0:(16<<NB)-1];
        logic [NH_W:0]     slot [0:(32<<NB)-1];
        logic [5:0]        cnt  [0:(1<<NB)-1];
        logic [NB-1:0]     stk  [0:(1<<NB)-1];

        // the engine ports run only for the addressed level, the lookup port only for a lookup that is still walking
        always_ff @(posedge clk)
            if (clearing || here) begin
                if (clearing || ent_we)  ent[ent_a]   <= clearing ? '0 : ent_din;
                if (clearing || slot_we) slot[slot_a] <= clearing ? '0 : slot_wd;
                if (clearing || cnt_we)  cnt[cnt_a]   <= clearing ? '0 : cnt_wd;
                if (clearing || push_we) stk[stk_wa]  <= clearing ? sweep[NB-1:0] : cur;
            end
        always_ff @(posedge clk)
            if (here) begin
                ent_qb <= ent[ent_a];
                slot_q <= slot[slot_a];
                cnt_q  <= cnt[cnt_a];
            end
        always_ff @(posedge clk) if (parent) stk_q <= stk[sp_m1];
        always_ff @(posedge clk) if (p_v && p_act) ent_qa <= ent[{p_ptr, p_key[KW-1 -: 4]}];

        always_ff @(posedge clk) begin
            if (rst)                              sp <= {1'b1, {NB{1'b0}}};
            else if (pop && parent)               sp <= sp - 1'b1;
            else if (push_we && here)             sp <= sp + 1'b1;
            if (ld_cur && parent)                 cur <= ld_ptr[NB-1:0];
        end

        assign bus_slot[k]    = slot_q;
        assign bus_cnt[k]     = cnt_q;
        assign bus_free[k-1]  = PW'(stk_q);
        assign bus_empty[k-1] = (sp == '0);

        // lookup side: table read, then merge
        logic              q_v, q_act, q_hit;
        logic [TAG_W-1:0]  q_tag;
        logic [4:0]        q_lv, q_r;
        logic [NH_W-1:0]   q_nh;
        logic              o_v, o_hit;
        logic [TAG_W-1:0]  o_tag;
        logic [4:0]        o_lv, o_r;
        logic [NH_W-1:0]   o_nh;
        logic              take;
        assign take = q_act && (ent_qa[NH_W +: 3] != 3'd0);
        always_ff @(posedge clk) begin
            q_v   <= p_v && !rst;
            q_act <= p_act;
            q_tag <= p_tag;
            q_hit <= p_hit;
            q_lv  <= p_lv;
            q_r   <= p_r;
            q_nh  <= p_nh;

            o_v   <= q_v && !rst;
            o_tag <= q_tag;
            o_hit <= q_hit || take;
            o_lv  <= take ? 5'(k) : q_lv;
            o_r   <= take ? {2'b00, ent_qa[NH_W +: 3]} : q_r;
            o_nh  <= take ? ent_qa[NH_W-1:0] : q_nh;
        end

        if (LAST == 0) begin : g_down
            logic              o_act;
            logic [NBC-1:0]    o_ptr;
            logic [KW-5:0]     q_key, o_key;
            always_ff @(posedge clk) begin
                q_key <= p_key[KW-5:0];
                o_key <= q_key;
                o_act <= q_act && ent_qa[LE_W-1];
                o_ptr <= ent_qa[NH_W+3 +: NBC];
            end
            assign ent_din    = {ent_wd[ENT_W-1], ent_wd[5+NH_W +: NBC], ent_wd[2+NH_W:0]};
            assign bus_ent[k] = {ent_qb[LE_W-1], PW'(ent_qb[NH_W+3 +: NBC]), 2'b00, ent_qb[2+NH_W:0]};
        end else begin : g_leaf
            assign ent_din    = ent_wd[2+NH_W:0];                    // /128 is the end, no children
            assign bus_ent[k] = {1'b0, {PW{1'b0}}, 2'b00, ent_qb};
        end
    end
    assign bus_free[LEVELS]  = '0;
    assign bus_empty[LEVELS] = 1'b1;

    // ---------------------------------------------------------------------------------------------------------
    // Result: turn level and in-node length into a prefix length
    // ---------------------------------------------------------------------------------------------------------
    logic [5:0] quads;
    assign quads = 6'(g_lv[LEVELS].o_lv) + 6'((ROOT_W >> 2) - 1);     // whole nibbles above the node
    always_ff @(posedge clk) begin
        res_valid <= g_lv[LEVELS].o_v && !rst;
        res_tag   <= g_lv[LEVELS].o_tag;
        res_hit   <= g_lv[LEVELS].o_hit;
        res_nh    <= g_lv[LEVELS].o_nh;
        res_len   <= (g_lv[LEVELS].o_lv == 5'd0) ? 8'(g_lv[LEVELS].o_r)
                                               : {quads, 2'b00} + 8'(g_lv[LEVELS].o_r);
    end
endmodule
