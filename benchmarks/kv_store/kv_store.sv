// kv_store: hash-table key-value store with all bulk state in block RAM. Accepts one GET, PUT, ADD or
// DEL per clock and answers in order. Default size: 262144 entries of 64-bit key and 64-bit value.
//
// Method: two-table cuckoo hashing with buckets of WAYS entries, de-amortised with a small
// associative stash (Kirsch and Mitzenmacher, "Using a queue to de-amortize cuckoo hashing in
// hardware"). A key lives in one of the two buckets selected by two H3 hash functions (each index
// bit is the parity of the key under a random mask), or in the stash. An insertion finding both
// buckets full takes the place of a random entry, which moves to the stash. Stash entries are put
// back by internal operations that use pipeline slots without a request; these may displace
// another entry in turn. Every operation searches the stash, so displaced entries stay visible.
//
// Requests (req_valid & req_ready; hold the request stable until it is accepted)
//   req_op 0 GET  look up req_key
//          1 PUT  store req_value under req_key, replacing an existing value
//          2 ADD  store only if the key is absent
//          3 DEL  remove the key
//   Operations take effect in the order of acceptance, with no restriction on repeated keys.
//   req_ready depends combinationally on req_op (GET and DEL never wait for stash room).
// Responses (rsp_valid & rsp_ready), one per request, in request order, with the request's tag
//   rsp_hit    the key was present before the operation
//   rsp_value  value held before the operation, 0 if rsp_hit = 0
//   rsp_full   PUT/ADD of a new key was refused, the store is unchanged
//
// Full condition: a PUT or ADD waits while the stash has no room for an entry it might displace.
//   After PATIENCE clocks of waiting it is admitted without the right to displace: it still replaces
//   an existing value or takes a free place, otherwise it is answered with rsp_full. Stored
//   entries are never dropped. At the default size this starts at about 98 % occupancy; keys chosen
//   to collide in both hash functions can cause it earlier.
// Timing: response 11 clocks after acceptance when rsp_ready is high. GET and DEL are accepted every
//   clock as long as responses are taken; PUT and ADD too until the stash fills. Stash entries
//   are only put back in clocks that accept no request.
// Reset (synchronous) empties the store: the valid bits are swept in 2^LGB clocks after it, req_ready
//   is low until the sweep ends. In a clock with rst high req_ready can still be high; a request
//   offered there is dropped.
// entries: number of stored entries, stash included. stash_used: entries now in the stash. Both
//   follow the pipeline, not the response port.
//
// Memories: 2*WAYS key RAMs (valid bit and key, one read and one write port) and one value RAM
//   (single port, old data read on write), all with registered outputs. The response FIFO is a
//   16-word synchronous-read memory; the stash values (STASH words) are read asynchronously.
// Restrictions: KEY_W <= 64; WAYS and STASH powers of two, at least 2.

module kv_key_ram #(
    parameter int W   = 65,
    parameter int LGD = 15
) (
    input  logic           clk,
    input  logic           we,
    input  logic [LGD-1:0] waddr,
    input  logic [W-1:0]   wdata,
    input  logic [LGD-1:0] raddr,
    output logic [W-1:0]   rdata          // two clocks after raddr
);
    logic [W-1:0] mem [0:(1<<LGD)-1];
    logic [W-1:0] q;
    always_ff @(posedge clk) begin
        if (we) mem[waddr] <= wdata;
        q     <= mem[raddr];
        rdata <= q;
    end
endmodule

module kv_value_ram #(
    parameter int W   = 64,
    parameter int LGD = 18
) (
    input  logic           clk,
    input  logic           we,
    input  logic [LGD-1:0] addr,
    input  logic [W-1:0]   wdata,
    output logic [W-1:0]   rdata          // content before the write, two clocks after addr
);
    logic [W-1:0] mem [0:(1<<LGD)-1];
    logic [W-1:0] q;
    always_ff @(posedge clk) begin
        if (we) mem[addr] <= wdata;
        q     <= mem[addr];
        rdata <= q;
    end
endmodule

// First-word-fall-through FIFO on a synchronous-read memory. The user guarantees space.
module kv_rsp_fifo #(
    parameter int W   = 74,
    parameter int LGD = 4
) (
    input  logic         clk,
    input  logic         rst,
    input  logic         wr,
    input  logic [W-1:0] wdata,
    output logic         valid,
    input  logic         ready,
    output logic [W-1:0] rdata
);
    logic [W-1:0] mem [0:(1<<LGD)-1];
    logic [LGD:0] wp, rp;
    wire          take = (wp != rp) && (!valid || ready);
    always_ff @(posedge clk) begin
        if (wr)   mem[wp[LGD-1:0]] <= wdata;
        if (take) rdata <= mem[rp[LGD-1:0]];
        if (rst) begin
            wp <= '0; rp <= '0; valid <= 1'b0;
        end else begin
            if (wr)   wp <= wp + 1'b1;
            if (take) rp <= rp + 1'b1;
            if (take)       valid <= 1'b1;
            else if (ready) valid <= 1'b0;
        end
    end
endmodule

module kv_store #(
    parameter int          KEY_W    = 64,
    parameter int          VAL_W    = 64,
    parameter int          TAG_W    = 8,
    parameter int          LGB      = 15,     // log2 of the buckets per table
    parameter int          WAYS     = 4,      // entries per bucket
    parameter int          STASH    = 8,      // stash entries
    parameter int          PATIENCE = 256,    // longest wait for stash room, clocks
    parameter logic [63:0] SEED     = 64'h9E3779B97F4A7C15,   // hash masks, not zero
    localparam int         WW       = $clog2(WAYS),
    localparam int         SW       = $clog2(STASH),
    localparam int         CNT_W    = LGB + WW + 2
) (
    input  logic             clk,
    input  logic             rst,

    input  logic             req_valid,
    output logic             req_ready,
    input  logic [1:0]       req_op,
    input  logic [KEY_W-1:0] req_key,
    input  logic [VAL_W-1:0] req_value,
    input  logic [TAG_W-1:0] req_tag,

    output logic             rsp_valid,
    input  logic             rsp_ready,
    output logic [TAG_W-1:0] rsp_tag,
    output logic             rsp_hit,
    output logic             rsp_full,
    output logic [VAL_W-1:0] rsp_value,

    output logic [CNT_W-1:0] entries,
    output logic [SW:0]      stash_used
);
    localparam logic [1:0] OP_GET = 2'd0, OP_PUT = 2'd1, OP_ADD = 2'd2, OP_DEL = 2'd3;
    localparam int LGF = 4;                   // response FIFO, covers the pipeline round trip
    localparam int PW  = $clog2(PATIENCE + 1);
    localparam int NP  = 2*WAYS;              // candidate places of a key, numbered {table, way}

    // H3 masks: successive outputs of a xorshift64 generator, table 0 bit 0 first.
    function automatic logic [2*LGB*KEY_W-1:0] h3_masks(input logic [63:0] seed);
        logic [63:0] x;
        x = seed;
        for (int i = 0; i < 2*LGB; i++) begin
            x = x ^ (x << 13);
            x = x ^ (x >> 7);
            x = x ^ (x << 17);
            h3_masks[i*KEY_W +: KEY_W] = x[63 -: KEY_W];
        end
    endfunction
    localparam logic [2*LGB*KEY_W-1:0] MASKS = h3_masks(SEED);

    typedef struct packed {
        logic             ext;                // request
        logic             mov;                // internal: move the key from the stash to a table
        logic [1:0]       op;
        logic             rsv;                // holds a reservation for one stash entry
        logic [SW-1:0]    slot;               // stash entry a move was started for
        logic [TAG_W-1:0] tag;
        logic [KEY_W-1:0] key;
        logic [VAL_W-1:0] val;
    } op_t;

    typedef struct packed {                   // key RAM write, kept for forwarding
        logic             we;
        logic             v;
        logic [WW:0]      p;                  // {table, way}
        logic [LGB-1:0]   idx;
        logic [KEY_W-1:0] key;
    } kwr_t;

    // Stash. Keys and flags change in stage 5, values are read and written in stage 8.
    logic [STASH-1:0]            st_v, st_from;       // valid, table the entry was displaced from
    logic [STASH-1:0][KEY_W-1:0] st_key;
    logic [STASH-1:0]            st_busy;             // a move for this entry is in the pipeline
    logic [VAL_W-1:0]            st_val [0:STASH-1];

    // ------------------------------------------------------------------ reset sweep, admission
    logic           init;
    logic [LGB-1:0] init_idx;
    logic [SW:0]    claimed;                  // stash entries used or reserved
    logic [LGF:0]   pending;                  // requests without a delivered response
    logic [PW-1:0]  waited;

    wire is_ins  = (req_op == OP_PUT) || (req_op == OP_ADD);
    wire credit  = !pending[LGF];
    wire room    = (claimed != (SW+1)'(STASH));
    wire expired = (waited == PW'(PATIENCE));
    wire fire    = req_valid && req_ready;
    assign req_ready = !init && credit && (!is_ins || room || expired);

    always_ff @(posedge clk) begin
        if (rst) begin
            init <= 1'b1; init_idx <= '0; pending <= '0; waited <= '0;
        end else begin
            if (init) begin
                init_idx <= init_idx + 1'b1;
                if (&init_idx) init <= 1'b0;
            end
            pending <= pending + (LGF+1)'(fire) - (LGF+1)'(rsp_valid && rsp_ready);
            if (!req_valid || req_ready)               waited <= '0;
            else if (!init && credit && !expired)      waited <= waited + 1'b1;
        end
    end

    // Stash entry to move next: round robin over the entries without a move under way.
    logic [SW-1:0]    mv_ptr, mv_slot;
    wire  [STASH-1:0] mv_cand = st_v & ~st_busy;
    wire              mv_go   = !fire && !init && (mv_cand != '0);
    always_comb begin
        mv_slot = '0;
        for (int s = STASH-1; s >= 0; s--) if (mv_cand[s]) mv_slot = SW'(s);
        for (int s = STASH-1; s >= 0; s--) if (mv_cand[s] && SW'(s) >= mv_ptr) mv_slot = SW'(s);
    end

    // ------------------------------------------------------------------ stages 1 to 4
    op_t                   s1, s2, s3, s4, s5;
    logic [1:0][LGB-1:0]   h, i2, i3, i4, i5; // bucket index in each table

    for (genvar t = 0; t < 2; t++) begin : g_hash
        for (genvar b = 0; b < LGB; b++) begin : g_bit
            assign h[t][b] = ^(s1.key & MASKS[(t*LGB + b)*KEY_W +: KEY_W]);
        end
    end

    always_ff @(posedge clk) begin
        s1.op   <= req_op;
        s1.rsv  <= fire && is_ins && room;
        s1.slot <= mv_slot;
        s1.tag  <= req_tag;
        s1.key  <= fire ? req_key : st_key[mv_slot];
        s1.val  <= req_value;
        s2 <= s1; i2 <= h;
        s3 <= s2; i3 <= i2;
        s4 <= s3; i4 <= i3;
        s5 <= s4; i5 <= i4;
        s1.ext <= fire;
        s1.mov <= mv_go;
        if (rst) begin
            s1.ext <= 1'b0; s2.ext <= 1'b0; s3.ext <= 1'b0; s4.ext <= 1'b0; s5.ext <= 1'b0;
            s1.mov <= 1'b0; s2.mov <= 1'b0; s3.mov <= 1'b0; s4.mov <= 1'b0; s5.mov <= 1'b0;
        end
    end

    // Candidate places. Key RAM read address in stage 2, data in stage 4; written by the decision in
    // stage 5. The RAM data misses the writes of the three operations ahead: k7, k6 and the one
    // being decided now (k5). They are merged before stage 5, the youngest last.
    kwr_t                     k5, k6, k7;
    logic [NP-1:0]            m_old;          // key matches, before the write of k5
    logic [NP-1:0]            m5, v5;         // stage 5: match, valid
    logic [NP-1:0][KEY_W-1:0] c5;             // stage 5: key held
    wire eq7 = (k7.key == s4.key);
    wire eq6 = (k6.key == s4.key);
    wire eq5 = (k5.key == s4.key);
    for (genvar p = 0; p < NP; p++) begin : g_place
        logic             q_v, v_r, m_r;
        logic [KEY_W-1:0] q_k, k_r;
        wire wr = k5.we && k5.p == (WW+1)'(p);
        kv_key_ram #(.W(KEY_W+1), .LGD(LGB)) u_ram (
            .clk  (clk),
            .we   (init || wr),
            .waddr(init ? init_idx : k5.idx),
            .wdata(init ? '0 : {k5.v, k5.key}),
            .raddr(i2[p/WAYS]),
            .rdata({q_v, q_k})
        );
        wire f7 = k7.we && k7.p == (WW+1)'(p) && k7.idx == i4[p/WAYS];
        wire f6 = k6.we && k6.p == (WW+1)'(p) && k6.idx == i4[p/WAYS];
        wire f5 = wr && k5.idx == i4[p/WAYS];
        assign m_old[p] = f6 ? (k6.v && eq6) : f7 ? (k7.v && eq7) : (q_v && q_k == s4.key);
        always_ff @(posedge clk) begin
            m_r <= f5 ? (k5.v && eq5) : m_old[p];
            v_r <= f5 ? k5.v   : f6 ? k6.v   : f7 ? k7.v   : q_v;
            k_r <= f5 ? k5.key : f6 ? k6.key : f7 ? k7.key : q_k;
        end
        assign m5[p] = m_r;
        assign v5[p] = v_r;
        assign c5[p] = k_r;
    end

    // Stash compare. An entry displaced in this clock is one of the stage 4 candidates if the keys
    // are equal, so its match bit moves along with it and no second key comparison is needed.
    logic             d_push, d_pop;          // decision: entry written to / removed from the stash
    logic [SW-1:0]    d_slot;
    logic [STASH-1:0] sm_new;
    wire              vic_m = m_old[k5.p] && (k5.idx == i4[k5.p[WW]]);
    for (genvar s = 0; s < STASH; s++) begin : g_scmp
        wire sel = (d_slot == SW'(s));
        assign sm_new[s] = (sel && d_push) ? vic_m
                         : (sel && d_pop)  ? 1'b0
                         : (st_v[s] && st_key[s] == s4.key);
    end

    // ------------------------------------------------------------------ stage 5: decision
    logic [STASH-1:0] sm5;
    logic [15:0]      lfsr;                   // x^16 + x^14 + x^13 + x^11 + 1
    always_ff @(posedge clk) begin
        sm5 <= sm_new;
        if (rst) lfsr <= 16'h1;
        else     lfsr <= {1'b0, lfsr[15:1]} ^ (lfsr[0] ? 16'hB400 : 16'h0);
    end

    logic          hit_tab, hit_st;
    logic [WW:0]   hit_p;
    logic [SW-1:0] hit_s, free_s;
    logic [WW-1:0] free0, free1;              // lowest free way of each bucket
    logic [WW:0]   occ0, occ1;                // valid entries in each bucket
    always_comb begin
        hit_tab = 1'b0; hit_p = '0;
        hit_st  = 1'b0; hit_s = '0; free_s = '0;
        free0   = '0;   free1 = '0; occ0   = '0; occ1 = '0;
        for (int p = 0; p < NP; p++)
            if (m5[p]) begin                  // at most one match in tables and stash together
                hit_tab = 1'b1;
                hit_p   = hit_p | (WW+1)'(p);
            end
        for (int w = WAYS-1; w >= 0; w--) begin
            if (!v5[w])      free0 = WW'(w);
            if (!v5[WAYS+w]) free1 = WW'(w);
            occ0 = occ0 + (WW+1)'(v5[w]);
            occ1 = occ1 + (WW+1)'(v5[WAYS+w]);
        end
        for (int s = STASH-1; s >= 0; s--) begin
            if (sm5[s]) begin
                hit_st = 1'b1;
                hit_s  = hit_s | SW'(s);
            end
            if (!st_v[s]) free_s = SW'(s);
        end
    end

    // Writes of stash values still ahead in stages 6 to 8; a move must not pick up the old value.
    logic          s6_sw, s7_sw, s8_sw;
    logic [SW-1:0] s6_slot, s7_slot, s8_slot;
    wire mv_late = (s6_sw && s6_slot == hit_s) || (s7_sw && s7_slot == hit_s) ||
                   (s8_sw && s8_slot == hit_s);

    wire ins5   = s5.ext && (s5.op == OP_PUT || s5.op == OP_ADD);
    wire hit5   = hit_tab || hit_st;
    wire move5  = s5.mov && hit_st && !mv_late;       // otherwise the key was deleted or is retried
    wire new5   = ins5 && !hit5;
    wire del5   = s5.ext && s5.op == OP_DEL && hit5;
    wire upd5   = s5.ext && s5.op == OP_PUT && hit5;
    wire full_b = &v5;
    wire refuse = new5 && full_b && !s5.rsv;
    wire place  = move5 || (new5 && !refuse);         // write the entry into a table
    wire evict  = place && full_b;

    logic [WW:0] sel_p;                               // place this operation works on
    always_comb begin
        if (!place)               sel_p = hit_p;
        else if (full_b)          sel_p = {move5 ? !st_from[hit_s] : lfsr[0], lfsr[1 +: WW]};
        else if (occ1 < occ0)     sel_p = {1'b1, free1};
        else                      sel_p = {1'b0, free0};
        // A moved entry displaces from the table it was not displaced from itself.
    end

    always_comb begin
        k5.we  = place || (del5 && hit_tab);
        k5.v   = place;
        k5.p   = sel_p;
        k5.idx = i5[sel_p[WW]];
        k5.key = s5.key;
        d_push = evict;
        d_pop  = (move5 && !evict) || (del5 && hit_st);
        d_slot = new5 ? free_s : hit_s;
    end

    wire claim_drop = (s5.ext && s5.rsv && !evict) || d_pop;
    // A PUT with a reservation that finds its key in the stash only returns the reservation;
    // d_pop never coincides with s5.rsv because it belongs to moves and DEL.
    always_ff @(posedge clk) begin
        k6 <= k5;
        k7 <= k6;
        for (int s = 0; s < STASH; s++) begin
            if (d_push && d_slot == SW'(s)) begin
                st_key[s]  <= c5[sel_p];
                st_from[s] <= sel_p[WW];
            end
        end
        if (rst) begin
            k6.we <= 1'b0; k7.we <= 1'b0;
            st_v <= '0; st_busy <= '0; mv_ptr <= '0;
            claimed <= '0; entries <= '0; stash_used <= '0;
        end else begin
            for (int s = 0; s < STASH; s++) begin
                if (d_slot == SW'(s)) begin
                    if (d_push)     st_v[s] <= 1'b1;
                    else if (d_pop) st_v[s] <= 1'b0;
                end
                if (mv_go && mv_slot == SW'(s))        st_busy[s] <= 1'b1;
                else if (s5.mov && s5.slot == SW'(s))  st_busy[s] <= 1'b0;
            end
            if (mv_go) mv_ptr <= mv_slot + 1'b1;
            claimed    <= claimed + (SW+1)'(fire && is_ins && room) - (SW+1)'(claim_drop);
            stash_used <= stash_used + (SW+1)'(d_push && !move5) - (SW+1)'(d_pop);
            entries    <= entries + CNT_W'(new5 && place) - CNT_W'(del5);
        end
    end

    // ------------------------------------------------------------------ stages 6 to 9: values
    // The value RAM is addressed in stage 6 and always returns the old content, which is the
    // response of a hit or the value of a displaced entry. All value accesses happen in pipeline
    // order in a fixed stage and need no forwarding.
    logic                   s6_we, s6_ext, s7_ext, s8_ext, s9_ext;
    logic [LGB+WW:0]        s6_addr;
    logic [VAL_W-1:0]       s6_val, s7_val, s8_val, s9_val;
    logic [TAG_W-1:0]       s6_tag, s7_tag, s8_tag, s9_tag;
    logic                   s6_hit, s7_hit, s8_hit, s9_hit;
    logic                   s6_full, s7_full, s8_full, s9_full;
    logic                   s6_st, s7_st, s8_st;      // hit in the stash
    logic                   s6_new, s7_new, s8_new;   // stash write takes the request's value
    logic [VAL_W-1:0]       rv8;

    wire [VAL_W-1:0] st_old = st_val[s8_slot];
    wire [VAL_W-1:0] old8   = s8_st ? st_old : rv8;

    kv_value_ram #(.W(VAL_W), .LGD(LGB+WW+1)) u_val (
        .clk(clk), .we(s6_we), .addr(s6_addr), .wdata(s6_val), .rdata(rv8)
    );

    always_ff @(posedge clk) begin
        s6_ext  <= s5.ext;
        s6_we   <= place || (upd5 && hit_tab);
        s6_addr <= {sel_p, k5.idx};
        s6_val  <= s5.mov ? st_val[hit_s] : s5.val;
        s6_tag  <= s5.tag;
        s6_hit  <= hit5;
        s6_full <= refuse;
        s6_st   <= hit_st;
        s6_new  <= upd5;
        s6_sw   <= evict || (upd5 && hit_st);
        s6_slot <= d_slot;

        s7_ext <= s6_ext; s7_val <= s6_val; s7_tag <= s6_tag; s7_hit <= s6_hit; s7_full <= s6_full;
        s7_st  <= s6_st;  s7_new <= s6_new; s7_sw  <= s6_sw;  s7_slot <= s6_slot;
        s8_ext <= s7_ext; s8_val <= s7_val; s8_tag <= s7_tag; s8_hit <= s7_hit; s8_full <= s7_full;
        s8_st  <= s7_st;  s8_new <= s7_new; s8_sw  <= s7_sw;  s8_slot <= s7_slot;

        if (s8_sw) st_val[s8_slot] <= s8_new ? s8_val : rv8;

        s9_ext  <= s8_ext;
        s9_tag  <= s8_tag;
        s9_hit  <= s8_hit;
        s9_full <= s8_full;
        s9_val  <= s8_hit ? old8 : '0;
        if (rst) begin
            s6_ext <= 1'b0; s7_ext <= 1'b0; s8_ext <= 1'b0; s9_ext <= 1'b0;
            s6_we  <= 1'b0; s6_sw  <= 1'b0; s7_sw  <= 1'b0; s8_sw  <= 1'b0;
        end
    end

    kv_rsp_fifo #(.W(TAG_W + 2 + VAL_W), .LGD(LGF)) u_rsp (
        .clk(clk), .rst(rst),
        .wr(s9_ext), .wdata({s9_tag, s9_hit, s9_full, s9_val}),
        .valid(rsp_valid), .ready(rsp_ready),
        .rdata({rsp_tag, rsp_hit, rsp_full, rsp_value})
    );
endmodule
