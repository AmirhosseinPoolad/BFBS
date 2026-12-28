// Shared, inclusive L2 cache with a MESI directory and MSHRs, together with its private L1 caches.
//
// NC cores issue word operations through one multiplexed host port. Each core has a small request
// FIFO and a blocking, write-back, write-allocate L1. The L1s are kept coherent by a directory held in
// the L2 tags. The L2 runs up to NM transactions at a time and talks to memory over a 64-bit port.
//
// Host port (valid/ready)
//   req_core, req_op, req_addr (32-bit word address, i.e. byte address [31:2]), req_wdata, req_be.
//   Every operation returns one response {resp_core, resp_data}; resp_data is the word's previous value.
//     0 LD    load                      4 OR    mem | wdata
//     1 ST    bytes selected by req_be  5 XOR   mem ^ wdata
//     2 ADD   mem + wdata               6 MAXU  unsigned maximum
//     3 AND   mem & wdata               7 MINU  unsigned minimum
//   req_be only applies to ST. All operations are atomic. A core's operations execute and respond in
//   order; there is no order between cores. Memory is sequentially consistent: an L1 finishes one
//   operation before it starts the next one.
//   The host must eventually accept responses. A response that is never taken stalls its L1 and, in
//   time, the L2 sets that L1 holds a grant for.
//
// Memory port (64-byte lines, 8 beats of 64 bits, lowest address first)
//   mem_ar_*  read request, line address and id (the MSHR number)
//   mem_r_*   read data; lines may return in any order and beats of different ids may be interleaved
//   mem_w_*   write data, the line address is held for all 8 beats
//   mem_b_valid  one pulse per written line, in order, once later reads will see the new data
//
// Protocol, five L1/L2 channels
//   A  L1 -> L2  GetS or GetM. have=1 says the L1 holds the line in S (upgrade)
//   B  L2 -> L1  probe: invalidate, or downgrade to S
//   C  L1 -> L2  PutM (dirty eviction with data) or probe ack (with data if the line was M)
//   D  L2 -> L1  grant in S, E or M; an upgrade of a line that is still held carries no data
//   E  L1 -> L2  grant ack, sent after the L1 has used the line once, which guarantees progress
//   S and E lines are dropped silently, so the directory may list cores that no longer hold a line;
//   their probe ack then says so. The L2 always sinks channel C, and an L1 always answers probes while
//   it waits for a grant, which makes the protocol deadlock free. A transaction owns its L2 set from
//   acceptance to grant ack. Replacing an L2 line first invalidates its L1 copies.
//
// Timing: an L1 executes one operation at a time; a hit takes 3 clocks (array read, compare, execute).
// The A, C, probe, tag, grant and memory-read paths of the L2 each handle one transaction per clock.
// After reset the tag arrays are cleared, L2_SETS clocks for the L2 and L1_SETS for the L1s; req_ready
// is low until the L2 is done. Reset drops all cached data and all outstanding memory transfers, so the
// memory side must be reset with it.
//
// Event counters (stat_sel, stat_data one clock later): 0 L2 requests, 1 L2 hits, 2 L2 misses,
// 3 grants without data, 4 probes sent, 5 probe acks with data, 6 PutM, 7 lines written to memory.
//
// Memories: the cache tag and data arrays have clocked reads (block RAM). The per-core request FIFOs
// (4 x 69 bits) and the writeback buffer data (NWB x 512 bits) are small memories with asynchronous
// reads (distributed RAM).
//
// NC, L1_SETS, L1_WAYS, L2_SETS, L2_WAYS and NWB must be powers of two, at least 2. NM is at least 2.

// RAM with one write and one synchronous read port and a write enable per lane of L bits. The
// surrounding logic never reads an address in the clock in which it is written.
module cl2_ram #(
    parameter int W = 8,
    parameter int D = 16,
    parameter int L = W
) (
    input  logic                 clk,
    input  logic [W/L-1:0]       we,
    input  logic [$clog2(D)-1:0] waddr,
    input  logic [W-1:0]         wdata,
    input  logic                 re,
    input  logic [$clog2(D)-1:0] raddr,
    output logic [W-1:0]         rdata
);
    logic [W-1:0] mem [0:D-1];
    always_ff @(posedge clk) begin
        if (|we)
            for (int i = 0; i < W/L; i++)
                if (we[i]) mem[waddr][i*L +: L] <= wdata[i*L +: L];
        if (re) rdata <= mem[raddr];
    end
endmodule

// Least-recently-granted arbiter. The state holds one bit per pair i < j: 1 means i wins over j. A winner
// drops below everyone else, so a requester that keeps being passed over rises to the top and cannot
// starve.
module cl2_arb #(
    parameter int N = 4
) (
    input  logic         clk,
    input  logic         rst,
    input  logic [N-1:0] req,
    input  logic         adv,      // the grant is used in this clock
    output logic [N-1:0] gnt
);
    logic [N*(N-1)/2-1:0] order;   // pairs (0,1) (0,2) .. (0,N-1) (1,2) ..
    always_ff @(posedge clk)
        if (rst) order <= '1;
        else if (adv && (|req))
            for (int i = 0; i < N; i++)
                for (int j = 0; j < N; j++)
                    if (j > i) begin
                        if (gnt[i]) order[i*N - i*(i+1)/2 + j - i - 1] <= 1'b0;
                        else if (gnt[j]) order[i*N - i*(i+1)/2 + j - i - 1] <= 1'b1;
                    end
    for (genvar i = 0; i < N; i++) begin : row
        logic [N-1:0] beats;       // requesters that i wins over
        for (genvar j = 0; j < N; j++) begin : col
            if (j > i)      assign beats[j] = order[i*N - i*(i+1)/2 + j - i - 1];
            else if (j < i) assign beats[j] = ~order[j*N - j*(j+1)/2 + i - j - 1];
            else            assign beats[j] = 1'b1;
        end
        assign gnt[i] = req[i] & ~(|(req & ~beats));
    end
endmodule

// Tree pseudo-LRU. Each node bit points to the half to replace next.
module cl2_plru #(
    parameter int WAYS = 4
) (
    input  logic [WAYS-2:0]         tree,
    input  logic [$clog2(WAYS)-1:0] used,
    output logic [$clog2(WAYS)-1:0] victim,
    output logic [WAYS-2:0]         tree_next   // tree after a use of way `used`
);
    localparam int LV = $clog2(WAYS);
    always_comb begin
        int n;
        n = 0;
        victim = '0;
        for (int l = LV - 1; l >= 0; l--) begin
            victim[l] = tree[n];
            n = 2*n + 1 + (tree[n] ? 1 : 0);
        end
    end
    always_comb begin
        int n;
        n = 0;
        tree_next = tree;
        for (int l = LV - 1; l >= 0; l--) begin
            tree_next[n] = ~used[l];
            n = 2*n + 1 + (used[l] ? 1 : 0);
        end
    end
endmodule

// ------------------------------------------------------------------------------------------- L1 cache
module cl2_l1 #(
    parameter int SETS  = 64,
    parameter int WAYS  = 4,
    parameter int WI2   = 3,       // L2 way index bits
    parameter int MI    = 4        // L2 MSHR index bits
) (
    input  logic            clk,
    input  logic            rst,
    // core
    input  logic            q_valid,
    output logic            q_ready,
    input  logic [2:0]      q_op,
    input  logic [29:0]     q_addr,
    input  logic [31:0]     q_wdata,
    input  logic [3:0]      q_be,
    output logic            p_valid,
    input  logic            p_ready,
    output logic [31:0]     p_data,
    // A
    output logic            a_valid,
    input  logic            a_ready,
    output logic            a_getm,
    output logic            a_have,
    output logic [25:0]     a_line,
    // B
    input  logic            b_valid,
    output logic            b_ready,
    input  logic            b_inv,
    input  logic [MI-1:0]   b_id,
    input  logic [25:0]     b_line,
    // C
    output logic            c_valid,
    input  logic            c_ready,
    output logic            c_put,
    output logic            c_dat,
    output logic            c_kept,
    output logic [MI-1:0]   c_id,
    output logic [25:0]     c_line,
    output logic [WI2-1:0]  c_way,
    output logic [511:0]    c_data,
    // D
    input  logic            d_valid,
    output logic            d_ready,
    input  logic [1:0]      d_state,
    input  logic            d_has,
    input  logic [WI2-1:0]  d_way,
    input  logic [511:0]    d_data,
    // E
    output logic            e_ack
);
    localparam int SI = $clog2(SETS);
    localparam int WI = $clog2(WAYS);
    localparam int TI = 26 - SI;
    localparam int TW = 2 + WI2 + TI;              // {MESI state, L2 way, tag}
    localparam logic [1:0] ST_I = 2'd0, ST_S = 2'd1, ST_E = 2'd2, ST_M = 2'd3;

    typedef enum logic [2:0] {INIT, IDLE, CMP, EXEC, WAITG} state_t;
    state_t state;
    logic          is_probe;                       // CMP/EXEC work on the probe, not on the core request
    logic          miss;                           // a request to the L2 is outstanding
    logic          replay;                         // the grant is installed, run the core request again
    logic [SI-1:0] init_cnt;

    // probe register
    logic          pb_v, pb_inv;
    logic [MI-1:0] pb_id;
    logic [25:0]   pb_line;
    logic          pb_done;
    assign b_ready = ~pb_v;
    always_ff @(posedge clk)
        if (rst) pb_v <= 1'b0;
        else if (b_valid && b_ready) pb_v <= 1'b1;
        else if (pb_done) pb_v <= 1'b0;
    always_ff @(posedge clk)
        if (b_valid && b_ready) begin
            pb_inv <= b_inv; pb_id <= b_id; pb_line <= b_line;
        end

    wire  [25:0] q_line   = q_addr[29:4];
    wire         q_write  = q_op != 3'd0;
    wire         go_probe = pb_v && ((state == IDLE && !replay) || (state == WAITG && !d_valid));
    wire         go_core  = state == IDLE && !go_probe && q_valid;
    wire  [25:0] cur_line = is_probe ? pb_line : q_line;
    wire  [SI-1:0] cur_set = cur_line[SI-1:0];

    // arrays
    logic [SI-1:0]             rd_set;
    logic [WAYS-1:0]           tag_we, dat_we;
    logic [SI-1:0]             tag_wset;
    logic [TW-1:0]             tag_wd;
    logic [63:0]               dat_be;
    logic [511:0]              dat_wd;
    logic [WAYS-1:0][TW-1:0]   tag_q;
    logic [WAYS-1:0][511:0]    dat_q;
    logic                      plru_we;
    logic [WAYS-2:0]           plru_wd, plru_q, plru_r, plru_n;
    assign rd_set = go_probe ? pb_line[SI-1:0] : q_line[SI-1:0];
    wire   rd_en  = go_probe || go_core;

    for (genvar w = 0; w < WAYS; w++) begin : way
        cl2_ram #(.W(TW), .D(SETS)) u_tag (.clk(clk), .we(tag_we[w]), .waddr(tag_wset), .wdata(tag_wd),
            .re(rd_en), .raddr(rd_set), .rdata(tag_q[w]));
        cl2_ram #(.W(512), .D(SETS), .L(8)) u_dat (.clk(clk), .we(dat_be & {64{dat_we[w]}}),
            .waddr(cur_set), .wdata(dat_wd), .re(rd_en), .raddr(rd_set), .rdata(dat_q[w]));
    end
    cl2_ram #(.W(WAYS-1), .D(SETS)) u_plru (.clk(clk), .we(plru_we), .waddr(tag_wset), .wdata(plru_wd),
        .re(rd_en), .raddr(rd_set), .rdata(plru_q));

    // CMP: pick the hit way, or for a miss the victim way
    logic [WAYS-1:0] hit_v, inv_v;
    for (genvar w = 0; w < WAYS; w++) begin : cmp
        assign inv_v[w] = tag_q[w][TW-1 -: 2] == ST_I;
        assign hit_v[w] = !inv_v[w] && tag_q[w][TI-1:0] == cur_line[25:SI];
    end
    logic [WI-1:0]   hit_i, inv_i, lru_i, sel_i;
    logic [WI-1:0]   way_r;
    logic [WI-1:0]   miss_way;                     // way reserved for the outstanding request
    always_comb begin
        hit_i = '0; inv_i = '0;
        for (int w = WAYS - 1; w >= 0; w--) begin
            if (hit_v[w]) hit_i = hit_i | WI'(w);  // one hot
            if (inv_v[w]) inv_i = WI'(w);
        end
        sel_i = (|hit_v) ? hit_i : (|inv_v) ? inv_i : lru_i;
    end
    logic [WI-1:0]   unused_victim;
    logic [WAYS-2:0] unused_tree;
    cl2_plru #(.WAYS(WAYS)) u_vic (.tree(plru_q), .used('0), .victim(lru_i), .tree_next(unused_tree));
    cl2_plru #(.WAYS(WAYS)) u_use (.tree(plru_r), .used(way_r), .victim(unused_victim), .tree_next(plru_n));

    logic          hit;
    logic [TW-1:0] ent;                            // tag entry of the selected way
    logic [511:0]  line;                           // data of the selected way
    always_ff @(posedge clk)
        if (state == CMP) begin
            hit    <= |hit_v;
            way_r  <= sel_i;
            ent    <= tag_q[sel_i];
            line   <= dat_q[sel_i];
            plru_r <= plru_q;
        end
    wire [1:0] ent_st = ent[TW-1 -: 2];

    // EXEC
    wire exec_p   = state == EXEC && is_probe;
    wire exec_q   = state == EXEC && !is_probe;
    wire allowed  = hit && (!q_write || ent_st[1]);           // E or M for writes
    wire commit   = exec_q && allowed && (!p_valid || p_ready);
    wire upgrade  = exec_q && hit && !allowed;
    wire evict    = exec_q && !hit;
    wire evict_m  = evict && ent_st == ST_M;
    wire evict_ok = evict && (!evict_m || c_ready);
    wire install  = state == WAITG && d_valid;
    assign d_ready = state == WAITG;
    assign pb_done = exec_p && c_ready;
    assign q_ready = commit;

    // channel C is driven straight from the line register
    assign c_valid = exec_p || evict_m;
    assign c_put   = !is_probe;
    assign c_dat   = !is_probe || (hit && ent_st == ST_M);
    assign c_kept  = hit && !pb_inv;
    assign c_id    = pb_id;
    assign c_line  = {ent[TI-1:0], cur_set};
    assign c_way   = ent[TI +: WI2];
    assign c_data  = line;

    wire [31:0]  old_w = line[{q_addr[3:0], 5'd0} +: 32];
    logic [31:0] new_w;
    always_comb
        case (q_op)
            3'd2:    new_w = old_w + q_wdata;
            3'd3:    new_w = old_w & q_wdata;
            3'd4:    new_w = old_w | q_wdata;
            3'd5:    new_w = old_w ^ q_wdata;
            3'd6:    new_w = old_w > q_wdata ? old_w : q_wdata;
            3'd7:    new_w = old_w < q_wdata ? old_w : q_wdata;
            default: new_w = q_wdata;
        endcase

    always_comb begin
        tag_we   = '0;
        tag_wset = cur_set;
        tag_wd   = {ST_I, ent[TW-3:0]};
        dat_we   = '0;
        dat_wd   = d_data;
        dat_be   = '1;
        plru_we  = 1'b0;
        plru_wd  = plru_n;
        if (state == INIT) begin
            tag_we = '1; tag_wset = init_cnt; tag_wd = '0;
            plru_we = 1'b1; plru_wd = '0;
        end else if (pb_done) begin
            tag_we[way_r] = hit;
            if (!pb_inv) tag_wd = {ST_S, ent[TW-3:0]};
        end else if (evict_ok) begin
            tag_we[way_r] = 1'b1;
        end else if (commit) begin
            tag_we[way_r] = q_write;
            tag_wd = {ST_M, ent[TW-3:0]};
            dat_we[way_r] = q_write;
            dat_wd = {16{new_w}};
            dat_be = '0;
            dat_be[{q_addr[3:0], 2'd0} +: 4] = q_op == 3'd1 ? q_be : 4'hF;
            plru_we = 1'b1;
        end else if (install) begin
            tag_we[miss_way] = 1'b1;
            tag_wd = {d_state, d_way, q_line[25:SI]};
            dat_we[miss_way] = d_has;
        end
    end


    always_ff @(posedge clk) begin
        e_ack <= commit && replay;
        case (state)
            INIT: begin
                init_cnt <= init_cnt + 1'b1;
                if (init_cnt == SI'(SETS - 1)) state <= IDLE;
            end
            IDLE:
                if (rd_en) begin
                    state <= CMP; is_probe <= go_probe;
                end
            CMP: state <= EXEC;
            EXEC:
                if (is_probe) begin
                    if (c_ready) begin
                        state <= miss ? WAITG : IDLE;
                        is_probe <= 1'b0;
                    end
                end else if (commit) begin
                    state <= IDLE; replay <= 1'b0;
                end else if (upgrade || evict_ok) begin
                    state <= WAITG; miss <= 1'b1; miss_way <= way_r;
                    a_valid <= 1'b1; a_have <= upgrade;
                end
            WAITG:
                if (d_valid) begin
                    state <= IDLE; miss <= 1'b0; replay <= 1'b1;
                end else if (pb_v) begin
                    state <= CMP; is_probe <= 1'b1;
                end
            default: state <= INIT;
        endcase
        if (a_valid && a_ready) a_valid <= 1'b0;
        if (rst) begin
            state <= INIT; init_cnt <= '0; is_probe <= 1'b0; miss <= 1'b0; replay <= 1'b0;
            a_valid <= 1'b0; e_ack <= 1'b0;
        end
    end
    assign a_getm = q_write;
    assign a_line = q_line;

    always_ff @(posedge clk)
        if (rst) p_valid <= 1'b0;
        else if (commit) p_valid <= 1'b1;
        else if (p_ready) p_valid <= 1'b0;
    always_ff @(posedge clk) if (commit) p_data <= old_w;
endmodule

// --------------------------------------------------------------------------------- L2 cache, directory
module cl2_l2 #(
    parameter int NC   = 16,
    parameter int SETS = 1024,
    parameter int WAYS = 8,
    parameter int NM   = 16,
    parameter int NWB  = 4,
    parameter int WI   = 3,
    parameter int MI   = 4
) (
    input  logic                    clk,
    input  logic                    rst,
    output logic                    ready,          // tag initialisation finished
    // A
    input  logic [NC-1:0]           a_valid,
    output logic [NC-1:0]           a_ready,
    input  logic [NC-1:0]           a_getm,
    input  logic [NC-1:0]           a_have,
    input  logic [NC-1:0][25:0]     a_line,
    // B
    output logic [NC-1:0]           b_valid,
    input  logic [NC-1:0]           b_ready,
    output logic                    b_inv,
    output logic [MI-1:0]           b_id,
    output logic [25:0]             b_line,
    // C
    input  logic [NC-1:0]           c_valid,
    output logic [NC-1:0]           c_ready,
    input  logic [NC-1:0]           c_put,
    input  logic [NC-1:0]           c_dat,
    input  logic [NC-1:0]           c_kept,
    input  logic [NC-1:0][MI-1:0]   c_id,
    input  logic [NC-1:0][25:0]     c_line,
    input  logic [NC-1:0][WI-1:0]   c_way,
    input  logic [NC-1:0][511:0]    c_data,
    // D
    output logic [NC-1:0]           d_valid,
    input  logic [NC-1:0]           d_ready,
    output logic [1:0]              d_state,
    output logic                    d_has,
    output logic [WI-1:0]           d_way,
    output logic [511:0]            d_data,
    // E
    input  logic [NC-1:0]           e_ack,
    // memory
    output logic                    mem_ar_valid,
    input  logic                    mem_ar_ready,
    output logic [25:0]             mem_ar_line,
    output logic [MI-1:0]           mem_ar_id,
    input  logic                    mem_r_valid,
    output logic                    mem_r_ready,
    input  logic [MI-1:0]           mem_r_id,
    input  logic [63:0]             mem_r_data,
    output logic                    mem_w_valid,
    input  logic                    mem_w_ready,
    output logic [25:0]             mem_w_line,
    output logic [63:0]             mem_w_data,
    output logic                    mem_w_last,
    input  logic                    mem_b_valid,
    // counters
    input  logic [2:0]              stat_sel,
    output logic [31:0]             stat_data
);
    localparam int SI = $clog2(SETS);
    localparam int CI = $clog2(NC);
    localparam int QI = $clog2(NWB);
    localparam int TI = 26 - SI;
    localparam int EW = 3 + NC + TI;               // {valid, dirty, exclusive, sharers, tag}
    localparam logic [1:0] ST_S = 2'd1, ST_E = 2'd2, ST_M = 2'd3;

    // ------------------------------------------------------------------ MSHRs
    typedef enum logic [3:0] {
        M_FREE,     // unused
        M_LOOK,     // waits for the tag read port
        M_TAG,      // lookup in the pipeline
        M_PROBE,    // sends probes and collects acks
        M_EVICT,    // moves the dirty victim to the writeback buffer
        M_READ,     // requests the line from memory
        M_FILL,     // receives the line
        M_DIR,      // writes the directory entry
        M_GRANT,    // reads the line and sends the grant
        M_ACK       // waits for the grant ack
    } mstate_t;
    mstate_t [NM-1:0]          m_st;
    logic    [NM-1:0][NC-1:0]  m_req;              // requesting core, one hot
    logic    [NM-1:0]          m_getm, m_have;
    logic    [NM-1:0][SI-1:0]  m_set;
    logic    [NM-1:0][TI-1:0]  m_tag;
    logic    [NM-1:0]          m_hit, m_dirty, m_nodata;
    logic    [NM-1:0][WI-1:0]  m_way;
    logic    [NM-1:0][TI-1:0]  m_vtag;             // tag of the line in the way: the hit line or the victim
    logic    [NM-1:0][NC-1:0]  m_shr;              // cores that may hold that line
    logic    [NM-1:0][NC-1:0]  m_send, m_wait;     // probes to send, acks to collect
    logic    [NM-1:0][2:0]     m_beat;

    // ------------------------------------------------------------------ initialisation
    logic [SI:0] init_cnt;
    assign ready = init_cnt[SI];
    always_ff @(posedge clk)
        if (rst) init_cnt <= '0;
        else if (!ready) init_cnt <= init_cnt + 1'b1;

    // ------------------------------------------------------------------ channel A: accept a request
    logic [NM-1:0] m_free, alloc;
    logic [NC-1:0] a_elig, a_gnt;
    logic [25:0]   an_line;
    logic          an_getm, an_have;
    logic [NC-1:0] a_busy;                         // the set belongs to an active MSHR
    for (genvar c = 0; c < NC; c++) begin : conflict
        logic [NM-1:0] same;
        for (genvar m = 0; m < NM; m++) begin : with_mshr
            assign same[m] = m_st[m] != M_FREE && m_set[m] == a_line[c][SI-1:0];
        end
        assign a_busy[c] = |same;
    end
    always_comb begin
        for (int m = 0; m < NM; m++) m_free[m] = m_st[m] == M_FREE;
        for (int c = 0; c < NC; c++) a_elig[c] = a_valid[c] && !a_busy[c] && ready && (|m_free);
    end
    cl2_arb #(.N(NC)) u_arb_a (.clk(clk), .rst(rst), .req(a_elig), .adv(1'b1), .gnt(a_gnt));
    assign a_ready = a_gnt;
    assign alloc   = (|a_gnt) ? (m_free & (~m_free + 1'b1)) : '0;
    always_comb begin
        an_line = '0; an_getm = 1'b0; an_have = 1'b0;
        for (int c = 0; c < NC; c++)
            if (a_gnt[c]) begin
                an_line |= a_line[c]; an_getm |= a_getm[c]; an_have |= a_have[c];
            end
    end

    // ------------------------------------------------------------------ channel C: one message per clock
    logic          cq_v, cq_put, cq_dat, cq_kept, cq_go, cq_block;
    logic [NC-1:0] cq_core, c_gnt;
    logic [MI-1:0] cq_id;
    logic [25:0]   cq_line;
    logic [WI-1:0] cq_way;
    logic [511:0]  cq_data;
    logic          cn_put, cn_dat, cn_kept;
    logic [MI-1:0] cn_id;
    logic [25:0]   cn_line;
    logic [WI-1:0] cn_way;
    logic [511:0]  cn_data;
    wire           cq_load = !cq_v || cq_go;
    cl2_arb #(.N(NC)) u_arb_c (.clk(clk), .rst(rst), .req(c_valid), .adv(cq_load), .gnt(c_gnt));
    assign c_ready = c_gnt & {NC{cq_load}};
    always_comb begin
        cn_put = 1'b0; cn_dat = 1'b0; cn_kept = 1'b0; cn_id = '0; cn_line = '0; cn_way = '0; cn_data = '0;
        for (int c = 0; c < NC; c++)
            if (c_gnt[c]) begin
                cn_put |= c_put[c]; cn_dat |= c_dat[c]; cn_kept |= c_kept[c]; cn_id |= c_id[c];
                cn_line |= c_line[c]; cn_way |= c_way[c]; cn_data |= c_data[c];
            end
    end
    always_ff @(posedge clk)
        if (rst) cq_v <= 1'b0;
        else if (cq_load) cq_v <= |c_valid;
    always_ff @(posedge clk)
        if (cq_load) begin
            cq_core <= c_gnt; cq_put <= cn_put; cq_dat <= cn_dat; cq_kept <= cn_kept; cq_id <= cn_id;
            cq_line <= cn_line; cq_way <= cn_way; cq_data <= cn_data;
        end
    wire [SI-1:0] cq_set = cq_line[SI-1:0];
    wire          put_go = cq_go && cq_put;
    wire          ack_go = cq_go && !cq_put;

    // ------------------------------------------------------------------ tag pipeline
    // A PutM and a lookup of the same set are ordered: a lookup is not issued while the PutM is in the
    // channel C register, and a PutM waits until a lookup in progress has reached its MSHR.
    logic [NM-1:0]           t_req, t_gnt;
    logic                    t1_v, t2_v, t2_hit;
    logic [NM-1:0]           t1_m, t2_m;
    logic [SI-1:0]           t0_set, t1_set, t2_set;
    logic [TI-1:0]           t0_tag, t1_tag;
    logic [WI-1:0]           t2_way;
    logic [EW-1:0]           t2_ent;
    logic [WAYS-1:0][EW-1:0] tq;
    logic [WAYS-1:0]         tw_we;
    logic [SI-1:0]           tw_set;
    logic [EW-1:0]           tw_ent;
    logic [WAYS-2:0]         plru_q, t2_plru, plru_n;
    always_comb
        for (int m = 0; m < NM; m++)
            t_req[m] = m_st[m] == M_LOOK && !(cq_v && cq_put && cq_set == m_set[m]);
    cl2_arb #(.N(NM)) u_arb_t (.clk(clk), .rst(rst), .req(t_req), .adv(1'b1), .gnt(t_gnt));
    always_comb begin
        t0_set = '0; t0_tag = '0;
        for (int m = 0; m < NM; m++)
            if (t_gnt[m]) begin t0_set |= m_set[m]; t0_tag |= m_tag[m]; end
    end
    for (genvar w = 0; w < WAYS; w++) begin : way
        cl2_ram #(.W(EW), .D(SETS)) u_tag (.clk(clk), .we(tw_we[w]), .waddr(tw_set), .wdata(tw_ent),
            .re(|t_gnt), .raddr(t0_set), .rdata(tq[w]));
    end
    cl2_ram #(.W(WAYS-1), .D(SETS)) u_plru (.clk(clk), .we(t2_v || !ready),
        .waddr(ready ? t2_set : init_cnt[SI-1:0]), .wdata(ready ? plru_n : '0),
        .re(|t_gnt), .raddr(t0_set), .rdata(plru_q));

    logic [WAYS-1:0] th, tv;
    for (genvar w = 0; w < WAYS; w++) begin : cmp
        assign tv[w] = tq[w][EW-1];
        assign th[w] = tv[w] && tq[w][TI-1:0] == t1_tag;
    end
    logic [WI-1:0]   th_i, ti_i, tl_i, ts_i;
    logic            t_inv;
    logic [WAYS-2:0] unused_tree;
    logic [WI-1:0]   unused_victim;
    always_comb begin
        th_i = '0; ti_i = '0; t_inv = 1'b0;
        for (int w = WAYS - 1; w >= 0; w--) begin
            if (th[w]) th_i |= WI'(w);
            if (!tv[w]) begin ti_i = WI'(w); t_inv = 1'b1; end
        end
        ts_i = (|th) ? th_i : t_inv ? ti_i : tl_i;
    end
    cl2_plru #(.WAYS(WAYS)) u_vic (.tree(plru_q), .used('0), .victim(tl_i), .tree_next(unused_tree));
    cl2_plru #(.WAYS(WAYS)) u_use (.tree(t2_plru), .used(t2_way), .victim(unused_victim), .tree_next(plru_n));
    always_ff @(posedge clk)
        if (rst) begin
            t1_v <= 1'b0; t2_v <= 1'b0;
        end else begin
            t1_v <= |t_gnt; t2_v <= t1_v;
        end
    always_ff @(posedge clk) begin
        t1_m <= t_gnt; t1_set <= t0_set; t1_tag <= t0_tag;
        t2_m <= t1_m;  t2_set <= t1_set; t2_hit <= |th; t2_way <= ts_i; t2_ent <= tq[ts_i];
        t2_plru <= plru_q;
    end
    wire          t2_valid = t2_ent[EW-1];
    wire          t2_dirty = t2_ent[EW-2];
    wire          t2_excl  = t2_ent[EW-3];
    wire [NC-1:0] t2_shr   = t2_ent[TI +: NC];
    assign cq_block = cq_put && ((t1_v && t1_set == cq_set) || (t2_v && t2_set == cq_set));
    assign cq_go    = cq_v && !cq_block;

    // ------------------------------------------------------------------ directory write
    logic [NM-1:0] w_req, w_gnt;
    logic [SI-1:0] wn_set;
    logic [WI-1:0] wn_way;
    logic [EW-1:0] wn_ent;
    logic [NM-1:0][NC-1:0] m_oth;                  // cores other than the requester that keep the line
    always_comb
        for (int m = 0; m < NM; m++) begin
            w_req[m] = m_st[m] == M_DIR;
            m_oth[m] = m_getm[m] ? '0 : m_shr[m] & ~m_req[m];
        end
    cl2_arb #(.N(NM)) u_arb_w (.clk(clk), .rst(rst), .req(w_req), .adv(!put_go), .gnt(w_gnt));
    always_comb begin
        wn_set = '0; wn_way = '0; wn_ent = '0;
        for (int m = 0; m < NM; m++)
            if (w_gnt[m]) begin
                wn_set |= m_set[m]; wn_way |= m_way[m];
                wn_ent |= {1'b1, m_dirty[m], ~(|m_oth[m]), m_oth[m] | m_req[m], m_tag[m]};
            end
        tw_we = '0;
        if (!ready) begin
            tw_we = '1; tw_set = init_cnt[SI-1:0]; tw_ent = '0;
        end else if (put_go) begin
            // only an owner writes back, so nobody holds the line afterwards
            tw_we[cq_way] = 1'b1; tw_set = cq_set;
            tw_ent = {1'b1, 1'b1, 1'b0, {NC{1'b0}}, cq_line[25:SI]};
        end else begin
            tw_we[wn_way] = |w_gnt; tw_set = wn_set; tw_ent = wn_ent;
        end
    end

    // ------------------------------------------------------------------ channel B: probes
    logic [NM-1:0] p_req, p_gnt;
    logic [NC-1:0] p_mask;
    always_comb
        for (int m = 0; m < NM; m++) p_req[m] = m_st[m] == M_PROBE && (|(m_send[m] & b_ready));
    always_comb begin
        p_mask = '0; b_inv = 1'b0; b_id = '0; b_line = '0;
        for (int m = 0; m < NM; m++)
            if (p_gnt[m]) begin
                p_mask |= m_send[m]; b_id |= MI'(m);
                b_inv  |= !m_hit[m] || m_getm[m];
                b_line |= {m_vtag[m], m_set[m]};
            end
    end
    cl2_arb #(.N(NM)) u_arb_p (.clk(clk), .rst(rst), .req(p_req), .adv(1'b1), .gnt(p_gnt));
    assign b_valid = p_mask & b_ready;

    // ------------------------------------------------------------------ data array
    // 8 banks of 64 bits, addressed by {set, way}. Written by channel C (whole line) and by memory
    // beats (one bank); read for grants and for victims.
    logic [NM-1:0]    g_req, g_gnt, g_ev;
    logic             g_go, g_isev, g_rd, wb_room;
    logic [SI-1:0]    g_set;
    logic [WI-1:0]    g_way;
    logic [TI-1:0]    g_vtag;
    logic [NC-1:0]    g_core;
    logic [1:0]       g_state;
    logic [7:0]       da_we;
    logic [SI+WI-1:0] da_waddr;
    logic [511:0]     da_wd, da_q;
    logic [NC-1:0]    dq_core;
    wire              d_stall = |(d_valid & ~d_ready);
    always_comb
        for (int m = 0; m < NM; m++) begin
            g_ev[m]  = m_st[m] == M_EVICT;
            g_req[m] = !d_stall && (m_st[m] == M_GRANT || (g_ev[m] && wb_room));
        end
    always_comb begin
        g_set = '0; g_way = '0; g_vtag = '0; g_core = '0; g_state = '0; g_isev = 1'b0; g_rd = 1'b0;
        for (int m = 0; m < NM; m++)
            if (g_gnt[m]) begin
                g_set |= m_set[m]; g_way |= m_way[m]; g_vtag |= m_vtag[m]; g_core |= m_req[m];
                g_isev |= g_ev[m];
                g_rd   |= g_ev[m] || !m_nodata[m];
                g_state |= m_getm[m] ? ST_M : (|m_oth[m]) ? ST_S : ST_E;
            end
    end
    cl2_arb #(.N(NM)) u_arb_g (.clk(clk), .rst(rst), .req(g_req), .adv(1'b1), .gnt(g_gnt));
    assign g_go = |g_gnt;
    cl2_ram #(.W(512), .D(SETS*WAYS), .L(64)) u_data (.clk(clk), .we(da_we), .waddr(da_waddr), .wdata(da_wd),
        .re(g_rd), .raddr({g_set, g_way}), .rdata(da_q));
    always_ff @(posedge clk)
        if (rst) d_valid <= '0;
        else if (!d_stall) d_valid <= (g_go && !g_isev) ? g_core : '0;
    always_ff @(posedge clk)
        if (!d_stall) begin
            d_state <= g_state; d_way <= g_way; d_has <= g_rd;
        end
    assign d_data = da_q;

    // memory read data register
    logic          rq_v, rq_go;
    logic [MI-1:0] rq_id;
    logic [63:0]   rq_data;
    logic [SI-1:0] rq_set, ack_set;
    logic [WI-1:0] rq_way, ack_way;
    logic [2:0]    rq_beat;
    wire           c_wr = cq_go && cq_dat;
    assign rq_go       = rq_v && !c_wr;
    assign mem_r_ready = !rq_v || rq_go;
    always_ff @(posedge clk)
        if (rst) rq_v <= 1'b0;
        else if (mem_r_ready) rq_v <= mem_r_valid;
    always_ff @(posedge clk)
        if (mem_r_ready) begin rq_id <= mem_r_id; rq_data <= mem_r_data; end
    assign rq_set = m_set[rq_id];
    assign rq_way = m_way[rq_id];
    assign rq_beat = m_beat[rq_id];
    assign ack_set = m_set[cq_id];
    assign ack_way = m_way[cq_id];
    always_comb begin
        da_we = '0;
        if (c_wr) begin
            da_we = '1; da_wd = cq_data;
            da_waddr = cq_put ? {cq_set, cq_way} : {ack_set, ack_way};
        end else begin
            da_we[rq_beat] = rq_v; da_wd = {8{rq_data}};
            da_waddr = {rq_set, rq_way};
        end
    end

    // ------------------------------------------------------------------ writeback buffer
    // An entry lives from the victim read until the memory acknowledges the write. As long as it does,
    // a new read of the same line is held back.
    logic [NWB-1:0]       wb_v, wb_full;           // allocated; data present and not yet sent
    logic [NWB-1:0][25:0] wb_line;
    logic [511:0]         wb_mem [0:NWB-1];
    logic [QI-1:0]        wb_in, wb_out, wb_ackp, ev_slot;
    logic                 ev_q;
    logic [2:0]           wb_beat;
    logic [511:0]         wb_rd;
    wire                  wb_sent = mem_w_valid && mem_w_ready && mem_w_last;
    assign wb_room     = !wb_v[wb_in];
    assign wb_rd       = wb_mem[wb_out];
    assign mem_w_valid = wb_full[wb_out];
    assign mem_w_line  = wb_line[wb_out];
    assign mem_w_data  = wb_rd[{wb_beat, 6'd0} +: 64];
    assign mem_w_last  = wb_beat == 3'd7;
    always_ff @(posedge clk) if (ev_q) wb_mem[ev_slot] <= da_q;
    always_ff @(posedge clk) begin
        ev_q <= g_go && g_isev;
        ev_slot <= wb_in;
        if (g_go && g_isev) begin
            wb_v[wb_in] <= 1'b1; wb_line[wb_in] <= {g_vtag, g_set}; wb_in <= wb_in + 1'b1;
        end
        if (ev_q) wb_full[ev_slot] <= 1'b1;
        if (mem_w_valid && mem_w_ready) wb_beat <= wb_beat + 1'b1;
        if (wb_sent) begin wb_full[wb_out] <= 1'b0; wb_out <= wb_out + 1'b1; end
        if (mem_b_valid) begin wb_v[wb_ackp] <= 1'b0; wb_ackp <= wb_ackp + 1'b1; end
        if (rst) begin
            ev_q <= 1'b0; wb_v <= '0; wb_full <= '0; wb_in <= '0; wb_out <= '0; wb_ackp <= '0; wb_beat <= '0;
        end
    end

    // ------------------------------------------------------------------ memory read requests
    logic [NM-1:0] r_req, r_gnt;
    logic [25:0]   rn_line;
    logic [MI-1:0] rn_id;
    wire           ar_load = !mem_ar_valid || mem_ar_ready;
    always_comb begin
        rn_line = '0; rn_id = '0;
        for (int m = 0; m < NM; m++)
            if (r_gnt[m]) begin rn_line |= {m_tag[m], m_set[m]}; rn_id |= MI'(m); end
    end
    for (genvar m = 0; m < NM; m++) begin : rdreq
        logic [NWB-1:0] pending;                   // the line is still being written back
        for (genvar k = 0; k < NWB; k++) begin : with_wb
            assign pending[k] = wb_v[k] && wb_line[k] == {m_tag[m], m_set[m]};
        end
        assign r_req[m] = m_st[m] == M_READ && !(|pending);
    end
    cl2_arb #(.N(NM)) u_arb_r (.clk(clk), .rst(rst), .req(r_req), .adv(ar_load), .gnt(r_gnt));
    always_ff @(posedge clk)
        if (rst) mem_ar_valid <= 1'b0;
        else if (ar_load) mem_ar_valid <= |r_req;
    always_ff @(posedge clk)
        if (ar_load) begin mem_ar_line <= rn_line; mem_ar_id <= rn_id; end

    // ------------------------------------------------------------------ MSHR state machines
    for (genvar m = 0; m < NM; m++) begin : mshr
        // probes needed after the lookup: a hit probes the other holders if they are in the way, a miss
        // probes all holders of the victim
        logic [NC-1:0] need;
        always_comb
            if (!t2_hit)        need = t2_valid ? t2_shr : '0;
            else if (m_getm[m]) need = t2_shr & ~m_req[m];
            else                need = t2_excl ? t2_shr & ~m_req[m] : '0;
        wire put_here = put_go && m_st[m] == M_PROBE && m_set[m] == cq_set && m_way[m] == cq_way;
        wire ack_here = ack_go && cq_id == MI'(m);
        always_ff @(posedge clk) begin
            case (m_st[m])
                M_FREE:
                    if (alloc[m]) begin
                        m_st[m] <= M_LOOK;
                        m_req[m] <= a_gnt; m_getm[m] <= an_getm; m_have[m] <= an_have;
                        m_set[m] <= an_line[SI-1:0]; m_tag[m] <= an_line[25:SI];
                    end
                M_LOOK: if (t_gnt[m]) m_st[m] <= M_TAG;
                M_TAG:
                    if (t2_v && t2_m[m]) begin
                        m_hit[m] <= t2_hit; m_way[m] <= t2_way; m_vtag[m] <= t2_ent[TI-1:0];
                        m_dirty[m] <= t2_valid && t2_dirty;
                        m_shr[m] <= t2_valid ? t2_shr : '0;
                        m_nodata[m] <= t2_hit && m_getm[m] && m_have[m] && (|(t2_shr & m_req[m]));
                        m_send[m] <= need; m_wait[m] <= need;
                        m_st[m] <= M_PROBE;
                    end
                M_PROBE: begin
                    if (p_gnt[m]) m_send[m] <= m_send[m] & ~b_ready;
                    if (put_here) m_dirty[m] <= 1'b1;
                    if (ack_here) begin
                        m_wait[m] <= m_wait[m] & ~cq_core;
                        if (cq_dat) m_dirty[m] <= 1'b1;
                        if (!cq_kept) m_shr[m] <= m_shr[m] & ~cq_core;
                    end
                    if (m_wait[m] == '0) m_st[m] <= m_hit[m] ? M_DIR : m_dirty[m] ? M_EVICT : M_READ;
                end
                M_EVICT: if (g_gnt[m]) m_st[m] <= M_READ;
                M_READ: begin
                    m_beat[m] <= '0; m_dirty[m] <= 1'b0; m_shr[m] <= '0;
                    if (r_gnt[m] && ar_load) m_st[m] <= M_FILL;
                end
                M_FILL:
                    if (rq_go && rq_id == MI'(m)) begin
                        m_beat[m] <= m_beat[m] + 1'b1;
                        if (m_beat[m] == 3'd7) m_st[m] <= M_DIR;
                    end
                M_DIR: if (w_gnt[m] && !put_go) m_st[m] <= M_GRANT;
                M_GRANT: if (g_gnt[m]) m_st[m] <= M_ACK;
                M_ACK: if (|(e_ack & m_req[m])) m_st[m] <= M_FREE;
                default: m_st[m] <= M_FREE;
            endcase
            if (rst) m_st[m] <= M_FREE;
        end
    end

    // ------------------------------------------------------------------ event counters
    logic [7:0][31:0] stat;
    logic [CI:0]      n_probe, n_probe_q;
    logic [7:0]       ev;
    always_comb begin
        n_probe = '0;
        for (int c = 0; c < NC; c++) n_probe += (CI+1)'(b_valid[c]);
    end
    always_ff @(posedge clk) begin
        n_probe_q <= n_probe;
        ev <= {wb_sent, put_go, ack_go && cq_dat, 1'b0, g_go && !g_isev && !g_rd,
               t2_v && !t2_hit, t2_v && t2_hit, |a_gnt};
        for (int k = 0; k < 8; k++)
            stat[k] <= stat[k] + (k == 4 ? 32'(n_probe_q) : 32'(ev[k]));
        stat_data <= stat[stat_sel];
        if (rst) begin stat <= '0; ev <= '0; n_probe_q <= '0; end
    end
endmodule

// ------------------------------------------------------------------------------------------------ top
module coherent_l2 #(
    parameter int NC      = 16,    // cores with a private L1 each
    parameter int L1_SETS = 64,    // 16 KB per L1
    parameter int L1_WAYS = 4,
    parameter int L2_SETS = 1024,  // 512 KB
    parameter int L2_WAYS = 8,
    parameter int NM      = 16,    // L2 MSHRs
    parameter int NWB     = 4      // writeback buffer entries
) (
    input  logic                  clk,
    input  logic                  rst,          // synchronous, active high
    input  logic                  req_valid,
    output logic                  req_ready,
    input  logic [$clog2(NC)-1:0] req_core,
    input  logic [2:0]            req_op,
    input  logic [29:0]           req_addr,
    input  logic [31:0]           req_wdata,
    input  logic [3:0]            req_be,
    output logic                  resp_valid,
    input  logic                  resp_ready,
    output logic [$clog2(NC)-1:0] resp_core,
    output logic [31:0]           resp_data,
    output logic                  mem_ar_valid,
    input  logic                  mem_ar_ready,
    output logic [25:0]           mem_ar_line,
    output logic [$clog2(NM)-1:0] mem_ar_id,
    input  logic                  mem_r_valid,
    output logic                  mem_r_ready,
    input  logic [$clog2(NM)-1:0] mem_r_id,
    input  logic [63:0]           mem_r_data,
    output logic                  mem_w_valid,
    input  logic                  mem_w_ready,
    output logic [25:0]           mem_w_line,
    output logic [63:0]           mem_w_data,
    output logic                  mem_w_last,
    input  logic                  mem_b_valid,
    input  logic [2:0]            stat_sel,
    output logic [31:0]           stat_data
);
    localparam int CI  = $clog2(NC);
    localparam int WI2 = $clog2(L2_WAYS);
    localparam int MI  = $clog2(NM);

    logic [NC-1:0]          a_valid, a_ready, a_getm, a_have, b_valid, b_ready;
    logic [NC-1:0]          c_valid, c_ready, c_put, c_dat, c_kept, d_valid, d_ready, e_ack;
    logic [NC-1:0][25:0]    a_line, c_line;
    logic [NC-1:0][MI-1:0]  c_id;
    logic [NC-1:0][WI2-1:0] c_way;
    logic [NC-1:0][511:0]   c_data;
    logic                   b_inv, d_has, l2_ready;
    logic [MI-1:0]          b_id;
    logic [25:0]            b_line;
    logic [1:0]             d_state;
    logic [WI2-1:0]         d_way;
    logic [511:0]           d_data;
    logic [NC-1:0]          f_full, p_valid, p_gnt;
    logic [NC-1:0][31:0]    p_data;
    logic                   p_load;

    assign req_ready = l2_ready && !f_full[req_core];

    for (genvar c = 0; c < NC; c++) begin : core
        // request FIFO, 4 entries
        logic [68:0] fifo [0:3];
        logic [68:0] head;
        logic [2:0]  wp, rp;
        logic        q_ready;
        wire         push = req_valid && req_ready && req_core == CI'(c);
        assign f_full[c] = (wp ^ rp) == 3'b100;
        assign head = fifo[rp[1:0]];
        always_ff @(posedge clk) if (push) fifo[wp[1:0]] <= {req_op, req_addr, req_wdata, req_be};
        always_ff @(posedge clk)
            if (rst) begin
                wp <= '0; rp <= '0;
            end else begin
                if (push) wp <= wp + 1'b1;
                if (q_ready) rp <= rp + 1'b1;
            end
        cl2_l1 #(.SETS(L1_SETS), .WAYS(L1_WAYS), .WI2(WI2), .MI(MI)) u_l1 (
            .clk(clk), .rst(rst),
            .q_valid(wp != rp), .q_ready(q_ready), .q_op(head[68:66]), .q_addr(head[65:36]),
            .q_wdata(head[35:4]), .q_be(head[3:0]),
            .p_valid(p_valid[c]), .p_ready(p_gnt[c] && p_load), .p_data(p_data[c]),
            .a_valid(a_valid[c]), .a_ready(a_ready[c]), .a_getm(a_getm[c]), .a_have(a_have[c]), .a_line(a_line[c]),
            .b_valid(b_valid[c]), .b_ready(b_ready[c]), .b_inv(b_inv), .b_id(b_id), .b_line(b_line),
            .c_valid(c_valid[c]), .c_ready(c_ready[c]), .c_put(c_put[c]), .c_dat(c_dat[c]), .c_kept(c_kept[c]),
            .c_id(c_id[c]), .c_line(c_line[c]), .c_way(c_way[c]), .c_data(c_data[c]),
            .d_valid(d_valid[c]), .d_ready(d_ready[c]), .d_state(d_state), .d_has(d_has), .d_way(d_way), .d_data(d_data),
            .e_ack(e_ack[c]));
    end

    cl2_l2 #(.NC(NC), .SETS(L2_SETS), .WAYS(L2_WAYS), .NM(NM), .NWB(NWB), .WI(WI2), .MI(MI)) u_l2 (
        .clk(clk), .rst(rst), .ready(l2_ready),
        .a_valid(a_valid), .a_ready(a_ready), .a_getm(a_getm), .a_have(a_have), .a_line(a_line),
        .b_valid(b_valid), .b_ready(b_ready), .b_inv(b_inv), .b_id(b_id), .b_line(b_line),
        .c_valid(c_valid), .c_ready(c_ready), .c_put(c_put), .c_dat(c_dat), .c_kept(c_kept),
        .c_id(c_id), .c_line(c_line), .c_way(c_way), .c_data(c_data),
        .d_valid(d_valid), .d_ready(d_ready), .d_state(d_state), .d_has(d_has), .d_way(d_way), .d_data(d_data),
        .e_ack(e_ack),
        .mem_ar_valid(mem_ar_valid), .mem_ar_ready(mem_ar_ready), .mem_ar_line(mem_ar_line), .mem_ar_id(mem_ar_id),
        .mem_r_valid(mem_r_valid), .mem_r_ready(mem_r_ready), .mem_r_id(mem_r_id), .mem_r_data(mem_r_data),
        .mem_w_valid(mem_w_valid), .mem_w_ready(mem_w_ready), .mem_w_line(mem_w_line), .mem_w_data(mem_w_data),
        .mem_w_last(mem_w_last), .mem_b_valid(mem_b_valid),
        .stat_sel(stat_sel), .stat_data(stat_data));

    // response port
    logic [31:0]   pn_data;
    logic [CI-1:0] pn_core;
    assign p_load = !resp_valid || resp_ready;
    cl2_arb #(.N(NC)) u_arb_resp (.clk(clk), .rst(rst), .req(p_valid), .adv(p_load), .gnt(p_gnt));
    always_comb begin
        pn_data = '0; pn_core = '0;
        for (int c = 0; c < NC; c++)
            if (p_gnt[c]) begin pn_data |= p_data[c]; pn_core |= CI'(c); end
    end
    always_ff @(posedge clk)
        if (rst) resp_valid <= 1'b0;
        else if (p_load) resp_valid <= |p_valid;
    always_ff @(posedge clk)
        if (p_load) begin resp_data <= pn_data; resp_core <= pn_core; end
endmodule
