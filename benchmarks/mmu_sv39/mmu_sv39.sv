// mmu_sv39: RISC-V Sv39 memory management unit with a fetch port and a data port.
//
//   fetch -> ITLB (IE entries) --+                      +-> page-table walker -> memory port
//                                +-> 4-way L2 TLB (RAM) -+   with two page-walk caches
//   data  -> DTLB (DE entries) --+
//
// L1 TLBs     fully associative, pages of 4 KB, 2 MB and 1 GB, tree pseudo-LRU replacement.
// L2 TLB      4 ways of 2^L2_AW sets, 4 KB pages only, shared by both ports; a free way first, then
//             a pseudo-random one.
// Walk caches CP1 pointers to last-level tables and CP2 pointers to second-level tables.
// Translation follows the three-level walk of the privileged architecture: canonical addresses,
//   V, R/W/X and U with SUM and MXR, misaligned superpages, reserved encodings and bits (PTE bits
//   63..54, and D, A, U of a pointer), access faults of the walk. A and D are not written by hardware:
//   an access with A = 0, or a store with D = 0, raises a page fault (Svade).
// A page fault is never decided from a cached leaf: if a cached entry does not allow the access, the
//   entry in memory is read again and replaces it. Rights that software adds to a PTE without
//   changing its PPN therefore take effect without SFENCE.VMA.
// The G bit of a pointer is ignored: pages below it are global only if their own PTE says so.
// Not implemented: PMP/PMA checks, Svnapot, Svpbmt, hardware update of A and D, two-stage translation.
//
// Ports (valid/ready). Each port answers in order, at most one request per clock; an L1 hit is
// answered two clocks after it was accepted. Responses cannot be stalled.
//   i_*  i_va, i_priv (0 U, 1 S, 3 M)
//   d_*  d_op 0 load, 1 store or AMO, 2 SFENCE.VMA, 3 write satp; d_va, d_priv, d_sum, d_mxr
//          SFENCE.VMA: d_va = rs1, d_asid = rs2, d_rs1/d_rs2 = operand is not x0. No effect if rs1 is
//                      used and is not a canonical address.
//          satp:       d_va = {mode, asid, ppn}; ignored unless mode is 0 (bare) or 8 (Sv39)
//   response: *_fault 0 none, 1 page fault, 2 access fault; *_ppn = physical address [55:12], 0 on a
//          fault. The page offset is that of the request.
//   In M mode and in bare mode the address passes unchanged; an address above 56 bits is an access fault.
//   A SFENCE.VMA or satp write starts when all fetches accepted before it are answered. Fetches are not
//   accepted while it waits or runs, so a fetch accepted after its response sees its effect.
// Memory port: reads of one PTE, m_addr = physical address [55:3]; one outstanding; m_rvalid at least
//   one clock after the request is taken; m_rerr = access error. A read that is outstanding at a reset
//   must not be answered after it.
// Reset: satp = 0 (bare), all caches empty; not ready for the 2^L2_AW + 1 clocks after it.
//
// Parameters: IE, DE powers of 2 >= 2; CP1, CP2 powers of 2 >= 2; 1 <= L2_AW <= 18.

package mmu_pkg;
    typedef struct packed {
        logic d, g, u, x, w, r;
    } perm_t;
    typedef struct packed {
        logic [15:0] asid;
        logic [26:0] vpn;
        logic [1:0]  lvl;                           // 0 4 KB, 1 2 MB, 2 1 GB
        logic [43:0] ppn;
        perm_t       p;
    } entry_t;
    typedef struct packed {                         // what decides about access rights
        logic        fetch, store, user, sum, mxr;
    } acc_t;
    function automatic logic allowed(input perm_t p, input acc_t a);
        logic kind, mode;
        kind = a.fetch ? p.x : a.store ? (p.w && p.d) : (p.r || (a.mxr && p.x));
        mode = a.user ? p.u : (!p.u || (a.sum && !a.fetch));
        return kind && mode;
    endfunction
endpackage


// --------------------------------------------------------------------------- port with its L1 TLB
module mmu_port import mmu_pkg::*; #(parameter int N = 32, localparam int LN = $clog2(N)) (
    input  logic         clk,
    input  logic         rst,
    input  logic         hold,                      // accept nothing
    input  logic         sv39,                      // satp
    input  logic [15:0]  asid,
    input  logic         valid,
    output logic         ready,
    input  logic [63:0]  va,
    input  logic         sys,                       // not a translation, waits for sys_done
    input  logic         mmode,
    input  acc_t         acc,
    output logic         resp,
    output logic [1:0]   fault,
    output logic [43:0]  ppn,
    // request in work
    output logic         s_v,
    output logic         s_sys,
    output logic [63:0]  s_va,
    output acc_t         s_acc,
    output logic         miss,
    input  logic         sys_done,
    input  logic         fill,                      // entry for the request in work
    input  entry_t       fill_e,
    input  logic         walk_fault,                // or its fault
    input  logic [1:0]   walk_code,
    // SFENCE.VMA
    input  logic         sf,
    input  logic         sf_va, sf_as,
    input  logic [26:0]  sf_vpn,
    input  logic [15:0]  sf_asid
);
    logic                s_m;
    logic [N-1:0]        ev;
    entry_t [N-1:0]      en;
    logic [N-1:0]        match, first, fmatch;
    logic                hit, ok, bare, canon, done;
    entry_t              h;
    logic [LN-1:0]       hw, fw, iw, pw;
    logic                inv;
    logic [N-1:1]        lru;                       // node k: 1 = the older half is the upper one
    logic [26:0]         vpn;

    // ------------------------------------------------------------ lookup
    assign vpn   = s_va[38:12];
    assign bare  = s_m || !sv39;
    assign canon = (s_va[63:39] == {25{s_va[38]}});
    always_comb begin
        for (int i = 0; i < N; i++) begin
            match[i] = ev[i] && (en[i].p.g || en[i].asid == asid) && en[i].vpn[26:18] == vpn[26:18]
                       && (en[i].lvl == 2'd2 || en[i].vpn[17:9] == vpn[17:9])
                       && (en[i].lvl != 2'd0 || en[i].vpn[8:0] == vpn[8:0]);
            fmatch[i] = (!sf_as || (!en[i].p.g && en[i].asid == sf_asid))
                        && (!sf_va || (en[i].vpn[26:18] == sf_vpn[26:18]
                                       && (en[i].lvl == 2'd2 || en[i].vpn[17:9] == sf_vpn[17:9])
                                       && (en[i].lvl != 2'd0 || en[i].vpn[8:0] == sf_vpn[8:0])));
        end
        first = match & (~match + 1'b1);            // stale and new entries may overlap: use one
        h  = '0;
        hw = '0;
        for (int i = 0; i < N; i++) begin
            h  = h | (en[i] & {$bits(entry_t){first[i]}});
            hw = hw | (LN'(i) & {LN{first[i]}});
        end
    end
    assign hit  = (match != '0);
    assign ok   = hit && allowed(h.p, s_acc);
    assign miss = s_v && !s_sys && !bare && canon && !ok;
    assign done = s_sys ? sys_done : (!miss || walk_fault);
    assign ready = !hold && (!s_v || done);

    // ------------------------------------------------------------ replacement
    always_comb begin
        inv = 1'b0;
        iw  = '0;
        for (int i = N-1; i >= 0; i--) if (!ev[i]) begin
            inv = 1'b1;
            iw  = LN'(i);
        end
    end
    logic [LN:0][LN:0] node;                        // path from the root (1) to the victim
    assign node[0] = (LN+1)'(1);
    for (genvar l = 0; l < LN; l++) begin : g_path
        assign node[l+1] = {node[l][LN-1:0], lru[node[l][LN-1:0]]};
    end
    assign pw = node[LN][LN-1:0];
    assign fw = hit ? hw : inv ? iw : pw;

    logic          touch;
    logic [LN-1:0] tw;
    assign touch = s_v && !s_sys && !bare && canon && ok;
    assign tw    = hw;

    always_ff @(posedge clk) begin
        if (ready) begin
            s_va  <= va;
            s_sys <= sys;
            s_m   <= mmode;
            s_acc <= acc;
        end
        if (ready) s_v <= valid;
        else if (done) s_v <= 1'b0;
        resp  <= s_v && done;
        fault <= s_sys ? 2'd0 : bare ? ((s_va[63:56] != 0) ? 2'd2 : 2'd0) : !canon ? 2'd1 : miss ? walk_code : 2'd0;
        if (s_sys || (bare ? s_va[63:56] != 0 : !canon || miss)) ppn <= '0;
        else if (bare) ppn <= s_va[55:12];
        else ppn <= {h.ppn[43:18], h.lvl == 2'd2 ? vpn[17:9] : h.ppn[17:9], h.lvl != 2'd0 ? vpn[8:0] : h.ppn[8:0]};

        for (int i = 0; i < N; i++) begin
            if (sf && fmatch[i]) ev[i] <= 1'b0;
            if (fill && fw == LN'(i)) begin
                ev[i] <= 1'b1;
                en[i] <= fill_e;
            end
        end
        if (rst) begin
            s_v  <= 1'b0;
            resp <= 1'b0;
            ev   <= '0;
        end
    end
    for (genvar l = 0; l < LN; l++) begin : g_lru   // point away from the entry used
        for (genvar k = 0; k < (1 << l); k++) begin : g_node
            always_ff @(posedge clk)
                if (rst) lru[(1 << l) + k] <= 1'b0;
                else if (touch && (tw >> (LN - l)) == LN'(k)) lru[(1 << l) + k] <= !tw[LN-1-l];
        end
    end
endmodule


// --------------------------------------------------------------------------- walk cache: tag -> table
module mmu_wcache #(parameter int N = 8, parameter int W = 18) (
    input  logic          clk,
    input  logic          clear,
    input  logic [15:0]   asid,
    input  logic [W-1:0]  tag,
    output logic          hit,
    output logic [43:0]   base,
    input  logic          we,                       // enters {asid, tag}, only after a miss
    input  logic [43:0]   wbase
);
    logic [N-1:0]             v;
    logic [N-1:0][16+W-1:0]   t;
    logic [N-1:0][43:0]       b;
    logic [$clog2(N)-1:0]     wp;
    always_comb begin
        hit  = 1'b0;
        base = '0;
        for (int i = 0; i < N; i++) if (v[i] && t[i] == {asid, tag}) begin
            hit  = 1'b1;
            base = base | b[i];
        end
    end
    always_ff @(posedge clk) begin
        for (int i = 0; i < N; i++) if (we && wp == $clog2(N)'(i)) begin
            v[i] <= 1'b1;
            t[i] <= {asid, tag};
            b[i] <= wbase;
        end
        if (we) wp <= wp + 1'b1;
        if (clear) begin
            v  <= '0;
            wp <= '0;
        end
    end
endmodule


// --------------------------------------------------------------------------- top
module mmu_sv39 import mmu_pkg::*; #(
    parameter int IE    = 32,
    parameter int DE    = 32,
    parameter int L2_AW = 8,
    parameter int CP1   = 8,
    parameter int CP2   = 4
) (
    input  logic        clk,
    input  logic        rst,
    input  logic        i_valid,
    output logic        i_ready,
    input  logic [63:0] i_va,
    input  logic [1:0]  i_priv,
    output logic        i_resp,
    output logic [1:0]  i_fault,
    output logic [43:0] i_ppn,
    input  logic        d_valid,
    output logic        d_ready,
    input  logic [1:0]  d_op,
    input  logic [63:0] d_va,
    input  logic [15:0] d_asid,
    input  logic        d_rs1,
    input  logic        d_rs2,
    input  logic [1:0]  d_priv,
    input  logic        d_sum,
    input  logic        d_mxr,
    output logic        d_resp,
    output logic [1:0]  d_fault,
    output logic [43:0] d_ppn,
    output logic        m_valid,
    input  logic        m_ready,
    output logic [52:0] m_addr,
    input  logic        m_rvalid,
    input  logic [63:0] m_rdata,
    input  logic        m_rerr
);
    typedef struct packed {
        logic              v;
        logic [15:0]       asid;
        logic [26-L2_AW:0] tag;
        logic [43:0]       ppn;
        perm_t             p;
    } l2_t;
    typedef enum logic [3:0] { M_SWEEP, M_SWEPT, M_IDLE, M_READ, M_CMP, M_DEC, M_REQ, M_WAIT, M_CHK,
                               M_FILL, M_FAULT } mstate_t;
    mstate_t           ms;

    // ------------------------------------------------------------ ports
    logic              sv39;
    logic [15:0]       asid;
    logic [43:0]       root;
    logic              init;                        // the sweep after reset
    logic              is_v, is_sys, ds_v, ds_sys, i_miss, d_miss;
    logic [63:0]       is_va, ds_va;
    acc_t              is_acc, ds_acc, i_acc, d_acc;
    logic              sys_done, sf, sf_ok;
    entry_t            fe;
    logic [1:0]        code;
    logic              port;                        // 1: the miss in work is of the data port
    logic              ds_satp, ds_r1, ds_r2;
    logic [15:0]       ds_asid;
    assign i_acc = {1'b1, 1'b0, i_priv == 2'd0, 1'b0, 1'b0};
    assign d_acc = {1'b0, d_op[0], d_priv == 2'd0, d_sum, d_mxr};
    mmu_port #(.N(IE)) u_i (
        .clk(clk), .rst(rst), .hold(init || (ds_v && ds_sys)), .sv39(sv39), .asid(asid),
        .valid(i_valid), .ready(i_ready), .va(i_va), .sys(1'b0), .mmode(i_priv == 2'd3), .acc(i_acc),
        .resp(i_resp), .fault(i_fault), .ppn(i_ppn),
        .s_v(is_v), .s_sys(is_sys), .s_va(is_va), .s_acc(is_acc), .miss(i_miss), .sys_done(1'b0),
        .fill(ms == M_FILL && !port), .fill_e(fe), .walk_fault(ms == M_FAULT && !port), .walk_code(code),
        .sf(sf), .sf_va(ds_r1), .sf_as(ds_r2), .sf_vpn(ds_va[38:12]), .sf_asid(ds_asid));
    mmu_port #(.N(DE)) u_d (
        .clk(clk), .rst(rst), .hold(init), .sv39(sv39), .asid(asid),
        .valid(d_valid), .ready(d_ready), .va(d_va), .sys(d_op[1]), .mmode(d_priv == 2'd3), .acc(d_acc),
        .resp(d_resp), .fault(d_fault), .ppn(d_ppn),
        .s_v(ds_v), .s_sys(ds_sys), .s_va(ds_va), .s_acc(ds_acc), .miss(d_miss), .sys_done(sys_done),
        .fill(ms == M_FILL && port), .fill_e(fe), .walk_fault(ms == M_FAULT && port), .walk_code(code),
        .sf(sf), .sf_va(ds_r1), .sf_as(ds_r2), .sf_vpn(ds_va[38:12]), .sf_asid(ds_asid));
    always_ff @(posedge clk) if (d_ready) begin
        ds_satp <= d_op[0];
        ds_r1   <= d_rs1;
        ds_r2   <= d_rs2;
        ds_asid <= d_asid;
    end

    // ------------------------------------------------------------ system operations
    logic              sys_go;                      // all earlier fetches are answered
    assign sys_go = (ms == M_IDLE) && ds_v && ds_sys && !is_v;
    assign sf_ok  = !ds_r1 || ds_va[63:39] == {25{ds_va[38]}};
    assign sf     = sys_go && !ds_satp && sf_ok;
    assign sys_done = (sys_go && (ds_satp || !sf_ok)) || (ms == M_SWEPT && !init);

    // ------------------------------------------------------------ L2 TLB
    logic [26:0]       vpn;
    acc_t              acc;
    logic [L2_AW-1:0]  ra, wa, sa, sa_end, sa1;
    logic              sv1;
    logic [3:0]        l2_we, l2_match, l2_fence;
    l2_t               l2_wd, l2_hit;
    l2_t  [3:0]        l2_q;
    logic              l2_h;
    logic [1:0]        l2_w;
    logic [7:0]        rnd;                         // x^8 + x^6 + x^5 + x^4 + 1
    for (genvar w = 0; w < 4; w++) begin : g_way
        logic [$bits(l2_t)-1:0] m [0:(1<<L2_AW)-1];
        always_ff @(posedge clk) begin
            if (l2_we[w]) m[wa] <= l2_wd;
            l2_q[w] <= m[ra];
        end
        assign l2_match[w] = l2_q[w].v && l2_q[w].tag == vpn[26:L2_AW] && (l2_q[w].p.g || l2_q[w].asid == asid);
        assign l2_fence[w] = init || ((!ds_r1 || l2_q[w].tag == ds_va[38:12+L2_AW])
                                      && (!ds_r2 || (!l2_q[w].p.g && l2_q[w].asid == ds_asid)));
    end
    assign ra = (ms == M_SWEEP) ? sa : vpn[L2_AW-1:0];
    logic              l2_fill;
    assign l2_fill = (ms == M_FILL) && !l2_h && fe.lvl == 2'd0;
    always_comb begin
        wa    = sv1 ? sa1 : vpn[L2_AW-1:0];
        l2_wd = sv1 ? '0 : {1'b1, asid, vpn[26:L2_AW], fe.ppn, fe.p};
        l2_we = sv1 ? l2_fence : l2_fill ? 4'd1 << l2_w : 4'd0;
    end

    // ------------------------------------------------------------ walker
    logic [1:0]        lvl;
    logic [43:0]       base;
    logic [63:0]       pte;
    logic              err, last;                   // last: port served by the previous miss
    logic              c1_hit, c2_hit, ptr, bad, leaf_bad, c_clear;
    logic [43:0]       c1_b, c2_b;
    logic [8:0]        idx;
    perm_t             pp;
    assign c_clear = rst || sf;
    mmu_wcache #(.N(CP1), .W(18)) u_c1 (
        .clk(clk), .clear(c_clear), .asid(asid), .tag(vpn[26:9]), .hit(c1_hit), .base(c1_b),
        .we(ms == M_CHK && lvl == 2'd1 && !err && !bad && ptr), .wbase(pte[53:10]));
    mmu_wcache #(.N(CP2), .W(9)) u_c2 (
        .clk(clk), .clear(c_clear), .asid(asid), .tag(vpn[26:18]), .hit(c2_hit), .base(c2_b),
        .we(ms == M_CHK && lvl == 2'd2 && !err && !bad && ptr), .wbase(pte[53:10]));
    assign idx = (lvl == 2'd2) ? vpn[26:18] : (lvl == 2'd1) ? vpn[17:9] : vpn[8:0];
    assign m_valid = (ms == M_REQ);
    assign m_addr  = {base, idx};
    assign ptr = !pte[1] && !pte[3];
    assign bad = !pte[0] || (!pte[1] && pte[2]) || pte[63:54] != 0
                 || (ptr && (lvl == 2'd0 || pte[7] || pte[6] || pte[4]));
    assign pp  = {pte[7], pte[5:1]};
    assign leaf_bad = !allowed(pp, acc) || !pte[6]
                 || (lvl == 2'd2 && pte[27:10] != 0) || (lvl == 2'd1 && pte[18:10] != 0);

    logic              pick;
    assign pick = d_miss && (!i_miss || !last);
    always_ff @(posedge clk) begin
        sv1 <= (ms == M_SWEEP);
        sa1 <= sa;
        case (ms)
            M_SWEEP: begin
                sa <= sa + 1'b1;
                if (sa == sa_end) ms <= M_SWEPT;
            end
            M_SWEPT: begin
                init <= 1'b0;
                ms   <= M_IDLE;
            end
            M_IDLE: begin
                sa     <= ds_r1 ? ds_va[12 +: L2_AW] : '0;
                sa_end <= ds_r1 ? ds_va[12 +: L2_AW] : '1;
                port   <= pick;
                vpn    <= pick ? ds_va[38:12] : is_va[38:12];
                acc    <= pick ? ds_acc : is_acc;
                if (sf) ms <= M_SWEEP;
                else if (i_miss || d_miss) begin
                    last <= pick;
                    ms   <= M_READ;
                end
                if (sys_go && ds_satp && (ds_va[63:60] == 4'd0 || ds_va[63:60] == 4'd8)) begin
                    sv39 <= ds_va[63];
                    asid <= ds_va[59:44];
                    root <= ds_va[43:0];
                end
            end
            M_READ: ms <= M_CMP;
            M_CMP: begin
                l2_h   <= 1'b0;
                l2_w   <= rnd[1:0];
                l2_hit <= l2_q[0];
                for (int w = 3; w >= 0; w--) if (!l2_q[w].v) l2_w <= 2'(w);
                for (int w = 3; w >= 0; w--) if (l2_match[w]) begin
                    l2_h   <= allowed(l2_q[w].p, acc);
                    l2_w   <= 2'(w);
                    l2_hit <= l2_q[w];
                end
                ms <= M_DEC;
            end
            M_DEC: begin
                fe <= {asid, vpn, 2'd0, l2_hit.ppn, l2_hit.p};
                if (l2_h) ms <= M_FILL;
                else begin
                    ms   <= M_REQ;
                    lvl  <= c1_hit ? 2'd0 : c2_hit ? 2'd1 : 2'd2;
                    base <= c1_hit ? c1_b : c2_hit ? c2_b : root;
                end
            end
            M_REQ: if (m_ready) ms <= M_WAIT;
            M_WAIT: if (m_rvalid) begin
                pte <= m_rdata;
                err <= m_rerr;
                ms  <= M_CHK;
            end
            M_CHK: begin
                code <= err ? 2'd2 : 2'd1;
                fe   <= {asid, vpn, lvl, pte[53:10], pp};
                base <= pte[53:10];
                if (err || bad || (!ptr && leaf_bad)) ms <= M_FAULT;
                else if (ptr) begin
                    lvl <= lvl - 1'b1;
                    ms  <= M_REQ;
                end else ms <= M_FILL;
            end
            M_FILL: begin
                if (l2_fill) rnd <= {rnd[6:0], rnd[7] ^ rnd[5] ^ rnd[4] ^ rnd[3]};
                ms <= M_IDLE;
            end
            default: ms <= M_IDLE;
        endcase
        if (rst) begin
            ms     <= M_SWEEP;
            init   <= 1'b1;
            sa     <= '0;
            sa_end <= '1;
            sv1    <= 1'b0;
            sv39   <= 1'b0;
            asid   <= '0;
            root   <= '0;
            last   <= 1'b0;
            rnd    <= 8'd1;
        end
    end
endmodule
