// Exact triangle counting for an undirected graph that is held on the chip.
//
//   T(u) = sum over v in N(u) of |N(u) & N(v)|      N(x) = neighbours of x with a larger number, in ascending order
//
// T(u) is the number of triangles whose lowest vertex is u, so each triangle is counted once and the sum of all T(u) is the
// number of triangles of the graph.
//
//   lists -> loader -> block memory (32 banks)  <- round robin -> 32 engines -> (vertex, T) stream, total
//                   -> vertex table (32 banks)  <- round robin ->
//
// Loader: takes the neighbour list of vertex 0, 1, 2 ... , up to four numbers per clock, drops the neighbours below the vertex and
// packs the others into blocks of 8. A list starts with a new block. The vertex table holds first block and length.
// Engine: works on one vertex u while it fetches the list of its next one. N(u) stays in a buffer; for each v in it, except the last,
// the engine looks up N(v) and streams its blocks from the banks. Every clock it compares a block of N(u) with a block of N(v), all 64
// pairs at once, and then leaves the block with the smaller last number behind (both if they are equal). N(u) is entered at the block
// of v. When either list ends, the rest of the other one is skipped and the next v follows without a gap if its blocks are there.
//
// Interface
//   Load    s_valid/s_ready. A beat brings s_n = 0..4 numbers, s_id[0] first; s_last ends the list of a vertex, s_end together with
//           s_last ends the graph. A vertex without neighbours is a beat with s_n = 0 and s_last. Lists ascend strictly and do not
//           contain the vertex itself. Neighbours with smaller numbers may be left out. The first beat after a reset or after done
//           starts a new graph. s_ready is low while rst is high, from the last beat of a graph to done, and for one clock (the second after
//           the beat) when the last beat of a list brings more numbers than its block has room for.
//   Result  m_valid/m_ready: one beat for every vertex, in any order, m_last with the last one. Outputs hold while stalled.
//   Status  done: rises with the last result (or when an error was found) and stays until the next graph starts. With done, total is
//           the number of triangles, n_vertices and n_edges (neighbours kept) describe the graph, and err says why it was not processed:
//           [0] a list does not ascend or contains its vertex   [1] more than LMAX larger neighbours   [2] block memory full
//           [3] more than 2^IDW - 1 vertices                    [4] a neighbour is not a vertex of the graph
//           With an error there are no results, total is 0 and the two sizes mean nothing.
//   Reset   synchronous; drops the graph and all results under way.
//
// Any numbering of the vertices gives the same total. Numbered by ascending degree, no vertex of a graph with E edges has more than
// sqrt(2 E) larger neighbours, so the list limit of 512 holds for every graph that fits. That numbering is also the fastest.
//
// Capacity (default): 16383 vertices, 16384 blocks = 131072 edges if all blocks are full, LMAX = 512.
// Memories: block memory and vertex table, three copies of the list buffer per engine (three reads per clock), and two queues of 16
// words per engine; all with clocked read.
// Parameters: IDW number width, LP engines = 2^LP, LB banks = 2^LB, BW block addresses (BW > LB, IDW > LB), KB blocks per list = 2^KB.

// Queue with clocked read, 2^LD words and one more in the output register.
module tc_fifo #(parameter int W = 8, parameter int LD = 3) (
    input  logic         clk, rst,
    input  logic         push,                                           // the user counts the free words
    input  logic [W-1:0] din,
    input  logic         pop,
    output logic         valid,
    output logic [W-1:0] dout
);
    logic [W-1:0] mem [1<<LD];
    logic [LD:0]  wp, rp;
    wire          load = wp != rp && (!valid || pop);
    always_ff @(posedge clk) begin
        if (push) mem[wp[LD-1:0]] <= din;
        if (load) dout <= mem[rp[LD-1:0]];
        if (push) wp <= wp + 1'b1;
        if (load) rp <= rp + 1'b1;
        if (load)     valid <= 1'b1;
        else if (pop) valid <= 1'b0;
        if (rst) begin
            wp <= '0; rp <= '0; valid <= 1'b0;
        end
    end
endmodule

// 2^LB memory banks (low address bits select the bank) shared by 2^LP readers. Each bank serves one reader per clock, round robin.
// The answer with its tag comes three clocks after the grant, so answers to one reader keep the order of its requests.
module tc_banks #(parameter int LP = 5, parameter int LB = 5, parameter int AW = 14, parameter int DW = 112, parameter int TW = 5) (
    input  logic                       clk, rst,
    input  logic                       we,
    input  logic [AW-1:0]              wa,
    input  logic [DW-1:0]              wd,
    input  logic [(1<<LP)-1:0]         req,
    input  logic [(1<<LP)-1:0][AW-1:0] ra,
    input  logic [(1<<LP)-1:0][TW-1:0] rt,
    output logic [(1<<LP)-1:0]         gnt,
    output logic [(1<<LP)-1:0]         v,
    output logic [(1<<LP)-1:0][TW-1:0] t,
    output logic [(1<<LP)-1:0][DW-1:0] q
);
    localparam int P = 1 << LP;
    localparam int B = 1 << LB;
    logic [B-1:0][P-1:0]  g;
    logic [B-1:0][DW-1:0] rd;
    for (genvar b = 0; b < B; b++) begin : g_b
        logic [DW-1:0]    mem [1<<(AW-LB)];
        logic [P-1:0]     r, above, pick;                                // above: readers behind the one served last
        logic [AW-LB-1:0] a, a1;
        logic [P-1:0][AW-LB-1:0] mine;
        for (genvar p = 0; p < P; p++) begin : g_r
            assign mine[p] = g[b][p] ? ra[p][AW-1:LB] : '0;
            assign r[p] = req[p] && ra[p][LB-1:0] == LB'(b);
        end
        assign pick = |(r & above) ? r & above : r;
        assign g[b] = pick & (~pick + 1'b1);
        always_comb begin
            a = '0;
            for (int p = 0; p < P; p++) a = a | mine[p];
        end
        always_ff @(posedge clk) begin
            if (we && wa[LB-1:0] == LB'(b)) mem[wa[AW-1:LB]] <= wd;
            a1    <= a;
            rd[b] <= mem[a1];
            if (|r) above <= ~(g[b] | (g[b] - 1'b1));
            if (rst) above <= '0;
        end
    end
    for (genvar p = 0; p < P; p++) begin : g_p
        logic [B-1:0]  col;
        logic          v1, v2;
        logic [LB-1:0] s1, s2;
        logic [TW-1:0] t1, t2;
        for (genvar b = 0; b < B; b++) begin : g_c
            assign col[b] = g[b][p];
        end
        assign gnt[p] = |col;
        always_ff @(posedge clk) begin
            v1 <= gnt[p]; s1 <= ra[p][LB-1:0]; t1 <= rt[p];
            v2 <= v1;     s2 <= s1;            t2 <= t1;
            v[p] <= v2;   q[p] <= rd[s2];      t[p] <= t2;
            if (rst) begin
                v1 <= 1'b0; v2 <= 1'b0; v[p] <= 1'b0;
            end
        end
    end
endmodule

module tc_engine #(
    parameter int IDW = 14,
    parameter int BW  = 14,
    parameter int KB  = 6,
    localparam int LEN = KB + 4,                                         // length of a list, 0..8*2^KB
    localparam int DW  = 8 * IDW,
    localparam int CW  = 2*KB + 5                                        // up to (8*2^KB)^2 / 2 results
) (
    input  logic              clk, rst,
    input  logic              job_v,
    output logic              job_rdy,
    input  logic [IDW-1:0]    job_u,
    // vertex table; tag 1: list of a new vertex
    output logic              tq,
    output logic [IDW-1:0]    ta,
    output logic              tt,
    input  logic              tg, tv, tvt,
    input  logic [BW-1:0]     t_start,
    input  logic [LEN-1:0]    t_len,
    // blocks; tag {list of a new vertex, last block, edge}
    output logic              bq,
    output logic [BW-1:0]     ba,
    output logic [5:0]          bt,
    input  logic              bg, bv,
    input  logic [5:0]          bvt,
    input  logic [7:0][IDW-1:0] bd,

    output logic              res_v,
    input  logic              res_rdy,
    output logic [IDW-1:0]    res_u,
    output logic [CW-1:0]     res_n
);
    localparam logic [IDW-1:0] PAD = '1;
    // largest number of a block; the places behind the end of a list hold PAD
    function automatic logic [IDW-1:0] top_of(input logic [7:0][IDW-1:0] x);
        top_of = x[0];
        for (int i = 1; i < 8; i++) if (x[i] != PAD) top_of = x[i];
    endfunction
    function automatic logic [KB:0] blocks(input logic [LEN-1:0] n);
        blocks = (KB+1)'((n + LEN'(7)) >> 3);
    endfunction

    logic [1:0]          full;                                           // halves of the list buffer
    logic [1:0][IDW-1:0] hu;
    logic [1:0][LEN-1:0] hn;
    logic                lh, wh;                                         // half being loaded, half being worked on
    wire                 tfree = !tq || tg;
    wire                 bfree = !bq || bg;

    // ---- list of the next vertex
    typedef enum logic [1:0] {L_IDLE, L_LOOK, L_WAIT, L_LOAD} lst_t;
    lst_t          lst;
    logic [IDW-1:0] lu;
    logic [BW-1:0]  la;
    logic [KB:0]    lleft, lwait;                                        // blocks to ask for, blocks to come
    logic [KB-1:0]  lk;
    wire            lreq  = lst == L_LOAD && lleft != 0;
    wire            lgot  = bv && bvt[5];
    wire            lend  = lst == L_LOAD && lgot && lwait == 1;
    wire            lnone = lst == L_WAIT && tv && tvt && t_len < 2;
    assign job_rdy = lst == L_IDLE && !full[lh];
    always_ff @(posedge clk) begin
        case (lst)
            L_IDLE: if (job_v && job_rdy) begin
                lu  <= job_u;
                lst <= L_LOOK;
            end
            L_LOOK: if (tfree) lst <= L_WAIT;
            L_WAIT: if (tv && tvt) begin
                hu[lh] <= lu;
                hn[lh] <= t_len;
                la     <= t_start;
                lleft  <= blocks(t_len);
                lwait  <= blocks(t_len);
                lk     <= '0;
                lst    <= lnone ? L_IDLE : L_LOAD;
            end
            default: begin
                if (lreq && bfree) begin
                    la    <= la + 1'b1;
                    lleft <= lleft - 1'b1;
                end
                if (lgot) begin
                    lk    <= lk + 1'b1;
                    lwait <= lwait - 1'b1;
                end
                if (lend) lst <= L_IDLE;
            end
        endcase
        if (rst) lst <= L_IDLE;
    end

    // ---- neighbours v of u: all but the last, whose list cannot have anything in common with what follows it in N(u)
    logic [DW-1:0]          buf_v [2 << KB];
    logic [7:0][IDW-1:0]    vblk;
    logic                   p1_v, close;
    logic [2:0]             p1_s;
    logic [LEN-1:0]         vi, vr;                                      // neighbours read, answers received
    logic [4:0]             eroom;
    logic [5:0]             pend;                                        // edges that are not finished
    logic                   eq_v, eq_pop, fin, rwait;
    wire  [LEN-1:0]         n1     = hn[wh] - 1'b1;
    wire                    some   = full[wh] && hn[wh] >= 2;
    wire                    p1_en  = !p1_v || (tfree && lst != L_LOOK);
    wire                    vgo    = some && vi != n1 && eroom != 0 && p1_en;
    wire                    vgot   = tv && !tvt;
    wire                    eq_push = vgot && t_len != 0;
    logic [KB-1:0]          e_k;
    logic [BW-1:0]          e_start;
    logic [KB:0]            e_n;
    assign close = full[wh] && (!some || vr == n1) && pend == 0 && !rwait;
    tc_fifo #(.W(2*KB + 1 + BW), .LD(4)) u_eq (.clk, .rst, .push(eq_push), .din({vr[LEN-2:3], t_start, blocks(t_len)}), .pop(eq_pop), .valid(eq_v),
                                               .dout({e_k, e_start, e_n}));
    always_ff @(posedge clk) begin
        if (lgot) buf_v[{lh, lk}] <= bd;
        if (p1_en) begin
            p1_v <= vgo;
            vblk <= buf_v[{wh, vi[LEN-2:3]}];
            p1_s <= vi[2:0];
        end
        if (tfree) begin
            tq <= lst == L_LOOK || p1_v;
            tt <= lst == L_LOOK;
            ta <= lst == L_LOOK ? lu : vblk[p1_s];
        end
        if (vgo)  vi <= vi + 1'b1;
        if (vgot) vr <= vr + 1'b1;
        eroom <= eroom - 5'(vgo) + 5'(eq_pop) + 5'(vgot && t_len == 0);
        pend  <= pend + 6'(eq_push) - 6'(fin);
        if (lend || lnone) begin
            full[lh] <= 1'b1;
            lh       <= !lh;
        end
        if (close) begin
            full[wh] <= 1'b0;
            wh       <= !wh;
            vi       <= '0;
            vr       <= '0;
        end
        if (rst) begin
            full <= '0; lh <= 1'b0; wh <= 1'b0; p1_v <= 1'b0; tq <= 1'b0; vi <= '0; vr <= '0; eroom <= 5'd16; pend <= '0;
        end
    end

    // ---- block requests for N(v). Edges carry a number modulo 16; `ce` is the one being compared, at most nine behind.
    logic                f_act;
    logic [BW-1:0]       f_a;
    logic [KB:0]         f_n;
    logic [3:0]          f_e, ce;
    logic [4:0]          broom;
    logic [7:0][KB-1:0]  sq;                                             // block of v for the edges that wait
    logic [3:0]          sqn;
    logic                m_start, b_pop;
    wire                 f_stop = f_act && ce == f_e + 4'd1;             // finished early: the rest is not needed
    wire                 f_req  = f_act && !f_stop && broom != 0 && bfree && !lreq;
    assign eq_pop = eq_v && (!f_act || f_stop || (f_req && f_n == 1)) && sqn != 4'd8;
    always_ff @(posedge clk) begin
        if (bfree) begin
            bq <= lreq || f_req;
            ba <= lreq ? la : f_a;
            bt <= {lreq, f_n == 1, f_e};
        end
        if (f_req) begin
            f_a <= f_a + 1'b1;
            f_n <= f_n - 1'b1;
        end
        if (eq_pop) begin
            f_act <= 1'b1;
            f_a   <= e_start;
            f_n   <= e_n;
            f_e   <= f_e + 1'b1;
        end else if (f_stop || (f_req && f_n == 1)) f_act <= 1'b0;
        broom <= broom - 5'(f_req) + 5'(b_pop);
        for (int i = 0; i < 8; i++)
            if (eq_pop && 4'(i) == sqn - 4'(m_start)) sq[i] <= e_k;
            else if (m_start && i < 7)                sq[i] <= sq[(i+1) % 8];
        sqn <= sqn + 4'(eq_pop) - 4'(m_start);
        if (rst) begin
            bq <= 1'b0; f_act <= 1'b0; f_e <= '1; broom <= 5'd16; sqn <= '0;
        end
    end

    // ---- comparison
    logic                b_v, b_last;
    logic [3:0]          b_e;
    logic [IDW-1:0]      b_top;                                          // largest number in b; that of a is a[7]
    logic [7:0][IDW-1:0] a, b, a_first;                                  // a_first: block of N(u) for the next edge
    logic [DW-1:0]       a_next;                                         // the block behind a
    logic [DW-1:0]       buf_a [2 << KB], buf_s [2 << KB];
    logic                s_ok, m_act;                                    // s_ok: a_first holds the block for sq[0]
    logic [KB-1:0]       ak, ak_n, s_k;
    wire  [IDW-1:0]      bd_top = top_of(bd);
    wire  [DW-1:0]       bd_a   = {bd_top, bd[6:0]};                     // as the first list; a number twice in it does not count twice
    tc_fifo #(.W(DW + IDW + 5), .LD(4)) u_bq (.clk, .rst, .push(bv && !bvt[5]), .din({bvt[4:0], bd_top, bd}), .pop(b_pop), .valid(b_v),
                                              .dout({b_last, b_e, b_top, b}));
    wire  [KB:0]         nblk   = blocks(hn[wh]);
    wire                 a_last = {1'b0, ak} == nblk - 1'b1;
    wire                 cmp    = m_act && b_v && b_e == ce;
    wire                 drop   = b_v && b_e == ce - 4'd1;               // left over from an edge that ended early
    wire                 a_low  = a[7] <= b_top;
    wire                 b_low  = b_top <= a[7];
    wire                 a_adv  = cmp && a_low;
    assign fin     = cmp && ((a_low && a_last) || (b_low && b_last));
    assign b_pop   = drop || (cmp && (b_low || fin));
    assign m_start = s_ok && (!m_act || fin);
    assign ak_n    = m_start ? sq[0] : ak + KB'(a_adv);
    assign s_k     = m_start ? sq[1] : sq[0];
    logic [7:0]          hit;
    always_comb
        for (int j = 0; j < 8; j++) begin
            hit[j] = 1'b0;
            for (int i = 0; i < 8; i++) hit[j] = hit[j] | (a[i] == b[j]);
            hit[j] = hit[j] && b[j] != PAD;
        end

    logic                c1_v, c1_end, c2_end;
    logic [7:0]          c1_hit;
    logic [3:0]          c2_n;
    logic [CW-1:0]       acc;
    logic [IDW-1:0]      cu;
    always_ff @(posedge clk) begin
        if (lgot) begin
            buf_a[{lh, lk}] <= bd_a;
            buf_s[{lh, lk}] <= bd_a;
        end
        a_next  <= buf_a[{wh, KB'(ak_n + 1'b1)}];
        a_first <= buf_s[{wh, s_k}];
        s_ok    <= sqn > 4'(m_start);
        ak      <= ak_n;
        if (m_start)    a <= a_first;
        else if (a_adv) a <= a_next;
        m_act <= m_start || (m_act && !fin);
        ce    <= ce + 4'(fin);

        c1_v   <= cmp;
        c1_hit <= hit;
        c1_end <= close;
        c2_n   <= c1_v ? 4'(c1_hit[0]) + 4'(c1_hit[1]) + 4'(c1_hit[2]) + 4'(c1_hit[3]) + 4'(c1_hit[4]) + 4'(c1_hit[5]) + 4'(c1_hit[6]) + 4'(c1_hit[7])
                       : 4'd0;
        c2_end <= c1_end;
        acc    <= c2_end ? '0 : acc + CW'(c2_n);
        if (close) cu <= hu[wh];
        if (res_v && res_rdy) begin
            res_v <= 1'b0;
            rwait <= 1'b0;
        end
        if (close) rwait <= 1'b1;                                        // room for the next result
        if (c2_end) begin
            res_v <= 1'b1;
            res_u <= cu;
            res_n <= acc;
        end
        if (rst) begin
            s_ok <= 1'b0; m_act <= 1'b0; ce <= '0; c1_v <= 1'b0; c1_end <= 1'b0; c2_n <= '0; c2_end <= 1'b0; acc <= '0; res_v <= 1'b0; rwait <= 1'b0;
        end
    end
endmodule

module triangle_count #(
    parameter int IDW = 14,
    parameter int LP  = 5,
    parameter int LB  = 5,
    parameter int BW  = 14,
    parameter int KB  = 6,
    localparam int CW = 2*KB + 5
) (
    input  logic                clk,
    input  logic                rst,                                     // synchronous

    input  logic                s_valid,
    output logic                s_ready,
    input  logic [2:0]          s_n,
    input  logic [3:0][IDW-1:0] s_id,
    input  logic                s_last,
    input  logic                s_end,

    output logic                m_valid,
    input  logic                m_ready,
    output logic                m_last,
    output logic [IDW-1:0]      m_vertex,
    output logic [CW-1:0]       m_count,

    output logic                done,
    output logic [4:0]          err,
    output logic [31:0]         total,
    output logic [IDW-1:0]      n_vertices,
    output logic [BW+3:0]       n_edges
);
    localparam int P   = 1 << LP;
    localparam int LEN = KB + 4;
    localparam int DW  = 8 * IDW;

    typedef enum logic [2:0] {S_IDLE, S_LOAD, S_WAIT, S_CHECK, S_RUN} st_t;
    st_t  st;
    logic flush;
    assign s_ready = !rst && (st == S_IDLE || st == S_LOAD) && !flush;
    wire  take = s_valid && s_ready;

    // ---- loader, first step: checks, neighbours below the vertex dropped (they come first)
    logic [IDW:0]        u;
    logic                pv;                                             // `prev` is a number of the same list
    logic [IDW-1:0]      prev;
    logic [2:0]          low;                                            // neighbours to drop
    logic                bad;
    logic                a_v, a_last, a_end;
    logic [2:0]          a_n;
    logic [3:0][IDW-1:0] a_inv;                                          // numbers kept, inverted, 0 where there is none
    logic [IDW-1:0]      a_max;
    logic [IDW:0]        a_u;
    always_comb begin
        low = '0;
        bad = 1'b0;
        for (int i = 0; i < 4; i++)
            if (3'(i) < s_n) begin
                if (st == S_LOAD ? {1'b0, s_id[i]} < u : 1'b0) low = low + 1'b1;
                if ({1'b0, s_id[i]} == (st == S_LOAD ? u : '0)) bad = 1'b1;
                if (i == 0 ? pv && st == S_LOAD && s_id[0] <= prev : s_id[i] <= s_id[(i+3) % 4]) bad = 1'b1;
            end
    end
    always_ff @(posedge clk) begin
        if (!flush) begin
            a_v    <= take;
            a_last <= s_last;
            a_end  <= s_last && s_end;
            a_n    <= s_n - low;
            a_u    <= st == S_LOAD ? u : '0;
            a_max  <= s_n == 0 ? '0 : s_id[2'(s_n - 1'b1)];
            for (int i = 0; i < 4; i++)
                a_inv[i] <= 3'(i) + low < s_n ? ~s_id[2'(3'(i) + low)] : '0;
        end
        if (take) begin
            if (s_n != 0) prev <= s_id[2'(s_n - 1'b1)];
            pv <= !s_last && (s_n != 0 || (st == S_LOAD && pv));
            u  <= st != S_LOAD ? (IDW+1)'(s_last) : u + (IDW+1)'(s_last && !u[IDW]);
        end
        if (rst) a_v <= 1'b0;
    end

    // ---- second step: blocks. The buffer holds inverted numbers too, so an empty place becomes the padding value
    logic [2:0]          fill;
    logic [6:0][IDW-1:0] pack;
    logic [10:0][IDW-1:0] line;
    logic [BW:0]         blk, first;                                     // next free block, first block of the list
    logic [BW+3:0]       len;                                            // of the list so far
    logic [BW+3:0]       len_n;
    logic                we, twe;
    logic [BW-1:0]       wa;
    logic [DW-1:0]       wd;
    logic [IDW-1:0]      twa;
    logic [BW+LEN-1:0]   twd;
    logic [IDW-1:0]      top;                                            // largest number seen
    wire  [3:0]          sum = 4'(fill) + 4'(a_n);
    wire                 put = flush || (a_v && (sum[3] || (a_last && sum != 0)));
    always_comb begin
        line = (11*IDW)'(pack);
        for (int i = 0; i < 4; i++)
            for (int j = 0; j < 8; j++)
                if (fill == 3'(j)) line[i+j] = line[i+j] | a_inv[i];
    end
    assign len_n = len + (BW+4)'(a_n);
    always_ff @(posedge clk) begin
        we  <= put && !blk[BW];
        wa  <= blk[BW-1:0];
        wd  <= flush ? ~DW'(pack) : ~line[7:0];
        if (put && !blk[BW]) blk <= blk + 1'b1;
        if (put && blk[BW])  err[2] <= 1'b1;
        twe <= 1'b0;
        flush <= 1'b0;
        if (flush) begin
            fill  <= '0;
            pack  <= '0;
            first <= blk + (BW+1)'(!blk[BW]);
        end else if (a_v) begin
            twe  <= a_last && !a_u[IDW];
            twa  <= a_u[IDW-1:0];
            twd  <= {first[BW-1:0], LEN'(len_n)};
            len  <= a_last ? '0 : len_n;
            fill <= sum[2:0];
            pack <= sum[3] ? (7*IDW)'(line[10:8]) : line[6:0];
            if (a_last) begin
                if (sum > 8) flush <= 1'b1;
                else begin
                    fill  <= '0;
                    pack  <= '0;
                    first <= blk + (BW+1)'(put && !blk[BW]);
                end
                if (len_n > (BW+4)'(8 << KB)) err[1] <= 1'b1;
                if (a_u >= (IDW+1)'((1 << IDW) - 1)) err[3] <= 1'b1;
            end
            if (a_max > top) top <= a_max;
            n_edges <= n_edges + (BW+4)'(a_n);
        end
        if (take && bad) err[0] <= 1'b1;

        if (st == S_CHECK && {1'b0, top} >= u) err[4] <= 1'b1;
        if (take && st == S_IDLE) begin                                  // a new graph
            err <= {4'b0, bad}; blk <= '0; first <= '0; len <= '0; fill <= '0; pack <= '0; top <= '0; n_edges <= '0;
        end
        if (rst) begin
            we <= 1'b0; twe <= 1'b0; flush <= 1'b0; err <= '0; n_edges <= '0;
        end
    end

    // ---- engines
    logic [P-1:0]               job_v, job_rdy, tq, tt, tg, tv, tvt, bq, bg, bv, res_v, res_rdy;
    logic [P-1:0][IDW-1:0]      ta, res_u;
    logic [P-1:0][BW+LEN-1:0]   td;
    logic [P-1:0][BW-1:0]       ba;
    logic [P-1:0][5:0]          bt, bvt;
    logic [P-1:0][DW-1:0]       bd;
    logic [P-1:0][CW-1:0]       res_n;
    logic [IDW-1:0]             next, left;                              // next vertex to hand out, results to come
    logic                       more;
    tc_banks #(.LP(LP), .LB(LB), .AW(IDW), .DW(BW + LEN), .TW(1)) u_tab (.clk, .rst, .we(twe), .wa(twa), .wd(twd), .req(tq), .ra(ta), .rt(tt), .gnt(tg),
                                                                       .v(tv), .t(tvt), .q(td));
    tc_banks #(.LP(LP), .LB(LB), .AW(BW), .DW(DW), .TW(6)) u_blk (.clk, .rst, .we, .wa, .wd, .req(bq), .ra(ba), .rt(bt), .gnt(bg),
                                                                .v(bv), .t(bvt), .q(bd));
    for (genvar p = 0; p < P; p++) begin : g_e
        tc_engine #(.IDW(IDW), .BW(BW), .KB(KB)) u_e (.clk, .rst, .job_v(job_v[p]), .job_rdy(job_rdy[p]), .job_u(next),
            .tq(tq[p]), .ta(ta[p]), .tt(tt[p]), .tg(tg[p]), .tv(tv[p]), .tvt(tvt[p]), .t_start(td[p][LEN +: BW]), .t_len(td[p][LEN-1:0]),
            .bq(bq[p]), .ba(ba[p]), .bt(bt[p]), .bg(bg[p]), .bv(bv[p]), .bvt(bvt[p]), .bd(bd[p]),
            .res_v(res_v[p]), .res_rdy(res_rdy[p]), .res_u(res_u[p]), .res_n(res_n[p]));
    end
    assign job_v = more ? job_rdy & (~job_rdy + 1'b1) : '0;

    // ---- results
    logic [P-1:0]   above, pick, sel;
    logic [IDW-1:0] ou;
    logic [CW-1:0]  on;
    wire            ofree = !m_valid || m_ready;
    assign pick    = |(res_v & above) ? res_v & above : res_v;
    assign sel     = pick & (~pick + 1'b1);
    assign res_rdy = ofree ? sel : '0;
    always_comb begin
        ou = '0;
        on = '0;
        for (int p = 0; p < P; p++) begin
            ou = ou | ({IDW{sel[p]}} & res_u[p]);
            on = on | ({CW{sel[p]}} & res_n[p]);
        end
    end
    always_ff @(posedge clk) begin
        if (ofree) begin
            m_valid  <= |res_v;
            m_vertex <= ou;
            m_count  <= on;
            m_last   <= left == 1;
            if (|res_v) begin
                above <= ~(sel | (sel - 1'b1));
                left  <= left - 1'b1;
            end
        end
        if (m_valid && m_ready) total <= total + 32'(m_count);
        if (|(job_v & job_rdy)) begin
            next <= next + 1'b1;
            more <= next != n_vertices - 1'b1;
        end
        case (st)
            S_IDLE, S_LOAD: if (take) begin
                st   <= s_last && s_end ? S_WAIT : S_LOAD;
                done <= 1'b0;
                if (st == S_IDLE) total <= '0;
            end
            S_WAIT: begin                                                // the loader takes in the last beat
                st         <= S_CHECK;
                n_vertices <= u[IDW-1:0];
            end
            S_CHECK: begin                                               // the last writes happen now
                next <= '0;
                left <= n_vertices;
                if (|err || {1'b0, top} >= u) begin
                    st   <= S_IDLE;
                    done <= 1'b1;
                end else begin
                    st   <= S_RUN;
                    more <= 1'b1;
                end
            end
            default: if (m_valid && m_ready && m_last) begin
                st   <= S_IDLE;
                done <= 1'b1;
            end
        endcase
        if (rst) begin
            st <= S_IDLE; done <= 1'b0; more <= 1'b0; m_valid <= 1'b0; above <= '0; total <= '0; n_vertices <= '0;
        end
    end
endmodule
