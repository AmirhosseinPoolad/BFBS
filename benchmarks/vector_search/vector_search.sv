// vector_search: k nearest neighbours of a query among embedding vectors held on chip, inverted-file index (IVF-flat), exact scores.
//
//   q_* -> query buffer (two) ----> E engines, each: element memory -> W products -> adder tree -> sum over C clocks -> score
//   l_* -> element and slot memories   -> tag filter -> K best (systolic chain) --> merge tree -> m_*, or the lists to scan next
//
// Vectors: N = W*C signed 16-bit elements, C = BEATS+1 clocks (shorter vectors are filled up with zeros). A vector lives in a slot,
// slot = E*row + engine, rows 0 .. AD/C-1. Each slot also has a live bit, a tag and the squared length, which is computed while loading.
// Scores, exact, smaller is better:   metric 0: -(q . x)      metric 1: |q - x|^2 = |q|^2 + |x|^2 - 2 (q . x)
//   Equal scores are ordered by slot, the smaller one first. (Cosine similarity: load normalised vectors, use metric 0.)
//
// Search of one list: all live slots in the rows of the list whose tag matches, (tag & mask) == (value & mask), give the K' best.
// Search by index (ivf): the live slots of rows 0 .. CROWS-1 are the centroids. The best PROBES of them, tags ignored, name the lists that are
//   scanned: the centroid in slot s stands for list s. If fewer centroids are live, all are taken. A slot in two of the lists is found twice.
//
// l_*: one header, then for an insertion N/4 words of four elements, the first one lowest.
//   header: [31:0] slot, [39:32] tag, [63] delete (no words follow).  An insertion replaces what the slot held.
// q_*: one header, then N/4 words as above.
//   header: [15:0] list, [23:16] K'-1, [31:24] PROBES-1, [39:32] tag value, [47:40] tag mask, [48] metric, [49] ivf.
// m_*: the results of a query in ascending order, min(K', slots found) of them, m_last with the final one. A query that finds nothing
//   answers with one word that has m_hit = 0, slot and score 0; m_hit is 1 otherwise. Queries are answered in order.
//
// Order: a search and the transfer of a vector (header to last word) exclude each other; a search lasts until the clock after its m_last is taken. A query is
//   waiting from the clock after its last word. When it waits and no transfer or search is under way, a header offered on l_* goes first,
//   unless a vector or deletion was the last thing done; so a waiting query is passed by one vector at most, and a vector by one query. A search
//   sees exactly the insertions and deletions taken before it. One more query can be loaded during a search.
//
// Host port: a transfer when cfg_valid && cfg_ready; ready only if nothing is running, waiting, partly loaded or offered on l_* or q_*.
//   Reads answer with cfg_rvalid 2 clocks later.
//   address [16] = 0: registers  0 BEATS (0..CM-1)   1 CROWS (0..AD)   2 CLEAR, write only: deletes all vectors in AD clocks
//   address [16] = 1: list table, word [15:0]: {rows [31:16], first row [15:0]}, rows may be 0
//   A field wider than its range must be written within it. Other registers read as 0. BEATS must only be changed while no vector is live.
// Reset clears the registers, drops everything under way and deletes all vectors, which takes AD clocks with l_ready low. The list table is kept,
//   with every write taken before the reset; transfers in a clock with rst high have no effect.
// Limits: lists and centroids must end within row AD/C-1; the slots of the centroids must be below NL.
// Timing: a list search takes rows*C + E + K + log2(W) + log2(E) + 12 clocks from its start to the first result (one less if it finds nothing),
//   then gives one result per clock. An indexed search spends 5 clocks + rows*C on each list, after a coarse scan.
//
// Parameters: E, W, AD, CM, K, NL powers of two; E >= 2, W >= 4, K >= 2, CM <= AD, AD <= 32768, NL <= 65536, NL <= E*AD, K <= 256.
module vector_search #(
    parameter int E  = 16,          // engines
    parameter int W  = 64,          // elements per engine and clock
    parameter int AD = 16384,       // words of W elements per engine
    parameter int CM = 16,          // largest number of clocks per vector
    parameter int K  = 32,          // largest number of results, and of lists per query
    parameter int NL = 1024         // lists
) (
    input  logic                    clk,
    input  logic                    rst,        // synchronous

    input  logic                    cfg_valid,
    output logic                    cfg_ready,
    input  logic                    cfg_we,
    input  logic [16:0]             cfg_addr,
    input  logic [31:0]             cfg_wdata,
    output logic                    cfg_rvalid,
    output logic [31:0]             cfg_rdata,

    input  logic                    l_valid,
    output logic                    l_ready,
    input  logic [63:0]             l_data,

    input  logic                    q_valid,
    output logic                    q_ready,
    input  logic [63:0]             q_data,

    output logic                    m_valid,
    input  logic                    m_ready,
    output logic                    m_hit,
    output logic                    m_last,
    output logic [31:0]             m_slot,
    output logic [47:0]             m_score
);
    localparam int G   = W/4;                       // words of the streams per clock of an engine
    localparam int EB  = $clog2(E);
    localparam int LW  = $clog2(W);
    localparam int RW  = $clog2(AD);
    localparam int CW  = (CM > 1) ? $clog2(CM) : 1;
    localparam int GB  = $clog2(G);
    localparam int NB  = $clog2(CM*G) + 1;          // word counter of a vector
    localparam int KB  = $clog2(K);
    localparam int LB  = $clog2(NL);
    localparam int DW  = 32 + LW + $clog2(CM);      // inner product
    localparam int SW  = DW + 1;                    // score
    localparam int IW  = 1 + SW + RW;               // item of a chain: {empty, score with the sign bit inverted, row}
    localparam int JW  = IW + EB;                   // the same with the engine
    localparam int TA  = LW + 4;                    // clocks from an address to the finished inner product
    localparam int TC  = E + TA + 1;                // length of the delay line of the control signals
    localparam int TD  = E + TA + K;                // clocks from the last address until all chains are sorted

    // ------------------------------------------------------------------------------------------------ sequencer: declarations
    typedef enum logic [3:0] {CLEAR, IDLE, LOOK0, LOOK1, LOOK2, LOOK3, LOOK4, SCAN, DRAIN, MERGE, FLUSH} state_t;
    state_t             state;
    logic [CW-1:0]      beats;
    logic [RW:0]        crows;
    logic               start, finish;
    logic               quiet;                      // nothing under way or offered
    logic               lastv;                      // the last thing done was a vector or a deletion
    logic               lmid;                       // inside a vector
    logic [1:0]         full;                       // query buffer holds a complete query
    logic               rq, wq;                     // query read, query written
    logic               qmid;

    assign start     = state == IDLE && !lmid && full[rq] && (lastv || !l_valid);
    assign quiet     = state == IDLE && !lmid && full == '0 && !qmid && !l_valid && !q_valid;
    assign cfg_ready = quiet;
    assign l_ready   = lmid || (state == IDLE && !(full[rq] && lastv));

    // ------------------------------------------------------------------------------------------------ host port
    logic               cwr, clr;
    logic [31:0]        tmem [0:NL-1];              // list table
    logic [31:0]        tq;
    logic [LB-1:0]      ta;
    logic               hr1, ht1;
    logic [31:0]        hq1;
    assign cwr = cfg_valid && cfg_ready && cfg_we;
    assign clr = cwr && cfg_addr == 17'd2;

    always_ff @(posedge clk) begin
        if (cwr && cfg_addr[16] && !rst) tmem[cfg_addr[LB-1:0]] <= cfg_wdata;
        tq  <= tmem[ta];
        ht1 <= cfg_addr[16];
        hq1 <= (cfg_addr == 17'd0) ? 32'(beats) : (cfg_addr == 17'd1) ? 32'(crows) : '0;
        cfg_rdata <= ht1 ? tq : hq1;
        if (rst) begin
            beats      <= '0;
            crows      <= '0;
            hr1        <= 1'b0;
            cfg_rvalid <= 1'b0;
        end else begin
            hr1        <= cfg_valid && cfg_ready && !cfg_we;
            cfg_rvalid <= hr1;
            if (cwr && cfg_addr == 17'd0) beats <= cfg_wdata[CW-1:0] & CW'(CM - 1);
            if (cwr && cfg_addr == 17'd1) crows <= cfg_wdata[RW:0];
        end
    end

    // ------------------------------------------------------------------------------------------------ query buffers
    logic [NB-1:0]      nlast;                      // number of the last word of a vector
    logic [NB-1:0]      qcnt;
    logic               qacc, qend;
    logic [1:0][49:0]   qh;                         // headers
    logic               qw1;
    logic [CW:0]        qwa;
    logic [NB-1:0]      qwn;
    logic [63:0]        qwd;
    logic               qsv, qsb;                   // squared length of a query is complete, of which buffer
    logic [DW-2:0]      qs;
    logic [1:0][DW-2:0] qn;

    assign nlast   = NB'((32'(beats) + 1)*G - 1);
    assign q_ready = !full[wq];
    assign qacc    = q_valid && q_ready;
    assign qend    = qacc && qmid && qcnt == nlast;

    always_ff @(posedge clk) begin
        if (qacc && !qmid) qh[wq] <= q_data[49:0];
        qcnt <= !qmid ? '0 : qcnt + NB'(qacc);
        qwn  <= qcnt;
        qwa  <= {wq, CW'(qcnt >> GB)};
        qwd  <= q_data;
        if (qsv) qn[qsb] <= qs;
        if (rst) begin
            qmid <= 1'b0;
            wq   <= 1'b0;
            full <= '0;
            qw1  <= 1'b0;
        end else begin
            qw1 <= qacc && qmid;
            if (qacc) qmid <= !qend;
            if (qend) wq   <= !wq;
            for (int b = 0; b < 2; b++)
                full[b] <= (full[b] && !(finish && rq == 1'(b))) || (qend && wq == 1'(b));
        end
    end
    vs_square #(.OW(DW-1), .UW(1)) qsq (.clk, .rst, .v(qacc && qmid), .first(qcnt == '0), .last(qend), .d(q_data), .u(wq), .ov(qsv), .q(qs), .ou(qsb));

    // ------------------------------------------------------------------------------------------------ loading of vectors
    logic               lacc, lhead, lend;
    logic [NB-1:0]      lcnt, lw1n;
    logic [RW+EB-1:0]   lslot;
    logic [7:0]         ltag;
    logic               lh1;
    logic [RW-1:0]      mr;                         // row * C
    logic [RW-1:0]      lbase;
    logic               lw1;
    logic [63:0]        lw1d;
    logic [EB-1:0]      lw1e;
    logic               w2v;                        // write into an element memory
    logic [EB-1:0]      w2e;
    logic [RW-1:0]      w2a;
    logic [NB-1:0]      w2n;
    logic [63:0]        w2d;
    logic               lsv, lsl;                   // write of a slot: live
    logic [RW+EB-1:0]   lss;
    logic [7:0]         lst;
    logic [DW-2:0]      lsn;
    logic               sw2v, sw2all;               // the same, or the sweep
    logic [RW+EB-1:0]   sw2s;
    logic [DW+7:0]      sw2d;                       // {live, tag, squared length}
    logic [RW-1:0]      swp;

    assign lacc  = l_valid && l_ready;
    assign lhead = lacc && !lmid;
    assign lend  = lacc && lmid && lcnt == nlast;

    always_ff @(posedge clk) begin
        if (lhead) begin
            lslot <= l_data[RW+EB-1:0];
            ltag  <= l_data[39:32];
        end
        lcnt <= !lmid ? '0 : lcnt + NB'(lacc);
        if (lh1) lbase <= mr;
        lw1n <= lcnt;
        lw1d <= l_data;
        lw1e <= lslot[EB-1:0];
        w2a  <= lbase + RW'(lw1n >> GB);
        w2n  <= lw1n;
        w2d  <= lw1d;
        w2e  <= lw1e;
        sw2all <= state == CLEAR;
        sw2s   <= (state == CLEAR) ? {swp, EB'(0)} : lss;
        sw2d   <= (state == CLEAR) ? '0 : {lsl, lst, lsn};
        if (rst) begin
            lmid <= 1'b0;
            lh1  <= 1'b0;
            lw1  <= 1'b0;
            w2v  <= 1'b0;
            sw2v <= 1'b0;
        end else begin
            if (lhead) lmid <= !l_data[63];
            if (lend)  lmid <= 1'b0;
            lh1  <= lhead;
            lw1  <= lacc && lmid;
            w2v  <= lw1;
            sw2v <= state == CLEAR || lsv;
        end
    end
    // a deletion takes the same way as the end of an insertion, so the slots are written in the order of the stream
    vs_square #(.OW(DW-1), .UW(RW+EB+9)) lsq (.clk, .rst, .v(lacc), .first(lcnt == '0), .last(lend || (lhead && l_data[63])), .d(l_data),
        .u(lmid ? {1'b1, ltag, lslot} : {1'b0, l_data[39:32], l_data[RW+EB-1:0]}), .ov(lsv), .q(lsn), .ou({lsl, lst, lss}));

    // ------------------------------------------------------------------------------------------------ sequencer
    // LOOK0 list number, LOOK1 list table, LOOK2 rows, LOOK3 address of the first row, LOOK4 decision, SCAN one address per clock
    logic               coarse;                     // scan of the centroids
    logic [RW-1:0]      sa, srow;                   // address, row
    logic [CW-1:0]      sbeat;
    logic [RW:0]        left;                       // rows left
    logic [RW-1:0]      base;
    logic [KB:0]        np, found;                  // lists to scan, lists chosen
    logic [KB-1:0]      pi;                         // list being scanned
    logic               plast;
    logic [LB-1:0]      pmem [0:K-1];               // lists chosen by the coarse scan
    logic [LB-1:0]      pq;
    logic [$clog2(TD+1)-1:0] dcnt;
    logic [49:0]        h;                          // header of the running query
    logic               flush, merging;

    // Merge tree as a heap: node n takes the smaller item of 2n and 2n+1, the chains are E .. 2E-1. A chain that has run out gives empty
    // items, which are larger than all others, so an empty item at the root means that nothing is left.
    logic [2*E-1:1][JW-1:0] item;
    logic [2*E-1:1]     iv, pop;
    logic [KB:0]        rcnt;                       // items taken from the root
    logic               rempty, cend;
    logic               hv, hlast;                  // result waiting until it is known whether another one follows
    logic [JW-1:0]      hi;
    logic               move, none;

    assign h       = qh[rq];
    assign flush   = state == FLUSH;
    assign merging = state == MERGE;
    assign plast   = (KB+1)'(pi) + (KB+1)'(1) == np;
    assign ta      = (state == IDLE) ? cfg_addr[LB-1:0] : h[49] ? pq : h[LB-1:0];
    assign finish  = m_valid && m_ready && m_last;
    assign rempty  = item[1][JW-1];
    assign cend    = merging && coarse && iv[1] && (rempty || rcnt == (KB+1)'(h[24 +: KB]));
    assign move    = hv && (!m_valid || m_ready) && (hlast || iv[1]);
    assign none    = merging && !coarse && iv[1] && rempty && rcnt == '0 && !m_valid;
    assign pop[1]  = merging && iv[1] && !rempty && (coarse || ((!hv || move) && rcnt <= (KB+1)'(h[16 +: KB])));

    always_ff @(posedge clk) begin
        mr <= RW'(((state == IDLE) ? l_data[EB +: RW] : base) * ((RW+1)'(beats) + (RW+1)'(1)));
        pq <= pmem[pi];
        if (pop[1] && coarse) pmem[rcnt[KB-1:0]] <= item[1][LB-1:0];
        if (state == LOOK2) begin
            base <= coarse ? '0 : tq[RW-1:0];
            left <= coarse ? crows : tq[16 +: RW+1];
        end
        if (state == LOOK4) begin
            sa    <= mr;
            srow  <= base;
            sbeat <= '0;
        end else if (state == SCAN) begin
            sa    <= sa + RW'(1);
            sbeat <= (sbeat == beats) ? '0 : sbeat + CW'(1);
            if (sbeat == beats) begin
                srow <= srow + RW'(1);
                left <= left - (RW+1)'(1);
            end
        end
        dcnt <= (state == DRAIN) ? dcnt + 1'b1 : '0;
        swp  <= (state == CLEAR && !rst) ? swp + RW'(1) : '0;
        rcnt <= merging ? rcnt + (KB+1)'(pop[1]) : '0;
        if (cend) found <= rcnt + (KB+1)'(pop[1]);

        if (rst) begin
            state  <= CLEAR;
            rq     <= 1'b0;
            coarse <= 1'b0;
            lastv  <= 1'b0;
        end else begin
            if (start) lastv <= 1'b0;
            else if (lend || (lhead && l_data[63])) lastv <= 1'b1;
            if (finish) rq <= !rq;
            case (state)
                CLEAR: if (&swp) state <= IDLE;
                IDLE:  if (clr) state <= CLEAR;
                       else if (start) begin
                           state  <= LOOK0;
                           coarse <= h[49];
                           pi     <= '0;
                           np     <= (KB+1)'(1);
                       end
                LOOK0: state <= LOOK1;
                LOOK1: state <= LOOK2;
                LOOK2: state <= LOOK3;
                LOOK3: state <= LOOK4;
                LOOK4: if (left != '0) state <= SCAN;
                       else begin
                           state <= plast ? DRAIN : LOOK0;
                           pi    <= pi + KB'(1);
                       end
                SCAN:  if (sbeat == beats && left == (RW+1)'(1)) begin
                           state <= plast ? DRAIN : LOOK0;
                           pi    <= pi + KB'(1);
                       end
                DRAIN: if (dcnt == $bits(dcnt)'(TD - 1)) state <= MERGE;
                MERGE: if (cend || finish) state <= FLUSH;
                FLUSH: if (coarse) begin            // without any centroid the answer is that of an empty search
                           state  <= (found != '0) ? LOOK0 : MERGE;
                           coarse <= 1'b0;
                           pi     <= '0;
                           np     <= found;
                       end else state <= IDLE;
                default: state <= CLEAR;
            endcase
        end
    end

    // ------------------------------------------------------------------------------------------------ results
    always_ff @(posedge clk) begin
        if (pop[1]) begin
            hi    <= item[1];
            hlast <= rcnt == (KB+1)'(h[16 +: KB]);
        end
        if (move || none) begin
            m_hit   <= !none;
            m_last  <= none || hlast || rempty;
            m_slot  <= none ? '0 : 32'(hi[RW+EB-1:0]);
            m_score <= none ? '0 : 48'($signed({!hi[JW-2], hi[JW-3 : RW+EB]}));
        end
        if (rst) begin
            hv      <= 1'b0;
            m_valid <= 1'b0;
        end else begin
            hv      <= (pop[1] && !coarse) || (hv && !move);
            m_valid <= move || none || (m_valid && !m_ready);
        end
    end

    // ------------------------------------------------------------------------------------------------ delay line of the control signals
    // Stage 0 belongs to the address sa. Engine e runs e clocks behind engine 0, so data and control go from engine to engine.
    logic [TC:0]            cv, cfirst, clast;
    logic [TC:0][RW-1:0]    crow;
    logic [E-1:0][RW-1:0]   ca;
    logic [TC:1]            cv_r, cfirst_r, clast_r;
    logic [TC:1][RW-1:0]    crow_r;
    logic [E-1:1][RW-1:0]   ca_r;
    assign cv     = {cv_r, state == SCAN};
    assign cfirst = {cfirst_r, sbeat == '0};
    assign clast  = {clast_r, sbeat == beats};
    assign crow   = {crow_r, srow};
    assign ca     = {ca_r, sa};
    always_ff @(posedge clk) begin
        cv_r     <= rst ? '0 : cv[TC-1:0];
        cfirst_r <= cfirst[TC-1:0];
        clast_r  <= clast[TC-1:0];
        crow_r   <= crow[TC-1:0];
        ca_r     <= ca[E-2:0];
    end

    // query elements, two clocks after the address for engine 0
    logic [W-1:0][15:0]         q1;
    logic [E-1:0][W-1:0][15:0]  qp;
    always_ff @(posedge clk) qp <= {qp[E-2:0], q1};

    genvar g, e, n;
    generate for (g = 0; g < G; g = g + 1) begin : g_q
        logic [63:0] mem [0:2*(1 << CW)-1];
        always_ff @(posedge clk) begin
            if (qw1 && (qwn & NB'(G - 1)) == NB'(g)) mem[qwa] <= qwd;
            q1[4*g +: 4] <= mem[{rq, sbeat}];
        end
    end endgenerate

    // ------------------------------------------------------------------------------------------------ engines and merge tree
    generate for (e = 0; e < E; e = e + 1) begin : g_eng
        logic [IW-1:0] head;
        vs_engine #(.W(W), .AD(AD), .K(K), .DW(DW), .NB(NB)) eng (
            .clk, .rst,
            .wv(w2v && w2e == EB'(e)), .wa(w2a), .wn(w2n), .wd(w2d),
            .sv(sw2v && (sw2all || sw2s[EB-1:0] == EB'(e))), .sr(sw2s[RW+EB-1:EB]), .sd(sw2d),
            .ra(ca[e]), .q(qp[e]), .first(cfirst[e+TA-1]), .rowa(crow[e+TA-2]), .done(cv[e+TA] && clast[e+TA]), .rowk(crow[e+TA+2]),
            .qn(qn[rq]), .l2(h[48]), .tag(h[39:32]), .mask(coarse ? 8'd0 : h[47:40]),
            .flush, .pop(pop[E+e]), .head);
        assign item[E+e] = {head, EB'(e)};
        assign iv[E+e]   = merging;
    end
    for (n = 1; n < E; n = n + 1) begin : g_node
        logic load, left_first;
        assign left_first = item[2*n] <= item[2*n+1];
        assign load       = merging && iv[2*n] && iv[2*n+1] && (!iv[n] || pop[n]);
        assign pop[2*n]   = load && left_first;
        assign pop[2*n+1] = load && !left_first;
        logic          v;
        logic [JW-1:0] x;
        always_ff @(posedge clk) begin
            if (load) x <= left_first ? item[2*n] : item[2*n+1];
            if (rst || flush) v <= 1'b0;
            else              v <= load || (v && !pop[n]);
        end
        assign item[n] = x;
        assign iv[n]   = v;
    end endgenerate
endmodule

// One engine: the elements and slots of its vectors, W products per clock, scores, and the K best items in order. An item is
// {empty, score with the sign bit inverted, row}, so that unsigned comparison sorts by score and then by row, empty places last.
module vs_engine #(
    parameter int W  = 64,
    parameter int AD = 16384,
    parameter int K  = 32,
    parameter int DW = 42,
    parameter int NB = 9
) (
    input  logic                        clk, rst,
    input  logic                        wv,             // write four elements
    input  logic [$clog2(AD)-1:0]       wa,
    input  logic [NB-1:0]               wn,
    input  logic [63:0]                 wd,
    input  logic                        sv,             // write a slot: {live, tag, squared length}
    input  logic [$clog2(AD)-1:0]       sr,
    input  logic [DW+7:0]               sd,
    input  logic [$clog2(AD)-1:0]       ra,             // clock 0
    input  logic [W-1:0][15:0]          q,              // clock 2
    input  logic                        first,          // clock TA-1
    input  logic [$clog2(AD)-1:0]       rowa,           // clock TA-2
    input  logic                        done,           // clock TA
    input  logic [$clog2(AD)-1:0]       rowk,           // clock TA+2
    input  logic [DW-2:0]               qn,
    input  logic                        l2,
    input  logic [7:0]                  tag, mask,
    input  logic                        flush, pop,
    output logic [DW+1+$clog2(AD):0]    head
);
    localparam int G  = W/4;
    localparam int LW = $clog2(W);
    localparam int RW = $clog2(AD);
    localparam int IW = DW + 2 + RW;

    logic               w3;
    logic [RW-1:0]      wa3;
    logic [NB-1:0]      wn3;
    logic [63:0]        wd3;
    always_ff @(posedge clk) begin
        w3  <= wv && !rst;
        wa3 <= wa;
        wn3 <= wn;
        wd3 <= wd;
    end

    logic [W-1:0][15:0] x1, x2;
    logic [W-1:0][31:0] p3;
    logic [31+LW:0]     t;
    genvar g, i;
    generate for (g = 0; g < G; g = g + 1) begin : g_mem
        logic [63:0] mem [0:AD-1];
        always_ff @(posedge clk) begin
            if (w3 && (wn3 & NB'(G - 1)) == NB'(g)) mem[wa3] <= wd3;
            x1[4*g +: 4] <= mem[ra];
        end
    end
    for (i = 0; i < W; i = i + 1) begin : g_mul
        always_ff @(posedge clk) p3[i] <= $signed(x2[i]) * $signed(q[i]);
    end endgenerate
    always_ff @(posedge clk) x2 <= x1;
    vs_tree #(.N(W), .W(32)) tree (.clk, .d(p3), .q(t));

    logic [DW+7:0]          slots [0:AD-1];
    logic [DW+7:0]          s1, s2;
    logic signed [DW-1:0]   acc, dot;
    logic [DW-1:0]          sum;                        // |q|^2 + |x|^2
    logic                   hit1, hit2;
    logic signed [DW:0]     score;
    always_ff @(posedge clk) begin
        if (sv) slots[sr] <= sd;
        s1    <= slots[rowa];
        s2    <= s1;
        acc   <= (first ? '0 : acc) + DW'($signed(t));
        dot   <= acc;
        sum   <= l2 ? DW'(qn) + DW'(s2[DW-2:0]) : '0;
        hit1  <= done && s2[DW+7] && ((s2[DW-1 +: 8] ^ tag) & mask) == '0 && !rst;
        score <= $signed({1'b0, sum}) - (l2 ? {dot, 1'b0} : (DW+1)'(dot));
        hit2  <= hit1 && !rst;
    end

    // systolic chain: each cell keeps the smaller one of its item and the item coming in, and hands on the other
    logic [IW-1:0]          in;
    logic [K:0][IW-1:0]     hold;                       // the last one stands for the empty end
    logic [K:0][IW-1:0]     pass;
    assign in      = {!hit2, !score[DW], score[DW-1:0], rowk};
    assign pass[0] = in;
    assign hold[K] = {1'b1, (IW-1)'(0)};
    assign head    = hold[0];
    generate for (i = 0; i < K; i = i + 1) begin : g_cell
        logic [IW-1:0] a, b;
        logic          less;
        assign less = pass[i] < a;
        always_ff @(posedge clk) begin
            if (rst || flush) a <= {1'b1, (IW-1)'(0)};
            else if (pop)     a <= hold[i+1];
            else if (less)    a <= pass[i];
            b <= less ? a : pass[i];
            if (rst) b[IW-1] <= 1'b1;
        end
        assign hold[i]   = a;
        assign pass[i+1] = b;
    end endgenerate
endmodule

// Sum of the squares of four elements per clock, from first to last; the result with the user bits of the last word 3 clocks after it
module vs_square #(
    parameter int OW = 41,
    parameter int UW = 1
) (
    input  logic            clk, rst,
    input  logic            v, first, last,
    input  logic [63:0]     d,
    input  logic [UW-1:0]   u,
    output logic            ov,
    output logic [OW-1:0]   q,
    output logic [UW-1:0]   ou
);
    logic [3:0][31:0]   p;
    logic [33:0]        s;
    logic [2:1]         vr, fr, lr;
    logic [2:1][UW-1:0] ur;
    always_ff @(posedge clk) begin
        for (int i = 0; i < 4; i++) p[i] <= $signed(d[16*i +: 16]) * $signed(d[16*i +: 16]);
        s  <= 34'(p[0]) + 34'(p[1]) + 34'(p[2]) + 34'(p[3]);
        fr <= {fr[1], first};
        ur <= {ur[1], u};
        ou <= ur[2];
        if (vr[2]) q <= (fr[2] ? '0 : q) + OW'(s);
        if (rst) begin
            vr <= '0;
            lr <= '0;
            ov <= 1'b0;
        end else begin
            vr <= {vr[1], v};
            lr <= {lr[1], v && last};
            ov <= lr[2];
        end
    end
endmodule

// Sum of N = 2^n signed numbers, n clocks
module vs_tree #(
    parameter int N = 8,
    parameter int W = 32
) (
    input  logic                       clk,
    input  logic [N-1:0][W-1:0]        d,
    output logic [W+$clog2(N)-1:0]     q
);
    generate if (N == 1) begin : g_one
        assign q = d;
    end else begin : g_add
        logic [N/2-1:0][W:0] s;
        always_ff @(posedge clk)
            for (int i = 0; i < N/2; i++) s[i] <= (W+1)'($signed(d[2*i])) + (W+1)'($signed(d[2*i+1]));
        vs_tree #(.N(N/2), .W(W+1)) next (.clk, .d(s), .q);
    end endgenerate
endmodule
