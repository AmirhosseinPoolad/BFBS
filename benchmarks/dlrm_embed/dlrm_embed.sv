// dlrm_embed: recommendation model inference (DLRM) with on-chip embedding tables.
//
// A query is P dense features (int8) and, for each of NT tables, a bag of 0..256 row indices.
// The engine returns the logit of the top network and its calibrated probability.
//
//   sparse indices -> NT embedding tables -> sum of the rows of the bag -> rescale -> v[1..NT]
//   dense features -> bottom network P -> HB -> D                                 -> v[0]
//   v[0..NT]       -> dot products of all NV*(NV-1)/2 pairs (NV = NT+1) -> rescale
//   {dot products, v[0]} -> top network -> H1 -> H2 -> 1 -> logit -> calibration table
//
// Embedding tables   one memory of 2^ROW_AW rows of D bytes per table, read in parallel, one row per
//                    clock and table. Sums are 16 bits, so a bag of 256 rows cannot overflow.
// Dot products       the NV vectors pass NU = NT/2 units with a delay line. Unit u multiplies each
//                    vector by the one u+1 places earlier; on a ring of an odd number of vectors the
//                    distances 1..NU meet every pair once. Result word w (0..NV-1), byte u, is
//                    v[(w+NU) % NV] . v[(w+NU-1-u) % NV].
// Networks           one engine of P x P multipliers runs the layers of both networks in blocks of
//                    P inputs and P outputs. The two networks of different queries alternate on it.
//                    Inputs of the first top layer: the dot words in order, zeros up to a multiple
//                    of P, then v[0].
// Rescaling          y = sat((x * mult + 2^(shift-1)) >> shift), no rounding term for shift 0; int8
//                    everywhere except the logit, which is 11 bits. relu replaces negative results by 0.
//
// Two queries share the vector and dot-product buffers. Results leave in the order of the queries.
//
// Query stream (in_valid/in_ready)
//   in_sparse=0  8 dense features, the first in in_data[7:0]; P/8 beats per query, anywhere in it
//   in_sparse=1  in_count (0..4) indices for table in_table, 16 bits each, the first in in_data[15:0];
//                beats of the tables may come in any order and a bag may use many beats
//   in_last      last beat of the query (either kind)
// Result stream (out_valid/out_ready): out_logit (signed), out_prob (contents of the calibration
//   table at the logit).
// Configuration, only while idle is high; kept over rst. 32-bit words, cfg_sel:
//   0 embedding   cfg_addr = {table, row, word}; the row is stored with its last word, send in order
//   1 weights     cfg_addr = {output, address, word}, output 0..P-1 within a block; P bytes for the P
//                 inputs of a block, stored with the last word. The address has $clog2(weight
//                 blocks) bits (7 at the default size, 66 blocks) and counts the blocks in the
//                 order of use: layers bottom 1, 2, top 1, 2, 3; output blocks; input blocks.
//   2 bias        cfg_addr = {output block (counted over all layers), output 0..P-1}, 24 bits signed
//   3 rescaling   cfg_addr = 0..4 layers, 5 dot products, 16+t table t;
//                 cfg_data = {relu, 2'b0, shift[4:0], 7'b0, mult[16:0]}, relu for layers only
//   4 calibration cfg_addr = logit as an 11-bit pattern, 16 bits of data
//
// Restrictions: P 8 or 16; D a power of 2 >= P; HB, H1, H2 multiples of P; NT a power of 2, 4..16, NT/2 <= P;
//   the largest of HB, H1, H2 at least 2P; 4 <= ROW_AW <= 16 (upper index bits are ignored);
//   $clog2(NT) + ROW_AW + $clog2(D/4) <= 24 (cfg_addr); at most 1023 inputs per layer (accumulator).

// ------------------------------------------------------------------- rescaling, 4 clocks
module dl_rescale #(parameter int XW = 16, parameter int OW = 8) (
    input  logic                 clk,
    input  logic signed [XW-1:0] x,
    input  logic [16:0]          mult,
    input  logic [4:0]           shift,
    output logic signed [OW-1:0] y
);
    localparam int PW = XW + 18;
    logic signed [PW-1:0] p;
    logic signed [PW:0]   r, q;
    logic [4:0]           s1, s2;
    logic [31:0]          half;
    assign half = (32'd1 << s1) >> 1;
    always_ff @(posedge clk) begin
        p  <= x * $signed({1'b0, mult});
        s1 <= shift;
        r  <= p + $signed({1'b0, half});
        s2 <= s1;
        q  <= r >>> s2;
        y  <= (q[PW:OW-1] == '0 || &q[PW:OW-1]) ? q[OW-1:0] : {q[PW], {(OW-1){!q[PW]}}};
    end
endmodule


// ------------------------------------------------------------------- dot product, 1 + log2(N) clocks
module dl_dot #(parameter int N = 16, localparam int LN = $clog2(N), localparam int SW = 16 + LN) (
    input  logic                 clk,
    input  logic [N-1:0][7:0]    a, b,
    output logic signed [SW-1:0] sum
);
    logic [N-1:0][15:0] p;
    for (genvar i = 0; i < N; i++) begin : g_mul
        always_ff @(posedge clk) p[i] <= $signed(a[i]) * $signed(b[i]);
    end
    for (genvar l = 1; l <= LN; l++) begin : g_lev
        logic [(N>>l)-1:0][15+l:0] s;
        for (genvar i = 0; i < (N >> l); i++) begin : g_add
            if (l == 1) begin : g_first
                always_ff @(posedge clk) s[i] <= (16+l)'($signed(p[2*i])) + (16+l)'($signed(p[2*i+1]));
            end else begin : g_next
                always_ff @(posedge clk) s[i] <= (16+l)'($signed(g_lev[l-1].s[2*i])) + (16+l)'($signed(g_lev[l-1].s[2*i+1]));
            end
        end
    end
    assign sum = $signed(g_lev[LN].s[0]);
endmodule


// ------------------------------------------------------------------- one embedding table with its bag
module dl_table #(
    parameter int D      = 32,
    parameter int ROW_AW = 16,
    parameter int FAW    = 9
) (
    input  logic                clk,
    input  logic                rst,
    input  logic                we,                 // table load
    input  logic [ROW_AW-1:0]   waddr,
    input  logic [D*8-1:0]      wdata,
    input  logic                push,               // index queue
    input  logic [67:0]         push_d,             // {end of query, count, 4 indices}
    output logic                room,
    output logic                full,               // sum of the current query is complete
    input  logic                take,
    output logic [D-1:0][15:0]  acc
);
    logic [67:0]       fm [0:(1<<FAW)-1];
    logic [67:0]       fq;
    logic [FAW-1:0]    fw, fr;
    logic [FAW:0]      fn;
    logic              fq_v, fpop, use_q;
    assign fpop = (fn != 0) && (!fq_v || use_q);
    always_ff @(posedge clk) begin
        if (push) fm[fw] <= push_d;
        if (fpop) fq <= fm[fr];
        fw   <= fw + FAW'(push);
        fr   <= fr + FAW'(fpop);
        fn   <= fn + (FAW+1)'(push) - (FAW+1)'(fpop);
        fq_v <= fpop || (fq_v && !use_q);
        room <= (fn < (FAW+1)'((1 << FAW) - 4));
        if (rst) begin
            fw   <= '0;
            fr   <= '0;
            fn   <= '0;
            fq_v <= 1'b0;
            room <= 1'b0;
        end
    end

    // one index per clock; after the end of a query wait until its sum is taken
    logic              hold, go, v1, v2, v3, e1, e2, e3;
    logic [1:0]        k;
    logic [2:0]        cnt;
    logic [15:0]       idx;
    assign cnt   = fq[66:64];
    assign go    = fq_v && !hold;
    assign use_q = go && (cnt == 0 || {1'b0, k} == cnt - 1'b1);
    assign idx   = fq[16*k +: 16];

    logic [D*8-1:0]    mem [0:(1<<ROW_AW)-1];
    logic [D*8-1:0]    rq;
    logic [D-1:0][7:0] row;
    logic [ROW_AW-1:0] ra;
    always_ff @(posedge clk) begin
        if (we) mem[waddr] <= wdata;
        rq  <= mem[ra];
        ra  <= idx[ROW_AW-1:0];
        row <= rq;
    end
    always_ff @(posedge clk) begin
        if (go) k <= use_q ? 2'd0 : k + 1'b1;
        v1 <= go && (cnt != 0);
        v2 <= v1;
        v3 <= v2;
        e1 <= use_q && fq[67];
        e2 <= e1;
        e3 <= e2;
        if (use_q && fq[67]) hold <= 1'b1;
        if (e3) full <= 1'b1;
        for (int i = 0; i < D; i++) if (v3) acc[i] <= acc[i] + 16'($signed(row[i]));
        if (take) begin
            hold <= 1'b0;
            full <= 1'b0;
            acc  <= '0;
        end
        if (rst) begin
            k    <= '0;
            {v1, v2, v3, e1, e2, e3} <= '0;
            hold <= 1'b0;
            full <= 1'b0;
            acc  <= '0;
        end
    end
endmodule


// ------------------------------------------------------------------- all pairs of dot products
module dl_pairs #(
    parameter int NT = 16,
    parameter int D  = 32,
    localparam int NU = NT/2,
    localparam int WW = $clog2(NT+1)
) (
    input  logic                  clk,
    input  logic                  rst,
    input  logic                  v,                // x is a vector; w its result word
    input  logic                  w_v,              // the delay line holds the NU vectors before x
    input  logic [WW-1:0]         w,
    input  logic                  slot,
    input  logic [D-1:0][7:0]     x,
    input  logic [16:0]           mult,
    input  logic [4:0]            shift,
    output logic                  o_v,
    output logic                  o_slot,
    output logic [WW-1:0]         o_w,
    output logic [NU-1:0][7:0]    o
);
    localparam int LAT = 1 + $clog2(D) + 4;
    logic [NU-1:0][D-1:0][7:0]    dl;
    logic [LAT-1:0]               tv, ts;
    logic [LAT-1:0][WW-1:0]       tw;
    always_ff @(posedge clk) begin
        if (v) dl <= {dl[NU-2:0], x};
        tv <= {tv[LAT-2:0], w_v};
        ts <= {ts[LAT-2:0], slot};
        tw <= {tw[LAT-2:0], w};
        if (rst) tv <= '0;
    end
    for (genvar u = 0; u < NU; u++) begin : g_unit
        logic signed [16+$clog2(D)-1:0] s;
        dl_dot #(.N(D)) u_dot (.clk(clk), .a(x), .b(dl[u]), .sum(s));
        dl_rescale #(.XW(16+$clog2(D)), .OW(8)) u_rs (.clk(clk), .x(s), .mult(mult), .shift(shift), .y(o[u]));
    end
    assign o_v    = tv[LAT-1];
    assign o_slot = ts[LAT-1];
    assign o_w    = tw[LAT-1];
endmodule


// ------------------------------------------------------------------- top
module dlrm_embed #(
    parameter int NT     = 16,                      // tables
    parameter int ROW_AW = 16,                      // log2 rows per table
    parameter int D      = 32,                      // embedding dimension
    parameter int P      = 16,                      // engine: P inputs x P outputs per clock
    parameter int HB     = 64,                      // hidden units, bottom network
    parameter int H1     = 64,                      // hidden units, top network
    parameter int H2     = 32
) (
    input  logic               clk,
    input  logic               rst,
    input  logic               cfg_valid,
    input  logic [2:0]         cfg_sel,
    input  logic [23:0]        cfg_addr,
    input  logic [31:0]        cfg_data,
    output logic               idle,
    input  logic               in_valid,
    output logic               in_ready,
    input  logic               in_sparse,
    input  logic               in_last,
    input  logic [3:0]         in_table,
    input  logic [2:0]         in_count,
    input  logic [63:0]        in_data,
    output logic               out_valid,
    input  logic               out_ready,
    output logic signed [10:0] out_logit,
    output logic [15:0]        out_prob
);
    localparam int NV  = NT + 1;
    localparam int NU  = NT / 2;
    localparam int LT  = $clog2(NT);
    localparam int WW  = $clog2(NV);
    localparam int LP  = $clog2(P);
    localparam int R   = P / NU;                    // dot words per input block
    localparam int LR  = $clog2(R);
    localparam int NDB = (NV + R - 1) / R;          // input blocks with dot products
    localparam int DB  = D / P;
    // blocks per layer: 0, 1 bottom, 2..4 top
    localparam int I1 = HB/P, I2 = NDB + DB, I3 = H1/P, I4 = H2/P;
    localparam int O0 = HB/P, O1 = DB,       O2 = H1/P, O3 = H2/P;
    localparam int NW = O0 + O1*I1 + O2*I2 + O3*I3 + I4;        // weight blocks
    localparam int NB = O0 + O1 + O2 + O3 + 1;                  // output blocks
    localparam int W_TOP = O0 + O1*I1, B_TOP = O0 + O1;
    localparam int WAW = $clog2(NW), BAW = $clog2(NB);
    localparam int CW  = 8;                                     // block counters
    localparam int AAW = $clog2(HB > H1 ? (HB > H2 ? HB/P : H2/P) : (H1 > H2 ? H1/P : H2/P)) + 1;
    localparam int EW  = $clog2(D/4), PWB = $clog2(P/4);        // configuration words per row, per block
    localparam int QAW = 5;                                     // dense queue

    // ------------------------------------------------------------ configuration
    logic                  c_v;
    logic [2:0]            c_sel;
    logic [23:0]           c_a;
    logic [31:0]           c_d;
    logic [D/4-1:0][31:0]  c_row, c_rown;           // words collected for a row or a block of weights
    logic                  c_rowend, c_wend;
    logic [4:0][16:0]      lm;
    logic [4:0][4:0]       ls;
    logic [4:0]            lr;
    logic [NT-1:0][16:0]   pm;
    logic [NT-1:0][4:0]    ps;
    logic [16:0]           dm;
    logic [4:0]            ds;
    logic [P/4-1:0][31:0]  c_wt, c_wtn;
    always_comb begin
        c_rown = c_row;
        c_rown[c_a[EW-1:0]] = c_d;
        c_wtn = c_wt;
        c_wtn[c_a[PWB-1:0]] = c_d;
    end
    assign c_rowend = c_v && c_sel == 3'd0 && (&c_a[EW-1:0]);
    assign c_wend   = c_v && c_sel == 3'd1 && (&c_a[PWB-1:0]);
    always_ff @(posedge clk) begin
        c_v   <= cfg_valid;
        c_sel <= cfg_sel;
        c_a   <= cfg_addr;
        c_d   <= cfg_data;
        if (c_v && c_sel == 3'd0) c_row <= c_rown;
        if (c_v && c_sel == 3'd1) c_wt <= c_wtn;
        if (c_v && c_sel == 3'd3) begin
            for (int i = 0; i < 5; i++) if (c_a[4:0] == 5'(i)) begin
                lm[i] <= c_d[16:0];
                ls[i] <= c_d[28:24];
                lr[i] <= c_d[31];
            end
            if (c_a[4:0] == 5'd5) begin
                dm <= c_d[16:0];
                ds <= c_d[28:24];
            end
            for (int i = 0; i < NT; i++) if (c_a[4:0] == 5'(16 + i)) begin
                pm[i] <= c_d[16:0];
                ps[i] <= c_d[28:24];
            end
        end
    end

    // ------------------------------------------------------------ query input
    // cX counts queries modulo 4 at the end of a stage; bit 0 is the buffer slot
    logic [1:0]            cB, cPs, cPd, cIs, cId, cT;
    logic [NT-1:0]         t_room, t_full, t_take;
    logic [NT-1:0][D-1:0][15:0] t_acc;
    logic                  take_in, dense_push, dense_pop, dense_room;
    logic [P*8-1:0]        dense_n;
    logic [P*8-1:0]        dmem [0:(1<<QAW)-1];
    logic [P*8-1:0]        dq;
    logic [QAW-1:0]        dw, dr;
    logic [QAW:0]          dn;
    logic [LP-1:0]         dbeat;                   // beats of dense features so far
    logic [7:0]            inflight;
    logic                  partial, out_take;
    assign in_ready   = (&t_room) && dense_room;
    assign take_in    = in_valid && in_ready;
    assign dense_push = take_in && !in_sparse && dbeat == LP'(P/8 - 1);
    if (P == 8) begin : g_d8
        assign dense_n = in_data;
    end else begin : g_dw
        logic [63:0] dsh;
        always_ff @(posedge clk) if (take_in && !in_sparse) dsh <= in_data;
        assign dense_n = {in_data, dsh};
    end
    always_ff @(posedge clk) begin
        if (dense_push) dmem[dw] <= dense_n;
        dq <= dmem[dr];
        dw <= dw + QAW'(dense_push);
        dr <= dr + QAW'(dense_pop);
        dn <= dn + (QAW+1)'(dense_push) - (QAW+1)'(dense_pop);
        dense_room <= (dn < (QAW+1)'((1 << QAW) - 2));
        if (take_in && !in_sparse) dbeat <= dense_push ? '0 : dbeat + 1'b1;
        if (take_in) partial <= !in_last;
        inflight <= inflight + 8'(take_in && in_last) - 8'(out_take);
        if (rst) begin
            dw <= '0;
            dr <= '0;
            dn <= '0;
            dbeat <= '0;
            dense_room <= 1'b0;
            partial <= 1'b0;
            inflight <= '0;
        end
    end
    assign idle = !partial && inflight == 0;

    for (genvar t = 0; t < NT; t++) begin : g_tab
        logic hit;
        assign hit = in_sparse && in_table == 4'(t);
        dl_table #(.D(D), .ROW_AW(ROW_AW)) u_tab (
            .clk(clk), .rst(rst),
            .we(c_rowend && c_a[EW+ROW_AW +: LT] == LT'(t)), .waddr(c_a[EW +: ROW_AW]), .wdata(c_rown),
            .push(take_in && (hit || in_last)), .push_d({in_last, hit ? in_count : 3'd0, in_data}),
            .room(t_room[t]), .full(t_full[t]), .take(t_take[t]), .acc(t_acc[t]));
    end

    // ------------------------------------------------------------ rescale the sums, one table per clock
    localparam int PL = 5;                          // selection register + rescaling
    logic [LT-1:0]         rt;
    logic                  p_go;
    logic [D-1:0][15:0]    p_x;
    logic [16:0]           p_m;
    logic [4:0]            p_s;
    logic [D-1:0][7:0]     p_y;
    logic [PL-1:0]         p_v, p_sl;
    logic [PL-1:0][LT-1:0] p_t;
    logic [D*8-1:0]        vmem [0:2*NT-1];
    assign p_go = t_full[rt] && (cPs - cT) != 2'd2;
    always_comb begin
        t_take = '0;
        t_take[rt] = p_go;
    end
    for (genvar i = 0; i < D; i++) begin : g_prs
        dl_rescale #(.XW(16), .OW(8)) u_rs (.clk(clk), .x(p_x[i]), .mult(p_m), .shift(p_s), .y(p_y[i]));
    end
    always_ff @(posedge clk) begin
        p_x  <= t_acc[rt];
        p_m  <= pm[rt];
        p_s  <= ps[rt];
        p_v  <= {p_v[PL-2:0], p_go};
        p_sl <= {p_sl[PL-2:0], cPs[0]};
        p_t  <= {p_t[PL-2:0], rt};
        if (p_go) rt <= rt + 1'b1;
        if (p_go && (&rt)) cPs <= cPs + 1'b1;
        if (p_v[PL-1]) vmem[{p_sl[PL-1], p_t[PL-1]}] <= p_y;
        if (p_v[PL-1] && (&p_t[PL-1])) cPd <= cPd + 1'b1;
        if (rst) begin
            p_v <= '0;
            rt  <= '0;
            cPs <= '0;
            cPd <= '0;
        end
    end

    // ------------------------------------------------------------ pair products
    logic [2*DB-1:0][P*8-1:0] v0;                   // output of the bottom network, DB blocks per slot
    logic [WW:0]           fi;                      // NV vectors, then the first NU again
    logic [WW-1:0]         fa;
    logic                  f_go, f_end, f1_v, f1_z, f1_wv, f1_sl, f2_v, f2_wv, f2_sl;
    logic [WW-1:0]         f1_w, f2_w;
    logic [D*8-1:0]        vq, v0q, f2_x;
    logic                  o_v, o_slot;
    logic [WW-1:0]         o_w;
    logic [NU-1:0][7:0]    o_d;
    assign f_go  = (cB != cIs) && (cPd != cIs);
    assign f_end = (fi == (WW+1)'(NV + NU - 1));
    assign fa    = (fi >= (WW+1)'(NV)) ? WW'(fi - (WW+1)'(NV)) : WW'(fi);
    always_ff @(posedge clk) begin
        vq    <= vmem[{cIs[0], LT'(fa - 1'b1)}];
        v0q   <= cIs[0] ? v0[2*DB-1:DB] : v0[DB-1:0];
        f1_v  <= f_go;
        f1_z  <= (fa == 0);
        f1_wv <= f_go && fi >= (WW+1)'(NU);
        f1_w  <= WW'(fi - (WW+1)'(NU));
        f1_sl <= cIs[0];
        f2_v  <= f1_v;
        f2_wv <= f1_wv;
        f2_w  <= f1_w;
        f2_sl <= f1_sl;
        f2_x  <= f1_z ? v0q : vq;
        if (f_go) fi <= f_end ? '0 : fi + 1'b1;
        if (f_go && f_end) cIs <= cIs + 1'b1;
        if (o_v && o_w == WW'(NV - 1)) cId <= cId + 1'b1;
        if (rst) begin
            f1_v  <= 1'b0;
            f1_wv <= 1'b0;
            f2_v  <= 1'b0;
            f2_wv <= 1'b0;
            fi    <= '0;
            cIs   <= '0;
            cId   <= '0;
        end
    end
    dl_pairs #(.NT(NT), .D(D)) u_pairs (
        .clk(clk), .rst(rst), .v(f2_v), .w_v(f2_wv), .w(f2_w), .slot(f2_sl), .x(f2_x), .mult(dm), .shift(ds),
        .o_v(o_v), .o_slot(o_slot), .o_w(o_w), .o(o_d));

    // ------------------------------------------------------------ network engine: control
    typedef enum logic [1:0] { E_IDLE, E_RUN, E_DRAIN } estate_t;
    estate_t               es;
    logic                  top;                     // network in work
    logic [2:0]            lay;
    logic [CW-1:0]         ib, ob, n_in, n_out;
    logic [WAW-1:0]        wa;
    logic [BAW-1:0]        ba;
    logic                  slot, issue, ib_end, ob_end, wb_v, wb_end;
    logic [CW-1:0]         wb_ob;
    logic [2:0]            credit;                  // results on their way or in the output queue
    logic                  start_t, start_b;
    always_comb begin
        case (lay)
            3'd0:    begin n_in = 8'd1;    n_out = CW'(O0); end
            3'd1:    begin n_in = CW'(I1); n_out = CW'(O1); end
            3'd2:    begin n_in = CW'(I2); n_out = CW'(O2); end
            3'd3:    begin n_in = CW'(I3); n_out = CW'(O3); end
            default: begin n_in = CW'(I4); n_out = 8'd1;    end
        endcase
    end
    assign issue     = (es == E_RUN);
    assign ib_end    = (ib == n_in - 1'b1);
    assign ob_end    = (ob == n_out - 1'b1);
    assign slot      = top ? cT[0] : cB[0];
    assign start_t   = (cId != cT) && credit < 3'd4;
    assign start_b   = (dn != 0) && (cB - cT) != 2'd2;
    assign dense_pop = wb_v && wb_end && lay == 3'd0;
    always_ff @(posedge clk) begin
        case (es)
            E_IDLE: begin
                ib <= '0;
                ob <= '0;
                if (start_t) begin
                    es  <= E_RUN;
                    top <= 1'b1;
                    lay <= 3'd2;
                    wa  <= WAW'(W_TOP);
                    ba  <= BAW'(B_TOP);
                end else if (start_b) begin
                    es  <= E_RUN;
                    top <= 1'b0;
                    lay <= 3'd0;
                    wa  <= '0;
                    ba  <= '0;
                end
            end
            E_RUN: begin
                wa <= wa + 1'b1;
                ib <= ib_end ? '0 : ib + 1'b1;
                if (ib_end) begin
                    ob <= ob_end ? '0 : ob + 1'b1;
                    ba <= ba + 1'b1;
                    if (ob_end) es <= E_DRAIN;
                end
            end
            default: if (wb_v && wb_end) begin
                if (lay == 3'd1) begin
                    es <= E_IDLE;
                    cB <= cB + 1'b1;
                end else if (lay == 3'd4) begin
                    es <= E_IDLE;
                    cT <= cT + 1'b1;
                end else begin
                    es  <= E_RUN;
                    lay <= lay + 1'b1;
                end
            end
        endcase
        credit <= credit + 3'(es == E_IDLE && start_t) - 3'(out_take);
        if (rst) begin
            es     <= E_IDLE;
            cB     <= '0;
            cT     <= '0;
            credit <= '0;
            lay    <= '0;
            top    <= 1'b0;
        end
    end

    // ------------------------------------------------------------ network engine: inputs
    // dot products: R memories of NU bytes; activations: one half is read while the other is written
    logic [P*8-1:0]        dotq, actq, v0b, x2;
    logic [P*8-1:0]        act [0:(1<<AAW)-1];
    logic [P-1:0][7:0]     wb_d;
    logic                  s1_dot, s1_v0;
    logic [R-1:0]          s1_mask;
    logic [CW-1:0]         ib_v0;
    assign ib_v0 = ib - CW'(NDB);
    for (genvar r = 0; r < R; r++) begin : g_dotm
        localparam int DAW = NDB > 1 ? $clog2(NDB) : 1;
        logic [NU*8-1:0] m [0:(2<<DAW)-1];
        logic [NU*8-1:0] q;
        always_ff @(posedge clk) begin
            if (o_v && (R == 1 || (32'(o_w) & (R-1)) == r)) m[{o_slot, DAW'(o_w >> LR)}] <= o_d;
            q <= m[{slot, DAW'(ib)}];
            s1_mask[r] <= (32'(ib)*R + r < NV);
        end
        assign dotq[r*NU*8 +: NU*8] = s1_mask[r] ? q : '0;
    end
    if (DB == 1) begin : g_v1
        always_ff @(posedge clk) v0b <= v0[slot];
    end else begin : g_vn
        always_ff @(posedge clk) v0b <= v0[{slot, ib_v0[$clog2(DB)-1:0]}];
    end
    always_ff @(posedge clk) begin
        if (wb_v) act[{lay[0], (AAW-1)'(wb_ob)}] <= wb_d;
        actq   <= act[{!lay[0], (AAW-1)'(ib)}];
        s1_dot <= (lay == 3'd2) && ib < CW'(NDB);
        s1_v0  <= (lay == 3'd2) && ib >= CW'(NDB);
        x2     <= s1_dot ? dotq : s1_v0 ? v0b : (lay == 3'd0) ? dq : actq;
        for (int s = 0; s < 2; s++)
            for (int b = 0; b < DB; b++)
                if (wb_v && lay == 3'd1 && slot == 1'(s) && wb_ob == CW'(b)) v0[s*DB+b] <= wb_d;
    end

    // ------------------------------------------------------------ network engine: P x P multipliers
    localparam int EL = 3 + LP;                     // issue to accumulator input
    localparam int SL = 6;                          // accumulator to write-back
    logic [EL-1:0]         t_v, t_first, t_last;
    logic [SL-1:0]         u_v;
    logic [EL+SL-1:0][CW-1:0]  t_ob;
    logic [EL+SL-1:0]      t_end;
    logic [EL-1:0][BAW-1:0] t_ba;
    logic signed [10:0]    logit;
    always_ff @(posedge clk) begin
        t_v     <= {t_v[EL-2:0], issue};
        t_first <= {t_first[EL-2:0], ib == 0};
        t_last  <= {t_last[EL-2:0], ib_end};
        t_ob    <= {t_ob[EL+SL-2:0], ob};
        t_end   <= {t_end[EL+SL-2:0], ob_end};
        t_ba    <= {t_ba[EL-2:0], ba};
        u_v     <= {u_v[SL-2:0], t_v[EL-1] && t_last[EL-1]};
        if (rst) begin
            t_v <= '0;
            u_v <= '0;
        end
    end
    assign wb_v   = u_v[SL-1];
    assign wb_ob  = t_ob[EL+SL-1];
    assign wb_end = t_end[EL+SL-1];
    for (genvar n = 0; n < P; n++) begin : g_row
        logic [P*8-1:0]         wm [0:(1<<WAW)-1];
        logic [P*8-1:0]         wq, w2;
        logic [23:0]            bm [0:(1<<BAW)-1];
        logic signed [23:0]     bq;
        logic signed [15+LP:0]  s;
        logic signed [24:0]     acc;
        logic signed [25:0]     xb;
        logic signed [10:0]     y;
        dl_dot #(.N(P)) u_dot (.clk(clk), .a(w2), .b(x2), .sum(s));
        dl_rescale #(.XW(26), .OW(11)) u_rs (.clk(clk), .x(xb), .mult(lm[lay]), .shift(ls[lay]), .y(y));
        always_ff @(posedge clk) begin
            if (c_wend && c_a[PWB+WAW +: LP] == LP'(n)) wm[c_a[PWB +: WAW]] <= c_wtn;
            if (c_v && c_sel == 3'd2 && c_a[LP-1:0] == LP'(n)) bm[c_a[LP +: BAW]] <= c_d[23:0];
            wq  <= wm[wa];
            w2  <= wq;
            bq  <= bm[t_ba[EL-1]];
            if (t_v[EL-1]) acc <= (t_first[EL-1] ? 25'sd0 : acc) + s;
            xb  <= acc + bq;
        end
        assign wb_d[n] = (lr[lay] && y < 0) ? 8'd0 : (y > 127) ? 8'd127 : (y < -128) ? 8'h80 : y[7:0];
        if (n == 0) begin : g_out
            assign logit = (lr[lay] && y < 0) ? 11'sd0 : y;
        end
    end

    // ------------------------------------------------------------ calibration and output queue
    logic [15:0]           cal [0:2047];
    logic [15:0]           cq;
    logic                  r_v;
    logic signed [10:0]    r_l;
    logic [3:0][26:0]      of;
    logic [1:0]            ow, orp;
    logic [2:0]            on;
    assign out_take  = out_valid && out_ready;
    assign out_valid = (on != 0);
    assign {out_logit, out_prob} = of[orp];
    always_ff @(posedge clk) begin
        if (c_v && c_sel == 3'd4) cal[c_a[10:0]] <= c_d[15:0];
        cq  <= cal[$unsigned(logit)];
        r_l <= logit;
        r_v <= wb_v && lay == 3'd4;
        if (r_v) of[ow] <= {r_l, cq};
        ow  <= ow + 2'(r_v);
        orp <= orp + 2'(out_take);
        on  <= on + 3'(r_v) - 3'(out_take);
        if (rst) begin
            r_v <= 1'b0;
            ow  <= '0;
            orp <= '0;
            on  <= '0;
        end
    end
endmodule
