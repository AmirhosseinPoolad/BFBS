// gnn_accel: graph convolution accelerator (int8 features, sparse adjacency, dense int8 weights).
//
// For every layer, node v and output feature o:
//   agg[v][i] = sum over the edges (v <- u, e) of e * X[u][i]           or the largest e * X[u][i], per layer
//   t[v][i]   = sat16(round(agg[v][i] / 2^SA))
//   Y[v][o]   = sat8(act(round((sum over i of t[v][i] * W[i][o] + b[o]) * M / 2^SR)))
// Y is the X of the next layer. Rounding is half up (add half, shift arithmetically); act is ReLU or nothing. A node
// without edges has agg = 0. A self loop is an ordinary edge, so the normalised matrix of a GCN,
// D^-1/2 (A+I) D^-1/2, and the mean of GraphSAGE are both a matter of the edge values.
//
// Architecture
//   P processing elements (PE); PE p owns the nodes v with v mod P = p: their rows, edges and results. The features
//   are kept in P banks by the same rule, twice: one buffer is read, the other written, and they change places after
//   every layer. Results go straight into the own bank; sources come from any bank through a crossbar.
//   A PE walks through a row once per word of S features, one edge per clock. Each bank serves one PE per clock,
//   round robin; a PE whose request is not granted waits, so its words come back in order with a fixed latency.
//   The sums of a row go into one half of a two-row buffer. The dense part takes K of them per clock, multiplies them
//   by K x S weights (every PE has its own copy of the weights) and adds up S results at once. These are
//   scaled K per clock while the next S are summed up.
//   With bi and bo words of S features in and out, a row of d edges takes d*bi + 2 clocks in the first part (more when
//   requests collide; d = 0 counts as 1) and bi*bo*S/K in the second. The parts overlap by one row and the PEs run
//   independently; a layer ends when the last PE has written its last row.
//
// Host port: 64 bits, one access per clock. Writes, reads and start are ignored while busy is high and in a clock
// with rst high. Reads and writes of features go to the buffer in use, see below. A read sees all writes before it. A
// write in the clock of start still counts for the run.
//   wr_sel 0  features  wr_addr = {node, word of S features, n}: byte j is feature 8n + j of the word
//   wr_sel 1  edges     wr_addr = {PE, index}: value (signed) in bits 47:32, source node from bit 0
//   wr_sel 2  rows      wr_addr = node: number of edges (0..2^LE) from bit 32, index of the first one from bit 0, in the
//                       list of PE node mod P; rows may share edges
//   wr_sel 3  weights   wr_addr = {weight word, n}: byte j is number 8n + j of the word; number k*S + o belongs to input
//                       k and output o. Output word w and input i of a layer use word base + w*(bi*S/K) + i/K
//   wr_sel 4  bias      wr_addr = {bias word, n}: the signed 32-bit values 2n (low half) and 2n + 1 of a word of K.
//                       Output o of a layer uses word base + o/K
//   wr_sel 5  layers    wr_addr = layer: 63:60 bi - 1, 59:56 bo - 1, 55:44 bias base, 43:32 weight base, 31:16 M,
//                       13 maximum instead of sum, 12 ReLU, 11:6 SA, 5:0 SR
//   rd_en with rd_addr as for the features: rd_data and rd_valid follow in the fifth clock after it, in order.
//   start takes nodes (1..2^LV) and layers (number of layers less one) and runs layers 0, 1, ... in turn. busy is high
//   from the next clock on; done is high in the first clock in which busy is low again. The host then reads the
//   results in place of the features, and another start goes on from them.
// The two feature buffers: the host and the first layer use the buffer in use, and every layer writes words 0..bo-1 of
//   nodes 0..nodes-1 into the other one, which is in use from then on. All other nodes and words keep what that other
//   buffer held before; nothing is copied. So after an odd number of layers the host and the next run do not find there
//   what the host wrote before the run. Inside a run the same holds for sources at or above nodes and for words the layer
//   before did not write. Features needed there by a later run have to be written again after the run before it.
// Ranges: SA 0..LE+23, SR 0..48, M unsigned. No sum can overflow. Addresses past the end of a memory wrap around.
// rst ends a run, drops reads under way and selects the first feature buffer, also between runs. Memories and layer
// table keep their contents, except that an aborted run leaves nodes 0..nodes-1 undefined in both feature buffers: the
// features are to be written again, and in the other buffer these nodes are defined again only where a layer has written
// them. Everything a run reads has to be written before, by the host or by a layer, in the buffer it is read from.
//
// Not included: features or edges in external memory, graph partitioning, learned attention, training.
// Parameters: LP 2..5, LS >= 4, 1 <= LK < LS, LB >= 1, LS + LB <= 8, LV > LP, LE 1..31, LL 1..4, LW <= 12,
// LL + LB + LS - LK <= 12. P, S, K, nodes, words per node, edges per PE, weight words and layers are 2 to the power of
// LP, LS, LK, LV, LB, LE, LW, LL; there are 2^(LL+LB+LS-LK) bias words.

// ---------------------------------------------------------------- memory, one write and one read port
module gnn_ram #(parameter int DW = 64, parameter int AW = 10) (
    input  logic          clk,
    input  logic          we,
    input  logic [AW-1:0] wa,
    input  logic [DW-1:0] d,
    input  logic          re,
    input  logic [AW-1:0] ra,
    output logic [DW-1:0] q
);
    logic [DW-1:0] mem [2**AW];
    always_ff @(posedge clk) begin
        if (we) mem[wa] <= d;
        if (re) q <= mem[ra];
    end
endmodule

// ---------------------------------------------------------------- one feature bank: two buffers, 64-bit write lanes
module gnn_bank #(parameter int S = 32, parameter int AW = 14) (
    input  logic             clk,
    input  logic             cur,                      // buffer that is read
    input  logic             wbuf,                     // buffer that is written
    input  logic [S/8-1:0]   we,
    input  logic [AW-1:0]    wa,
    input  logic [S*8-1:0]   d,
    input  logic [AW-1:0]    ra,
    output logic [S*8-1:0]   q                         // two clocks after ra
);
    logic [1:0][S*8-1:0] m;
    for (genvar b = 0; b < 2; b++) begin : g_buf
        for (genvar w = 0; w < S/8; w++) begin : g_w
            gnn_ram #(.DW(64), .AW(AW)) u_ram (.clk, .we(we[w] && wbuf == 1'(b)), .wa, .d(d[64*w +: 64]),
                                              .re(1'b1), .ra, .q(m[b][64*w +: 64]));
        end
    end
    always_ff @(posedge clk) q <= m[cur];
endmodule

// ---------------------------------------------------------------- round-robin arbiter, grant in the same clock
module gnn_arb #(parameter int N = 16) (
    input  logic         clk,
    input  logic         rst,
    input  logic [N-1:0] req,
    output logic [N-1:0] gnt
);
    logic [N-1:0]   first;                             // one-hot: requester with the highest priority
    wire  [2*N-1:0] r2 = {req, req};
    wire  [2*N-1:0] g2 = r2 & ~(r2 - {{N{1'b0}}, first});
    assign gnt = g2[2*N-1:N] | g2[N-1:0];
    always_ff @(posedge clk) begin
        if (rst) first <= N'(1);
        else if (|req) first <= {gnt[N-2:0], gnt[N-1]};
    end
endmodule

// ---------------------------------------------------------------- processing element
module gnn_pe #(
    parameter int LP = 4, LS = 5, LK = 2, LV = 15, LB = 3, LE = 15, LW = 11, LL = 3
) (
    input  logic                       clk,
    input  logic                       rst,
    // host writes, only while no layer runs
    input  logic                       we_edge, we_row,
    input  logic [(1<<(LK+LS-3))-1:0]  we_wgt,
    input  logic [(1<<(LK-1))-1:0]     we_bias,
    input  logic [LE-1:0]              h_eaddr,
    input  logic [LV-LP-1:0]           h_raddr,
    input  logic [LW-1:0]              h_waddr,
    input  logic [LL+LB+LS-LK-1:0]     h_baddr,
    input  logic [63:0]                h_data,
    // layer
    input  logic                       go,
    input  logic [LV-LP:0]             rows,           // rows of this PE
    input  logic [LB-1:0]              bi, bo,         // words in and out, less one
    input  logic                       maxi, relu,
    input  logic [5:0]                 sa, sr,
    input  logic [LE+23:0]             ha,             // half a unit of the two shifts
    input  logic [48:0]                hr,
    input  logic [15:0]                mul,
    input  logic [LW-1:0]              wbase,
    input  logic [LL+LB+LS-LK-1:0]     bbase,
    output logic                       done,
    // source features: x holds the word in the fifth clock after the grant
    output logic                       req,
    output logic [LV-1:0]              req_node,
    output logic [LB-1:0]              req_word,
    input  logic                       gnt,
    input  logic [(8<<LS)-1:0]         x,
    // results
    output logic                       y_we,
    output logic [LV-LP+LB-1:0]        y_addr,
    output logic [(8<<LS)-1:0]         y
);
    localparam int S = 1 << LS, K = 1 << LK, LG = LS - LK, AW = LE + 24, LR = LV - LP, LBA = LL + LB + LG;

    // ---- edges: every row is walked through once per word ----
    typedef enum logic [1:0] {G_IDLE, G_WAIT, G_DESC, G_RUN} g_state_t;
    g_state_t       gs;
    logic [LR:0]    g_row;
    logic [LB-1:0]  g_word;
    logic           g_half;                            // half of the sum buffer for this row
    logic [LE:0]    g_cnt, g_left;                     // edges of the row; edges after this one
    logic [LE-1:0]  g_start, g_ea;
    logic           g_first;
    logic [1:0]     used;                              // halves taken
    logic           c_free;
    logic [2*LE:0]  dq;                                // {number of edges, first index}
    logic [LV+15:0] eq;                                // {value, source}
    logic           en;                                // the edge at the head may leave
    logic           h_v, h_none, h_first, h_last, h_end, h_half;    // the edge at the head; h_end: last of the row
    logic [LB-1:0]  h_word;
    wire            g_none = g_cnt == '0;
    wire            g_last = g_left == '0;
    wire            g_end  = g_last && g_word == bi;
    wire  [LE:0]    d_cnt  = dq[LE +: LE+1];

    gnn_ram #(.DW(2*LE+1), .AW(LR)) u_row (.clk, .we(we_row), .wa(h_raddr), .d({h_data[32 +: LE+1], h_data[LE-1:0]}),
                                          .re(1'b1), .ra(g_row[LR-1:0]), .q(dq));
    gnn_ram #(.DW(LV+16), .AW(LE)) u_edge (.clk, .we(we_edge), .wa(h_eaddr), .d({h_data[47:32], h_data[LV-1:0]}),
                                          .re(en), .ra(g_ea), .q(eq));
    always_ff @(posedge clk) begin
        case (gs)
            G_WAIT: if (g_row == rows) gs <= G_IDLE;
                    else if (used != 2'd2) gs <= G_DESC;
            G_DESC: begin
                g_cnt   <= d_cnt;
                g_left  <= d_cnt == '0 ? '0 : d_cnt - 1'b1;
                g_start <= dq[LE-1:0];
                g_ea    <= dq[LE-1:0];
                g_first <= 1'b1;
                g_word  <= '0;
                gs      <= G_RUN;
            end
            G_RUN: if (en) begin
                g_first <= g_last;
                if (!g_last) begin
                    g_ea   <= g_ea + 1'b1;
                    g_left <= g_left - 1'b1;
                end else begin
                    g_ea   <= g_start;
                    g_left <= g_none ? '0 : g_cnt - 1'b1;
                    g_word <= g_word + 1'b1;
                end
                if (g_end) begin
                    g_row  <= g_row + 1'b1;
                    g_half <= !g_half;
                    gs     <= G_WAIT;
                end
            end
            default: ;
        endcase
        used <= used + 2'(gs == G_DESC) - 2'(c_free);
        if (en) begin
            h_v     <= gs == G_RUN;
            h_none  <= g_none;
            h_first <= g_first;
            h_last  <= g_last;
            h_end   <= g_end;
            h_half  <= g_half;
            h_word  <= g_word;
        end
        if (go) begin
            gs    <= G_WAIT;
            g_row <= '0;
        end
        if (rst) begin
            gs     <= G_IDLE;
            g_half <= 1'b0;
            used   <= '0;
            h_v    <= 1'b0;
        end
    end
    assign req      = h_v && !h_none;
    assign req_node = eq[LV-1:0];
    assign req_word = h_word;
    assign en       = !h_v || h_none || gnt;

    // ---- weighted sum or maximum over the edges ----
    // stage 5 goes with x, stage 6 with the products, stage 7 with the sums
    logic [7:1]           t_v, t_none, t_first, t_last, t_end, t_half;
    logic [7:1][LB-1:0]   t_word;
    logic [5:1][15:0]     t_e;
    logic [S-1:0][AW-1:0] sum;
    always_ff @(posedge clk) begin
        t_v     <= {t_v[6:1], h_v && en};
        t_none  <= {t_none[6:1], h_none};
        t_first <= {t_first[6:1], h_first};
        t_last  <= {t_last[6:1], h_last};
        t_end   <= {t_end[6:1], h_end};
        t_half  <= {t_half[6:1], h_half};
        t_word  <= {t_word[6:1], h_word};
        t_e     <= {t_e[4:1], eq[LV +: 16]};
        if (rst) t_v <= '0;
    end
    for (genvar j = 0; j < S; j++) begin : g_sum
        wire  signed [7:0]    xj = x[8*j +: 8];
        logic signed [23:0]   prod;
        logic signed [AW-1:0] acc_e;
        always_ff @(posedge clk) begin
            prod <= xj * $signed(t_e[5]);
            if (t_v[6]) begin
                if (t_none[6]) acc_e <= '0;
                else if (t_first[6]) acc_e <= AW'(prod);
                else if (!maxi) acc_e <= acc_e + AW'(prod);
                else if (prod > $signed(acc_e[23:0])) acc_e <= AW'(prod);
            end
        end
        assign sum[j] = acc_e;
    end

    // ---- dense part: K sums per clock, one output word after the other ----
    logic [1:0]           full;                        // halves with a complete row
    logic                 c_half;
    logic [LB+LG-1:0]     c_i;
    logic [LB-1:0]        c_o;
    logic [LW-1:0]        c_w;
    logic [LR-1:0]        c_row;
    logic [S-1:0][AW-1:0] sq;
    wire                  c_v    = full[c_half];
    wire                  c_last = c_i == {bi, {LG{1'b1}}};
    assign c_free = c_v && c_last && c_o == bo;
    gnn_ram #(.DW(S*AW), .AW(LB+1)) u_sum (.clk, .we(t_v[7] && t_last[7]), .wa({t_half[7], t_word[7]}), .d(sum),
                                          .re(1'b1), .ra({c_half, c_i[LB+LG-1:LG]}), .q(sq));
    always_ff @(posedge clk) begin
        if (c_v) begin
            c_i <= c_last ? '0 : c_i + 1'b1;
            c_w <= c_w + 1'b1;
            if (c_last) c_o <= c_o + 1'b1;
        end
        if (c_free) begin
            full[c_half] <= 1'b0;
            c_half <= !c_half;
            c_row  <= c_row + 1'b1;
            c_o    <= '0;
            c_w    <= wbase;
        end
        if (t_v[7] && t_end[7]) full[t_half[7]] <= 1'b1;
        if (go) begin
            c_row <= '0;
            c_w   <= wbase;
        end
        if (rst) begin
            full   <= '0;
            c_half <= 1'b0;
            c_i    <= '0;
            c_o    <= '0;
        end
    end

    // stage 1: sums out of the buffer, 2: K of them, 3..5: rounded, shifted, limited, 6: with the weights, 7: products,
    // then LK clocks of adding up to stage CA; the running sum acc goes with stage CA+1
    localparam int CA = 7 + LK;
    logic [CA+1:1]         d_v, d_first, d_last;
    logic [CA+1:1][LB-1:0] d_o;
    logic [CA+1:1][LR-1:0] d_row;
    logic [LG-1:0]         grp;
    logic [4:1][LW-1:0]    wa;
    logic [K-1:0][AW-1:0]  s2;
    logic [K-1:0][AW:0]    s3, s4;
    logic [K-1:0][15:0]    a5, a6;
    logic [K*S*8-1:0]      wq, w6;
    logic [S-1:0][31:0]    acc;
    for (genvar n = 0; n < K*S/8; n++) begin : g_wgt
        gnn_ram #(.DW(64), .AW(LW)) u_wgt (.clk, .we(we_wgt[n]), .wa(h_waddr), .d(h_data), .re(1'b1), .ra(wa[4]),
                                          .q(wq[64*n +: 64]));
    end
    always_ff @(posedge clk) begin
        d_v     <= {d_v[CA:1], c_v};
        d_first <= {d_first[CA:1], c_i == '0};
        d_last  <= {d_last[CA:1], c_last};
        d_o     <= {d_o[CA:1], c_o};
        d_row   <= {d_row[CA:1], c_row};
        grp     <= c_i[LG-1:0];
        wa      <= {wa[3:1], c_w};
        a6 <= a5;
        w6 <= wq;
        if (rst) d_v <= '0;
    end
    for (genvar k = 0; k < K; k++) begin : g_in
        always_ff @(posedge clk) begin
            s2[k] <= sq[{grp, LK'(k)}];
            s3[k] <= (AW+1)'($signed(s2[k])) + (AW+1)'(ha);
            s4[k] <= $signed(s3[k]) >>> sa;
            a5[k] <= s4[k][AW:15] == '0 || &s4[k][AW:15] ? s4[k][15:0] : {s4[k][AW], {15{!s4[k][AW]}}};
        end
    end
    for (genvar j = 0; j < S; j++) begin : g_col
        // adder tree: node n adds nodes 2n and 2n+1, the products are the nodes K..2K-1
        logic signed [31:0]     total;
        wire  [2*K-1:1][23+LK:0] tr;
        for (genvar n = 1; n < 2*K; n++) begin : g_n
            logic signed [23+LK:0] q;
            if (n < K) begin : g_add
                always_ff @(posedge clk) q <= tr[2*n] + tr[2*n+1];
            end else begin : g_mul
                wire signed [7:0]  w = w6[8*((n-K)*S+j) +: 8];
                wire signed [15:0] a = a6[n-K];
                always_ff @(posedge clk) q <= a * w;
            end
            assign tr[n] = q;
        end
        always_ff @(posedge clk) if (d_v[CA]) total <= (d_first[CA] ? 32'sd0 : total) + 32'($signed(tr[1]));
        assign acc[j] = total;
    end

    // ---- scaling: K results per clock, S/K clocks per word ----
    logic                 r0_v;
    logic [LG-1:0]        r0_g;
    logic [LB-1:0]        r0_o;
    logic [LR-1:0]        r0_row;
    logic [7:1]           r_v, r_last;
    logic [7:1][LB-1:0]   r_o;
    logic [7:1][LR-1:0]   r_row;
    logic [S-1:0][31:0]   sh;
    logic [K-1:0][31:0]   v1, bq;
    logic [K-1:0][32:0]   v2, ph;
    logic [K-1:0][34:0]   pl;
    logic [K-1:0][49:0]   v4, v5, v6;
    logic [K-1:0][7:0]    v7;
    logic [LR:0]          n_row;                       // rows written
    for (genvar n = 0; n < K/2; n++) begin : g_bias
        gnn_ram #(.DW(64), .AW(LBA)) u_bias (.clk, .we(we_bias[n]), .wa(h_baddr), .d(h_data), .re(1'b1),
                                            .ra(bbase + LBA'({r0_o, r0_g})), .q(bq[2*n +: 2]));
    end
    always_ff @(posedge clk) begin
        r_v    <= {r_v[6:1], r0_v};
        r_last <= {r_last[6:1], &r0_g};
        r_o    <= {r_o[6:1], r0_o};
        r_row  <= {r_row[6:1], r0_row};
        r0_g   <= r0_g + 1'b1;
        sh     <= sh >> (32*K);
        if (&r0_g) r0_v <= 1'b0;
        if (d_v[CA+1] && d_last[CA+1]) begin
            sh     <= acc;
            r0_g   <= '0;
            r0_v   <= 1'b1;
            r0_o   <= d_o[CA+1];
            r0_row <= d_row[CA+1];
        end
        y      <= {v7, y[S*8-1:K*8]};
        y_we   <= r_v[7] && r_last[7];
        y_addr <= {r_row[7], r_o[7]};
        if (y_we && y_addr[LB-1:0] == bo) n_row <= n_row + 1'b1;
        if (go) n_row <= '0;
        done <= n_row == rows && !go;
        if (rst) begin
            r0_v <= 1'b0;
            r_v  <= '0;
            y_we <= 1'b0;
        end
    end
    for (genvar k = 0; k < K; k++) begin : g_scale
        always_ff @(posedge clk) begin
            v1[k] <= sh[k];
            v2[k] <= 33'($signed(v1[k])) + 33'($signed(bq[k]));
            ph[k] <= $signed(v2[k][32:17]) * $signed({1'b0, mul});       // the upper 16 and the lower 17 bits
            pl[k] <= $signed({1'b0, v2[k][16:0]}) * $signed({1'b0, mul});
            v4[k] <= {ph[k], 17'd0} + 50'($signed(pl[k]));
            v5[k] <= v4[k] + 50'(hr);
            v6[k] <= $signed(v5[k]) >>> sr;
            v7[k] <= v6[k][49] && relu ? 8'd0 :
                     v6[k][49:7] == '0 || &v6[k][49:7] ? v6[k][7:0] : {v6[k][49], {7{!v6[k][49]}}};
        end
    end
endmodule

// ---------------------------------------------------------------- top: host port, layers, banks, crossbar
module gnn_accel #(
    parameter int LP = 4,                              // processing elements and feature banks
    parameter int LS = 5,                              // features per word
    parameter int LK = 2,                              // inputs per clock in the dense part
    parameter int LV = 15,                             // nodes
    parameter int LB = 3,                              // words of features per node
    parameter int LE = 15,                             // edges per PE
    parameter int LW = 11,                             // weight words
    parameter int LL = 3,                              // layers
    localparam int A0 = LV + LB + LS - 3, A1 = LP + LE, A3 = LW + LK + LS - 3, A4 = LL + LB + LS - 1,
    localparam int M0 = A0 > A1 ? A0 : A1, M1 = A3 > A4 ? A3 : A4, HA = M0 > M1 ? M0 : M1
) (
    input  logic          clk,
    input  logic          rst,
    input  logic          wr_en,
    input  logic [2:0]    wr_sel,
    input  logic [HA-1:0] wr_addr,
    input  logic [63:0]   wr_data,
    input  logic          rd_en,
    input  logic [A0-1:0] rd_addr,
    output logic          rd_valid,
    output logic [63:0]   rd_data,
    input  logic          start,
    input  logic [LV:0]   nodes,
    input  logic [LL-1:0] layers,                      // number of layers less one
    output logic          busy,
    output logic          done
);
    localparam int P = 1 << LP, S = 1 << LS, K = 1 << LK, LN = LS - 3, LR = LV - LP, LBA = LL + LB + LS - LK;
    localparam int LF = LR + LB;                       // address in a feature bank
    localparam int LQ = LP / 2;                        // the crossbar selects by the lower LQ bits, then by the others

    // ---- host writes, one register stage ----
    logic          hw_v;
    logic [2:0]    hw_sel;
    logic [HA-1:0] hw_a;
    logic [63:0]   hw_d;
    logic [(1<<LL)-1:0][63:0] table_q;                 // layer table
    always_ff @(posedge clk) begin
        hw_v   <= wr_en && !busy && !rst;
        hw_sel <= wr_sel;
        hw_a   <= wr_addr;
        hw_d   <= wr_data;
        if (hw_v && hw_sel == 3'd5) table_q[hw_a[LL-1:0]] <= hw_d;
    end
    logic [K*S/8-1:0] we_wgt;
    logic [K/2-1:0]   we_bias;
    logic [LBA-1:0]   h_baddr;
    assign h_baddr = LBA'(hw_a >> (LK-1));
    for (genvar n = 0; n < K*S/8; n++) begin : g_we_wgt
        assign we_wgt[n] = hw_v && hw_sel == 3'd3 && hw_a[LK+LN-1:0] == (LK+LN)'(n);
    end
    for (genvar n = 0; n < K/2; n++) begin : g_we_bias
        assign we_bias[n] = hw_v && hw_sel == 3'd4 && (hw_a & HA'(K/2 - 1)) == HA'(n);
    end

    // ---- layers ----
    typedef enum logic [2:0] {S_IDLE, S_FIRST, S_LOAD, S_GO, S_RUN} state_t;
    state_t         st;
    logic           cur;                               // feature buffer that is read
    logic [LL-1:0]  layer, last_layer;
    logic [LV:0]    n_nodes;
    logic [63:0]    lc;                                // table entry of the layer
    logic [LE+23:0] ha;
    logic [48:0]    hr;
    logic [P-1:0]   pe_done;
    wire            go = st == S_GO;
    assign busy = st != S_IDLE;
    always_ff @(posedge clk) begin
        done <= 1'b0;
        lc   <= st == S_LOAD ? table_q[layer] : lc;
        ha   <= ((LE+24)'(1) << lc[11:6]) >> 1;
        hr   <= (49'd1 << lc[5:0]) >> 1;
        case (st)
            S_IDLE: if (start) begin
                st         <= S_FIRST;                 // a table entry written with start arrives here
                layer      <= '0;
                last_layer <= layers;
                n_nodes    <= nodes;
            end
            S_FIRST: st <= S_LOAD;
            S_LOAD:  st <= S_GO;
            S_GO:    st <= S_RUN;
            default: if (&pe_done) begin
                cur   <= !cur;
                layer <= layer + 1'b1;
                st    <= layer == last_layer ? S_IDLE : S_LOAD;
                done  <= layer == last_layer;
            end
        endcase
        if (rst) begin
            st   <= S_IDLE;
            cur  <= 1'b0;
            done <= 1'b0;
        end
    end

    // ---- requests: PE p asks bank (source mod P) ----
    logic [P-1:0]           req, gnt;
    logic [P-1:0][LV-1:0]   req_node;
    logic [P-1:0][LB-1:0]   req_word;
    logic [P-1:0][P-1:0]    bg;                        // bg[b][p]: bank b serves PE p
    logic [P-1:0][LF-1:0]   ba;                        // read address of the banks
    logic [P-1:0][S*8-1:0]  bq;
    logic [P-1:0]           y_we;                      // results of the PEs
    logic [P-1:0][LF-1:0]   y_addr;
    logic [P-1:0][S*8-1:0]  y;
    logic [P-1:0][LF-1:0]   req_a;                     // address asked for in the bank
    logic                   hr_v;
    for (genvar p = 0; p < P; p++) begin : g_ra
        assign req_a[p] = {req_node[p][LV-1:LP], req_word[p]};
    end
    assign hr_v = rd_en && !busy && !rst;
    for (genvar b = 0; b < P; b++) begin : g_bank
        logic [P-1:0]   rq;
        logic [LF-1:0]  a;
        logic [S/8-1:0] we;
        for (genvar p = 0; p < P; p++) begin : g_rq
            assign rq[p] = req[p] && req_node[p][LP-1:0] == LP'(b);
        end
        always_comb begin
            a = '0;
            for (int p = 0; p < P; p++) a |= req_a[p] & {LF{bg[b][p]}};
        end
        gnn_arb #(.N(P)) u_arb (.clk, .rst, .req(rq), .gnt(bg[b]));
        always_ff @(posedge clk) ba[b] <= busy ? a : {rd_addr[A0-1 -: LR], rd_addr[LN +: LB]};

        // written by the host into the buffer that is read, by the PE into the other one
        wire h_we = hw_v && hw_sel == 3'd0 && hw_a[LN+LB +: LP] == LP'(b);
        for (genvar n = 0; n < S/8; n++) begin : g_we
            assign we[n] = y_we[b] || (h_we && hw_a[LN-1:0] == LN'(n));
        end
        gnn_bank #(.S(S), .AW(LF)) u_mem (.clk, .cur, .wbuf(cur ^ y_we[b]), .we,
            .wa(y_we[b] ? y_addr[b] : {hw_a[A0-1 -: LR], hw_a[LN +: LB]}), .d(y_we[b] ? y[b] : {(S/8){hw_d}}),
            .ra(ba[b]), .q(bq[b]));
    end
    always_comb begin
        gnt = '0;
        for (int b = 0; b < P; b++) gnt |= bg[b];
    end

    // ---- processing elements, each with its column of the crossbar ----
    for (genvar p = 0; p < P; p++) begin : g_pe
        logic [4:1][LP-1:0]              sel;          // bank, 1 to 4 clocks after the grant
        logic [(P>>LQ)-1:0][S*8-1:0]     x1;
        logic [S*8-1:0]                  x;
        logic [LR:0]                     rows;
        always_ff @(posedge clk) begin
            sel <= {sel[3:1], req_node[p][LP-1:0]};
            for (int g = 0; g < (P >> LQ); g++) x1[g] <= bq[{(LP-LQ)'(g), sel[3][LQ-1:0]}];
            x    <= x1[sel[4][LP-1:LQ]];
            rows <= (LR+1)'(((LV+2)'(n_nodes) + (LV+2)'(P - 1 - p)) >> LP);
        end
        gnn_pe #(.LP(LP), .LS(LS), .LK(LK), .LV(LV), .LB(LB), .LE(LE), .LW(LW), .LL(LL)) u_pe (
            .clk, .rst,
            .we_edge(hw_v && hw_sel == 3'd1 && hw_a[LE +: LP] == LP'(p)),
            .we_row(hw_v && hw_sel == 3'd2 && hw_a[LP-1:0] == LP'(p)),
            .we_wgt, .we_bias, .h_eaddr(hw_a[LE-1:0]), .h_raddr(hw_a[LV-1:LP]), .h_waddr(hw_a[LK+LN +: LW]), .h_baddr,
            .h_data(hw_d),
            .go, .rows, .bi(lc[60 +: LB]), .bo(lc[56 +: LB]), .maxi(lc[13]), .relu(lc[12]), .sa(lc[11:6]), .sr(lc[5:0]),
            .ha, .hr, .mul(lc[31:16]), .wbase(lc[32 +: LW]), .bbase(lc[44 +: LBA]), .done(pe_done[p]),
            .req(req[p]), .req_node(req_node[p]), .req_word(req_word[p]), .gnt(gnt[p]), .x,
            .y_we(y_we[p]), .y_addr(y_addr[p]), .y(y[p]));
    end

    // ---- host reads ----
    logic [4:1]            q_v;
    logic [4:1][LP+LN-1:0] q_a;                        // {bank, n}
    logic [P-1:0][63:0]    q_w;
    always_ff @(posedge clk) begin
        q_v <= {q_v[3:1], hr_v};
        q_a <= {q_a[3:1], {rd_addr[LN+LB +: LP], rd_addr[LN-1:0]}};
        rd_data  <= q_w[q_a[4][LN +: LP]];
        rd_valid <= q_v[4];
        if (rst) begin
            q_v      <= '0;
            rd_valid <= 1'b0;
        end
    end
    for (genvar b = 0; b < P; b++) begin : g_rd
        always_ff @(posedge clk) q_w[b] <= bq[b][64*q_a[3][LN-1:0] +: 64];
    end
endmodule
