// btree_index: ordered index of a database, a B+-tree in block RAM with search, insert, delete and range scan.
//
// Every node has room for M = 2^LM entries. A leaf holds sorted {key, value} pairs and the number of the next leaf; an inner
// node holds up to M children and the M-1 separators between them (separator j is the smallest key that belongs to child j+1).
// Each level of the tree has a memory of its own, one node wide, so the levels work as a pipeline and a new command can
// start its way down in every clock. Level 0 are the leaves; the root is node 0 of level height-1.
//
// Commands (synchronous, active-high reset; valid/ready, data moves when both are high)
//   cmd_op  0 SEARCH  key
//           1 INSERT  key, value       a key that is present gets the new value
//           2 DELETE  key
//           3 RANGE   key = first, low KW bits of value = last key wanted (needs VW >= KW)
//   Commands take effect one after another, in the order in which they come in: each one sees the result of all before it.
// Answers come in the same order, with the tag of the command:
//   out_status 0: key was not present, 1: key was present, 2: INSERT refused, no free leaf (index unchanged), 3: RANGE
//   out_mask   lanes in use; out_data lane l = bits (KW+VW) l +: (KW+VW) = {key, value}, unused lanes are undefined
//   SEARCH, INSERT, DELETE: one beat; with status 1 lane 0 has the entry as it was before the command.
//   RANGE: the entries in ascending order, up to four in a beat, all from one leaf; out_last marks the last beat. The last
//          beat can be empty, and it is the only one that can. A range without entries gives one empty beat.
// entries changes when a successful insertion or deletion is committed to the leaf, by the time its answer transfers.
// height counts levels in use. A splitting INSERT can answer before its parent updates finish. With no further commands,
// both counts have settled within 4 * LV + 4 clocks after the final response transfer, where LV is the number of levels, leaves included.
//
// Splits: an INSERT into a full leaf divides it into 9 + 8 entries (M/2+1 and M/2), and a full inner node on the way up in the
// same way. Commands behind it have read the old nodes; they are thrown out of the pipeline and issued again from the command queue.
// Only the leaves can run out: every inner node keeps at least M/2 children, so level k needs at most 2^LN / (M/2)^k nodes,
// which is what its memory has (the highest level has the root alone). DELETE works in the leaf alone. Leaves are never merged or given back, an empty one stays
// in place and is filled again by keys of its range; only reset frees them.
//
// Timing without back-pressure: one command per clock as long as there is no split and no RANGE. A command for a leaf that is
// being changed waits for it: INSERT and DELETE of the same leaf follow each other every 3 clocks. A split takes 5 clocks for
// the leaf, 4 more for each inner node divided, and the way down for the commands behind it. RANGE reads a leaf every 3 clocks (or
// its number of beats, 4 for a full leaf) and holds the commands behind it. Latency 3 clocks per inner level + 7 (22 at the default size),
// also while the tree does not reach the upper levels.
//
// Reset takes one clock and empties the index. cmd_ready is low during reset.
//
// Parameters: KW, VW key and value bits, TW tag bits, LM = 2..4 (entries of a node), LN = LM..15 (leaves).

// Level with inner nodes: memory (clock 1), comparison with all separators (2), choice of the child (3).
module bt_inner #(
  parameter int KW = 32, LM = 4, LN = 15,
  parameter int AW = 12,                        // node number bits of this level, 0: a single node in registers
  parameter int CW = 15,                        // node number bits of the level below
  parameter int E  = 16                         // children of a node that can occur
) (
  input  logic                          clk,
  input  logic                          en,
  input  logic                          active,  // the tree reaches this level; if not, child 0 is the root or above it
  input  logic [LN-1:0]                 node,
  input  logic [KW-1:0]                 key,     // of clock 2
  output logic [LN-1:0]                 child,   // comb. in clock 3
  output logic [LM-1:0]                 slot,
  // split sequencer, only while the pipeline is empty
  input  logic                          s_rd, s_we,
  input  logic [LN-1:0]                 s_node,
  output logic [LM:0]                   s_cnt,
  output logic [(1<<LM)-1:0][LN-1:0]    s_child,
  output logic [(1<<LM)-2:0][KW-1:0]    s_sep,
  input  logic [LM:0]                   w_cnt,
  input  logic [(1<<LM)-1:0][LN-1:0]    w_child,
  input  logic [(1<<LM)-2:0][KW-1:0]    w_sep
);
  localparam int M = 1 << LM;
  localparam int W = LM + 1 + E * CW + (E - 1) * KW;
  logic [W-1:0]           q, d;
  logic [LM:0]            cnt;
  logic [E-1:0][CW-1:0]   ch, w_ch, ch2;
  logic [E-2:0][KW-1:0]   sep, w_sp;
  logic [E-2:0]           ge;                   // key is not below separator j
  logic                   act2;
  assign {cnt, ch, sep} = q;
  assign d = {w_cnt, w_ch, w_sp};
  for (genvar i = 0; i < M; i++) begin : g_port
    if (i < E) begin : g_child
      assign w_ch[i]    = w_child[i][CW-1:0];
      assign s_child[i] = LN'(ch[i]);
    end else begin : g_none
      assign s_child[i] = '0;
    end
    if (i < E - 1) begin : g_sep
      assign w_sp[i]  = w_sep[i];
      assign s_sep[i] = sep[i];
    end else if (i < M - 1) begin : g_nosep
      assign s_sep[i] = '0;
    end
  end
  assign s_cnt = cnt;

  if (AW == 0) begin : g_reg
    logic [W-1:0] n;
    always_ff @(posedge clk) begin
      if (s_we) n <= d;
      if (en || s_rd) q <= n;
    end
  end else begin : g_mem
    logic [W-1:0] mem [1 << AW];
    always_ff @(posedge clk) begin
      if (s_we) mem[s_node[AW-1:0]] <= d;
      if (en || s_rd) q <= mem[s_rd ? s_node[AW-1:0] : node[AW-1:0]];
    end
  end

  always_ff @(posedge clk) if (en) begin
    for (int j = 0; j < E - 1; j++) ge[j] <= key >= sep[j] && (LM+1)'(j + 1) < cnt;
    ch2  <= ch;
    act2 <= active;
  end
  always_comb begin
    child = '0;
    slot  = '0;
    for (int j = 0; j < E; j++)
      if (act2 && (j == 0 || ge[(j == 0) ? 0 : j-1]) && (j == E - 1 || !ge[(j == E - 1) ? 0 : j])) begin
        child = child | LN'(ch2[j]);
        slot  = slot | LM'(j);
      end
  end
endmodule

module btree_index #(
  parameter int KW = 32,
  parameter int VW = 32,
  parameter int TW = 8,
  parameter int LM = 4,
  parameter int LN = 15
) (
  input  logic                     clk,
  input  logic                     rst,
  input  logic                     cmd_valid,
  output logic                     cmd_ready,
  input  logic [1:0]               cmd_op,
  input  logic [TW-1:0]            cmd_tag,
  input  logic [KW-1:0]            cmd_key,
  input  logic [VW-1:0]            cmd_value,
  output logic                     out_valid,
  input  logic                     out_ready,
  output logic [TW-1:0]            out_tag,
  output logic [1:0]               out_status,
  output logic                     out_last,
  output logic [3:0]               out_mask,
  output logic [3:0][KW+VW-1:0]    out_data,
  output logic [LN+LM:0]           entries,
  output logic [3:0]               height
);
  localparam int M  = 1 << LM;
  localparam int H  = M / 2;
  // Levels: the root of level k-1 is divided when it gets M+1 children, so level k needs M+1 nodes on level k-2.
  localparam int LV = (LN <= LM) ? 2 : 3 + (LN - LM - 1) / (LM - 1);
  localparam int S  = 3 * (LV - 1);                        // clocks from the top level to the leaf
  localparam int LQ = $clog2(S + 8);                       // command queue: longer than the pipeline
  localparam int EW = KW + VW;
  localparam int G  = M / 4;                               // beats of a full leaf
  localparam logic [1:0] SEARCH = 2'd0, INSERT = 2'd1, DELETE = 2'd2, RANGE = 2'd3;
  function automatic int abits(input int k);               // node number bits of level k; the highest has only the root
    abits = (k == LV - 1) ? 0 : LN - k * (LM - 1);
  endfunction

  typedef enum logic [2:0] {INIT, RUN, HIGH, READ, LOAD, MERGE, HALF} state_t;
  state_t st;

  // ---------------------------------------------------------------------------------------------- command queue
  // A command stays until it has been carried out, so that it can be issued a second time.
  logic [LQ:0]            wp, ip, cp;           // written, issued, carried out
  logic                   take, issue, adv, commit, flush;
  logic [KW+1:0]          qa [1 << LQ];         // {op, key}, read at issue
  logic [TW+VW-1:0]       qb [1 << LQ];         // {tag, value}, read together with the leaf
  logic [KW+1:0]          qa_q;
  logic [LQ-1:0]          r_qi;
  logic                   r_v;
  assign cmd_ready = !rst && (wp - cp) != {1'b1, {LQ{1'b0}}};
  assign take      = cmd_valid && cmd_ready;
  assign issue     = adv && st == RUN && !flush && ip != wp;
  always_ff @(posedge clk) begin
    if (take) begin
      qa[wp[LQ-1:0]] <= {cmd_op, cmd_key};
      qb[wp[LQ-1:0]] <= {cmd_tag, cmd_value};
      wp <= wp + 1'b1;
    end
    if (adv) begin
      qa_q <= qa[ip[LQ-1:0]];
      r_qi <= ip[LQ-1:0];
      r_v  <= issue;
    end
    if (issue) ip <= ip + 1'b1;
    if (commit) cp <= cp + 1'b1;
    if (flush) begin ip <= cp + 1'b1; r_v <= 1'b0; end      // everything behind the command in E
    if (rst) begin wp <= '0; ip <= '0; cp <= '0; r_v <= 1'b0; end
  end

  // ---------------------------------------------------------------------------------------------- way down
  // Stage 3 (LV-1-k) reads level k; stage S is the leaf address A. pid, pslot: node and child taken on each level.
  logic [S:0]                    pv;
  logic [S:0][1:0]               pop;
  logic [S:0][LQ-1:0]            pqi;
  logic [S:0][KW-1:0]            pkey;
  logic [S:0][LV-1:0][LN-1:0]    pid;
  logic [S:0][LV-1:0][LM-1:0]    pslot;
  logic [LV-1:0][LN-1:0]         child;         // from level k, for level k-1
  logic [LV-1:0][LM-1:0]         slot;
  logic [S:0][LV-1:0][LN-1:0]    pid_n;
  logic [S:0][LV-1:0][LM-1:0]    pslot_n;
  for (genvar s = 0; s <= S; s++) begin : g_path
    for (genvar k = 0; k < LV; k++) begin : g_lv
      if (s == 0) assign pid_n[s][k] = '0;       // the root
      else if (s == 3 * (LV - 1 - k)) assign pid_n[s][k] = child[k+1];
      else assign pid_n[s][k] = pid[s-1][k];
      if (s == 0) assign pslot_n[s][k] = '0;
      else if (s == 3 * (LV - k)) assign pslot_n[s][k] = slot[k];
      else assign pslot_n[s][k] = pslot[s-1][k];
    end
  end
  logic                          again;         // the range goes on in the next leaf
  logic [LN-1:0]                 e_next;
  always_ff @(posedge clk) begin
    if (adv) begin
      pv      <= {pv[S-1:0], r_v};
      pop     <= {pop[S-1:0], qa_q[KW+1:KW]};
      pqi     <= {pqi[S-1:0], r_qi};
      pkey    <= {pkey[S-1:0], qa_q[KW-1:0]};
      pid     <= pid_n;
      pslot   <= pslot_n;
    end
    if (again) pid[S][0] <= e_next;
    if (rst || flush) pv <= '0;
  end

  // split sequencer: one inner node, merged with the new child
  logic [3:0]                    lev;           // level at work
  logic                          s_rd, s_we;
  logic [LN-1:0]                 s_node;
  logic [LV-1:0][LM:0]           s_cnt;
  logic [LV-1:0][M-1:0][LN-1:0]  s_child;
  logic [LV-1:0][M-2:0][KW-1:0]  s_sep;
  logic [LM:0]                   w_cnt;
  logic [M-1:0][LN-1:0]          w_child;
  logic [M-2:0][KW-1:0]          w_sep;
  for (genvar k = 1; k < LV; k++) begin : g_level
    bt_inner #(.KW(KW), .LM(LM), .LN(LN), .AW(abits(k)), .CW(abits(k-1)), .E((abits(k-1) < LM) ? 1 << abits(k-1) : M)) u_level (
      .clk(clk), .en(adv), .active(height > 4'(k)), .node(pid[3*(LV-1-k)][k]), .key(pkey[3*(LV-1-k)+1]),
      .child(child[k]), .slot(slot[k]),
      .s_rd(s_rd && lev == 4'(k)), .s_we(s_we && lev == 4'(k)), .s_node(s_node),
      .s_cnt(s_cnt[k]), .s_child(s_child[k]), .s_sep(s_sep[k]), .w_cnt(w_cnt), .w_child(w_child), .w_sep(w_sep));
  end
  assign child[0]   = '0;
  assign slot[0]    = '0;
  assign s_cnt[0]   = '0;
  assign s_child[0] = '0;
  assign s_sep[0]   = '0;

  // ---------------------------------------------------------------------------------------------- leaves
  // A: address; Q: memory output and comparison; E: carried out, written back and answered.
  logic                    a_v, a_go, a_wait, a_end, lock, q_v, q_ready, e_v, e_ready, e_done, e_new;
  logic [1:0]              q_op, e_op;
  logic [KW-1:0]           q_key, e_key;
  logic [LV-1:0][LN-1:0]   q_id, e_id;
  logic [LV-1:0][LM-1:0]   q_slot, e_slot;
  assign a_v = pv[S];
  assign lock    = (q_v && (q_op == INSERT || q_op == DELETE) && q_id[0] == pid[S][0]) ||
                   (e_v && (e_op == INSERT || e_op == DELETE) && e_id[0] == pid[S][0]);
  assign q_ready = !q_v || e_ready;
  assign e_ready = !e_v || e_done;
  assign a_go    = a_v && !a_wait && !lock && q_ready;
  assign adv     = !a_v || (a_go && pop[S] != RANGE) || a_end;    // a range stays in A to its last leaf

  localparam int NW = LM + 1 + 1 + LN + M * EW;
  logic [NW-1:0]           mem [1 << LN];       // {entries, a next leaf exists, next leaf, pairs}
  logic [NW-1:0]           q_node, w_node;
  logic                    l_we;
  logic [LN-1:0]           l_wa;
  logic [LM:0]             q_cnt, e_cnt;
  logic                    q_nv, e_nv;
  logic [LN-1:0]           q_next;
  logic [M-1:0][KW-1:0]    q_k, e_k;
  logic [M-1:0][VW-1:0]    q_val, e_val;
  logic [TW-1:0]           q_tag, e_tag;
  logic [VW-1:0]           q_value, e_value;
  logic [TW+VW-1:0]        qb_q;
  always_ff @(posedge clk) begin
    if (l_we) mem[l_wa] <= w_node;
    if (a_go) begin
      q_node <= mem[pid[S][0]];
      qb_q   <= qb[pqi[S]];
    end
  end
  assign {q_tag, q_value} = qb_q;
  assign {q_cnt, q_nv, q_next} = q_node[NW-1 -: LM+2+LN];
  for (genvar i = 0; i < M; i++) begin : g_unpack
    assign {q_k[i], q_val[i]} = q_node[EW*i +: EW];
  end

  logic [KW-1:0]   q_hi;
  logic [M-1:0]    q_lt, q_hit, e_lt, e_hit;    // entry below the key; entry wanted
  logic            q_above;                     // an entry beyond the range
  logic [G-1:0]    q_rem, e_rem;                // beats still to give
  assign q_hi = q_op == RANGE ? KW'(q_value) : q_key;
  always_comb begin
    q_above = 1'b0;
    q_rem   = '0;
    for (int i = 0; i < M; i++) begin
      q_lt[i]  = (LM+1)'(i) < q_cnt && q_k[i] < q_key;
      q_hit[i] = (LM+1)'(i) < q_cnt && q_k[i] >= q_key && q_k[i] <= q_hi;
      if ((LM+1)'(i) < q_cnt && q_k[i] > q_hi) q_above = 1'b1;
    end
    for (int g = 0; g < G; g++) q_rem[g] = |q_hit[4*g +: 4];
  end
  logic e_more;                                 // range: the next leaf may have entries of it
  always_ff @(posedge clk) begin
    if (a_go) begin
      q_op   <= pop[S];
      q_key  <= pkey[S];
      q_id   <= pid[S];
      q_slot <= pslot[S];
    end
    if (q_ready) q_v <= a_go;
    if (e_ready) begin
      e_v     <= q_v;
      e_op    <= q_op;   e_key  <= q_key;  e_id  <= q_id;  e_slot <= q_slot;
      e_tag   <= q_tag;  e_value <= q_value;
      e_cnt   <= q_cnt;  e_nv   <= q_nv;   e_next <= q_next;
      e_k     <= q_k;    e_val  <= q_val;
      e_lt    <= q_lt;   e_hit  <= q_hit;
      e_more  <= q_nv && !q_above;
    end
    e_new <= e_ready && q_v;
    if (rst || flush) q_v <= 1'b0;
    if (rst) e_v <= 1'b0;
  end
  // the range in A waits for its leaf to arrive in E
  assign again = e_v && e_new && e_op == RANGE && e_more;
  assign a_end = e_v && e_new && e_op == RANGE && !e_more;
  always_ff @(posedge clk) begin
    if (a_go && pop[S] == RANGE) a_wait <= 1'b1;
    else if (again || a_end) a_wait <= 1'b0;
    if (rst || flush) a_wait <= 1'b0;
  end

  // ---------------------------------------------------------------------------------------------- execution
  logic             o_ready, o_put, o_last, found, grow, split, refuse, no_leaf;
  logic [LN:0]      leaves;                     // leaves in use
  logic [1:0]       o_status;
  logic [3:0]       o_mask;
  logic [3:0][EW-1:0] grp, o_data;
  logic [G-1:0]     cur;                        // beat given now, one-hot
  assign found   = |e_hit;
  assign grow    = e_v && e_op == INSERT && !found;
  assign no_leaf = leaves[LN];
  assign refuse  = grow && e_cnt[LM] && no_leaf;
  assign split   = grow && e_cnt[LM] && !no_leaf;
  assign cur     = e_rem & (~e_rem + 1'b1);
  always_comb begin
    grp    = '0;
    o_mask = '0;
    for (int g = 0; g < G; g++)
      for (int l = 0; l < 4; l++) if (cur[g]) begin
        grp[l]    = grp[l] | {e_k[4*g+l], e_val[4*g+l]};
        o_mask[l] = o_mask[l] | e_hit[4*g+l];
      end
    o_data = grp;
    if (e_op != RANGE) begin                    // the entry found, in lane 0
      o_data[0] = '0;
      for (int l = 0; l < 4; l++) if (o_mask[l]) o_data[0] = o_data[0] | grp[l];
      o_mask = {3'b0, found};
    end
  end
  assign o_status = e_op == RANGE ? 2'd3 : refuse ? 2'd2 : {1'b0, found};
  assign o_last   = e_op != RANGE || (!e_more && (e_rem & ~cur) == '0);
  assign o_put    = e_v && o_ready && (st == HIGH || (st == RUN && !split)) && !(e_op == RANGE && e_more && e_rem == '0);
  assign e_done   = (o_put && (e_op != RANGE || (e_rem & ~cur) == '0)) ||
                    (e_v && e_op == RANGE && e_more && e_rem == '0);
  assign commit   = e_done && (e_op != RANGE || !e_more);
  assign flush    = split && st == RUN;
  always_ff @(posedge clk)
    if (e_ready) e_rem <= q_rem;
    else if (o_put) e_rem <= e_rem & ~cur;

  // new leaf: entries below the key stay, the others move up (INSERT) or down (DELETE)
  logic [M:0][EW-1:0]   ins;                    // with the new entry
  logic [M-1:0][EW-1:0] w_pair;
  logic [LM:0]          w_n;
  logic                 w_nv;
  logic [LN-1:0]        w_next;
  always_comb begin
    for (int i = 0; i <= M; i++) begin
      if (i < M && e_lt[(i < M) ? i : 0]) ins[i] = {e_k[(i < M) ? i : 0], e_val[(i < M) ? i : 0]};
      else if (i == 0 || e_lt[(i == 0) ? 0 : i-1]) ins[i] = {e_key, e_value};
      else ins[i] = {e_k[(i == 0) ? 0 : i-1], e_val[(i == 0) ? 0 : i-1]};
    end
    w_n = e_cnt; w_nv = e_nv; w_next = e_next;
    for (int i = 0; i < M; i++) w_pair[i] = ins[i];
    if (st == HIGH) begin
      for (int i = 0; i < H; i++) w_pair[i] = ins[i+H+1];
      w_n = (LM+1)'(H);
    end else if (split) begin
      w_n = (LM+1)'(H + 1); w_nv = 1'b1; w_next = leaves[LN-1:0];
    end else if (e_op == DELETE) begin
      for (int i = 0; i < M; i++)
        w_pair[i] = (e_lt[i] || i == M - 1) ? {e_k[i], e_val[i]} : {e_k[(i == M - 1) ? i : i+1], e_val[(i == M - 1) ? i : i+1]};
      w_n = e_cnt - 1'b1;
    end else if (found) begin
      for (int i = 0; i < M; i++) w_pair[i] = {e_k[i], e_hit[i] ? e_value : e_val[i]};
    end else w_n = e_cnt + 1'b1;
    if (st == INIT) begin w_n = '0; w_nv = 1'b0; end
  end
  assign w_node = {w_n, w_nv, w_next, w_pair};
  assign l_we   = st == INIT || flush || (e_done && ((e_op == INSERT && !refuse) || (e_op == DELETE && found)));
  assign l_wa   = st == INIT ? '0 : st == HIGH ? leaves[LN-1:0] : e_id[0];

  // ---------------------------------------------------------------------------------------------- splits
  logic [LV-1:0][LN-1:0]  used;                 // inner nodes in use on each level
  logic [LV-1:0][LN-1:0]  t_id;                 // way down of the command that split the leaf
  logic [LV-1:0][LM-1:0]  t_slot;
  logic [KW-1:0]          up_sep;               // goes into the node above: new separator and the child right of it
  logic [LN-1:0]          up_child;
  logic [LM:0]            n_cnt;
  logic [M-1:0][LN-1:0]   n_child;
  logic [M-2:0][KW-1:0]   n_sep;
  logic [LM-1:0]          n_slot;
  logic [M:0][LN-1:0]     m_child;
  logic [M-1:0][KW-1:0]   m_sep;
  logic                   root;                 // the old root was divided: new one on this level
  assign root = lev == height;
  always_comb begin
    for (int i = 0; i <= M; i++)
      if (i <= int'(n_slot)) m_child[i] = n_child[(i < M) ? i : 0];
      else if (i == int'(n_slot) + 1) m_child[i] = up_child;
      else m_child[i] = n_child[(i == 0) ? 0 : i-1];
    for (int i = 0; i < M; i++)
      if (i < int'(n_slot)) m_sep[i] = n_sep[(i < M - 1) ? i : 0];
      else if (i == int'(n_slot)) m_sep[i] = up_sep;
      else m_sep[i] = n_sep[(i == 0) ? 0 : i-1];
    for (int i = 0; i < M; i++) w_child[i] = m_child[i];
    for (int i = 0; i < M - 1; i++) w_sep[i] = m_sep[i];
    w_cnt = n_cnt[LM] ? (LM+1)'(H + 1) : n_cnt + 1'b1;
    if (st == HALF) begin
      for (int i = 0; i < H; i++) w_child[i] = m_child[i+H+1];
      for (int i = 0; i < H - 1; i++) w_sep[i] = m_sep[i+H+1];
      w_cnt = (LM+1)'(H);
    end
  end
  assign s_rd   = st == READ && !root;
  assign s_we   = st == MERGE || st == HALF;
  assign s_node = st == HALF ? used[lev] : t_id[lev];
  always_ff @(posedge clk) begin
    case (st)
      INIT: st <= RUN;
      RUN: if (split) st <= HIGH;
      HIGH: if (e_done) begin                   // upper half of the leaf, and the answer
        st       <= READ;
        lev      <= 4'd1;
        up_sep   <= ins[H+1][EW-1 -: KW];
        up_child <= leaves[LN-1:0];
        t_id     <= e_id;
        t_slot   <= e_slot;
      end
      READ: st <= LOAD;
      LOAD: begin
        st      <= MERGE;
        n_cnt   <= root ? (LM+1)'(1) : s_cnt[lev];
        n_child <= root ? '0 : s_child[lev];    // the old root is node 0
        n_sep   <= s_sep[lev];
        n_slot  <= t_slot[lev];                 // 0 on a level the tree did not reach
        if (root) height <= height + 1'b1;
      end
      MERGE: st <= n_cnt[LM] ? HALF : RUN;
      default: begin                            // HALF: upper half of the inner node
        st        <= READ;
        lev       <= lev + 1'b1;
        up_sep    <= m_sep[H];
        up_child  <= used[lev];
        used[lev] <= used[lev] + 1'b1;
      end
    endcase
    if (st == HIGH && e_done) leaves <= leaves + 1'b1;
    if (e_done && grow && !refuse) entries <= entries + 1'b1;
    if (e_done && e_op == DELETE && found) entries <= entries - 1'b1;
    if (rst) begin
      st <= INIT; height <= 4'd1; leaves <= (LN+1)'(1); entries <= '0;
      for (int k = 0; k < LV; k++) used[k] <= LN'(1);
    end
  end

  // ---------------------------------------------------------------------------------------------- answers: two places
  localparam int OW = TW + 2 + 1 + 4 + 4 * EW;
  logic [OW-1:0] o_new, o_wait;
  logic          w_v;
  assign o_new   = {e_tag, o_status, o_last, o_mask, o_data};
  assign o_ready = !w_v;
  always_ff @(posedge clk) begin
    if (out_ready || !out_valid) begin
      out_valid <= w_v || o_put;
      {out_tag, out_status, out_last, out_mask, out_data} <= w_v ? o_wait : o_new;
      w_v       <= 1'b0;
    end else if (o_put) begin
      w_v    <= 1'b1;
      o_wait <= o_new;
    end
    if (rst) begin out_valid <= 1'b0; w_v <= 1'b0; end
  end
endmodule
