// hash_join: equi-join of two streams of {key, payload} tuples with a partitioned, chained hash table in on-chip memory.
//
// A join takes three steps: a command, the build relation, the probe relation. The build tuples are stored in a hash table; then
// every probe tuple is compared with the build tuples of its bucket and the result rows leave on the output port, followed by
// one end beat.
//
//   mode 0  inner       one row for every pair with equal keys
//   mode 1  left outer  the same, and one row with out_match = 0 for a probe tuple without a partner
//   mode 2  semi        one row for a probe tuple that has a partner
//   mode 3  anti        one row (out_match = 0) for a probe tuple that has none
//
// Row: out_key, out_build and out_probe are the key and the payloads. out_build is 0 in modes 2 and 3 and where out_match is 0. Rows
// come in no particular order. Both relations may hold any number of equal keys.
// End beat (out_end = 1): out_key = number of rows, out_build = build tuples dropped, out_probe = number of probe tuples, out_match = 0.
// The three numbers are counted modulo 2^32 and nothing reports a wrap. The probe relation may be of any length, and at two tuples
// per clock its number wraps after 2^31 clocks: for relations of that size the host must count the tuples and rows itself.
//
// Capacity: each of the 2^PB partitions holds 2^AB build tuples. Further ones are dropped and counted; a join with drops is
// not complete and must be repeated on smaller pieces.
//
// Ports (all valid / ready). cmd is taken between joins. An input beat carries two tuples, in_keep tells which are present (none is
// allowed too); in_last ends a relation, so an empty relation is one beat with in_last = 1 and in_keep = 0. The first beats
// after the command belong to the build relation up to its in_last, the next ones to the probe relation.
//
// Hash: h = CRC-32C of the key (reflected, start value 0, no final inversion). h[PB-1:0] is the partition, the next BB bits are the bucket.
//
// Operation. Every partition has a FIFO for each of the two tuples of a beat, a table of bucket heads and a memory of nodes {key, payload,
// next}. New nodes go to the front of the chain. A partition builds one tuple per clock; a probe tuple takes 4 clocks and 2 more
// for each node of its chain (modes 2 and 3 stop at the first equal key), plus one for a row without partner. 16 partitions
// therefore keep up with two probe tuples per clock if the tuples spread evenly, the chains have two nodes on average and the rows are
// not more than one per clock, which is what the output port carries. If one FIFO is nearly full, the input waits.
// The two FIFOs of a partition are served in turn, and so are the partitions at the output.
//
// A head is valid if it carries the number of the current join (EW bits), so the table need not be cleared for each. It is cleared after reset
// and after every 2^EW - 1 joins, in 2^BB clocks during which cmd_ready is low or the first input beat waits.
//
// Reset (one clock is enough) drops the current join.
//
// Parameters: PB >= 1, AB >= 1, BB >= 1, PB + BB <= 32, EW >= 1, FB >= 4 (FIFO depth 2^FB).

module hash_join #(
  parameter int PB = 4,                        // log2 partitions
  parameter int AB = 15,                       // log2 build tuples per partition
  parameter int BB = 15,                       // log2 buckets per partition
  parameter int EW = 8,                        // bits of the join number
  parameter int FB = 9                         // log2 FIFO depth
) (
  input  logic             clk,
  input  logic             rst,

  input  logic             cmd_valid,
  output logic             cmd_ready,
  input  logic [1:0]       cmd_mode,

  input  logic             in_valid,
  output logic             in_ready,
  input  logic             in_last,
  input  logic [1:0]       in_keep,
  input  logic [1:0][31:0] in_key,
  input  logic [1:0][31:0] in_pay,

  output logic             out_valid,
  input  logic             out_ready,
  output logic             out_end,
  output logic             out_match,
  output logic [31:0]      out_key,
  output logic [31:0]      out_build,
  output logic [31:0]      out_probe
);
  localparam int NP = 1 << PB;
  localparam int TW = BB + 64;                 // tuple in a FIFO: bucket, key, payload
  localparam int RW = 97;                      // row: match, key, build payload, probe payload

  function automatic logic [31:0] crc32c(input logic [31:0] key);
    crc32c = key;
    for (int i = 0; i < 32; i++) crc32c = crc32c[0] ? (crc32c >> 1) ^ 32'h82f63b78 : crc32c >> 1;
  endfunction

  // ---- sequencer ----
  typedef enum logic [2:0] {CLEAR, IDLE, BUILD, BDRAIN, PROBE, PDRAIN, FINISH} state_t;
  state_t          state;
  logic            again;                      // a command waits for the end of CLEAR
  logic [BB-1:0]   ca;                         // bucket being cleared
  logic [EW-1:0]   epoch;                      // 0: no join, tag of cleared heads
  logic [1:0]      mode;
  logic            quiet;                      // nothing under way in a drain state
  logic            all_quiet;
  logic            nearly_full;
  logic            end_go;                     // end beat goes to the output register

  assign cmd_ready = state == IDLE;
  assign in_ready  = (state == BUILD || state == PROBE) && !nearly_full;
  wire   in_fire   = in_valid && in_ready;

  always_ff @(posedge clk) begin
    quiet <= (state == BDRAIN || state == PDRAIN) && all_quiet;
    case (state)
      CLEAR: begin
        ca <= ca + BB'(1);
        if (ca == '1) state <= again ? BUILD : IDLE;
      end
      IDLE: if (cmd_valid) begin
        mode  <= cmd_mode;
        again <= 1'b1;
        epoch <= epoch == '1 ? EW'(1) : epoch + EW'(1);
        state <= epoch == '1 ? CLEAR : BUILD;
      end
      BUILD:  if (in_fire && in_last) state <= BDRAIN;
      BDRAIN: if (quiet) state <= PROBE;
      PROBE:  if (in_fire && in_last) state <= PDRAIN;
      PDRAIN: if (quiet) state <= FINISH;
      FINISH: if (out_valid && out_end && out_ready) state <= IDLE;
      default: state <= CLEAR;
    endcase
    if (rst) begin
      state <= CLEAR;
      again <= 1'b0;
      ca    <= '0;
      epoch <= '0;
    end
  end

  // ---- input register and hash ----
  logic [1:0]         i_v;
  logic [1:0][TW-1:0] i_t;
  logic [1:0][PB-1:0] i_p;
  always_ff @(posedge clk) i_v <= rst ? '0 : in_keep & {2{in_fire}};
  for (genvar l = 0; l < 2; l++) begin : g_in
    wire [31:0] h = crc32c(in_key[l]);
    always_ff @(posedge clk) begin
      i_p[l] <= h[PB-1:0];
      i_t[l] <= {h[PB+:BB], in_key[l], in_pay[l]};
    end
  end

  // ---- partitions ----
  wire building = state == BUILD || state == BDRAIN;
  wire probing  = state == PROBE || state == PDRAIN;
  logic [NP-1:0]         p_full, p_quiet, p_drop;
  // output tree: node n has the children 2n and 2n+1; 1 .. NP-1 are registers, NP .. 2NP-1 the partitions
  logic [NP-1:1]           t_v;
  logic [NP-1:1][RW-1:0]   t_d;
  logic [NP-1:0]           p_v;
  logic [NP-1:0][RW-1:0]   p_d;
  logic [2*NP-1:1]         r_v, r_rdy;
  logic [2*NP-1:1][RW-1:0] r_d;
  assign r_v = {p_v, t_v};
  assign r_d = {p_d, t_d};
  for (genvar p = 0; p < NP; p++) begin : g_part
    logic [1:0] push;
    assign push = {i_v[1] && i_p[1] == PB'(p), i_v[0] && i_p[0] == PB'(p)};
    hash_join_part #(.AB(AB), .BB(BB), .EW(EW), .FB(FB)) u_part (
      .clk, .rst, .clear(state == CLEAR), .ca, .epoch, .mode, .building, .probing, .push, .tuple(i_t),
      .full(p_full[p]), .quiet(p_quiet[p]), .drop(p_drop[p]), .o_v(p_v[p]), .o_rdy(r_rdy[NP+p]), .o_d(p_d[p]));
  end

  // ---- output tree: round-robin merge of two in every node ----
  for (genvar n = 1; n < NP; n++) begin : g_tree
    logic          pref;                       // child that goes first if both have a row
    wire           sel = r_v[2*n + 1] && (pref || !r_v[2*n]);
    wire           en  = !r_v[n] || r_rdy[n];
    assign r_rdy[2*n]     = en && !sel;
    assign r_rdy[2*n + 1] = en && sel;
    always_ff @(posedge clk) begin
      if (en) begin
        t_v[n] <= r_v[2*n] || r_v[2*n + 1];
        t_d[n] <= sel ? r_d[2*n + 1] : r_d[2*n];
        if (r_v[2*n] || r_v[2*n + 1]) pref <= !sel;
      end
      if (rst) begin
        t_v[n] <= 1'b0;
        pref   <= 1'b0;
      end
    end
  end

  always_ff @(posedge clk) begin
    nearly_full <= |p_full;
  end
  assign all_quiet = &p_quiet && t_v == '0;   // p_quiet covers the input register

  // ---- counters, output register ----
  logic [31:0]   rows, drops, probes;
  logic [PB:0]   dsum;
  always_comb begin
    dsum = '0;
    for (int p = 0; p < NP; p++) dsum = dsum + (PB+1)'(p_drop[p]);
  end
  wire o_en = !out_valid || out_ready;
  assign r_rdy[1] = o_en;
  assign end_go   = state == FINISH && o_en && !(out_valid && out_end);

  always_ff @(posedge clk) begin
    if (state == IDLE) begin
      rows   <= '0;
      drops  <= '0;
      probes <= '0;
    end else begin
      rows   <= rows + 32'(r_v[1] && o_en);
      drops  <= drops + 32'(dsum);
      probes <= probes + (state == PROBE && in_fire ? 32'(in_keep[0]) + 32'(in_keep[1]) : 32'd0);
    end
    if (o_en) begin
      out_valid <= r_v[1] || end_go;
      out_end   <= end_go;
      {out_match, out_key, out_build, out_probe} <= end_go ? {1'b0, rows, drops, probes} : r_d[1];
    end
    if (rst) out_valid <= 1'b0;
  end
endmodule

// One partition: input FIFOs, bucket heads, nodes, build pipeline and probe state machine
module hash_join_part #(
  parameter int AB = 15,
  parameter int BB = 15,
  parameter int EW = 8,
  parameter int FB = 9
) (
  input  logic                 clk,
  input  logic                 rst,
  input  logic                 clear,          // write head ca with tag 0
  input  logic [BB-1:0]        ca,
  input  logic [EW-1:0]        epoch,
  input  logic [1:0]           mode,
  input  logic                 building,
  input  logic                 probing,
  input  logic [1:0]           push,
  input  logic [1:0][BB+63:0]  tuple,
  output logic                 full,           // few places left in a FIFO
  output logic                 quiet,
  output logic                 drop,
  output logic                 o_v,
  input  logic                 o_rdy,
  output logic [96:0]          o_d
);
  localparam int TW = BB + 64;

  // ---- FIFOs, taken in turn ----
  logic [1:0]         f_v, f_full, f_empty, f_pop;
  logic [1:0][TW-1:0] f_d;
  for (genvar l = 0; l < 2; l++) begin : g_fifo
    hash_join_fifo #(.W(TW), .FB(FB)) u_fifo (
      .clk, .rst, .push(push[l]), .d(tuple[l]), .full(f_full[l]), .empty(f_empty[l]), .v(f_v[l]), .pop(f_pop[l]), .q(f_d[l]));
  end
  assign full = |f_full;

  typedef enum logic [2:0] {WAIT, H0, H1, H2, N1, N2, NONE} pstate_t;
  pstate_t        ps;
  logic           turn;                        // lane that goes first
  wire            lane = f_v[1] && (turn || !f_v[0]);
  wire            take = |f_v && (building || (probing && ps == WAIT));
  wire [TW-1:0]   f_t  = lane ? f_d[1] : f_d[0];
  assign f_pop = {take && lane, take && !lane};

  // ---- memories, two clocks from address to data ----
  logic              h_we, h_re, n_we, n_re;
  logic [BB-1:0]     h_wa, h_ra;
  logic [EW+AB-1:0]  h_wd, h_q;                // tag, address
  logic [AB-1:0]     n_wa, n_ra;
  logic [AB+64:0]    n_wd, n_q;                // next valid, next, key, payload
  hash_join_ram #(.W(EW + AB), .A(BB)) u_head (.clk, .we(h_we), .wa(h_wa), .wd(h_wd), .re(h_re), .ra(h_ra), .q(h_q));
  hash_join_ram #(.W(AB + 65), .A(AB)) u_node (.clk, .we(n_we), .wa(n_wa), .wd(n_wd), .re(n_re), .ra(n_ra), .q(n_q));

  // ---- build: t0 is the tuple register and the read of the head, t2 writes head and node ----
  logic [TW-1:0]     t0, t1, t2;               // t0 is also the probe tuple
  logic              b0, b1, b2;
  logic              w1, w2;                   // heads written one and two clocks ago, too late for the read
  logic [BB-1:0]     w1_b, w2_b;
  logic [AB-1:0]     w1_a, w2_a;
  logic [AB:0]       used;
  wire               fits  = !used[AB];
  wire               put   = b2 && fits;
  wire [BB-1:0]      b2_b  = t2[TW-1:64];
  wire               fwd1  = w1 && w1_b == b2_b;
  wire               fwd2  = w2 && w2_b == b2_b;
  wire               hv    = h_q[EW+AB-1:AB] == epoch;
  wire [AB-1:0]      first = fwd1 ? w1_a : fwd2 ? w2_a : h_q[AB-1:0];

  assign h_we = clear || put;
  assign h_wa = clear ? ca : b2_b;
  assign h_wd = clear ? '0 : {epoch, used[AB-1:0]};
  assign n_we = put;
  assign n_wa = used[AB-1:0];
  assign n_wd = {hv || fwd1 || fwd2, first, t2[63:0]};
  assign drop = b2 && !fits;

  always_ff @(posedge clk) begin
    if (take) begin
      t0   <= f_t;
      turn <= !lane;
    end
    {t1, t2}     <= {t0, t1};
    {b0, b1, b2} <= {take && building, b0, b1};
    {w1, w2}     <= {put, w1};
    {w1_b, w2_b} <= {b2_b, w1_b};
    {w1_a, w2_a} <= {used[AB-1:0], w1_a};
    if (put) used <= used + (AB+1)'(1);
    if (!building && !probing) used <= '0;
    if (rst) begin
      {b0, b1, b2, w1, w2} <= '0;
      turn <= 1'b0;
    end
  end

  // ---- probe ----
  wire  semi   = mode == 2'd2;
  wire  anti   = mode == 2'd3;
  logic found;
  wire  hit    = n_q[63:32] == t0[63:32];
  wire  nv     = n_q[AB+64];
  wire  o_free = !o_v || o_rdy;
  wire  row    = ps == N2 && hit && !anti;     // row with a partner
  wire  go     = ps == N2 && !(row && !o_free);
  wire  none   = ps == NONE;
  wire  stop   = hit && (semi || anti);

  assign h_ra = t0[TW-1:64];
  assign h_re = b0 || ps == H0;
  assign n_ra = ps == H2 ? h_q[AB-1:0] : n_q[AB+63:64];
  assign n_re = (ps == H2 && hv) || (go && nv && !stop);

  always_ff @(posedge clk) begin
    case (ps)
      WAIT: if (take && probing) ps <= H0;
      H0:   ps <= H1;
      H1:   ps <= H2;
      H2:   ps <= hv ? N1 : mode[0] ? NONE : WAIT;
      N1:   ps <= N2;
      N2:   if (go) ps <= n_re ? N1 : (found || hit || !mode[0]) ? WAIT : NONE;
      NONE: if (o_free) ps <= WAIT;
      default: ps <= WAIT;
    endcase
    if (ps == H0)  found <= 1'b0;
    if (go && hit) found <= 1'b1;
    if (o_free) begin
      o_v <= row || none;
      o_d <= {row, t0[63:32], row && !semi ? n_q[31:0] : 32'd0, t0[31:0]};
    end
    if (rst) begin
      ps  <= WAIT;
      o_v <= 1'b0;
    end
  end

  assign quiet = push == '0 && f_empty == '1 && f_v == '0 && !b0 && !b1 && !b2 && ps == WAIT && !o_v;
endmodule

// FIFO in a memory with clocked read; q is an output register that holds the oldest entry while v is high
module hash_join_fifo #(
  parameter int W  = 79,
  parameter int FB = 9
) (
  input  logic         clk,
  input  logic         rst,
  input  logic         push,
  input  logic [W-1:0] d,
  output logic         full,                   // at most 4 places left in the memory
  output logic         empty,
  output logic         v,
  input  logic         pop,
  output logic [W-1:0] q
);
  logic [W-1:0]  mem [1 << FB];
  logic [FB:0]   wp, rp;
  wire  [FB:0]   n     = wp - rp;
  assign empty = n == '0;
  wire           rd    = !empty && (!v || pop);
  always_ff @(posedge clk) begin
    if (push) mem[wp[FB-1:0]] <= d;
    if (rd) q <= mem[rp[FB-1:0]];
    wp   <= wp + (FB+1)'(push);
    rp   <= rp + (FB+1)'(rd);
    full <= n >= (FB+1)'((1 << FB) - 4);
    v    <= rd || (v && !pop);
    if (rst) begin
      wp   <= '0;
      rp   <= '0;
      full <= 1'b0;
      v    <= 1'b0;
    end
  end
endmodule

// Memory with one write and one read port; data two clocks after the address, held while re is low
module hash_join_ram #(
  parameter int W = 80,
  parameter int A = 15
) (
  input  logic         clk,
  input  logic         we,
  input  logic [A-1:0] wa,
  input  logic [W-1:0] wd,
  input  logic         re,
  input  logic [A-1:0] ra,
  output logic [W-1:0] q
);
  logic [W-1:0] mem [1 << A];
  logic [W-1:0] m;
  always_ff @(posedge clk) begin
    if (we) mem[wa] <= wd;
    if (re) m <= mem[ra];
    q <= m;
  end
endmodule
