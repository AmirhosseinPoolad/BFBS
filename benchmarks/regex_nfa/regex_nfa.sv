// Regular expression matcher for byte streams: position (Glushkov) automata, loaded at run time, one byte per clock.
//
// Every character class written in an expression is one position. A position is active after a byte if the byte is in its
// class and the position may follow one that was active before, or may start a match here. All active positions are kept
// at the same time, so there is no backtracking and the speed does not depend on expression or data:
//   active' = (follow(active) | first_any | first_bos at the first byte of a record) & class(byte)
//   rule r matches at this byte if a position of accept[r] is in active'
// The compiler of the rules computes these sets. The E groups work side by side on the same bytes; each has P positions,
// shared by its R rules as the compiler likes. Rule number = R * group + rule in the group.
//
// Input: records of one or more bytes, in_last with the last one. A match lies within one record.
// Output: one beat for each byte at which a rule is reported, and always one for the last byte of a record (rsp_last):
//   rsp_offset  position of the byte in the record, from 0, modulo 2^OW
//   rsp_rules   rules reported here, that is matches that END at this byte; the start is not known
//   rsp_seen    rules that matched at this or an earlier byte of the record
// Rule flags: end_only  the rule matches at the last byte of a record only ($)
//             once      the rule is reported at its first match in a record only
// ^ is expressed by first_bos instead of first_any, separately for each position. An expression that also matches the
// empty string is not reported for that. Counted repetition has to be written out in positions.
//
// A byte taken in clock 0 gives its beat in clock 4. While rsp_valid waits for rsp_ready everything stands still.
//
// Configuration: cfg_addr = {kind[1:0], group[2:0], index[7:0], word[2:0]}, 32 bits of the set at bit 32 * word:
//   kind 0  class table: positions whose class contains byte `index`
//   kind 1  follow: positions that may come after position `index`
//   kind 2  accept: last positions of rule `index` of the group
//   kind 3  index 0 first_any, 1 first_bos (positions), 2 once, 3 end_only (rules)
// Addresses without a register behind them are accepted and ignored. A write is taken between records only, when the
// pipeline is empty; from the end of a record on, a waiting write (cfg_valid) goes before the next record.
// rst (synchronous, active high) drops the record in work and its beats and keeps the configuration. in_ready and
// cfg_ready are low during rst. After power-up everything has to be written once.
//
// The class tables are block RAM with a clocked read (P bits x 256 for each group), all other sets are registers, because
// every bit of them is used in every clock.

module nfa_group #(
  parameter int P = 64,
  parameter int R = 8
) (
  input  logic          clk,
  input  logic          en,                     // pipeline moves
  // configuration
  input  logic          we,
  input  logic [1:0]    kind,
  input  logic [7:0]    idx,
  input  logic [2:0]    word,
  input  logic [31:0]   data,
  // byte, then its flags one and two clocks later
  input  logic [7:0]    char_in,
  input  logic          v1,
  input  logic          bos1,
  input  logic          last2,
  output logic [R-1:0]  hit,                    // stage 3
  output logic [R-1:0]  once
);
  localparam int NW = P / 32;

  logic [P-1:0]         cls;                    // stage 1: positions whose class contains the byte
  logic [P-1:0]         act;                    // stage 2: active positions
  logic [P-1:0]         reach, start;
  logic [P-1:0][P-1:0]  follow;
  logic [R-1:0][P-1:0]  accept;
  logic [P-1:0]         first_any, first_bos;
  logic [R-1:0]         end_only;

  for (genvar w = 0; w < NW; w++) begin : g_cls
    logic [31:0] mem [256];
    logic [31:0] q;
    always_ff @(posedge clk) begin
      if (we && kind == 2'd0 && word == 3'(w)) mem[idx] <= data;
      if (en) q <= mem[char_in];
    end
    assign cls[32*w +: 32] = q;
  end

  for (genvar i = 0; i < P; i++) begin : g_follow
    logic [P-1:0] row;
    always_ff @(posedge clk)
      if (we && kind == 2'd1 && idx == 8'(i))
        for (int w = 0; w < NW; w++) if (word == 3'(w)) row[32*w +: 32] <= data;
    assign follow[i] = row;
  end

  for (genvar r = 0; r < R; r++) begin : g_accept
    logic [P-1:0] row;
    always_ff @(posedge clk)
      if (we && kind == 2'd2 && idx == 8'(r))
        for (int w = 0; w < NW; w++) if (word == 3'(w)) row[32*w +: 32] <= data;
    assign accept[r] = row;
  end

  always_ff @(posedge clk)
    if (we && kind == 2'd3) begin
      for (int w = 0; w < NW; w++)
        if (word == 3'(w)) begin
          if (idx == 8'd0) first_any[32*w +: 32] <= data;
          if (idx == 8'd1) first_bos[32*w +: 32] <= data;
        end
      if (word == 3'd0 && idx == 8'd2) once     <= data[R-1:0];
      if (word == 3'd0 && idx == 8'd3) end_only <= data[R-1:0];
    end

  always_comb begin
    reach = '0;
    for (int i = 0; i < P; i++) reach |= follow[i] & {P{act[i]}};
  end
  // The first byte of a record does not look at the old state, which therefore needs no clearing.
  assign start = first_any | (bos1 ? first_bos : reach);

  always_ff @(posedge clk)
    if (en) begin
      if (v1) act <= start & cls;
      for (int r = 0; r < R; r++) hit[r] <= |(act & accept[r]) && (last2 || !end_only[r]);
    end
endmodule

// ---------------------------------------------------------------------------------------------------------------------
module regex_nfa #(
  parameter int E  = 2,                         // groups, 1..8
  parameter int P  = 64,                        // positions of a group, a multiple of 32, 32..256
  parameter int R  = 8,                         // rules of a group, 1..32
  parameter int OW = 32                         // offset width
) (
  input  logic            clk,
  input  logic            rst,
  // configuration
  input  logic            cfg_valid,
  output logic            cfg_ready,
  input  logic [15:0]     cfg_addr,
  input  logic [31:0]     cfg_data,
  // records
  input  logic            in_valid,
  output logic            in_ready,
  input  logic [7:0]      in_data,
  input  logic            in_last,
  // matches
  output logic            rsp_valid,
  input  logic            rsp_ready,
  output logic [OW-1:0]   rsp_offset,
  output logic [E*R-1:0]  rsp_rules,
  output logic [E*R-1:0]  rsp_seen,
  output logic            rsp_last
);
  logic           en, take, we;
  logic           bos;                          // the next byte is the first of a record
  logic [OW-1:0]  offset;
  logic           v1, v2, v3;
  logic           bos1, bos2, bos3;
  logic           last1, last2, last3;
  logic [OW-1:0]  offset1, offset2, offset3;
  logic [E*R-1:0] hit, once;
  logic [E*R-1:0] seen, prior, report;

  assign en        = !rsp_valid || rsp_ready;
  assign in_ready  = en && !(bos && cfg_valid) && !rst;
  assign cfg_ready = bos && !v1 && !v2 && !v3 && !rst;
  assign take      = in_valid && in_ready;
  assign we        = cfg_valid && cfg_ready;

  for (genvar g = 0; g < E; g++) begin : g_group
    nfa_group #(.P(P), .R(R)) u_group (
      .clk(clk), .en(en),
      .we(we && cfg_addr[13:11] == 3'(g)), .kind(cfg_addr[15:14]), .idx(cfg_addr[10:3]), .word(cfg_addr[2:0]),
      .data(cfg_data),
      .char_in(in_data), .v1(v1), .bos1(bos1), .last2(last2),
      .hit(hit[g*R +: R]), .once(once[g*R +: R]));
  end

  assign prior = bos3 ? '0 : seen;
  assign report = hit & ~(once & prior);

  always_ff @(posedge clk) begin
    if (take) begin
      bos    <= in_last;
      offset <= in_last ? '0 : offset + 1'b1;
    end
    if (en) begin
      v1 <= take;
      v2 <= v1;
      v3 <= v2;
      {bos1, last1, offset1} <= {bos, in_last, offset};
      {bos2, last2, offset2} <= {bos1, last1, offset1};
      {bos3, last3, offset3} <= {bos2, last2, offset2};
      if (v3) seen <= prior | hit;
      rsp_valid  <= v3 && (last3 || report != '0);
      rsp_last   <= last3;
      rsp_offset <= offset3;
      rsp_rules  <= report;
      rsp_seen   <= prior | hit;
    end
    if (rst) begin
      bos       <= 1'b1;
      offset    <= '0;
      v1        <= 1'b0;
      v2        <= 1'b0;
      v3        <= 1'b0;
      rsp_valid <= 1'b0;
    end
  end
endmodule
