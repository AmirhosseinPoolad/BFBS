// Quantum state-vector simulator: applies controlled single-qubit gates to all 2^N amplitudes of an N-qubit state and
// measures single qubits.
//
// The state lives in 2^LP banks, one amplitude per bank and address: bits LP-1:0 of the index select the bank (lane), the
// others the address. A pass over the state moves one word (2^LP amplitudes) per clock through 2^(LP-1) gate units. A unit
// takes the two amplitudes a0, a1 whose indices differ in the target qubit only and multiplies them with a complex
// 2x2 matrix, on 16 multipliers of 25 x 18 bits. pair_net brings the pairs together, for any target qubit at full rate:
//   target < LP    the pair lies in one word; lanes are permuted so that the target takes the place of the top lane bit
//   target >= LP   the pair lies in two words, read one after the other; their halves are exchanged
// Both are their own inverse, so the same network puts the results back in place. A gate takes 2^(N-LP) + 13
// clocks from one command to the next.
//
// Commands (cmd_valid/cmd_ready, one at a time); each ends with one response beat (rsp_valid/rsp_ready):
//   op 0 INIT     state := basis state cmd_index
//   op 1 GATE     matrix cmd_mat on qubit cmd_target, where the index agrees with cmd_index in all bits set in cmd_ctrl
//                 (bit cmd_target of cmd_ctrl has to be 0)
//   op 2 PROB     rsp_p1 := probability of 1 for qubit cmd_target, rsp_p0 := probability of 0
//   op 3 MEASURE  as PROB, then rsp_bit := outcome drawn with the uniform random number cmd_rand / 2^24, the amplitudes of
//                 the other outcome are cleared and the rest is scaled back to norm 1
//   op 4 READ     rsp_amp := amplitude cmd_index
//   op 5 WRITE    amplitude cmd_index := cmd_mat[49:0]
// Other codes change nothing and answer with rsp_err. cmd_target has to be below N.
// INIT has to come first after power-up. rst (synchronous, active high) stops a command. A stopped PROB or READ leaves the
// state as it was; after any other stopped command the state is undefined and needs a new INIT.
//
// Number formats, two's complement:
//   amplitude     {imaginary, real}, each AW = 25 bits, 23 of them fraction
//   matrix        {u11, u10, u01, u00}, each {imaginary, real} of CW = 18 bits, 16 of them fraction
//   probability   unsigned, 26 bits, 24 of them fraction, truncated
// A gate result is computed exactly, rounded to the nearest amplitude step (half up) and saturated; pairs that the controls
// exclude do not change at all. Probabilities are sums of exact squares.
//
// Measurement: outcome 1 if floor(cmd_rand * (p0 + p1) / 2^24) < p1. With P the exact probability of the outcome,
// P = m / 4^e and 1 <= m < 4, the pass that clears the other half multiplies with r = 1 / sqrt(m) (m cut to 22
// fraction bits, r rounded down to 16) and 2^min(e, 1); e - 1 further passes double all amplitudes. rsp_err is set and
// the state left alone if p0 + p1 is 0 or a probability is 2 or more (state far from norm 1; rsp_p0 and rsp_p1 are then
// modulo 4).

package qstate_pkg;
  localparam int AW = 25;                       // real or imaginary part of an amplitude
  localparam int CW = 18;                       // matrix element part
  localparam int SQW = 2 * AW;                  // |a|^2, unsigned
endpackage

// ---------------------------------------------------------------------------------------------------------------------
// Pair network, latency 2. high: exchange the halves of two consecutive words (first = 1 with the first of them).
// Otherwise lane bits sel and LP-1 change places.
module pair_net #(
  parameter int LP = 8,
  parameter int DW = 50
) (
  input  logic                       clk,
  input  logic                       high,
  input  logic                       first,     // d carries the first word of a pair of words
  input  logic [3:0]                 sel,
  input  wire  [DW-1:0]              d [1 << LP],
  output wire  [DW-1:0]              q [1 << LP]
);
  localparam int L = 1 << LP;
  localparam int H = L / 2;
  wire [DW-1:0] d1 [L];                         // word before
  logic         first1;
  always_ff @(posedge clk) first1 <= first;

  for (genvar x = 0; x < L; x++) begin : g_lane
    logic [LP-1:0][DW-1:0] cand;
    logic [DW-1:0]         low, hi, r1, r2, r;
    always_ff @(posedge clk) r1 <= d[x];
    assign d1[x] = r1;
    for (genvar t = 0; t < LP; t++) begin : g_t
      // x with bits t and LP-1 exchanged
      localparam int B  = ((x >> t) ^ (x >> (LP - 1))) & 1;
      localparam int SX = x ^ (B << t) ^ ((t == LP - 1) ? 0 : (B << (LP - 1)));
      assign cand[t] = d1[SX];
    end
    assign low = cand[sel[$clog2(LP)-1:0]];
    // First clock: lower halves of both words. The upper halves wait in r2 for the second clock.
    if (x < H) begin : g_lo
      always_ff @(posedge clk) r2 <= d1[x+H];
      assign hi = first1 ? d1[x] : r2;
    end else begin : g_hi
      always_ff @(posedge clk) r2 <= d[x];
      assign hi = first1 ? d[x-H] : r2;
    end
    always_ff @(posedge clk) r <= high ? hi : low;
    assign q[x] = r;
  end
endmodule

// ---------------------------------------------------------------------------------------------------------------------
// Gate unit. Clock 1 registers operands and coefficients, clock 2 the products, clocks 3 and 4 the sums, clock 5 the
// rounded results and the squares. In square mode the coefficients are the amplitudes themselves, cut into a signed upper
// and an unsigned lower part, so that row 0 gives the upper and row 1 the lower part of |a0|^2, rows 2 and 3 of |a1|^2.
module gate_unit
  import qstate_pkg::*;
(
  input  logic              clk,
  input  logic [2*AW-1:0]   a0,
  input  logic [2*AW-1:0]   a1,
  input  logic              act,                // the controls select this pair
  input  logic              square,
  input  logic              gain,               // results times 2
  input  logic [8*CW-1:0]   mat,
  output logic [2*AW-1:0]   y0,
  output logic [2*AW-1:0]   y1,
  output logic [SQW-1:0]    sq0,
  output logic [SQW-1:0]    sq1
);
  localparam int LO = 9;                        // bits of the lower part in square mode
  localparam int PW = AW + CW;
  localparam int RW = 29;                       // rounded sum: four products of at most 2^41, less 16 fraction bits
  localparam logic [CW-1:0] ONE = CW'(1) << 16;

  logic signed [AW-1:0] a0r, a0i, a1r, a1i;
  logic signed [CW-1:0] u00r, u00i, u01r, u01i, u10r, u10i, u11r, u11i;
  logic signed [CW-1:0] h0r, h0i, h1r, h1i, l0r, l0i, l1r, l1i;
  wire  signed [CW-1:0] c_n [16];               // coefficients of the four rows

  assign {a0i, a0r, a1i, a1r} = {a0, a1};
  assign {u11i, u11r, u10i, u10r, u01i, u01r, u00i, u00r} =
         act ? mat : {CW'(0), ONE, CW'(0), CW'(0), CW'(0), CW'(0), CW'(0), ONE};
  assign h0r = CW'(a0r >>> LO);
  assign h0i = -CW'(a0i >>> LO);                // row 0 and row 2 subtract the product with the imaginary part
  assign h1r = CW'(a1r >>> LO);
  assign h1i = -CW'(a1i >>> LO);
  assign l0r = CW'({1'b0, a0r[LO-1:0]});
  assign l0i = CW'({1'b0, a0i[LO-1:0]});
  assign l1r = CW'({1'b0, a1r[LO-1:0]});
  assign l1i = CW'({1'b0, a1i[LO-1:0]});

  // Rows: real part of y0, imaginary part of y0, real part of y1, imaginary part of y1.
  assign c_n[0]  = square ? h0r : u00r;
  assign c_n[1]  = square ? h0i : u00i;
  assign c_n[2]  = square ? '0  : u01r;
  assign c_n[3]  = square ? '0  : u01i;
  assign c_n[4]  = square ? l0i : u00r;
  assign c_n[5]  = square ? l0r : u00i;
  assign c_n[6]  = square ? '0  : u01r;
  assign c_n[7]  = square ? '0  : u01i;
  assign c_n[8]  = square ? '0  : u10r;
  assign c_n[9]  = square ? '0  : u10i;
  assign c_n[10] = square ? h1r : u11r;
  assign c_n[11] = square ? h1i : u11i;
  assign c_n[12] = square ? '0  : u10r;
  assign c_n[13] = square ? '0  : u10i;
  assign c_n[14] = square ? l1i : u11r;
  assign c_n[15] = square ? l1r : u11i;

  for (genvar r = 0; r < 4; r++) begin : g_row
    logic signed [AW-1:0] o0, o1, o2, o3;
    logic signed [CW-1:0] c0, c1, c2, c3;
    logic signed [PW-1:0] p0, p1, p2, p3;
    logic signed [PW:0]   s0, s1;
    logic signed [PW+1:0] sum;
    logic signed [PW+1:0] rnd;
    logic                 sat;
    logic [AW-1:0]        y;
    always_ff @(posedge clk) begin
      o0 <= r[0] ? a0i : a0r;                   // imaginary part ur * ai + ui * ar, real part ur * ar - ui * ai
      o1 <= r[0] ? a0r : a0i;
      o2 <= r[0] ? a1i : a1r;
      o3 <= r[0] ? a1r : a1i;
      c0 <= c_n[4*r];
      c1 <= c_n[4*r+1];
      c2 <= c_n[4*r+2];
      c3 <= c_n[4*r+3];
      p0 <= o0 * c0;
      p1 <= o1 * c1;
      p2 <= o2 * c2;
      p3 <= o3 * c3;
      s0  <= r[0] ? p0 + p1 : p0 - p1;
      s1  <= r[0] ? p2 + p3 : p2 - p3;
      sum <= s0 + s1;
      y   <= sat ? {rnd[RW-1], {(AW-1){~rnd[RW-1]}}} : rnd[AW-1:0];
    end
    assign rnd = gain ? (sum + (PW+2)'(1 << 14)) >>> 15 : (sum + (PW+2)'(1 << 15)) >>> 16;
    assign sat = rnd[RW-1:AW-1] != {(RW+1-AW){rnd[RW-1]}};
  end
  assign y0 = {g_row[1].y, g_row[0].y};
  assign y1 = {g_row[3].y, g_row[2].y};
  always_ff @(posedge clk) begin
    sq0 <= SQW'({g_row[0].sum, LO'(0)}) + SQW'(g_row[1].sum);
    sq1 <= SQW'({g_row[2].sum, LO'(0)}) + SQW'(g_row[3].sum);
  end
endmodule

// ---------------------------------------------------------------------------------------------------------------------
// Sum of M = 2^K unsigned numbers, K register levels.
module sum_tree #(
  parameter int K = 7,
  parameter int W = 50
) (
  input  logic                   clk,
  input  logic [(1<<K)-1:0][W-1:0] d,
  output logic [W+K-1:0]         q
);
  if (K == 0) begin : g_leaf
    assign q = d[0];
  end else begin : g_node
    localparam int M = 1 << (K - 1);
    logic [W+K-2:0] lo, hi;
    sum_tree #(.K(K-1), .W(W)) u_lo (.clk(clk), .d(d[M-1:0]), .q(lo));
    sum_tree #(.K(K-1), .W(W)) u_hi (.clk(clk), .d(d[2*M-1:M]), .q(hi));
    always_ff @(posedge clk) q <= {1'b0, lo} + {1'b0, hi};
  end
endmodule

// ---------------------------------------------------------------------------------------------------------------------
module qstate_sim
  import qstate_pkg::*;
#(
  parameter int N  = 22,                        // qubits, at least LP + 1, at most 31
  parameter int LP = 8                          // log2 of the number of banks, 2..8
) (
  input  logic              clk,
  input  logic              rst,
  input  logic              cmd_valid,
  output logic              cmd_ready,
  input  logic [2:0]        cmd_op,
  input  logic [4:0]        cmd_target,
  input  logic [N-1:0]      cmd_ctrl,
  input  logic [N-1:0]      cmd_index,
  input  logic [8*CW-1:0]   cmd_mat,
  input  logic [23:0]       cmd_rand,
  output logic              rsp_valid,
  input  logic              rsp_ready,
  output logic              rsp_bit,
  output logic              rsp_err,
  output logic [25:0]       rsp_p0,
  output logic [25:0]       rsp_p1,
  output logic [2*AW-1:0]   rsp_amp
);
  localparam int L  = 1 << LP;
  localparam int H  = L / 2;
  localparam int XW = N - LP;                   // address bits
  localparam int ACW = SQW + N;                 // sum of all squares

  typedef enum logic [2:0] {OP_INIT, OP_GATE, OP_PROB, OP_MEAS, OP_READ, OP_WRITE} op_t;
  typedef enum logic [3:0] {S_IDLE, S_FILL, S_PASS, S_DRAIN, S_DRAW, S_CHECK, S_NORM, S_ROOT, S_AGAIN, S_READ, S_RSP} state_t;
  state_t state;

  // -------------------------------------------------------------------------------------------------------------------
  // Settings of the command and of the current pass.
  op_t               op;
  logic [4:0]        target;
  logic [N-1:0]      index;
  logic [N-1:0]      ctrl;
  logic [23:0]       rnd;
  logic [8*CW-1:0]   mat;
  logic              square, gain, high;
  logic [3:0]        sel;                       // target below LP: its lane bit
  logic [4:0]        apos;                      // target from LP on: its address bit

  // -------------------------------------------------------------------------------------------------------------------
  // Address sequence. For a high target the two words of a pair follow each other: bit 0 of the count takes the place of
  // the target bit in the address, the bits below it move down by one.
  localparam int LAT = 10;                      // read address to write address
  logic [XW:0]       cnt;
  logic              run;
  logic [XW-1:0]     rd_addr, below;
  logic [LAT:1]              vld;
  logic [LAT:1]              odd;               // second word of a pair of words
  logic [LAT:1][XW-1:0]      adr;

  assign run = (state == S_PASS);
  always_comb begin
    below = XW'((XW'(1) << apos) - 1'b1);       // address bits below the target
    if (state == S_READ) rd_addr = index[N-1:LP];
    else if (!high)      rd_addr = cnt[XW-1:0];
    else                 rd_addr = (cnt[XW-1:0] & ~below & ~(XW'(1) << apos)) | ((cnt[XW-1:0] >> 1) & below) |
                                   (XW'(cnt[0]) << apos);
  end
  always_ff @(posedge clk) begin
    vld <= {vld[LAT-1:1], run};
    odd <= {odd[LAT-1:1], cnt[0]};
    adr <= {adr[LAT-1:1], rd_addr};
    if (rst) vld <= '0;
  end

  // -------------------------------------------------------------------------------------------------------------------
  // Amplitude banks.
  wire [2*AW-1:0]         mem_q [L];            // bank outputs, operands, results, write data
  wire [2*AW-1:0]         x [L];
  wire [2*AW-1:0]         y [L];
  wire [2*AW-1:0]         z [L];
  logic [XW-1:0]          mem_wa;

  always_ff @(posedge clk) begin
    mem_wa <= (op == OP_WRITE) ? index[N-1:LP] : (state == S_FILL) ? cnt[XW-1:0] : adr[LAT-1];
  end
  for (genvar i = 0; i < L; i++) begin : g_bank
    logic [2*AW-1:0] mem [1 << XW];
    logic [2*AW-1:0] rd_q, set_d;
    logic            here, fill, we;
    assign here = (index[LP-1:0] == LP'(i));
    always_ff @(posedge clk) begin
      fill <= (state == S_FILL);
      if (op == OP_WRITE) we <= (state == S_FILL) && here;
      else                we <= (state == S_FILL) || (vld[LAT-1] && !square);
      // basis state, or the amplitude to be written
      set_d <= (op == OP_WRITE) ? mat[2*AW-1:0] : (here && cnt[XW-1:0] == index[N-1:LP]) ? (2*AW)'(1) << 23 : '0;
    end
    always_ff @(posedge clk) begin
      if (we) mem[mem_wa] <= fill ? set_d : z[i];
      rd_q <= mem[rd_addr];
    end
    assign mem_q[i] = rd_q;
  end

  // -------------------------------------------------------------------------------------------------------------------
  // Pairs together, gate units, pairs back.
  logic              adr_match;                 // address bits agree with the controls
  logic [XW-1:0]     adr_care;
  logic [LP-1:0]     swap_bit;                  // low target: the lane bit that changes places with the top one
  logic [H-1:0]      act;
  logic [H-1:0][SQW-1:0] sq0, sq1;

  pair_net #(.LP(LP), .DW(2*AW)) u_in  (.clk(clk), .high(high), .first(!odd[1]), .sel(sel), .d(mem_q), .q(x));
  pair_net #(.LP(LP), .DW(2*AW)) u_out (.clk(clk), .high(high), .first(!odd[8]), .sel(sel), .d(y), .q(z));

  assign adr_care = ctrl[N-1:LP];
  assign swap_bit = LP'(1) << sel;
  always_ff @(posedge clk) adr_match <= ((adr[2] ^ index[N-1:LP]) & adr_care) == '0;

  for (genvar j = 0; j < H; j++) begin : g_unit
    // Lane of a0 before the network. High target: j in the first clock of a pair of words, j + H in the second.
    logic [LP-1:0] lane;
    logic          lane_match;
    always_comb begin
      lane       = LP'(j);                      // the target bit itself is wrong here, but never a control
      lane[LP-1] = high ? odd[2] : |(LP'(j) & swap_bit);
    end
    always_ff @(posedge clk) lane_match <= ((lane ^ index[LP-1:0]) & ctrl[LP-1:0]) == '0;
    assign act[j] = lane_match && adr_match;
    gate_unit u_gate (.clk(clk), .a0(x[j]), .a1(x[j+H]), .act(act[j]), .square(square), .gain(gain), .mat(mat),
                      .y0(y[j]), .y1(y[j+H]), .sq0(sq0[j]), .sq1(sq1[j]));
  end

  // -------------------------------------------------------------------------------------------------------------------
  // Probabilities. The squares of a word leave the units with vld[8] and the trees LP-1 clocks later.
  logic [SQW+LP-2:0] tree0, tree1;
  logic [ACW-1:0]    acc0, acc1;
  logic [LP-1:0]     tvld;                      // tvld[i]: i + 1 clocks after vld[7]
  sum_tree #(.K(LP-1), .W(SQW)) u_t0 (.clk(clk), .d(sq0), .q(tree0));
  sum_tree #(.K(LP-1), .W(SQW)) u_t1 (.clk(clk), .d(sq1), .q(tree1));
  always_ff @(posedge clk) begin
    tvld <= LP'({tvld, vld[7] && square});
    if (state == S_IDLE) begin
      acc0 <= '0;
      acc1 <= '0;
    end else if (tvld[LP-1]) begin
      acc0 <= acc0 + ACW'(tree0);
      acc1 <= acc1 + ACW'(tree1);
    end
    if (rst) tvld <= '0;
  end

  // -------------------------------------------------------------------------------------------------------------------
  // Outcome and scale factor. Fractions: acc 46 bits, probabilities 24 bits, mant 22 bits, root 16 bits.
  logic [25:0]        p0, p1;
  logic [25:0]        ptot;                     // valid below 4 only, that is unless too_big
  logic               too_big, outcome;
  logic [49:0]        draw;
  logic [47:0]        mant;                     // probability of the outcome times 4^expo, bits 47:46 integer
  logic [4:0]         expo;
  logic [16:0]        root, trial_bit, trial;
  logic [33:0]        trial_sq;
  logic [57:0]        trial_p;
  logic [2:0]         step;                     // clocks of the serial parts

  assign p0      = acc0[47:22];
  assign p1      = acc1[47:22];
  assign too_big = |acc0[ACW-1:47] || |acc1[ACW-1:47];
  assign trial   = root | trial_bit;
  always_ff @(posedge clk) begin
    ptot     <= p0 + p1;
    draw     <= ptot * rnd;
    trial_sq <= trial * trial;
    trial_p  <= trial_sq * mant[47:24];
  end

  // -------------------------------------------------------------------------------------------------------------------
  // Read port: one amplitude out of a word, in two clocks.
  logic [L/4-1:0][2*AW-1:0] pick;
  logic [2*AW-1:0]          picked;
  for (genvar i = 0; i < L / 4; i++) begin : g_pick
    logic [3:0][2*AW-1:0] four;
    logic [2*AW-1:0]      r;
    assign four = {mem_q[4*i+3], mem_q[4*i+2], mem_q[4*i+1], mem_q[4*i]};
    always_ff @(posedge clk) r <= four[index[1:0]];
    assign pick[i] = r;
  end
  assign picked = pick[index[LP-1:0] >> 2];

  // -------------------------------------------------------------------------------------------------------------------
  // Control.
  logic [4:0] drain;                            // clocks until the last word is written or accumulated
  assign cmd_ready = (state == S_IDLE);
  assign rsp_valid = (state == S_RSP);

  always_ff @(posedge clk) begin
    case (state)
      S_IDLE: if (cmd_valid) begin
        op      <= op_t'(cmd_op);
        target  <= cmd_target;
        index   <= cmd_index;
        ctrl    <= cmd_ctrl;
        rnd     <= cmd_rand;
        mat     <= cmd_mat;
        square  <= (cmd_op == OP_PROB || cmd_op == OP_MEAS);
        gain    <= 1'b0;
        high    <= (cmd_target >= 5'(LP));
        sel     <= cmd_target[3:0];
        apos    <= cmd_target - 5'(LP);
        cnt     <= '0;
        step    <= '0;
        rsp_bit <= 1'b0;
        rsp_err <= 1'b0;
        rsp_p0  <= '0;
        rsp_p1  <= '0;
        rsp_amp <= '0;
        case (cmd_op)
          OP_INIT, OP_WRITE:         state <= S_FILL;
          OP_GATE, OP_PROB, OP_MEAS: state <= S_PASS;
          OP_READ:                   state <= S_READ;
          default: begin
            rsp_err <= 1'b1;
            state   <= S_RSP;
          end
        endcase
      end

      S_FILL: begin                             // one word per clock, one word only for WRITE
        cnt <= cnt + 1'b1;
        if (op == OP_WRITE || &cnt[XW-1:0]) begin
          drain <= 5'd2;
          state <= S_DRAIN;
        end
      end

      S_PASS: begin
        cnt   <= cnt + 1'b1;
        drain <= square ? 5'(5 + LP) : 5'(LAT); // the last sums arrive during S_DRAW, in time for its last clock
        if (&cnt[XW-1:0]) state <= S_DRAIN;
      end

      S_DRAIN: begin
        drain <= drain - 5'd1;
        if (drain == '0) begin
          cnt  <= '0;
          step <= '0;
          if (square)            state <= S_DRAW;
          else if (expo > 5'd1 && op == OP_MEAS) state <= S_AGAIN;
          else                   state <= S_RSP;
        end
      end

      S_DRAW: begin                             // total, then product with the random number
        rsp_p0 <= p0;
        rsp_p1 <= p1;
        step   <= step + 3'd1;
        if (step == 3'd2) begin
          step  <= '0;
          state <= S_CHECK;
        end
      end

      S_CHECK: begin
        outcome <= (draw[49:24] < p1);
        square  <= 1'b0;
        mant    <= (draw[49:24] < p1) ? {1'b0, acc1[46:0]} : {1'b0, acc0[46:0]};
        expo    <= '0;
        rsp_err <= too_big || (ptot == '0);
        if (op == OP_PROB || too_big || ptot == '0) state <= S_RSP;
        else                                        state <= S_NORM;
      end

      S_NORM: begin                             // P = m / 4^e
        rsp_bit   <= outcome;
        root      <= '0;
        trial_bit <= 17'h10000;
        step      <= '0;
        if (mant[47:46] == '0) begin
          mant <= mant << 2;
          expo <= expo + 5'd1;
        end else
          state <= S_ROOT;
      end

      S_ROOT: begin                             // largest root with root^2 * m <= 1, one bit in three clocks
        step <= (step == 3'd2) ? 3'd0 : step + 3'd1;
        if (step == 3'd2) begin
          if (trial_p <= 58'(1) << 54) root <= trial;
          trial_bit <= trial_bit >> 1;
          if (trial_bit[0]) begin
            mat         <= '0;
            step        <= '0;
            state       <= S_AGAIN;
          end
        end
      end

      default: ;
    endcase

    // First pass after the root: keep one half. Later ones: double everything.
    if (state == S_AGAIN) begin
      ctrl  <= '0;
      cnt   <= '0;
      gain  <= (expo != '0);
      state <= S_PASS;
      if (step == '0 && mat == '0) begin
        if (outcome) mat[6*CW +: CW] <= {1'b0, root};
        else         mat[0 +: CW]    <= {1'b0, root};
      end else begin
        mat[6*CW +: CW] <= CW'(1) << 16;
        mat[0 +: CW]    <= CW'(1) << 16;
        expo            <= expo - 5'd1;
      end
    end
    if (state == S_READ) begin                  // address, bank output, quarter, amplitude
      step <= step + 3'd1;
      if (step == 3'd2) begin
        rsp_amp <= picked;
        state   <= S_RSP;
      end
    end
    if (state == S_RSP && rsp_ready) state <= S_IDLE;
    if (rst) state <= S_IDLE;
  end
endmodule
