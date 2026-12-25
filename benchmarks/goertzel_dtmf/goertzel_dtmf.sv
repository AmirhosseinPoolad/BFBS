// goertzel_dtmf: DTMF digit detector for NCH telephone channels (8 kHz, G.711 mu-law), time-shared over
// two multipliers. All state of a channel is in two block RAMs.
//
// Function
//   Each channel is cut into blocks of 102 samples (12.75 ms). Over a block, eight Goertzel filters
//       s[n] = x[n] + 2 cos(2 pi f / 8000) * s[n-1] - s[n-2]
//   run at the DTMF frequencies 697, 770, 852, 941 (low group) and 1209, 1336, 1477, 1633 Hz (high
//   group). At the end of the block, |X(f)|^2 = s1^2 + s2^2 - 2 cos() * s1 * s2 is the power at f; the
//   energy E = sum of x^2 is collected as well. A block holds a digit if all of these are true, with
//   L and H the largest powers of the low and the high group:
//     level     L >= LEVEL and H >= LEVEL
//     relative  L >= REL/16 * second largest of the low group, the same for H and the high group
//     twist     H <= TW_HI/16 * L  and  L <= TW_LO/16 * H
//     fraction  128 * (L + H) >= FRAC * floor(E / 512)      (a clean pair of tones gives about 50 * E / 512)
//   A digit starts when two blocks in a row hold it, and ends when two blocks in a row do not hold it
//   (silence or another digit), so a single bad block neither starts nor splits a digit. The end of one
//   digit and the start of the next can fall on the same block; the end is reported first.
//
// Interface
//   in:   in_valid & in_ready take one mu-law byte of channel in_ch. Channels may come in any order and at
//         different rates; blocks are counted per channel, the first one starts with the first sample
//         after reset.
//   out:  out_valid & out_ready, one event per beat. out_end = 0: digit out_digit started, out_blocks = 2.
//         out_end = 1: it ended, out_blocks = blocks from the first to the last one that held it (stops
//         at 1023). Digits are coded as in RFC 4733: 0..9, 10 = *, 11 = #, 12..15 = A..D.
//         An event that is not taken stops the input when the next one is due.
//   rst:  synchronous, one clock is enough. in_ready stays low for the next NCH clocks, in which the
//         channels are cleared.
//
// Speed: a sample takes 13 clocks, the last one of a block 46 (without waiting for out_ready).
//
// Number formats: samples are linear 14-bit values, -8031..8031. Filter states have 4 fraction bits
//   (products are cut, not rounded), the largest possible one is 1.02e6 and fits in 25 bits. 2 cos() has 16
//   fraction bits. Powers are taken in units of 2^16 (floor); a tone of amplitude A gives about
//   (51 A)^2 / 2^16, the largest possible power is 4.55e6 (23 bits). LEVEL = 1233 is a tone of -30 dBm0.
//
// The defaults leave room for tones 1.5 % off their frequency with the high tone up to 4 dB above or 8 dB
//   below the low one. The detector does not claim compliance with ITU-T Q.24: blocks of 102 samples are too
//   short for a sharp limit between accepted and rejected frequencies.
// Parameters: NCH a power of two >= 2; LEVEL < 2^23; REL, TW_HI, TW_LO, FRAC 0..511.
module goertzel_dtmf #(
  parameter int NCH   = 32,
  parameter int LEVEL = 1233,
  parameter int REL   = 48,                      // 3
  parameter int TW_HI = 64,                      // 4 (6 dB)
  parameter int TW_LO = 256,                     // 16 (12 dB)
  parameter int FRAC  = 36
) (
  input  logic                   clk,
  input  logic                   rst,

  input  logic                   in_valid,
  output logic                   in_ready,
  input  logic [$clog2(NCH)-1:0] in_ch,
  input  logic [7:0]             in_data,

  output logic                   out_valid,
  input  logic                   out_ready,
  output logic [$clog2(NCH)-1:0] out_ch,
  output logic                   out_end,
  output logic [3:0]             out_digit,
  output logic [9:0]             out_blocks
);
  localparam int CW = $clog2(NCH);
  localparam int N  = 102;

  // CLR clears the channel RAM; UPD takes a sample through the filters; PWR forms the powers, DEC makes the
  // five comparisons with products; EVE and EVS send the events; WB stores the channel for the next block.
  typedef enum logic [2:0] {CLR, IDLE, UPD, PWR, DEC, EVE, EVS, WB} state_t;
  state_t        state;
  logic [4:0]    t;                              // clock within the state
  logic [CW-1:0] ch;                             // channel in work, address counter in CLR
  logic [7:0]    code;
  logic          free;                           // the output register can take an event
  assign in_ready = state == IDLE;
  assign free     = !out_valid || out_ready;

  // ---------------------------------------------------------------- mu-law to linear
  logic signed [13:0] x;
  logic        [7:0]  u;
  logic        [13:0] mag;
  assign u   = ~code;
  assign mag = (14'({u[3:0], 1'b0} + 6'd33) << u[6:4]) - 14'd33;
  always_ff @(posedge clk) x <= u[7] ? -mag : mag;

  // ---------------------------------------------------------------- channel RAM
  typedef struct packed {
    logic [9:0]  blocks;                         // first to last block that held the digit
    logic        active;                         // a digit has started
    logic [3:0]  digit;
    logic        phit;                           // the block before held a digit
    logic [3:0]  pdigit;
    logic [32:0] energy;
    logic [6:0]  cnt;                            // samples of the block so far
  } chan_t;
  chan_t       cram [0:NCH-1];
  chan_t       c, cw;
  logic        cwe;
  logic        first, last;
  logic [32:0] energy;
  assign first = c.cnt == 7'd0;
  assign last  = c.cnt == 7'(N-1);
  always_ff @(posedge clk) begin
    if (cwe) cram[ch] <= cw;
    c <= cram[ch];
  end

  // ---------------------------------------------------------------- filters: s1 and s2 of all tones
  // UPD: tone k = t is read in clock t and written in clock t + 4. PWR: the same without input and without
  // write, two clocks per tone; the result is c*s1 - s2.
  logic [49:0]        sram [0:8*NCH-1];
  logic [49:0]        sq;
  logic [2:0]         k, k1;
  logic signed [24:0] a2, d2, a3, d3, a4, d4, s4;
  logic signed [17:0] b2;
  logic signed [42:0] m3;
  logic signed [26:0] r3;
  assign k  = (state == PWR) ? t[3:1] : t[2:0];
  assign r3 = 27'(m3 >>> 16);
  always_ff @(posedge clk) begin
    if (state == UPD && t >= 5'd4) sram[{ch, 3'(t - 5'd4)}] <= {s4, a4};
    sq <= sram[{ch, k}];
    k1 <= k;
    a2 <= (state == UPD && first) ? 25'sd0 : sq[49:25];
    d2 <= (state == UPD && first) ? 25'sd0 : sq[24:0];
    case (k1)                                    // 2 cos(2 pi f / 8000)
      3'd0:    b2 <= 18'sd111918;                //  697
      3'd1:    b2 <= 18'sd107825;                //  770
      3'd2:    b2 <= 18'sd102805;                //  852
      3'd3:    b2 <= 18'sd96876;                 //  941
      3'd4:    b2 <= 18'sd76291;                 // 1209
      3'd5:    b2 <= 18'sd65298;                 // 1336
      3'd6:    b2 <= 18'sd52338;                 // 1477
      default: b2 <= 18'sd37259;                 // 1633
    endcase
    m3 <= a2 * b2;
    a3 <= a2;
    d3 <= d2;
    s4 <= 25'(r3 - d3 + ((state == UPD) ? 27'(x) <<< 4 : 27'sd0));
    a4 <= a3;
    d4 <= d3;
  end

  // ---------------------------------------------------------------- second multiplier: x^2, powers, limits
  logic signed [24:0] ma, mb;
  logic signed [49:0] mp, acc;
  logic        [22:0] p;
  logic [1:0][22:0]   top, sec;                  // largest and second largest power, [0] low group
  logic [1:0][1:0]    pos;
  logic        [31:0] lim, lim1;                 // other side of a comparison
  logic               less, less1;               // the product must not be less (1) or not be greater (0)
  logic        [2:0]  pk;
  logic               hit;
  assign p  = acc[46:24];                        // never negative, see the filter equation
  assign pk = 3'((t - 5'd8) >> 1);
  always_ff @(posedge clk) begin
    ma <= x;
    mb <= x;
    if (state == PWR) begin                      // s1*s1, then s2*(c*s1 - s2)
      ma <= t[0] ? d4 : a4;
      mb <= t[0] ? s4 : a4;
    end
    if (state == DEC)
      case (t[2:0])
        3'd0:    begin ma <= 25'(sec[0]); mb <= 25'(REL); end
        3'd1:    begin ma <= 25'(sec[1]); mb <= 25'(REL); end
        3'd2:    begin ma <= 25'(top[0]); mb <= 25'(TW_HI); end
        3'd3:    begin ma <= 25'(top[1]); mb <= 25'(TW_LO); end
        default: begin ma <= 25'(energy[32:9]); mb <= 25'(FRAC); end
      endcase
    case (t[2:0])
      3'd0:    lim <= 32'(top[0]) << 4;
      3'd1:    lim <= 32'(top[1]) << 4;
      3'd2:    lim <= 32'(top[1]) << 4;
      3'd3:    lim <= 32'(top[0]) << 4;
      default: lim <= (32'(top[0]) + 32'(top[1])) << 7;
    endcase
    less  <= t[2:0] == 3'd2 || t[2:0] == 3'd3;
    lim1  <= lim;
    less1 <= less;
    mp    <= ma * mb;
    acc   <= t[0] ? acc - mp : mp;
    if (state == UPD) energy <= c.energy + 33'(mp);   // 0 in the first sample
    if (state == PWR && t >= 5'd8 && !t[0]) begin
      if (pk[1:0] == 2'd0) begin
        top[pk[2]] <= p; sec[pk[2]] <= '0; pos[pk[2]] <= 2'd0;
      end else if (p > top[pk[2]]) begin
        top[pk[2]] <= p; sec[pk[2]] <= top[pk[2]]; pos[pk[2]] <= pk[1:0];
      end else if (p > sec[pk[2]]) sec[pk[2]] <= p;
    end
    if (state == DEC) begin
      if (t < 5'd2) hit <= top[0] >= 23'(LEVEL) && top[1] >= 23'(LEVEL);
      else if (less1 ? mp[33:0] < 34'(lim1) : mp[33:0] > 34'(lim1)) hit <= 1'b0;
    end
  end

  // ---------------------------------------------------------------- digit of the block, start and end
  logic [3:0] digit;
  logic       same, psame, ends, starts, active;
  always_comb begin
    case ({pos[0], pos[1]})
      4'd3:    digit = 4'd12;                    // A
      4'd7:    digit = 4'd13;                    // B
      4'd11:   digit = 4'd14;                    // C
      4'd12:   digit = 4'd10;                    // *
      4'd13:   digit = 4'd0;
      4'd14:   digit = 4'd11;                    // #
      4'd15:   digit = 4'd15;                    // D
      default: digit = 4'({pos[0], 1'b0} + pos[0] + pos[1] + 4'd1);
    endcase
    same   = hit && digit == c.digit;            // this block and the one before hold the running digit
    psame  = c.phit && c.pdigit == c.digit;
    ends   = c.active && !same && !psame;
    active = c.active && !ends;
    starts = !active && hit && c.phit && c.pdigit == digit;
  end

  always_comb begin
    cw  = '0;
    cwe = state == CLR;
    if (state == UPD) begin                      // within a block
      cw        = c;
      cw.energy = energy;
      cw.cnt    = c.cnt + 7'd1;
      cwe       = t == 5'd11 && !last;
    end else if (state == WB) begin              // cnt = 0 starts the next block with empty filters
      cw.active = active || starts;
      cw.digit  = starts ? digit : c.digit;
      cw.phit   = hit;
      cw.pdigit = digit;
      if (starts)     cw.blocks = 10'd2;
      else if (!same) cw.blocks = c.blocks;
      else if (psame) cw.blocks = (c.blocks == '1) ? '1 : c.blocks + 10'd1;
      else            cw.blocks = (c.blocks >= 10'd1021) ? '1 : c.blocks + 10'd2;
      cwe       = 1'b1;
    end
  end

  // ---------------------------------------------------------------- sequence and output
  always_ff @(posedge clk) begin
    t <= t + 5'd1;
    if (out_ready) out_valid <= 1'b0;
    case (state)
      CLR: begin
        ch <= ch + 1'b1;
        if (&ch) state <= IDLE;
      end
      IDLE: begin
        ch   <= in_ch;
        code <= in_data;
        t    <= '0;
        if (in_valid) state <= UPD;
      end
      UPD: if (t == 5'd11) begin
        t     <= '0;
        state <= last ? PWR : IDLE;
      end
      PWR: if (t == 5'd22) begin
        t     <= '0;
        state <= DEC;
      end
      DEC: if (t == 5'd6) state <= EVE;
      EVE: if (!ends || free) begin
        state <= EVS;
        if (ends) begin
          out_valid <= 1'b1; out_end <= 1'b1; out_ch <= ch;
          out_digit <= c.digit; out_blocks <= c.blocks;
        end
      end
      EVS: if (!starts || free) begin
        state <= WB;
        if (starts) begin
          out_valid <= 1'b1; out_end <= 1'b0; out_ch <= ch;
          out_digit <= digit; out_blocks <= 10'd2;
        end
      end
      WB: state <= IDLE;
    endcase
    if (rst) begin
      state     <= CLR;
      ch        <= '0;
      out_valid <= 1'b0;
    end
  end
endmodule
