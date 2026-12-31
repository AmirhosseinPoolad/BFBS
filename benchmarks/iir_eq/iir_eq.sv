// Multichannel parametric equalizer: NCH audio channels, each through a cascade of NBAND biquad
// sections with their own coefficients, time-shared over five 27x27 multipliers.
//
//   band:  y  = b0*x + s1                      transposed direct form II
//          s1 = b1*x - a1*y + s2 + 2*e         e: the part of y lost by truncation
//          s2 = b2*x - a2*y - e
//
// Feeding the truncation error back shapes it with (1 - 1/z)^2, which cancels the large noise gain
// of poles close to z = 1; without it a 20 Hz band is unusable at this word length. The price is a
// few LSB more noise from narrow bands near half the sample rate.
//
// Formats: samples are 24-bit integers. Between bands they have 27 bits: two bits of headroom and
// one fraction bit. A band saturates its result to 27 bits, the output is rounded (half up) and
// saturated to 24. Coefficients are 27-bit signed with 23 fraction bits (-8 .. 8), a0 = 1.
//
// Samples. A frame is one sample of each channel, channel 0 first, and starts with the first sample
// after reset. Output frames have the same form. out_clip tells that a band or the output
// saturated for this sample. A new frame can be received and the previous one sent during a frame.
// A frame takes NBAND * max(NCH, 8) clocks plus about 12.
//
// Coefficients. cfg_sel 0 .. 4 selects b0, b1, b2, a1, a2 of the staging registers. Writing a2
// commits all five to band cfg_band of channel cfg_ch (cfg_ch and cfg_band are ignored for the others),
// so write it last; the staging registers keep their values. Commits are applied between frames:
// a frame uses those accepted before its last sample, and none that is accepted after the first
// sample of the next frame. cfg_ready is low until the last commit has been applied.
//
// After reset all bands are set to unity gain with zero state, which takes NCH * NBAND clocks (NBAND
// rounded up to a power of two) with in_ready and cfg_ready low.
//
// Parameters: NCH a power of two >= 2, NBAND >= 1.

module iir_eq #(
  parameter int NCH   = 64,
  parameter int NBAND = 16
) (
  input  logic                                     clk,
  input  logic                                     rst,

  input  logic                                     cfg_valid,
  output logic                                     cfg_ready,
  input  logic [2:0]                               cfg_sel,
  input  logic [$clog2(NCH)-1:0]                   cfg_ch,
  input  logic [(NBAND > 1 ? $clog2(NBAND) : 1)-1:0] cfg_band,
  input  logic [26:0]                              cfg_data,

  input  logic                                     in_valid,
  output logic                                     in_ready,
  input  logic [23:0]                              in_data,

  output logic                                     out_valid,
  input  logic                                     out_ready,
  output logic [$clog2(NCH)-1:0]                   out_ch,
  output logic                                     out_clip,
  output logic [23:0]                              out_data
);
  localparam int CW   = $clog2(NCH);
  localparam int BW   = NBAND > 1 ? $clog2(NBAND) : 1;
  localparam int AW   = CW + BW;
  localparam int DEP  = 1 << AW;
  localparam int PASS = NCH > 8 ? NCH : 8;     // clocks per band; a result is needed one band later
  localparam int PW   = $clog2(PASS);
  localparam logic [26:0] UNITY = 27'd1 << 23;

  typedef enum logic [1:0] {INIT, IDLE, RUN, FLUSH} state_t;
  state_t          state;
  logic [AW-1:0]   init_a;
  logic [PW-1:0]   slot;
  logic [BW-1:0]   band;

  // ---- input buffer, one frame ----
  logic            in_full;
  logic [CW-1:0]   in_cnt;
  wire             in_fire = in_valid && in_ready;
  assign in_ready = !in_full && state != INIT;

  // ---- coefficient staging ----
  logic [3:0][26:0] stage;                     // a1 b2 b1 b0
  logic [26:0]      stage_a2;
  logic [AW-1:0]    stage_a;
  logic             pending;
  assign cfg_ready = !pending && state != INIT;
  wire   cfg_fire  = cfg_valid && cfg_ready;
  always_ff @(posedge clk) begin
    for (int i = 0; i < 4; i++)
      if (cfg_fire && cfg_sel == 3'(i)) stage[i] <= cfg_data;
    if (cfg_fire && cfg_sel == 3'd4) begin
      stage_a2 <= cfg_data;
      stage_a  <= {cfg_band, cfg_ch};
      pending  <= 1'b1;
    end
    if (state == IDLE && pending) pending <= 1'b0;
    if (rst) pending <= 1'b0;
  end

  // ---- sequencer: bands outside, channels inside ----
  logic            out_busy;                   // output buffer in use
  logic [8:1]      v;                          // valid, by pipeline stage
  wire last_band = band == BW'(NBAND-1);
  wire hold      = last_band && slot == '0 && out_busy;
  wire issue     = state == RUN && !hold && (PW+1)'(slot) < (PW+1)'(NCH);
  wire pass_end  = state == RUN && !hold && slot == PW'(PASS-1);
  wire in_done   = issue && band == '0 && slot[CW-1:0] == '1;

  always_ff @(posedge clk) begin
    case (state)
      INIT: begin
        init_a <= init_a + AW'(1);
        if (init_a == '1) state <= IDLE;
      end
      IDLE: if (in_full && !pending) state <= RUN;
      RUN: begin
        if (!hold) slot <= slot + PW'(1);
        if (pass_end) begin
          band <= last_band ? '0 : band + BW'(1);
          if (last_band) state <= FLUSH;
        end
      end
      FLUSH: if (v == '0) state <= IDLE;
    endcase
    if (in_fire) begin
      in_cnt <= in_cnt + CW'(1);
      if (in_cnt == '1) in_full <= 1'b1;
    end
    if (in_done) in_full <= 1'b0;
    if (rst) begin
      state   <= INIT;
      init_a  <= '0;
      slot    <= '0;
      band    <= '0;
      in_cnt  <= '0;
      in_full <= 1'b0;
    end
  end

  // ---- pipeline control; stage 0 issues the reads ----
  logic [8:0][AW-1:0] a;                       // band, channel
  logic [6:1]         first, last;             // first or last band
  logic [8:1][AW-1:0] a_q;
  assign a = {a_q, band, slot[CW-1:0]};
  always_ff @(posedge clk) begin
    a_q   <= a[7:0];
    v     <= rst ? '0 : {v[7:1], issue};
    first <= {first[5:1], band == '0};
    last  <= {last[5:1], last_band};
  end

  // ---- memories ----
  wire          cfg_we = (state == IDLE && pending) || state == INIT;
  wire [AW-1:0] cfg_wa = state == INIT ? init_a : stage_a;
  logic [26:0]        in_q, b0_q, b1_q, b2_q, a1_q, a2_q;
  logic [27:0]        work_q;                  // clip flag and result of the previous band
  logic signed [55:0] s1_q;
  logic signed [54:0] s2_q;
  logic [23:0]        in_r;
  logic signed [26:0] y5;
  logic               clip5;
  logic signed [55:0] s1_n;
  logic signed [54:0] s2_n;
  assign in_q = {{2{in_r[23]}}, in_r, 1'b0};

  eq_ram #(.W(24), .D(NCH)) u_in (
    .clk, .we(in_fire), .wa(in_cnt), .wd(in_data), .re(1'b1), .ra(a[0][CW-1:0]), .rd(in_r));
  eq_ram #(.W(28), .D(NCH)) u_work (
    .clk, .we(v[5]), .wa(a[5][CW-1:0]), .wd({clip5, y5}), .re(1'b1), .ra(a[0][CW-1:0]), .rd(work_q));

  // b0 is read with the sample, the other coefficients when y is known
  eq_ram #(.W(27), .D(DEP)) u_b0 (
    .clk, .we(cfg_we), .wa(cfg_wa), .wd(state == INIT ? UNITY : stage[0]),
    .re(1'b1), .ra(a[0]), .rd(b0_q));
  eq_ram #(.W(108), .D(DEP)) u_coef (
    .clk, .we(cfg_we), .wa(cfg_wa), .wd(state == INIT ? 108'd0 : {stage_a2, stage[3:1]}),
    .re(1'b1), .ra(a[3]), .rd({a2_q, a1_q, b2_q, b1_q}));

  // s1 is needed with b0*x (stage 3), s2 with the other products (stage 6)
  wire st_we = v[8] || state == INIT;
  wire [AW-1:0] st_wa = state == INIT ? init_a : a[8];
  eq_ram #(.W(56), .D(DEP)) u_s1 (
    .clk, .we(st_we), .wa(st_wa), .wd(state == INIT ? 56'd0 : s1_n), .re(1'b1), .ra(a[2]), .rd(s1_q));
  eq_ram #(.W(55), .D(DEP)) u_s2 (
    .clk, .we(st_we), .wa(st_wa), .wd(state == INIT ? 55'd0 : s2_n), .re(1'b1), .ra(a[5]), .rd(s2_q));

  // ---- data path ----
  // Magnitudes: products 2^52, s2 2^53, s1 2^54, w 1.25 * 2^54 (each plus the error term)
  logic signed [26:0] x2, x3, x4, x5, b0_2, b1_5, b2_5, a1_5, a2_5;
  logic signed [53:0] p0, pb1, pb2, pa1, pa2;
  logic signed [55:0] w4;
  logic               c2, c3, c4;              // clipped in an earlier band
  logic [22:0]        e5, e6, e7;
  logic signed [54:0] t1, t2, u7;

  wire signed [32:0]  wi   = w4[55:23];
  wire                w_hi = wi > 33'sd67108863;
  wire                w_lo = wi < -33'sd67108864;

  always_ff @(posedge clk) begin
    x2   <= first[1] ? in_q : work_q[26:0];
    c2   <= !first[1] && work_q[27];
    b0_2 <= b0_q;

    p0 <= b0_2 * x2;
    {x3, c3} <= {x2, c2};

    w4 <= 56'(p0) + s1_q;
    {x4, c4} <= {x3, c3};

    y5    <= w_hi ? 27'sd67108863 : w_lo ? -27'sd67108864 : wi[26:0];
    clip5 <= c4 || w_hi || w_lo;
    e5    <= w4[22:0];
    x5    <= x4;
    b1_5  <= b1_q;
    b2_5  <= b2_q;
    a1_5  <= a1_q;
    a2_5  <= a2_q;

    pb1 <= b1_5 * x5;
    pb2 <= b2_5 * x5;
    pa1 <= a1_5 * y5;
    pa2 <= a2_5 * y5;
    e6  <= e5;

    t1 <= 55'(pb1) - 55'(pa1);
    t2 <= 55'(pb2) - 55'(pa2);
    u7 <= s2_q + $signed({31'd0, e6, 1'b0});
    e7 <= e6;

    s1_n <= 56'(t1) + 56'(u7);
    s2_n <= t2 - $signed({32'd0, e7});
  end

  // ---- output: round, saturate, one frame of buffer ----
  logic signed [27:0] r5;
  logic signed [26:0] r6;
  logic               clip6;
  assign r5 = 28'(y5) + 28'sd1;
  wire o_hi = r6 > 27'sd8388607;
  wire o_lo = r6 < -27'sd8388608;
  wire out_we = v[6] && last[6];
  logic          out_full;
  logic [CW:0]   out_rp;
  wire           out_re = out_full && !out_rp[CW] && (!out_valid || out_ready);

  eq_ram #(.W(25), .D(NCH)) u_out (
    .clk, .we(out_we), .wa(a[6][CW-1:0]),
    .wd({clip6 || o_hi || o_lo, o_hi ? 24'h7fffff : o_lo ? 24'h800000 : r6[23:0]}),
    .re(out_re), .ra(out_rp[CW-1:0]), .rd({out_clip, out_data}));

  always_ff @(posedge clk) begin
    r6    <= r5[27:1];
    clip6 <= clip5;
    if (issue && last_band) out_busy <= 1'b1;
    if (out_we && a[6][CW-1:0] == '1) begin
      out_full <= 1'b1;
      out_rp   <= '0;
    end
    if (out_re) begin
      out_rp    <= out_rp + (CW+1)'(1);
      out_ch    <= out_rp[CW-1:0];
      out_valid <= 1'b1;
    end else if (out_ready) begin
      out_valid <= 1'b0;
    end
    if (out_re && out_rp[CW-1:0] == '1) begin  // the last sample is in the output register
      out_full <= 1'b0;
      out_busy <= 1'b0;
    end
    if (rst) begin
      out_busy  <= 1'b0;
      out_full  <= 1'b0;
      out_valid <= 1'b0;
      out_rp    <= '0;
    end
  end
endmodule

// One write port, one read port; the output holds while re is low
module eq_ram #(
  parameter int W = 24,
  parameter int D = 64
) (
  input  logic                 clk,
  input  logic                 we,
  input  logic [$clog2(D)-1:0] wa,
  input  logic [W-1:0]         wd,
  input  logic                 re,
  input  logic [$clog2(D)-1:0] ra,
  output logic [W-1:0]         rd
);
  logic [W-1:0] mem [D];
  always_ff @(posedge clk) begin
    if (we) mem[wa] <= wd;
    if (re) rd <= mem[ra];
  end
endmodule
