// servo_pid: position and velocity controller for one motor axis with an incremental encoder.
//
// Encoder. enc_a, enc_b and enc_z are asynchronous. Each passes two flip-flops and a glitch filter: a new level counts once it
// has been sampled FILT + 1 times in a row. Every edge of a and b is one count (x4), up if a leads b; CTRL.REV turns the
// direction round. If a and b change in the same clock the direction is unknown: nothing is counted and STATUS.ENC is set. The
// levels at the first clock edge after reset are the starting point; they are taken over without filter and don't count.
//
// Control. A tick comes every 16 * (PERIOD + 1) clocks. With each tick
//   d    = counts since the last tick, limited to +-511
//   vel  = vel + (d - vel) / 2^SMOOTH                                kept with 15 fraction bits, used with 8
// and, while enabled, with every tick (velocity loop) or with every (PDIV + 1)th, starting with the first (position loop):
//   e    = TARGET - POS          vref = KPP * e + sum(KIP * e) + KDP * (e - previous e)          limited to +-VLIM
//   ev   = vref - vel            cmd  = KPV * ev + sum(KIV * ev) - KDV * (vel - previous vel)    limited to +-CLIM
// In velocity mode vref is the register VREF, limited to +-VLIM. All e, ev and differences are limited to +-131071; the position
// difference is taken modulo 2^32. The first position step after enabling has no derivative term. Results are rounded half up.
//
// Anti-windup: an integrator is limited to the range of its loop's output, and while the output is clipped it can only move
// away from the limit that clips it. The output is always computed with the new value of the sum, also if that is not kept.
//
// Formats. Velocities (VREF, VLIM, VEL): 1/256 count per tick. Gains are 18 bits signed: KP and KD with 10 fraction bits
// (-128 .. 128), KI with 16 (-2 .. 2).
//
// Registers (cfg_addr for writing, rd_addr for reading; unused bits read 0, signed values are sign extended)
//    0 CTRL    [0] enable  [1] velocity mode  [2] REV  [3] position becomes 0 at the index  [4] arm the index, clears itself
//              [10:8] SMOOTH  [15:12] FILT
//    1 TARGET  32 bits              2 VREF  18 bits signed      3 PERIOD  12 bits           4 PDIV  8 bits
//    5 KPP   6 KIP   7 KDP   8 KPV   9 KIV   10 KDV             11 VLIM   17 bits           12 CLIM  15 bits
//   13 FELIM   31 bits: in position mode a larger |TARGET - POS| at a tick is a fault; 0 turns the check off
//   14 POS     32 bits; a write sets the position, and a count in the same clock is part of the value written
//   15 STATUS  [0] ENC  [1] fault (following error)  [2] index seen  [3] cmd was clipped  [4] vref was clipped by the position loop
//              sticky, a bit is cleared by writing 1; an event in the same clock wins
//   16 LATCH   position at the index (read only)                17 VEL (read only)          18 CMD (read only)
//   When armed, the next rising edge of z stores the position in LATCH, count of the same clock included.
//   A write to CTRL or POS in the clock of the index wins over the clearing of the arm bit or the position.
//
// Without enable, or with STATUS.fault set, cmd is 0 and both integrators are cleared, within two clocks and not only at the next tick. In
// velocity mode the integrator of the position loop is cleared.
//
// Register writes use valid / ready. A control step takes 13 clocks from the tick; cfg_ready is low for that time, so every
// step works with one set of parameters. rd_data follows rd_addr by one clock at any time. cmd_valid is high for one clock when cmd
// has been updated by a tick (13 clocks after it), also while disabled.
//
// Reset (one clock is enough) clears all registers; a write offered in a reset clock is lost.

module servo_pid (
  input  logic        clk,
  input  logic        rst,
  input  logic        enc_a,
  input  logic        enc_b,
  input  logic        enc_z,
  input  logic        cfg_valid,
  output logic        cfg_ready,
  input  logic [4:0]  cfg_addr,
  input  logic [31:0] cfg_data,
  input  logic [4:0]  rd_addr,
  output logic [31:0] rd_data,
  output logic        cmd_valid,
  output logic [15:0] cmd,
  output logic        fault
);
  // limits to +-131071
  function automatic logic signed [17:0] sat18(input logic signed [32:0] x);
    if (x > 33'sd131071)       sat18 = 18'sd131071;
    else if (x < -33'sd131071) sat18 = -18'sd131071;
    else                       sat18 = x[17:0];
  endfunction

  // ---- registers ----
  logic               en, vmode, rev, zero, arm;
  logic [2:0]         smooth;
  logic [3:0]         filt;
  logic [31:0]        target, pos, latch;
  logic signed [17:0] vref;
  logic [11:0]        period;
  logic [7:0]         pdiv;
  logic signed [17:0] kpp, kip, kdp, kpv, kiv, kdv;
  logic [16:0]        vlim;
  logic [14:0]        clim;
  logic [30:0]        felim;
  logic [4:0]         status;

  logic               tick;
  logic [12:1]        v;                       // control step, by clock after the tick
  assign cfg_ready = !tick && v == '0;
  wire   we        = cfg_valid && cfg_ready;

  always_ff @(posedge clk) begin
    if (we)
      case (cfg_addr)
        5'd0:  {filt, smooth, zero, rev, vmode, en} <= {cfg_data[15:12], cfg_data[10:8], cfg_data[3:0]};
        5'd1:  target <= cfg_data;
        5'd2:  vref   <= cfg_data[17:0];
        5'd3:  period <= cfg_data[11:0];
        5'd4:  pdiv   <= cfg_data[7:0];
        5'd5:  kpp    <= cfg_data[17:0];
        5'd6:  kip    <= cfg_data[17:0];
        5'd7:  kdp    <= cfg_data[17:0];
        5'd8:  kpv    <= cfg_data[17:0];
        5'd9:  kiv    <= cfg_data[17:0];
        5'd10: kdv    <= cfg_data[17:0];
        5'd11: vlim   <= cfg_data[16:0];
        5'd12: clim   <= cfg_data[14:0];
        5'd13: felim  <= cfg_data[30:0];
        default: ;
      endcase
    if (rst) begin
      {filt, smooth, zero, rev, vmode, en} <= '0;
      {target, vref, period, pdiv, vlim, clim, felim} <= '0;
      {kpp, kip, kdp, kpv, kiv, kdv} <= '0;
    end
  end

  // ---- encoder: synchronizer, glitch filter, decoder ----
  logic [2:0]      s1, s2, lev, lev_q;         // z, b, a
  logic [2:0][3:0] fcnt;                       // samples in a row that differ from the accepted level
  logic [3:0]      boot;                       // the levels are taken over without counting

  always_ff @(posedge clk) begin
    s1   <= {enc_z, enc_b, enc_a};
    s2   <= s1;
    boot <= {boot[2:0], 1'b0};
    for (int i = 0; i < 3; i++)
      if (s2[i] == lev[i]) fcnt[i] <= '0;
      else if (fcnt[i] >= filt || boot[2]) begin
        lev[i]  <= s2[i];
        fcnt[i] <= '0;
      end else fcnt[i] <= fcnt[i] + 4'd1;
    lev_q <= lev;
    if (rst) begin
      boot <= '1;
      fcnt <= '0;
    end
  end

  wire  [1:0] edges = lev[1:0] ^ lev_q[1:0];
  wire        step  = ^edges && !boot[3];
  wire        jump  = &edges && !boot[3];
  wire        up    = lev[0] ^ lev_q[1] ^ rev;  // a new, b old: they differ after a step up
  wire        index = lev[2] && !lev_q[2] && !boot[3] && arm;
  wire [31:0] pos_n = pos + {{31{step && !up}}, step};

  always_ff @(posedge clk) begin
    pos <= pos_n;
    if (index) begin
      latch <= pos_n;
      arm   <= 1'b0;
      if (zero) pos <= '0;
    end
    if (we && cfg_addr == 5'd0)  arm <= cfg_data[4];
    if (we && cfg_addr == 5'd14) pos <= cfg_data;
    if (rst) begin
      pos   <= '0;
      latch <= '0;
      arm   <= 1'b0;
    end
  end

  // ---- tick, counts per tick ----
  logic [15:0]       tcnt;
  logic signed [9:0] dcnt, d;
  logic [31:0]       pos_s;
  assign tick = tcnt >= {period, 4'hf};
  wire signed [9:0] dbase = tick ? 10'sd0 : dcnt;

  always_ff @(posedge clk) begin
    tcnt <= tick ? '0 : tcnt + 16'd1;
    v    <= {v[11:1], tick};
    dcnt <= dbase;
    if (step && up && dbase != 10'sd511)   dcnt <= dbase + 10'sd1;
    if (step && !up && dbase != -10'sd511) dcnt <= dbase - 10'sd1;
    if (tick) begin
      d     <= dcnt;
      pos_s <= pos;
    end
    if (rst) begin
      tcnt <= '0;
      v    <= '0;
      dcnt <= '0;
    end
  end

  // ---- velocity ----
  logic signed [24:0] vf;
  logic signed [17:0] vel_q;                   // of the last tick
  wire signed [25:0]  vdif = 26'($signed({d, 15'd0})) - 26'(vf);
  wire signed [17:0]  vel  = vf[24:7];

  always_ff @(posedge clk) begin
    if (v[1]) vf    <= 25'(26'(vf) + (vdif >>> smooth));
    if (v[8]) vel_q <= vel;
    if (rst) begin
      vf    <= '0;
      vel_q <= '0;
    end
  end

  // ---- position loop: clocks 1 to 7 of the step ----
  logic signed [31:0] diff;
  logic signed [17:0] ep, ep_q, dep;
  logic               ep_ok;                   // ep_q is valid
  logic [7:0]         pcnt;
  logic               prun;                    // this tick has a position step
  logic signed [17:0] vcmd;
  logic               vclip;
  wire                on    = en && !fault;
  wire                pos_on = on && !vmode;
  wire signed [32:0]  fe    = {2'b00, felim};
  wire                trip  = v[2] && pos_on && felim != '0 && (33'(diff) > fe || 33'(diff) < -fe);

  always_ff @(posedge clk) begin
    if (tick) begin
      prun <= !ep_ok || pcnt >= pdiv;
      pcnt <= !ep_ok || pcnt >= pdiv ? '0 : pcnt + 8'd1;
    end
    diff <= target - pos_s;
    if (v[2]) ep <= sat18(33'(diff));
    if (v[3]) dep <= ep_ok ? sat18(33'(ep) - 33'(ep_q)) : '0;
    if (v[4] && prun) begin
      ep_q  <= ep;
      ep_ok <= 1'b1;
    end
    if (rst || !pos_on) ep_ok <= 1'b0;
  end

  servo_pid_core #(.LW(17)) u_pos (
    .clk, .clr(rst || !pos_on), .fin(v[7] && prun), .e(ep), .de(dep), .kp(kpp), .ki(kip), .kd(kdp),
    .lim(vlim), .u(vcmd), .clip(vclip));

  // ---- velocity loop: clocks 8 to 12 ----
  logic signed [17:0] ev, dv, vset;
  logic signed [15:0] u;
  logic               cclip;
  wire signed [17:0]  vl = {1'b0, vlim};
  assign vset = !vmode ? vcmd : vref > vl ? vl : vref < -vl ? -vl : vref;

  always_ff @(posedge clk)
    if (v[8]) begin
      ev <= sat18(33'(vset) - 33'(vel));
      dv <= sat18(33'(vel_q) - 33'(vel));
    end

  servo_pid_core #(.LW(15)) u_vel (
    .clk, .clr(rst || !on), .fin(v[12]), .e(ev), .de(dv), .kp(kpv), .ki(kiv), .kd(kdv),
    .lim(clim), .u(u), .clip(cclip));
  assign cmd   = u;
  assign fault = status[1];

  always_ff @(posedge clk) begin
    cmd_valid <= v[12] && !rst;
    status    <= (status & ~(we && cfg_addr == 5'd15 ? cfg_data[4:0] : 5'd0)) | {vclip, cclip, index, trip, jump};
    if (rst) status <= '0;
  end

  // ---- read port ----
  always_ff @(posedge clk)
    case (rd_addr)
      5'd0:    rd_data <= {16'd0, filt, 1'b0, smooth, 3'd0, arm, zero, rev, vmode, en};
      5'd1:    rd_data <= target;
      5'd2:    rd_data <= 32'(vref);
      5'd3:    rd_data <= 32'(period);
      5'd4:    rd_data <= 32'(pdiv);
      5'd5:    rd_data <= 32'(kpp);
      5'd6:    rd_data <= 32'(kip);
      5'd7:    rd_data <= 32'(kdp);
      5'd8:    rd_data <= 32'(kpv);
      5'd9:    rd_data <= 32'(kiv);
      5'd10:   rd_data <= 32'(kdv);
      5'd11:   rd_data <= 32'(vlim);
      5'd12:   rd_data <= 32'(clim);
      5'd13:   rd_data <= 32'(felim);
      5'd14:   rd_data <= pos;
      5'd15:   rd_data <= 32'(status);
      5'd16:   rd_data <= latch;
      5'd17:   rd_data <= 32'(vel);
      5'd18:   rd_data <= 32'(u);
      default: rd_data <= '0;
    endcase
endmodule

// PID sum with clamped integrator: u = kp*e + sum(ki*e) + kd*de, limited to +-lim. The inputs must be stable for four clocks;
// fin in the fourth of them updates u and the integrator. clip is high in that clock if the result is limited.
module servo_pid_core #(
  parameter int LW = 17                        // bits of the limit
) (
  input  logic               clk,
  input  logic               clr,
  input  logic               fin,
  input  logic signed [17:0] e,
  input  logic signed [17:0] de,
  input  logic signed [17:0] kp,
  input  logic signed [17:0] ki,
  input  logic signed [17:0] kd,
  input  logic [LW-1:0]      lim,
  output logic signed [LW:0] u,
  output logic               clip
);
  logic signed [35:0]    pp, pi, pd;           // 10, 16, 10 fraction bits
  logic signed [LW+16:0] sum, sum_n;           // integrator, 16 fraction bits
  logic signed [42:0]    s;                    // at most 2^41 + 2^33
  wire signed [LW+16:0]  top  = {1'b0, lim, 16'd0};
  wire signed [36:0]     add  = 37'(sum) + 37'(pi);
  wire signed [26:0]     r    = 27'((s + 43'sd32768) >>> 16);
  wire signed [LW:0]     l    = {1'b0, lim};
  wire                   over = r > 27'(l), under = r < -27'(l);
  // while the output is clipped the integrator only moves back
  wire                   keep = (over && sum_n > sum) || (under && sum_n < sum);
  assign clip = fin && !clr && (over || under);

  always_ff @(posedge clk) begin
    pp    <= kp * e;
    pi    <= ki * e;
    pd    <= kd * de;
    sum_n <= add > 37'(top) ? top : add < -37'(top) ? -top : add[LW+16:0];
    s     <= 43'($signed({pp, 6'd0})) + 43'($signed({pd, 6'd0})) + 43'(sum_n);
    if (fin) begin
      u <= over ? l : under ? -l : r[LW:0];
      if (!keep) sum <= sum_n;
    end
    if (clr) begin
      u   <= '0;
      sum <= '0;
    end
  end
endmodule
