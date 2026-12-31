// grid_inverter: digital controller of a single-phase full-bridge inverter that feeds current into the grid through an inductor.
//
// It locks to the grid voltage, waits until the grid is in range, ramps up a sinusoidal current with adjustable active and
// reactive part, drives the four switches and switches off with a latched cause when something leaves its range.
//
// Carrier and samples. A triangular carrier runs 0 .. HALF .. 0, one step per clock. At each end adc_start is high for one clock
//   (the first of the new half period); the converter answers once with adc_valid and the three results of that moment: grid
//   voltage, grid current (positive into the grid) and dc link voltage. One control step takes 34 clocks from adc_valid; the new
//   compare values take effect at the next end of the carrier. adc_valid without a question is ignored. If the step is not
//   finished at the next end (its last clock may be the last one of the half period), that is late: fault LATE in SYNC and RUN, the
//   compare values stay. If no answer has come by then, the question is asked again; if the step is under way, at the end after it.
//
// Numbers. "Value" below means 18 bits signed with the unit 1/16 ADC step; results are limited to +-131071. Products are rounded
//   half up. Angles are 32-bit fractions of a turn. w = 2 pi dphi is the angle per step, kept with 21 fraction bits.
//
// Control step, for the samples v, i, vdc and the angle th that belongs to them:
//   grid filter (second order generalised integrator)
//     va += w * (KS * (v - va) - vb)        vb += w * va(new)            vb is va a quarter period later
//   phase detector  vd = va cos th + vb sin th        vq = vb cos th - va sin th
//   loop filter     wi += KIP * vq, limited to +-DLIM    dphi = DNOM + KPP * vq + wi, limited to DNOM +-DLIM    th += dphi
//   reference       ir = id cos th + iq sin th         id and iq move towards ID and IQ by at most RAMP per step
//   current loop    e = ir - i     xa += w * (KR * e - xb)     xb += w * xa(new)     u = KP * e + xa + v
//                   (proportional-resonant, resonance at the measured grid frequency; the grid voltage is fed forward).
//                   KR * e is left out in the step after one in RUN in which u was clipped.
//   modulation      t = u * HALF / vdc, cut towards zero, +-HALF if |u| >= vdc (clipped)
//                   compare values (HALF + t) / 2 for leg A and (HALF - t) / 2 for leg B, rounded down
//   va, vb, xa, xb are kept in 32 bits with 12 more fraction bits, limited to +-(2^31 - 1). xa, xb, id and iq are 0 in all steps that begin outside RUN.
//
// Switches. Leg A is high while carrier < compare, for exactly 2 * compare clocks per carrier period centred on carrier = 0; the
//   same for leg B (unipolar modulation). After a change of a leg, and at the start, both its switches are off for DT clocks
//   (DT as it is at the change); a shorter pulse disappears. All four are off
//   outside RUN, within two clocks after the state changes; they start at the first carrier end after RUN is reached.
//
// States. IDLE -> SYNC when CTRL.enable is set. SYNC -> RUN after TSYNC steps in a row with the grid good and vdc in range. In
//   RUN with enable cleared the current is ramped down, then IDLE. Any fault leads to FAULT; writing CTRL.clear leads to IDLE
//   and forgets the causes, unless a cause occurs in the same clock. The grid filter and the phase loop run in all states.
//   Grid good: VMIN <= vd <= VMAX, |vq| <= VQMAX and |wi| <= FWIN, wi without its fraction.
// Fault causes, collected in FAULT[8:0]:
//   0 TRIP trip_n low (asynchronous input, two flip-flops), any state     1 OC |i| > IMAX    2 OVDC vdc > VDCMAX    3 UVDC vdc < VDCMIN
//   4 LATE, SYNC and RUN      5 vd < VMIN   6 vd > VMAX   7 |wi| > FWIN   8 |vq| > VQMAX: after NBAD bad steps in a row; the causes
//   true in the last one are stored. 1 to 3 and 5 to 8 in RUN only. The state changes 2 clocks after adc_valid for 1, 2 and 3, and 22
//   clocks after it for everything else that is decided in a step.
//
// Fault recorder: the last 2048 steps with v, i, t and vdc. It stops POST + 1 steps after the change to FAULT, counting the step in
//   which or before which it happened, and goes on when the state is left.
//
// Registers, written with cfg_valid && cfg_ready; cfg_ready is low during a step, so a step sees one set; a
// write in the clock of adc_valid still belongs to it.
//   0 CTRL [0] enable [1] clear (not stored)   1 HALF 12 bits, 64 or more; taken at carrier 0 in IDLE between two steps, so
//     wait for a carrier period before enable is set
//   2 DT 8 bits, taken at once
//   3 DNOM 26 bits    4 DLIM 25 bits, not above DNOM at any time; DNOM + DLIM at most 42000000 (1/102 turn)
//   5 KS 15 fraction bits    6 KPP 8, in 2^-32 turn per value    7 KIP 16, likewise    8 KP 12    9 KR 12       all 17 bits unsigned
//   10 ID 18 bits signed   11 IQ 18 bits signed   12 RAMP 16 bits, 8 of them below the value   13 IMAX 17 bits   14 VDCMAX 18 bits
//   15 VDCMIN 18 bits   16 VMIN 17 bits   17 VMAX 17 bits   18 VQMAX 17 bits   19 FWIN 25 bits   20 TSYNC 16 bits, 1 or more
//   21 NBAD 8 bits, 1 or more   22 POST 11 bits
// Reading: rd_data belongs to the rd_addr two clocks before. rd_addr[12] = 0:
//   0 {clipped, state}   1 FAULT   2 vd   3 vq   4 dphi   5 id   6 iq   7 steps recorded (up to 2048), [16] stopped   8 t
//   rd_addr[12] = 1: recorder, [11:1] steps back from the newest, [0] = 0 {i, v}, 1 {vdc, t}, 16 bits each, in ADC steps.
//
// Not included: detection of an island beyond the voltage and frequency ranges, dc current injection control, contactor and
// precharge sequence. Reset: one clock is enough; clears all registers; HALF is then 2500, the recorder memory keeps its words.

module grid_inverter (
  input  logic               clk,
  input  logic               rst,
  // converter
  output logic               adc_start,
  input  logic               adc_valid,
  input  logic signed [13:0] adc_v,
  input  logic signed [13:0] adc_i,
  input  logic        [13:0] adc_vdc,
  // power stage
  input  logic               trip_n,
  output logic               ah, al, bh, bl,
  // host
  input  logic               cfg_valid,
  output logic               cfg_ready,
  input  logic [4:0]         cfg_addr,
  input  logic [25:0]        cfg_data,
  input  logic [12:0]        rd_addr,
  output logic [31:0]        rd_data,
  output logic [1:0]         state,
  output logic               step_done            // high in the clock after a step
);
  typedef logic signed [17:0] val_t;
  typedef enum logic [1:0] {IDLE, SYNC, RUN, FAULT} state_t;
  state_t mode;
  assign state = mode;

  function automatic logic signed [37:0] rnd(input logic signed [35:0] p, input int n);
    return (38'(p) + (38'sd1 <<< (n-1))) >>> n;
  endfunction
  function automatic val_t sat18(input logic signed [37:0] x);
    if (x > 38'sd131071)       return 18'sd131071;
    else if (x < -38'sd131071) return -18'sd131071;
    else                       return x[17:0];
  endfunction
  function automatic logic signed [31:0] sat32(input logic signed [37:0] x);
    if (x > 38'sd2147483647)       return 32'sh7fffffff;
    else if (x < -38'sd2147483647) return 32'sh80000001;
    else                           return x[31:0];
  endfunction
  function automatic val_t top(input logic signed [31:0] x);      // integrator state to value
    return sat18(38'(x >>> 12));
  endfunction
  function automatic logic [17:0] mag(input val_t x);
    return x < 0 ? 18'(-x) : 18'(x);
  endfunction

  // ------------------------------------------------------------------ registers
  logic        enable;
  logic [11:0] half_r, half;
  logic [7:0]  dt, nbad;
  logic [25:0] dnom;
  logic [24:0] dlim, fwin;
  logic [16:0] ks, kpp, kip, kp, kr, imax, vmin, vmax, vqmax;
  val_t        id_set, iq_set;
  logic [15:0] ramp, tsync;
  logic [17:0] vdcmax, vdcmin;
  logic [10:0] post;
  logic        pend;                               // question asked, step not finished
  logic [5:0]  st;                                 // clock of the step, 0: waiting
  localparam int LAST = 33;
  assign cfg_ready = st == '0;
  wire   take  = adc_valid && pend && st == '0;
  wire   we    = cfg_valid && cfg_ready;
  wire   clear = we && cfg_addr == 5'd0 && cfg_data[1];
  always_ff @(posedge clk) begin
    if (we)
      case (cfg_addr)
        5'd0:  enable <= cfg_data[0];
        5'd1:  half_r <= cfg_data[11:0];
        5'd2:  dt     <= cfg_data[7:0];
        5'd3:  dnom   <= cfg_data;
        5'd4:  dlim   <= cfg_data[24:0];
        5'd5:  ks     <= cfg_data[16:0];
        5'd6:  kpp    <= cfg_data[16:0];
        5'd7:  kip    <= cfg_data[16:0];
        5'd8:  kp     <= cfg_data[16:0];
        5'd9:  kr     <= cfg_data[16:0];
        5'd10: id_set <= cfg_data[17:0];
        5'd11: iq_set <= cfg_data[17:0];
        5'd12: ramp   <= cfg_data[15:0];
        5'd13: imax   <= cfg_data[16:0];
        5'd14: vdcmax <= cfg_data[17:0];
        5'd15: vdcmin <= cfg_data[17:0];
        5'd16: vmin   <= cfg_data[16:0];
        5'd17: vmax   <= cfg_data[16:0];
        5'd18: vqmax  <= cfg_data[16:0];
        5'd19: fwin   <= cfg_data[24:0];
        5'd20: tsync  <= cfg_data[15:0];
        5'd21: nbad   <= cfg_data[7:0];
        5'd22: post   <= cfg_data[10:0];
        default: ;
      endcase
    if (rst) begin
      enable <= 1'b0;
      half_r <= 12'd2500;
      {dt, nbad, dnom, dlim, fwin} <= '0;
      {ks, kpp, kip, kp, kr, imax, vmin, vmax, vqmax} <= '0;
      {id_set, iq_set, ramp, tsync, vdcmax, vdcmin, post} <= '0;
    end
  end

  // ------------------------------------------------------------------ carrier
  logic [11:0] cnt;
  logic        down;
  wire         last  = down ? cnt == 12'd1 : cnt == half - 12'd1;    // last clock of a half period
  always_ff @(posedge clk) begin
    if (last) down <= !down;
    cnt <= down ? cnt - 12'd1 : cnt + 12'd1;
    if (last && down && mode == IDLE && st == '0 && !take) half <= half_r;
    adc_start <= last && ((st == '0 && !take) || st == 6'(LAST));
    if (rst) begin
      cnt       <= '0;
      down      <= 1'b0;
      half      <= 12'd2500;
      adc_start <= 1'b0;
    end
  end

  // ------------------------------------------------------------------ sequence of a step
  always_ff @(posedge clk) begin
    st        <= take ? 6'd1 : (st == '0 || st == 6'(LAST)) ? 6'd0 : st + 6'd1;
    step_done <= st == 6'(LAST);
    if (last)             pend <= 1'b1;
    if (st == 6'(LAST))   pend <= last;
    if (rst) begin
      st        <= '0;
      step_done <= 1'b0;
      pend      <= 1'b0;
    end
  end

  // ------------------------------------------------------------------ sine: first quarter in a table, 65535 * sin at the middle of a step
  function automatic logic [15:0] sine(input int i);     // Taylor series with 30 fraction bits
    longint x, y, z;
    x = (longint'(2*i + 1) * 64'sd3373259426) >>> 12;    // pi * 2^30
    y = (x * x) >>> 30;
    z = 64'sd1 <<< 30;
    for (int k = 6; k > 0; k--) z = (64'sd1 <<< 30) - ((z * y) >>> 30) / (2*k * (2*k + 1));
    return 16'((((z * x) >>> 30) * 65535 + (64'sd1 <<< 29)) >>> 30);
  endfunction
  logic [15:0] rom [1024];
  initial for (int i = 0; i < 1024; i++) rom[i] = sine(i);
  logic [31:0] theta;
  logic [15:0] rom_q;
  logic        rom_neg;
  logic [11:0] rom_ph;
  assign rom_ph = theta[31:20] + (st == 6'd2 ? 12'd1024 : 12'd0);     // step 1 sine, step 2 cosine
  always_ff @(posedge clk) begin
    rom_q   <= rom[rom_ph[10] ? ~rom_ph[9:0] : rom_ph[9:0]];
    rom_neg <= rom_ph[11];
  end
  wire val_t rom_s = rom_neg ? -val_t'({2'b0, rom_q}) : val_t'({2'b0, rom_q});

  // ------------------------------------------------------------------ data path: eight multipliers, operands and products registered
  val_t                m_a [8], m_b [8];
  logic signed [35:0]  m_p [8];
  logic [7:0][17:0]    ma, mb;
  logic [7:0][35:0]    mp;
  always_comb
    for (int k = 0; k < 8; k++) begin
      m_a[k] = ma[k];
      m_b[k] = mb[k];
      m_p[k] = mp[k];
    end
  localparam int SG = 0, RS = 1, P0 = 2, P1 = 3, L0 = 4, L1 = 5, KE = 6, WU = 7;
  always_ff @(posedge clk)
    if (st != '0)                                  // they rest between two steps
      for (int k = 0; k < 8; k++) mp[k] <= m_a[k] * m_b[k];

  val_t               v, i, sn, cs, ev, w, d, vd, vq, ir, e, p2, d2, ue, u, idq_i, idq_q;
  logic [17:0]        vdc;
  logic signed [31:0] va, vb, xa, xb;
  logic signed [26:0] idr, iqr;                    // 8 more fraction bits
  logic signed [42:0] wi;
  logic signed [27:0] pp;
  logic [25:0]        dphi;
  logic               act;                         // the step began in RUN
  logic               clip, clip_q;
  val_t               va_n, xa_n;
  logic signed [31:0] va_s, xa_s;
  assign va_s  = sat32(38'(va) + rnd(m_p[SG], 9));
  assign xa_s  = sat32(38'(xa) + rnd(m_p[RS], 9));
  assign va_n  = top(va);
  assign xa_n  = top(xa);
  assign idq_i = idr[25:8];
  assign idq_q = iqr[25:8];

  // one step of a current amplitude towards its target
  function automatic logic signed [26:0] slew(input logic signed [26:0] x, input val_t target, input logic [15:0] r);
    logic signed [27:0] diff;
    diff = 28'($signed({target, 8'd0})) - 28'(x);
    if (diff > $signed({12'd0, r}))       return x + $signed({11'd0, r});
    else if (diff < -$signed({12'd0, r})) return x - $signed({11'd0, r});
    else                                  return 27'($signed({target, 8'd0}));
  endfunction

  wire signed [42:0] wi_lim = $signed({2'b0, dlim, 16'd0});
  wire signed [43:0] wi_sum = 44'(wi) + 44'(m_p[L1]);
  logic signed [28:0] dsum;                        // KPP * vq + wi
  wire signed [28:0] dlim_s = $signed({4'd0, dlim});

  // u * half / vdc by restoring division, 12 quotient bits
  logic [28:0]        num;                         // |u| * half, remainder in the upper part
  logic [11:0]        quo;
  logic [17:0]        rem;
  wire  [18:0]        rem2 = {rem, num[11]};
  wire  [19:0]        dif  = {1'b0, rem2} - {2'b0, vdc};
  logic signed [12:0] t;
  logic [11:0]        cmp_a, cmp_b, next_a, next_b;
  wire  signed [13:0] sum_a = $signed({2'b0, half}) + 14'(t);
  wire  signed [13:0] sum_b = $signed({2'b0, half}) - 14'(t);

  always_ff @(posedge clk) begin
    if (take) begin
      v   <= {adc_v, 4'd0};
      i   <= {adc_i, 4'd0};
      vdc <= {adc_vdc, 4'd0};
      act <= mode == RUN;
    end
    case (st)
      6'd1: begin
        ev     <= sat18(38'(v) - 38'(va_n));
        ma[WU] <= {1'b0, dphi[25:9]};
        mb[WU] <= 18'd102944;                      // pi / 2 with 16 fraction bits
        idr    <= act ? slew(idr, enable ? id_set : '0, ramp) : '0;
        iqr    <= act ? slew(iqr, enable ? iq_set : '0, ramp) : '0;
      end
      6'd2: begin
        ma[SG] <= {1'b0, ks};
        mb[SG] <= ev;
        sn     <= rom_s;
      end
      6'd3: begin
        cs <= rom_s;
        w  <= sat18(rnd(m_p[WU], 16));
      end
      6'd4: begin
        d      <= sat18(38'(sat18(rnd(m_p[SG], 15))) - 38'(top(vb)));
        ma[P0] <= idq_i;
        mb[P0] <= cs;
        ma[P1] <= idq_q;
        mb[P1] <= sn;
      end
      6'd5: begin
        ma[SG] <= w;
        mb[SG] <= d;
      end
      6'd6: ir <= sat18(rnd(m_p[P0] + m_p[P1], 16));
      6'd7: begin
        va <= va_s;
        e  <= sat18(38'(ir) - 38'(i));
      end
      6'd8: begin
        ma[SG] <= w;
        mb[SG] <= va_n;
        ma[RS] <= {1'b0, kr};
        mb[RS] <= e;
        ma[KE] <= {1'b0, kp};
        mb[KE] <= e;
      end
      6'd10: begin
        vb <= sat32(38'(vb) + rnd(m_p[SG], 9));
        p2 <= clip_q ? '0 : sat18(rnd(m_p[RS], 12));
        ue <= sat18(rnd(m_p[KE], 12));
      end
      6'd11: begin
        d2     <= sat18(38'(p2) - 38'(top(xb)));
        ma[P0] <= va_n;
        mb[P0] <= cs;
        ma[P1] <= top(vb);
        mb[P1] <= sn;
      end
      6'd12: begin
        ma[RS] <= w;
        mb[RS] <= d2;
        ma[P0] <= top(vb);
        mb[P0] <= cs;
        ma[P1] <= va_n;
        mb[P1] <= sn;
      end
      6'd13: vd <= sat18(rnd(m_p[P0] + m_p[P1], 16));
      6'd14: begin
        xa <= act ? xa_s : '0;
        vq <= sat18(rnd(m_p[P0] - m_p[P1], 16));
      end
      6'd15: begin
        ma[RS] <= w;
        mb[RS] <= xa_n;
        u      <= sat18(38'(ue) + 38'(xa_n) + 38'(v));
        ma[L0] <= {1'b0, kpp};
        mb[L0] <= vq;
        ma[L1] <= {1'b0, kip};
        mb[L1] <= vq;
      end
      6'd16: begin
        ma[WU] <= mag(u);
        mb[WU] <= {6'd0, half};
      end
      6'd17: begin
        xb <= act ? sat32(38'(xb) + rnd(m_p[RS], 9)) : '0;
        pp <= 28'(rnd(m_p[L0], 8));
        wi <= wi_sum > 44'(wi_lim) ? wi_lim : wi_sum < -44'(wi_lim) ? -wi_lim : 43'(wi_sum);
      end
      6'd18: begin
        dsum <= 29'(pp) + 29'(wi >>> 16);
        num  <= m_p[WU][28:0];
        rem  <= {1'b0, m_p[WU][28:12]};
      end
      6'd19: dphi <= dsum > dlim_s ? dnom + dlim : dsum < -dlim_s ? dnom - dlim : dnom + 26'(dsum);
      6'd31: begin
        clip <= mag(u) >= vdc;
        if (mag(u) >= vdc) t <= u < 0 ? -$signed({1'b0, half}) : $signed({1'b0, half});
        else               t <= u < 0 ? -$signed({1'b0, quo}) : $signed({1'b0, quo});
      end
      6'd32: begin
        next_a <= sum_a[12:1];
        next_b <= sum_b[12:1];
      end
      6'd33: begin
        theta  <= theta + {6'd0, dphi};
        clip_q <= clip && act;
      end
      default: ;
    endcase
    if (st >= 6'd19 && st <= 6'd30) begin          // twelve quotient bits
      quo       <= {quo[10:0], !dif[19]};
      rem       <= dif[19] ? rem2[17:0] : dif[17:0];
      num[11:0] <= {num[10:0], 1'b0};
    end
    if (rst) begin
      {va, vb, xa, xb, wi, dphi, theta} <= '0;
      {idr, iqr, vd, vq, t} <= '0;
      {clip, clip_q, act} <= '0;
    end
  end

  // ------------------------------------------------------------------ protection and states
  logic [8:0]  faults, hit;
  logic [15:0] n_ok;
  logic [7:0]  n_bad;
  logic [3:0]  bad;                                // vd low, vd high, frequency, vq
  logic [1:0]  trip_s;
  logic        dc_ok;
  wire  [42:0] wi_mag = wi < 0 ? -wi : wi;
  always_comb begin
    hit    = '0;
    hit[0] = !trip_s[1];
    if (mode == RUN && st == 6'd1) begin
      hit[1] = mag(i) > {1'b0, imax};
      hit[2] = vdc > vdcmax;
      hit[3] = vdc < vdcmin;
    end
    hit[4] = last && pend && st != 6'(LAST) && (mode == SYNC || mode == RUN);
    if (mode == RUN && st == 6'd21 && bad != '0 && n_bad + 8'd1 == nbad) hit[8:5] = bad;
  end
  always_ff @(posedge clk) begin
    trip_s <= {trip_s[0], trip_n};
    if (st == 6'd20) begin
      bad   <= {mag(vq) > {1'b0, vqmax}, wi_mag[42:16] > {2'b0, fwin}, vd > $signed({1'b0, vmax}), vd < $signed({1'b0, vmin})};
      dc_ok <= vdc <= vdcmax && vdc >= vdcmin;
    end
    case (mode)
      IDLE: begin
        n_ok <= '0;
        if (enable) mode <= SYNC;
      end
      SYNC: begin
        n_bad <= '0;
        if (st == 6'd21) begin
          n_ok <= bad == '0 && dc_ok ? n_ok + 16'd1 : '0;
          if (bad == '0 && dc_ok && n_ok + 16'd1 == tsync) mode <= RUN;
        end
        if (!enable) mode <= IDLE;
      end
      RUN: if (st == 6'd21) begin
        n_bad <= bad != '0 ? n_bad + 8'd1 : '0;
        if (!enable && idr == '0 && iqr == '0) mode <= IDLE;
      end
      default: if (clear) mode <= IDLE;
    endcase
    if (clear) faults <= '0;
    if (hit != '0) begin
      faults <= (clear ? '0 : faults) | hit;
      mode   <= FAULT;
    end
    if (rst) begin
      mode   <= IDLE;
      faults <= '0;
      trip_s <= '1;
      n_ok   <= '0;
      n_bad  <= '0;
    end
  end

  // ------------------------------------------------------------------ switches
  logic gate, gate_a, gate_b;
  assign gate_a = down ? cnt <= cmp_a : cnt < cmp_a;
  assign gate_b = down ? cnt <= cmp_b : cnt < cmp_b;
  always_ff @(posedge clk) begin
    if (last) begin
      cmp_a <= next_a;
      cmp_b <= next_b;
      gate  <= mode == RUN;
    end
    if (mode != RUN) gate <= 1'b0;
    if (rst) gate <= 1'b0;
  end
  dead_time u_a (.clk, .rst, .on(gate && mode == RUN), .level(gate_a), .dt, .hi(ah), .lo(al));
  dead_time u_b (.clk, .rst, .on(gate && mode == RUN), .level(gate_b), .dt, .hi(bh), .lo(bl));

  // ------------------------------------------------------------------ fault recorder and reading
  logic [63:0] rec [2048];
  logic [63:0] rec_q;
  logic [10:0] rec_p, rec_left;
  logic [11:0] rec_n;
  logic        rec_stop;
  logic [12:0] rd_a;
  wire         rec_we = st == 6'(LAST) && !rec_stop;
  always_ff @(posedge clk) begin
    if (rec_we) rec[rec_p] <= {2'b0, vdc[17:4], 16'(t), 16'(i >>> 4), 16'(v >>> 4)};
    rec_q <= rec[rec_p - 11'd1 - rd_addr[11:1]];
    rd_a  <= rd_addr;
    if (rec_we) begin
      rec_p <= rec_p + 11'd1;
      if (!rec_n[11]) rec_n <= rec_n + 12'd1;
      if (mode == FAULT) begin
        rec_left <= rec_left - 11'd1;
        rec_stop <= rec_left == '0;
      end
    end
    if (mode != FAULT) begin
      rec_left <= post;
      rec_stop <= 1'b0;
    end
    if (rd_a[12]) rd_data <= rd_a[0] ? rec_q[63:32] : rec_q[31:0];
    else
      case (rd_a[3:0])
        4'd0:    rd_data <= 32'({clip_q, mode});
        4'd1:    rd_data <= 32'(faults);
        4'd2:    rd_data <= 32'(vd);
        4'd3:    rd_data <= 32'(vq);
        4'd4:    rd_data <= 32'(dphi);
        4'd5:    rd_data <= 32'(idq_i);
        4'd6:    rd_data <= 32'(idq_q);
        4'd7:    rd_data <= {15'd0, rec_stop, 4'd0, rec_n};
        4'd8:    rd_data <= 32'(t);
        default: rd_data <= '0;
      endcase
    if (rst) begin
      rec_p    <= '0;
      rec_n    <= '0;
      rec_stop <= 1'b0;
    end
  end
endmodule

// One leg: hi and lo follow level, both off for dt clocks after a change. Off while on is low.
module dead_time (
  input  logic       clk,
  input  logic       rst,
  input  logic       on,
  input  logic       level,
  input  logic [7:0] dt,
  output logic       hi,
  output logic       lo
);
  logic       now;
  logic [7:0] left;
  always_ff @(posedge clk) begin
    now <= level;
    if (level != now || !on) left <= dt;
    else if (left != '0)     left <= left - 8'd1;
    hi <= on && level && (level != now ? dt == '0 : left <= 8'd1);
    lo <= on && !level && (level != now ? dt == '0 : left <= 8'd1);
    if (rst) {hi, lo} <= '0;
  end
endmodule
