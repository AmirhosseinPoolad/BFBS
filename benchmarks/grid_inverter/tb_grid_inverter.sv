// Self-checking bench for grid_inverter. Two harnesses, each with
//   - a model of the controller written from its header in 64-bit integers (sine from $sin). It sees only the inputs and predicts adc_start,
//     cfg_ready, the switches, state, step_done and the read data in every clock;
//   - a source of samples: either a plant in real numbers (bridge with diodes, inductor, grid) or invented values.
// With the plant the results are also compared with what the circuit has to do: frequency, amplitude, active and reactive current, distortion.
// The ordinary run holds every directed test, 18 random runs, 40 reset offsets and, with the plant, the start, 20 A and a sag. Define
// GRID_INVERTER_EXTENDED for 207 random runs, 200 reset offsets, all set points of the plant and each of its faults.
`timescale 1ns/1ns
module gi_env ();
  logic clk = 0, on = 0;
  always #5 if (on) clk = ~clk;
  logic               rst = 0, adc_start, adc_valid = 0, trip_n = 1, ah, al, bh, bl, cfg_valid = 0, cfg_ready, step_done;
  logic signed [13:0] adc_v = 0, adc_i = 0;
  logic [13:0]        adc_vdc = 0;
  logic [4:0]         cfg_addr = 0;
  logic [25:0]        cfg_data = 0;
  logic [12:0]        rd_addr = 0;
  logic [31:0]        rd_data;
  logic [1:0]         state;
  grid_inverter dut (.*);

  int errors = 0, seed = 1, now = 0, checks = 0;
  function automatic int rnd(input int n);
    rnd = $unsigned($random(seed)) % n;
  endfunction
  task fail(input string what);
    begin
      errors++;
      if (errors <= 12) $display("ERROR %m %0d (clock %0d): %s", $time, now, what);
      $fflush;
      if (errors == 40) begin $display("FAIL"); $finish; end
    end
  endtask

  // ---------------------------------------------------------------- arithmetic of the header
  function automatic longint half_up(input longint x, input int n);    // x / 2^n, rounded half up
    longint q, m;
    m = 64'sd1 << n;
    x = x + m/2;
    q = x / m;
    if (x < 0 && q*m != x) q = q - 1;
    half_up = q;
  endfunction
  function automatic longint clip_to(input longint x, input longint m);
    clip_to = x > m ? m : x < -m ? -m : x;
  endfunction
  function automatic longint val(input longint x);
    val = clip_to(x, 131071);
  endfunction
  function automatic longint whole(input longint x);                   // state to value: without the 12 fraction bits, rounded down
    whole = val(half_up(x - 2048, 12));
  endfunction
  function automatic longint sine_of(input longint ph);                // ph: 0 .. 4095, middle of the step
    real y;
    y = 65535.0 * $sin((ph + 0.5) * 6.283185307179586 / 4096.0);
    sine_of = y < 0 ? -$rtoi(-y + 0.5) : $rtoi(y + 0.5);
  endfunction
  function automatic longint toward(input longint x, input longint target, input longint r);
    toward = target > x + r ? x + r : target < x - r ? x - r : target;
  endfunction

  // ---------------------------------------------------------------- model
  localparam int IDLE = 0, SYNC = 1, RUN = 2, FAULT = 3;
  longint reg_v [32];
  longint sn, cs, w, ev, p, va, vb, vd, vq, wi, dphi, th, idr, iqr, ir, e, xa, xb, u, t, si, sv, sdc, lim;
  int     mode, h, pos, mst, n_ok, n_bad, cmp_a, cmp_b, nxt_a, nxt_b, age_a, age_b, off_a = 0, off_b = 0, bad;
  localparam longint lim32 = 64'sd2147483647;
  int     at_end [8];                              // steps with an integrator state at its limit
  int     wi_end [2];                              // the same for the loop filter
  logic   mpend, mact, mclip, mdone, mstart, mgate, lva, lvb, pa, pb, tr0, tr1;
  logic [3:0]  mg;
  logic [8:0]  mf, hit;
  logic [63:0] mrec [2048];
  int     mrp, mrn, mleft;
  logic   mstop, started = 0;
  logic [12:0] ra;
  logic [31:0] rq, rx;
  logic        rx_ok, ends, taken, clr, on_now;
  int     seen_mode [4], seen_cause [9], n_steps = 0, n_late = 0, n_again = 0, n_clip = 0, n_rst = 0, n_stop = 0, n_wr_wait = 0, n_ramp_down = 0, n_rec = 0, n_both = 0;
  initial begin
    for (int j = 0; j < 4; j++) seen_mode[j] = 0;
    for (int j = 0; j < 9; j++) seen_cause[j] = 0;
    for (int j = 0; j < 8; j++) at_end[j] = 0;
    forget;
  end
  task forget;
    begin
      for (int j = 0; j < 32; j++) reg_v[j] = 0;
      reg_v[1] = 2500;
      va = 0; vb = 0; vd = 0; vq = 0; wi = 0; dphi = 0; th = 0; idr = 0; iqr = 0; xa = 0; xb = 0; t = 0;
      mode = IDLE; h = 2500; pos = 0; mst = 0; n_ok = 0; n_bad = 0; mpend = 0; mact = 0; mclip = 0; mdone = 0; mstart = 0; mgate = 0;
      tr0 = 1; tr1 = 1; mg = 0; mf = 0; mrp = 0; mrn = 0; mstop = 0; age_a = 0; age_b = 0;
    end
  endtask
  task control_step;                        // everything one set of samples leads to
    begin
      mact = was == RUN;
      sv = longint'(adc_v)*16; si = longint'(adc_i)*16; sdc = longint'(adc_vdc)*16;
      sn = sine_of((th >> 20) % 4096);
      cs = sine_of(((th >> 20) + 1024) % 4096);
      w  = val(half_up((dphi / 512) * 102944, 16));
      ev = val(sv - whole(va));
      p  = val(half_up(reg_v[5]*ev, 15));
      va = clip_to(va + half_up(w * val(p - whole(vb)), 9), 64'sd2147483647);
      vb = clip_to(vb + half_up(w * whole(va), 9), 64'sd2147483647);
      idr = mact ? toward(idr, reg_v[0] != 0 ? reg_v[10]*256 : 0, reg_v[12]) : 0;
      iqr = mact ? toward(iqr, reg_v[0] != 0 ? reg_v[11]*256 : 0, reg_v[12]) : 0;
      ir = val(half_up(half_up(idr - 128, 8)*cs + half_up(iqr - 128, 8)*sn, 16));
      e  = val(ir - si);
      vd = val(half_up(whole(va)*cs + whole(vb)*sn, 16));
      vq = val(half_up(whole(vb)*cs - whole(va)*sn, 16));
      if (mact) begin
        p  = mclip ? 0 : val(half_up(reg_v[9]*e, 12));
        xa = clip_to(xa + half_up(w * val(p - whole(xb)), 9), 64'sd2147483647);
        u  = val(val(half_up(reg_v[8]*e, 12)) + whole(xa) + sv);
        xb = clip_to(xb + half_up(w * whole(xa), 9), 64'sd2147483647);
      end else begin
        xa = 0; xb = 0;
        u  = val(val(half_up(reg_v[8]*e, 12)) + sv);
      end
      if (va == lim32) at_end[0]++; if (va == -lim32) at_end[1]++;
      if (vb == lim32) at_end[2]++; if (vb == -lim32) at_end[3]++;
      if (xa == lim32) at_end[4]++; if (xa == -lim32) at_end[5]++;
      if (xb == lim32) at_end[6]++; if (xb == -lim32) at_end[7]++;
      lim  = reg_v[4] * 65536;
      wi   = clip_to(wi + reg_v[7]*vq, lim);
      if (wi == lim) wi_end[0]++; if (wi == -lim) wi_end[1]++;
      dphi = reg_v[3] + clip_to(half_up(reg_v[6]*vq, 8) + half_up(wi - 32768, 16), reg_v[4]);
      if ((u < 0 ? -u : u) >= sdc) begin t = u < 0 ? -h : h; mclip = mact; end
      else begin t = u*h / sdc; mclip = 0; end
      if (mclip) n_clip++;
    end
  endtask
  task model_step;
    begin
      // ---- outputs of this clock
      if (started) begin
        checks++;
        if (adc_start !== mstart) fail($sformatf("adc_start %b, expected %b", adc_start, mstart));
        if (cfg_ready !== (mst == 0)) fail($sformatf("cfg_ready %b, expected %b", cfg_ready, mst == 0));
        if (state !== 2'(mode)) fail($sformatf("state %0d, expected %0d", state, mode));
        if (step_done !== mdone) fail($sformatf("step_done %b, expected %b", step_done, mdone));
        if ({ah, al, bh, bl} !== mg) fail($sformatf("switches %b, expected %b", {ah, al, bh, bl}, mg));
        if (rx_ok && rd_data !== rx) fail($sformatf("read data %h, expected %h", rd_data, rx));
      end
      // ---- reading: two clocks
      rx_ok = started && !(mst != 0 && !ra[12] && ra[3:0] != 1 && ra[3:0] != 7);    // registers of the data path rest between two steps
      if (ra[12]) begin rx = rq; rx_ok = started && rec_known; end
      else case (ra[3:0])
        0: rx = {29'd0, mclip, 2'(mode)};
        1: rx = mf;
        2: rx = 32'(vd);
        3: rx = 32'(vq);
        4: rx = 32'(dphi);
        5: rx = 32'(idr >>> 8);
        6: rx = 32'(iqr >>> 8);
        7: rx = (mstop ? 65536 : 0) + mrn;
        8: rx = 32'(t);
        default: rx = 0;
      endcase
      ra = rd_addr;
      rec_known = mrn > ra[11:1];
      if (ra[12] && rec_known) n_rec++;
      if (ra[12]) begin rw = mrec[(mrp + 2047 - ra[11:1]) % 2048]; rq = ra[0] ? rw[63:32] : rw[31:0]; end

      ends  = pos == h - 1 || pos == 2*h - 1;
      taken = adc_valid && mpend && mst == 0;
      // ---- switches: levels of this clock, then the dead time
      lva = pos < cmp_a || pos >= 2*h - cmp_a;
      lvb = pos < cmp_b || pos >= 2*h - cmp_b;
      on_now = mgate && mode == RUN;
      age_a = !on_now || lva != pa ? 0 : age_a + 1;
      age_b = !on_now || lvb != pb ? 0 : age_b + 1;
      pa = lva; pb = lvb;
      if (age_a == 0) off_a = reg_v[2];
      if (age_b == 0) off_b = reg_v[2];
      mg = {on_now && lva && age_a >= off_a, on_now && !lva && age_a >= off_a, on_now && lvb && age_b >= off_b, on_now && !lvb && age_b >= off_b};
      if (ends) begin
        mgate = mode == RUN; cmp_a = nxt_a; cmp_b = nxt_b;
      end
      if (mode != RUN) mgate = 0;
      // ---- causes and states
      hit = 0;
      if (!tr1) hit[0] = 1;
      tr1 = tr0; tr0 = trip_n;
      if (mode == RUN && mst == 1) begin
        if ((si < 0 ? -si : si) > reg_v[13]) hit[1] = 1;
        if (sdc > reg_v[14]) hit[2] = 1;
        if (sdc < reg_v[15]) hit[3] = 1;
      end
      if (ends && mpend && mst != 33) begin
        n_late++;
        if (mode == SYNC || mode == RUN) hit[4] = 1;
      end
      bad = 0;
      if (mst == 21) begin
      if (vd < reg_v[16]) bad = bad | 1;
      if (vd > reg_v[17]) bad = bad | 2;
      if ((wi < 0 ? -wi : wi) / 65536 > reg_v[19]) bad = bad | 4;
      if ((vq < 0 ? -vq : vq) > reg_v[18]) bad = bad | 8;
      end
      clr = cfg_valid && mst == 0 && cfg_addr == 0 && cfg_data[1];
      if (ends && pos == 2*h - 1 && mode == IDLE && mst == 0 && !taken) next_h = reg_v[1]; else next_h = h;
      if (mst == 33) begin                   // the recorder looks at the state before a change in this clock
        if (!mstop) begin
          mrec[mrp] = {16'(sdc / 16), 16'(t), 16'(si / 16), 16'(sv / 16)};
          mrp = (mrp + 1) % 2048;
          if (mrn < 2048) mrn++;
          if (mode == FAULT) begin if (mleft == 0) begin mstop = 1; n_stop++; end else mleft--; end
        end
      end
      if (mode != FAULT) begin mleft = reg_v[22]; mstop = 0; end
      was = mode;
      case (mode)
        IDLE: begin n_ok = 0; if (reg_v[0] != 0) mode = SYNC; end
        SYNC: begin
          n_bad = 0;
          if (mst == 21) begin
            n_ok = bad == 0 && sdc <= reg_v[14] && sdc >= reg_v[15] ? n_ok + 1 : 0;
            if (n_ok == reg_v[20]) mode = RUN;
          end
          if (reg_v[0] == 0) mode = IDLE;
        end
        RUN: if (mst == 21) begin
          n_bad = bad != 0 ? n_bad + 1 : 0;
          if (n_bad == reg_v[21] && bad != 0) hit[8:5] = bad;
          if (reg_v[0] == 0 && idr == 0 && iqr == 0) begin mode = IDLE; n_ramp_down++; end
        end
        default: if (clr) mode = IDLE;
      endcase
      if (clr && hit != 0) n_both++;
      if (clr) mf = 0;
      if (hit != 0) begin mode = FAULT; mf = mf | hit; end
      if (mode != was) begin
        seen_mode[mode]++;
        if (mode == FAULT) for (int j = 0; j < 9; j++) if (hit[j]) seen_cause[j]++;
      end
      // ---- registers
      if (cfg_valid && mst != 0) n_wr_wait++;
      if (cfg_valid && mst == 0) begin
        case (cfg_addr)
          0: reg_v[0] = cfg_data[0];
          1: reg_v[1] = cfg_data[11:0];
          2, 21: reg_v[cfg_addr] = cfg_data[7:0];
          3: reg_v[3] = cfg_data;
          4, 19: reg_v[cfg_addr] = cfg_data[24:0];
          10, 11: reg_v[cfg_addr] = $signed(cfg_data[17:0]);
          12, 20: reg_v[cfg_addr] = cfg_data[15:0];
          14, 15: reg_v[cfg_addr] = cfg_data[17:0];
          22: reg_v[22] = cfg_data[10:0];
          default: reg_v[cfg_addr] = cfg_data[16:0];
        endcase
      end
      if (taken) control_step;               // after the write of the same clock
      // ---- step and carrier
      mstart = ends && ((mst == 0 && !taken) || mst == 33);
      if (mstart && mpend && mst != 33) n_again++;
      mdone = mst == 33;
      if (mst == 32) begin nxt_a = (h + int'(t)) / 2; nxt_b = (h - int'(t)) / 2; end
      if (mst == 33) begin
        th = (th + dphi) % 64'sd4294967296;
        mpend = ends; mst = 0; n_steps++;
      end else begin
        if (ends) mpend = 1;
        if (mst != 0) mst++;
        if (taken) mst = 1;
      end
      pos = pos == 2*h - 1 ? 0 : pos + 1;
      h = next_h;
      if (rst) begin forget; started = 1; n_rst++; end
    end
  endtask
  int was, next_h;
  logic rec_known = 0;
  logic [63:0] rw;

  // ---------------------------------------------------------------- samples
  // plant: 62.5 mV and 5 mA per ADC step, a clock of 125 ns
  localparam real DT = 125.0e-9, PI2 = 6.283185307179586;
  real  il = 0, vg = 0, g_th = 0, g_amp = 325.0, g_f = 50.0, h5 = 0.0, vlink = 400.0, ind = 3.0e-3, res = 0.1, va_leg, vb_leg, vl;
  logic plant = 0;
  int   delay = 5, wait_c = -1, src = 0, drop = 0;       // answer after 'delay' clocks; src 1..4: invented values
  int   dc_noise = 3000;
  logic stray = 1;
  int   f_v = 0, f_i = 0, f_dc = 0;                      // src 8: fixed samples
  real  x_i = 0, x_v = 0, x_th = 0, x_amp = 4000, x_w = 0.02;
  function automatic int quant(input real x, input int lo, input int hi);
    int q;
    q = $rtoi(x < 0 ? x - 0.5 : x + 0.5);
    quant = q < lo ? lo : q > hi ? hi : q;
  endfunction
  // sums over whole grid periods for the check of the current
  logic meas = 0;
  real  m_c = 0, m_s = 0, m_q = 0, m_n = 0;
  task plant_step;
    begin
      vg   = g_amp * ($cos(g_th) + h5*$cos(5.0*g_th));
      // a leg with both switches off is held by the diode that carries the current
      va_leg = ah ? vlink : al ? 0.0 : il > 0 ? 0.0 : il < 0 ? vlink : 0.0;
      vb_leg = bh ? vlink : bl ? 0.0 : il > 0 ? vlink : il < 0 ? 0.0 : 0.0;
      if (!ah && !al && !bh && !bl && il == 0.0) vl = 0.0;
      else vl = va_leg - vb_leg - vg - res*il;
      if (!ah && !al && !bh && !bl && ((il > 0 && il + vl*DT/ind < 0) || (il < 0 && il + vl*DT/ind > 0))) il = 0.0;
      else il = il + vl*DT/ind;
      if ((ah && al) || (bh && bl)) fail("both switches of a leg are on");
      if (meas) begin
        m_c = m_c + il*$cos(g_th); m_s = m_s + il*$sin(g_th); m_q = m_q + il*il; m_n = m_n + 1.0;
      end
      g_th = g_th + PI2*g_f*DT;
      if (g_th > PI2) g_th = g_th - PI2;
    end
  endtask
  real s_v = 0, s_i = 0, s_dc = 0;
  task adc_step;
    begin
      adc_valid <= 1'b0;
      if (adc_start === 1'b1 && started) begin
        wait_c = delay < 0 ? rnd(-delay) : delay;
        if (drop > 0 && rnd(100) < drop) wait_c = -1;
        if (plant) begin s_v = vg / 0.0625; s_i = il / 0.005; s_dc = vlink / 0.0625; end
        else begin
          x_th = x_th + x_w;
          case (src)
            1: begin s_v = x_amp*$cos(x_th); s_i = x_i + rnd(41) - 20; end
            4: begin s_v = 0; s_i = 0; end
            5: begin s_v = -8192; s_i = 8191; end              // converter stuck at an end
            6: begin s_v = 8191; s_i = -8191; end
            7: begin s_v = va < 0 ? -8192 : 8191; s_i = xa < 0 ? 8191 : -8191; end    // pushes both filters outwards
            8: begin s_v = f_v; s_i = f_i; end
            2: begin s_v = rnd(16384) - 8192; s_i = rnd(16384) - 8192; end
            default: begin s_v = rnd(2) ? 8191 : -8192; s_i = rnd(2) ? 8191 : -8192; end
          endcase
          s_dc = src == 8 ? f_dc : src > 4 ? 16383 : src == 4 ? 5000 : src == 1 ? 4000 + rnd(dc_noise) : rnd(4) == 0 ? rnd(20) : rnd(16384);
        end
      end
      if (wait_c == 0) begin
        adc_valid <= 1'b1;
        adc_v     <= quant(s_v, -8192, 8191);
        adc_i     <= quant(s_i, -8192, 8191);
        adc_vdc   <= quant(s_dc, 0, 16383);
      end else if (src != 0 && stray && rnd(50) == 0) begin        // an answer nobody asked for, or before its time
        adc_valid <= 1'b1;
        adc_v <= $random(seed); adc_i <= $random(seed); adc_vdc <= $random(seed);
      end
      if (wait_c >= 0) wait_c = wait_c - 1;
    end
  endtask
  logic scan = 1;
  always @(posedge clk) begin
    now = now + 1;
    model_step;
    if (plant) plant_step;
    adc_step;
    if (scan) rd_addr <= rnd(3) == 0 ? {1'b1, 11'(rnd(rnd(4) == 0 ? 2048 : 8)), 1'(rnd(2))} : 13'(rnd(10));
  end

  // ---------------------------------------------------------------- tests
  task ticks(input int n);
    repeat (n) @(posedge clk);
  endtask
  task set(input int addr, input int data);
    begin
      cfg_valid <= 1'b1; cfg_addr <= 5'(addr); cfg_data <= 26'(data);
      @(posedge clk);
      while (cfg_ready !== 1'b1) @(posedge clk);
      cfg_valid <= 1'b0;
    end
  endtask
  task reset;
    begin rst <= 1'b1; @(posedge clk); rst <= 1'b0; end
  endtask
  task usual(input int half, input int dead);      // 40 kHz samples with half = 200 at 8 MHz; 50 Hz +- 10, 325 V, 400 V
    begin
      set(1, half); set(2, dead); set(3, 5368709); set(4, 1073742); set(5, 46341); set(6, 7361); set(7, 3365); set(8, 9830); set(9, 18800);
      set(10, 64000); set(11, 0); set(12, 40960); set(13, 110000); set(14, 115200); set(15, 89600); set(16, 70000); set(17, 95000); set(18, 8000);
      set(19, 214748); set(20, 800); set(21, 100); set(22, 200);
    end
  endtask
  task until_state(input int s, input int limit, input string what);
    int n;
    begin
      n = 0;
      while (state !== 2'(s) && n < limit) begin @(posedge clk); n++; end
      if (n == limit) fail(what);
    end
  endtask
  task half_taken;                                // HALF is loaded at carrier 0 in IDLE
    int n;
    begin
      n = 0;
      ticks(2);                                   // the write has arrived
      while (h != reg_v[1] && n < 200000) begin @(posedge clk); n++; end
      if (n == 200000) fail("HALF was not taken");
    end
  endtask
  task periods(input int n);
    int n0;
    begin n0 = $rtoi(n / g_f / DT); ticks(n0); end
  endtask
  task current(input real act, input real react, input real most);   // amplitudes in phase and a quarter period late, distortion limit
    real c, s, r;
    begin
      m_c = 0; m_s = 0; m_q = 0; m_n = 0; meas = 1; periods(2); meas = 0;
      c = 2.0*m_c/m_n; s = 2.0*m_s/m_n;
      r = m_q/m_n - (c*c + s*s)/2.0;
      r = $sqrt(r < 0 ? 0.0 : r) / $sqrt((act*act + react*react)/2.0);
      $display("%m: active %0.3f A (%0.1f), reactive %0.3f A (%0.1f), rest %0.2f %%, frequency %0.3f Hz (%0.2f)", c, act, s, react, 100.0*r,
               $itor(int'(dphi)) / 4294967296.0 / (200*DT), g_f);
      $fflush;
      if (c - act > 0.3 || act - c > 0.3 || s - react > 0.3 || react - s > 0.3) fail("current differs from the reference");
      if (r > most) fail("current is distorted");
    end
  endtask
  task frequency(input real tol);                 // mean of the loop's frequency over a period
    real f; int n;
    begin
      f = 0; n = 0;
      while (n < 800) begin @(posedge clk); if (step_done) begin f = f + dphi; n++; end end
      f = f / 800.0 / 4294967296.0 / (200*DT);
      if (f - g_f > tol || g_f - f > tol) fail($sformatf("frequency %0.4f Hz, grid %0.4f Hz", f, g_f));
    end
  endtask
  task cause(input int mask);
    begin
      until_state(FAULT, 3000000, "no fault");
      if (mf != mask) fail($sformatf("causes %b, expected %b", mf, 9'(mask)));
      ticks(3);
      if ({ah, al, bh, bl} !== 4'b0) fail("switches on after a fault");
    end
  endtask
  task again;                                     // clear, start, wait for full current
    begin
      set(0, 3); until_state(RUN, 6000000, "does not start"); periods(2);
    end
  endtask
  task power;                                     // with the plant
    begin
      plant = 1; g_th = 2.0; usual(200, 4); half_taken; set(0, 1);
      until_state(RUN, 6000000, "does not start");
      periods(5); frequency(0.02); current(20.0, 0.0, 0.05);
      set(10, 32000); set(11, 48000); periods(4); current(10.0, 15.0, 0.05);
      set(10, 48000); set(11, -32000); g_f = 51.0; periods(5); frequency(0.02); current(15.0, -10.0, 0.05);
      h5 = 0.03; g_amp = 340.0; periods(5); current(15.0, -10.0, 0.05); h5 = 0.0;
      set(0, 0); until_state(IDLE, 3000000, "does not stop");
      if (il > 1.5 || il < -1.5) fail("current at the end of the ramp"); 
      g_f = 50.0; g_amp = 325.0; set(10, 64000); set(11, 0); set(20, 200); periods(3);
      set(0, 1); until_state(RUN, 6000000, "does not start"); periods(2);
      g_amp = 250.0; cause(9'h020); g_amp = 325.0; periods(3);              // the grid sags
      again; g_amp = 400.0; vlink = 440.0; cause(9'h040); g_amp = 325.0; vlink = 400.0; periods(3);
      again; g_f = 53.5; until_state(FAULT, 3000000, "no fault"); if (!(mf[7] || mf[8])) fail("cause of a wrong frequency"); g_f = 50.0; periods(5);
      again; g_th = g_th + 1.0; until_state(FAULT, 3000000, "no fault after a phase jump"); periods(5);
      again; vlink = 340.0; cause(9'h008); vlink = 400.0; periods(1);
      again; vlink = 460.0; cause(9'h004); vlink = 400.0; periods(1);
      again; il = il < 0 ? il - 40.0 : il + 40.0; cause(9'h002); periods(1);
      again; trip_n <= 1'b0; ticks(1); trip_n <= 1'b1; cause(9'h001);
      ticks(4000);
    end
  endtask
  task power_short;                               // the first part of power: start, full current, a sag
    begin
      plant = 1; g_th = 2.0; usual(200, 4); half_taken; set(0, 1);
      until_state(RUN, 6000000, "does not start");
      periods(5); frequency(0.02); current(20.0, 0.0, 0.05);
      g_amp = 250.0; cause(9'h020);
      ticks(4000);
    end
  endtask
  // ---- invented samples: any register values, any timing
  int b_h, b_d;
  task registers(input int wild);
    begin
      b_h = 64 + rnd(rnd(3) == 0 ? 400 : 40);
      set(1, b_h); set(2, rnd(3) == 0 ? rnd(4) : rnd(40));
      if (wild) begin
        set(4, 0); set(3, 1 << (10 + rnd(15))); set(4, rnd(1 << 10));
        if (rnd(2)) begin set(4, 0); set(3, 21000000 + rnd(1000)); set(4, rnd(21000000)); end
        for (int a = 5; a <= 9; a++) set(a, rnd(4) == 0 ? 131071 : rnd(1 << (1 + rnd(17))));
        set(10, $random(seed)); set(11, $random(seed));
      end else begin
        b_d = $rtoi(x_w / PI2 * 4294967296.0);
        set(4, 0); set(3, b_d); set(4, b_d < 5000000 ? b_d : 5000000); set(5, 46341); set(6, 131071); set(7, 131071); set(8, rnd(20000)); set(9, rnd(20000));
        set(10, rnd(100000) - 50000); set(11, rnd(100000) - 50000);
      end
      set(12, 1 << rnd(16)); if (rnd(4) == 0) set(12, 65535);
      set(13, 131071 - (rnd(3) == 0 ? rnd(100000) : 0)); set(14, 262143 - (rnd(3) == 0 ? rnd(200000) : 0)); set(15, rnd(3) == 0 ? rnd(80000) : 0);
      set(16, rnd(3) == 0 ? rnd(60000) : 0); set(17, 131071 - (rnd(3) == 0 ? rnd(60000) : 0)); set(18, 131071 - (rnd(3) == 0 ? 60000 + rnd(65000) : 0));
      set(19, rnd(3) == 0 ? 100000 + rnd(3000000) : 33554431); set(20, 1 + rnd(6)); set(21, 1 + rnd(5)); set(22, rnd(3) == 0 ? 0 : rnd(40));
    end
  endtask
  task free_run(input int steps);
    int n;
    begin
      n = 0;
      while (n < steps) begin
        @(posedge clk);
        if (step_done) n++;
        if (now % 97 == 0) begin
          case (rnd(40))
            0: begin set(0, rnd(2)); end
            1: if (rnd(4) == 0) begin trip_n <= 1'b0; ticks(1 + rnd(3)); trip_n <= 1'b1; end
            2: set(10, $random(seed));
            3: set(11, $random(seed));
            4: set(22, rnd(40));
            5: x_amp = 1000 + rnd(7000);                          // the grid changes
            6: x_w = 0.005 + rnd(100) / 2000.0;
            7: x_th = x_th + rnd(6);
            default: if (state == 2'(FAULT) && rnd(4) == 0) set(0, 2 + rnd(4) / 1 % 2);
          endcase
        end
      end
    end
  endtask
  task wild(input int runs, input int steps, input int long_h);       // long_h: carrier length, 0: short ones
    for (int r = 0; r < runs; r++) begin
      if (rnd(3) == 0) reset;
      x_w = 0.005 + rnd(100) / 2000.0; x_amp = 1000 + rnd(7000); x_i = rnd(8000) - 4000;
      src = rnd(5) == 0 ? 3 : rnd(3) == 0 ? 2 : 1;
      delay = rnd(4) == 0 ? -120 : rnd(3) == 0 ? rnd(40) : 1; drop = rnd(4) == 0 ? 5 : 0;
      // back to IDLE: by a trip, or by a quick ramp
      set(12, 65535);
      if (long_h != 0 || rnd(2) == 0) begin trip_n <= 1'b0; ticks(1); trip_n <= 1'b1; ticks(4); end
      while (state !== 2'(IDLE)) begin set(0, 2); ticks(50); end
      registers(src != 1 || rnd(3) == 0);
      if (long_h != 0) set(1, long_h);
      half_taken;
      set(0, 3);
      free_run(steps);
    end
  endtask
  // the loop locks, then the grid changes: each cause that needs several bad steps. Current and dc link reach their limits and stay legal.
  task limits(input int n);
    for (int k = 0; k < n; k++) begin
      reset;
      src = 1; delay = 1; drop = 0; stray = 0; dc_noise = 9; x_amp = 5000; x_w = 0.03; x_th = 0; x_i = k % 2 ? 3000 : -3000;
      set(1, 64 + k); half_taken;
      set(2, 3); set(3, 20507413); set(4, 5000000); set(5, 46341); set(6, 131071); set(7, 40000); set(8, 5000); set(9, 5000);
      set(10, 30000); set(11, -20000); set(12, 60000); set(13, 3020*16); set(14, 4008*16); set(15, 4000*16);
      set(16, k % 5 == 4 ? 0 : 50000); set(17, 100000); set(18, k % 5 == 4 ? 20000 : 131071); set(19, k % 5 == 2 || k % 5 == 3 ? 1000000 : 33554431);
      set(20, 150); set(21, 1 + k % 7); set(22, 5); set(0, 1);
      until_state(RUN, 60000, "no lock"); ticks(5000);
      if (state !== 2'(RUN)) fail("fault although all is in range");
      case (k % 5)
        0: x_amp = 2500;
        1: x_amp = 7500;
        2: x_w = 0.036;
        3: x_w = 0.024;
        4: x_th = x_th + 1.0;
      endcase
      until_state(FAULT, 60000, "no fault");
      if (mf[8:5] != (k % 5 == 0 ? 4'd1 : k % 5 == 1 ? 4'd2 : k % 5 == 4 ? 4'd8 : 4'd4)) fail($sformatf("causes %b after change %0d", mf, k % 5));
      dc_noise = 3000; stray = 1;
    end
  endtask
  task edges;                                     // every value equal to its limit: good, no fault
    begin
      reset;
      src = 4; delay = 1; drop = 0; stray = 0;
      set(1, 64); half_taken;
      set(3, 20000000); set(4, 5000000); set(5, 46341); set(6, 60000); set(7, 40000); set(8, 5000); set(9, 5000);
      set(14, 80000); set(15, 80000); set(20, 3); set(21, 1); set(0, 1);
      until_state(RUN, 2000, "values at their limits are not good"); ticks(3000);
      if (state !== 2'(RUN)) fail("fault with values at their limits");
      stray = 1;
    end
  endtask
  // fixed samples and exact cases: a value one unit beyond its limit, |u| = vdc, the largest reference, HALF written outside IDLE,
  // a cause in the clock of a clear, the recorder flag over a reset
  task steady(input int sv0, input int si0, input int sdc0);      // reset, all limits wide, RUN
    begin
      reset;
      src = 8; f_v = sv0; f_i = si0; f_dc = sdc0; delay = 1; drop = 0; stray = 0;
      set(1, 64); half_taken;
      set(2, 3); set(3, 41000000); set(4, 0); set(5, 46341); set(12, 65535); set(13, 131071); set(14, 262143);
      set(17, 131071); set(18, 131071); set(19, 33554431); set(20, 1); set(21, 255); set(0, 1);
      until_state(RUN, 60000, "does not start");
    end
  endtask
  task beyond(input int addr, input int good, input int bad_one, input int mask);
    begin
      set(addr, good); ticks(300);
      if (state !== 2'(RUN)) fail("fault with a value at its limit");
      set(addr, bad_one); cause(mask); ticks(200);
    end
  endtask
  task corners;
    begin
      steady(3000, 1000, 5000);  beyond(14, 80000, 79999, 9'h004);
      steady(3000, 1000, 5000);  beyond(15, 80000, 80001, 9'h008);
      steady(3000, 1000, 5000);  beyond(13, 16000, 15999, 9'h002);
      steady(3000, -1000, 5000); beyond(13, 16000, 15999, 9'h002);
      // KP = KR = 0: u is the grid voltage
      steady(5000, 0, 5000);  ticks(2000); if (!mclip) fail("u = vdc is not clipped");
      steady(-5000, 0, 5000); ticks(2000); if (!mclip) fail("u = -vdc is not clipped");
      steady(4999, 0, 5000);  ticks(2000); if (mclip) fail("u below vdc is clipped");
      steady(0, 0, 16383); set(8, 4096); set(10, 131071); set(11, 131071); ticks(64*900);
      if (state !== 2'(RUN) || idr != 131071*256 || iqr != 131071*256) fail("the largest reference was not reached");
      steady(3000, 0, 5000); set(1, 100); ticks(1000);
      if (h != 64) fail("HALF changed outside IDLE");
      reset; ticks(12000);                         // HALF is 2500 again and stays
      for (int d = 0; d < 6; d++) begin
        steady(3000, 0, 5000); set(14, 79999); cause(9'h004);
        @(posedge clk); while (step_done !== 1'b1) @(posedge clk);
        trip_n <= 1'b0; ticks(1); trip_n <= 1'b1; ticks(d); set(0, 2);
        ticks(200);
      end
      if (n_both == 0) fail("no cause in the clock of a clear");
      steady(3000, 0, 5000); set(14, 79999); cause(9'h004); ticks(500);
      if (!mstop) fail("the recorder did not stop");
      scan = 0; rd_addr <= 13'd7; ticks(5); reset; ticks(5); scan = 1;
      stray = 1;
    end
  endtask
  // the answer comes later by a clock each time, so that the step ends before, at and after the end of the half period: in RUN, then in
  // IDLE with a new HALF waiting for a carrier end at which no step is under way (with one delay in this range there is none)
  task late_answers;
    int took;
    begin
    took = 0;
    for (int d = 20; d < 70; d++) begin
      steady(3000, 0, 5000); delay = d; ticks(64*7 + d % 5);
      set(0, 2); ticks(5); set(1, 64 + 2*(d % 9)); ticks(700);
      if (h == 64 + 2*(d % 9)) took++;
      delay = 1; stray = 1;
    end
    if (took < 45) fail("HALF was not taken between two steps");
    end
  endtask
  // enable cleared in RUN: both current references go to 0 in steps, then IDLE
  task ramp_down;
    begin
      steady(3000, 0, 5000); set(12, 4096); set(10, 1000); set(11, -2000); ticks(64*200);
      if (idr != 1000*256 || iqr != -2000*256) fail("references not reached");
      set(0, 0); ticks(64*90);
      if (state !== 2'(RUN) || idr != 0 || iqr >= 0 || iqr <= -2000*256) fail("not ramping down");
      until_state(IDLE, 64*200, "does not stop");
      stray = 1;
    end
  endtask
  // a grid frequency far outside DNOM +-DLIM: the phases slip, the integrator of the loop filter goes from one limit to the other and back
  task slip;
    begin
      reset;
      src = 1; delay = 1; drop = 0; stray = 0; x_amp = 5000; x_w = 0.036; x_th = 0; x_i = 0;
      set(1, 64); half_taken;
      set(3, 20507413); set(4, 200000); set(5, 46341); set(6, 1000); set(7, 131071);
      // the integrator is outside FWIN nearly all the time, below it as well as above: no 50 good steps in a row, so no RUN
      set(14, 262143); set(17, 131071); set(18, 131071); set(19, 100000); set(20, 50); set(21, 255); set(0, 1);
      wi_end[0] = 0; wi_end[1] = 0;
      ticks(64*2500);                              // more than two slips of 1047 steps
      if (wi_end[0] < 100 || wi_end[1] < 100) fail("the loop integrator did not stay at both limits");
      if (state !== 2'(SYNC)) fail("not waiting for the grid");
      x_w = 0.03; stray = 1;
    end
  endtask
  // a run ends in the middle of a count of bad steps; the next run counts from the start
  task bad_steps;
    begin
      steady(3000, 0, 5000); set(21, 20); ticks(64*10);
      set(16, 131071); ticks(64*12);               // vd below VMIN
      if (state !== 2'(RUN)) fail("fault before NBAD bad steps");
      set(16, 0); trip_n <= 1'b0; ticks(1); trip_n <= 1'b1; cause(9'h001);
      set(0, 3); until_state(RUN, 60000, "does not start");
      set(16, 131071); ticks(64*15);
      if (state !== 2'(RUN)) fail("bad steps of the last run counted");
      cause(9'h020); stray = 1;
    end
  endtask
  // the 32-bit states of both filters reach their limits on either side; the dc link is so high that u is never clipped
  task hard;
    begin
      delay = 1; drop = 0; stray = 0;
      for (int k = 6; k <= 7; k++) begin
        reset;
        src = k;
        set(1, 64); half_taken;
        set(3, 41000000); set(4, 0); set(5, k == 7 ? 20000 : 131071); set(9, k == 7 ? 4096 : 131071);
        set(13, 131071); set(14, 262143); set(17, 131071); set(18, 131071); set(19, 33554431); set(20, 1); set(21, 255); set(0, 1);
        until_state(RUN, 60000, "does not start");
        ticks(64*600);
        // one filter state is full now; when the samples change their sign it drains and drives the other one to its end
        if (k == 6) begin src = 5; ticks(64*600); src = 6; ticks(64*600); end
        else ticks(64*2400);
        if (state !== 2'(RUN)) fail("fault with the converter at its end");
      end
      stray = 1;
      for (int j = 0; j < 8; j++) if (at_end[j] == 0) fail($sformatf("state limit %0d not reached", j));
    end
  endtask
  task resets(input int n);                       // one clock each, at every offset, a write and an answer offered in the same clock
    for (int d = 1; d <= n; d++) begin
      if (d == 1) reset;
      src = 1; delay = 1; drop = 0; x_w = 0.02; x_amp = 5000; x_i = 0;
      set(1, 64); set(2, 3); set(3, 13671339); set(4, 5000000); set(5, 46341); set(6, 60000); set(7, 40000); set(8, 9000); set(9, 9000);
      set(10, 50000); set(12, 60000); set(13, 131071); set(14, 262143); set(17, 131071); set(18, 131071); set(19, 33554431); set(20, 1); set(21, 200);
      set(22, d % 7); half_taken; set(0, 1);
      ticks(700 + d);
      if (d % 3 == 0) begin trip_n <= 1'b0; ticks(1 + d % 4); trip_n <= 1'b1; end
      rst <= 1'b1; cfg_valid <= 1'b1; cfg_addr <= 5'(d % 23); cfg_data <= 26'h3ffffff;
      @(posedge clk);
      rst <= 1'b0; cfg_valid <= 1'b0;
      ticks(3);
    end
  endtask
  task summary;
    begin
      $display("%m: %0d clocks, %0d steps, %0d resets, %0d late, %0d asked again, %0d clipped, %0d writes waited, %0d recorder words read, %0d stops of it, %0d ramps down, %0d errors",
               now, n_steps, n_rst, n_late, n_again, n_clip, n_wr_wait, n_rec, n_stop, n_ramp_down, errors);
      $display("%m: states entered %0d %0d %0d %0d, causes %0d %0d %0d %0d %0d %0d %0d %0d %0d", seen_mode[0], seen_mode[1], seen_mode[2], seen_mode[3],
               seen_cause[0], seen_cause[1], seen_cause[2], seen_cause[3], seen_cause[4], seen_cause[5], seen_cause[6], seen_cause[7], seen_cause[8]);
    end
  endtask
  task all_seen(input int least);
    begin
      for (int j = 0; j < 9; j++) if (seen_cause[j] < least) fail($sformatf("cause %0d occurred %0d times", j, seen_cause[j]));
      if (n_late == 0 || n_again == 0 || n_clip == 0 || n_wr_wait == 0 || n_stop == 0 || n_ramp_down == 0 || n_rec == 0) fail("a case never occurred");
    end
  endtask
endmodule

module tb_grid_inverter;
  gi_env p ();                                    // with the plant
  gi_env r ();                                    // invented samples
  initial begin
    r.on = 1; r.ticks(3); r.reset;
`ifdef GRID_INVERTER_EXTENDED
    r.corners; r.limits(35); r.edges; r.wild(80, 150, 0); r.resets(200); r.wild(120, 150, 0); r.wild(4, 40, 2500); r.wild(3, 40, 4095); r.hard; r.all_seen(5); r.summary; r.on = 0;
    p.on = 1; p.reset; p.power; p.summary;
`else
    r.corners; r.limits(5); r.edges; r.wild(16, 150, 0); r.resets(40); r.wild(1, 40, 2500); r.wild(1, 40, 4095); r.late_answers; r.ramp_down; r.bad_steps; r.slip; r.hard; r.all_seen(1); r.summary; r.on = 0;
    p.on = 1; p.reset; p.power_short; p.summary;
`endif
    if (p.errors + r.errors == 0) $display("PASS"); else $display("FAIL %0d errors", p.errors + r.errors);
    $finish;
  end
  initial begin #2000000000; $display("FAIL timeout"); $finish; end
endmodule
