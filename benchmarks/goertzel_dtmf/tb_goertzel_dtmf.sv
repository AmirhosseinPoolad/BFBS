// Self-checking testbench for goertzel_dtmf.
//  - Every power of every block is compared with a direct Fourier sum over the block in real arithmetic
//    (no recursion), taken at the frequency that 2 cos() with 16 fraction bits stands for. The amplitude may
//    be off by 0.7 (full scale 5.4e5), which is what cutting the states leaves; the energy is compared exactly.
//    The decision (hit and digit) and the events are then predicted exactly from the checked powers.
//  - Dialled digit strings on all channels: the digits that come out are compared with the dialled ones,
//    without the model above. Levels, twist, frequency errors, noise and tone lengths are random.
//  - Blocks close to each limit of the decision, on both sides; the bench counts them.
//  - Other limits up to the ends of their ranges, in three small instances.
//  - Largest filter states, powers and energy, long digits up to the end of the block counter (which is
//    preset), random bytes, random patterns of digits and silence.
//  - Clocks per sample, clocks of the clearing, events held back and unchanged under stalls.
//  - One-clock resets at every clock of the last sample of a block, each followed by a checked digit.
// The ordinary run holds every item above. Define GOERTZEL_DTMF_EXTENDED for more blocks near the limits, more patterns, longer dialled
// strings and all 56 reset offsets at four channels too.
`timescale 1ns/1ns

module dtmf_harness #(parameter int NCH = 4, LEVEL = 1233, REL = 48, TW_HI = 64, TW_LO = 256, FRAC = 36) ();
  localparam int  CW = $clog2(NCH), N = 102;
  localparam real PI = 3.14159265358979323846;

  logic clk = 0, run = 0, rst = 0;
  always #5 if (run) clk = ~clk;
  logic          in_valid = 0, in_ready, out_valid, out_ready = 1, out_end;
  logic [CW-1:0] in_ch = 0, out_ch;
  logic [7:0]    in_data = 0;
  logic [3:0]    out_digit;
  logic [9:0]    out_blocks;
  goertzel_dtmf #(.NCH(NCH), .LEVEL(LEVEL), .REL(REL), .TW_HI(TW_HI), .TW_LO(TW_LO), .FRAC(FRAC)) dut (.*);

  integer errors = 0, seed = 11, stall = 0;      // stall: percent of clocks without out_ready, 100: never
  integer n_smp = 0, n_blk = 0, n_hit = 0, n_ev = 0, n_wait = 0, n_rst = 0, n_top = 0;
  integer near_lo [0:6], near_hi [0:6], n_eq [0:6];
  real    worst = 0.0;
  task fail(input [8*32-1:0] what, input integer got, input integer exp);
    begin
      errors = errors + 1;
      if (errors <= 20) $display("ERROR %m %0t: %0s got %0d expected %0d", $time, what, got, exp);
      if (errors == 200) begin $display("FAIL too many errors"); $finish; end
    end
  endtask
  function automatic integer rnd(input integer n);
    rnd = $unsigned($random(seed)) % n;
  endfunction
  function automatic real unif(input real a, input real b);
    unif = a + (b - a) * (rnd(1000000) / 1000000.0);
  endfunction

  // ---------------------------------------------------------------- G.711 and tone generation
  real wq;                                       // angle per sample of a filter
  real freq [0:7], cs [0:7][0:N-1], sn [0:7][0:N-1];
  initial begin
    freq[0] = 697;  freq[1] = 770;  freq[2] = 852;  freq[3] = 941;
    freq[4] = 1209; freq[5] = 1336; freq[6] = 1477; freq[7] = 1633;
    for (int k = 0; k < 8; k++) begin
      wq = $acos($floor(2.0*$cos(2.0*PI*freq[k]/8000.0)*65536.0 + 0.5) / 131072.0);
      for (int n = 0; n < N; n++) begin cs[k][n] = $cos(wq*n); sn[k][n] = $sin(wq*n); end
    end
    for (int i = 0; i < 7; i++) begin near_lo[i] = 0; near_hi[i] = 0; n_eq[i] = 0; end
  end
  // G.711 decoder: segment s has 16 values from 33 * 2^s - 33 in steps of 2^(s+1)
  function automatic integer linear(input [7:0] d);
    integer s, v;
    s = 7 - d[6:4];
    v = 33 * (1 << s) - 33 + (15 - d[3:0]) * (2 << s);
    linear = d[7] ? v : -v;
  endfunction
  function automatic [7:0] mulaw(input real v);  // cells of a segment start half a step below the value
    real    a;
    integer g, m;
    begin
      a = (v < 0.0) ? 33.0 - v : 33.0 + v; g = 0;
      while (g < 7 && a >= (64 << g)) g = g + 1;
      m = $rtoi((a - (32 << g)) / (2 << g));
      if (m > 15) m = 15;
      mulaw = {!(v < 0.0), 3'(7 - g), 4'(15 - m)};
    end
  endfunction
  function automatic real level(input real db);  // amplitude of a tone, dBm0
    level = 8031.0 * $pow(10.0, (db - 3.17) / 20.0);
  endfunction
  integer key_of [0:15];                         // {row, column} -> digit code
  initial begin
    key_of[0]  = 1;  key_of[1]  = 2; key_of[2]  = 3;  key_of[3]  = 12;
    key_of[4]  = 4;  key_of[5]  = 5; key_of[6]  = 6;  key_of[7]  = 13;
    key_of[8]  = 7;  key_of[9]  = 8; key_of[10] = 9;  key_of[11] = 14;
    key_of[12] = 10; key_of[13] = 0; key_of[14] = 11; key_of[15] = 15;
  end

  // ---------------------------------------------------------------- model
  integer smp [0:NCH*N-1];
  integer cnt [0:NCH-1], act [0:NCH-1], dig [0:NCH-1], ph [0:NCH-1], pd [0:NCH-1], blk [0:NCH-1];
  real    pw [0:7];                              // exact powers in units of 2^16
  longint en;
  integer q [0:7], np = 8, mch = 0, m_hit = 0, m_dig = 0, m_nev = 0;
  logic [CW+14:0] evq [0:1023];                  // expected events {ch, end, digit, blocks}
  integer ew = 0, er = 0;
  task model_reset;
    begin
      for (int i = 0; i < NCH; i++) begin cnt[i] = 0; act[i] = 0; dig[i] = 0; ph[i] = 0; pd[i] = 0; blk[i] = 0; end
      np = 8; ew = 0; er = 0; w = 0; m_nev = 0;
    end
  endtask
  task fourier(input integer c);                 // powers and energy of the block of channel c
    real a, b;
    begin
      en = 0;
      for (int n = 0; n < N; n++) en = en + smp[c*N + n] * smp[c*N + n];
      for (int k = 0; k < 8; k++) begin
        a = 0.0; b = 0.0;
        for (int n = 0; n < N; n++) begin a = a + smp[c*N + n] * cs[k][n]; b = b + smp[c*N + n] * sn[k][n]; end
        pw[k] = (a*a + b*b) / 65536.0;
      end
    end
  endtask
  task push(input integer e, d, n);
    begin evq[ew % 1024] = {CW'(mch), 1'(e), 4'(d), 10'(n)}; ew = ew + 1; m_nev = m_nev + 1; end
  endtask
  task decide;                                   // rules of the header, on the powers of the design
    longint l, h, l2, h2, e9;
    integer r, c, was, now;
    longint a [0:6], b [0:6];                    // a >= b is wanted
    begin
      r = 0; c = 4;
      for (int k = 1; k < 4; k++) begin if (q[k] > q[r]) r = k; if (q[4+k] > q[c]) c = 4 + k; end
      l = q[r]; h = q[c]; l2 = 0; h2 = 0;
      for (int k = 0; k < 4; k++) begin if (k != r && q[k] > l2) l2 = q[k]; if (4+k != c && q[4+k] > h2) h2 = q[4+k]; end
      e9 = en / 512;
      a[0] = l;     b[0] = LEVEL;   a[1] = h;      b[1] = LEVEL;
      a[2] = 16*l;  b[2] = REL*l2;  a[3] = 16*h;   b[3] = REL*h2;
      a[4] = TW_HI*l; b[4] = 16*h;  a[5] = TW_LO*h; b[5] = 16*l;
      a[6] = 128*(l + h); b[6] = FRAC*e9;
      m_hit = 1;
      for (int i = 0; i < 7; i++) if (a[i] < b[i]) m_hit = 0;
      for (int i = 0; i < 7; i++) begin          // decided by limit i alone, within 1 %
        was = 1;
        for (int j = 0; j < 7; j++) if (j != i && a[j] < b[j]) was = 0;
        if (was == 1 && a[i] >= b[i] && a[i]*100 < b[i]*101) near_hi[i] = near_hi[i] + 1;
        if (was == 1 && a[i] < b[i] && a[i]*101 > b[i]*100) near_lo[i] = near_lo[i] + 1;
        if (was == 1 && a[i] == b[i] && b[i] != 0) n_eq[i] = n_eq[i] + 1;
      end
      m_dig = key_of[4*r + c - 4];
      n_hit = n_hit + m_hit;
      m_nev = 0;
      now = (m_hit == 1 && m_dig == dig[mch]) ? 1 : 0;
      was = (ph[mch] == 1 && pd[mch] == dig[mch]) ? 1 : 0;
      if (act[mch] == 1) begin
        if (now == 1) blk[mch] = blk[mch] + (was ? 1 : 2);
        else if (was == 0) begin push(1, dig[mch], (blk[mch] > 1023) ? 1023 : blk[mch]); act[mch] = 0; end
      end
      if (act[mch] == 0 && m_hit == 1 && ph[mch] == 1 && pd[mch] == m_dig) begin
        push(0, m_dig, 2); act[mch] = 1; dig[mch] = m_dig; blk[mch] = 2;
      end
      ph[mch] = m_hit; pd[mch] = m_dig;
    end
  endtask

  // ---------------------------------------------------------------- monitor
  integer w = 0, g, since = 0;
  logic   isend = 0, blocked = 0, held = 0, seen = 0;
  logic [CW+14:0] was_ev;
  integer log_n [0:NCH-1], log_d [0:NCH*64-1], log_b [0:NCH*64-1], log_e [0:NCH-1];  // digits per channel
  real    d;
  always @(posedge clk) begin
    since <= rst ? 0 : since + 1;
    out_ready <= (stall == 100) ? 1'b0 : rnd(100) >= stall;
    if (rst) begin model_reset; held <= 0; seen <= 1; end
    else if (seen) begin
      if (in_ready !== (since >= NCH) && since <= NCH) fail("in_ready in the clearing", in_ready, since);
      // clocks of a sample
      if (w > 0) begin
        if (out_valid && !out_ready) blocked = 1;
        if (in_ready === 1'b1) begin
          if (!(blocked && isend && m_nev > 0) && w != (isend ? 46 : 13)) fail("clocks of a sample", w, isend ? 46 : 13);
          if (w > 46) n_wait = n_wait + 1;
          if (np != 8) fail("powers of the block", np, 8);
          w = 0;
        end else w = w + 1;
      end
      // powers, decision
      if (dut.state === 3'd3 && dut.t >= 5'd8 && !dut.t[0]) begin
        if (np >= 8) fail("power without a block", np, 0);
        else begin
          q[np] = dut.p;
          // difference in amplitude: |sqrt(p) - sqrt(pw)| * 256, p is rounded down
          d = (q[np] + 0.5 > pw[np]) ? q[np] - pw[np] : pw[np] - q[np] - 1.0;
          if (^dut.p === 1'bx) fail("power unknown", np, 0);
          if (d > 0.0) begin
            d = d * 65536.0 / (256.0 * ($sqrt(pw[np]) + $sqrt(q[np] + 1.0)));
            if (d > worst) worst = d;
            if (d > 0.7) fail("power", q[np], $rtoi(pw[np]));
          end
          if (q[np] >= (1 << 22)) n_top = n_top + 1;
          np = np + 1;
          if (np == 8) begin
            if (longint'(dut.energy) !== en) fail("energy", int'(dut.energy), int'(en));
            decide;
          end
        end
      end
      if (dut.state === 3'd7) begin
        if (dut.hit !== 1'(m_hit)) fail("hit", dut.hit, m_hit);
        if (m_hit == 1 && dut.digit !== 4'(m_dig)) fail("digit", dut.digit, m_dig);
      end
      // events
      if (held && (out_valid !== 1'b1 || {out_ch, out_end, out_digit, out_blocks} !== was_ev)) fail("stalled event changed", out_digit, 0);
      held   <= out_valid && !out_ready;
      was_ev <= {out_ch, out_end, out_digit, out_blocks};
      if (out_valid !== 1'b0 && out_ready) begin
        n_ev = n_ev + 1;
        if (er == ew) fail("event not expected", out_digit, 0);
        else begin
          if ({out_ch, out_end, out_digit, out_blocks} !== evq[er % 1024])
            fail("event {ch,end,digit,blocks}", {out_ch, out_end, out_digit, out_blocks}, evq[er % 1024]);
          er = er + 1;
        end
        if (^out_ch !== 1'bx) begin
          g = out_ch;
          if (out_end) begin log_b[g*64 + log_e[g] % 64] = out_blocks; log_e[g] = log_e[g] + 1; end
          else begin log_d[g*64 + log_n[g] % 64] = out_digit; log_n[g] = log_n[g] + 1; end
        end
      end
      // accepted sample
      if (in_valid && in_ready) begin
        n_smp = n_smp + 1;
        w = 1; blocked = out_valid && !out_ready;
        g = in_ch;
        smp[g*N + cnt[g]] = linear(in_data);
        cnt[g] = cnt[g] + 1;
        isend = cnt[g] == N;
        if (isend) begin
          cnt[g] = 0; mch = g; np = 0; n_blk = n_blk + 1;
          fourier(g);
        end
      end
    end
  end

  // ---------------------------------------------------------------- driver
  integer gap = 0;
  task send(input integer c, input [7:0] v);
    begin
      if (gap > 0 && rnd(100) < gap) repeat (1 + rnd(20)) @(posedge clk);
      in_valid <= 1; in_ch <= CW'(c); in_data <= v;
      @(posedge clk);
      while (in_ready !== 1'b1) begin
        g_wait = g_wait + 1;
        if (g_wait > 20000) begin fail("in_ready stays low", 0, 1); $display("FAIL"); $finish; end
        @(posedge clk);
      end
      g_wait = 0;
      in_valid <= 0;
    end
  endtask
  integer g_wait = 0;
  task drain;                                    // everything sent has been processed, no event is left
    begin
      stall = 0;
      repeat (100) @(posedge clk);
      if (er != ew) fail("events missing", er, ew);
      if (out_valid !== 1'b0) fail("event left", 1, 0);
    end
  endtask
  task reset;
    begin
      rst <= 1; in_valid <= 0;
      @(posedge clk);
      rst <= 0; n_rst = n_rst + 1;
    end
  endtask

  // one block: two tones (rows and columns 0..3, amplitudes, relative frequency errors) and noise
  logic [7:0] wave [0:N-1];
  task tones(input integer r, c, input real al, ah, ol, oh, noise);
    real p1, p2;
    begin
      p1 = unif(0.0, 1.0); p2 = unif(0.0, 1.0);
      for (int n = 0; n < N; n++)
        wave[n] = mulaw(al * $sin(2.0*PI*(freq[r]*(1.0+ol)*n/8000.0 + p1)) + ah * $sin(2.0*PI*(freq[4+c]*(1.0+oh)*n/8000.0 + p2))
                        + unif(-noise, noise));
    end
  endtask
  task send_block(input integer c);
    for (int n = 0; n < N; n++) send(c, wave[n]);
  endtask
  task digit_block(input integer c, key);        // {row, column}, 16: silence
    begin
      if (key == 16) for (int n = 0; n < N; n++) wave[n] = (rnd(2) == 1) ? 8'hFF : 8'h7F;
      else tones(key / 4, key % 4, level(-10.0), level(-10.0), 0.0, 0.0, 0.0);
      send_block(c);
    end
  endtask

  // ---------------------------------------------------------------- blocks near limit i, ratio within +-win
  // Tones, phases and noise are drawn; then one quantity (level, a third tone in one group, twist or noise) is
  // bisected until the ratio of limit i comes close to a target around 1.
  real    k_pw [0:7], nz [0:N-1];
  integer k_smp [0:N-1];
  longint k_en;
  task near(input integer i, input real win);
    real    l, h, l2, h2, m, al, ah, no, a3, p1, p2, p3, base, vlo, vhi, v, target;
    integer r, c, f3, tries, ok;
    begin
      // the powers and the store of the block still in work are kept aside during the search
      for (int k = 0; k < 8; k++) k_pw[k] = pw[k];
      for (int n = 0; n < N; n++) k_smp[n] = smp[n];
      k_en = en;
      ok = 0; tries = 0;
      while (ok == 0 && tries < 600) begin
        if (tries % 12 == 0) begin
          r = rnd(4); c = rnd(4); p1 = unif(0.0, 1.0); p2 = unif(0.0, 1.0); p3 = unif(0.0, 1.0);
          f3 = (i == 2) ? (r + 1 + rnd(3)) % 4 : 4 + (c + 1 + rnd(3)) % 4;
          base = level(unif(-29.0, -26.0)); target = unif(1.0 - win, 1.0 + win);
          for (int n = 0; n < N; n++) nz[n] = unif(-1.0, 1.0);
          case (i)                               // the ratio falls from vlo to vhi
            0, 1:    begin vlo = level(-28.5); vhi = level(-31.5); end
            2, 3:    begin vlo = 0.4; vhi = 0.8; end
            4:       begin vlo = 1.5; vhi = 2.6; end
            5:       begin vlo = 3.0; vhi = 5.0; end
            default: begin vlo = 0.5; vhi = 3.5; end
          endcase
        end
        tries = tries + 1;
        v = 0.5 * (vlo + vhi);
        al = base; ah = base; no = 0.0; a3 = 0.0;
        case (i)
          0: begin al = v; ah = 1.5 * v; end
          1: begin ah = v; al = 1.5 * v; end
          2: begin a3 = al * v; ah = 1.5 * al; end
          3: begin a3 = ah * v; al = 1.5 * ah; end
          4: ah = al * v;
          5: al = ah * v;
          default: no = al * v;
        endcase
        for (int n = 0; n < N; n++) begin        // channel 0 is between two blocks: its store is free
          wave[n] = mulaw(al * $sin(2.0*PI*(freq[r]*n/8000.0 + p1)) + ah * $sin(2.0*PI*(freq[4+c]*n/8000.0 + p2))
                          + a3 * $sin(2.0*PI*(freq[f3]*n/8000.0 + p3)) + no * nz[n]);
          smp[n] = linear(wave[n]);
        end
        fourier(0);
        l = 0; h = 0; l2 = 0; h2 = 0;
        for (int k = 0; k < 4; k++) begin
          if (pw[k] > l) begin l2 = l; l = pw[k]; end else if (pw[k] > l2) l2 = pw[k];
          if (pw[4+k] > h) begin h2 = h; h = pw[4+k]; end else if (pw[4+k] > h2) h2 = pw[4+k];
        end
        case (i)
          0: m = l / 1233.0;
          1: m = h / 1233.0;
          2: m = l / (3.0 * l2);
          3: m = h / (3.0 * h2);
          4: m = 4.0 * l / h;
          5: m = 16.0 * h / l;
          default: m = 128.0 * (l + h) / (36.0 * en / 512.0);
        endcase
        if (m > target) vlo = v; else vhi = v;
        ok = (m > 1.0 - win && m < 1.0 + win && l > 1220.0 && h > 1220.0) ? 1 : 0;
      end
      if (ok == 0) fail("no block found near limit", i, 0);
      for (int k = 0; k < 8; k++) pw[k] = k_pw[k];
      for (int n = 0; n < N; n++) smp[n] = k_smp[n];
      en = k_en;
      send_block(0);
    end
  endtask

  // ---------------------------------------------------------------- dialled strings on all channels
  integer dn, st_left [0:NCH-1], st_key [0:NCH-1], st_i [0:NCH-1], st_len [0:NCH*64-1], want [0:NCH*64-1], st_t [0:NCH-1];
  real    a_l [0:NCH-1], a_h [0:NCH-1], f_l [0:NCH-1], f_h [0:NCH-1], p_l [0:NCH-1], p_h [0:NCH-1], a_n [0:NCH-1];
  task dial(input integer digits);
    integer c, left, k;
    real    tw, lv, v;
    begin
      for (int i = 0; i < NCH; i++) begin
        st_i[i] = 0; st_key[i] = 16; st_left[i] = 1 + rnd(400); st_t[i] = 0; log_n[i] = 0; log_e[i] = 0;
      end
      left = NCH;
      while (left > 0) begin
        c = rnd(NCH);                            // channels in random order
        if (st_i[c] < 2*digits + 1) begin
          if (st_key[c] == 16) v = unif(-6.0, 6.0);
          else v = a_l[c] * $sin(2.0*PI*(f_l[c]*st_t[c]/8000.0 + p_l[c])) + a_h[c] * $sin(2.0*PI*(f_h[c]*st_t[c]/8000.0 + p_h[c]))
                 + unif(-a_n[c], a_n[c]);
          send(c, mulaw(v));
          st_t[c] = st_t[c] + 1; st_left[c] = st_left[c] - 1;
          if (st_left[c] == 0) begin
            st_i[c] = st_i[c] + 1; st_t[c] = 0;
            st_left[c] = 320 + rnd(300);         // tones and pauses from 40 ms on
            if (st_i[c] == 2*digits + 1) left = left - 1;
            else if (st_i[c] % 2 == 1) begin
              k = (st_i[c] == 1) ? (c + digits) % 16 : rnd(16);
              st_key[c] = k; want[c*64 + st_i[c]/2] = key_of[k]; st_len[c*64 + st_i[c]/2] = st_left[c];
              tw = unif(-8.0, 4.0); lv = unif(-20.0, -4.0);        // high over low tone; the stronger one
              a_l[c] = level(tw > 0.0 ? lv - tw : lv); a_h[c] = level(tw > 0.0 ? lv : lv + tw);
              f_l[c] = freq[k / 4] * unif(0.985, 1.015); f_h[c] = freq[4 + k % 4] * unif(0.985, 1.015);
              p_l[c] = unif(0.0, 1.0); p_h[c] = unif(0.0, 1.0);
              a_n[c] = 0.1 * (tw > 0.0 ? a_l[c] : a_h[c]);
            end else st_key[c] = 16;
          end
        end
      end
      drain;
      for (int i = 0; i < NCH; i++) begin
        if (log_n[i] != digits) fail("digits received", log_n[i], digits);
        if (log_e[i] != digits) fail("digits ended", log_e[i], digits);
        for (int j = 0; j < digits; j++) begin
          if (log_d[i*64 + j] !== want[i*64 + j]) fail("dialled digit", log_d[i*64 + j], want[i*64 + j]);
          k = st_len[i*64 + j] / N;              // blocks inside the tone: k - 1 or k, one more at each end
          if (log_b[i*64 + j] < k - 1 || log_b[i*64 + j] > k + 2) fail("length of a digit", log_b[i*64 + j], k);
        end
        dn = dn + digits;
      end
    end
  endtask

  task start;
    begin
      run = 1; dn = 0;
      for (int i = 0; i < NCH; i++) begin log_n[i] = 0; log_e[i] = 0; end
      reset;
    end
  endtask

  // Decision limits, extreme signals, patterns. Uses channel 0 for whole blocks.
  task run_blocks(input integer nnear, npat);
    integer k, a, b, x;
    begin
      for (int i = 0; i < 7; i++) for (int j = 0; j < nnear; j++) near(i, (j % 2) ? 0.01 : 0.002);
      // largest state of each filter: the sign of its impulse response, both signs of the result
      for (int f = 0; f < 8; f++) for (int s = 0; s < 2; s++) begin
        for (int n = 0; n < N; n++) wave[n] = (($sin(2.0*PI*freq[f]*(N - n)/8000.0) > 0.0) == (s == 0)) ? 8'h80 : 8'h00;
        send_block(0);
      end
      // largest power of each filter: the sign of a tone, 16 phases; only the 941 Hz filter stays below 2^22
      for (int f = 0; f < 8; f++) for (int s = 0; s < 16; s++) begin
        for (int n = 0; n < N; n++) wave[n] = ($cos(2.0*PI*(freq[f]*n/8000.0 + s/32.0)) > 0.0) ? 8'h80 : 8'h00;
        send_block(0);
      end
      if (n_top < 7) fail("powers of 2^22 and more", n_top, 7);
      for (int j = 0; j < 60; j++) begin
        for (int n = 0; n < N; n++) wave[n] = rnd(256);
        send_block(0);
      end
      for (int j = 0; j < 40; j++) begin         // two tones at full scale of the code
        tones(rnd(4), rnd(4), 4015.0, 4015.0, unif(-0.03, 0.03), unif(-0.03, 0.03), 0.0); send_block(0);
      end
      // patterns of two digits and silence, all channels, with output stalls and input gaps
      a = 0; b = 5;
      for (int j = 0; j < npat; j++) begin
        stall = (j % 100 < 50) ? 0 : 95; gap = (j % 100 < 30) ? 2 : 0;
        if (j % 40 == 0) begin a = rnd(16); b = rnd(16); end
        x = rnd(10);
        digit_block(j / 50 % 2, (x < 5) ? a : (x < 8) ? b : 16);
      end
      gap = 0;
      drain;
    end
  endtask

  // An event is held back: input goes on until the next event is due, then waits
  task run_stall;
    begin
      reset;
      digit_block(0, 3); digit_block(0, 3);      // start, not taken
      stall = 100;
      repeat (3) @(posedge clk);
      digit_block(1, 9);                         // goes on: no event is due
      digit_block(0, 9);
      if (er != 0) fail("event taken in the stall", er, 0);
      digit_block(1, 9);                         // start on channel 1: finds the register occupied
      repeat (400) @(posedge clk);
      if (in_ready !== 1'b0) fail("input not stopped", in_ready, 0);
      stall = 0;
      digit_block(0, 9);                         // end and start on channel 0
      drain;
      if (er != 4) fail("events after the stall", er, 4);
    end
  endtask

  // The same with an end: due alone (next = 16) or together with the start of the next digit
  task run_stall_end(input integer next);
    begin
      reset;
      digit_block(1, 9); digit_block(1, 9);      // start on channel 1, taken
      digit_block(0, 3); digit_block(0, 3);      // start on channel 0, not taken
      stall = 100;
      repeat (3) @(posedge clk);
      digit_block(1, next);
      if (er != 1) fail("event taken in the stall", er, 1);
      digit_block(1, next);                      // the end finds the register occupied
      repeat (400) @(posedge clk);
      if (in_ready !== 1'b0) fail("input not stopped", in_ready, 0);
      drain;
      if (er != ((next == 16) ? 3 : 4)) fail("events after the stall", er, (next == 16) ? 3 : 4);
    end
  endtask

  // Blocks of two tones for instances with other limits; both outcomes have to occur often
  task run_limits(input integer blocks, input real lo, hi, noise);
    begin
      for (int j = 0; j < blocks; j++) begin
        if (j % 3 == 0) begin dn = rnd(16); end  // three blocks with the same digit
        tones(dn / 4, dn % 4, $exp(unif($ln(lo), $ln(hi))), $exp(unif($ln(lo), $ln(hi))), 0.0, 0.0, unif(0.0, noise));
        send_block(j / 3 % NCH);
      end
      dn = 0;
      drain;
      if (n_hit < blocks/8 || n_blk - n_hit < blocks/8) fail("blocks with a digit", n_hit, blocks/2);
    end
  endtask

  // Largest fraction limit: only blocks with an energy below 512 pass. Clipped tones have the largest products;
  // those a little above 2^32 are counted, their lower 32 bits alone would pass.
  task run_fraction(input integer blocks);
    integer above;
    begin
      above = 0;
      for (int j = 0; j < blocks; j++) begin
        if (j % 4 < 2) digit_block(0, 16);
        else begin tones(rnd(4), rnd(4), unif(4000.0, 16000.0), unif(4000.0, 16000.0), 0.0, 0.0, 0.0); send_block(0); end
        @(posedge clk);
        if (en/512*511 >= 64'h1_0000_0000 && en/512*511 < 64'h1_1000_0000) above = above + 1;
      end
      drain;
      if (above < blocks/40) fail("products above 2^32", above, blocks/40);
      if (n_hit != (blocks + 2) / 4 + (blocks + 3) / 4) fail("blocks with a digit", n_hit, blocks/2);
    end
  endtask

  // Long digits: with the digit running, the block counter is set in the design and in the model, then
  // follow some blocks, one missed block, three more and the end
  logic [59:0] word;
  task run_long(input integer from, clean);
    begin
      for (int j = 0; j < 3; j++) digit_block(0, 6);
      drain;
      if (act[0] != 1 || blk[0] != 3) fail("digit before the preset", blk[0], 3);
      word = dut.cram[0]; word[59:50] = 10'(from); dut.cram[0] = word; blk[0] = from;
      for (int j = 0; j < clean; j++) digit_block(0, 6);
      digit_block(0, 16);
      for (int j = 0; j < 3; j++) digit_block(0, 6);
      digit_block(0, 16); digit_block(0, 16);
      drain;
    end
  endtask

  // Reset d clocks after the last sample of a block in which one digit ends and another starts, while the
  // other channels are inside a block; then a digit on two channels from the first clock on
  task run_resets(input integer dmax);
    begin
      for (int d = 0; d < dmax; d++) begin
        digit_block(0, 1); digit_block(0, 1);
        for (int n = 0; n < 30; n++) send(NCH-1, 8'(rnd(256)));
        digit_block(0, 10);
        tones(2, 2, level(-10.0), level(-10.0), 0.0, 0.0, 0.0);
        for (int n = 0; n < N; n++) begin
          if (n == N-1) stall = (d % 3 == 0) ? 100 : 0;
          send(0, wave[n]);
        end
        repeat (d) @(posedge clk);
        reset;
        stall = 0;
        if (d % 4 == 3) begin repeat (d % NCH) @(posedge clk); reset; end   // again, during the clearing
        digit_block(0, 7);
        digit_block(NCH-1, 10); digit_block(NCH-1, 10);
        digit_block(0, 7);
        drain;
        if (act[0] != 1 || act[NCH-1] != 1) fail("digits after a reset", act[0] + act[NCH-1], 2);
      end
    end
  endtask

  task coverage(input integer least);
    for (int i = 0; i < 7; i++) if (near_lo[i] < least || near_hi[i] < least) fail("blocks near a limit", near_lo[i] + near_hi[i], 2*least);
  endtask

  task summary;
    begin
      repeat (5) @(posedge clk);
      run = 0;
      $display("%m: %0d samples, %0d blocks, %0d with a digit, %0d events, %0d digits dialled, %0d waits for the output, %0d resets, %0d powers from 2^22, amplitude error %0.3f, %0d errors",
               n_smp, n_blk, n_hit, n_ev, dn, n_wait, n_rst, n_top, worst, errors);
      $display("%m: blocks decided by one limit alone within 1 %%, below/above/equal: level %0d/%0d/%0d %0d/%0d/%0d, relative %0d/%0d/%0d %0d/%0d/%0d, twist %0d/%0d/%0d %0d/%0d/%0d, fraction %0d/%0d/%0d",
               near_lo[0], near_hi[0], n_eq[0], near_lo[1], near_hi[1], n_eq[1], near_lo[2], near_hi[2], n_eq[2], near_lo[3], near_hi[3], n_eq[3],
               near_lo[4], near_hi[4], n_eq[4], near_lo[5], near_hi[5], n_eq[5], near_lo[6], near_hi[6], n_eq[6]);
    end
  endtask
endmodule

module tb_goertzel_dtmf;
  dtmf_harness #(.NCH(2))  u2 ();
  dtmf_harness #(.NCH(2), .LEVEL(1 << 19), .REL(0), .TW_HI(20), .TW_LO(20), .FRAC(45)) ua ();
  dtmf_harness #(.NCH(2), .LEVEL(0), .REL(511), .TW_HI(511), .TW_LO(511), .FRAC(0))    ub ();
  dtmf_harness #(.NCH(2), .LEVEL(0), .REL(0), .TW_HI(511), .TW_LO(511), .FRAC(511))    uc ();
  dtmf_harness #(.NCH(4))  u4 ();
  dtmf_harness #(.NCH(32)) u32 ();
  initial begin
`ifdef GOERTZEL_DTMF_EXTENDED
    u2.start; u2.run_blocks(150, 500); u2.coverage(30); u2.run_stall; u2.run_stall_end(16); u2.run_stall_end(3); u2.run_resets(56);
    u2.run_long(510, 3); u2.run_long(1015, 2); u2.run_long(1018, 2); u2.run_long(1019, 2); u2.run_long(1020, 2); u2.run_long(1018, 9);
    u2.summary;
    ua.start; ua.run_limits(300, 3300.0, 4015.0, 400.0); ua.summary;
    ub.start; ub.run_limits(300, 100.0, 4015.0, 20.0); ub.summary;
    uc.start; uc.run_fraction(400); uc.summary;
    u4.start; u4.dial(16); u4.stall = 60; u4.dial(16); u4.run_resets(56); u4.summary;
    u32.start; u32.dial(6); u32.reset; u32.dial(3); u32.summary;
`else
    u2.start; u2.run_blocks(40, 200); u2.coverage(10); u2.run_stall; u2.run_stall_end(16); u2.run_stall_end(3); u2.run_resets(56);
    u2.run_long(510, 3); u2.run_long(1015, 2); u2.run_long(1018, 2); u2.run_long(1019, 2); u2.run_long(1020, 2); u2.run_long(1018, 9);
    u2.summary;
    ua.start; ua.run_limits(150, 3300.0, 4015.0, 400.0); ua.summary;
    ub.start; ub.run_limits(150, 100.0, 4015.0, 20.0); ub.summary;
    uc.start; uc.run_fraction(200); uc.summary;
    u4.start; u4.dial(4); u4.stall = 60; u4.dial(3); u4.run_resets(8); u4.summary;
    u32.start; u32.dial(2); u32.reset; u32.dial(1); u32.summary;
`endif
    if (u2.errors + ua.errors + ub.errors + uc.errors + u4.errors + u32.errors == 0) $display("PASS");
    else $display("FAIL %0d errors", u2.errors + ua.errors + ub.errors + uc.errors + u4.errors + u32.errors);
    $finish;
  end
  initial begin
    #1000000000;
    $display("FAIL timeout");
    $finish;
  end
endmodule
