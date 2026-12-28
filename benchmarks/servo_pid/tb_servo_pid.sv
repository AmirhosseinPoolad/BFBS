// Self-checking bench for servo_pid.
//
// 1. A model written from the header follows the pins and predicts cmd, cmd_valid, cfg_ready, fault and the read data in every
//    clock, resets included. The glitch filter is a window over the recorded samples, the decoder a difference of positions in the
//    count sequence, and a control step is computed as a whole in 64-bit integers at its tick.
// 2. Random registers and encoder signals (noise, glitches, double steps), directed extremes, one-clock resets at every
//    offset of two ticks. Events that must have occurred are counted.
// 3. Closed loop with a motor in real numbers: steps, load, blocked shaft, constant speed. These limits don't depend on the model.
`timescale 1ns/1ps

module tb_servo_pid;
  logic clk = 0;
  always #5 clk = ~clk;

  logic        rst = 1, enc_a = 0, enc_b = 0, enc_z = 0, cfg_valid = 0, cfg_ready, cmd_valid, fault;
  logic [4:0]  cfg_addr = 0, rd_addr = 0;
  logic [31:0] cfg_data = 0, rd_data;
  logic [15:0] cmd;
  servo_pid dut (.*);

  int errors = 0, checks = 0;
  task fail(input string what, input longint got, input longint want);
    errors++;
    if (errors <= 20) $display("ERROR %0t %s: got %0d (%h), expected %0d (%h)", $time, what, got, got, want, want);
    if (errors == 20) begin $display("FAIL, stopped at 20 errors"); $finish; end
  endtask

  // ------------------------------------------------------------------------------------------------ model
  localparam longint EM = 131071;
  function automatic longint lim(input longint x, input longint m);
    return x > m ? m : x < -m ? -m : x;
  endfunction
  function automatic longint fdiv(input longint x, input longint y);   // rounds down
    return x >= 0 ? x / y : -((-x + y - 1) / y);
  endfunction
  function automatic longint sx18(input logic [31:0] x);
    return x[17] ? longint'(x[17:0]) - 262144 : longint'(x[17:0]);
  endfunction
  function automatic int seqpos(input logic b, input logic a);         // position in the sequence 00 a ab b
    return b ? (a ? 2 : 3) : (a ? 1 : 0);
  endfunction

  bit          live = 0, rd_ok = 0;            // a reset has been seen
  int          age;                            // clocks since the reset
  logic [31:0] smp [0:2];                      // samples of z, b, a, the newest in bit 0
  logic [2:0]  lv, lvq;
  longint      r [0:19];                       // registers as they are read
  bit          armed;
  int          since, k, pc, cnt;              // clocks since the tick, clocks into the step, position prescaler, counts
  bit          epok, run_p;
  longint      vf, velq, ip, iv, epq;
  // results of the step under way
  longint      n_vf, n_cmd, n_ip, n_iv, n_epq;
  bit          n_flt, n_vclip, n_cclip, n_on, n_pon, e_valid;
  longint      e_rd;
  bit          e_ready;

  // events
  localparam int NC = 26;
  int cov [0:NC-1];
  string cname [0:NC-1];
  initial begin
    for (int i = 0; i < NC; i++) cov[i] = 0;
    cname[0]  = "cmd clipped high";          cname[1]  = "cmd clipped low";
    cname[2]  = "vref clipped high";         cname[3]  = "vref clipped low";
    cname[4]  = "integrator held, high";     cname[5]  = "integrator held, low";
    cname[6]  = "integrator at its limit";   cname[7]  = "integrator back while clipped";
    cname[8]  = "error limited";             cname[9]  = "difference limited";
    cname[10] = "counts limited up";         cname[11] = "counts limited down";
    cname[12] = "double step";               cname[13] = "glitch removed";
    cname[14] = "fault, positive error";     cname[15] = "fault, negative error";
    cname[16] = "index with a count";        cname[17] = "index sets position 0";
    cname[18] = "flag set while cleared";    cname[19] = "position written with a count";
    cname[20] = "error across 2^31";         cname[21] = "VREF above VLIM";
    cname[22] = "integrator above a new limit"; cname[23] = "count in the clock of a tick";
    cname[24] = "tick without position step"; cname[25] = "control written with an index";
  end

  // one PID step
  task automatic pid(input longint kp, input longint ki, input longint kd, input longint e, input longint de, input longint l,
                     inout longint i, output longint u, output bit clip);
    longint c, x;
    c = lim(i + ki * e, l * 65536);
    if (c != i + ki * e) cov[6]++;
    x = fdiv(64 * (kp * e + kd * de) + c + 32768, 65536);
    u = lim(x, l);
    clip = u != x;
    if (i > l * 65536 || i < -l * 65536) cov[22]++;
    if (x > l) begin
      if (c < i) begin i = c; cov[7]++; end else if (c > i) cov[4]++;
    end else if (x < -l) begin
      if (c > i) begin i = c; cov[7]++; end else if (c < i) cov[5]++;
    end else i = c;
  endtask

  task automatic control_step;                 // at a tick, with the registers and counters before the clock edge
    longint vel, ep, dep, vset, ev, dv, diff, w;
    n_pon = r[0][0] && !r[15][1] && !r[0][1];
    n_on  = r[0][0] && !r[15][1];
    run_p = !epok || pc >= r[4];
    pc    = run_p ? 0 : pc + 1;
    if (!run_p) cov[24]++;
    n_vf  = vf + fdiv(longint'(cnt) * 32768 - vf, longint'(1) << r[0][10:8]);
    vel   = fdiv(n_vf, 128);
    w     = r[1] - r[14];                      // both 0 .. 2^32 - 1
    diff  = w >= 64'sd2147483648 ? w - 64'sd4294967296 : w < -64'sd2147483648 ? w + 64'sd4294967296 : w;
    if (n_pon && w != diff) cov[20]++;
    n_flt = n_pon && r[13] != 0 && (diff > r[13] || diff < -r[13]);
    if (n_flt) cov[diff > 0 ? 14 : 15]++;
    if (n_flt) begin n_on = 0; n_pon = 0; end
    n_ip = ip; n_iv = iv; n_epq = epq; n_vclip = 0; n_cclip = 0; n_cmd = 0;
    vset = lim(r[2], r[11]);
    if (n_on && r[0][1] && vset != r[2]) cov[21]++;
    if (n_pon) begin
      vset = lastv;
      if (run_p) begin
        ep  = lim(diff, EM);
        dep = epok ? lim(ep - epq, EM) : 0;
        if (ep != diff) cov[8]++;
        if (epok && dep != ep - epq) cov[9]++;
        pid(r[5], r[6], r[7], ep, dep, r[11], n_ip, vset, n_vclip);
        if (n_vclip) cov[vset > 0 ? 2 : 3]++;
        n_epq = ep;
        lastv = vset;
      end
    end
    if (n_on) begin
      ev = lim(vset - vel, EM);
      dv = lim(velq - vel, EM);
      pid(r[8], r[9], r[10], ev, dv, r[12], n_iv, n_cmd, n_cclip);
      if (n_cclip) cov[n_cmd > 0 ? 0 : 1]++;
    end
    velq = vel;
  endtask
  longint lastv = 0;

  function automatic longint rdval(input logic [4:0] a);
    case (a)
      5'd0:    return r[0] + (armed ? 16 : 0);
      5'd17:   return fdiv(vf, 128) & 64'hffffffff;
      default: return a < 19 ? r[a] & 64'hffffffff : 0;
    endcase
  endfunction

  always @(posedge clk) begin : model
    int s, dir;
    logic [31:0] msk, w;
    bit we, idx, tk, on, pon;
    logic [4:0] set;
    logic [2:0] nl;
    longint posn;
    if (live) begin
      checks++;
      if (cmd !== 16'(r[18]))         fail("cmd", $signed(cmd), r[18]);
      if (cmd_valid !== e_valid)      fail("cmd_valid", cmd_valid, e_valid);
      if (cfg_ready !== e_ready)      fail("cfg_ready", cfg_ready, e_ready);
      if (fault !== r[15][1])         fail("fault", fault, r[15][1]);
      if (rd_ok && rd_data !== e_rd[31:0]) fail("read data", rd_data, e_rd);
    end
    rd_ok = live;                              // the registers are unknown before the first reset
    e_rd = rdval(rd_addr);
    if (rst) begin
      live = 1;
      age  = 0;
      for (int i = 0; i < 20; i++) r[i] = 0;
      armed = 0; since = 0; k = 0; pc = 0; cnt = 0; epok = 0;
      vf = 0; velq = 0; ip = 0; iv = 0; epq = 0; lastv = 0;
      e_valid = 0; e_ready = 1;
    end else if (live) begin
      age++;
      we  = cfg_valid && e_ready;
      on  = r[0][0] && !r[15][1];
      pon = on && !r[0][1];
      set = 0;
      // count sequence, from the accepted levels of the last two clocks
      dir = 0;
      if (age >= 5) begin
        s = (seqpos(lv[1], lv[0]) - seqpos(lvq[1], lvq[0]) + 4) % 4;
        if (s == 2) begin set[0] = 1; cov[12]++; end
        else if (s != 0) dir = (s == 1) != r[0][2] ? 1 : -1;
      end
      idx = age >= 5 && armed && lv[2] && !lvq[2];
      // tick
      since++;
      tk = since >= 16 * (r[3] + 1);
      if (tk) begin
        control_step;
        since = 0;
        if (cnt == 511) cov[10]++;
        if (cnt == -511) cov[11]++;
        if (dir != 0) cov[23]++;
        cnt = 0;
      end
      cnt = int'(lim(cnt + dir, 511));
      // position and index
      posn = (r[14] + dir) & 64'hffffffff;
      r[14] = posn;
      if (idx) begin
        r[16] = posn;
        armed = 0;
        set[2] = 1;
        if (dir != 0) cov[16]++;
        if (r[0][3]) begin r[14] = 0; cov[17]++; end
        if (we && cfg_addr == 0) cov[25]++;
      end
      // results of the step appear one by one
      e_valid = 0;
      if (!on) begin r[18] = 0; iv = 0; end
      if (!pon) begin ip = 0; epok = 0; end
      if (k != 0) begin
        case (k)
          1:  vf = n_vf;
          2:  set[1] = n_flt;
          4:  if (n_pon && run_p) begin epq = n_epq; epok = 1; end
          7:  if (n_pon) begin ip = n_ip; set[4] = n_vclip; end
          12: begin
                if (n_on) begin r[18] = n_cmd; iv = n_iv; set[3] = n_cclip; end
                e_valid = 1;
              end
          default: ;
        endcase
        k = k == 12 ? 0 : k + 1;
      end
      if (tk) k = 1;
      // register write
      if (we) begin
        case (cfg_addr)
          5'd0:  begin r[0] = cfg_data & 32'hf70f; armed = cfg_data[4]; end
          5'd1:  r[1] = cfg_data;
          5'd2, 5'd5, 5'd6, 5'd7, 5'd8, 5'd9, 5'd10: r[cfg_addr] = sx18(cfg_data);
          5'd3:  r[3] = cfg_data[11:0];
          5'd4:  r[4] = cfg_data[7:0];
          5'd11: r[11] = cfg_data[16:0];
          5'd12: r[12] = cfg_data[14:0];
          5'd13: r[13] = cfg_data[30:0];
          5'd14: begin r[14] = cfg_data; if (dir != 0) cov[19]++; end
          5'd15: begin if ((set & cfg_data[4:0]) != 0) cov[18]++; r[15] = r[15] & ~longint'(cfg_data[4:0]); end
          default: ;
        endcase
      end
      r[15] = r[15] | longint'(set);
      e_ready = k == 0 && since + 1 < 16 * (r[3] + 1);
      // glitch filter: a level counts when the last FILT + 1 samples, two clocks old, all show it
      nl = lv;
      msk = (32'd2 << f_old) - 32'd1;
      for (int i = 0; i < 3; i++) begin
        w = smp[i];
        if (age <= 3) nl[i] = w[1];
        else if (w[1] != lv[i]) begin
          if ((((w >> 1) ^ {32{lv[i]}}) & msk) == msk) nl[i] = !lv[i];
        end else if (w[2] != lv[i]) cov[13]++;
      end
      lvq = lv;
      lv  = nl;
    end
    f_old = int'(r[0][15:12]);
    smp[0] = (smp[0] << 1) | 32'(enc_a);
    smp[1] = (smp[1] << 1) | 32'(enc_b);
    smp[2] = (smp[2] << 1) | 32'(enc_z);
  end
  int f_old = 0;                               // FILT before the clock edge

  // ------------------------------------------------------------------------------------------------ encoder signals
  int  src = 0;                                // 0 random, 1 motor, 2 counts on request
  int  rate = 0, noise = 0, jumps = 0, zrate = 0;
  bit  down = 0;
  int  ph = 0, togo = 0, gap = 1, gapc = 0;
  int  glen [0:1];
  real mpos = 0.0, mvel = 0.0, load = 0.0, tq = 0.0;
  bit  blocked = 0;
  localparam real G = 0.0005;                  // counts per tick^2 for one LSB of cmd
  localparam real TK = 256.0;                  // clocks per tick in the closed loop
  initial begin glen[0] = 0; glen[1] = 0; end

  always @(negedge clk) begin : encoder
    logic a, b;
    case (src)
      0: begin
        if (int'($urandom % 1024) < rate) ph = ph + (down ? -1 : 1);
        if (int'($urandom % 4096) < jumps) ph = ph + 2;
        if (int'($urandom % 1024) < zrate) enc_z = !enc_z;
      end
      1: begin
        tq   = G * $itor($signed(cmd)) - load - 0.002 * mvel;
        mvel = blocked ? 0.0 : mvel + tq / TK;
        mpos = mpos + mvel / TK;
        ph   = $rtoi(mpos + 1.0e6) - 1000000;  // rounds down
      end
      default: if (togo != 0) begin
        if (gapc == 0) begin
          ph   = ph + (togo > 0 ? 1 : -1);
          togo = togo - (togo > 0 ? 1 : -1);
          gapc = gap - 1;
        end else gapc--;
      end
    endcase
    a = ((ph & 3) == 1) || ((ph & 3) == 2);
    b = ((ph & 3) == 2) || ((ph & 3) == 3);
    for (int i = 0; i < 2; i++)
      if (glen[i] > 0) glen[i]--;
      else if (int'($urandom % 1024) < noise) glen[i] = 1 + int'($urandom % 4);
    enc_a = a ^ (glen[0] > 0) ^ xa;
    enc_b = b ^ (glen[1] > 0) ^ xb;
    if (rnd_rd) rd_addr = 5'($urandom % 20);
  end
  bit rnd_rd = 1;
  bit xa = 0, xb = 0;                          // glitches made by hand

  // ------------------------------------------------------------------------------------------------ stimulus
  task clocks(input int n); repeat (n) @(negedge clk); endtask

  task wr(input int a, input longint d);
    int t;
    bit ok;
    cfg_valid = 1; cfg_addr = 5'(a); cfg_data = d[31:0];
    ok = 0;
    for (t = 0; t < 100 && !ok; t++) begin
      #1 ok = cfg_ready === 1'b1;
      @(negedge clk);
    end
    if (!ok) fail("write not accepted", 0, 1);
    cfg_valid = 0;
  endtask

  task rd(input int a, output longint d);
    bit was;
    was = rnd_rd;
    rnd_rd = 0;
    @(negedge clk); #1 rd_addr = 5'(a);
    @(negedge clk); #1 d = longint'($signed(rd_data));
    rnd_rd = was;
  endtask

  task expect_rd(input string what, input int a, input longint lo, input longint hi);
    longint d;
    rd(a, d);
    checks++;
    if (d < lo || d > hi) begin
      fail(what, d, lo);
      $display("  allowed %0d to %0d", lo, hi);
    end
  endtask

  task ticks(input int n);
    int t;
    repeat (n) begin
      t = 0;
      @(negedge clk);
      while (!cmd_valid && t < 70000) begin @(negedge clk); t++; end
      if (t >= 70000) fail("no tick", 0, 1);
    end
  endtask

  task reset(input int n);
    rst = 1; clocks(n); rst = 0;
  endtask

  // signed value of random size up to 2^b
  function automatic longint rsize(input int b);
    longint x;
    x = longint'($urandom) & ((longint'(1) << ($urandom % (b + 1))) - 1);
    return $urandom % 2 ? x : -x;
  endfunction

  task gains(input bit wild);
    for (int a = 5; a <= 10; a++) wr(a, wild && $urandom % 4 == 0 ? ($urandom % 2 ? 131071 : -131072) : rsize(17));
  endtask

  task ctrl(input int en, input int vm, input int rv, input int z0, input int ar, input int sm, input int fi);
    wr(0, en | vm << 1 | rv << 2 | z0 << 3 | ar << 4 | sm << 8 | fi << 12);
  endtask

  task near_target;                            // a target at a random distance, also across the wrap
    wr(1, longint'(dut.pos) + rsize($urandom % 2 ? 12 : $urandom % 2 ? 18 : 31));
  endtask

  task random_epoch(input int n);
    int t0, c;
    src = 0;
    rate = $urandom % 3 == 0 ? 1024 : int'($urandom % 300);
    down = 1'($urandom);
    noise = $urandom % 2 ? int'($urandom % 100) : 0;
    jumps = $urandom % 4 == 0 ? 20 : 0;
    zrate = $urandom % 2 ? 100 : 10;
    ctrl(1, int'($urandom % 3 == 0), int'($urandom % 2), int'($urandom % 2), 1, int'($urandom % 8), int'($urandom % 2 ? 0 : $urandom % 16));
    wr(3, $urandom % 4 == 0 ? 40 + $urandom % 10 : $urandom % 4);
    wr(4, $urandom % 2 ? 0 : $urandom % 5);
    gains($urandom % 2 == 0);
    wr(11, rsize(17) & 64'h1ffff); wr(12, rsize(15) & 64'h7fff);
    wr(13, $urandom % 2 ? 0 : 1000 + $urandom % 200000);
    if ($urandom % 3 == 0) wr(14, $urandom);
    wr(2, rsize(17));
    near_target;
    for (int i = 0; i < n; i++) begin
      clocks(int'($urandom % 100));
      c = int'($urandom % 24);
      case (c)
        0:       down = !down;
        1:       rate = int'($urandom % 1025);
        2:       wr(14, $urandom);
        3, 4, 5: near_target;
        6, 7, 8: wr(15, $urandom);
        9, 10:   ctrl(int'($urandom % 8 != 0), int'($urandom % 3 == 0), int'($urandom % 2), int'($urandom % 2), int'($urandom % 2), int'($urandom % 8),
                      int'($urandom % 2 ? 0 : $urandom % 16));
        11:      wr(11, rsize(17) & 64'h1ffff);
        12:      wr(12, rsize(15) & 64'h7fff);
        13:      wr(2, rsize(17));
        14:      gains(1);
        15:      wr(int'(16 + $urandom % 16), $urandom);           // no such register
        default: begin                                             // a write offered for one clock only
          cfg_valid = 1; cfg_addr = $urandom % 2 ? 5'd15 : 5'd4; cfg_data = $urandom % 4;
          clocks(1);
          cfg_valid = 0;
        end
      endcase
    end
  endtask

  // largest sums of both signs; the loops see full-scale errors and differences in alternation
  task extremes;
    src = 2; noise = 0; jumps = 0; gap = 1;
    for (int g = 0; g < 8; g++) begin
      ctrl(0, 0, 0, 0, 0, 0, 0);
      wr(3, 39); wr(4, 0); wr(13, 0); wr(11, 131071); wr(12, 32767); wr(15, 31);
      for (int a = 5; a <= 10; a++) wr(a, g[(a - 5) % 3] ? 131071 : -131072);
      wr(14, 0); wr(1, 0);
      ctrl(1, 0, 0, 0, 0, 0, 0);
      for (int i = 0; i < 12; i++) begin
        wr(1, i[0] ? 64'h70000000 : -64'h70000000);
        togo = i[1] ? 600 : -600;
        ticks(1);
      end
    end
  endtask

  // integrator: held at a clipped output, limited, limit lowered below its value
  task windup;
    longint d;
    src = 2; noise = 0;
    ctrl(0, 0, 0, 0, 0, 0, 0);
    wr(3, 0); wr(12, 1000); wr(11, 131071); wr(8, 1024); wr(10, 0); wr(9, 6554); wr(15, 31);
    wr(2, 500); ctrl(1, 1, 0, 0, 0, 0, 0);
    ticks(40);                                  // 500 + n * 50, at most 1000
    expect_rd("cmd at the limit", 18, 1000, 1000);
    wr(2, 0); ticks(2);                         // the integrator stopped once the output was clipped
    expect_rd("integrator after windup", 18, 480, 510);
    wr(8, 0); wr(2, 500); ticks(60);
    wr(2, 0); ticks(2);
    expect_rd("integrator alone", 18, 1000, 1000);
    wr(12, 300); ticks(2); wr(12, 1000); ticks(2);
    expect_rd("integrator after a lower limit", 18, 300, 300);
    // the same from a clipped output that still pushes
    wr(2, 500); ticks(60); wr(12, 200); ticks(3); wr(2, 0); wr(12, 1000); ticks(2);
    expect_rd("integrator after a lower limit, clipped", 18, 200, 200);
    wr(0, 0); clocks(2);
    expect_rd("cmd after disable", 18, 0, 0);
  endtask

  // counts by hand: filter length, glitches, direction, index
  task counting;
    longint d;
    src = 2; noise = 0; jumps = 0;
    for (int f = 0; f < 16; f++) begin
      ctrl(0, 0, 0, 0, 0, 0, f);
      clocks(40);
      wr(14, 1000); wr(15, 31);
      gap = f + 1; gapc = 0; togo = 101;
      clocks(101 * gap + 25);
      expect_rd("counts up", 14, 1101, 1101);
      for (int l = 1; l <= f; l++) begin       // pulses of up to FILT clocks are not seen
        xa = 1; clocks(l); xa = 0; clocks(f + 4);
        xb = 1; clocks(l); xb = 0; clocks(f + 4);
      end
      expect_rd("glitches", 14, 1101, 1101);
      ctrl(0, 0, 1, 0, 0, 0, f);
      togo = 50; clocks(50 * gap + 25);
      expect_rd("counts with REV", 14, 1051, 1051);
      togo = -101; clocks(101 * gap + 25);
      expect_rd("counts down with REV", 14, 1152, 1152);
      expect_rd("no error flag", 15, 0, 0);
      ctrl(0, 0, 0, f[0], 1, 0, f);
      enc_z = 1; clocks(f + 10);
      expect_rd("latch", 16, 1152, 1152);
      expect_rd("position after the index", 14, f[0] ? 0 : 1152, f[0] ? 0 : 1152);
      expect_rd("index flag, arm bit", 0, f << 12 | f[0] << 3, f << 12 | f[0] << 3);
      expect_rd("status", 15, 4, 4);
      wr(14, 5); enc_z = 0; clocks(f + 10); enc_z = 1; clocks(f + 10); enc_z = 0;
      expect_rd("second index ignored", 16, 1152, 1152);
      expect_rd("position kept", 14, 5, 5);
      clocks(f + 10);
    end
  endtask

  // values one below, at and one above each limit, both signs, shaft at rest
  task limits;
    src = 2; noise = 0;
    ctrl(0, 0, 0, 0, 0, 0, 0);
    wr(3, 0); wr(4, 0); wr(14, 0); wr(13, 0);
    for (int a = 5; a <= 10; a++) wr(a, a == 5 || a == 8 ? 1024 : 0);
    ticks(3);
    for (int sg = -1; sg <= 1; sg += 2)
      for (int x = -2; x <= 2; x++) begin
        wr(11, 131071); wr(12, 1000); wr(15, 31); wr(1, 0);
        wr(2, sg * (1000 + x)); ctrl(1, 1, 0, 0, 0, 0, 0); ticks(2);
        expect_rd("cmd near CLIM", 18, sg * (x > 0 ? 1000 : 1000 + x), sg * (x > 0 ? 1000 : 1000 + x));
        expect_rd("clip flag near CLIM", 15, x > 0 ? 8 : 0, x > 0 ? 8 : 0);
        wr(11, 500); wr(2, sg * (500 + x)); ticks(2);
        expect_rd("cmd near VLIM", 18, sg * (x > 0 ? 500 : 500 + x), sg * (x > 0 ? 500 : 500 + x));
        wr(15, 31); wr(1, sg * (500 + x)); ctrl(1, 0, 0, 0, 0, 0, 0); ticks(2);
        expect_rd("vref clip flag near VLIM", 15, x > 0 ? 16 : 0, x > 0 ? 16 : 0);
        ctrl(0, 0, 0, 0, 0, 0, 0);
        wr(1, sg * 700); wr(13, 700 - x); wr(15, 31); ctrl(1, 0, 0, 0, 0, 0, 0); ticks(2);
        checks++;
        if (fault != (x > 0)) fail("fault near FELIM", fault, x > 0);
        ctrl(0, 0, 0, 0, 0, 0, 0);
        wr(13, 0); wr(11, 131071); wr(1, sg * (131071 + x)); wr(15, 31); ctrl(1, 0, 0, 0, 0, 0, 0); ticks(2);
        expect_rd("no vref clip near the limit of e", 15, 8, 8);
        // difference of two errors near its limit, seen through KDP
        wr(5, 0); wr(7, 4); wr(1, -sg * 70000); ticks(1);
        wr(1, sg * (61071 + x)); ticks(1);
        expect_rd("KDP * difference near its limit", 18, sg > 0 ? 512 : -512, sg > 0 ? 512 : -512);
        wr(5, 1024); wr(7, 0);
        ctrl(0, 0, 0, 0, 0, 0, 0);
      end
  endtask

  // register writes in every clock around an index: CTRL (arms again), POS and the clearing of STATUS
  task collisions;
    src = 2; noise = 0; gap = 1;
    ctrl(0, 0, 0, 0, 0, 0, 0);
    wr(3, 255);
    for (int o = 0; o < 48; o++) begin
      ticks(1);                                 // the next step is far away
      enc_z = 0; clocks(6);
      wr(0, 24); wr(15, 31);
      togo = o % 3 == 0 ? 20 : 0;
      clocks(2);
      enc_z = 1; clocks(o / 6);
      case (o % 6)
        0, 3:    wr(0, 24);
        1, 4:    wr(14, 777);
        default: wr(15, 31);
      endcase
      clocks(10);
      enc_z = 0; clocks(6); enc_z = 1; clocks(30);
    end
    enc_z = 0;
  endtask

  // one clock of reset at every offset around two ticks, a write offered in it, then a loaded run
  task resets;
    for (int o = 0; o < 100; o++) begin
      src = 0; rate = 400; down = o[0]; noise = 0; zrate = 0; jumps = 10; enc_z = 0;
      ctrl(1, 0, 0, 1, 1, 1, o % 3);
      wr(3, o >= 50 ? 1 : 0); wr(4, o % 3); wr(11, 3000); wr(12, 900); wr(13, 0); wr(14, 100000);
      for (int a = 5; a <= 10; a++) wr(a, 900 * a);
      wr(1, o[1] ? 90000 : 110000);
      zrate = 100;
      ticks(6);
      clocks(o % 50);
      cfg_valid = 1; cfg_addr = 5'($urandom % 16); cfg_data = $urandom;
      reset(1 + int'(o % 10 == 9));
      cfg_valid = 0;
      if (o % 4 == 0) clocks(int'($urandom % 60));
      if (o % 4 == 1) wr(0, 1);                 // enabled at once, everything else as the reset left it
      clocks(40);
    end
  endtask

  // upper ends of PERIOD, PDIV and FELIM
  task ranges;
    longint t0;
    src = 2; noise = 0; jumps = 0; zrate = 0; gap = 1;
    ctrl(0, 0, 0, 0, 0, 0, 0);
    for (int a = 5; a <= 10; a++) wr(a, a == 5 || a == 8 ? 1024 : 0);
    wr(11, 131071); wr(12, 32767); wr(13, 0); wr(14, 0); wr(15, 31); wr(1, 100);
    wr(3, 4095); ticks(1);
    t0 = $time; ticks(1); checks++;
    if ($time - t0 != 655360) fail("longest tick, ns", $time - t0, 655360);
    wr(3, 0); wr(4, 255); ticks(2);
    ctrl(1, 0, 0, 0, 0, 0, 0); ticks(1);
    expect_rd("first position step", 18, 100, 100);
    wr(1, 200); ticks(255);
    expect_rd("before the next position step", 18, 100, 100);
    ticks(1);
    expect_rd("position step after 256 ticks", 18, 200, 200);
    wr(4, 0);
    for (int i = 0; i < 6; i++) begin
      ctrl(0, 0, 0, 0, 0, 0, 0);
      wr(15, 31);
      wr(13, i < 3 ? 64'h7fffffff : 64'h40000000);
      wr(1, i == 0 ? 64'h7fffffff : i == 1 ? 64'h80000001 : i == 2 ? 64'h80000000 : i == 3 ? 64'h40000000 : i == 4 ? 64'h40000001 : 64'hbfffffff);
      ctrl(1, 0, 0, 0, 0, 0, 0); ticks(2);
      checks++;
      if (fault != (i == 2 || i == 4 || i == 5)) fail("fault with a large FELIM", fault, i);
    end
    ctrl(0, 0, 0, 0, 0, 0, 0);
    wr(13, 0);
  endtask

  // an edge of z (or a) in every clock around a reset, the index armed by a write in the first clock after it
  task start_levels;
    int n;
    src = 2; noise = 0;
    for (int o = 0; o < 24; o++) begin
      enc_z = 0; clocks(30);
      n = o % 12;
      for (int c = 0; c < 16; c++) begin
        rst = c == 5;
        if (c == n) begin
          if (o < 12) enc_z = 1;
          else togo = 1;
        end
        cfg_valid = c == 6; cfg_addr = 0; cfg_data = 16;
        clocks(1);
      end
      clocks(4);
      // the levels at the first clock edge after the reset (c = 6) are the starting point, later edges count
      if (o < 12) expect_rd("index flag after a start", 15, n > 6 ? 4 : 0, n > 6 ? 4 : 0);
      else if (n < 5 || n > 7) expect_rd("count after a start", 14, n > 7 ? 1 : 0, n > 7 ? 1 : 0);
    end
    // an armed index does not survive a reset
    enc_z = 0; clocks(30);
    wr(14, 1234); wr(0, 16);
    reset(1);
    clocks(8);
    enc_z = 1; clocks(10);
    expect_rd("index armed before the reset", 15, 0, 0);
    expect_rd("CTRL after a reset", 0, 0, 0);
    enc_z = 0;
  endtask

  // closed loop
  real    peak, low, sum;
  longint p;
  task watch(input int n);                     // extremes of the shaft position
    peak = mpos; low = mpos;
    repeat (n * 256) begin
      @(negedge clk);
      if (mpos > peak) peak = mpos;
      if (mpos < low) low = mpos;
    end
  endtask
  task in_range(input string what, input real x, input real lo, input real hi);
    checks++;
    $display("  %s: %0.2f (%0.2f to %0.2f)", what, x, lo, hi);
    if (x < lo || x > hi) fail(what, $rtoi(x), $rtoi(lo));
  endtask

  task closed_loop;
    noise = 0; jumps = 0; src = 1;
    mpos = 0.0; mvel = 0.0; load = 0.0;
    reset(1);
    wr(3, 15); wr(4, 3); wr(11, 25600); wr(12, 20000); wr(13, 40000);
    wr(5, 16000); wr(6, 40000); wr(7, 0); wr(8, 3000); wr(9, 20000); wr(10, 500);
    ctrl(1, 0, 0, 0, 0, 1, 1);
    ticks(5);
    wr(1, 20000);
    watch(800);
    in_range("overshoot of a step of 20000", peak - 20000.0, 0.0, 400.0);
    in_range("position after it", mpos, 19998.5, 20002.5);
    load = 3.0;                                // 30% of the available torque
    watch(800);
    in_range("drop under load", 20000.0 - low, 5.0, 400.0);
    in_range("position under load", mpos, 19998.5, 20002.5);
    load = 0.0;
    wr(1, -5000);
    watch(1000);
    in_range("overshoot of a step of -25000", -5000.0 - low, 0.0, 400.0);
    in_range("position after it", mpos, -5001.5, -4997.5);
    // blocked shaft, then released: a wound-up integrator would run far past the target
    blocked = 1; wr(1, 0);
    ticks(700);
    expect_rd("cmd against the blocked shaft", 18, 20000, 20000);
    blocked = 0; watch(800);
    in_range("overshoot after the shaft was blocked", peak, 0.0, 400.0);
    in_range("position after it", mpos, -1.5, 2.5);
    // constant speed
    wr(2, 7777); ctrl(1, 1, 0, 0, 0, 2, 1);
    load = -1.5;
    ticks(500);
    sum = mpos; watch(200);
    in_range("counts in 200 ticks at 30.38 per tick", mpos - sum, 6068.0, 6084.0);
    // following error
    load = 0.0; wr(1, longint'(dut.pos)); ctrl(1, 0, 0, 0, 0, 1, 1); ticks(400);
    expect_rd("no fault", 15, 0, 31 - 2 - 1);
    checks++;
    if (fault) fail("fault", 1, 0);
    wr(1, longint'(dut.pos) + 41000); ticks(2);
    checks += 2;
    if (!fault) fail("fault", 0, 1);
    if (cmd != 0) fail("cmd after a fault", $signed(cmd), 0);
  endtask

  initial begin
    @(negedge clk);
    @(negedge clk);
    rst = 0;                                   // one clock edge has passed with rst high, or two
    counting;
    $display("counting:   %0d checks, %0d errors", checks, errors);
    windup;
    limits;
    collisions;
    extremes;
    $display("directed:   %0d checks, %0d errors", checks, errors);
    resets;
    $display("resets:     %0d checks, %0d errors", checks, errors);
    for (int e = 0; e < 300; e++) begin
      random_epoch(40);
      if (e % 25 == 24) reset(1);
    end
    $display("random:     %0d checks, %0d errors", checks, errors);
    ranges;
    start_levels;
    closed_loop;
    for (int i = 0; i < NC; i++) begin
      $display("  %6d x %s", cov[i], cname[i]);
      if (cov[i] == 0) begin errors++; $display("ERROR never occurred: %s", cname[i]); end
    end
    if (errors == 0) $display("PASS %0d checks", checks);
    else $display("FAIL %0d errors", errors);
    $finish;
  end

  initial begin
    #400_000_000;
    $display("FAIL timeout");
    $finish;
  end
endmodule
