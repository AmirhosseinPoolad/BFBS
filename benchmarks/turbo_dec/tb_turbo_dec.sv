// Test bench of turbo_dec: blocks described in frames_*.hex (gen_vectors.py), for 8, 16 and 32 decoder units one after the other.
// The bench makes the bits, encodes them and adds the noise; the file says what the decoder must give for them.
// The ordinary run takes 8 and 32 units through every phase of the test with a selection of the blocks and reset offsets.
// EXTENDED=1 adds 16 units and runs all blocks and the complete reset sweeps.
`timescale 1ns/1ps
module tb_turbo_dec #(parameter bit EXTENDED = 0);
`ifndef ONLY
 `define ONLY 3'b111
`endif
  localparam logic [2:0] ONLY = `ONLY & (EXTENDED ? 3'b111 : 3'b101);
  logic [2:0] go = '0, done;
  int errs [3], checks [3];
  if (ONLY[0]) begin : g_8
    tb_run #(.NP(8), .EXTENDED(EXTENDED)) r (.go(go[0]), .done(done[0]), .errs(errs[0]), .checks(checks[0]));
  end else assign done[0] = 1'b1;
  if (ONLY[1]) begin : g_16
    tb_run #(.NP(16), .EXTENDED(EXTENDED)) r (.go(go[1]), .done(done[1]), .errs(errs[1]), .checks(checks[1]));
  end else assign done[1] = 1'b1;
  if (ONLY[2]) begin : g_32
    tb_run #(.NP(32), .EXTENDED(EXTENDED)) r (.go(go[2]), .done(done[2]), .errs(errs[2]), .checks(checks[2]));
  end else assign done[2] = 1'b1;

  int te, tc;
  initial begin
    $display("turbo_dec regression EXTENDED=%0d", EXTENDED);
    te = 0;
    tc = 0;
    for (int i = 0; i < 3; i++) if (ONLY[i]) begin
      go[i] = 1'b1;
      wait (done[i]);
      te += errs[i];
      tc += checks[i];
    end
    if (te == 0 && tc > 0) $display("PASS %0d checks", tc);
    else $display("FAIL %0d errors in %0d checks", te, tc);
    $finish;
  end
endmodule

module tb_run #(parameter int NP = 8, parameter bit EXTENDED = 0) (input logic go, output logic done, output int errs, output int checks);
  localparam int MAXF = 400, MAXB = 250000;

  logic clk = 0, rst = 0;
  initial begin
    wait (go);
    while (!done) #5 clk = !clk;
  end

  // ------------------------------------------------------------------------------------------------------------------------------ dut
  logic                 in_valid = 0, in_ready, in_stop, in_crc, in_error;
  logic [1:0][2:0][5:0] in_llr;
  logic [12:0]          in_k;
  logic [3:0]           in_iter;
  logic                 out_valid, out_ready = 0, out_last, out_crc_ok;
  logic [1:0]           out_bit;
  logic [4:0]           out_half;
  turbo_dec #(.NP(NP)) dut (.*);

  task automatic fail(input string m);
    errs++;
    if (errs <= 12) $display("ERROR NP=%0d t=%0t: %s", NP, $time, m);
    if (errs == 200) begin
      $display("FAIL NP=%0d stopped at 200 errors", NP);
      $finish;
    end
  endtask
  task automatic same(input string m, input int got, input int want);
    checks++;
    if (got !== want) fail($sformatf("%s: got %0d expected %0d", m, got, want));
  endtask

  // --------------------------------------------------------------------------------------------------------------------------- blocks
  logic [127:0] file [0:MAXF];
  logic [35:0]  beat [0:MAXB-1];                   // soft bits, two steps per word
  int           nf = 0, nb = 0;
  int           fk [0:MAXF], fbeat [0:MAXF], fhalf [0:MAXF];
  logic [3:0]   fiter [0:MAXF];
  logic [31:0]  fsig [0:MAXF];
  logic         fstop [0:MAXF], fcrc [0:MAXF], fok [0:MAXF];
  int           f1s [0:6144], f2s [0:6144];        // interleaver parameters by K

  function automatic logic [31:0] xs(input logic [31:0] x);
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    xs = x;
  endfunction

  logic         u [0:6143];
  logic [2:0]   ed [0:6147];                       // coded bits, {d2, d1, d0} of a step
  task automatic encode(input int k);
    longint     p;
    logic       a, x, z;
    logic [2:0] r;                                 // registers, newest at 2
    logic [11:0] t;                                // tail bits, 6 per encoder
    for (int e = 0; e < 2; e++) begin
      r = '0;
      for (int i = 0; i < k; i++) begin
        p = e == 0 ? i : (longint'(f1s[k]) + longint'(f2s[k]) * i) * i % k;
        x = u[int'(p)];
        a = x ^ r[1] ^ r[0];
        ed[i][1+e] = a ^ r[2] ^ r[0];
        if (e == 0) ed[i][0] = x;
        r = {a, r[2:1]};
      end
      for (int i = 0; i < 3; i++) begin
        x = r[1] ^ r[0];
        z = r[2] ^ r[0];
        t[6*e+2*i]   = x;
        t[6*e+2*i+1] = z;
        r = {1'b0, r[2:1]};
      end
    end
    ed[k]   = t[2:0];
    ed[k+1] = t[5:3];
    ed[k+2] = t[8:6];
    ed[k+3] = t[11:9];
  endtask

  task automatic make(input int f);                // block f of the file, appended to beat[]
    logic [31:0] x, seed;
    logic [23:0] c;
    logic        kind, good;
    int          k, amp, noise, v, n;
    logic [35:0] w;
    {k[15:0], fiter[f]} = file[f+1][127:108];
    k[31:16] = '0;
    fk[f]    = k;
    fstop[f] = file[f+1][104];
    kind     = file[f+1][100];
    good     = file[f+1][96];
    amp      = int'(file[f+1][95:88]);
    noise    = int'(file[f+1][87:76]);
    seed     = file[f+1][75:44];
    fhalf[f] = int'(file[f+1][43:36]);
    fok[f]   = file[f+1][32];
    fsig[f]  = file[f+1][31:0];
    fcrc[f]  = kind;
    x = seed;
    c = '0;
    n = good ? k - 24 : k;
    for (int i = 0; i < n; i++) begin
      x = xs(x);
      u[i] = x[31];
      c = {c[22:0], 1'b0} ^ (c[23] ^ x[31] ? (kind ? 24'h800063 : 24'h864CFB) : 24'd0);
    end
    for (int i = n; i < k; i++) u[i] = c[k-1-i];
    encode(k);
    fbeat[f] = nb;
    for (int i = 0; i < k + 4; i++) begin
      for (int s = 0; s < 3; s++) begin
        x = xs(x);
        v = int'(x[7:0]) + int'(x[15:8]) + int'(x[23:16]) + int'(x[31:24]) - 512;
        v = (ed[i][s] ? amp : -amp) + ((v * noise) >>> 9);
        v = v > 31 ? 31 : v < -32 ? -32 : v;
        w[18*(i%2)+6*s+:6] = v[5:0];
      end
      if (i % 2 == 1) begin
        beat[nb] = w;
        nb++;
      end
    end
  endtask

  // --------------------------------------------------------------------- driver: blocks fq[qr..lim-1], checker: the same list from er
  int   fq [0:20000];
  int   qn = 0, qr = 0, lim = 0, er = 0;
  int   pos = 0, idx = 0, now = 0;
  int   gap_pct = 0, stall_pct = 0, bad_pct = 0;
  logic open = 1, bad = 0, bad_taken = 0;
  logic [31:0] sig = '1;
  logic hold = 0;
  logic [9:0] held;
  int   t_in = 0, t_first = 0, t_out = 0, t_outq = 0, beats = 0;

  function automatic logic [31:0] add(input logic [31:0] r, input logic b);
    add = {r[30:0], 1'b0} ^ (r[31] ^ b ? 32'h04C11DB7 : 32'd0);
  endfunction

  function automatic logic legal(input int k);
    legal = k >= 40 && k <= 6144 && (k <= 512 ? k % 8 == 0 : k <= 1024 ? k % 16 == 0 : k <= 2048 ? k % 32 == 0 : k % 64 == 0);
  endfunction

  // sizes just outside of the limits, and those that would fit the step of the range below
  function automatic int near_miss(input int n);
    case (n)
      0:       near_miss = 0;
      1:       near_miss = 8;
      2:       near_miss = 32;
      3:       near_miss = 36;
      4:       near_miss = 39;
      5:       near_miss = 41;
      6:       near_miss = 44;
      7:       near_miss = 508;
      8:       near_miss = 520;
      9:       near_miss = 1016;
      10:      near_miss = 1040;
      11:      near_miss = 2032;
      12:      near_miss = 2080;
      13:      near_miss = 6112;
      14:      near_miss = 6208;
      default: near_miss = 8128;
    endcase
  endfunction

  always @(posedge clk) begin : drive
    int   f, k;
    logic moved;
    now <= now + 1;
    if (now > 3 && (^{in_ready, out_valid, in_error} === 1'bx)) fail("unknown handshake");
    if (now > 3) begin
      checks++;
      if (in_error !== bad_taken) fail("in_error");
    end
    bad_taken <= in_valid && in_ready && bad && !rst;
    if (!rst && in_valid && in_ready && !bad && in_last_beat) t_in <= now;
    if (rst) begin
      in_valid <= 1'b0;
      bad      <= 1'b0;
      pos      <= 0;
      qr       <= qn_reset;
    end else if (!in_valid || in_ready) begin
      in_valid <= 1'b0;
      bad      <= 1'b0;
      in_k     <= 'x;                              // parameters count in the first beat only
      in_iter  <= 'x;
      in_stop  <= 1'bx;
      in_crc   <= 1'bx;
      in_llr   <= 'x;
      in_last_beat <= 1'b0;
      if (qr < lim && int'($urandom_range(99)) >= gap_pct) begin
        f = fq[qr];
        in_valid <= 1'b1;
        if (pos == 0 && int'($urandom_range(99)) < bad_pct) begin
          k = int'($urandom_range(8191));
          if (k < 4096) k = near_miss(k % 16);
          while (legal(k)) k = int'($urandom_range(8191));
          bad    <= 1'b1;
          in_k   <= 13'(k);
          in_llr <= {$urandom, $urandom} >> 28;
        end else begin
          in_llr <= beat[fbeat[f]+pos];
          if (pos == 0) begin
            in_k    <= 13'(fk[f]);
            in_iter <= fiter[f];
            in_stop <= fstop[f];
            in_crc  <= fcrc[f];
          end
          if (pos == fk[f] / 2 + 1) begin
            pos <= 0;
            qr  <= qr + 1;
            in_last_beat <= 1'b1;
          end else pos <= pos + 1;
        end
      end
    end

    // checker
    out_ready <= open && int'($urandom_range(99)) >= stall_pct;
    hold <= out_valid && !out_ready && !rst;
    held <= {out_valid, out_bit, out_last, out_crc_ok, out_half};
    if (hold) begin
      checks++;
      if ({out_valid, out_bit, out_last, out_crc_ok, out_half} !== held) fail("output changed while it waited");
    end
    if (rst) begin
      er  <= qn_reset;
      idx <= 0;
      sig <= '1;
    end else if (out_valid && out_ready) begin
      checks++;
      beats <= beats + 1;
      if (idx == 0) t_first <= now;
      if (^out_bit === 1'bx) fail("unknown bit");
      if (er >= lim) fail("bits without a block");
      else begin
        f = fq[er];
        if (out_last !== (idx == fk[f] / 2 - 1)) fail($sformatf("block %0d K %0d beat %0d: out_last %b", f, fk[f], idx, out_last));
        if (idx == fk[f] / 2 - 1) begin
          if (add(add(sig, out_bit[0]), out_bit[1]) !== fsig[f]) fail($sformatf("block %0d K %0d: wrong bits", f, fk[f]));
          same($sformatf("block %0d K %0d: half iterations", f, fk[f]), int'(out_half), fhalf[f]);
          same($sformatf("block %0d K %0d: checksum", f, fk[f]), int'(out_crc_ok), int'(fok[f]));
          er     <= er + 1;
          idx    <= 0;
          sig    <= '1;
          t_out  <= now;
          t_outq <= t_out;
        end else begin
          idx <= idx + 1;
          sig <= add(add(sig, out_bit[0]), out_bit[1]);
        end
      end
    end
  end
  logic in_last_beat = 0;
  int   qn_reset = 0;                              // the list goes on here after a reset

  task automatic put(input int f);
    fq[qn] = f;
    qn++;
  endtask
  task automatic drain(input string m);
    int t, limit;
    t = 0;
    limit = 20000;
    for (int i = er; i < qn; i++) limit += 40 * fk[fq[i]] / 8 * (gap_pct + stall_pct + bad_pct > 0 ? 8 : 2) + 31 * (fk[fq[i]] / 4 + 100);
    lim = qn;
    while (er < lim && t < limit) begin
      @(negedge clk);
      t++;
    end
    same({m, ", blocks left"}, lim - er, 0);
    repeat (60) @(negedge clk);                    // nothing may follow
    same({m, ", output idle"}, int'(out_valid), 0);
  endtask
  task automatic note(input string m);
    $display("NP=%0d: %s, %0d beats, %0d checks, %0d errors, clock %0d", NP, m, beats, checks, errs, now);
    $fflush;
  endtask

  // clocks of a half iteration and of a block, from the header
  function automatic int half_clocks(input int k);
    int w;
    w = k / (k <= 512 || NP == 8 ? 8 : k <= 1024 || NP == 16 ? 16 : 32);
    half_clocks = (w <= 32 ? 2 * w : w % 32 == 0 ? w + 32 : (w / 32 + 1) * 32 + w % 32) + HALF;
  endfunction
  localparam int HALF = 24, BLOCK = 21;

  int off;
  initial begin
    done = 0;
    errs = 0;
    checks = 0;
    wait (go);
    load_table();
    $readmemh($sformatf("frames_%0d.hex", NP), file);
    nf = int'(file[0]);
    if ($isunknown(file[0]) || nf < 60 || nf > MAXF) begin
      fail("no blocks");
      nf = 1;
    end
    for (int f = 0; f < nf; f++) begin
      if ($isunknown(file[f+1])) fail("file cut short or damaged");
      else if (EXTENDED || f < 26 || chosen(f)) make(f);
    end
    if (NP == 8) same("size of block 75", fk[75], 512);
    same("lines after the end", int'($isunknown(file[nf+1])), 1);
    same("room for the beats", int'(nb < MAXB), 1);
    note("blocks made");
    if (errs == 0) begin
      @(negedge clk) rst = 1;
      @(negedge clk) rst = 0;
      run();
    end
    note("end");
    done = 1;
  end

  // Blocks of the ordinary run, besides the short ones at the start of the file. The sizes 512, 1024, 1056 and 6144
  // use 8, 16 and 32 windows of one and several sub-windows. Then follow blocks with a fixed number of iterations, around
  // the limit of the code, at full scale, of noise only, and the last two, which need all bits of the metric comparison.
  function automatic logic chosen(input int f);
    int k, tail;
    k = int'(file[f+1][127:112]);
    tail = nf - 1 - f;
    chosen = f < 4 || tail < 2 || tail == 3 || tail == 11 || tail == 18 || tail == 19 || tail == 21 || tail == 22 || tail == 36 || tail == 48;
    if (f >= 16 && f < (NP == 8 ? 204 : 39))
      chosen = k == 1024 || k == 1056 || k == 6144 || (NP == 8 && k == 512);
    if (NP == 8 && tail == 95) chosen = 1'b1;       // 0 iterations, which count as one
    // the default size has 16 of the 32 units idle at 1024 and 24 at the short blocks
    if (NP != 8 && f >= 39) chosen = tail == 0 || tail == 1 || tail == 18;
  endfunction

  task automatic run();
    int lng, nxt;
    // one block at a time: clocks of the header
    for (int f = 0; f < (EXTENDED ? nf : NP == 8 ? 24 : 12); f += !EXTENDED ? (NP == 8 ? 7 : 11) : f < 8 ? 1 : NP == 8 ? 23 : 7) begin
      put(f);
      drain("single block");
      same($sformatf("block %0d K %0d: clocks from the last beat to the first bits", f, fk[f]), t_first - t_in, BLOCK + fhalf[f] * half_clocks(fk[f]));
      same("clocks of the output", t_out - t_first, fk[f] / 2 - 1);
    end
    // all of them without a pause
    for (int f = 0; f < nf; f++) if (EXTENDED || chosen(f)) put(f);
    // one block four times: the decisions in the memory are already those of the first half iteration, which must not stop it
    if (!EXTENDED) repeat (4) put(3);
    drain("all blocks");
    note("all blocks");
    // gaps, stalls and sizes that do not exist
    for (int k = EXTENDED || NP == 8 ? 0 : 2; k < 3; k++) begin          // the last kind has all of them
      gap_pct   = k == 0 ? 40 : 10;
      stall_pct = k == 1 ? 50 : k == 2 ? 10 : 0;
      bad_pct   = k == 2 ? 80 : 10;
      for (int i = 0; i < (EXTENDED ? 40 : NP == 8 ? 6 : 3); i++) put(int'($urandom_range(EXTENDED && i % 4 == 0 ? nf - 1 : 25)));
      drain("gaps and stalls");
    end
    gap_pct   = 0;
    stall_pct = 0;
    bad_pct   = 0;
    // output closed until both buffers of both sides are full
    for (int k = EXTENDED ? 0 : NP == 8 ? 3 : 4; k < 4; k++) begin
      open = 0;
      for (int i = 0; i < 6; i++) put(k + i);
      lim = qn;
      repeat (EXTENDED ? 6000 : 1500) @(negedge clk);
      same("input waits while the output is closed", int'(in_ready), 0);
      same("bits wait", int'(out_valid), 1);
      same("blocks taken", qr - er, 4);
      stall_pct = 25 * k;
      open = 1;
      drain("output closed and opened");
      stall_pct = 0;
    end
    note("gaps, stalls");
    // one-clock resets at every offset of a run of three blocks, each followed at once by two checked ones
    off = NP == 8 ? 0 : 5;
    while (off < (NP == 8 ? 1000 : 1400)) begin
      if (qn > 19000) begin
        qn = 0;
        qr = 0;
        er = 0;
        lim = 0;
        qn_reset = 0;
      end
      put(NP == 8 ? 10 : 25 + off % 5);
      put(9);
      put(11);
      put(10);
      lim = qn;
      qn_reset = qn;
      repeat (off) @(negedge clk);
      rst = 1;
      put(off % 9);
      put(8 + off % 7);
      @(negedge clk);
      rst = 0;
      same("in_ready after a reset", int'(in_ready), 1);
      same("out_valid after a reset", int'(out_valid), 0);
      drain("after a reset");
      off += EXTENDED ? (NP == 8 ? 1 : 47) : (NP == 8 ? 143 : 995);
    end
    // a block with windows of two sub-windows stopped at every offset of two half iterations: what is left of its backward pass must
    // not reach into the smallest block, which follows at once
    if (NP == 8)
      for (int i = 0; i < 270; i += EXTENDED ? 1 : 67) begin
        put(75);
        lim = qn;
        qn_reset = qn;
        repeat (265 + i) @(negedge clk);
        rst = 1;
        put(0);
        put(16);
        @(negedge clk);
        rst = 0;
        drain("after a reset in a long window");
      end
    // the longest block stopped after each of its sub-windows: a count of sub-windows that goes on would run through further ones until the
    // next block starts, and one of them has the number of the last sub-window of that block
    lng = 0;
    nxt = 0;
    for (int f = 0; f < nf; f++) begin
      if (fk[f] == 6144 && lng == 0) lng = f;
      if (fk[f] == (NP == 32 ? 512 : 1024) && nxt == 0) nxt = f;
    end
    if (EXTENDED || NP == 8)
      for (int i = EXTENDED ? 0 : 96 / NP; i <= (EXTENDED ? 192 : 96) / NP; i++) begin
        put(lng);
        lim = qn;
        qn_reset = qn;
        repeat (3136 + 32 * i) @(negedge clk);
        rst = 1;
        put(nxt);
        @(negedge clk);
        rst = 0;
        drain("after a reset between sub-windows");
      end
    // resets while first beats with a wrong size come in nearly every clock
    for (int i = 1; i < 40; i += EXTENDED ? 1 : 13) begin
      bad_pct = 90;
      put(i % 9);
      lim = qn;
      qn_reset = qn;
      repeat (i) @(negedge clk);
      rst = 1;
      bad_pct = 0;
      put(8 + i % 7);
      @(negedge clk);
      rst = 0;
      drain("after a reset with wrong sizes");
    end
    note("resets");
  endtask

  // interleaver parameters {K, f1, f2}, written by gen_rom.py
  logic [35:0] qpp [0:188];
  task automatic load_table();
    $readmemh("qpp_tb.hex", qpp);
    for (int i = 0; i < 188; i++) begin
      f1s[int'(qpp[i][35:20])] = int'(qpp[i][19:10]);
      f2s[int'(qpp[i][35:20])] = int'(qpp[i][9:0]);
    end
    same("sizes", int'($isunknown(qpp[187])), 0);
  endtask

  initial begin
    wait (go);
    #(1s) fail("timeout");
    $display("FAIL timeout");
    $finish;
  end
endmodule
