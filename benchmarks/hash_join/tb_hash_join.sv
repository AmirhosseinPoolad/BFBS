// Self-checking bench for hash_join.
//
// The bench knows for every key how often it is in the build relation. Payloads carry the number of the tuple, so every result
// row names one probe and one build tuple. Checked: keys equal, payloads and flags right, no pair twice, the number of rows of every
// probe tuple, the counts of the end beat. The partition of a key is computed by polynomial division, for overflow and skew only.
//
// Sizes: the smallest one, two small ones, and the default. Clock counts of the header are checked too.
// The ordinary run makes every kind of test with fewer random joins, fewer reset offsets and shorter relations at the default
// size. EXTENDED=1 makes all of them.
`timescale 1ns/1ps

module tb_hash_join #(parameter bit EXTENDED = 0);
  logic clk = 0;
  always #5 clk = ~clk;
  wire f0, f1, f2, f3;
  int  e0, e1, e2, e3, c0, c1, c2, c3;
  hj_bench #(.EXTENDED(EXTENDED), .NAME("min"),     .PB(1), .AB(1),  .BB(1),  .EW(1), .FB(4)) b0 (.ck(clk), .go(1'b1), .fin(f0), .errors(e0), .checks(c0));
  hj_bench #(.EXTENDED(EXTENDED), .NAME("small"),   .PB(1), .AB(4),  .BB(3),  .EW(2), .FB(4)) b1 (.ck(clk), .go(f0),   .fin(f1), .errors(e1), .checks(c1));
  hj_bench #(.EXTENDED(EXTENDED), .NAME("medium"),  .PB(3), .AB(6),  .BB(5),  .EW(3), .FB(5)) b2 (.ck(clk), .go(f1),   .fin(f2), .errors(e2), .checks(c2));
  hj_bench #(.EXTENDED(EXTENDED), .NAME("default"), .PB(4), .AB(15), .BB(15), .EW(8), .FB(9)) b3 (.ck(clk), .go(f2),   .fin(f3), .errors(e3), .checks(c3));
  initial begin
    $display("hash_join regression EXTENDED=%0d", EXTENDED);
    wait (f3 || e0 + e1 + e2 + e3 >= 20);
    if (e0 + e1 + e2 + e3 == 0) $display("PASS %0d checks", c0 + c1 + c2 + c3);
    else $display("FAIL %0d errors", e0 + e1 + e2 + e3);
    $finish;
  end
endmodule

module hj_bench #(
  parameter bit EXTENDED = 0,
  parameter NAME = "x",
  parameter int PB = 1, AB = 4, BB = 3, EW = 2, FB = 4
) (input logic ck, go, output logic fin, output int errors, output int checks);
  localparam int NP   = 1 << PB;
  localparam int CAP  = 1 << AB;
  localparam int BIG  = AB > 10;
  localparam int MAXN = BIG ? 1 << 17 : 1 << 12;
  wire clk = ck && go && !fin;                 // no clocks for the sizes that wait or have finished

  logic             rst = 0, cmd_valid = 0, cmd_ready, in_valid = 0, in_ready, in_last = 0, out_valid, out_ready = 0, out_end, out_match;
  logic [1:0]       cmd_mode = 0, in_keep = 0;
  logic [1:0][31:0] in_key = '0, in_pay = '0;
  logic [31:0]      out_key, out_build, out_probe;
  hash_join #(.PB(PB), .AB(AB), .BB(BB), .EW(EW), .FB(FB)) dut (.*);

  // four-state arguments: an unknown value is never equal to an expected one
  task fail(input string what, input logic signed [63:0] got, input logic signed [63:0] want);
    errors++;
    if (errors <= 20) $display("ERROR %s %0t join %0d mode %0d %s: got %0h expected %0h", NAME, $time, njoin, mode, what, got, want);
  endtask
  task same(input string what, input logic signed [63:0] got, input logic signed [63:0] want);
    checks++;
    if (got !== want) fail(what, got, want);
  endtask

  // remainder of key(x) * x^32 divided by the CRC-32C polynomial, first bit of the message is bit 0
  function automatic logic [31:0] hash(input logic [31:0] key);
    logic [63:0] m;
    m = '0;
    for (int i = 0; i < 32; i++) m[63-i] = key[i];
    for (int i = 63; i >= 32; i--) if (m[i]) m = m ^ (64'h11edc6f41 << (i - 32));
    for (int i = 0; i < 32; i++) hash[i] = m[31-i];
  endfunction

  // ---- the relations ----
  logic [31:0] pool  [0:MAXN-1];               // different keys
  int          nkey  [0:MAXN-1];               // build tuples with this key
  int          bidx  [0:MAXN-1], pidx [0:MAXN-1];   // key numbers of the tuples
  logic [31:0] bpay  [0:MAXN-1], ppay [0:MAXN-1];
  int          mark  [0:MAXN-1];               // last probe tuple that met this build tuple
  int          nrow  [0:MAXN-1];               // rows of this probe tuple
  int          npart [0:NP-1];
  int          mode = 0, nb = 0, np = 0, njoin = 0, dropped = 0, rows = 0, joins_since = 0;
  int          stall = 0, gap = 0, thin = 0;   // out of 256
  logic [1:0]  full_beat = 2'b11;              // in_keep of the beats that are not thinned out
  bit          open = 0, ended = 0;
  int          cyc = 0, t_first, t_last, t_end;
  always @(posedge clk) cyc++;

  // ---- output side ----
  always @(negedge clk) out_ready = int'($urandom % 256) >= stall;
  logic        h_v = 0;
  logic [97:0] h_d;
  always @(posedge clk) begin : monitor
    int i, j;
    if (h_v && (!out_valid || {out_end, out_match, out_key, out_build, out_probe} !== h_d)) fail("row changed while waiting", 0, 0);
    h_v = out_valid === 1'b1 && !out_ready && !rst;
    h_d = {out_end, out_match, out_key, out_build, out_probe};
    if (out_valid === 1'b1 && out_ready && !rst) begin
      if (!open || ended) fail("row outside a join", out_key, 0);
      else if (out_end) begin
        ended = 1;
        t_end = cyc;
        same("rows in the end beat", out_key, rows);
        same("drops in the end beat", out_build, dropped);
        same("probe tuples in the end beat", out_probe, np);
        same("match in the end beat", out_match, 0);
      end else begin
        rows++;
        checks++;
        i = int'(out_probe[16:0]);
        if (i >= np) fail("unknown probe tuple", i, np);
        else begin
          nrow[i]++;
          if (out_probe !== ppay[i]) fail("probe payload", out_probe, ppay[i]);
          if (out_key !== pool[pidx[i]]) fail("key", out_key, pool[pidx[i]]);
          if (mode == 2 || !out_match) begin
            if (out_build !== 0) fail("build payload not 0", out_build, 0);
            if (out_match !== (mode == 2)) fail("match", out_match, mode == 2);
            if (mode == 0) fail("row without partner", out_key, 0);
          end else begin
            j = int'(out_build[16:0]);
            if (mode == 3) fail("row with partner", out_key, 0);
            if (j >= nb) fail("unknown build tuple", j, nb);
            else begin
              if (out_build !== bpay[j]) fail("build payload", out_build, bpay[j]);
              if (bidx[j] != pidx[i]) fail("pair with different keys", pool[bidx[j]], out_key);
              if (mark[j] == i + 1) fail("pair twice", i, j);
              mark[j] = i + 1;
            end
          end
        end
      end
    end
  end

  // ---- input side ----
  task clocks(input int n); repeat (n) @(negedge clk); endtask

  task send_beat(input logic last, input logic [1:0] keep, input logic [31:0] k0, input logic [31:0] p0, input logic [31:0] k1, input logic [31:0] p1);
    int t;
    bit ok;
    while (int'($urandom % 256) < gap) @(negedge clk);
    in_valid = 1; in_last = last; in_keep = keep; in_key = {k1, k0}; in_pay = {p1, p0};
    ok = 0;
    for (t = 0; t < 100000 && !ok; t++) begin
      #1 ok = in_ready === 1'b1;
      if (ok) t_last = cyc;
      @(negedge clk);
    end
    if (!ok) fail("input not accepted", 0, 1);
    in_valid = 0;
    in_key = {$urandom, $urandom};
    in_pay = {$urandom, $urandom};
  endtask

  // a relation; n tuples, some beats with one tuple or none
  task send(input bit build, input int n);
    int i, a, b;
    logic [1:0] k;
    bit fin_beat;
    i = 0;
    fin_beat = 0;
    t_first = -1;
    while (!fin_beat) begin
      k = int'($urandom % 256) < thin ? 2'($urandom) : full_beat;
      if (n - i == 1 && k == 2'b11) k = 2'b01 << ($urandom % 2);
      if (n - i == 0) k = 2'b00;
      a = i; b = i + int'(k[0]);
      i = i + int'(k[0]) + int'(k[1]);
      fin_beat = i == n && (n == 0 || $urandom % 4 != 0 || k == 0);
      send_beat(fin_beat, k, !k[0] ? $urandom : build ? pool[bidx[a]] : pool[pidx[a]], !k[0] ? $urandom : build ? bpay[a] : ppay[a],
                !k[1] ? $urandom : build ? pool[bidx[b]] : pool[pidx[b]], !k[1] ? $urandom : build ? bpay[b] : ppay[b]);
      if (t_first < 0) t_first = t_last;
    end
  endtask

  // The hash is linear: hs[i] is the hash of key bit i, and inv[i] the key whose hash is bit i.
  logic [31:0] hs [0:31], inv [0:31];
  task invert;
    logic [31:0] a [0:31];
    logic [31:0] x;
    int q;
    for (int i = 0; i < 32; i++) begin
      hs[i] = hash(32'd1 << i);
      a[i] = hs[i];
      inv[i] = 32'd1 << i;
    end
    for (int c = 0; c < 32; c++) begin
      q = c;
      while (q < 31 && !a[q][c]) q++;
      x = a[c]; a[c] = a[q]; a[q] = x;
      x = inv[c]; inv[c] = inv[q]; inv[q] = x;
      for (int i = 0; i < 32; i++) if (i != c && a[i][c]) begin a[i] = a[i] ^ a[c]; inv[i] = inv[i] ^ inv[c]; end
    end
    for (int i = 0; i < 20; i++) begin
      x = $urandom;
      if (hash(unhash(x)) !== x || qhash(x) !== hash(x)) begin $display("ERROR the bench cannot invert the hash"); errors++; end
    end
  endtask
  function automatic logic [31:0] qhash(input logic [31:0] k);
    qhash = '0;
    for (int i = 0; i < 32; i++) if (k[i]) qhash = qhash ^ hs[i];
  endfunction
  function automatic logic [31:0] unhash(input logic [31:0] h);
    unhash = '0;
    for (int i = 0; i < 32; i++) if (h[i]) unhash = unhash ^ inv[i];
  endfunction

  // Keys: style 0 any, 1 all in partition 0, 2 all in the last bucket of partition 0, 3 evenly over the partitions, and the numbers
  // k, k + 30000, k + 60000 .. in one bucket. Numbers 0 .. kb-1 are used by the build
  // relation, the probe relation uses 0 .. kp-1.
  logic [31:0] key_s = 32'h1;
  task make_keys(input int n, input int style);
    for (int k = 0; k < n; k++) begin
      key_s = key_s * 32'd1664525 + 32'd1013904223;         // full period, also in the low bits: no key twice
      case (style)
        0:       pool[k] = {key_s[15:0], key_s[31:16]};
        1:       pool[k] = unhash(key_s << PB);
        3:       pool[k] = unhash(((k / 30000) << (PB + BB)) | (k % 30000));
        default: pool[k] = unhash({key_s[31-PB-BB:0], {BB{1'b1}}, {PB{1'b0}}});
      endcase
    end
    if (style == 0 && n > 3) begin pool[0] = 32'h0; pool[1] = 32'hffffffff; pool[2] = pool[3] ^ 32'h80000000; end
  endtask

  task relations(input int b, input int p, input int kb, input int kp, input int style, input bit each);
    logic [31:0] h;
    nb = b; np = p; dropped = 0;
    make_keys(kb > kp ? kb : kp, style);
    for (int k = 0; k < (kb > kp ? kb : kp); k++) nkey[k] = 0;
    for (int q = 0; q < NP; q++) npart[q] = 0;
    for (int j = 0; j < nb; j++) begin
      bidx[j] = each ? j % kb : int'($urandom % kb);
      bpay[j] = {15'($urandom), 17'(j)};
      mark[j] = 0;
      nkey[bidx[j]]++;
      h = qhash(pool[bidx[j]]);
      npart[h[PB-1:0]]++;
      if (npart[h[PB-1:0]] > CAP) dropped++;
    end
    for (int i = 0; i < np; i++) begin
      pidx[i] = each ? i % kp : int'($urandom % kp);
      ppay[i] = {15'($urandom), 17'(i)};
      nrow[i] = 0;
    end
  endtask

  task command(input int m);
    int t;
    mode = m;
    for (t = 0; t < 100000 && cmd_ready !== 1'b1; t++) @(negedge clk);
    if (cmd_ready !== 1'b1) fail("command not accepted", 0, 1);
    rows = 0; ended = 0; open = 1;
    cmd_valid = 1; cmd_mode = 2'(m);
    @(negedge clk);
    cmd_valid = 0; cmd_mode = 2'($urandom);
    njoin++;
  endtask

  int tp0;                                     // clock of the first probe beat
  task finish;
    int t, want;
    for (t = 0; t < 4000000 && !ended; t++) @(negedge clk);
    if (!ended) fail("join does not end", 0, 1);
    open = 0;
    if (dropped == 0)
      for (int i = 0; i < np; i++) begin
        want = nkey[pidx[i]];
        case (mode)
          1: if (want == 0) want = 1;
          2: want = want != 0;
          3: want = want == 0;
          default: ;
        endcase
        checks++;
        if (nrow[i] != want) fail("rows of a probe tuple", nrow[i], want);
      end
  endtask

  task join_all(input int m);
    command(m);
    send(1, nb);
    send(0, np);
    tp0 = t_first;
    finish;
  endtask

  task pulse_reset(input int n);
    int t;
    rst = 1; clocks(n); rst = 0;
    open = 0; ended = 0;
    in_valid = 0; cmd_valid = 0;
    t = 0;
    while (cmd_ready !== 1'b1 && t < 4 * (1 << BB)) begin @(negedge clk); t++; end
    same("clocks of clearing after reset", t, 1 << BB);
  endtask

  // Clocks for one probe tuple, from the difference of two joins. The build relation is one key b times. miss 0: the same key is
  // probed, 1: another key of the same bucket, 2 and 3: a key whose bucket differs in the highest or the lowest bit only.
  task rate(input int m, input int b, input int miss, input int want);
    int t [2];
    gap = 0; stall = 0; thin = 0;
    for (int q = 0; q < 2; q++) begin
      relations(b, 60 + 60 * q, 1, 1, 0, 1);
      if (miss != 0) begin
        pool[0] = unhash(32'd0);
        pool[1] = unhash(miss == 1 ? 32'd1 << (PB + BB) : miss == 2 ? 32'd1 << (PB + BB - 1) : 32'd1 << PB);
        nkey[1] = 0;
        for (int i = 0; i < np; i++) pidx[i] = 1;
      end
      join_all(m);
      t[q] = t_end - tp0;
    end
    same("clocks for 60 probe tuples", t[1] - t[0], 60 * want);
  endtask

  // one partition builds a tuple per clock, also if all come on one lane: from the first build beat to the first probe beat, difference of two sizes
  task build_rate(input logic [1:0] keep);
    int t [2];
    gap = 0; stall = 0; thin = 0;
    for (int q = 0; q < 2; q++) begin
      relations(q ? CAP : CAP / 2, 2, CAP, CAP, 1, 1);
      command(0);
      full_beat = keep;
      send(1, nb); t[q] = -t_first;
      full_beat = 2'b11;
      send(0, np); t[q] += t_first;
      finish;
    end
    same("clocks for building half a partition", t[1] - t[0], CAP / 2);
  endtask

  // Every probe tuple has 8 rows and the output is slow, so all partitions and both lanes wait. In rows 200 .. 1800 every
  // partition comes at least once in 2 * NP rows, and in one partition the lanes (even and odd tuples) alternate.
  bit fair_on = 0;
  int fair_last [0:NP-1], fair_run [0:NP-1], fair_lane [0:NP-1];
  int fair_rows = 0;
  always @(posedge clk) if (fair_on && out_valid && out_ready && !out_end) begin : watch
    logic [31:0] h;
    int p;
    h = qhash(out_key);
    p = int'(h[PB-1:0]);
    fair_run[p] = int'(out_probe[0]) == fair_lane[p] ? fair_run[p] + 1 : 1;
    fair_lane[p] = int'(out_probe[0]);
    if (fair_rows >= 200 && fair_rows < 1800) begin
      checks += 2;
      if (fair_rows - fair_last[p] > 2 * NP) fail("rows until a partition comes again", fair_rows - fair_last[p], 2 * NP);
      if (fair_run[p] > 8) fail("rows in a row from one lane", fair_run[p], 8);
    end
    fair_last[p] = fair_rows;
    fair_rows++;
  end
  task fair;
    gap = 0; stall = 128; thin = 0;
    relations(64 * NP, 50 * NP, 8 * NP, 8 * NP, 3, 1);
    for (int i = 0; i < np; i++) pidx[i] = (i / 2) % NP + NP * int'($urandom % 8);
    for (int q = 0; q < NP; q++) begin fair_last[q] = 0; fair_run[q] = 0; fair_lane[q] = 0; end
    fair_rows = 0; fair_on = 1;
    join_all(0);
    fair_on = 0;
    same("rows of the fairness test", fair_rows, 400 * NP);
    stall = 0;
  endtask

  // two probe tuples per clock are expected (or as many clocks as given)
  task probe_speed(input string what, input int want);
    gap = 0; stall = 0; thin = 0;
    command(0); send(1, nb);
    send(0, np); tp0 = t_first; finish;
    $display("  probe of %0d tuples, %s: %0d rows, %0d clocks", np, what, rows, t_end - tp0);
    checks++;
    if (t_end - tp0 > want + want / 50) fail(what, t_end - tp0, want);
  endtask

  initial begin
    int cap_all;
    fin = 0; errors = 0; checks = 0;
    wait (go);
    @(negedge clk);
    invert;
    pulse_reset(1);
    // smallest joins and all modes, with and without partners, then random ones of any size below the capacity
    for (int m = 0; m < 4; m++) begin
      relations(0, 0, 1, 1, 0, 0); join_all(m);
      relations(0, 5, 1, 4, 0, 0); join_all(m);
      relations(1, 0, 1, 1, 0, 0); join_all(m);
      relations(2, 9, 1, 2, 0, 0); join_all(m);
    end
    for (int n = 0; n < (BIG ? 12 : PB > 1 ? (EXTENDED ? 120 : 50) : EXTENDED ? 300 : 90); n++) begin
      gap = $urandom % 2 ? 0 : int'($urandom % 200);
      stall = $urandom % 2 ? 0 : int'($urandom % 240);
      thin = $urandom % 2 ? 0 : int'($urandom % 256);
      cap_all = BIG ? 1500 : CAP;                              // cannot overflow, even in one partition
      relations(int'($urandom % (cap_all + 1)), int'($urandom % (BIG ? 1500 : 150)), 1 + int'($urandom % (cap_all * 2)), 1 + int'($urandom % (cap_all * 3)),
                BIG ? int'($urandom % 2) : int'($urandom % 3), 0);
      join_all(int'($urandom % 4));
    end
    // every partition full to the last place and beyond; each key probed once, so every tuple kept gives one row
    for (int n = 0; n < (BIG ? 1 : EXTENDED ? 12 : 4); n++) begin
      gap = 0; stall = n % 3 == 2 ? 128 : 0; thin = 0;
      nb = BIG ? CAP + 7 : n[0] ? CAP + 1 : 3 * NP * CAP;
      if (BIG && !EXTENDED) begin
        relations(nb, 2000, nb, nb, 1, 1);                     // half of the probes for the last places and the tuples beyond them
        for (int i = 0; i < np; i++) pidx[i] = i % 2 ? nb - 1000 + i / 2 : i / 2;
      end else relations(nb, nb, nb, nb, BIG || n[0] ? 1 : 0, 1);
      join_all(0);
      same("rows of a join with drops", rows, np - dropped);
    end
    if (EXTENDED || !BIG) begin
      relations(CAP, CAP, CAP, CAP, 1, 1);
      join_all(0);
    end
    // clocks per probe tuple
    rate(0, 0, 0, 4);
    rate(1, 0, 0, 5);
    if (CAP >= 8) begin
      rate(0, 5, 0, 14);
      rate(1, 5, 0, 14);
      rate(2, 5, 0, 6);
      rate(3, 5, 0, 6);
      rate(0, 5, 1, 14);
      rate(1, 5, 1, 15);
      rate(2, 5, 1, 14);
      rate(3, 5, 1, 15);
      rate(0, 5, 2, 4);
      rate(0, 5, 3, 4);
      if (EXTENDED || !BIG) begin
        build_rate(2'b11);
        build_rate(2'b01);
        build_rate(2'b10);
      end
    end
    if (PB == 3) fair;
    // reset in every phase, the next join must not see the old one
    for (int o = BIG && !EXTENDED ? 1 : 0; o < (BIG ? (EXTENDED ? 3 : 2) : 160); o += EXTENDED ? 1 : 3) begin
      gap = 0; stall = o % 2 ? 0 : 200; thin = 0;
      relations(CAP > 40 ? 40 : CAP, 40, 6, 9, 0, 0);
      fork
        begin : run
          command(o % 4);
          send(1, nb);
          send(0, np);
          clocks(1000);
        end
        begin
          clocks(BIG ? 12 + 25 * o : 1 + o / 2);
          disable run;
        end
      join
      pulse_reset(1);
      relations(CAP > 40 ? 40 : CAP, 40, 9, 12, 0, 0);
      stall = 0;
      join_all((o + 1) % 4);
    end
    // reset at the end of a join: the end beat waits (0 .. 3), is taken in the reset clock (4) or was taken 1 to 3 clocks before
    // (5 .. 7), and with nothing under way, without (8) and with a command at the port (9)
    for (int o = 0; o < (BIG ? (EXTENDED ? 2 : 0) : 10); o++) begin
      gap = 0; stall = 256; thin = 0;                          // output closed
      relations(2, 6, 1, 2, 0, 0);
      for (int i = 0; i < np; i++) pidx[i] = 1;                // no partners, so the end beat is the only one
      command(0);
      send(1, nb);
      send(0, np);
      for (int t = 0; t < 2000 && !(out_valid === 1'b1 && out_end === 1'b1); t++) @(negedge clk);
      same("end beat before a reset", {out_valid, out_end}, 2'b11);
      if (o < 4) clocks(o);
      else begin
        #1 stall = 0;
        clocks(o < 8 ? o - 3 : 8);
        same("end beat taken before a reset", ended, o > 4);
        cmd_valid = o == 9;
      end
      pulse_reset(1);
      stall = 0;
      relations(CAP > 40 ? 40 : CAP, 40, 9, 12, 0, 0);
      join_all(o % 4);
    end
    if (BIG && !EXTENDED) begin
      // the speeds of the long relations below with 20000 tuples
      gap = 0; stall = 0; thin = 0;
      relations(20000, 20000, 20000, 20000, 0, 1);
      command(0); send(1, nb);
      checks++;
      if (t_last - t_first > 10100) fail("clocks of the build", t_last - t_first, 10000);
      send(0, np); tp0 = t_first; finish;
      checks++;
      if (t_end - tp0 > 20400) fail("a row each", t_end - tp0, 20000);
      // chains of two nodes; a row for every third probe tuple
      relations(20000, 20000, 60000, 120000, 3, 1);
      for (int k = 0; k < 60000; k++) nkey[k] = int'(k % 30000 < 10000 && k < 40000);
      for (int k = 0; k < nb; k++) bidx[k] = k < 10000 ? k : k + 20000;
      for (int k = 0; k < np; k++) pidx[k] = k % 3 != 0 ? 60000 + k % 10000 : k % 2 != 0 ? k / 2 : 30000 + k / 2;
      probe_speed("chains of two nodes, a row for every third", 10000);
    end
    if (BIG && EXTENDED) begin
      // two tuples per clock in both relations; every probe tuple has a row, so the output port sets the time of the probe
      gap = 0; stall = 0; thin = 0;
      relations(60000, 60000, 60000, 60000, 0, 1);
      command(0); send(1, nb);
      $display("  build of 60000 tuples: %0d clocks", t_last - t_first);
      checks++;
      if (t_last - t_first > 30200) fail("clocks of the build", t_last - t_first, 30000);
      send(0, np); finish;
      relations(60000, 60000, 60000, 60000, 0, 1);
      probe_speed("a row each", 60000);
      relations(60000, 60000, 60000, 120000, 0, 1);
      for (int i = 0; i < np; i++) pidx[i] = i % 3 == 0 ? i : 60000 + i;
      probe_speed("a row for every third", 30000);
      relations(60000, 60000, 60000, 120000, 3, 1);
      for (int i = 0; i < np; i++) pidx[i] = 60000 + i;
      probe_speed("chains of two nodes, no rows", 30000);
    end
    if (BIG) begin
      // The join number comes round: 1 .. 2^EW - 1, so after 2^EW - 2 empty joins the next one has the number of the last build.
      // It probes the keys built then; the old heads must be gone.
      nb = 0; np = 0; dropped = 0;
      repeat ((1 << EW) - 2) join_all(0);
      nb = 0; np = 2000; mode = 1;
      for (int i = 0; i < np; i++) pidx[i] = bidx[i];
      for (int k = 0; k < MAXN; k++) nkey[k] = 0;
      for (int i = 0; i < np; i++) nrow[i] = 0;
      join_all(1);
    end
    $display("%s: %0d joins, %0d checks, %0d errors", NAME, njoin, checks, errors);
    fin = 1;
  end
endmodule
