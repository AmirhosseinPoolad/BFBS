// Testbench of btree_index. Each bt_test drives one size against a model that knows no nodes and no pointers: a table over all
// keys in use (present, value) and, for each key, whether a leaf or a node of a higher level begins there. From that follow every
// answer beat by beat, the refused INSERTs, the number of entries and the height.
//   - ascending, descending and random filling until no leaf is free, deletion of everything, filling again
//   - random mixes of all commands with gaps and stalls, keys that lie close together, ranges from empty to everything
//   - clocks: SEARCH, INSERT into different leaves and into the same leaf, splits, RANGE
//   - one-clock resets at every clock of a stream with splits; the same stream must then take the same clocks again
`timescale 1ns/1ps
module bt_test #(
  parameter int KW = 8, VW = 8, LM = 2, LN = 5,
  parameter int NI = 1 << KW,                   // keys in use: OFF + STEP * i
  parameter longint STEP = 1, OFF = 0,
  parameter int NRAND = 20000,
  parameter bit SWEEP = 0,
  parameter bit FILL = 1,                       // until no leaf is free, in three orders
  parameter bit BIG = 0,                        // default size: filled once in ascending order, then a mix
  parameter bit CASCADES_ONLY = 0,
  parameter string NAME = ""
) (
  input  logic clk,
  output logic done,
  output int   errs,
  output int   checks
);
  localparam int M = 1 << LM, H = M / 2, EW = KW + VW, TW = 8;
  localparam int LV = (LN <= LM) ? 1 : 2 + (LN - LM - 1) / (LM - 1);   // levels above the leaves
  localparam logic [1:0] SEARCH = 2'd0, INSERT = 2'd1, DELETE = 2'd2, RANGE = 2'd3;
  logic                   rst = 1'b1, cmd_valid = 1'b0, cmd_ready, out_valid, out_ready = 1'b1, out_last;
  logic [1:0]             cmd_op = '0, out_status;
  logic [TW-1:0]          cmd_tag = '0, out_tag;
  logic [KW-1:0]          cmd_key = '0;
  logic [VW-1:0]          cmd_value = '0;
  logic [3:0]             out_mask, height;
  logic [3:0][EW-1:0]     out_data;
  logic [LN+LM:0]         entries;
  logic                   ck;
  assign ck = clk && !done;
  btree_index #(.KW(KW), .VW(VW), .TW(TW), .LM(LM), .LN(LN)) dut (.clk(ck), .*);

  task automatic bad(input string what);
    errs++;
    if (errs < 20) $display("ERROR %s %s t=%0t", NAME, what, $time);
  endtask

  // ------------------------------------------------------------------------------------------------ model
  logic          here [NI];
  logic [VW-1:0] val [NI];
  int            bl [NI];                       // highest level with a node that begins at this key, -1: none
  int            top = 0;                       // highest key used since the last reset: nothing begins or is present above
  int            m_entries = 0, m_leaves = 1, m_height = 1;
  int            n_split = 0, n_inner = 0, n_full = 0, n_empty = 0, n_multi = 0, n_dead = 0, n_max = 0;
  typedef logic [TW+2+1+4+4*EW-1:0] beat_t;
  beat_t exp [$];

  task automatic clear();
    for (int i = 0; i < NI; i++) begin here[i] = 1'b0; bl[i] = -1; end
    top = 0;
    m_entries = 0; m_leaves = 1; m_height = 1;
    exp.delete();
  endtask
  function automatic logic [KW-1:0] key_of(input int i);
    key_of = KW'(OFF + STEP * i);
  endfunction
  function automatic int below(input longint key);        // last key in use that is not above, -1: none
    below = (key < OFF) ? -1 : int'((key - OFF) / STEP);
    if (below >= NI) below = NI - 1;
  endfunction
  function automatic int first_of(input int i, input int level);
    int j;
    j = (i < 0) ? 0 : i;
    while (j > 0 && bl[j] < level) j--;
    first_of = j;
  endfunction
  function automatic int next_of(input int i, input int level);
    int j;
    j = i + 1;
    while (j <= top && bl[j] < level) j++;
    next_of = (j > top) ? NI : j;
  endfunction

  task automatic grow(input int i);             // a key goes into a full leaf
    int s, e, n, b, level;
    b = 0; n = 0;
    s = first_of(i, 0); e = next_of(s, 0);
    for (int j = s; j < e && j <= top; j++) if (here[j] || j == i) begin if (n == H + 1) b = j; n++; end
    bl[b] = 0; m_leaves++; n_split++;
    level = 1;
    while (level > 0) begin
      if (level == m_height) begin m_height++; level = 0; end
      else begin
        s = first_of(b, level); e = next_of(s, level); n = 0;
        for (int j = s; j < e && j <= top; j++) if (j == s || bl[j] >= level - 1) begin if (n == H + 1) b = j; n++; end
        if (n <= M) level = 0;
        else begin bl[b] = level; level++; n_inner++; end
      end
    end
  endtask

  task automatic model(input logic [1:0] op, input logic [TW-1:0] tag, input logic [KW-1:0] key, input logic [VW-1:0] value);
    int i, s, e, n, lo, hi, group, leaves;
    logic hit, over, more;
    logic [3:0] mask;
    logic [3:0][EW-1:0] d;
    beat_t held;
    logic have;
    i = below(longint'(key));
    if (op != RANGE) begin
      hit = i >= 0 && key_of(i) == key && here[(i < 0) ? 0 : i];
      d = '0;
      if (hit) d[0] = {key, val[i]};
      mask = {3'b0, hit};
      if (op == INSERT && !hit) begin
        s = first_of(i, 0); e = next_of(s, 0); n = 0;
        for (int j = s; j < e && j <= top; j++) if (here[j]) n++;
        if (n == M && m_leaves == (1 << LN)) begin
          exp.push_back({tag, 2'd2, 1'b1, 4'd0, d}); n_full++;
        end else begin
          if (i > top) top = i;
          if (n == M) grow(i);
          here[i] = 1'b1; val[i] = value; m_entries++;
          exp.push_back({tag, 2'd0, 1'b1, mask, d});
        end
      end else begin
        exp.push_back({tag, 1'b0, hit, 1'b1, mask, d});
        if (hit && op == INSERT) val[i] = value;
        if (hit && op == DELETE) begin here[i] = 1'b0; m_entries--; end
      end
      if (m_entries > n_max) n_max = m_entries;
    end else begin
      hi = below(longint'(KW'(value)));
      lo = (i >= 0 && key_of(i) == key) ? i : i + 1;
      s = first_of(i, 0); have = 1'b0; held = '0; more = 1'b1; leaves = 0;
      while (more) begin                        // leaf by leaf; a beat is held back until it is known whether it is the last
        e = next_of(s, 0); n = 0; group = -1; over = 1'b0; mask = '0; d = '0; leaves++;
        for (int j = s; j < e && j <= top; j++) if (here[j]) begin
          if (j >= lo && j <= hi) begin
            if (group != n / 4) begin
              if (group >= 0) exp.push_back({tag, 2'd3, 1'b0, mask, d});
              mask = '0; d = '0; group = n / 4;
            end
            mask[n%4] = 1'b1; d[n%4] = {key_of(j), val[j]};
          end
          if (j > hi) over = 1'b1;
          n++;
        end
        if (n == 0) n_dead++;
        more = !over && e < NI;
        if (group >= 0 || !more) exp.push_back({tag, 2'd3, !more, mask, d});
        s = e;
      end
      if (mask == '0) n_empty++;
      if (leaves > 2) n_multi++;
    end
  endtask

  // ------------------------------------------------------------------------------------------------ monitor
  int   now = 0, n_in = 0, n_out = 0, last_in = 0, first_out = 0, last_out = 0, n_stall = 0, n_wait = 0;
  logic checking_empty = 1'b0;
  int   accept_at = 0;
  logic [TW+7+4*EW-1:0] held_o;
  logic was = 1'b0;
  int   stalls = 0, hold = 0, block_at = -1;
  always @(posedge ck) begin
    beat_t x;
    now++;
    if (rst) begin
      if (cmd_ready !== 1'b0) bad("cmd_ready during reset");
      was = 1'b0;
    end else begin
      if (cmd_ready === 1'bx || out_valid === 1'bx) bad("unknown handshake");
      if (was && (!out_valid || {out_tag, out_status, out_last, out_mask, out_data} !== held_o)) bad("waiting beat changed");
      if (out_valid && out_ready) begin
        checks++;
        if (checking_empty && {out_status, out_last, out_mask} !== {RANGE, 1'b1, 4'b0000})
          bad("expected an empty final RANGE beat");
        if (exp.size() == 0) bad("beat without a command");
        else begin
          x = exp.pop_front();
          for (int l = 0; l < 4; l++) if (!x[4*EW+l]) begin x[EW*l +: EW] = '0; if (!out_mask[l]) x[EW*l +: EW] = out_data[l]; end
          if ({out_tag, out_status, out_last, out_mask, out_data} !== x)
            bad($sformatf("answer tag %h status %0d last %b mask %b data %h, expected %h %0d %b %b %h", out_tag, out_status, out_last, out_mask, out_data,
                          x[4*EW+7 +: TW], x[4*EW+5 +: 2], x[4*EW+4], x[4*EW +: 4], x[4*EW-1:0]));
        end
        if (n_out == 0) first_out = now;
        n_out++; last_out = now;
      end
      was = out_valid && !out_ready; held_o = {out_tag, out_status, out_last, out_mask, out_data};
      if (was) n_stall++;
      if (cmd_valid && !cmd_ready) n_wait++;
    end
  end
  always @(negedge ck) begin
    if (block_at >= 0 && now >= block_at) hold = 1;
    if (hold > 0) hold--;
    else if (stalls > 0 && $urandom_range(99) < stalls) hold = ($urandom_range(9) == 0) ? 60 : $urandom_range(4, 1);
    out_ready = hold == 0 && !(block_at >= 0 && now >= block_at);
  end

  // ------------------------------------------------------------------------------------------------ drivers
  // The model runs in the clock in which a command is taken. The clock of the last acceptance is in accept_at.
  int gaps = 0;
  logic [TW-1:0] tag = '0;
  task automatic send(input logic [1:0] op, input logic [KW-1:0] key, input logic [VW-1:0] value);
    logic ok;
    int   k;
    while (gaps > 0 && $urandom_range(99) < gaps) @(negedge ck);
    cmd_valid = 1'b1; cmd_op = op; cmd_tag = tag; cmd_key = key; cmd_value = value;
    ok = 1'b0; k = 0;
    while (!ok) begin
      #4; ok = cmd_ready;                       // settled, before the edge
      if (ok) model(op, tag, key, value);
      @(posedge ck);
      if (ok) begin accept_at = now; n_in++; end
      k++;
      if (k > 20 * NI + 20000) begin bad("command blocked"); $fatal(1, "FAIL: command blocked"); end
      @(negedge ck);
    end
    tag++;
    cmd_valid = 1'b0; cmd_op = 2'($urandom); cmd_tag = TW'($urandom); cmd_key = KW'($urandom); cmd_value = VW'($urandom);
  endtask
  task automatic drain();
    int k;
    k = 0;
    while (exp.size() != 0 && k < 20 * NI + 20000) begin @(negedge ck); k++; end
    if (exp.size() != 0) begin bad("answers missing"); exp.delete(); end
    checks++;
    if (int'(entries) !== m_entries) bad($sformatf("entries %0d, expected %0d", entries, m_entries));
    // A final splitting INSERT can return while its separator is still moving up the tree.
    repeat (4 * LV + 4) @(negedge ck);
    checks++;
    if (int'(height) !== m_height) bad($sformatf("height %0d, expected %0d", height, m_height));
  endtask
  int n_rst = 0, n_full_rst = 0;                // resets of the sweep; resets with a second beat waiting
  task automatic reset(input int clocks);       // from a falling edge to a falling edge
    rst = 1'b1;
    block_at = -1; hold = 0;
    if (dut.w_v === 1'b1) n_full_rst++;
    #1; clear();
    repeat (clocks) @(negedge ck);
    rst = 1'b0; cmd_valid = 1'b0; was = 1'b0;
  endtask

  // order: 0 ascending, 1 descending, 2 random
  task automatic fill(input int order, input int limit);
    int i, full0;
    full0 = n_full;
    for (int n = 0; n < limit && n_full < full0 + 3; n++) begin
      i = order == 0 ? n : order == 1 ? NI - 1 - n : $urandom_range(NI - 1);
      if (i >= 0 && i < NI) send(INSERT, key_of(i), VW'($urandom));
    end
    drain();
    $display("%s order %0d: %0d entries, %0d leaves, height %0d, %0d INSERTs refused", NAME, order, m_entries, m_leaves, m_height, n_full - full0);
    $fflush;
  endtask

  function automatic logic [KW-1:0] near(input int i);     // a key in use or one beside it
    near = key_of(i);
    if (STEP > 1 && $urandom_range(3) == 0) near = near + KW'($urandom_range(int'(STEP) - 1));
    if ($urandom_range(50) == 0) near = '0;
    if ($urandom_range(50) == 0) near = '1;
  endfunction
  int centre = 0;
  task automatic mix(input int n, input int ins, input int del, input int rng, input int span);
    int i, p, j;
    for (int k = 0; k < n; k++) begin
      if ($urandom_range(19) == 0) centre = $urandom_range(NI - 1);
      i = $urandom_range(3) == 0 ? $urandom_range(NI - 1) : centre + $urandom_range(M);
      if (i >= NI) i = NI - 1;
      p = $urandom_range(99);
      if (p < ins) send(INSERT, key_of(i), VW'($urandom));
      else if (p < ins + del) send(DELETE, near(i), VW'($urandom));
      else if (p < ins + del + rng) begin
        j = i + $urandom_range(span + 2) - 2;
        if (j < 0) j = 0;
        if (j >= NI) j = NI - 1;
        send(RANGE, near(i), (VW'($urandom) << KW) | VW'(near(j)));
      end else send(SEARCH, near(i), VW'($urandom));
    end
  endtask

  // ------------------------------------------------------------------------------------------------ clocks
  int depth = 0;
  task automatic speed();
    int t0, i, b0, s0, w0, k0, e0, cnt;
    drain();
    // SEARCH: one per clock, taken and answered, and the latency
    n_out = 0;
    send(SEARCH, key_of(0), '0); t0 = accept_at; drain();
    depth = last_out - t0;
    checks++;
    if (depth != 3 * LV + 7) bad($sformatf("latency %0d", depth));
    n_out = 0; w0 = n_wait;
    for (int n = 0; n < 300; n++) begin send(SEARCH, key_of($urandom_range(NI - 1)), '0); if (n == 0) t0 = accept_at; end
    checks++;
    if (accept_at - t0 != 299 || n_wait != w0) bad("SEARCH held");
    drain();
    if (last_out - first_out != 299) bad("SEARCH answers not one per clock");
    // the same leaf, no split: 3 clocks each
    s0 = n_split; n_out = 0;
    for (int n = 0; n < 60; n++) send(n % 2 ? INSERT : DELETE, key_of(1), VW'(n));
    drain();
    checks++;
    if (n_split == s0 && last_out - first_out != 3 * 59) bad($sformatf("%0d clocks for 60 commands to one leaf", last_out - first_out));
    // INSERT and DELETE of present keys two or more leaves apart: one per clock
    if (m_leaves > 12) begin
      n_out = 0; cnt = 0; i = 0;
      for (int n = 0; n < 40; n++) begin
        i = next_of(i, 0); if (i >= NI) i = 0;
        i = next_of(i, 0); if (i >= NI) i = 0;
        send(DELETE, key_of(i), '0);
      end
      drain();
      checks++;
      if (last_out - first_out != 39) bad("DELETE of different leaves held");
    end
  endtask
  task automatic speed_range();                 // a leaf every 3 clocks, or its beats
    int t0, b, s, e, n, need, prev;
    drain();
    n_out = 0;
    send(RANGE, '0, '1);
    b = exp.size(); drain();
    need = 0; s = 0; prev = 0;
    while (s < NI) begin
      e = next_of(s, 0); n = 0;
      for (int j = s; j < e && j <= top; j++) if (here[j]) n++;
      need += (n > 12) ? 4 : 3;
      s = e;
    end
    checks++;
    if (last_out - first_out > need || n_out != b) bad($sformatf("RANGE over everything: %0d clocks, at most %0d", last_out - first_out, need));
    $display("%s: latency %0d; %0d entries in %0d leaves by RANGE in %0d clocks", NAME, depth, m_entries, m_leaves, last_out - first_out);
  endtask
  int most = 0;                                 // inner nodes divided by one INSERT
  task automatic speed_split();                 // an empty index grows; each split has a SEARCH behind it
    int s0, k0;
    reset(1);
    for (int n = 0; n < NI && m_leaves < (1 << LN); n++) begin
      n_out = 0; s0 = n_split; k0 = n_inner;
      send(INSERT, key_of(n), VW'(n));
      send(SEARCH, key_of(n), '0);
      drain();
      k0 = n_inner - k0;
      if (n_split != s0) begin
        checks++;
        if (k0 > most) most = k0;
        if (last_out - first_out != 3 * LV + 8 + 4 * k0) bad($sformatf("split: answer behind it after %0d clocks, %0d inner nodes", last_out - first_out, k0));
      end
    end
    $display("%s: clocks of splits checked, up to %0d inner nodes divided at once, height %0d", NAME, most, m_height);
  endtask

  // Stop immediately after the INSERT that splits the old root. No queued lookup can hide the height update.
  task automatic final_cascade(input int count, input int target_height);
    reset(1);
    for (int i = 0; i < count - 1; i++) send(INSERT, key_of(i), VW'(i + 1));
    if (m_height != target_height - 1) bad("wrong height before final INSERT in reference");
    send(INSERT, key_of(count - 1), VW'(count));
    drain();
    if (m_entries != count || m_height != target_height) bad("final INSERT did not grow the reference root");
    $display("%s final split: %0d inserts, entries %0d, settled height %0d", NAME, count, entries, height);
    // One SEARCH per key goes through the separators that the inner splits handed up; the RANGE follows the leaf links.
    for (int i = 0; i < count; i++) send(SEARCH, key_of(i), '0);
    send(RANGE, '0, '1);
    drain();
  endtask

  task automatic empty_tree(input int order);
    int before_range, key_index;
    for (int pass = 0; pass < 2; pass++) begin
      for (int n = 0; n < NI; n++) begin
        key_index = order == 1 ? n : NI - 1 - n;
        if ((n % 3 == order) == (pass == 1)) send(DELETE, key_of(key_index), '0);
      end
      if (pass == 0) send(RANGE, '0, '1);
    end
    drain();
    checks++;
    if (m_entries != 0 || entries !== '0) bad("live entries after both deletion passes");
    before_range = n_out;
    checking_empty = 1'b1;
    send(RANGE, '0, '1);
    drain();
    checking_empty = 1'b0;
    checks++;
    if (n_out - before_range != 1) bad("empty scan must return exactly one beat");
    $display("%s emptied order %0d: entries %0d, range beats %0d", NAME, order, entries, n_out - before_range);
  endtask

  // ------------------------------------------------------------------------------------------------ resets
  // A fixed stream, ascending keys mixed with the other commands, is cut off after d clocks and then has to run through again.
  int  ref_clocks = -1;
  task automatic script(input int clocks);      // clocks < 0: to the end
    int t0, n;
    logic ok;
    t0 = now; n = 0;
    while (n < 60 && (clocks < 0 || now - t0 < clocks)) begin
      cmd_valid = 1'b1; cmd_tag = TW'(n);
      case (n % 8)
        5:       begin cmd_op = RANGE;  cmd_key = key_of(n / 2);  cmd_value = VW'(key_of(n / 2 + 9)); end
        6:       begin cmd_op = SEARCH; cmd_key = key_of(n - 3);  cmd_value = '0; end
        7:       begin cmd_op = DELETE; cmd_key = key_of(n / 3);  cmd_value = '0; end
        default: begin cmd_op = INSERT; cmd_key = key_of(n);      cmd_value = VW'(n * 7); end
      endcase
      #4; ok = cmd_ready;
      if (ok) model(cmd_op, cmd_tag, cmd_key, cmd_value);
      @(posedge ck);
      if (ok) n++;
      @(negedge ck);
    end
    if (clocks < 0) begin
      cmd_valid = 1'b0;
      drain();
      if (ref_clocks < 0) ref_clocks = last_out - t0;
      else begin checks++; if (last_out - t0 != ref_clocks) bad($sformatf("%0d clocks after a reset, before %0d", last_out - t0, ref_clocks)); end
    end else while (now - t0 < clocks) begin cmd_valid = 1'b0; @(negedge ck); end
  endtask
  task automatic sweep();
    reset(3);
    script(-1);
    for (int d = 1; d < ref_clocks + 4 && errs < 20; d++) begin
      reset(1);
      if (d % 3 == 1) block_at = now + d - 10;  // the answers wait when the reset comes
      script(d);
      cmd_valid = 1'b1; cmd_op = INSERT; cmd_key = key_of(d % NI);  // offered during the reset: lost
      reset(1 + (d % 11 == 0));
      n_rst++;
      script(-1);
    end
    if (n_full_rst == 0) bad("no reset with waiting answers");
    $display("%s: %0d resets in a stream of %0d clocks, %0d with two answers waiting", NAME, n_rst, ref_clocks, n_full_rst);
    $fflush;
  endtask

  task automatic regression();
    if (SWEEP) begin sweep(); reset(1); end
    if (!BIG) speed_split();
    reset(1);
    if (BIG) begin fill(0, NI); speed(); speed_range(); end
    for (int order = 0; order < 3; order++) begin
      if (FILL) begin
        fill(order, 40 * NI);
        if (order == 2) begin speed(); speed_range(); end
        empty_tree(order);
        fill(2, NI);
        mix(1500, 40, 40, 10, 40);
        reset(1);
        if (SWEEP) begin script(-1); reset(1); end
      end
    end
    for (int k = 0; k < 8; k++) begin
      gaps = (k % 4 == 1) ? 30 : (k % 4 == 3) ? 85 : 0;
      stalls = (k % 4 == 2) ? 25 : (k % 4 == 3) ? 5 : 0;
      mix(NRAND / 16, 70, 10, 5, 20);           // growing
      mix(NRAND / 16, 30, 30, 10, (k != 5) ? 60 : BIG ? 20000 : NI);
      drain();
      if (k == 0) begin
        stalls = 0; hold = 0; repeat (2) @(negedge ck);
        speed(); speed_range();
      end
      if (k % 3 == 2 && !BIG) reset(1);
    end
    gaps = 0; stalls = 0;
    drain();
    checks++;
    if (n_split == 0 || n_empty == 0 || n_multi == 0 || n_stall == 0) bad("case never reached");
    if (LN > LM + 1 && n_inner == 0) bad("no inner node divided");
    if (FILL && (n_full == 0 || n_dead == 0)) bad("no refused INSERT or no empty leaf");
    $display("%s: %0d checks, %0d errors; %0d commands, %0d leaf splits, %0d inner splits, %0d refused, %0d ranges over 3 or more leaves, %0d empty last beats, %0d empty leaves met, at most %0d entries",
             NAME, checks, errs, n_in, n_split, n_inner, n_full, n_multi, n_empty, n_dead, n_max);
    $fflush;
  endtask

  initial begin
    done = 0; errs = 0; checks = 0;
    clear();
    repeat (2) @(negedge ck);
    reset(1);
    if (LM == 2 && LN == 5) begin
      final_cascade(14, 3);
      final_cascade(41, 4);
    end
    if (BIG) final_cascade(152, 3);
    reset(1);
    if (!CASCADES_ONLY) regression();
    done = 1;
  end
endmodule

module tb_btree_index #(parameter bit EXTENDED = 0);
  logic clk = 1'b0;
  always #5 clk = ~clk;
  localparam int T = EXTENDED ? 7 : 3;
  logic [T-1:0] done;
  int errs [T];
  int checks [T];
  bt_test #(.KW(8), .VW(8), .LM(2), .LN(5), .SWEEP(1), .CASCADES_ONLY(!EXTENDED), .NAME("4x32")) t0
    (.clk(clk), .done(done[0]), .errs(errs[0]), .checks(checks[0]));
  bt_test #(.KW(9), .VW(9), .LM(4), .LN(4), .SWEEP(1), .NRAND(EXTENDED ? 8000 : 512), .NAME("16x16")) t6
    (.clk(clk), .done(done[1]), .errs(errs[1]), .checks(checks[1]));
  bt_test #(.KW(32), .VW(32), .LM(4), .LN(15), .NI(EXTENDED ? 400000 : 256), .STEP(10737), .OFF(5),
            .FILL(0), .BIG(1), .CASCADES_ONLY(!EXTENDED), .NRAND(20000), .NAME("default size")) t4
    (.clk(clk), .done(done[2]), .errs(errs[2]), .checks(checks[2]));
  if (EXTENDED) begin : extended_cases
    bt_test #(.KW(10), .VW(12), .LM(3), .LN(6), .SWEEP(1), .NAME("8x64")) t1
      (.clk(clk), .done(done[3]), .errs(errs[3]), .checks(checks[3]));
    bt_test #(.KW(12), .VW(12), .LM(4), .LN(7), .NAME("16x128")) t2
      (.clk(clk), .done(done[4]), .errs(errs[4]), .checks(checks[4]));
    bt_test #(.KW(32), .VW(32), .LM(4), .LN(9), .NI(16000), .STEP(268435), .OFF(1000), .FILL(0), .NRAND(60000), .NAME("16x512, 32 bits")) t3
      (.clk(clk), .done(done[5]), .errs(errs[5]), .checks(checks[5]));
    bt_test #(.KW(6), .VW(6), .LM(2), .LN(2), .SWEEP(1), .NRAND(8000), .NAME("4x4")) t5
      (.clk(clk), .done(done[6]), .errs(errs[6]), .checks(checks[6]));
  end
  initial begin
    int e, c;
    wait (&done);
    e = 0; c = 0;
    for (int i = 0; i < T; i++) begin e += errs[i]; c += checks[i]; end
    if (e == 0) $display("PASS: %0d checks", c);
    else $fatal(1, "FAIL: %0d errors", e);
    $finish;
  end
  initial begin #400000000; $fatal(1, "FAIL: timeout"); end
endmodule
