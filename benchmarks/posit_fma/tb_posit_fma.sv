// Self-checking bench for posit_fma.
//
// posit8: every pair of a and b, each with one c out of every STEP consecutive ones (STEP = 1: all combinations),
// against a model in this file: integers wide enough for the exact result, a table of the 256 values, and the border
// between two neighbours taken from the 9-bit posits.
// 13, 16, 32 and 64 bits: vectors of gen_vectors.py (exact fractions).
// In all of them the handshake is compared with a model in every clock: in_ready, out_valid (8 clocks that were not
// stalled after the operands), and each result against its own operation. In gaps the operands are random.
// Resets of one clock meet every stage occupied, the full pipeline stalled, and an operation offered; this is counted.
// Prints PASS or FAIL.
`timescale 1ns/1ps

module tb_posit_fma;
  logic [4:0] fin;
  int e0, e1, e2, e3, e4;
  posit_bench #(.N(32), .FILE("vec32.hex")) b32 (.go(1'b1),   .fin(fin[0]), .errors(e0));
  posit_bench #(.N(13), .FILE("vec13.hex")) b13 (.go(fin[0]), .fin(fin[1]), .errors(e1));
  posit_bench #(.N(16), .FILE("vec16.hex")) b16 (.go(fin[1]), .fin(fin[2]), .errors(e2));
  posit_bench #(.N(64), .FILE("vec64.hex")) b64 (.go(fin[2]), .fin(fin[3]), .errors(e3));
  posit_bench #(.N(8),  .FILE(""))          b8  (.go(fin[3]), .fin(fin[4]), .errors(e4));
  initial begin
    wait (&fin || e0 + e1 + e2 + e3 + e4 >= 20);
    if (&fin && e0 + e1 + e2 + e3 + e4 == 0) $display("PASS");
    else $display("FAIL: %0d errors", e0 + e1 + e2 + e3 + e4);
    $finish;
  end
endmodule

module posit_bench #(parameter int N = 32, parameter FILE = "", parameter int STEP = 16, localparam int HW = 4*((N+3)/4)) (
  input  logic go,
  output logic fin,
  output int   errors
);
  logic         clk = 0, rst = 1, in_valid = 0, in_ready, neg_p = 0, neg_c = 0, out_valid, out_ready = 0;
  logic [N-1:0] a = '0, b = '0, c = '0, r;
  posit_fma #(.N(N)) dut (.*);

  initial begin errors = 0; fin = 0; for (int i = 1; i <= 8; i++) n_at[i] = 0; end
  int n_clk = 0, n_done = 0, n_taken = 0, n_stall = 0, n_gap = 0, n_rst = 0, n_lost = 0, n_offer = 0, n_full = 0, n_rfull = 0, low;
  int n_at [1:8];                                      // operations a reset met in each stage
  task automatic bad(input string s);
    errors++;
    if (errors < 20) $display("posit%0d: %s, clock %0d", N, s, n_clk);
  endtask

  // ---- one clock: inputs are set, the outputs compared with the model, and the clock edge given ----
  typedef struct packed {logic [1:0] op; logic [N-1:0] a, b, c, r;} item_t;
  item_t        pipe [1:8];                            // operations under way, by stage
  item_t        last;                                  // the one at the output
  logic [8:1]   pv = 'x;
  logic         taken;                                 // the operation offered was taken in the last clock
  task automatic tick(input logic valid, input item_t x, input logic ready, input logic reset);
    in_valid = valid; out_ready = ready; rst = reset;
    {neg_p, neg_c} = x.op; a = x.a; b = x.b; c = x.c;
    last = pipe[8];
    #4;
    if (out_valid !== pv[8]) bad("out_valid");
    if (in_ready !== (ready || !pv[8])) bad("in_ready");
    if (pv[8] === 1'b1 && r !== last.r) begin
      bad("wrong result");
      if (errors < 20) $display("  op %b a %h b %h c %h: %h, expected %h", last.op, last.a, last.b, last.c, r, last.r);
    end
    if (pv[8] === 1'b1 && ^last === 1'bx) bad("bench: unknown bits in the expected result");
    if (&pv === 1'b1 && !ready) begin n_full++; if (reset) n_rfull++; end
    taken = valid && !reset && (ready || !pv[8]);
    if (pv[8] === 1'b1 && !ready) n_stall++;
    if (!valid) n_gap++;
    if (taken) n_taken++;
    if (pv[8] === 1'b1 && ready && !reset) n_done++;
    if (reset) begin
      n_rst++;
      if (valid && in_ready) n_offer++;
      for (int i = 1; i <= 8; i++) if (pv[i] === 1'b1) begin n_lost++; n_at[i]++; end
      pv = '0;
    end else if (ready || !pv[8]) begin
      for (int i = 8; i > 1; i--) pipe[i] = pipe[i-1];
      pipe[1] = x;
      pv = {pv[7:1], valid};
    end
    #1 clk = 1;
    #5 clk = 0;
    n_clk++;
  endtask
  function automatic item_t junk();
    logic [3+4*64:0] w;
    for (int i = 0; i < 9; i++) w = {w, 32'($urandom)};
    return item_t'(w);
  endfunction
  // an operation, offered until it is taken; idle and stall are chances in percent
  task automatic send(input item_t x, input int idle, input int stall);
    while ($urandom_range(99) < idle) tick(0, junk(), $urandom_range(99) >= stall, 0);
    taken = 0;
    while (!taken) tick(1, x, $urandom_range(99) >= stall, 0);
  endtask

  // ---- vectors ----
  logic [3+4*HW:0] mem [FILE == "" ? 1 : 32768];
  int  count = 0;
  function automatic item_t vec(input int i);
    logic [3+4*HW:0] w;
    w = mem[i];
    return {w[4*HW +: 2], w[3*HW +: N], w[2*HW +: N], w[HW +: N], w[0 +: N]};
  endfunction

  // ---- model for posit8: values times 2^30 ----
  localparam int Q = 30;
  typedef logic signed [127:0] big_t;
  // formula of the standard on the bits as they are, not for zero and NaR: ((1-3s) + f) * 2^((1-2s)(4r+e+s)), 0 <= f < 1
  function automatic big_t value(input int x, input int n);
    int s, i, run, e, m, f, t;
    logic r0;
    big_t v;
    s = x >> (n-1) & 1;
    r0 = 1'(x >> (n-2));
    run = 1;
    i = n - 3;
    while (i >= 0 && 1'(x >> i) == r0) begin run++; i--; end
    e = (i >= 1 ? 2 * (x >> (i-1) & 1) : 0) + (i >= 2 ? x >> (i-2) & 1 : 0);
    m = i > 2 ? i - 2 : 0;
    f = x & ((1 << m) - 1);
    t = (1 - 2*s) * (4 * (r0 ? run - 1 : -run) + e + s);
    v = ((1 - 3*s) << m) + f;
    return v <<< (Q + t - m);                          // Q + t - m >= 0 for up to 9 bits
  endfunction
  big_t val [256], border [256];                       // border[x]: between x and the next one above it
  function automatic logic [7:0] model(input logic [1:0] op, input logic [7:0] x, input logic [7:0] y, input logic [7:0] z);
    big_t v;
    int   lo, hi, mid;
    if (x == 8'h80 || y == 8'h80 || z == 8'h80) return 8'h80;
    v = val[x] * val[y];
    if (op[1]) v = -v;
    v = op[0] ? v - (val[z] <<< Q) : v + (val[z] <<< Q);
    if (v == 0) return 8'h00;
    lo = -127; hi = 128;                               // largest posit that is not above v
    while (hi - lo > 1) begin
      mid = (lo + hi) >>> 1;
      if ((val[mid & 255] <<< Q) <= v) lo = mid;
      else hi = mid;
    end
    if ((val[lo & 255] <<< Q) >= v) return 8'(lo);     // equal, or below the lowest
    if (lo == 127) return 8'h7f;
    if (lo == 0)  return 8'h01;
    if (lo == -1) return 8'hff;
    if ((border[lo & 255] <<< Q) == v) return lo % 2 == 0 ? 8'(lo) : 8'(lo + 1);
    return v < (border[lo & 255] <<< Q) ? 8'(lo) : 8'(lo + 1);
  endfunction

  // ---- runs ----
  item_t none = '0, x;
  int    t0, sent;
  task automatic drain();
    repeat (8) tick(0, none, 1, 0);
    if (pv != 0 || n_done + n_lost != n_taken) bad("bench: operations lost");
  endtask
  // Reset for one clock after every number of clocks from 0 to 40, with and without a stall in the clock of the reset, and
  // with an operation offered in it. The next operations follow at once.
  task automatic resets();
    int k;
    k = 0;
    for (int off = 0; off <= 40; off++)
      for (int m = 0; m < 4; m++) begin
        for (int i = 0; i < off; i++) begin tick($urandom_range(3) != 0, item(k), $urandom_range(3) != 0, 0); k++; end
        tick(m[0], item(k), m[1], 1);
        k++;
        repeat (12) begin tick(1, item(k), 1, 0); k++; end
        drain();
      end
    // the full pipeline, stalled for some clocks before the reset
    for (int i = 0; i < 24; i++) begin
      repeat (8 + i % 3) begin tick(1, item(k), 1, 0); k++; end
      repeat (i % 4) tick(i[2], item(k), 0, 0);
      tick(i[3], item(k), 0, 1);
      k++;
      repeat (12) begin tick(1, item(k), 1, 0); k++; end
      drain();
    end
    low = n_at[1];
    for (int i = 2; i <= 8; i++) if (n_at[i] < low) low = n_at[i];
    if (low < 40 || n_rfull < 24 || n_offer < 20) bad("bench: resets met too little");
  endtask
  function automatic item_t item(input int k);
    logic [25:0] y;
    if (FILE != "") return vec(k % count);
    y = 26'(k * 40503 + 77);
    return {y[25:24], N'(y[23:16]), N'(y[15:8]), N'(y[7:0]), N'(model(y[25:24], y[23:16], y[15:8], y[7:0]))};
  endfunction

  initial begin
    wait (go);
    if (FILE != "") begin
      $readmemh(FILE, mem);
      while (count < 32767 && mem[count][3+4*HW -: 4] < 4) count++;
      if (mem[count] !== {4'hf, (4*HW)'(count)}) begin bad("bench: vector file damaged"); errors += 20; end
    end else
      for (int i = 0; i < 256; i++) begin
        val[i]    = i % 128 == 0 ? 0 : value(i, 8);
        border[i] = value(2*i + 1, 9);
      end
    // the first reset is one clock long too
    in_valid = 0; out_ready = 1; rst = 1;
    #5 clk = 1; #5 clk = 0;
    rst = 0; pv = '0;
    if (FILE != "") begin
      // without gaps and stalls: one operation per clock
      t0 = n_clk;
      for (int i = 0; i < count; i++) send(vec(i), 0, 0);
      if (n_clk - t0 != count) bad("not one operation per clock");
      drain();
      if (n_done != count) bad("number of results");
      for (int i = 0; i < count/2; i++) send(vec(i), 20 + 20 * (i/1000 % 3), 25 * (i/500 % 4));
      drain();
    end else begin
      for (int i = 0; i < 1 << 24; i += STEP) begin
        x.op = 2'($urandom); {x.a, x.b, x.c} = (3*N)'(i + $urandom_range(STEP - 1));
        x.r = N'(model(x.op, 8'(x.a), 8'(x.b), 8'(x.c)));
        send(x, 0, 0);
      end
      drain();
      if (n_done != (1 << 24) / STEP) bad("number of results");
    end
    resets();
    $display("posit%0d: %0d results, %0d stalled clocks (%0d with the pipeline full), %0d gaps, %0d resets (%0d operations dropped, at least %0d in each stage, %0d offered in the reset clock, %0d with the pipeline full and stalled), %0d errors",
      N, n_done, n_stall, n_full, n_gap, n_rst, n_lost, low, n_offer, n_rfull, errors);
    fin = 1;
  end
endmodule
