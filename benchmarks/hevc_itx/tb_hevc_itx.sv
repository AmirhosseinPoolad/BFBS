// Self-checking bench for hevc_itx.
//
// Reference: the two passes of H.265 8.6.4.2 written as plain matrix products with the matrices
// printed in the standard (first 16 columns; the rest follows from the symmetry), 64-bit integers.
// The tables themselves are checked by a round trip that does not use them: a random residual goes
// through a real-valued orthonormal DCT (or DST-VII) and must come back within 1 (8 bits only).
//
// Three configurations run one after the other: the defaults, 10 bits with small memories, and
// 12 bits with the smallest ones. Prints PASS or FAIL.
//
// Every section below runs in every configuration. The normal run (QUICK) takes fewer single coefficients, round trips
// and random blocks, and a reset at every 5th or 11th offset, and for 8 bits at each of those at which the ends of
// the first column passes are in the pipeline. HEVC_EXTENDED takes all of them.
`timescale 1ns/1ps

module tb_hevc_itx;
  logic clk = 0;
  always #5 clk = ~clk;

  wire [3:0] go;
  assign go[0] = 1'b1;
  int e0, e1, e2;
`ifdef HEVC_EXTENDED
  localparam int Q = 0;
`else
  localparam int Q = 1;
`endif
  itx_bench #(.BD(8),  .CD(128), .TD(128), .OD(64), .NRAND(Q ? 100 : 500), .FULL(1), .QUICK(Q)) b0 (.ck(clk), .go(go[0]), .fin(go[1]), .errors(e0));
  itx_bench #(.BD(10), .CD(64),  .TD(64),  .OD(8),  .NRAND(Q ? 50 : 250), .FULL(0), .QUICK(Q)) b1 (.ck(clk), .go(go[1]), .fin(go[2]), .errors(e1));
  itx_bench #(.BD(12), .CD(32),  .TD(32),  .OD(2),  .NRAND(Q ? 50 : 250), .FULL(0), .QUICK(Q)) b2 (.ck(clk), .go(go[2]), .fin(go[3]), .errors(e2));

  initial begin
    wait (go[3] || e0 + e1 + e2 >= 20);         // no point in going on after 20 errors
    if (e0 + e1 + e2 == 0) $display("PASS");
    else $display("FAIL: %0d errors", e0 + e1 + e2);
    $finish;
  end
endmodule

module itx_bench #(
  parameter int BD = 8, CD = 128, TD = 128, OD = 64, NRAND = 100, FULL = 0, QUICK = 0
) (
  input  logic ck, go,
  output logic fin,
  output int   errors
);
  localparam int TAG_W = 4;
  localparam bit WIDE = FULL != 0 && QUICK == 0;    // the largest selection
  localparam int RSTEP = QUICK == 0 ? 1 : FULL != 0 ? 5 : 11;   // distance of the reset offsets
  wire clk = ck && go && !fin;                  // only the running configuration is clocked

  // ---- matrices of the standard ----
  logic [0:2047] odd32 = {
     8'sd90,  8'sd90,  8'sd88,  8'sd85,  8'sd82,  8'sd78,  8'sd73,  8'sd67,  8'sd61,  8'sd54,  8'sd46,  8'sd38,  8'sd31,  8'sd22,  8'sd13,  8'sd4 ,
     8'sd90,  8'sd82,  8'sd67,  8'sd46,  8'sd22, -8'sd4 , -8'sd31, -8'sd54, -8'sd73, -8'sd85, -8'sd90, -8'sd88, -8'sd78, -8'sd61, -8'sd38, -8'sd13,
     8'sd88,  8'sd67,  8'sd31, -8'sd13, -8'sd54, -8'sd82, -8'sd90, -8'sd78, -8'sd46, -8'sd4 ,  8'sd38,  8'sd73,  8'sd90,  8'sd85,  8'sd61,  8'sd22,
     8'sd85,  8'sd46, -8'sd13, -8'sd67, -8'sd90, -8'sd73, -8'sd22,  8'sd38,  8'sd82,  8'sd88,  8'sd54, -8'sd4 , -8'sd61, -8'sd90, -8'sd78, -8'sd31,
     8'sd82,  8'sd22, -8'sd54, -8'sd90, -8'sd61,  8'sd13,  8'sd78,  8'sd85,  8'sd31, -8'sd46, -8'sd90, -8'sd67,  8'sd4 ,  8'sd73,  8'sd88,  8'sd38,
     8'sd78, -8'sd4 , -8'sd82, -8'sd73,  8'sd13,  8'sd85,  8'sd67, -8'sd22, -8'sd88, -8'sd61,  8'sd31,  8'sd90,  8'sd54, -8'sd38, -8'sd90, -8'sd46,
     8'sd73, -8'sd31, -8'sd90, -8'sd22,  8'sd78,  8'sd67, -8'sd38, -8'sd90, -8'sd13,  8'sd82,  8'sd61, -8'sd46, -8'sd88, -8'sd4 ,  8'sd85,  8'sd54,
     8'sd67, -8'sd54, -8'sd78,  8'sd38,  8'sd85, -8'sd22, -8'sd90,  8'sd4 ,  8'sd90,  8'sd13, -8'sd88, -8'sd31,  8'sd82,  8'sd46, -8'sd73, -8'sd61,
     8'sd61, -8'sd73, -8'sd46,  8'sd82,  8'sd31, -8'sd88, -8'sd13,  8'sd90, -8'sd4 , -8'sd90,  8'sd22,  8'sd85, -8'sd38, -8'sd78,  8'sd54,  8'sd67,
     8'sd54, -8'sd85, -8'sd4 ,  8'sd88, -8'sd46, -8'sd61,  8'sd82,  8'sd13, -8'sd90,  8'sd38,  8'sd67, -8'sd78, -8'sd22,  8'sd90, -8'sd31, -8'sd73,
     8'sd46, -8'sd90,  8'sd38,  8'sd54, -8'sd90,  8'sd31,  8'sd61, -8'sd88,  8'sd22,  8'sd67, -8'sd85,  8'sd13,  8'sd73, -8'sd82,  8'sd4 ,  8'sd78,
     8'sd38, -8'sd88,  8'sd73, -8'sd4 , -8'sd67,  8'sd90, -8'sd46, -8'sd31,  8'sd85, -8'sd78,  8'sd13,  8'sd61, -8'sd90,  8'sd54,  8'sd22, -8'sd82,
     8'sd31, -8'sd78,  8'sd90, -8'sd61,  8'sd4 ,  8'sd54, -8'sd88,  8'sd82, -8'sd38, -8'sd22,  8'sd73, -8'sd90,  8'sd67, -8'sd13, -8'sd46,  8'sd85,
     8'sd22, -8'sd61,  8'sd85, -8'sd90,  8'sd73, -8'sd38, -8'sd4 ,  8'sd46, -8'sd78,  8'sd90, -8'sd82,  8'sd54, -8'sd13, -8'sd31,  8'sd67, -8'sd88,
     8'sd13, -8'sd38,  8'sd61, -8'sd78,  8'sd88, -8'sd90,  8'sd85, -8'sd73,  8'sd54, -8'sd31,  8'sd4 ,  8'sd22, -8'sd46,  8'sd67, -8'sd82,  8'sd90,
     8'sd4 , -8'sd13,  8'sd22, -8'sd31,  8'sd38, -8'sd46,  8'sd54, -8'sd61,  8'sd67, -8'sd73,  8'sd78, -8'sd82,  8'sd85, -8'sd88,  8'sd90, -8'sd90};
  logic [0:511] odd16 = {
     8'sd90,  8'sd87,  8'sd80,  8'sd70,  8'sd57,  8'sd43,  8'sd25,  8'sd9 ,
     8'sd87,  8'sd57,  8'sd9 , -8'sd43, -8'sd80, -8'sd90, -8'sd70, -8'sd25,
     8'sd80,  8'sd9 , -8'sd70, -8'sd87, -8'sd25,  8'sd57,  8'sd90,  8'sd43,
     8'sd70, -8'sd43, -8'sd87,  8'sd9 ,  8'sd90,  8'sd25, -8'sd80, -8'sd57,
     8'sd57, -8'sd80, -8'sd25,  8'sd90, -8'sd9 , -8'sd87,  8'sd43,  8'sd70,
     8'sd43, -8'sd90,  8'sd57,  8'sd25, -8'sd87,  8'sd70,  8'sd9 , -8'sd80,
     8'sd25, -8'sd70,  8'sd90, -8'sd80,  8'sd43,  8'sd9 , -8'sd57,  8'sd87,
     8'sd9 , -8'sd25,  8'sd43, -8'sd57,  8'sd70, -8'sd80,  8'sd87, -8'sd90};
  logic [0:127] odd8 = {
     8'sd89,  8'sd75,  8'sd50,  8'sd18,
     8'sd75, -8'sd18, -8'sd89, -8'sd50,
     8'sd50, -8'sd89,  8'sd18,  8'sd75,
     8'sd18, -8'sd50,  8'sd75, -8'sd89};
  logic [0:127] dct4 = {
     8'sd64,  8'sd64,  8'sd64,  8'sd64,
     8'sd83,  8'sd36, -8'sd36, -8'sd83,
     8'sd64, -8'sd64, -8'sd64,  8'sd64,
     8'sd36, -8'sd83,  8'sd83, -8'sd36};
  logic [0:127] dst4 = {
     8'sd29,  8'sd55,  8'sd74,  8'sd84,
     8'sd74,  8'sd74,  8'sd0 , -8'sd74,
     8'sd84, -8'sd29, -8'sd74,  8'sd55,
     8'sd55, -8'sd84,  8'sd74, -8'sd29};
  int mat [5][32][32];                          // size (4: DST), row k, column n

  // Entry of the N-point matrix, by the row-doubling structure of the standard's 32x32 table
  function automatic int entry(input int n, input int k, input int c);
    int sgn, kk, cc, nn;
    kk = k; cc = c; nn = n; sgn = 1;
    forever begin
      if (nn == 4) return sgn * $signed(dct4[8*(4*(kk)+cc) +: 8]);
      if (cc >= nn/2) begin
        cc = nn - 1 - cc;
        if (kk % 2 == 1) sgn = -sgn;
      end
      if (kk % 2 == 1)
        return sgn * (nn == 32 ? $signed(odd32[8*(16*(kk/2)+cc) +: 8]) : nn == 16 ? $signed(odd16[8*(8*(kk/2)+cc) +: 8]) : $signed(odd8[8*(4*(kk/2)+cc) +: 8]));
      kk = kk / 2;
      nn = nn / 2;
    end
  endfunction

  // ---- device ----
  logic                  rst;
  logic                  in_valid, in_ready, in_dst, in_last;
  logic [1:0]            in_size, out_size;
  logic [TAG_W-1:0]      in_tag, out_tag;
  logic [4:0]            in_x;
  logic [2:0]            in_y;
  logic [3:0][15:0]      in_coef;
  logic                  out_valid, out_ready, out_last;
  logic [31:0][BD:0]     out_res;
  hevc_itx #(.BIT_DEPTH(BD), .TAG_W(TAG_W), .COEF_DEPTH(CD), .TR_DEPTH(TD), .OUT_DEPTH(OD)) dut (.*);

  // ---- reference ----
  int  coef [32][32];                           // [y][x]
  int  res  [32][32];                           // before saturation to BD+1 bits
  int  n_colclip, n_sat_hi, n_sat_lo;
  longint peak_col, peak_row, trough_col, trough_row;
  task automatic model(input int size, input int dst);
    int n, m, any, g [32][32];
    longint a;
    n = 4 << size;
    m = (size == 0 && dst == 1) ? 4 : size;
    for (int x = 0; x < n; x++) begin
      any = 0;
      for (int k = 0; k < n; k++) if (coef[k][x] != 0) any = 1;
      for (int y = 0; y < n; y++) g[y][x] = 0;
      for (int y = 0; y < n && any != 0; y++) begin   // an all-zero column stays zero
        a = 0;
        for (int k = 0; k < n; k++) a += longint'(mat[m][k][y]) * coef[k][x];
        if (a > peak_col) peak_col = a;
        if (a < trough_col) trough_col = a;
        a = (a + 64) >>> 7;
        if (a > 32767)  begin a = 32767;  n_colclip++; end
        if (a < -32768) begin a = -32768; n_colclip++; end
        g[y][x] = int'(a);
      end
    end
    for (int y = 0; y < n; y++)
      for (int x = 0; x < n; x++) begin
        a = 0;
        for (int k = 0; k < n; k++) a += longint'(mat[m][k][x]) * g[y][k];
        if (a > peak_row) peak_row = a;
        if (a < trough_row) trough_row = a;
        res[y][x] = int'((a + (1 << (19-BD))) >>> (20-BD));
      end
  endtask

  // ---- expected beats ----
  typedef struct packed {
    logic [31:0][BD:0]  res;
    logic [TAG_W-1:0]   tag;
    logic [1:0]         size;
    logic               last;
  } beat_t;
  typedef logic [$bits(beat_t)-1:0] beat_bits_t;
  beat_bits_t exp_q [$];
  int    checks, blocks, beats_seen;

  function automatic logic [BD:0] sat(input int v);
    if (v > (1 << BD) - 1)  begin n_sat_hi++; return {1'b0, {BD{1'b1}}}; end
    if (v < -(1 << BD))     begin n_sat_lo++; return {1'b1, {BD{1'b0}}}; end
    return v[BD:0];
  endfunction

  task automatic expect_block(input int size, input int tag);
    int n, lines, step;
    beat_t b;
    logic [31:0][BD:0] v;
    n = 4 << size;
    lines = size == 3 ? 1 : size == 2 ? 2 : 4;
    step  = size == 0 ? 8 : n;
    for (int r = 0; r < n; r += lines) begin
      v = '0;
      b.size = 2'(size);
      b.tag  = TAG_W'(tag);
      b.last = r + lines == n;
      for (int l = 0; l < lines; l++)
        for (int c = 0; c < n; c++) v[l*step + c] = sat(res[r+l][c]);
      b.res = v;
      exp_q.push_back(b);
    end
  endtask

  // ---- output side ----
  int  out_mode;                                // 0 always ready, 1 random, 2 mostly stalled, 3 never
  beat_t got, held, e;
  logic  was_stalled, started;
  longint cyc, first_out, last_out;
  assign got = {out_res, out_tag, out_size, out_last};
  always @(posedge clk) begin
    cyc <= cyc + 1;
    if (rst) started <= 1'b1;
    if (!rst && started) begin
      if (out_valid === 1'bx) begin errors++; $display("out_valid unknown"); end
      if (was_stalled && (!out_valid || got !== held)) begin
        errors++;
        if (errors < 20) $display("BD=%0d: output changed while stalled at %0t", BD, $time);
      end
      if (out_valid && out_ready) begin
        beats_seen++;
        if (beats_seen == 1) first_out = cyc;
        last_out = cyc;
        checks++;
        if (exp_q.size() == 0) begin
          errors++;
          if (errors < 20) $display("BD=%0d: beat without a block at %0t", BD, $time);
        end else begin
          e = exp_q.pop_front();
          if (got !== e) begin
            errors++;
            if (errors < 20) $display("BD=%0d: size %0d tag %0d last %b, expected %0d %0d %b\n  got %h\n  exp %h",
              BD, out_size, out_tag, out_last, e.size, e.tag, e.last, out_res, e.res);
          end
        end
      end
      was_stalled <= out_valid && !out_ready;
      held        <= got;
    end else was_stalled <= 1'b0;
    case (out_mode)
      0:       out_ready <= 1'b1;
      1:       out_ready <= $urandom_range(0, 1);
      2:       out_ready <= $urandom_range(0, 15) == 0;
      default: out_ready <= 1'b0;
    endcase
  end

  // ---- input side ----
  int in_gap;                                   // percent of clocks idle before a strip
  int stuck;
  int n_wait;                                   // clocks with in_valid and no in_ready
  logic aborted;
  task automatic strip(input int size, input int dst, input int tag, input int x, input int y,
                       input int last, input int first);
    while (!aborted && $urandom_range(0, 99) < in_gap) begin
      @(posedge clk); #1;
      if (rst) aborted = 1;
    end
    if (!aborted) begin
      in_valid = 1;
      // size, DST flag and tag count only with the first strip
      in_size = first ? 2'(size) : 2'($urandom);
      in_dst  = first ? dst[0]   : 1'($urandom);
      in_tag  = first ? TAG_W'(tag) : TAG_W'($urandom);
      in_x = 5'(x);
      in_y = 3'(y);
      in_last = last[0];
      for (int i = 0; i < 4; i++) in_coef[i] = 16'(coef[4*y+i][x]);
      @(negedge clk);
      stuck = 0;
      while (in_ready !== 1'b1 && !aborted) begin
        n_wait++;
        stuck++;
        if (stuck == 20000) begin
          errors += 20;                         // ends the simulation
          $display("BD=%0d: in_ready low for %0d clocks", BD, stuck);
        end
        if (rst) aborted = 1;
        else @(negedge clk);
      end
      @(posedge clk); #1;
      if (rst) aborted = 1;
      in_valid = 0;
      in_coef = {$urandom, $urandom};
      in_last = 1'($urandom);
    end
  endtask

  // Sends the block in coef. order: 0 column by column, 1 shuffled. dense: send zero strips too.
  int tag_ctr;
  int seen [5];
  task automatic send(input int size, input int dst, input int order, input int dense);
    int n, cnt, list [256], j, t, any;
    n = 4 << size;
    cnt = 0;
    for (int x = 0; x < n; x++)
      for (int y = 0; y < n/4; y++) begin
        any = dense;
        for (int i = 0; i < 4; i++) if (coef[4*y+i][x] != 0) any = 1;
        if (any != 0) list[cnt++] = x*8 + y;
      end
    if (cnt == 0) list[cnt++] = 8*$urandom_range(0, n-1) + $urandom_range(0, n/4-1);
    if (order == 1)
      for (int i = cnt-1; i > 0; i--) begin
        j = $urandom_range(0, i);
        t = list[i]; list[i] = list[j]; list[j] = t;
      end
    model(size, dst);
    expect_block(size, tag_ctr);
    for (int i = 0; i < cnt; i++)
      strip(size, dst, tag_ctr, list[i] / 8, list[i] % 8, i == cnt-1, i == 0);
    tag_ctr++;
    blocks++;
    seen[(size == 0 && dst == 1) ? 4 : size]++;
  endtask

  task automatic clear();
    for (int y = 0; y < 32; y++) for (int x = 0; x < 32; x++) coef[y][x] = 0;
  endtask

  task automatic drain();
    int t;
    t = 0;
    while (exp_q.size() != 0 && t < 20000) begin @(posedge clk); #1; t++; end
    if (exp_q.size() != 0) begin
      errors += 20;                             // ends the simulation
      $display("BD=%0d: %0d beats missing", BD, exp_q.size());
      exp_q.delete();
    end
    repeat (30) @(posedge clk);                 // anything extra shows up as a beat without a block
    #1;
  endtask

  // style: 0 a few low frequencies, 1 a few anywhere, 2 all full range, 3 all +-extreme, 4 all small
  task automatic random_block(input int size, input int style);
    int n;
    clear();
    n = 4 << size;
    case (style)
      0: repeat ($urandom_range(1, 6)) coef[$urandom_range(0, 3)][$urandom_range(0, 3)] = $signed($urandom_range(0, 4000)) - 2000;
      1: repeat ($urandom_range(0, 6)) coef[$urandom_range(0, n-1)][$urandom_range(0, n-1)] = $signed($urandom_range(0, 65535)) - 32768;
      default:
        for (int y = 0; y < n; y++)
          for (int x = 0; x < n; x++)
            coef[y][x] = style == 2 ? $signed($urandom_range(0, 65535)) - 32768 :
                         style == 3 ? ($urandom_range(0, 1) ? 32767 : -32768) :
                                      $signed($urandom_range(0, 200)) - 100;
    endcase
  endtask

  // Round trip through a real-valued transform. The reference result must be within 1 of the
  // residual it came from (the device is compared with the reference). The integer matrices are
  // about 1.5% off the cosine, so the error grows with the residual; +-20 at 8 bits stays within 1.
  int rt_worst;
  real pi = 3.14159265358979323846;
  function automatic real basis(input int n, input int dst, input int k, input int i);
    if (dst == 1) return 2.0 / $sqrt(2.0*n + 1.0) * $sin(pi * (2.0*k + 1.0) * (i + 1.0) / (2.0*n + 1.0));
    return (k == 0 ? $sqrt(1.0/n) : $sqrt(2.0/n)) * $cos(pi * (2.0*i + 1.0) * k / (2.0*n));
  endfunction
  task automatic round_trip(input int size, input int dst);
    int n, r [32][32], d;
    real t [32][32], bas [32][32], a, scale;
    n = 4 << size;
    clear();
    scale = real'(1 << (15 - BD)) / n;
    for (int k = 0; k < n; k++) for (int i = 0; i < n; i++) bas[k][i] = basis(n, dst, k, i);
    for (int y = 0; y < n; y++) for (int x = 0; x < n; x++) r[y][x] = $signed($urandom_range(0, 40)) - 20;
    for (int k = 0; k < n; k++)
      for (int x = 0; x < n; x++) begin
        a = 0;
        for (int y = 0; y < n; y++) a += bas[k][y] * r[y][x];
        t[k][x] = a;
      end
    for (int k = 0; k < n; k++)
      for (int j = 0; j < n; j++) begin
        a = 0;
        for (int x = 0; x < n; x++) a += bas[j][x] * t[k][x];
        coef[k][j] = $rtoi($floor(a * scale + 0.5));
      end
    send(size, dst, 0, 1);
    for (int y = 0; y < n; y++)
      for (int x = 0; x < n; x++) begin
        d = res[y][x] - r[y][x];
        if (d < 0) d = -d;
        if (d > rt_worst) rt_worst = d;
      end
  endtask

  task automatic reset(input int len);
    rst = 1;
    repeat (len) @(posedge clk);
    #1;
    rst = 0;
  endtask

  longint t0;
  int     off, n_abort, busy_abort, w, s, n, nb, lines, ro;

  initial begin
    fin = 0; errors = 0; checks = 0; blocks = 0; beats_seen = 0; tag_ctr = 0; aborted = 0;
    n_colclip = 0; n_sat_hi = 0; n_sat_lo = 0; n_wait = 0; rt_worst = 0; n_abort = 0; busy_abort = 0;
    peak_col = 0; peak_row = 0; trough_col = 0; trough_row = 0;
    cyc = 0; was_stalled = 0; started = 0; out_mode = 0; in_gap = 0;
    for (int i = 0; i < 5; i++) seen[i] = 0;
    rst = 0; in_valid = 0; in_size = 0; in_dst = 0; in_tag = 0; in_x = 0; in_y = 0; in_last = 0; in_coef = '0;
    for (int s = 0; s < 4; s++)
      for (int k = 0; k < (4 << s); k++)
        for (int c = 0; c < (4 << s); c++) mat[s][k][c] = entry(4 << s, k, c);
    for (int k = 0; k < 4; k++) for (int c = 0; c < 4; c++) mat[4][k][c] = $signed(dst4[8*(4*(k)+c) +: 8]);
    wait (go);
    @(posedge clk); #1;
    reset(1);

    // 1. Known answers: a DC coefficient of 64 gives a flat block
    for (int s = 0; s < 4; s++) begin
      clear();
      coef[0][0] = 64 << (12 - BD);
      send(s, 0, 0, 0);
      for (int y = 0; y < (4 << s); y++) for (int x = 0; x < (4 << s); x++)
        if (res[y][x] != ((((64 << (12-BD)) * 64 + 64) >> 7) * 64 + (1 << (19-BD))) >> (20-BD)) errors++;
    end
    drain();

    // 2. One coefficient at a time: every position of the small sizes, every row and
    //    column of the others
    for (int m = 0; m < 5; m++) begin
      s = m == 4 ? 0 : m;
      n = 4 << s;
      for (int p = 0; p < n*n; p++)
        if (s < (WIDE ? 3 : FULL == 0 && QUICK != 0 ? 1 : 2) || (WIDE && (p % 32 == (p/32*7) % 32 || p % 32 == (p/32*7 + 16) % 32)) || p % ((QUICK != 0 && s == 3 ? 3 : 1)*(n+1)) == 0) begin
          clear();
          coef[p/n][p%n] = p[0] ? 32767 : -32768;
          send(s, m == 4, 0, 0);
        end
    end
    drain();

    // 3. Largest sum of every output of every line, in both signs and both passes. With the signs
    //    of matrix column ro down each coefficient column, row ro of the column pass is at full
    //    scale and clips; the signs of matrix column o along x then do the same for output o of the
    //    row pass. ro runs over all rows that share a beat, so each line sees each output (32x32: every
    //    fifth output in the short configurations).
    for (int m = 0; m < 5; m++) begin
      s = m == 4 ? 0 : m;
      n = 4 << s;
      lines = s == 3 ? 1 : s == 2 ? 2 : 4;
      for (int o = 0; o < n; o += (!WIDE && s == 3) ? 5 : 1)
        for (int g = 0; g < 2*lines; g++) begin
          ro = o - o % lines + g/2;
          clear();
          for (int k = 0; k < n; k++)
            for (int j = 0; j < n; j++)
              coef[k][j] = ((mat[m][k][ro] < 0) ^ (mat[m][j][o] < 0) ^ g[0]) ? 32767 : -32768;
          send(s, m == 4, 0, 1);
        end
    end
    drain();

    // 4. Round trip
    for (int i = 0; i < (BD == 8 ? (QUICK != 0 ? 2 : 5) : 0); i++)
      for (int m = 0; m < 5; m++) round_trip(m == 4 ? 0 : m, m == 4);
    drain();
    if (rt_worst > 1) begin errors++; $display("BD=%0d: round trip off by %0d", BD, rt_worst); end

    // 5. Rate: sparse blocks of one size back to back must keep the output full
    for (s = 0; s < 4; s++) begin
      nb = s == 3 ? 12 : s == 2 ? 40 : 150;
      if (QUICK != 0 && FULL == 0) nb = nb / 4;
      beats_seen = 0;
      for (int i = 0; i < nb; i++) begin
        clear();
        coef[$urandom_range(0, 3)][$urandom_range(0, 3)] = $signed($urandom_range(0, 65535)) - 32768;
        send(s, i[0], 0, 0);
      end
      drain();
      if (CD == 128) begin
        $display("BD=%0d size %0d: %0d beats in %0d clocks", BD, s, beats_seen, last_out - first_out + 1);
        if (last_out - first_out + 1 != beats_seen) begin errors++; $display("output not continuous"); end
      end
    end

    // 6. Random traffic: sizes, contents, strip order, input gaps, output stalls
    for (int i = 0; i < NRAND; i++) begin
      if (i % 25 == 0) begin
        in_gap   = (i / 25) % 3 == 0 ? 0 : (i / 25) % 3 == 1 ? 25 : 60;
        out_mode = (i / 75) % 3;
      end
      w = $urandom_range(0, 9);
      w = w < 4 ? 0 : w < 7 ? 1 : w < 9 ? 2 : 3;
      random_block(w, $urandom_range(0, 9) < 7 ? $urandom_range(0, 1) : $urandom_range(2, 4));
      send(w, $urandom_range(0, 1), $urandom_range(0, 1), $urandom_range(0, 3) == 0);
    end
    drain();

    // 7. Output blocked until the input stops, then released
    in_gap = 0;
    out_mode = 3;
    fork
      for (int i = 0; i < 12; i++) begin random_block(3 - i % 4, 0); send(3 - i % 4, 0, 0, 0); end
      begin repeat (600) @(posedge clk); out_mode = 0; end
    join
    drain();

    // 8. One-clock reset at every offset (every RSTEP-th in the normal run, and 25 to 40) of a mixed sequence. The block sent
    //    straight after it is checked, and a full one that follows must not see any strip from before.
    for (off = 0; off < (FULL != 0 ? 150 : 100); off += (FULL != 0 && off >= 25 && off < 40) ? 1 : RSTEP) begin
      out_mode = off % 4 == 3 ? 3 : 0;
      fork
        for (int i = 0; i < 40 && !aborted; i++) begin
          s = (i + off/7) % 4;
          random_block(s, i % 3 == 0 ? 4 : 0);
          send(s, i % 2, 0, i % 5 == 0);
        end
        begin
          repeat (off) @(posedge clk);
          #1; rst = 1;
          if (exp_q.size() != 0) busy_abort++;
          @(posedge clk); #2;
          rst = 0;
        end
      join
      exp_q.delete();
      in_valid = 0;
      aborted = 0;
      n_abort++;
      out_mode = 0;
      w = off % 4;
      random_block(w, 0);
      send(w, off/4 % 2, 0, 0);
      random_block(3 - w, 1);
      send(3 - w, 0, 1, 0);
      drain();
    end

    // ---- coverage ----
    // 1862 is the largest column sum of magnitudes of the 32-point matrix
    if (peak_col < 1861*32767 || trough_col > -1861*32767 || peak_row < 1861*32767 || trough_row > -1861*32767) begin
      errors++;
      $display("sums not at full scale: %0d %0d %0d %0d", trough_col, peak_col, trough_row, peak_row);
    end
    if (n_colclip == 0 || n_sat_hi == 0 || n_sat_lo == 0 || n_wait == 0 || busy_abort * 5 < n_abort * 4) begin
      errors++;
      $display("coverage: clips %0d, saturations %0d/%0d, waits %0d, aborts with work inside %0d", n_colclip, n_sat_hi, n_sat_lo, n_wait, busy_abort);
    end
    $display("BD=%0d: %0d blocks (4x4 %0d, 8x8 %0d, 16x16 %0d, 32x32 %0d, DST %0d), %0d beats checked, %0d resets (%0d with work inside), %0d input waits, sums %0d..%0d and %0d..%0d, %0d errors",
      BD, blocks, seen[0], seen[1], seen[2], seen[3], seen[4], checks, n_abort, busy_abort, n_wait,
      trough_col, peak_col, trough_row, peak_row, errors);
    fin = 1;
  end
endmodule
