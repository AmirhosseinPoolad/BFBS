// Self-checking bench for simt_gpu: quick_<cfg>.hex by default, vec_<cfg>.hex with EXTENDED=1 (format in gen_programs.py). The expected memory
// contents come from a model that executes every thread by itself, without warps or a divergence stack.
`timescale 1ns/1ps
`include "tb_config_reset.svh"

module tb_simt_gpu #(parameter bit EXTENDED = 0);
  logic clk = 0;
  always #5 clk = ~clk;
  wire [5:0] done;
  // a configuration that has finished gets no more clocks: idle, the default size would still take most of the run time
  logic [5:0] run = '1;
  always @(negedge clk) run <= ~done;
  wire [5:0] ck = {6{clk}} & run;
  wire [31:0] e0, e1, e2, e3, e4, n0, n1, n2, n3, n4;
  wire [31:0] config_errors, config_words;
  tb_config_reset u_config (.clk(ck[5]), .done(done[5]), .errors(config_errors), .words(config_words));

  tb_run #(.EXTENDED(EXTENDED), .NAME("a"), .CORES(2),  .LANES(4),  .WARPS(4),  .SLINES(64),   .SDEPTH(16), .GBANKS(2), .GLINES(1024), .SEED(1))
    u_a (.clk(ck[0]), .done(done[0]), .errs(e0), .checks(n0));
  tb_run #(.EXTENDED(EXTENDED), .NAME("b"), .CORES(3),  .LANES(8),  .WARPS(8),  .SLINES(32),   .SDEPTH(16), .GBANKS(4), .GLINES(512),  .SEED(2))
    u_b (.clk(ck[1]), .done(done[1]), .errs(e1), .checks(n1));
  // the smallest machine, and one whose scratchpad is larger than the global memory
  tb_run #(.EXTENDED(EXTENDED), .NAME("c"), .CORES(1),  .LANES(4),  .WARPS(2),  .IDEPTH(64), .SLINES(2),   .SDEPTH(2),  .GBANKS(2), .GLINES(2), .SEED(4))
    u_c (.clk(ck[3]), .done(done[3]), .errs(e3), .checks(n3));
  tb_run #(.EXTENDED(EXTENDED), .NAME("e"), .CORES(1),  .LANES(16), .WARPS(2),  .IDEPTH(128), .SLINES(512), .SDEPTH(32), .GBANKS(2), .GLINES(32), .SEED(5))
    u_e (.clk(ck[4]), .done(done[4]), .errs(e4), .checks(n4));
`ifndef SMALL_ONLY
  tb_run #(.EXTENDED(EXTENDED), .NAME("d"), .CORES(32), .LANES(32), .WARPS(16), .SLINES(1024), .SDEPTH(64), .GBANKS(8), .GLINES(2048), .SEED(3))
    u_d (.clk(ck[2]), .done(done[2]), .errs(e2), .checks(n2));
`else
  assign done[2] = 1'b1;
  assign e2 = 0;
  assign n2 = 1;
`endif

  initial begin
    $display("SIMT regression EXTENDED=%0d", EXTENDED);
    wait (&done);
    #1;
    if (config_words != 240 || config_errors != 0 || e0 + e1 + e2 + e3 + e4 != 0 || n0 == 0 || n1 == 0 || n2 == 0 || n3 == 0 || n4 == 0)
      $fatal(1, "FAIL %0d errors", config_errors + e0 + e1 + e2 + e3 + e4);
    else $display("PASS %0d checks", config_words + n0 + n1 + n2 + n3 + n4);
    $finish;
  end
endmodule

module tb_run #(
  parameter bit EXTENDED = 0,
  parameter NAME = "a",
  parameter int CORES = 2, LANES = 4, WARPS = 4, SLINES = 64, SDEPTH = 16, GBANKS = 2, GLINES = 1024, IDEPTH = 1024, SEED = 1
) (input logic clk, output logic done, output int errs, output int checks);
  localparam int MAXN = 1 << 17;
  localparam int LIMIT = 200000;                          // clocks for one host access

  logic rst = 1, h_valid = 0, h_ready, h_write = 0, r_valid, busy;
  logic [1:0] h_sel = 0;
  logic [31:0] h_addr = 0;
  logic [63:0] h_wdata = 0, r_data;
  logic [2:0] err;

  simt_gpu #(.CORES(CORES), .LANES(LANES), .WARPS(WARPS), .SLINES(SLINES), .SDEPTH(SDEPTH), .GBANKS(GBANKS),
             .GLINES(GLINES), .IDEPTH(IDEPTH)) dut (.*);

  // every warp slot of every core must have been in use at some time
  logic [CORES*WARPS-1:0] seen = '0;
  for (genvar c = 0; c < CORES; c++) begin : g_seen
    always @(posedge clk) if (!rst) seen[c*WARPS +: WARPS] <= seen[c*WARPS +: WARPS] | dut.g_core[c].u_core.act;
  end

  // direct access to the banks: every bank copies its words between its memory and buf_m / got_m
  logic [63:0] buf_m [MAXN];
  logic [31:0] got_m [MAXN];
  int bd_base, bd_n;
  logic bd_fill;
  event bd_wr, bd_rd;
  for (genvar b = 0; b < GBANKS; b++) begin : g_b
    int i, a;
    always @(bd_wr)
      for (i = 0; i < bd_n; i++) begin
        a = bd_base + i;
        if ((a / LANES) % GBANKS == b)
          dut.g_bank[b].mem[a / LANES / GBANKS][(a % LANES) * 32 +: 32] = bd_fill ? buf_m[0][31:0] : buf_m[i][31:0];
      end
    always @(bd_rd)
      for (i = 0; i < bd_n; i++) begin
        a = bd_base + i;
        if ((a / LANES) % GBANKS == b) got_m[i] = dut.g_bank[b].mem[a / LANES / GBANKS][(a % LANES) * 32 +: 32];
      end
  end

  int seed_r = SEED;
  logic ok;
  int t0;

  task fail(input string what);
    errs++;
    if (errs < 20) $display("ERROR %s op %0d: %s", NAME, nop, what);
  endtask

  // host access: signals change at the falling edge, the handshake is sampled at the rising edge
  task host(input logic wr, input logic [1:0] sel, input logic [31:0] addr, input logic [63:0] data);
    @(negedge clk);
    h_valid = 0;
    while (($urandom(seed_r) & 15) == 0) @(negedge clk);
    h_valid = 1; h_write = wr; h_sel = sel; h_addr = addr; h_wdata = data;
    ok = 0;
    t0 = 0;
    while (!ok && t0 < LIMIT) begin
      @(posedge clk);
      ok = h_ready;
      t0++;
    end
    if (!ok) begin fail("host access not accepted"); stuck = 1; end
    @(negedge clk);
    h_valid = 0;
  endtask

  int nrd = 0;                                            // answers must come one by one, only when asked for
  logic asked = 0;
  logic [63:0] ans;
  always @(posedge clk)
    if (r_valid === 1'b1) begin
      nrd++;
      ans = r_data;
      if (!asked) fail("answer without a read");
    end

  int fd, rc, nop = 0, base, n, i, v, resets = 0, cut = 0, cut_err = 0, clocks, klimit = 200000;
  logic [31:0] hash;
  int tm [2];
  logic [7:0] op;
  logic [31:0] w;
  logic stuck = 0, ended = 0;

  task readwords;
    rc = $fscanf(fd, "%h %h", base, n);
    if (n > MAXN) begin fail("script too large"); n = 0; end
    for (i = 0; i < n; i++) rc = $fscanf(fd, "%h", buf_m[i]);
  endtask

  task cmp(input int k, input logic [31:0] got);
    checks++;
    if (got !== buf_m[k][31:0]) begin
      errs++;
      if (errs < 20) $display("ERROR %s op %0d: word %h got %h expected %h", NAME, nop, base + k, got, buf_m[k][31:0]);
    end
  endtask

  task portread;
    for (i = 0; i < n && !stuck; i += 2) begin
      asked = 1;
      v = nrd;
      host(0, 2'd1, (base + i) / 2, {$urandom(seed_r), $urandom(seed_r)});
      t0 = 0;
      while (nrd == v && t0 < LIMIT) begin @(negedge clk); t0++; end
      if (nrd != v + 1) begin fail("read without an answer"); stuck = 1; end
      asked = 0;
      cmp(i, ans[31:0]);
      cmp(i + 1, ans[63:32]);
    end
  endtask

  initial begin
    done = 0; errs = 0; checks = 0;
    if (EXTENDED) fd = $fopen({"vec_", NAME, ".hex"}, "r");
    else fd = $fopen({"quick_", NAME, ".hex"}, "r");
    if (fd == 0) fail("vector file missing");
    @(negedge clk);
    @(negedge clk);
    rst = 0;                                              // one clock of reset
    while (fd != 0 && !stuck && $fscanf(fd, " %c", op) == 1) begin
      nop++;
      if (nop % 100 == 0) $display("%s: operation %0d, %0d checks, %0d errors, t = %0t", NAME, nop, checks, errs, $time);
      case (op)
        "i": begin readwords; for (i = 0; i < n; i++) host(1, 2'd0, base + i, buf_m[i]); end
        "c", "l": begin
          base = 0;
          if (op == "c") rc = $fscanf(fd, "%h", base);
          rc = $fscanf(fd, "%h", buf_m[0]);
          host(1, 2'd2, base, buf_m[0]);
        end
        "m": begin readwords; for (i = 0; i < n; i += 2) host(1, 2'd1, (base + i) / 2, {buf_m[i+1][31:0], buf_m[i][31:0]});
                   repeat (8) @(negedge clk); end
        "M", "f": begin
          if (op == "M") readwords;
          else rc = $fscanf(fd, "%h %h %h", base, n, buf_m[0]);
          bd_base = base; bd_n = n; bd_fill = op == "f";
          -> bd_wr;
          #1;
        end
        "g": begin
          rc = $fscanf(fd, "%h", w);
          clocks = 0;
          while (busy && clocks < klimit) begin @(negedge clk); clocks++; end
          checks++;
          if (busy) begin fail("kernel does not end"); stuck = 1; end
          else if (err !== w[2:0]) fail("wrong error bits");
        end
        "v", "h": begin
          readwords;
          portread;
          checks++;
          if (op == "h" && !busy) fail("kernel ended before the host access");
        end
        "w": begin
          readwords;
          for (i = 0; i < n; i += 2) host(1, 2'd1, (base + i) / 2, {buf_m[i+1][31:0], buf_m[i][31:0]});
          checks++;
          if (!busy) fail("kernel ended before the host access");
        end
        "C", "I": begin
          rc = $fscanf(fd, "%h %h", base, buf_m[0]);
          checks += 2;
          if (!busy) fail("kernel ended before the host access");
          host(1, op == "C" ? 2'd2 : 2'd0, base, buf_m[0]);
          if (busy) fail("configuration write accepted while busy");
        end
        "r": begin
          rc = $fscanf(fd, "%h %h", base, n);
          asked = 1;
          host(0, 2'd1, base, '0);
          repeat (n) @(negedge clk);
          rst = 1;
          @(negedge clk);
          rst = 0;
          asked = 0;
          repeat (30) @(negedge clk);                     // an answer now is an error
          h_sel = 2'd1;
          #1;
          checks++;
          if (h_ready !== 1'b1) fail("not ready after reset");
        end
        "V": begin
          readwords;
          bd_base = base; bd_n = n;
          -> bd_rd;
          #1;
          for (i = 0; i < n; i++) cmp(i, got_m[i]);
        end
        "H": begin
          rc = $fscanf(fd, "%h %h %h", base, n, w);
          bd_base = base; bd_n = n;
          -> bd_rd;
          #1;
          hash = 0;
          for (i = 0; i < n; i++) hash = hash * 32'h01000193 + got_m[i];
          checks++;
          if (hash !== w) fail("wrong hash of the results");
        end
        "T": begin rc = $fscanf(fd, "%h", n); tm[n & 1] = clocks; end
        "D": begin
          rc = $fscanf(fd, "%h %h", base, n);
          checks++;
          if (tm[1] - tm[0] < base || tm[1] - tm[0] > n) begin
            fail("kernel time out of range");
            $display("  %0d clocks more, allowed %0d to %0d", tm[1] - tm[0], base, n);
          end
        end
        "t": rc = $fscanf(fd, "%h", klimit);
        "k": begin
          rc = $fscanf(fd, "%h %h", n, buf_m[0]);
          repeat (n) @(negedge clk);
          resets++;
          if (busy) cut++;
          if (err != 0) cut_err++;
          rst = 1;
          @(negedge clk);
          rst = 0;
          checks++;
          if (busy !== 1'b0 || err !== 3'd0) fail("busy or error bits after reset");
          h_valid = 1; h_write = 1; h_sel = 2'd2; h_addr = 0; h_wdata = buf_m[0];
          @(posedge clk);
          if (h_ready !== 1'b1) fail("launch after reset not accepted");
          @(negedge clk);
          h_valid = 0;
          if (busy !== 1'b1) fail("not busy after a launch");
        end
        "E": begin
          rc = $fscanf(fd, "%h", n);
          if (rc == 1 && n == nop - 1) ended = 1;
          stuck = 1;                                      // nothing may follow
        end
        default: begin fail("bad operation"); stuck = 1; end
      endcase
    end
    if (!ended) fail("script cut short or damaged");
    if (2 * cut < resets) fail("too few resets inside a kernel");
    if (NAME != "d" && cut_err == 0) fail("no reset with an error bit set");
    if (!(&seen)) fail("some warp slots were never used");
    $display("%s: %0d operations, %0d checks, %0d errors, %0d of %0d resets inside a kernel, t = %0t", NAME, nop, checks, errs,
             cut, resets, $time);
    done = 1;
  end
endmodule
