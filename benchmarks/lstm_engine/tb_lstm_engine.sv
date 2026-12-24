// Self-checking bench for lstm_engine.
//  - lstm_act: all 65536 inputs of the three variants against $tanh / $exp.
//  - three small configurations and the default size run the operation scripts vec_<cfg>_ops.hex; every output word is
//    compared with vec_<cfg>_exp.hex (written by gen_vectors.py from a separate model). Output must be stable under stall.
// Weights are a hash of their address, computed here and in gen_vectors.py, which keeps the vector files small.
`timescale 1ns/1ps

module tb_lstm_engine;
  logic clk = 0;
  always #5 clk = ~clk;

  logic [4:0] done;
  wire [31:0] errs [5];
  wire [31:0] checks [5];

  tb_act u_act (.clk, .done(done[0]), .errs(errs[0]), .checks(checks[0]));
  tb_run #(.NAME("a"), .ROWS(16),  .COLS(4), .EL(4),  .WDEPTH(512),  .GROUPS(8),  .LAYERS(4), .STREAMS(4),
           .INBEATS(8),  .SEED(1)) u_a (.clk, .done(done[1]), .errs(errs[1]), .checks(checks[1]));
  tb_run #(.NAME("b"), .ROWS(32),  .COLS(8), .EL(16), .WDEPTH(128),  .GROUPS(4),  .LAYERS(4), .STREAMS(8),
           .INBEATS(4),  .SEED(2)) u_b (.clk, .done(done[2]), .errs(errs[2]), .checks(checks[2]));
  tb_run #(.NAME("c"), .ROWS(8),   .COLS(4), .EL(8),  .WDEPTH(64),   .GROUPS(4),  .LAYERS(2), .STREAMS(2),
           .INBEATS(4),  .SEED(3)) u_c (.clk, .done(done[3]), .errs(errs[3]), .checks(checks[3]));
`ifndef SMALL_ONLY
  tb_run #(.NAME("d"), .ROWS(128), .COLS(8), .EL(16), .WDEPTH(4096), .GROUPS(32), .LAYERS(8), .STREAMS(64),
           .INBEATS(64), .SEED(4)) u_d (.clk, .done(done[4]), .errs(errs[4]), .checks(checks[4]));
`else
  assign done[4] = 1'b1;
  assign errs[4] = 0;
  assign checks[4] = 1;
`endif

  initial begin
    fork
      wait (&done);
      #100ms;
    join_any
    if (!(&done)) $display("FAIL timeout, done = %b", done);
    else if (errs[0] + errs[1] + errs[2] + errs[3] + errs[4] != 0)
      $display("FAIL %0d errors", errs[0] + errs[1] + errs[2] + errs[3] + errs[4]);
    else if (checks[0] != 3 * 65536 || checks[1] == 0 || checks[2] == 0 || checks[3] == 0 || checks[4] == 0)
      $display("FAIL checks missing");
    else $display("PASS %0d checks", checks[0] + checks[1] + checks[2] + checks[3] + checks[4]);
    $finish;
  end
endmodule

module tb_act (input logic clk, output logic done, output int errs, output int checks);
  logic signed [15:0] z = 0;
  logic [15:0] y0, y1, y2;
  lstm_act #(.SIGMOID(1), .UPSHIFT(0)) u0 (.clk, .z, .y(y0));
  lstm_act #(.SIGMOID(0), .UPSHIFT(1)) u1 (.clk, .z, .y(y1));
  lstm_act #(.SIGMOID(0), .UPSHIFT(2)) u2 (.clk, .z, .y(y2));

  task automatic cmp(input string what, input int zi, input logic [15:0] got, input real want);
    real d;
    d = $itor($signed(got)) - want * 32768.0;
    checks++;
    if (!(d < 1.4 && d > -1.4)) begin
      errs++;
      if (errs < 10) $display("ERROR %s(%0d) got %0d expected %f", what, zi, $signed(got), want * 32768.0);
    end
  endtask

  initial begin
    done = 0; errs = 0; checks = 0;
    for (int n = 0; n < 65536 + 6; n++) begin
      @(negedge clk);
      if (n >= 6) begin
        cmp("sigmoid", n - 32774, y0, 1.0 / (1.0 + $exp(-(n - 32774) / 4096.0)));
        cmp("tanh",    n - 32774, y1, $tanh((n - 32774) / 4096.0));
        cmp("tanh c",  n - 32774, y2, $tanh((n - 32774) / 2048.0));
      end
      z = 16'(n - 32768);
    end
    $display("activation functions: %0d checks, %0d errors", checks, errs);
    done = 1;
  end
endmodule

module tb_run #(
  parameter NAME = "a",
  parameter int ROWS = 8, COLS = 4, EL = 4, WDEPTH = 256, GROUPS = 8, LAYERS = 4, STREAMS = 4, INBEATS = 8, SEED = 1
) (input logic clk, output logic done, output int errs, output int checks);
  localparam int SW  = $clog2(STREAMS);
  localparam int CAW = $clog2(WDEPTH) + $clog2(ROWS) + $clog2(COLS);
  localparam int NH  = COLS / 4;
  localparam int MAXE = 1 << 16;

  logic rst = 1;
  logic cw_valid = 0, cw_ready, in_valid = 0, in_ready, in_first = 0, out_valid, out_ready = 0, out_last, out_ovf, busy;
  logic [1:0] cw_sel = 0;
  logic [CAW-1:0] cw_addr = 0;
  logic [63:0] cw_data = 0, in_data = 0, out_data;
  logic [SW-1:0] in_stream = 0, out_stream;

  lstm_engine #(.ROWS(ROWS), .COLS(COLS), .EL(EL), .WDEPTH(WDEPTH), .GROUPS(GROUPS), .LAYERS(LAYERS),
                .STREAMS(STREAMS), .INBEATS(INBEATS)) dut (.*);

  function automatic logic [31:0] mix(input logic [31:0] v);
    logic [31:0] a;
    a = v * 32'h9E3779B1;
    a = a ^ (a >> 15);
    a = a * 32'h85EBCA77;
    a = a ^ (a >> 13);
    a = a * 32'hC2B2AE3D;
    return a ^ (a >> 16);
  endfunction

  // four weights at word address i = {beat, gate, row, half}
  function automatic logic [63:0] wword(input int i, input logic [31:0] seed, input int sc, input int mode);
    logic [63:0] r;
    logic signed [15:0] e;
    if (mode != 0) return {4{seed[15:0]}};
    r = {mix(2 * i + seed + 1), mix(2 * i + seed)};
    for (int k = 0; k < 4; k++) begin
      e = r[16*k +: 16];
      e = e >>> sc;
      r[16*k +: 16] = e;
    end
    return r;
  endfunction

  // direct load of the weight memories, saves the port writes (4M for the full model) where the port is not the subject
  event load;
  logic [31:0] ld_seed;
  int ld_sc, ld_n, ld_mode;
  for (genvar s = 0; s < ROWS / EL; s++) begin : g_s
    for (genvar u = 0; u < 4 * EL; u++) begin : g_u
      for (genvar h = 0; h < NH; h++) begin : g_h
        always @(load)
          for (int b = 0; b < ld_n; b++)
            dut.g_slab[s].g_dot[u].u_dot.g_mem[h].mem[b] =
              wword(((b * 4 + u % 4) * ROWS + s * EL + u / 4) * NH + h, ld_seed, ld_sc, ld_mode);
      end
    end
  end

  // expected output words
  logic [63:0] x_data [MAXE];
  logic [SW-1:0] x_stream [MAXE];
  logic x_last [MAXE];
  logic x_ovf [MAXE];
  int nexp = 0, rp = 0, limit = 0;               // words read from the file, next word to compare, words due so far

  int seed_r = SEED;
  int p_gap = 0, p_stall = 0;

  // output monitor
  logic held = 0;
  logic [63+SW+2:0] hold;
  always @(negedge clk) out_ready = ($urandom(seed_r) & 255) >= p_stall;
  always @(posedge clk) begin
    if (rst) held <= 0;
    else begin
      if (held && (!out_valid || hold !== {out_data, out_stream, out_last, out_ovf})) begin
        errs++;
        $display("ERROR %s: output changed while stalled", NAME);
      end
      held <= out_valid === 1'b1 && !out_ready;
      hold <= {out_data, out_stream, out_last, out_ovf};
      if (out_valid === 1'bx) begin
        errs++;
        $display("ERROR %s: out_valid is x", NAME);
      end
      if (out_valid && out_ready) begin
        checks++;
        if (rp >= nexp || {out_data, out_stream, out_last, out_ovf} !== {x_data[rp], x_stream[rp], x_last[rp], x_ovf[rp]}) begin
          errs++;
          if (errs < 10) $display("ERROR %s: word %0d got %h stream %0d last %b ovf %b, expected %h %0d %b %b", NAME, rp,
                                  out_data, out_stream, out_last, out_ovf, x_data[rp], x_stream[rp], x_last[rp], x_ovf[rp]);
        end
        rp++;
      end
    end
  end

  int busy_c = 0, busy_last = 0;                 // clocks of the current / last busy phase
  always @(posedge clk)
    if (busy) busy_c <= busy_c + 1;
    else if (busy_c != 0) begin
      busy_last <= busy_c;
      busy_c    <= 0;
    end

  // drivers: signals change at the falling edge, handshakes are sampled at the rising edge
  logic ok;
  task cwrite(input logic [1:0] sel, input logic [31:0] addr, input logic [63:0] data);
    @(negedge clk);
    in_valid = 0;
    cw_valid = 1; cw_sel = sel; cw_addr = CAW'(addr); cw_data = data;
    ok = 0;
    while (!ok) begin
      @(posedge clk);
      ok = cw_ready;
    end
  endtask

  task send(input logic [31:0] stream, input logic first, input logic [63:0] data, input logic head);
    @(negedge clk);
    in_valid = 0;
    while (($urandom(seed_r) & 255) < p_gap) @(negedge clk);
    in_valid = 1; in_data = data;
    in_stream = head ? SW'(stream) : SW'($urandom(seed_r));     // sidebands only count with the first word
    in_first  = head ? first : 1'($urandom(seed_r));
    ok = 0;
    while (!ok) begin
      @(posedge clk);
      ok = in_ready;
    end
  endtask

  task quiet;
    @(negedge clk);
    cw_valid = 0; in_valid = 0;
  endtask

  int fo, fe, rc, i, n, w, t0, resets, busy_n, v_last, v_ovf;
  logic [7:0] op;
  logic [31:0] a0, a1, a2, a3;
  logic [63:0] d;
  initial begin
    done = 0; errs = 0; checks = 0; busy_n = 0; resets = 0;
    fe = $fopen({"vec_", NAME, "_exp.hex"}, "r");
    fo = $fopen({"vec_", NAME, "_ops.hex"}, "r");
    if (fe == 0 || fo == 0) begin errs = 1; $display("ERROR %s: vector files missing", NAME); end
    while (fe != 0 && $fscanf(fe, "%h %h %h %h", a0, v_last, v_ovf, d) == 4) begin
      x_stream[nexp] = SW'(a0); x_last[nexp] = v_last[0]; x_ovf[nexp] = v_ovf[0]; x_data[nexp] = d;
      nexp++;
    end
    repeat (4) @(negedge clk);
    rst = 0;
    while (fo != 0 && $fscanf(fo, " %c", op) == 1) begin
      if (op != "c" && op != "w") quiet;

      case (op)
        "c": begin
          rc = $fscanf(fo, "%h %h %h", a0, a1, d);
          cwrite(a0[1:0], a1, d);
        end
        "w", "l": begin
          rc = $fscanf(fo, "%h %h %h %h", a0, a1, a2, a3);
          if (op == "w")
            for (i = 0; i < a2 * 4 * ROWS * NH; i++) cwrite(2'd0, i, wword(i, a0, a1, a3));
          else begin
            ld_seed = a0; ld_sc = a1; ld_n = a2; ld_mode = a3;
            -> load;
            #1;
          end
        end
        "f": begin
          rc = $fscanf(fo, "%h %h %h", a0, a1, a2);
          for (i = 0; i < a2; i++) begin
            rc = $fscanf(fo, "%h", d);
            send(a0, a1[0], d, i == 0);
          end
        end
        "p": rc = $fscanf(fo, "%h %h", p_gap, p_stall);
        "b": while (!busy) @(negedge clk);
        "t": begin
          rc = $fscanf(fo, "%h", n);
          checks++;
          if (busy_last != n) begin
            errs++;
            $display("ERROR %s: frame took %0d clocks, expected %0d", NAME, busy_last, n);
          end
        end
        "e": rc = $fscanf(fo, "%h", limit);
        "x": begin
          t0 = 0;
          while (rp < limit && t0 < 200000) begin @(negedge clk); t0++; end
          if (rp < limit) begin
            errs++;
            $display("ERROR %s: only %0d of %0d words came out", NAME, rp, limit);
          end
          repeat (20) @(negedge clk);            // nothing extra may follow
          if (rp > limit) begin errs++; $display("ERROR %s: extra output", NAME); end
          rp = limit;
        end
        "r": begin
          rc = $fscanf(fo, "%h %h %h", n, w, i);
          repeat (n) @(negedge clk);
          resets++;
          if (busy) busy_n++;
          rst = 1;
          repeat (w) @(negedge clk);
          rst = 0;
          rp = i;
        end
        default: begin errs++; $display("ERROR %s: bad operation", NAME); end
      endcase
    end
    quiet;
    if (rp != nexp || nexp == 0) begin errs++; $display("ERROR %s: %0d of %0d words", NAME, rp, nexp); end
    if (resets != 0 && 2 * busy_n < resets) begin errs++; $display("ERROR %s: too few resets while computing", NAME); end
    $display("%s: %0d words compared, %0d errors, %0d of %0d resets while computing, t = %0t", NAME, checks, errs, busy_n,
             resets, $time);
    done = 1;
  end
endmodule
