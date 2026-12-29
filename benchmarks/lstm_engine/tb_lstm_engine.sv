// Self-checking bench for lstm_engine.
//  - lstm_act: all 65536 inputs of the three variants against $tanh / $exp.
//  - three small configurations and the default size run operation scripts; every output word is compared with the
//    expected words written by gen_vectors.py from a separate model. Output must be stable under stall.
//    The ordinary run takes the complete scripts vec_<cfg>_{ops,exp}.hex of the small configurations a and c and the
//    short quick_<cfg>_{ops,exp}.hex of b and of the default size d. EXTENDED=1 takes the complete scripts of all four.
//  - the default size also checks the weight port: every beat address bit, and accepted writes across a reset.
// Weights are a hash of their address, computed here and in gen_vectors.py, which keeps the vector files small.
`timescale 1ns/1ps

module tb_lstm_engine #(parameter bit EXTENDED = 0);
  logic clk = 0;
  always #5 clk = ~clk;

  logic [4:0] done;
  wire [31:0] errs [5];
  wire [31:0] checks [5];
  // a configuration that has finished gets no more clocks
  logic [4:0] run = '1;
  always @(negedge clk) run <= ~done;
  wire [4:0] ck = {5{clk}} & run;

  tb_act u_act (.clk(ck[0]), .done(done[0]), .errs(errs[0]), .checks(checks[0]));
  tb_run #(.FULL(1),        .NAME("a"), .ROWS(16),  .COLS(4), .EL(4),  .WDEPTH(512),  .GROUPS(8),  .LAYERS(4), .STREAMS(4),
           .INBEATS(8),  .SEED(1)) u_a (.clk(ck[1]), .done(done[1]), .errs(errs[1]), .checks(checks[1]));
  tb_run #(.FULL(EXTENDED), .NAME("b"), .ROWS(32),  .COLS(8), .EL(16), .WDEPTH(128),  .GROUPS(4),  .LAYERS(4), .STREAMS(8),
           .INBEATS(4),  .SEED(2)) u_b (.clk(ck[2]), .done(done[2]), .errs(errs[2]), .checks(checks[2]));
  tb_run #(.FULL(1),        .NAME("c"), .ROWS(8),   .COLS(4), .EL(8),  .WDEPTH(64),   .GROUPS(4),  .LAYERS(2), .STREAMS(2),
           .INBEATS(4),  .SEED(3)) u_c (.clk(ck[3]), .done(done[3]), .errs(errs[3]), .checks(checks[3]));
  tb_run #(.FULL(EXTENDED), .NAME("d"), .ROWS(128), .COLS(8), .EL(16), .WDEPTH(4096), .GROUPS(32), .LAYERS(8), .STREAMS(64),
           .INBEATS(64), .SEED(4)) u_d (.clk(ck[4]), .done(done[4]), .errs(errs[4]), .checks(checks[4]));

  initial begin
    $display("LSTM regression EXTENDED=%0d", EXTENDED);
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
  parameter bit FULL = 0,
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

  int bank_checks = 0, timing_checks = 0;

  function automatic logic [63:0] bank_word(input bit last_bank, input int beat);
    return {last_bank ? 32'h72ea5901 : 32'h4b8c36af, beat[15:0], ~beat[15:0]};
  endfunction

  // Exercise every beat bit in both polarities. Dropping one bit aliases a
  // walking one onto zero and the last beat onto a different walking zero.
  task automatic check_weight_banks;
    localparam int BITS = $clog2(WDEPTH);
    localparam int COUNT = 2*BITS + 2;
    localparam int BANKS = 4*ROWS*NH;
    int beat[COUNT];
    logic [63:0] first_word, last_word;
    beat[0] = 0;
    beat[COUNT-1] = WDEPTH-1;
    for (int k = 0; k < BITS; k++) begin
      beat[1+k] = 1 << k;
      beat[1+BITS+k] = (WDEPTH-1) ^ (1 << k);
    end
    for (int i = 0; i < COUNT; i++) begin
      cwrite(0, beat[i]*BANKS, bank_word(0, beat[i]));
      cwrite(0, beat[i]*BANKS + BANKS-1, bank_word(1, beat[i]));
    end
    quiet;
    repeat (ROWS/EL+2) @(negedge clk);
    for (int i = 0; i < COUNT; i++) begin
      first_word = dut.g_slab[0].g_dot[0].u_dot.g_mem[0].mem[beat[i]];
      last_word = dut.g_slab[ROWS/EL-1].g_dot[4*EL-1].u_dot.g_mem[NH-1].mem[beat[i]];
      if (first_word !== bank_word(0, beat[i])) begin
        errs++;
        $display("ERROR first weight bank beat %0d got %h expected %h", beat[i], first_word, bank_word(0, beat[i]));
      end
      if (last_word !== bank_word(1, beat[i])) begin
        errs++;
        $display("ERROR last weight bank beat %0d got %h expected %h", beat[i], last_word, bank_word(1, beat[i]));
      end
      bank_checks += 2;
      checks += 2;
    end
    $display("weight port: %0d bank words checked", bank_checks);
  endtask

  // Send the one-beat feature vector and compare the entire returned frame.
  task automatic check_patch_frame(input bit first);
    int deadline;
    send(STREAMS-1, first, 64'd16384, 1);
    send(STREAMS-1, first, 64'd16384, 0);
    quiet;
    deadline = 0;
    while (rp < nexp && deadline < 150) begin
      @(negedge clk);
      deadline++;
    end
    repeat (4) @(negedge clk);
    if (rp != nexp) $fatal(1, "FAIL patch frame returned %0d of %0d words", rp, nexp);
  endtask

  // A default-size one-layer model. Only the last row of each slab has a nonzero
  // candidate-gate weight, on feature 4. Restart the frame without rewriting any weight.
  task automatic check_weight_reset;
    int row, start_checks, start_errors;
    localparam int SLABS = ROWS / EL;
    localparam int WORDS = ROWS / 4;
    start_checks = checks;
    start_errors = errs;
    ld_seed = 0; ld_sc = 0; ld_mode = 1; ld_n = 1 + ROWS / COLS;
    -> load;
    #1;
    for (int r = 0; r < ROWS; r++) cwrite(1, r, 0);
    cwrite(2, 0, (14 << 16) | 1);
    cwrite(3, 0, (1 << 16) | 1);

    // With g = tanh(1) and i = o = 1/2, c rounds to 780 in Q4.11 and
    // h rounds to 5955 in Q0.15. Check every lane and all output sidebands.
    nexp = WORDS;
    for (int k = 0; k < WORDS; k++) begin
      x_data[k] = (k % (EL/4) == EL/4-1) ? (64'd5955 << 48) : 0;
      x_stream[k] = SW'(STREAMS-1);
      x_last[k] = k == WORDS-1;
      x_ovf[k] = 0;
    end

    for (int delta = 1; delta <= SLABS+2; delta++) begin
      rp = 0;
      for (int slab = 0; slab < SLABS; slab++) begin
        row = slab*EL + EL-1;
        cwrite(0, (3*ROWS + row)*NH + 1, 0);
      end
      quiet;
      repeat (SLABS+2) @(negedge clk);
      for (int slab = 0; slab < SLABS; slab++) begin
        row = slab*EL + EL-1;
        @(negedge clk);
        cw_valid = 1; cw_sel = 0; cw_addr = CAW'((3*ROWS + row)*NH + 1); cw_data = 4096;
        in_valid = slab >= SLABS-2; in_stream = SW'(STREAMS-1); in_first = 0; in_data = 16384;
        @(posedge clk);
        if (cw_ready !== 1'b1 || (in_valid && in_ready !== 1'b1))
          $fatal(1, "FAIL reset setup transfer refused at slab %0d", slab);
      end
      quiet;
      repeat (delta-1) @(negedge clk);
      if (delta >= 2 && busy !== 1'b1) $fatal(1, "FAIL expected busy before reset at +%0d", delta);
      // Offer a conflicting write on the reset edge. Only the earlier transfer counts.
      rst = 1; cw_valid = 1; cw_data = 0;
      @(posedge clk);
      if (cw_ready !== 1'b0) $fatal(1, "FAIL configuration ready in reset at +%0d", delta);
      @(negedge clk);
      cw_valid = 0; rst = 0;
      if ({busy, in_ready, out_valid} !== 3'b000) $fatal(1, "FAIL frame survived reset at +%0d", delta);

      cwrite(3, 0, (1 << 16) | 1);
      quiet;
      check_patch_frame(0);
    end
    if (checks-start_checks != WORDS*(SLABS+2)) $fatal(1, "FAIL reset sweep count");
    $display("weight reset: %0d output words at offsets 1 through %0d, %0d errors",
             checks-start_checks, SLABS+2, errs-start_errors);
    // All eight patches at beat zero must survive writes to the same banks
    // at the upper half of the store. A fresh frame uses only the low beats.
    rp = 0;
    start_errors = errs;
    for (int slab = 0; slab < SLABS; slab++) begin
      row = slab*EL + EL-1;
      cwrite(0, ((WDEPTH/2*4 + 3)*ROWS + row)*NH + 1, 0);
    end
    quiet;
    repeat (SLABS+2) @(negedge clk);
    check_patch_frame(1);
    $display("weight alias: %0d inference words after writes at beat %0d, %0d errors", rp, WDEPTH/2, errs-start_errors);
    // Begin the vector script with a fresh stream and disabled layer count.
    rst = 1;
    @(negedge clk);
    rst = 0;
    rp = 0; nexp = 0;
  endtask

  int fo, fe, rc, i, n, w, t0, resets, busy_n, v_last, v_ovf;
  logic [7:0] op;
  logic [31:0] a0, a1, a2, a3;
  logic [63:0] d;
  initial begin
    done = 0; errs = 0; checks = 0; busy_n = 0; resets = 0;
    repeat (4) @(negedge clk);
    rst = 0;
    if (NAME == "d") begin
      check_weight_banks;
      check_weight_reset;
    end
    if (FULL) begin
      fe = $fopen({"vec_", NAME, "_exp.hex"}, "r");
      fo = $fopen({"vec_", NAME, "_ops.hex"}, "r");
    end else begin
      fe = $fopen({"quick_", NAME, "_exp.hex"}, "r");
      fo = $fopen({"quick_", NAME, "_ops.hex"}, "r");
    end
    if (fe == 0 || fo == 0) begin errs = 1; $display("ERROR %s: vector files missing", NAME); end
    while (fe != 0 && $fscanf(fe, "%h %h %h %h", a0, v_last, v_ovf, d) == 4) begin
      x_stream[nexp] = SW'(a0); x_last[nexp] = v_last[0]; x_ovf[nexp] = v_ovf[0]; x_data[nexp] = d;
      nexp++;
    end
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
          timing_checks++;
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
    $display("%s: %0d output words, %0d bank words, %0d durations, %0d errors, %0d of %0d resets while computing, t = %0t",
             NAME, checks-bank_checks-timing_checks, bank_checks, timing_checks, errs, busy_n, resets, $time);
    done = 1;
  end
endmodule
