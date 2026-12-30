// Self-checking bench for nat_firewall. Plays the scripts of gen_vectors.py, which holds the model, on three sizes of
// the session table: 64 sessions with one public address, 65536 with two, and the default 262144 with eight.
// Frames that come out are compared beat by beat, the counters after a sweep of the table. Input gaps and output stalls
// change during a script. The small size is then reset for one clock after every number of clocks of a short script,
// which runs again in full after each reset. A second script for the small size holds resets of its own: at every clock
// of a lookup, while sessions end, and after every register has been changed.
// The normal run leaves out the size of 65536, takes a shorter script (c16) for the default size, without a sweep of the
// whole table, and resets the short script at every third clock. NAT_EXTENDED runs everything.
// Prints PASS or FAIL.
`timescale 1ns/1ps

module tb_nat_firewall;
  logic [3:0] fin;
`ifdef NAT_EXTENDED
  localparam int X = 1;
`else
  localparam int X = 0;
`endif
  int e0, e1, e2, e3;
  nat_bench #(.LSET(4),  .LBUF(9),  .RESETS(X ? 1 : 3), .IN("in_s4.hex"),  .OUT("out_s4.hex"))  b0 (.go(1'b1),   .fin(fin[0]), .errors(e0));
  if (X) begin : g_full
    nat_bench #(.LSET(14), .LBUF(10), .RESETS(0), .IN("in_s14.hex"), .OUT("out_s14.hex")) b1 (.go(fin[0]), .fin(fin[1]), .errors(e1));
    nat_bench #(.LSET(16), .LBUF(11), .RESETS(0), .IN("in_s16.hex"), .OUT("out_s16.hex")) b2 (.go(fin[1]), .fin(fin[2]), .errors(e2));
  end else begin : g_short
    assign fin[1] = 1'b1, e1 = 0;
    nat_bench #(.LSET(16), .LBUF(11), .RESETS(0), .IN("in_c16.hex"), .OUT("out_c16.hex")) b2 (.go(fin[0]), .fin(fin[2]), .errors(e2));
  end
  nat_bench #(.LSET(4),  .LBUF(9),  .RESETS(0), .IN("in_r4.hex"),  .OUT("out_r4.hex"))  b3 (.go(1'b1),   .fin(fin[3]), .errors(e3));
  initial begin
    wait (&fin || e0 + e1 + e2 + e3 >= 20);
    if (&fin && e0 + e1 + e2 + e3 == 0) $display("PASS");
    else $display("FAIL: %0d errors", e0 + e1 + e2 + e3);
    $finish;
  end
endmodule

module nat_bench #(parameter int LSET = 4, LBUF = 9, RESETS = 0, parameter IN = "", parameter OUT = "") (
  input  logic go,
  output logic fin,
  output int   errors
);
  logic        clk = 0, rst = 0, tick = 0, in_valid = 0, in_ready, in_last = 0, in_dir = 0;
  logic        out_valid, out_ready = 0, out_last, out_dir, cfg_we = 0;
  logic [63:0] in_data = '0, out_data;
  logic [2:0]  in_empty = '0, out_empty;
  logic [7:0]  cfg_addr = '0;
  logic [31:0] cfg_wdata = '0, cfg_rdata;
  nat_firewall #(.LSET(LSET), .LBUF(LBUF)) dut (.*);

  localparam int N = 65536;
  logic [79:0] cmd [N];
  logic [71:0] exp [N];
  int n_cmd = 0, n_out = 0;
  initial begin errors = 0; fin = 0; end

  int n_clk = 0, cp = 0, op_ = 0, quiet = 0, left = 0, frames = 0, checks = 0, stalls = 0, blocked = 0, waits = 0, holds = 0;
  task automatic bad(input string s);
    errors++;
    if (errors < 20) $display("%m: %s, clock %0d, command %0d, beat %0d", s, n_clk, cp, op_);
  endtask

  // ---- one clock: the command at cp decides the inputs ----
  int          idle_pct = 0, stall_pct = 0;
  logic        hold = 0;                               // output blocked until the input is
  logic        fast = 0;                               // speed test
  logic        first = 1, offered = 0, was_stalled = 0, asked = 0;
  logic [68:0] held;
  logic [79:0] c;
  logic [71:0] x, mask;
  int          since = 0;                              // clocks after the reset
  int          calm = 250;                             // clocks without any beat after which nothing is under way
  task automatic step(input logic reset, input logic offer);
    c = cmd[cp];
    in_valid = 0; tick = 0; cfg_we = 0; rst = reset;
    in_data = {$urandom, $urandom}; in_last = 1'($urandom); in_empty = 3'($urandom); in_dir = 1'($urandom);
    cfg_addr = 8'($urandom); cfg_wdata = $urandom;
    case (c[79:72])
      8'h01: begin cfg_we = 1; cfg_addr = c[39:32]; cfg_wdata = c[31:0]; end
      8'h02:
        if (offered || fast || hold || $urandom_range(99) >= idle_pct) begin
          offered  = 1;
          in_valid = 1; in_data = c[63:0]; in_last = c[71];
          if (c[71]) in_empty = c[69:67];
          if (first) in_dir = c[70];
        end
      8'h04: tick = left != 0 || c[15:0] != 0;
      8'h05: cfg_addr = c[39:32];
      8'h08: tick = 1;
      default: ;
    endcase
    if (reset) in_valid = offer;
    out_ready = fast || (!hold && $urandom_range(99) >= stall_pct);
    #4;
    if (was_stalled && !reset && (!out_valid || {out_last, out_dir, out_last ? out_empty : 3'd0, out_data} !== held)) bad("output changed while waiting");
    was_stalled = out_valid === 1'b1 && !out_ready && !reset;
    held = {out_last, out_dir, out_last ? out_empty : 3'd0, out_data};
    if (out_valid === 1'bx || in_ready === 1'bx) if (n_clk > 1) bad("unknown handshake");
    since = reset ? 0 : since + 1;
    if (since >= 1 && since <= 1 << LSET && in_ready !== 1'b0) bad("in_ready high while the table is cleared");
    if (since == (1 << LSET) + 3 && in_ready !== 1'b1) bad("in_ready low after the table has been cleared");
    quiet++;
    if (!reset && out_valid === 1'b1) begin
      quiet = 0;
      if (!out_ready) stalls++;
      else begin
        x    = exp[op_];
        mask = '1;
        if (x[71]) mask[63:0] = '1 << 8 * x[69:67];
        else       mask[69:67] = '0;
        if (op_ >= n_out) bad("frame that should not come out");
        else if ((({out_last, out_dir, out_empty, 3'd0, out_data} ^ {x[71:67], 3'd0, x[63:0]}) & mask) !== '0) begin
          bad("wrong beat");
          if (errors < 20) $display("  %b %b %0d %h, expected %b %b %0d %h", out_last, out_dir, out_empty, out_data, x[71], x[70], x[69:67], x[63:0]);
        end
        op_++;
        if (out_last) frames++;
      end
    end
    if (in_valid && !reset) begin
      quiet = 0;
      if (in_ready !== 1'b1) begin
        blocked++;
        waits++;
        if (waits == 64 && hold) begin
          hold = 0;
          holds++;
        end
        if (fast) bad("in_ready low at full speed");
        if (waits == 200000) begin bad("input blocked"); errors += 20; end
      end else waits = 0;
    end
    if (!reset)
      case (c[79:72])
        8'h02: if (in_valid && in_ready) begin cp++; offered = 0; first = c[71]; end
        8'h03: if (hold) begin bad("bench: the input was never blocked"); hold = 0; end
        else if (quiet > calm) begin
          if (op_ != c[31:0]) bad("frames missing");
          op_ = c[31:0];
          cp++;
          idle_pct  = $urandom_range(3) * 25;
          stall_pct = $urandom_range(3) * 30;
        end
        8'h04: begin                                   // left counts down
          if (left == 0) left = 32'(c[15:0]);
          if (left > 0) left--;
          if (left == 0) cp++;
        end
        8'h05: begin
          if (asked) begin
            checks++;
            if (cfg_rdata !== c[31:0]) begin
              bad("register");
              if (errors < 20) $display("  %h: %0d, expected %0d", c[39:32], cfg_rdata, c[31:0]);
            end
            cp++;
          end
          asked = !asked;
        end
        8'h06: begin
          left = left == 0 ? ((1 << LSET) + 2) * 8 : left - 1;
          if (left == 0) cp++;
        end
        8'h0a: begin hold = 1; cp++; end
        8'h07: begin fast = c[0]; cp++; end
        8'h0b, 8'hff: ;
        default: cp++;
      endcase
    #1 clk = 1;
    #5 clk = 0;
    n_clk++;
  endtask

  // back to the start of the script, after a reset; the table is cleared meanwhile
  task automatic restart(input logic offer);
    step(1, offer);
    cp = 0; op_ = 0; left = 0; asked = 0; first = 1; offered = 0; quiet = 0; fast = 0; hold = 0; was_stalled = 0; waits = 0;
  endtask

  // one clock of the script, which can hold resets
  int waited = 0, n_scr = 0, at, in_slot [8];
  task automatic play;
    at = cp;
    if (cmd[at][79:72] != 8'h0b) begin
      waited = 0;
      step(0, 0);
    end else if (waited < 32'(cmd[at][15:0]) || !(cmd[at][19] || dut.slot === cmd[at][18:16]) || (cmd[at][21] && dut.p_ip !== 1'b1)) begin
      waited++;
      if (waited == 1000) begin bad("bench: no clock for the reset"); errors += 20; end
      step(0, 0);
    end else begin
      if (dut.p_ip === 1'b1) in_slot[dut.slot]++;
      restart(cmd[at][20]);
      cp  = at + 1;
      op_ = cmd[at][63:32];
      waited = 0;
      n_scr++;
    end
  endtask

  int mark = 0, n_rst = 0, n_out_rst = 0, len = 0, t0;
  initial begin
    for (int i = 0; i < 8; i++) in_slot[i] = 0;
    wait (go);
    $readmemh(IN, cmd);
    $readmemh(OUT, exp);
    while (n_cmd < N-1 && cmd[n_cmd][79:72] >= 1 && cmd[n_cmd][79:72] <= 11) n_cmd++;
    while (n_out < N-1 && exp[n_out][66:64] == 0) n_out++;
    if (cmd[n_cmd] !== {8'hff, 40'd0, 32'(n_cmd)} || exp[n_out] !== {40'hff_ffff_ffff, 32'(n_out)}) begin
      bad("bench: script damaged");
      errors += 20;
    end
    for (int i = 1; i < n_cmd; i++) if (cmd[i] == {8'h09, 72'd1}) mark = i;
    restart(0);
    while (cp != n_cmd && errors < 20) play();
    if (op_ != n_out) bad("frames missing at the end");
    $display("LSET %0d: %0d clocks, %0d frames out, %0d registers compared, %0d clocks with the output stalled, %0d with the input blocked (%0d times by a blocked output), %0d resets in the script, %0d errors",
      LSET, n_clk, frames, checks, stalls, blocked, holds, n_scr, errors);
    if (n_scr > 0)                                     // two for each clock are placed there by the script
      for (int i = 0; i < 8; i++) if (in_slot[i] < 2) bad("bench: too few resets in a clock of a packet's lookup");
    if (RESETS > 0) begin
      calm = 90;                                       // enough for the few frames of the short script
      restart(0);
      t0 = n_clk;
      while (cp != mark && errors < 20) step(0, 0);
      len = n_clk - t0;
      restart(0);
      t0 = n_clk;
      for (int off = 0; off < len && errors < 20; off += RESETS) begin
        while (cp != mark && n_clk - t0 < off) step(0, 0);
        if (quiet <= 45) begin                         // otherwise everything has left
          if (dut.p_ip) in_slot[dut.slot]++;
          if (out_valid) n_out_rst++;
          restart(off / RESETS % 2 == 0);
          n_rst++;
          while (cp != mark && errors < 20) step(0, 0);
          restart(off / RESETS % 3 == 0);
          t0 = n_clk;
        end
      end
      if (n_out_rst < 20 / RESETS) bad("bench: too few resets during a frame that leaves");
      $display("  %0d resets under way, %0d while a frame left, %0d %0d %0d %0d %0d %0d %0d %0d in the clocks of a lookup, %0d errors", n_rst, n_out_rst,
        in_slot[0], in_slot[1], in_slot[2], in_slot[3], in_slot[4], in_slot[5], in_slot[6], in_slot[7], errors);
    end
    fin = 1;
  end
endmodule
