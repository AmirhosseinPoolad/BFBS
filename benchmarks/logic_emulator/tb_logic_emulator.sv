// Test bench of logic_emulator: carries out scripts of gen_programs.py for four sizes one after the other.
// The ordinary run takes quick_*.hex: every kind of test, with fewer circuits, emulated clocks and reset offsets.
// EXTENDED=1 takes the complete script_*.hex.
`timescale 1ns/1ps
module tb_logic_emulator #(parameter bit EXTENDED = 0);
`ifndef ONLY
 `define ONLY 4'b1111
`endif
  localparam logic [3:0] ONLY = `ONLY;
  logic [3:0] go = '0, done;
  int errs [4], checks [4];
  if (ONLY[0]) begin : g_a
    tb_run #(.EXTENDED(EXTENDED), .TAG("a"), .CLUSTERS(2), .PROCS(32), .STEPS(32)) r (.go(go[0]), .done(done[0]), .errs(errs[0]), .checks(checks[0]));
  end else assign done[0] = 1'b1;
  if (ONLY[1]) begin : g_b
    tb_run #(.EXTENDED(EXTENDED), .TAG("b"), .CLUSTERS(4), .PROCS(64), .STEPS(64), .BULK(1)) r (.go(go[1]), .done(done[1]), .errs(errs[1]), .checks(checks[1]));
  end else assign done[1] = 1'b1;
  if (ONLY[2]) begin : g_c
    tb_run #(.EXTENDED(EXTENDED), .TAG("c"), .CLUSTERS(8), .PROCS(32), .STEPS(256), .BULK(1)) r (.go(go[2]), .done(done[2]), .errs(errs[2]), .checks(checks[2]));
  end else assign done[2] = 1'b1;
  if (ONLY[3]) begin : g_d
    tb_run #(.EXTENDED(EXTENDED), .TAG("d"), .CLUSTERS(32), .PROCS(64), .STEPS(256), .BULK(2)) r (.go(go[3]), .done(done[3]), .errs(errs[3]), .checks(checks[3]));
  end else assign done[3] = 1'b1;

  int te, tc;
  initial begin
    $display("logic_emulator regression EXTENDED=%0d", EXTENDED);
    te = 0;
    tc = 0;
    for (int i = 0; i < 4; i++) if (ONLY[i]) begin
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

// BULK 1: random programs go straight into the instruction memories instead of through the host port, 2: the data bits too
module tb_run #(parameter bit EXTENDED = 0, parameter TAG = "a", parameter int CLUSTERS = 2, PROCS = 32, STEPS = 32, BULK = 0) (
  input logic go, output logic done, output int errs, output int checks
);
  localparam int MAXL = 40000, MAXQ = 65536;

  logic clk = 0, rst = 0;
  initial begin
    wait (go);
    while (!done) #5 clk = !clk;
  end

  // ------------------------------------------------------------------------------------------------------------------------------ dut
  logic        h_valid = 0, h_write, h_rvalid, in_valid = 0, in_ready, out_valid, out_ready = 0;
  logic [21:0] h_addr;
  logic [31:0] h_wdata, h_rdata, in_data, out_data;
  logic_emulator #(.CLUSTERS(CLUSTERS), .PROCS(PROCS), .STEPS(STEPS)) dut (.*);

  task automatic fail(input string m);
    errs++;
    if (errs <= 12) $display("ERROR %s t=%0t line %0d: %s", TAG, $time, pc, m);
    if (errs == 200) begin
      $display("FAIL %s stopped at 200 errors", TAG);
      $finish;
    end
  endtask
  task automatic same(input string m, input logic [31:0] got, input logic [31:0] want);
    checks++;
    if (got !== want) fail($sformatf("%s: got %h expected %h", m, got, want));
  endtask
  function automatic logic [31:0] xs(input logic [31:0] x);
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    xs = x;
  endfunction

  // ------------------------------------------------------------------------------------------------ ports: queues, filled by the script
  int          now = 0;
  int          gap_pct = 0, stall_pct = 0;
  logic        open = 1;
  logic [31:0] iq [0:MAXQ-1], oq [0:MAXQ-1];       // input words, expected output words
  int          iw = 0, ir = 0, ow = 0, ord = 0, taken = 0;
  logic [34:0] rq [0:MAXQ-1];                      // expected answers of the host port: {kind, word}
  int          rt [0:MAXQ-1];                      // and their clock
  int          rw = 0, rr = 0;
  logic [31:0] rlast, sig;
  localparam logic [2:0] COMPARE = 0, KEEP = 1, HASH = 2;
  int          t_first = 0, t_last = 0, n_out = 0;
  logic        hold = 0;
  logic [31:0] held;

  always @(posedge clk) begin
    now <= now + 1;
    if (now > 3 && (^{h_rvalid, in_ready, out_valid} === 1'bx)) fail("unknown handshake");
    // input
    if (rst) in_valid <= 1'b0;
    else begin
      if (in_valid && in_ready) taken <= taken + 1;
      if (!in_valid || in_ready) begin
        in_valid <= 1'b0;
        in_data  <= 'x;
        if (ir < iw && int'($urandom_range(99)) >= gap_pct) begin
          in_valid <= 1'b1;
          in_data  <= iq[ir];
          ir       <= ir + 1;
        end
      end
    end
    // output
    out_ready <= open && int'($urandom_range(99)) >= stall_pct;
    hold <= out_valid && !out_ready && !rst;
    held <= out_data;
    if (hold) begin
      checks++;
      if (!out_valid || out_data !== held) fail("output changed while it waited");
    end
    if (out_valid && out_ready && !rst) begin
      if (ord < ow) same("output word", out_data, oq[ord]);
      else fail("output word that nobody expects");
      ord    <= ord + 1;
      n_out  <= n_out + 1;
      t_last <= now;
      if (n_out == 0) t_first <= now;
    end
    // answers of the host port; one that is there in the clock of a reset counts as cut off, later ones are errors
    if (rst) begin
    end else if (h_rvalid) begin
      if (rr == rw) fail("answer without a question");
      else begin
        same("clock of the answer", now, rt[rr]);
        case (rq[rr][34:32])
          COMPARE: same("word read", h_rdata, rq[rr][31:0]);
          KEEP:    rlast <= h_rdata;
          default: begin
            checks++;
            if (^h_rdata === 1'bx) fail("unknown data bit");
            sig <= xs(sig ^ h_rdata) + 32'h9E3779B9;
          end
        endcase
        rr <= rr + 1;
      end
    end else if (rr < rw && now >= rt[rr]) begin
      fail("no answer from the host port");
      rr <= rr + 1;
    end
  end

  // ------------------------------------------------------------------------------------------------------- one access, called at negedge
  task automatic host(input logic w, input logic [21:0] a, input logic [31:0] d);
    h_valid = 1'b1;
    h_write = w;
    h_addr  = a;
    h_wdata = w ? d : 'x;
    @(negedge clk);
    h_valid = 1'b0;                                // nothing may depend on the port without valid
    h_write = 1'bx;
    h_addr  = 'x;
    h_wdata = 'x;
  endtask
  task automatic ask(input logic [2:0] kind, input logic [21:0] a, input logic [31:0] d);
    rq[rw] = {kind, d};
    rt[rw] = now + 8;
    rw++;
    host(1'b0, a, '0);
  endtask
  task automatic answers();                        // wait for all of them, then start the list again
    while (rr < rw) @(negedge clk);
    rr = 0;
    rw = 0;
  endtask

  // ------------------------------------------------------------------------------------------------------------------- random programs
  logic [59:0] prog [0:CLUSTERS*PROCS*STEPS-1];   // [cluster, processor, step]
  logic [STEPS-1:0] own [0:CLUSTERS*PROCS-1], rec [0:CLUSTERS*PROCS-1];   // [cluster, processor]
  event        put_prog, put_data;
  if (BULK > 0) begin : g_bulk
    for (genvar c = 0; c < CLUSTERS; c++) begin : g_c
      for (genvar p = 0; p < PROCS; p++) begin : g_p
        localparam int N = c * PROCS + p;
        always @(put_prog) for (int t = 0; t < STEPS; t++) dut.g_cluster[c].g_proc[p].u_proc.u_ins.mem[t] = prog[N*STEPS+t];
        for (genvar k = 0; k < 4; k++) begin : g_k
          always @(put_data) for (int t = 0; t < STEPS; t++) begin
            dut.g_cluster[c].g_proc[p].u_proc.g_op[k].u_own.mem[t] = own[N][t];
            dut.g_cluster[c].g_proc[p].u_proc.g_op[k].u_rec.mem[t] = rec[N][t];
          end
        end
      end
    end
  end

  task automatic program_(input int len, input logic [31:0] seed);
    logic [31:0] x, r1, r2;
    logic [59:0] v;
    int          u, n;
    x = seed;
    for (int c = 0; c < CLUSTERS; c++)
      for (int p = 0; p < PROCS; p++)
        for (int t = 0; t <= len; t++) begin
          r1 = xs(x);
          r2 = xs(r1);
          x  = r2;
          v[15:0]  = r1[15:0];
          v[59:58] = r1[17:16] == 2'd2 && t % 8 != 1 ? 2'd3 : r1[17:16];
          v[57:52] = r1[23:18];
          for (int k = 0; k < 4; k++) begin
            u = int'(r2[8*k+:8]);
            u = k == 3 && r1[31:28] == '0 ? u % STEPS : u % (len + 1);
            if (u <= len && u > t + len - (r1[24+k] ? 5 : 3)) u = t;
            v[16+9*k+:9] = {r1[24+k], 8'(u)};
          end
          n = (c * PROCS + p) * STEPS + t;
          prog[n] = v;
          if (BULK == 0) begin
            host(1'b1, {2'd1, 5'(c), 6'(p), 8'(t), 1'b0}, v[31:0]);
            host(1'b1, {2'd1, 5'(c), 6'(p), 8'(t), 1'b1}, {4'd0, v[59:32]});
          end
        end
    if (BULK > 0) -> put_prog;
    for (int t = 0; t <= len; t++)
      host(1'b1, 22'h200000 | 22'(t), t % 8 == 1 ? 32'h80 : t % 8 == 3 ? 32'h40 | (t / 8) % CLUSTERS : 32'h0);
  endtask

  task automatic data(input logic [31:0] seed);
    logic [31:0] x;
    x = seed;
    for (int m = 0; m < 2; m++)
      for (int c = 0; c < CLUSTERS; c++)
        for (int h = 0; h < PROCS / 32; h++)
          for (int t = 0; t < STEPS; t++) begin
            x = xs(x);
            if (BULK < 2) host(1'b1, {2'd3, 5'd0, 1'(m), 5'(c), 1'(h), 8'(t)}, x);
            else for (int i = 0; i < 32; i++)
              if (m == 0) own[c*PROCS+32*h+i][t] = x[i];
              else rec[c*PROCS+32*h+i][t] = x[i];
          end
    if (BULK == 2) -> put_data;
  endtask

  // all data bits, or those of every n-th step
  task automatic signature(input logic [31:0] want, input int n);
    answers();
    sig = 32'd1;
    for (int m = 0; m < 2; m++)
      for (int c = 0; c < CLUSTERS; c++)
        for (int h = 0; h < PROCS / 32; h++)
          for (int t = 0; t < STEPS; t += n != 0 ? n : BULK == 2 ? 5 : 1) begin
            ask(HASH, {2'd3, 5'd0, 1'(m), 5'(c), 1'(h), 8'(t)}, '0);
            if (rw > 60000) answers();
          end
    answers();
    same("signature of the data bits", sig, want);
  endtask

  // -------------------------------------------------------------------------------------------------------------------------- script
  localparam logic [3:0] END = 0, WRITE = 1, READ = 2, WAIT = 3, RESET = 4, IN = 5, OUT = 6, MODE = 7, DRAIN = 8, IDLE = 9, PROG = 10,
                         SIG = 11, INIT = 12, SPACE = 13, PORTS = 14, INS = 15;
  logic [95:0] line [0:MAXL];
  int          pc = 0, lines;
  logic        ended = 0;

  task automatic step(input logic [95:0] l);
    logic [27:0] a;
    logic [63:0] d;
    int          t;
    a = l[91:64];
    d = l[63:0];
    case (l[95:92])
      WRITE: host(1'b1, a[21:0], d[31:0]);
      READ:  ask(COMPARE, a[21:0], d[31:0]);
      INS: begin
        if (!a[27]) host(1'b1, {2'd1, a[19:1], 1'b0}, d[31:0]);
        host(1'b1, {2'd1, a[19:1], 1'b1}, {4'd0, d[59:32]});
      end
      WAIT: begin                                  // until the machine stands
        t = 0;
        rlast = 32'd1;
        while (rlast[0] && t < 200000) begin
          ask(KEEP, 22'd0, '0);
          answers();
          t++;
        end
        same("state after the run", rlast, d[31:0]);
      end
      RESET: begin
        repeat (int'(a)) @(negedge clk);
        rst = 1'b1;
        if (d[0]) begin
          h_valid = 1'b1;
          h_write = 1'b1;
          h_addr  = 22'd0;
          h_wdata = 32'd1;
        end
        // questions that are open get no answer, words on their way are lost
        rr = 0;
        rw = 0;
        ir = 0;
        iw = 0;
        ord = 0;
        ow = 0;
        @(negedge clk);
        rst     = 1'b0;
        h_valid = 1'b0;
        same("out_valid after a reset", 32'(out_valid), 0);
        same("in_ready after a reset", 32'(in_ready), 1);
      end
      IN: begin
        if (ir == iw) begin
          ir = 0;
          iw = 0;
        end
        iq[iw] = d[31:0];
        iw++;
      end
      OUT: begin
        if (ord == ow) begin
          ord = 0;
          ow = 0;
        end
        oq[ow] = d[31:0];
        ow++;
      end
      MODE: {open, gap_pct, stall_pct} = {!a[16], 24'd0, a[15:8], 24'd0, a[7:0]};
      DRAIN: begin
        t = 0;
        while ((ord < ow || ir < iw || in_valid) && t < 200000) begin
          @(negedge clk);
          t++;
        end
        same("output words missing", ow - ord, 0);
        same("input words left", iw - ir + int'(in_valid), 0);
        repeat (20) @(negedge clk);                // nothing may follow
        same("output idle", 32'(out_valid), 0);
        answers();
      end
      IDLE: repeat (int'(a)) @(negedge clk);
      PROG: program_(int'(a), d[31:0]);
      INIT: data(d[31:0]);
      SIG: signature(d[31:0], int'(a));
      SPACE:
        if (a[0]) same("clocks from the first to the last output word", t_last - t_first, d[31:0]);
        else n_out = 0;
      PORTS: begin
        same("input words taken", taken, 32'(a));
        same("out_valid, in_ready", {30'd0, out_valid, in_ready}, d[31:0]);
      end
      END: begin
        answers();                                 // the last questions count too
        same("length of the script", pc, d[31:0]);
        ended = 1'b1;
      end
      default: ;
    endcase
    if (l[95:92] == RESET || l[95:92] == DRAIN) taken = 0;
  endtask

  initial begin
    done = 0;
    errs = 0;
    checks = 0;
    wait (go);
    if (EXTENDED) $readmemh({"script_", TAG, ".hex"}, line);
    else $readmemh({"quick_", TAG, ".hex"}, line);
    lines = int'(line[0]);
    if ($isunknown(line[0]) || lines < 100 || lines > MAXL) begin
      fail("no script");
      lines = 0;
    end
    @(negedge clk) rst = 1;
    @(negedge clk) rst = 0;
    while (pc < lines && !ended) begin
      if ($isunknown(line[pc+1])) begin
        fail("script cut short or damaged");
        ended = 1;
      end else begin
        step(line[pc+1]);
        pc++;
      end
      if (pc % 2000 == 0) begin
        $display("%s: line %0d of %0d, %0d checks, %0d errors, clock %0d", TAG, pc, lines, checks, errs, now);
        $fflush;
      end
    end
    same("end of the script reached", 32'(ended), 1);
    $display("%s: end, %0d checks, %0d errors, clock %0d", TAG, checks, errs, now);
    done = 1;
  end

  initial begin
    wait (go);
    #(1s) fail("timeout");
    $display("FAIL timeout");
    $finish;
  end
endmodule
