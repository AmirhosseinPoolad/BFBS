// Self-checking bench for cabac_dec. Vectors come from gen_vectors.py: slices of real H.264 streams, slices coded from
// the binarisation tables, broken slices and noise, 170 in all. Every beat (value, position, last, error) is compared.
//   run 1  all slices in order at full speed, with the clock count of the real slices
//   run 2  all slices, shuffled, random gaps on all three ports
//   run 3  one-clock resets at every phase of a START and all along a slice, each followed by a complete short slice
`timescale 1ns/1ps
module tb_cabac_dec;
  localparam int MAXB = 65536, MAXC = 32768, MAXX = 131072, MAXS = 256, MAXO = 4096;
  logic [8:0]  bytes [MAXB];
  logic [13:0] cmds  [MAXC];
  logic [32:0] beats [MAXX];
  logic [31:0] sl    [4 * MAXS];
  int ns;

  logic clk = 0, rst = 1;
  always #5 clk = ~clk;

  logic               cmd_valid = 0, cmd_ready, s_valid = 0, s_ready, s_last = 0, m_valid, m_ready = 0, m_last, m_err;
  logic [4:0]         cmd_op = 0;
  logic [8:0]         cmd_arg = 0;
  logic [7:0]         s_data = 0;
  logic signed [23:0] m_value;
  logic [5:0]         m_pos;

  cabac_dec dut (.*);

  // Order of the slices in the current run; each port walks through it on its own.
  int ord [MAXO];
  int nord = 0;
  int ci = 0, cp = 0, bi = 0, bp = 0, xi = 0, xp = 0;       // slice number in ord, position in the vector file
  int pc = 100, ps = 100, pm = 100;                         // percent of clocks a port may move
  bit flush = 0;                                            // forget everything in flight (with reset)

  int errors = 0, checks = 0, clk_checks = 0, cyc = 0, t_second = 0, hold_checks = 0;
  int n_starved = 0, n_blocked = 0, n_fwd0 = 0, n_fwd1 = 0, n_err = 0, n_drop = 0, n_rst = 0, n_gap = 0;
  logic        hv = 0;
  logic [32:0] held;

  task automatic fail(input string what);
    errors++;
    if (errors <= 20) $display("ERROR %s: slice %0d beat %0d at %0t", what, (xi < nord) ? ord[xi] : -1, xp, $time);
  endtask

  function automatic int first_of(input int i, input int col);
    return (i < nord) ? int'(sl[4 * ord[i] + col]) : 0;
  endfunction

  wire [23:0] mag = m_value[23] ? -m_value : m_value;
  wire [32:0] got = {mag, m_value[23], m_err, m_last, m_pos};

  always @(posedge clk) begin
    cyc <= cyc + 1;
    if (flush) begin
      ci = 0; bi = 0; xi = 0;
      cp = first_of(0, 1); bp = first_of(0, 0); xp = first_of(0, 2);
      cmd_valid <= 0; s_valid <= 0; m_ready <= 0; hv <= 0;
    end else if (!rst) begin
      // commands
      if (cmd_valid && cmd_ready) begin
        if (cmd_op == 0) begin
          if (ci > 0 && pc == 100 && ps == 100 && pm == 100 && sl[4 * ord[ci - 1] + 3] != 0) begin
            clk_checks++;
            if (cyc - t_second != int'(sl[4 * ord[ci - 1] + 3])) begin
              fail("clock count");
              $display("  slice %0d took %0d clocks, expected %0d", ord[ci - 1], cyc - t_second, sl[4 * ord[ci - 1] + 3]);
            end
          end
        end else if (cp == int'(sl[4 * ord[ci] + 1]) + 1) t_second = cyc;
        cp = cp + 1;
        if (cp == int'(sl[4 * ord[ci] + 5])) begin ci = ci + 1; cp = first_of(ci, 1); end
      end
      if (!cmd_valid || cmd_ready) begin
        cmd_valid <= (ci < nord) && ($urandom_range(99) < pc);
        {cmd_op, cmd_arg} <= (ci < nord) ? cmds[cp] : 14'h3fff;
      end
      // slice data
      if (s_valid && s_ready) begin
        if (dut.ctl == dut.C_DRAIN) n_drop++;
        bp = bp + 1;
        if (bp == int'(sl[4 * ord[bi] + 4])) begin bi = bi + 1; bp = first_of(bi, 0); end
      end
      if (!s_valid || s_ready) begin
        s_valid <= (bi < nord) && ($urandom_range(99) < ps);
        {s_last, s_data} <= (bi < nord) ? bytes[bp] : 9'h0a5;
      end
      // results
      if (m_valid !== 1'b0 && m_valid !== 1'b1) fail("m_valid unknown");
      if (hv) begin
        hold_checks++;
        if (!m_valid || got !== held) fail("beat changed while waiting");
      end
      hv   <= m_valid && !m_ready;
      held <= got;
      if (m_valid && m_ready) begin
        checks++;
        if (xi >= nord) fail("beat without a command");
        else begin
          if (got !== beats[xp]) begin
            fail("beat");
            if (errors <= 20) $display("  got value %0d pos %0d last %b err %b, expected %h", m_value, m_pos, m_last, m_err, beats[xp]);
          end
          if (m_err) n_err++;
          xp = xp + 1;
          if (xp == int'(sl[4 * ord[xi] + 6])) begin xi = xi + 1; xp = first_of(xi, 2); end
        end
      end
      m_ready <= ($urandom_range(99) < pm);
      // what the run reached
      if (dut.ctl == dut.C_WALK) begin
        if (!dut.slot) n_blocked++;
        else if (!dut.step) n_starved++;
        if (dut.step && dut.w.mode == 2'd0 && dut.use_fwd) begin
          if (dut.sel) n_fwd1++; else n_fwd0++;
        end
      end
      if (cmd_ready && !cmd_valid && ci < nord) n_gap++;
    end
  end

  task automatic restart;                                   // one-clock reset and a fresh start with ord[]
    @(negedge clk); rst = 1; flush = 1;
    @(negedge clk); rst = 0; flush = 0;
    if (m_valid !== 1'b0 || cmd_ready !== 1'b1 || s_ready !== 1'b0) fail("state after reset");
    n_rst++;
  endtask

  task automatic finish_run(input string name, input int limit);
    int t0, c0;
    t0 = cyc; c0 = checks;
    while (xi < nord && cyc - t0 < limit && errors < 100) @(negedge clk);
    if (xi < nord) begin fail("run did not finish"); $display("  %s: %0d of %0d slices", name, xi, nord); end
    repeat (20) @(negedge clk);
    if (ci != nord && xi >= nord) fail("commands left");
    if (name != "") $display("%s: %0d slices, %0d beats, %0d clocks", name, nord, checks - c0, cyc - t0);
  endtask

  task automatic stop_on_error;                             // a failed run leaves nothing useful to continue from
    if (errors != 0) begin
      $display("FAIL %0d errors", errors);
      $finish;
      #1;
    end
  endtask

  int shortest [8];
  int long_sl;

  initial begin
    int j, t, tries;
    for (int i = 0; i < 4 * MAXS; i++) sl[i] = {32{1'bx}};
    $readmemh("bytes.hex", bytes); $readmemh("cmds.hex", cmds); $readmemh("beats.hex", beats); $readmemh("slices.hex", sl);
    ns = 0;
    while (ns < MAXS - 1 && ^sl[4 * ns + 4] !== 1'bx) ns++;
    if (ns != 170) fail("number of slices in the vector file");

    nord = ns;
    for (int i = 0; i < ns; i++) ord[i] = i;
    restart;
    finish_run("run 1 (full speed)", 2000000);
    stop_on_error;
    if (clk_checks < 25) fail("too few clock counts checked");
    if (n_fwd0 < 1000 || n_fwd1 < 1000) fail("too little forwarding");
    if (n_drop < 100) fail("too few bytes discarded by START");

    // Shuffled twice: slow commands and a slow stream, then a slow receiver.
    n_blocked = 0; n_starved = 0; n_gap = 0;
    for (int k = 0; k < 2; k++) begin
      for (int i = 0; i < ns; i++) ord[i] = i;
      for (int i = ns - 1; i > 0; i--) begin
        j = $urandom_range(i); t = ord[i]; ord[i] = ord[j]; ord[j] = t;
      end
      pc = (k == 0) ? 15 : 90;
      ps = (k == 0) ? 10 : 70;
      pm = (k == 0) ? 80 : 20;
      restart;
      finish_run("run 2 (gaps)", 3000000);
      stop_on_error;
    end
    $display("run 2: clocks with output blocked %0d, stream starved %0d, no command %0d", n_blocked, n_starved, n_gap);
    if (n_blocked < 20000 || n_starved < 20000 || n_gap < 5000) fail("too few gaps");

    // Resets. The interrupted slice is a long coded one or a real one, the one after it is short.
    pc = 100; ps = 100; pm = 100;
    begin
      int n, len;
      n = 0;
      for (int i = 0; i < ns && n < 8; i++) begin
        len = sl[4 * i + 5] - sl[4 * i + 1];
        if (sl[4 * i + 4] - sl[4 * i] < 80 && len > 5 && len < 30) begin shortest[n] = i; n++; end
      end
      if (n < 8) fail("no short slices");
    end
    tries = 0;
    for (int k = 0; k < 300; k++) begin
      int at;
      // offsets from the first command: 1..24, the end of the context initialisation, then steps through the slice
      at = (k < 24) ? k + 1 : (k < 74) ? 1010 + (k - 24) : 1060 + (k - 74) * (1 + (k & 7)) + (k & 3);
      long_sl = (k & 1) ? $urandom_range(30) : 31 + $urandom_range(23);
      pm = (k & 2) ? 100 : 40;
      nord = 2; ord[0] = long_sl; ord[1] = long_sl;
      restart;
      repeat (at) @(negedge clk);
      nord = 1; ord[0] = shortest[k & 7];
      restart;
      finish_run("", 20000);
      stop_on_error;
      tries++;
    end
    $display("run 3 (reset): %0d interrupted slices", tries);

    $display("beats %0d (with m_err %0d), hold checks %0d, clock counts %0d, resets %0d", checks, n_err, hold_checks, clk_checks, n_rst);
    $display("clocks with output blocked %0d, stream starved %0d, no command %0d; forwarded contexts %0d after bin 0, %0d after bin 1; bytes discarded %0d",
             n_blocked, n_starved, n_gap, n_fwd0, n_fwd1, n_drop);
    if (checks < 220000) fail("too few beats");
    if (errors == 0) $display("PASS"); else $display("FAIL %0d errors", errors);
    $finish;
  end

  initial begin
    #100_000_000;
    $display("FAIL timeout"); $finish;
  end
endmodule
