// Testbench of regex_nfa. Each rx_test drives one instance; a model that follows the transfers at the ports computes the
// expected beats from sets of positions, so any mix of bytes, configuration writes, stalls and resets can be sent.
//   - rule sets and records from gen_vectors.py on the default size, compared with Python's re as well (rules.hex)
//   - every bit of the follow matrix, the accept, start and class sets seen on its own, with a random set and its complement
//   - random automata with configuration writes, gaps and stalls at any time, one-clock resets at every offset
//   - both ends of each parameter range of the header: 8 groups x 32 positions x 1 rule, 1 x 256 x 32
//   - clocks from byte to beat, no idle clock at full speed, order of configuration and records, offset wrap
// The default run has the default size and 1 group x 32 positions x 4 rules with all of these tests, but few random automata.
// EXTENDED = 1 adds the other sizes and the full number of random automata.
`timescale 1ns/1ps
module rx_test #(
  parameter int E = 2,
  parameter int P = 64,
  parameter int R = 8,
  parameter int OW = 32,
  parameter int NRAND = 100,                    // random automata
  parameter bit FILE = 0,
  parameter bit BITS = 1                        // single bits and the long record
) (
  input  logic clk,
  output logic done,
  output int   errs,
  output int   checks
);
  localparam int NW = P / 32;
  localparam int N  = E * R;
  localparam int LAT = 4;

  logic           rst = 1'b1;
  logic           cfg_valid = 1'b0, cfg_ready;
  logic [15:0]    cfg_addr = '0;
  logic [31:0]    cfg_data = '0;
  logic           in_valid = 1'b0, in_ready, in_last = 1'b0;
  logic [7:0]     in_data = '0;
  logic           rsp_valid, rsp_ready = 1'b1, rsp_last;
  logic [OW-1:0]  rsp_offset;
  logic [N-1:0]   rsp_rules, rsp_seen;

  logic ck;                                     // stops when the instance is done
  assign ck = clk && !done;
  regex_nfa #(.E(E), .P(P), .R(R), .OW(OW)) dut (.clk(ck), .*);

  task automatic bad(input string what);
    errs++;
    if (errs < 20) $display("ERROR E=%0d P=%0d %s t=%0t", E, P, what, $time);
  endtask

  // ---------------------------------------------------------------- model
  logic [P-1:0] m_cls [E*256];
  logic [P-1:0] m_fol [E*P];
  logic [P-1:0] m_acc [E*R];
  logic [P-1:0] m_any [E];
  logic [P-1:0] m_bos [E];
  logic [R-1:0] m_once [E];
  logic [R-1:0] m_end [E];
  logic [P-1:0] m_act [E];
  logic [N-1:0] m_seen;
  longint       m_off = 0;                      // 0: next byte begins a record

  localparam int BW = OW + 2 * N + 1;           // a beat: {offset, rules, seen, last}
  logic [BW-1:0] xq [$];                        // expected beats and the clock in which their byte was taken
  int            xt [$];
  logic [BW-1:0] fq [$];                        // beats expected by the file and beats of the design for them
  logic [BW-1:0] gq [$];
  logic          in_file = 1'b0;
  int    now = 0;
  int    freeze = 0;                            // clock of the last stall or reset
  int    n_beat = 0, n_byte = 0, n_cfg = 0, n_held = 0, n_wait = 0, n_stall = 0, n_wrap = 0, n_ign = 0, n_rst_busy = 0;
  int    n_end = 0, n_multi = 0, n_file = 0;
  int    waiting = 0;

  task automatic m_write(input logic [15:0] a, input logic [31:0] d);
    int g, i, w;
    logic used;
    g = int'(a[13:11]); i = int'(a[10:3]); w = int'(a[2:0]);
    used = (g < E);
    if (g < E)
      case (a[15:14])
        2'd0: if (w < NW) m_cls[g*256+i][32*w +: 32] = d; else used = 1'b0;
        2'd1: if (w < NW && i < P) m_fol[g*P+i][32*w +: 32] = d; else used = 1'b0;
        2'd2: if (w < NW && i < R) m_acc[g*R+i][32*w +: 32] = d; else used = 1'b0;
        default:
          if (i == 0 && w < NW)      m_any[g][32*w +: 32] = d;
          else if (i == 1 && w < NW) m_bos[g][32*w +: 32] = d;
          else if (i == 2 && w == 0) m_once[g] = d[R-1:0];
          else if (i == 3 && w == 0) m_end[g] = d[R-1:0];
          else used = 1'b0;
      endcase
    if (!used) n_ign++;
  endtask

  task automatic m_byte(input logic [7:0] c, input logic last);
    logic [P-1:0] nxt;
    logic         on;
    logic [N-1:0] rules;
    rules = '0;
    if (m_off == 0) m_seen = '0;
    for (int g = 0; g < E; g++) begin
      nxt = '0;
      for (int j = 0; j < P; j++)
        if (m_cls[g*256+int'(c)][j]) begin
          on = m_any[g][j] || (m_off == 0 && m_bos[g][j]);
          if (m_off != 0 && !on)
            for (int i = 0; i < P; i++) if (m_act[g][i] && m_fol[g*P+i][j]) on = 1'b1;
          nxt[j] = on;
        end
      m_act[g] = nxt;
      for (int r = 0; r < R; r++)
        if ((nxt & m_acc[g*R+r]) != '0) begin
          if (m_end[g][r] && !last) n_end++;
          else begin
            if (m_once[g][r] && m_seen[g*R+r]) n_held++;
            else rules[g*R+r] = 1'b1;
            m_seen[g*R+r] = 1'b1;
          end
        end
    end
    if (last || rules != '0) begin
      xq.push_back({OW'(m_off), rules, m_seen, last});
      xt.push_back(now);
      if (m_off >= (longint'(1) << OW)) n_wrap++;
    end
    m_off = last ? 0 : m_off + 1;
  endtask

  logic [BW-1:0] held;
  logic  was_held = 1'b0;
  always @(posedge ck) begin : monitor
    logic [BW-1:0] got, want;
    int    t;
    now++;
    while (fq.size() != 0 && gq.size() != 0) begin
      want = fq.pop_front(); got = gq.pop_front();
      checks++; n_file++;
      if (got !== want) bad($sformatf("beat %h expected from re %h", got, want));
    end
    got = {rsp_offset, rsp_rules, rsp_seen, rsp_last};
    if (rst) begin
      if (in_ready || cfg_ready) bad("ready during reset");
      if (m_off != 0 || xq.size() != 0) n_rst_busy++;
      xq.delete(); xt.delete();
      m_off = 0; was_held = 1'b0; freeze = now; waiting = 0;
    end else begin
      if (was_held && (!rsp_valid || got !== held)) bad("waiting beat changed");
      if (rsp_valid) begin
        if (xq.size() == 0) bad($sformatf("beat not expected: %h", got));
        else if (rsp_ready) begin
          want = xq.pop_front(); t = xt.pop_front();
          checks++; n_beat++;
          if ($countones(want[N+1 +: N]) > 1) n_multi++;
          if (got !== want) bad($sformatf("beat %h expected %h", got, want));
          if (t > freeze && now - t != LAT) bad($sformatf("beat after %0d clocks", now - t));
          if (in_file) gq.push_back(got);
        end
      end else if (xq.size() != 0 && xt[0] > freeze && now - xt[0] >= LAT) begin
        bad("beat missing");
        xq.delete(); xt.delete();
      end
      held = got;
      was_held = rsp_valid && !rsp_ready;
      if (was_held) begin freeze = now; n_stall++; end
      if (cfg_valid && cfg_ready && m_off != 0) bad("configuration taken inside a record");
      if (cfg_valid && m_off == 0) begin
        if (in_ready) bad("record taken before a waiting configuration write");
        if (in_valid) n_wait++;
        waiting = was_held ? 0 : waiting + 1;
        if (waiting > LAT + 1) bad("configuration not taken");
      end else begin
        waiting = 0;
        if (in_ready !== !was_held) bad("in_ready");
      end
      if (cfg_ready) waiting = 0;
      if (cfg_valid && cfg_ready) begin m_write(cfg_addr, cfg_data); n_cfg++; end
      if (in_valid && in_ready) begin m_byte(in_data, in_last); n_byte++; end
    end
  end

  // ---------------------------------------------------------------- drivers; signals change on the falling edge
  int gaps = 0, stalls = 0;                     // per cent
  int hold = 0;
  always @(negedge ck) begin
    if (hold > 0) hold--;
    else if ($urandom_range(99) < stalls) hold = ($urandom_range(7) == 0) ? 12 : $urandom_range(2, 1);
    rsp_ready = (hold == 0);
  end

  int patience;
  task automatic send(input logic [7:0] c, input logic last);
    logic ok;
    while ($urandom_range(99) < gaps) @(negedge ck);
    in_valid = 1'b1; in_data = c; in_last = last;
    ok = 1'b0;
    patience = 0;
    while (!ok) begin
      @(posedge ck);
      ok = in_ready;
      patience++;
      if (patience > 5000) begin bad("input blocked"); $display("FAIL: input blocked"); $finish; end
      @(negedge ck);
    end
    in_valid = 1'b0; in_data = 8'($urandom); in_last = 1'($urandom);
  endtask

  int cpat;
  task automatic wr(input int kind, input int g, input int i, input int w, input logic [31:0] d);
    logic ok;
    cfg_valid = 1'b1; cfg_addr = {2'(kind), 3'(g), 8'(i), 3'(w)}; cfg_data = d;
    ok = 1'b0;
    cpat = 0;
    while (!ok) begin
      @(posedge ck);
      ok = cfg_ready;
      cpat++;
      if (cpat > 50000) begin bad("configuration blocked"); $display("FAIL: configuration blocked"); $finish; end
      @(negedge ck);
    end
    cfg_valid = 1'b0; cfg_addr = 16'($urandom); cfg_data = $urandom;
  endtask

  task automatic drain();
    int k;
    k = 0;
    while (xq.size() != 0 && k < 1000) begin @(negedge ck); k++; end
    if (k == 1000) bad("beats missing at the end");
    repeat (LAT + 2) @(negedge ck);
  endtask

  // All words of one set of all groups. mode 0: zero, 1: ones, 2: random, 3: complement of the model's value,
  // 4: sparse random. wr() finds the pipeline empty or waits for it.
  task automatic fill(input int kind, input int i, input int mode);
    logic [31:0] d, old;
    for (int g = 0; g < E; g++)
      for (int w = 0; w < NW; w++) begin
        case (kind)
          0: old = m_cls[g*256+i][32*w +: 32];
          1: old = m_fol[g*P+i][32*w +: 32];
          2: old = m_acc[g*R+i][32*w +: 32];
          default: old = (i == 0) ? m_any[g][32*w +: 32] : (i == 1) ? m_bos[g][32*w +: 32] :
                         (i == 2) ? 32'(m_once[g]) : 32'(m_end[g]);
        endcase
        case (mode)
          0: d = '0;
          1: d = '1;
          2: d = $urandom;
          3: d = ~old;
          default: d = $urandom & $urandom & $urandom & $urandom;
        endcase
        if (kind < 3 || i < 2 || w == 0) wr(kind, g, i, w, d);
      end
  endtask

  // Byte b < P stands for position b alone.
  task automatic one_class_each();
    for (int c = 0; c < 256; c++)
      for (int g = 0; g < E; g++)
        for (int w = 0; w < NW; w++) wr(0, g, c, w, (c / 32 == w) ? 32'd1 << (c % 32) : 32'd0);
  endtask

  // ---------------------------------------------------------------- programs
  // Each configuration bit decides alone about at least one beat.
  task automatic all_bits();
    one_class_each();
    fill(3, 2, 0); fill(3, 3, 0);
    // follow: position i is started by the first byte, j can only be reached from it
    fill(3, 0, 0); fill(3, 1, 1);
    for (int r = 0; r < R; r++) fill(2, r, (r == 0) ? 1 : 0);
    for (int pass = 0; pass < 2; pass++) begin
      for (int i = 0; i < P; i++) fill(1, i, 2 + pass);
      for (int i = 0; i < P; i++)
        for (int j = 0; j < P; j++) begin send(8'(i), 1'b0); send(8'(j), 1'b1); end
    end
    // accept
    for (int pass = 0; pass < 2; pass++) begin
      for (int r = 0; r < R; r++) fill(2, r, 2 + pass);
      for (int i = 0; i < P; i++) send(8'(i), 1'b1);
    end
    // starts: first byte, and second byte after one that no position takes
    for (int r = 0; r < R; r++) fill(2, r, 1);
    for (int k = 0; k < 4; k++) begin
      fill(3, 0, (k < 2) ? 2 + k : 0);
      fill(3, 1, (k < 2) ? 0 : k);
      for (int i = 0; i < P; i++) begin
        send(8'(i), 1'b1);
        send(8'hff, 1'b0); send(8'(i), 1'b1);
      end
    end
    // class table, R positions of each group at a time
    for (int i = 0; i < P; i++) fill(1, i, 0);
    fill(3, 0, 1);
    for (int pass = 0; pass < 2; pass++) begin
      for (int c = 0; c < 256; c++) fill(0, c, 2 + pass);
      for (int p = 0; p < P; p += R) begin
        for (int g = 0; g < E; g++)
          for (int r = 0; r < R; r++)
            for (int w = 0; w < NW; w++) wr(2, g, r, w, ((p + r) / 32 == w) ? 32'd1 << ((p + r) % 32) : 32'd0);
        for (int c = 0; c < 256; c++) send(8'(c), c == 255);
      end
    end
    drain();
  endtask

  task automatic random_automaton();
    for (int c = 0; c < 8; c++) fill(0, c, (c == 7) ? 4 : 2);
    for (int i = 0; i < P; i++) fill(1, i, ($urandom_range(3) == 0) ? 0 : 4);
    for (int r = 0; r < R; r++)
      for (int g = 0; g < E; g++)
        for (int w = 0; w < NW; w++) wr(2, g, r, w, ($urandom_range(NW) == 0) ? 32'd1 << $urandom_range(31) : 32'd0);
    fill(3, 0, ($urandom_range(1) == 0) ? 0 : 4); fill(3, 1, 4); fill(3, 2, 2); fill(3, 3, 2);
  endtask

  task automatic records(input int n, input int maxlen);
    for (int k = 0; k < n; k++) begin
      int len;
      len = $urandom_range(maxlen, 1);
      for (int i = 0; i < len; i++) send(8'($urandom_range(7)), i == len - 1);
    end
  endtask

  // Any address: sets that exist and words, indices and groups that do not.
  task automatic any_write();
    int kind, i, w;
    kind = $urandom_range(3);
    i = (kind == 0) ? $urandom_range(7) : ($urandom_range(3) == 0) ? $urandom_range(255) :
        (kind == 1) ? $urandom_range(P - 1) : (kind == 2) ? $urandom_range(R - 1) : $urandom_range(3);
    w = ($urandom_range(3) == 0) ? $urandom_range(7) : $urandom_range(NW - 1);
    if (kind == 3 && i > 1 && $urandom_range(1) == 0) w = 0;
    wr(kind, ($urandom_range(5) == 0) ? $urandom_range(7) : $urandom_range(E - 1), i, w,
       $urandom & $urandom & $urandom);
  endtask

  task automatic mixed();
    for (int k = 0; k < NRAND; k++) begin
      case (k % 4)
        0: begin gaps = 0;  stalls = 0;  end
        1: begin gaps = 30; stalls = 0;  end
        2: begin gaps = 0;  stalls = 30; end
        default: begin gaps = 30; stalls = 20; end
      endcase
      random_automaton();
      fork
        records(20, (k % 5 == 0) ? 60 : 12);
        repeat (12) begin
          repeat ($urandom_range(25)) @(negedge ck);
          any_write();
        end
      join
      drain();
    end
    gaps = 0; stalls = 0;
  endtask

  // One-clock reset k clocks after the first byte of a record with bytes and a write waiting in the reset clock.
  // The next record starts at once.
  task automatic resets();
    for (int k = 0; k < 160; k++) begin
      if (k % 40 == 0) begin gaps = 0; stalls = 0; random_automaton(); drain(); end
      stalls = (k >= 80) ? 40 : 0;
      in_valid = 1'b1;
      for (int i = 0; i <= k % 40; i++) begin
        in_data = 8'($urandom_range(7));
        in_last = (k < 40) ? 1'b0 : ($urandom_range(5) == 0);
        cfg_valid = (k >= 120) && ($urandom_range(3) == 0);
        cfg_addr = {2'($urandom_range(3)), 3'd0, 8'($urandom_range(3)), 3'd0}; cfg_data = $urandom & $urandom;
        @(negedge ck);
      end
      rst = 1'b1;
      in_data = 8'($urandom_range(7)); in_last = k[0];
      cfg_valid = k[1]; cfg_addr = {2'd1, 14'(k * 8 % (8 * P))}; cfg_data = $urandom;
      @(negedge ck);
      rst = 1'b0;
      cfg_valid = 1'b0; in_valid = 1'b0;
      if (rsp_valid) bad("beat after reset");
      checks++;
      stalls = 0;
      records(3, 8);
    end
    drain();
  endtask

  // One record of more than 2^16 bytes with matches all along: the offset wraps, or carries beyond 16 bits. Most bytes
  // are in no class, which keeps the model fast.
  task automatic long_record();
    localparam int LEN = (OW < 9) ? 1500 : 66500;
    fill(0, 254, 0); fill(2, 0, 1); fill(3, 0, 2); fill(3, 2, 0); fill(3, 3, 0);
    for (int i = 0; i < LEN; i++)
      send((i % 512 < 12 || i > LEN - 1100) ? 8'($urandom_range(7)) : 8'd254, i == LEN - 1);
    drain();
  endtask

  // A write that waits at the end of a record while its last beats are held up. Each write would change the last beat if
  // it were taken before that beat has left the stage which uses the set. Idle clocks before the last byte put it alone
  // into each stage behind a waiting beat.
  task automatic write_behind_stall();
    for (int i = 0; i < P; i++) fill(1, i, 0);
    for (int i = 0; i < 4; i++) fill(3, i, 0);
    fill(0, 1, 1);
    for (int g = 0; g < E; g++) begin
      for (int r = 0; r < R; r++) for (int w = 0; w < NW; w++) wr(2, g, r, w, (w == 0) ? '1 : '0);
      wr(3, g, 0, 0, '1);
    end
    for (int set = 0; set < 3; set++)
      for (int from = 2; from < 8; from++)
        for (int k = 0; k < 16; k++) begin
          drain();
          fork
            begin
              send(8'd1, 1'b0); send(8'd1, 1'b0);
              repeat (k / 4) @(negedge ck);
              send(8'd1, 1'b1);
              case (set)
                0: wr(3, 0, 2, 0, '1);
                1: wr(2, 0, 0, 0, '0);
                default: wr(3, 0, 0, 0, '0);
              endcase
              send(8'd1, 1'b0); send(8'd1, 1'b1);
              case (set)
                0: wr(3, 0, 2, 0, '0);
                1: wr(2, 0, 0, 0, '1);
                default: wr(3, 0, 0, 0, '1);
              endcase
            end
            begin
              repeat (from) @(negedge ck);
              hold = 1 + k % 4;
            end
          join
        end
    drain();
  endtask

  task automatic from_file();
    int fd, n, kind, items;
    logic ended;
    logic [31:0] a;
    logic [32:0] b;
    fd = $fopen("rules.hex", "r");
    if (fd == 0) begin bad("rules.hex not found"); $display("FAIL: rules.hex not found"); $finish; end
    in_file = 1'b1;
    items = 0; ended = 1'b0;
    n = $fscanf(fd, "%h %h %h", kind, a, b);
    while (n == 3 && !ended) begin
      case (kind)
        0: begin ended = 1'b1; if (a != items) bad("items of the file missing"); end
        1: wr(int'(a[15:14]), int'(a[13:11]), int'(a[10:3]), int'(a[2:0]), b[31:0]);
        2: send(b[7:0], a[0]);
        3: fq.push_back({OW'(a), b[N-1:0], b[16 +: N], b[32]});
        default: bad("unknown item in the file");
      endcase
      items++;
      n = $fscanf(fd, "%h %h %h", kind, a, b);
    end
    $fclose(fd);
    if (!ended) bad("file has no end");
    drain();
    in_file = 1'b0;
    if (fq.size() != 0 || gq.size() != 0 || n_file < 2000) bad($sformatf("%0d beats of the file left, %0d compared", fq.size(), n_file));
  endtask

  initial begin
    done = 0; errs = 0; checks = 0;
    repeat (3) @(negedge ck);
    rst = 1'b0;
    if (FILE) from_file();
    $display("E=%0d P=%0d file done, %0d beats", E, P, n_file);
    if (BITS) all_bits();
    $display("E=%0d P=%0d single bits done, %0d beats", E, P, n_beat);
    $fflush;
    mixed();
    resets();
    random_automaton();
    if (BITS) long_record();
    write_behind_stall();
    $display("E=%0d P=%0d R=%0d OW=%0d: %0d checks, %0d errors; bytes %0d beats %0d (several rules %0d) writes %0d (ignored %0d)",
             E, P, R, OW, checks, errs, n_byte, n_beat, n_multi, n_cfg, n_ign);
    $display("E=%0d P=%0d: stalls %0d, record held by a write %0d, once %0d, end_only %0d, wraps %0d, resets with work inside %0d",
             E, P, n_stall, n_wait, n_held, n_end, n_wrap, n_rst_busy);
    if (n_stall == 0 || n_wait == 0 || n_held == 0 || n_end == 0 || n_ign == 0 || n_multi == 0 || n_rst_busy < 100 ||
        (OW < 17 && n_wrap < 20)) bad("case never reached");
    done = 1;
  end
endmodule

module tb_regex_nfa #(parameter bit EXTENDED = 0);
  logic clk = 1'b0;
  always #5 clk = ~clk;
  localparam int T = EXTENDED ? 5 : 2;
  logic [T-1:0] done;
  int errs [T];
  int checks [T];
  rx_test #(.FILE(1), .NRAND(EXTENDED ? 60 : 8)) t0 (.clk(clk), .done(done[0]), .errs(errs[0]), .checks(checks[0]));
  rx_test #(.E(1), .P(32), .R(4), .OW(8), .NRAND(EXTENDED ? 200 : 20)) t1 (.clk(clk), .done(done[1]), .errs(errs[1]), .checks(checks[1]));
  if (EXTENDED) begin : g_ext
    rx_test #(.E(3), .P(96), .R(5), .OW(16), .NRAND(20)) t2 (.clk(clk), .done(done[2]), .errs(errs[2]), .checks(checks[2]));
    rx_test #(.E(8), .P(32), .R(1), .NRAND(40)) t3 (.clk(clk), .done(done[3]), .errs(errs[3]), .checks(checks[3]));
    rx_test #(.E(1), .P(256), .R(32), .NRAND(4), .BITS(0)) t4 (.clk(clk), .done(done[4]), .errs(errs[4]), .checks(checks[4]));
  end
  initial begin
    int e, c;
    wait (&done);
    e = 0; c = 0;
    for (int i = 0; i < T; i++) begin e += errs[i]; c += checks[i]; end
    if (e == 0) $display("PASS: %0d checks", c);
    else $display("FAIL: %0d errors", e);
    $finish;
  end
endmodule
