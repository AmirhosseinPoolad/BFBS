// Testbench of axi_dma. A memory with AXI timing of its own (latency, gaps, waits, late responses) serves the engine. The expected
// memory comes from copying byte by byte, one descriptor after the other; after each chain the whole memory is compared, so a byte
// written outside a target shows as well. done_count, irq and err are predicted for every clock from the answers of the memory.
//   - all 64 pairs of offsets with lengths 0 to 40, random chains with fences, overlapping copies downwards, errors on
//     data, on status words and on descriptors
//   - AXI rules: waiting signals do not change, 128-byte limit, last flags, number of open bursts, no gap in a write burst
//   - fenced descriptors that copy the status word of the descriptor before them
//   - sustained copy rate and FIFO fill/drain with writes stalled
//   - one-clock resets during a chain with errors, followed by a clean replay with the original latency
//     (sampled reset offsets by default, every offset in extended mode)
// Both modes check every byte in a transfer crossing source address 2^31 and destination address 2^30.
// Set the tb_axi_dma EXTENDED parameter to 1 for all reset positions, 400 random chains per FIFO and a 2^24-1 byte copy.
`timescale 1ns/1ps
module dma_test #(
  parameter int LF = 9,
  parameter int LB = 15,                        // memory: 2^LB bytes
  parameter int NCHAIN = 200,
  parameter bit ALL_RESETS = 0,
  parameter string NAME = ""
) (
  input  logic clk,
  output logic done,
  output int   errs,
  output int   checks
);
  localparam int MB = 1 << LB, DA = 4096;       // descriptors and their status words below DA, data above
  localparam logic [31:0] BASE = 32'hc35a_0000;
  logic        rst = 1'b1, start_valid = 1'b0, start_ready, busy, irq, irq_clr = 1'b0;
  logic [31:0] start_desc = '0, ar_addr, aw_addr;
  logic [15:0] done_count;
  logic [2:0]  err;
  logic        ar_valid, ar_ready = 1'b0, r_valid = 1'b0, r_last = 1'b0, aw_valid, aw_ready = 1'b0, w_valid, w_ready = 1'b0, w_last, b_valid = 1'b0;
  logic [3:0]  ar_len, aw_len;
  logic [63:0] r_data = '0, w_data;
  logic [1:0]  r_resp = '0, b_resp = '0;
  logic [7:0]  w_strb;
  logic        ck;
  assign ck = clk && !done;
  axi_dma #(.LF(LF)) dut (.clk(ck), .*);

  function automatic void bad(input string what);
    errs++;
    if (errs < 20) $display("ERROR %s %s t=%0t", NAME, what, $time);
  endfunction

  // ------------------------------------------------------------------------------------------------ memory
  logic [7:0] mem [MB];
  logic [7:0] want [MB];
  logic       rbad [MB/8];                      // word answers with an error
  logic       wbad [MB/8];
  localparam logic [1:0] OKAY = 2'b00, EXOKAY = 2'b01, SLVERR = 2'b10, DECERR = 2'b11;
  logic [1:0] success_resp = OKAY, read_fault = SLVERR, write_fault = DECERR;
  bit count_responses = 0;
  int read_count [4], write_count [4];
  int  start_at = 0, end_at = 0;
  int  slow = 0;                                // 0: at once, no gaps; 1: random; 2: slow reads; 3: slow writes; 4: long latency; 5: latency and
                                                // waits that repeat from the start of a chain on
  localparam int FILL = 6, FIFO_WORDS = 1 << LF;
  int fill_read_beats = 0;                      // payload beats returned while AW and W are stalled
  int  now = 0;
  typedef struct packed { logic [31:0] addr; logic [4:0] n; logic [31:0] at; } burst_t;
  logic [$bits(burst_t)-1:0] arq [$], awq [$];
  int     bq_at [$];                            // responses: earliest clock
  logic [1:0]  bq_resp [$];
  logic [31:0] bq_addr [$];
  logic [72:0] wq [$];                          // {last, strb, data}
  int  ri = 0, wi = 0, wbytes = 0, open_r = 0, open_w = 0, most_r = 0, most_w = 0;
  int  n_fetched = 0, most_ring = 0, n_room0 = 0; // descriptors read without error; most in work at once; clocks with the FIFO given away
  int  n_wait_w = 0, n_wait_aw = 0, n_wait_ar = 0, n_w_first = 0;
  // expected flags
  int  offset = 0;                              // added to done_count by hand
  int  n_desc = 0, m_done = 0;                  // descriptors of the chain that are finished
  logic [31:0] st_addr [128];
  logic        st_irq [128];
  logic        m_irq = 1'b0;
  logic [2:0]  m_err = '0;
  logic        desc_bad = 1'b0;
  function automatic int lat(input int kind);
    case (slow)
      0, FILL: lat = 0;
      1: lat = $urandom_range(12);
      2: lat = kind == 0 ? $urandom_range(60, 20) : 0;
      3: lat = kind == 1 ? $urandom_range(80, 20) : 0;
      4: lat = 100;
      default: lat = 17;
    endcase
  endfunction
  function automatic logic hold(input int kind);
    case (slow)
      FILL: hold = kind == 1 && now - start_at < FIFO_WORDS + 192;
      0, 4: hold = 1'b0;
      1: hold = $urandom_range(2) == 0;
      2: hold = kind == 0 && $urandom_range(3) != 0;
      3: hold = kind == 1 && $urandom_range(3) != 0;
      default: hold = (now - start_at) % ((kind == 1) ? 4 : 3) != 0;
    endcase
  endfunction
  function automatic int at(input logic [31:0] a);
    at = int'(a - BASE);
    if (a < BASE || a >= BASE + MB) begin bad($sformatf("address %h", a)); at = 0; end
  endfunction

  // what the engine sees in this clock is driven at the falling edge
  always @(negedge ck) begin
    burst_t b;
    int     a;
    ar_ready = !hold(0); aw_ready = !hold(1); w_ready = !hold(1);
    r_valid = 1'b0; r_last = 1'b0; r_resp = '0; r_data = {$urandom, $urandom};
    if (arq.size() != 0) begin
      b = arq[0];
      if (now >= int'(b.at) && !hold(0)) begin
        a = at(b.addr) + 8 * ri;
        r_valid = 1'b1; r_last = ri == int'(b.n) - 1; r_resp = rbad[a/8] ? read_fault : success_resp;
        for (int i = 0; i < 8; i++) r_data[8*i +: 8] = mem[a+i];
      end
    end
    b_valid = 1'b0; b_resp = 2'($urandom);
    if (bq_at.size() != 0) if (now >= bq_at[0]) begin b_valid = 1'b1; b_resp = bq_resp[0]; end
    if (rst) begin r_valid = 1'b0; b_valid = 1'b0; end
  end

  logic [35:0] ar_was, aw_was;
  logic [72:0] w_was;
  logic        ar_w = 1'b0, aw_w = 1'b0, w_w = 1'b0, in_burst = 1'b0;
  int          exp_n [$];                       // beats of the write bursts, in the order of their addresses
  int          seen_n [$];
  always @(posedge ck) begin
    burst_t b;
    int     a;
    logic   e;
    logic [72:0] x;
    now++;
    if (rst) begin
      arq.delete(); awq.delete(); wq.delete(); bq_at.delete(); bq_resp.delete(); bq_addr.delete(); ri = 0; wi = 0; open_r = 0; open_w = 0;
      ar_w = 1'b0; aw_w = 1'b0; w_w = 1'b0; in_burst = 1'b0; m_done = 0; m_irq = 1'b0; m_err = '0; desc_bad = 1'b0; n_fetched = 0;
    end else begin
      if ((^{ar_valid, aw_valid, w_valid, busy, irq, start_ready}) === 1'bx) bad("unknown output");
      if (ar_w && (!ar_valid || {ar_addr, ar_len} !== ar_was)) bad("waiting read address changed");
      if (aw_w && (!aw_valid || {aw_addr, aw_len} !== aw_was)) bad("waiting write address changed");
      if (w_w && (!w_valid || {w_last, w_strb, w_data} !== w_was)) bad("waiting write data changed");
      if (in_burst && !w_valid) bad("gap in a write burst");
      ar_w = ar_valid && !ar_ready; ar_was = {ar_addr, ar_len};
      aw_w = aw_valid && !aw_ready; aw_was = {aw_addr, aw_len};
      w_w = w_valid && !w_ready; w_was = {w_last, w_strb, w_data};
      if (ar_w) n_wait_ar++;
      if (aw_w) n_wait_aw++;
      if (w_w) n_wait_w++;
      if (w_valid) in_burst = !(w_ready && w_last);
      if (start_valid && start_ready) begin m_done = 0; m_err = '0; n_fetched = 0; end
      if (irq_clr) m_irq = 1'b0;
      if (count_responses) begin
        if (r_valid) read_count[r_resp]++;
        if (b_valid) write_count[b_resp]++;
      end
      // answers taken by the engine
      if (r_valid) begin
        b = arq[0];
        if (slow == FILL && !w_ready && at(b.addr) >= DA) fill_read_beats++;
        if (at(b.addr) < DA && b.addr[4:0] == '0) begin      // a status word read as data lies at 16
          if (r_resp[1]) desc_bad = 1'b1;
          if (r_last && !desc_bad) n_fetched++;
          if (r_last && desc_bad) begin m_irq = 1'b1; m_err[2] = 1'b1; desc_bad = 1'b0; end
        end else if (r_resp[1]) m_err[0] = 1'b1;
        ri++;
        if (r_last) begin arq.delete(0); ri = 0; open_r--; end
      end
      if (b_valid) begin
        if (b_resp[1]) m_err[1] = 1'b1;
        if (at(bq_addr[0]) < DA) begin
          if (m_done >= n_desc || bq_addr[0] != st_addr[m_done]) bad("status out of order");
          else if (st_irq[m_done]) m_irq = 1'b1;
          m_done++;
          if (open_w != 1 && bq_at.size() > 1) begin
            // later data can be open, but no other status
            for (int i = 1; i < bq_addr.size(); i++) if (at(bq_addr[i]) < DA) bad("two status words open");
          end
        end
        bq_at.delete(0); bq_resp.delete(0); bq_addr.delete(0); open_w--;
      end
      // requests
      if (ar_valid && ar_ready) begin
        if (ar_addr[2:0] != '0 || int'(ar_addr[6:3]) + int'(ar_len) > 15) bad("read burst crosses 128 bytes");
        b.addr = ar_addr; b.n = 5'(ar_len) + 5'd1; b.at = now + lat(0); arq.push_back(b); open_r++;
        if (open_r > most_r) most_r = open_r;
      end
      if (aw_valid && aw_ready) begin
        if (aw_addr[2:0] != '0 || int'(aw_addr[6:3]) + int'(aw_len) > 15) bad("write burst crosses 128 bytes");
        b.addr = aw_addr; b.n = 5'(aw_len) + 5'd1; b.at = '0; awq.push_back(b); open_w++;
        if (open_w > most_w) most_w = open_w;
      end
      if (w_valid && w_ready) begin
        wq.push_back({w_last, w_strb, w_data});
        if (awq.size() == 0) n_w_first++;
      end
      while (awq.size() != 0 && wq.size() != 0) begin       // data with their address
        b = awq[0]; x = wq.pop_front(); a = at(b.addr) + 8 * wi;
        if (x[72] != (wi == int'(b.n) - 1)) bad("w_last");
        if (x[71:64] == '0) bad("beat without a byte");
        for (int i = 0; i < 8; i++) if (x[64+i]) begin mem[a+i] = x[8*i +: 8]; wbytes++; end
        wi++;
        if (wi == int'(b.n)) begin
          e = 1'b0;
          for (int i = 0; i < int'(b.n); i++) e = e | wbad[at(b.addr)/8+i];
          bq_at.push_back(now + 1 + lat(1)); bq_resp.push_back(e ? write_fault : success_resp); bq_addr.push_back(b.addr);
          awq.delete(0); wi = 0;
        end
      end
      if (n_fetched - m_done > most_ring) most_ring = n_fetched - m_done;
      if (n_fetched - m_done > 4) bad("more than four descriptors in work");
      if (dut.room == '0) n_room0++;
      if (open_r > 8 || open_w > 8) bad("too many open bursts");
    end
  end
  always @(negedge ck) begin                    // after the edge
    #1;
    if (!rst) begin
      if (done_count !== 16'(m_done + offset)) bad($sformatf("done_count %0d, expected %0d", done_count, m_done));
      if (irq !== m_irq) bad("irq");
      if (err !== m_err) bad($sformatf("err %b, expected %b", err, m_err));
      if (start_ready !== !busy) bad("start_ready");
      if (m_done < n_desc && running && !busy) bad("busy low inside a chain");
    end else if (start_ready !== 1'b0) bad("start_ready during reset");
  end
  logic running = 1'b0;

  // ------------------------------------------------------------------------------------------------ chains
  int   src [128], dst [128], len [128];
  logic fence [128], irqb [128], fbad [128];
  int   place [128];                            // descriptor number k is at place[k] * 32
  int   n_fence = 0, n_over = 0, n_rerr = 0, n_werr = 0, n_derr = 0, n_zero = 0, n_run = 0, n_kept = 0, n_stat = 0, late = 0;

  function automatic logic meet(input int a, input int na, input int b, input int nb);
    meet = na > 0 && nb > 0 && a < b + nb && b < a + na;
  endfunction
  task automatic word(input int a, input logic [63:0] d);
    for (int i = 0; i < 8; i++) begin mem[a+i] = d[8*i +: 8]; want[a+i] = d[8*i +: 8]; end
  endtask
  // descriptors into the memory, expected results by copying; stop: number of the descriptor that cannot be read, or n
  task automatic prepare(input int n, input int stop);
    int   total;
    logic re, we;
    logic [63:0] s;
    logic [7:0]  t;
    n_desc = stop;
    for (int k = 0; k < n; k++) begin
      word(32 * place[k], {irqb[k], fence[k], k == n - 1, 5'($urandom), 24'(len[k]), BASE + 32'(32 * place[(k == n - 1) ? k : k + 1]) + 32'($urandom_range(31))});
      word(32 * place[k] + 8, {BASE + 32'(dst[k]), BASE + 32'(src[k])});
      word(32 * place[k] + 16, {$urandom, $urandom});
      word(32 * place[k] + 24, {$urandom, $urandom});
      st_addr[k] = BASE + 32'(32 * place[k] + 16); st_irq[k] = irqb[k];
    end
    for (int k = 0; k < stop; k++) begin
      re = 1'b0; we = 1'b0;
      if (len[k] > 0) begin
        for (int w = src[k] / 8; w <= (src[k] + len[k] - 1) / 8; w++) re = re | rbad[w];
        for (int w = dst[k] / 8; w <= (dst[k] + len[k] - 1) / 8; w++) we = we | wbad[w];
      end else n_zero++;
      for (int i = 0; i < len[k]; i++) want[dst[k]+i] = want[src[k]+i];
      s = {30'd0, we, re, 8'd1, 24'(len[k])};
      for (int i = 0; i < 8; i++) want[32*place[k]+16+i] = s[8*i +: 8];
      if (re) n_rerr++;
      if (we) n_werr++;
    end
    if (stop < n) n_derr++;
  endtask
  task automatic go(input int again = 6);       // again: clocks for which the start is still offered
    wbytes = 0; most_r = 0; most_w = 0;
    start_valid = 1'b1; start_desc = BASE + 32'(32 * place[0]) + 32'($urandom_range(31));
    @(posedge ck); start_at = now; #1; running = 1'b1;
    @(negedge ck); start_desc = $urandom;
    for (int i = 0; i < again && busy; i++) @(negedge ck);     // a start inside a chain is not taken
    start_valid = 1'b0;
  endtask
  task automatic finish_chain(input logic stopped);
    int k, bytes;
    k = 0;
    while ((busy || k == 0) && k < 400000) begin @(negedge ck); k++; end
    end_at = now; running = 1'b0;
    if (busy) $fatal(1, "FAIL: chain does not end");
    checks++;
    if (m_done != n_desc || m_err[2] != stopped) bad($sformatf("%0d descriptors done, expected %0d", m_done, n_desc));
    if (arq.size() != 0 || awq.size() != 0 || wq.size() != 0 || bq_at.size() != 0) bad("bursts open at the end");
    bytes = 8 * n_desc;
    for (int i = 0; i < n_desc; i++) bytes += len[i];
    if (wbytes != bytes) bad($sformatf("%0d bytes written, expected %0d", wbytes, bytes));
    for (int i = 0; i < MB; i++) if (mem[i] !== want[i]) begin bad($sformatf("byte %0d: %h, expected %h", i, mem[i], want[i])); mem[i] = want[i]; end
    n_run++;
  endtask
  task automatic places(input int n);           // descriptors in any order in their area
    int j, t;
    for (int k = 0; k < 128; k++) place[k] = k;
    for (int k = 0; k < n; k++) begin j = $urandom_range(127, k); t = place[k]; place[k] = place[j]; place[j] = t; end
  endtask
  task automatic no_errors();
    for (int i = 0; i < MB / 8; i++) begin rbad[i] = 1'b0; wbad[i] = 1'b0; end
  endtask
  // ranges written since the last fence decide whether the next descriptor needs one
  task automatic random_chain(input int n, input int most, input int errors);
    int   since, p, stop;
    logic hit;
    since = 0; stop = n;
    places(n); no_errors();
    if (errors) for (int i = DA / 8; i < MB / 8; i++) begin rbad[i] = $urandom_range(400) == 0; wbad[i] = $urandom_range(400) == 0; end
    for (int k = 0; k < n; k++) begin
      p = $urandom_range(19);
      len[k] = (p == 0) ? 0 : (p < 8) ? $urandom_range(20, 1) : (p < 16) ? $urandom_range((most > 300) ? 300 : most, 1) : $urandom_range(most, 1);
      hit = 1'b1;
      while (hit) begin
        src[k] = $urandom_range(MB - len[k] - 1, DA); dst[k] = $urandom_range(MB - len[k] - 1, DA);
        if (k > 0 && $urandom_range(3) == 0) src[k] = dst[k-1];                    // reads what was just written
        if ($urandom_range(5) == 0 && len[k] > 8) dst[k] = src[k] - $urandom_range(len[k] - 1);   // moves down a little
        hit = src[k] + len[k] > MB || dst[k] < DA || (meet(src[k], len[k], dst[k], len[k]) && dst[k] > src[k]);
      end
      if (meet(src[k], len[k], dst[k], len[k])) n_over++;
      fence[k] = $urandom_range(9) == 0;
      for (int j = since; j < k; j++) if (meet(src[k], len[k], dst[j], len[j])) fence[k] = 1'b1;
      if (fence[k]) begin since = k; n_fence++; end
      irqb[k] = $urandom_range(3) == 0;
      if (errors > 1 && k == n / 2) begin
        stop = k; p = $urandom_range(1); rbad[4*place[k]+p] = 1'b1;
      end
      if (errors && $urandom_range(9) == 0) begin wbad[4*place[k]+2] = 1'b1; n_kept++; end
    end
    prepare(n, stop);
  endtask
  task automatic clear_irq();                   // at a random clock
    if (irq && $urandom_range(5) == 0) begin irq_clr = 1'b1; @(negedge ck); irq_clr = 1'b0; end
    else @(negedge ck);
  endtask

  // ------------------------------------------------------------------------------------------------ the tests
  // One word can move into the held W register. The remaining payload must
  // occupy every FIFO credit before either write channel is released.
  task automatic fill_and_drain();
    int full_before;
    full_before = n_room0;
    fill_read_beats = 0;
    slow = FILL;
    no_errors();
    places(1);
    src[0] = DA;
    dst[0] = MB / 2;
    len[0] = 8 * (FIFO_WORDS + 1);
    fence[0] = 0;
    irqb[0] = 1;
    prepare(1, 1);
    go();
    finish_chain(0);
    if (n_room0 == full_before) bad("directed transfer never used the last FIFO credit");
    if (fill_read_beats != FIFO_WORDS + 1)
      bad($sformatf("read %0d payload words before write release, expected %0d", fill_read_beats, FIFO_WORDS + 1));
    $display("%s: directed fill returned %0d payload words before write release, %0d full clocks",
             NAME, fill_read_beats, n_room0 - full_before);
  endtask

  task automatic offsets();
    int k, p;
    no_errors(); k = 0; p = 0;
    places(32);
    for (int l = 0; l <= 40; l++) for (int o = 0; o < 64; o++) begin
      src[k] = DA + 64 * k + o % 8; dst[k] = DA + 8192 + 64 * k + o / 8; len[k] = l; fence[k] = 1'b0; irqb[k] = 1'b0;
      k++;
      if (k == 32) begin slow = (l == 40 || l % 5 != 0) ? 0 : 1; prepare(k, k); go(); finish_chain(1'b0); k = 0; end
    end
  endtask
  task automatic speed();                       // long transfers, a memory without waits
    int words;
    no_errors(); places(4); slow = 0;
    for (int o = 0; o < 6; o++) begin
      if (o < 4) begin                          // one descriptor
        src[0] = DA + 128 + ((o == 1) ? 5 : (o == 2) ? 2 : 0); dst[0] = DA + 12288 + ((o == 1) ? 1 : (o == 2) ? 6 : 0); len[0] = 8000; fence[0] = 1'b0; irqb[0] = 1'b1;
        if (o == 3) slow = 4;
        prepare(1, 1); go(); finish_chain(1'b0);
        words = (dst[0] % 8 + len[0] + 7) / 8;
        checks++;
        if (o < 3 && end_at - start_at > words + 40) bad($sformatf("%0d clocks for %0d words", end_at - start_at, words));
        if (o < 3) $display("%s: %0d words, source offset %0d, target offset %0d: %0d clocks from start to end", NAME, words, src[0] % 8, dst[0] % 8, end_at - start_at);
        else begin
          $display("%s: %0d words with a latency of 100: %0d clocks, up to %0d read and %0d write bursts open", NAME, words, end_at - start_at, most_r, most_w);
          if (LF >= 7 && (most_r != 8 || most_w != 8)) bad("never eight bursts open");
        end
      end else begin                            // descriptors behind each other: read ahead
        for (int k = 0; k < 4; k++) begin src[k] = DA + 1024 * k; dst[k] = DA + 12288 + 1024 * k; len[k] = 1024; fence[k] = o == 5; irqb[k] = 1'b0; end
        slow = 0;
        prepare(4, 4); go(); finish_chain(1'b0);
        $display("%s: 4 descriptors of 128 words%s: %0d clocks", NAME, (o == 5) ? " with fences" : "", end_at - start_at);
        checks++;
        if (o == 4) late = end_at - start_at;
        else if (end_at - start_at <= late) bad("a fence costs nothing");
      end
    end
  endtask
  // Every second descriptor waits at its fence and then copies the status word of the one before it.
  task automatic status_copy(input int mode);
    no_errors(); places(8); slow = mode;
    for (int k = 0; k < 8; k++) begin
      len[k] = (k % 2) ? 8 : 200 + k; fence[k] = k % 2 == 1; irqb[k] = 1'b0;
      src[k] = (k % 2) ? 32 * place[k-1] + 16 : DA + 512 * k + k;
      dst[k] = DA + 8192 + 512 * k + k / 2;
    end
    prepare(8, 8); go(); finish_chain(1'b0);
    n_stat += 4;
  endtask
  // irq_clr is high all the time, also in the clock in which a descriptor with an error (in beat 0 or 1) sets irq.
  task automatic clear_at_error(input int beat);
    slow = 0;
    random_chain(6, 100, 0);
    for (int k = 0; k < 6; k++) irqb[k] = 1'b0;
    rbad[4*place[3]+beat] = 1'b1;
    for (int i = 0; i < MB; i++) want[i] = mem[i];
    irq_clr = 1'b1;
    prepare(6, 3); go(); finish_chain(1'b1);
    irq_clr = 1'b0;
  endtask
  typedef enum {CLEAN, DESC_FIRST, DESC_LAST, DATA_READ, DATA_WRITE, STATUS_WRITE} fault_site;
  task automatic response_chain(input fault_site site, input logic [1:0] code);
    bit aborts;
    logic [2:0] flags;
    int errors_before;
    errors_before = errs;
    aborts = site == DESC_FIRST || site == DESC_LAST;
    flags = {aborts, site == DATA_WRITE || site == STATUS_WRITE, site == DATA_READ};
    slow = 5;
    no_errors();
    places(3);
    for (int k = 0; k < 3; k++) begin
      src[k] = DA + 16*k + 1; dst[k] = DA + 256 + 16*k + 2;
      len[k] = 5; fence[k] = 1'b1; irqb[k] = k == 2;
    end
    read_fault = code; write_fault = code;
    case (site)
      DESC_FIRST:   rbad[4*place[1]]   = 1'b1;
      DESC_LAST:    rbad[4*place[1]+1] = 1'b1;
      DATA_READ:    rbad[src[1]/8]     = 1'b1;
      DATA_WRITE:   wbad[dst[1]/8]     = 1'b1;
      STATUS_WRITE: wbad[4*place[1]+2] = 1'b1;
      CLEAN: ;
    endcase
    for (int i = 0; i < 4; i++) begin read_count[i] = 0; write_count[i] = 0; end
    irq_clr = 1'b1; @(negedge ck); irq_clr = 1'b0;
    if (irq !== 1'b0) bad("irq still high before response case");
    count_responses = 1;
    prepare(3, aborts ? 1 : 3); go(); finish_chain(aborts);
    count_responses = 0;
    // Each completed descriptor reads two descriptor beats and one data word, and
    // receives one data-write and one status-write response. An aborted fetch reads two beats.
    for (int i = 0; i < 4; i++) begin
      int nr, nw;
      nr = (i == success_resp) ? (aborts ? 5 : 9) : 0;
      nw = (i == success_resp) ? (aborts ? 2 : 6) : 0;
      if (aborts || site == DATA_READ) nr += int'(i == code) - int'(i == success_resp);
      if (site == DATA_WRITE || site == STATUS_WRITE) nw += int'(i == code) - int'(i == success_resp);
      if (read_count[i] != nr || write_count[i] != nw)
        bad($sformatf("response %0d counts R=%0d B=%0d expected %0d %0d", i, read_count[i], write_count[i], nr, nw));
    end
    if (done_count !== (aborts ? 16'd1 : 16'd3) || err !== flags || irq !== 1'b1 || busy !== 1'b0)
      bad($sformatf("response case termination count=%0d err=%b irq=%b busy=%b", done_count, err, irq, busy));
    checks++;
    if (errs != errors_before)
      $display("%s: response case site=%0d fault=%b success=%b errors=%0d", NAME, site, code, success_resp, errs-errors_before);
  endtask

  task automatic responses();
    response_chain(CLEAN, OKAY);
    for (int c = 2; c <= 3; c++) begin
      response_chain(DESC_FIRST, 2'(c)); response_chain(DESC_LAST, 2'(c));
      response_chain(DATA_READ, 2'(c)); response_chain(DATA_WRITE, 2'(c));
      response_chain(STATUS_WRITE, 2'(c));
    end
    $display("%s: 11 ordinary AXI response cases complete, %0d errors", NAME, errs);
    // Deliberately out of contract: this master issues no exclusives. Separately
    // check its documented bit-1 error decoding when a slave returns EXOKAY.
    success_resp = EXOKAY; response_chain(CLEAN, EXOKAY); success_resp = OKAY;
    read_fault = SLVERR; write_fault = DECERR;
    $display("%s: EXOKAY robustness case complete, %0d cumulative errors", NAME, errs);
  endtask
  int n_rst = 0, ref_clocks = 0;
  task automatic sweep(input int mode);
    logic [7:0] first [MB];
    int d;
    slow = mode; ref_clocks = 0; n_rst = 0;
    random_chain(9, 60, 0);
    len[1] = 0; len[3] = 0; irqb[2] = 1'b1; fence[3] = 1'b1; fence[5] = 1'b1;
    for (int i = 0; i < MB; i++) first[i] = $urandom;
    // The first run measures this chain's latency. The fast run samples its start,
    // middle, completion and idle clocks. The extended run resets after every clock.
    for (int sample = -1; sample < (ALL_RESETS ? ref_clocks + 6 : 8) && errs < 20; sample++) begin
      d = sample;
      if (!ALL_RESETS) begin
        case (sample)
          2: d = 7;
          3: d = ref_clocks / 4;
          4: d = ref_clocks / 2;
          5: d = ref_clocks - 2;
          6: d = ref_clocks - 1;
          7: d = ref_clocks + 1;
          default: d = sample;
        endcase
      end
      for (int i = 0; i < MB; i++) begin mem[i] = first[i]; want[i] = first[i]; end
      if (d >= 0) begin                         // errors before the reset, none after it
        for (int k = 0; k < 9; k++) if (k % 2 == 0) rbad[src[k]/8] = 1'b1; else wbad[dst[k]/8] = 1'b1;
        wbad[4*place[4]+2] = 1'b1;
        prepare(9, 9); go(0);
        repeat (d) @(negedge ck);
        running = 1'b0;
        rst = 1'b1; start_valid = d % 2; start_desc = BASE;                         // a start offered in the reset clock is lost
        @(negedge ck); rst = 1'b0; start_valid = 1'b0; n_rst++;
        if (busy || ar_valid || aw_valid || w_valid || irq || err != '0) bad("output after reset");
        no_errors();
        for (int i = 0; i < MB; i++) begin mem[i] = first[i]; want[i] = first[i]; end
      end
      prepare(9, 9); go(); finish_chain(1'b0);
      if (d < 0) ref_clocks = end_at - start_at;
      else begin checks++; if (end_at - start_at != ref_clocks) bad($sformatf("%0d clocks after a reset, before %0d", end_at - start_at, ref_clocks)); end
    end
    $display("%s: %0d resets in a chain of %0d clocks", NAME, n_rst, ref_clocks);
  endtask

  initial begin
    done = 0; errs = 0; checks = 0;
    for (int i = 0; i < MB; i++) begin mem[i] = $urandom; want[i] = mem[i]; end
    no_errors();
    @(negedge ck); @(negedge ck); rst = 1'b0;
    responses();
    offsets();
    $display("%s: offsets done, %0d chains, %0d errors", NAME, n_run, errs); $fflush;
    if (LF >= 7) speed();
    sweep(0); sweep(5);
    // the counter of descriptors at its end, and irq_clr all the time
    slow = 0; irq_clr = 1'b1;
    random_chain(12, 100, 0);
    for (int k = 0; k < 12; k++) irqb[k] = 1'b1;
    for (int i = 0; i < MB; i++) want[i] = mem[i];
    prepare(12, 12); go();
    offset = 65530 - m_done; dut.done_count = 16'd65530;
    finish_chain(1'b0);
    irq_clr = 1'b0; offset = 0;
    rst = 1'b1; @(negedge ck); rst = 1'b0;
    clear_at_error(0); clear_at_error(1);
    for (int m = 0; m < 6; m++) status_copy(m);
    $display("%s: %0d status words copied behind fences, %0d errors", NAME, n_stat, errs);
    $fflush;
    for (int c = 0; c < NCHAIN; c++) begin
      slow = c % 5;
      random_chain($urandom_range(20, 1), (c % 7 == 0) ? 5000 : 700, (c % 4 == 3) ? 2 : (c % 4 == 1) ? 1 : 0);
      go();
      if (c % 3 == 0) while (busy) clear_irq();
      finish_chain(c % 4 == 3);
      if (c % 2) begin irq_clr = 1'b1; @(negedge ck); irq_clr = 1'b0; end
    end
    fill_and_drain();
    checks++;
    if (most_ring != 4) bad("never four descriptors in work");
    if (n_room0 == 0) bad("FIFO never used to the last word");
    if (n_fence == 0 || n_over == 0 || n_rerr == 0 || n_werr == 0 || n_derr == 0 || n_zero == 0 || n_kept == 0 || n_wait_w == 0 || n_wait_aw == 0 || n_wait_ar == 0 || n_w_first == 0)
      bad("case never reached");
    $display("%s: %0d checks, %0d errors; %0d chains, %0d fences, %0d overlapping, %0d of length 0, errors: %0d read, %0d write, %0d descriptor, %0d status; W before AW %0d",
             NAME, checks, errs, n_run, n_fence, n_over, n_zero, n_rerr, n_werr, n_derr, n_kept, n_w_first);
    $fflush;
    done = 1;
  end
endmodule

// The address-derived memory permits a high-address crossing without allocating 4 GiB.
module long_test #(parameter bit EXTENDED = 0) (input logic clk, output logic done, output int errs, output int checks);
  localparam logic [31:0] SRC = EXTENDED ? 32'h7f40_0f35 : 32'h7fff_fff5;
  localparam logic [31:0] DST = EXTENDED ? 32'h3f80_0ff2 : 32'h3fff_fff2;
  localparam logic [23:0] LEN = EXTENDED ? 24'hff_ffff : 24'd4097;
  localparam int WORDS = (int'(DST[2:0]) + int'(LEN) + 7) / 8;
  logic        rst = 1'b1, start_valid = 1'b0, start_ready, busy, irq, irq_clr = 1'b0;
  logic [31:0] start_desc = 32'h0000_0400, ar_addr, aw_addr;
  logic [15:0] done_count;
  logic [2:0]  err;
  logic        ar_valid, ar_ready, r_valid = 1'b0, r_last = 1'b0, aw_valid, aw_ready, w_valid, w_ready, w_last, b_valid = 1'b0;
  logic [3:0]  ar_len, aw_len;
  logic [63:0] r_data = '0, w_data;
  logic [1:0]  r_resp = '0, b_resp = '0;
  logic [7:0]  w_strb;
  axi_dma dut (.*);
  assign ar_ready = 1'b1; assign aw_ready = 1'b1; assign w_ready = 1'b1;
  function automatic logic [7:0] f(input logic [31:0] a);
    f = a[7:0] ^ {a[8], a[15:9]} ^ a[23:16] ^ {a[27:24], a[31:28]};
  endfunction
  logic [35:0] arq [$], awq [$];
  int ri = 0, wi = 0, owed = 0, clocks = 0;
  logic [31:0] next_w = DST;
  logic status = 1'b0;
  always @(negedge clk) begin
    logic [31:0] a;
    logic [35:0] h;
    r_valid = 1'b0; b_valid = owed > 0; if (b_valid) owed--;
    if (arq.size() != 0) begin
      h = arq[0]; a = h[35:4] + 32'(8 * ri);
      r_valid = 1'b1; r_last = ri == int'(h[3:0]);
      if (a == 32'h400) r_data = {8'ha0, LEN, 32'h0};
      else if (a == 32'h408) r_data = {DST, SRC};
      else for (int i = 0; i < 8; i++) r_data[8*i +: 8] = f(a + 32'(i));
      ri++;
      if (r_last) begin ri = 0; arq.delete(0); end
    end
  end
  always @(posedge clk) begin
    logic [31:0] a;
    logic [35:0] h;
    clocks++;
    if (ar_valid) arq.push_back({ar_addr, ar_len});
    if (aw_valid) awq.push_back({aw_addr, aw_len});
    if (w_valid) begin                          // the address is never later than the data here
      if (awq.size() == 0) begin errs++; $display("ERROR long: data before their address"); end
      else begin
        h = awq[0]; a = h[35:4] + 32'(8 * wi);
        if (a == 32'h410) begin
          status = 1'b1; checks++;
          if (w_data !== {32'd0, 8'd1, LEN} || w_strb !== 8'hff || next_w !== DST + 32'(LEN)) begin errs++; $display("ERROR long: status %h, %h written up to", w_data, next_w); end
        end else begin
          checks++;
          for (int i = 0; i < 8; i++) if (w_strb[i]) begin
            if (a + 32'(i) !== next_w || w_data[8*i +: 8] !== f(next_w - DST + SRC)) begin errs++; if (errs < 10) $display("ERROR long: byte %h, expected at %h", a + 32'(i), next_w); end
            next_w = next_w + 1;
          end
        end
        wi++;
        if (w_last) begin wi = 0; awq.delete(0); owed++; end
      end
    end
  end
  initial begin
    done = 0; errs = 0; checks = 0;
    repeat (3) @(negedge clk);
    rst = 1'b0; start_valid = 1'b1; @(negedge clk); start_valid = 1'b0;
    while (!irq && clocks < WORDS + 1000) @(negedge clk);
    @(negedge clk); @(negedge clk);
    checks++;
    if (!irq || busy || !status || done_count != 16'd1 || err != '0) begin errs++; $display("ERROR long: not finished"); end
    if (clocks > (int'(LEN) + 7) / 8 + 100) begin errs++; $display("ERROR long: %0d clocks", clocks); end
    $display("long: %0d bytes in %0d clocks, %0d errors", LEN, clocks, errs); $fflush;
    done = 1;
  end
endmodule

module tb_axi_dma #(parameter bit EXTENDED = 0);
  logic clk = 1'b0;
  always #5 clk = ~clk;
  localparam int T = 3, RANDOM_CHAINS = EXTENDED ? 400 : 64;
  logic [T-1:0] done;
  int errs [T];
  int checks [T];
  dma_test #(.NCHAIN(RANDOM_CHAINS), .ALL_RESETS(EXTENDED), .NAME("512 words")) t0 (.clk(clk), .done(done[0]), .errs(errs[0]), .checks(checks[0]));
  dma_test #(.LF(5), .NCHAIN(RANDOM_CHAINS), .ALL_RESETS(EXTENDED), .NAME("32 words")) t1 (.clk(clk), .done(done[1]), .errs(errs[1]), .checks(checks[1]));
  long_test #(.EXTENDED(EXTENDED)) t2 (.clk(clk), .done(done[2]), .errs(errs[2]), .checks(checks[2]));
  initial begin
    int e, c;
    $display("axi_dma: extended=%0d, %0d random chains per FIFO", EXTENDED, RANDOM_CHAINS);
    wait (&done);
    e = 0; c = 0;
    for (int i = 0; i < T; i++) begin e += errs[i]; c += checks[i]; end
    if (e == 0) $display("PASS: %0d checks", c);
    else $fatal(1, "FAIL: %0d errors", e);
    $finish;
  end
  initial begin #60000000; $fatal(1, "FAIL: timeout"); end
endmodule
