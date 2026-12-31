// Self-checking testbench for random_forest.
//  - The forest is kept a second time in plain arrays and walked in software when a sample is complete.
//    Class, sum and margin of every sample are compared in order, and the number of results is checked.
//  - Small instances: the whole forest of 64 trees is written through the port, that of 128 trees is preset and then
//    changed through the port. Features and thresholds from narrow ranges (many equal values, many missing ones) and
//    from the full range, gaps, stalls, writes of all four kinds between samples under load, every setting of the last
//    class, ties, largest sums, clocks per sample and latency, one-clock resets at every offset of a loaded pipeline,
//    writes offered during a reset.
//  - Default size (1024 trees): the forest is preset in the RAMs and in the model, then changed through
//    the port in every cluster. Largest size (2048 trees): output blocked until the input stops.
`timescale 1ns/1ns

module rf_harness #(parameter int CLUSTERS = 2) ();
  localparam int KW = $clog2(CLUSTERS), NT = 32*CLUSTERS, SW = KW + 13;
  logic clk = 0, run = 0, rst = 0;
  always #5 if (run) clk = ~clk;
  logic                 in_valid = 0, in_ready, cfg_valid = 0, cfg_ready, out_valid, out_ready = 1;
  logic [63:0]          in_data = 0;
  logic [1:0]           cfg_sel = 0;
  logic [KW+4:0]        cfg_tree = 0;
  logic [10:0]          cfg_addr = 0;
  logic [15:0]          cfg_data = 0;
  logic [2:0]           out_class;
  logic signed [SW-1:0] out_sum;
  logic [SW-1:0]        out_margin;
  random_forest #(.CLUSTERS(CLUSTERS)) dut (.*);

  integer errors = 0, seed = 5, stall = 0, gap = 0;
  task fail(input [8*32-1:0] what, input integer got, input integer exp);
    begin
      errors = errors + 1;
      if (errors <= 20) $display("ERROR %m %0t: %0s got %0d expected %0d", $time, what, got, exp);
      if (errors == 100) begin $display("FAIL too many errors"); $finish; end
    end
  endtask
  function automatic integer rnd(input integer n);
    rnd = $unsigned($random(seed)) % n;
  endfunction

  // ---------------------------------------------------------------- model
  logic [15:0]       mnode [0:NT*256-1];
  logic signed [7:0] mleaf [0:NT*2048-1];
  logic              men   [0:NT-1];
  integer            mlast = 7;
  logic [7:0]        x [0:63];                   // sample being received
  integer            nb = 0;                     // beats of it so far
  integer            e_cls [0:1023], e_sum [0:1023], e_mar [0:1023], ew = 0, er = 0;
  integer            n_smp = 0, n_cfg = 0, n_miss = 0, n_eq = 0, n_same = 0, n_tie = 0, n_rst = 0, n_hold = 0, n_first [0:7];
  integer            smin = 0, smax = 0, mmax = 0;
  task classify;
    integer            sum [0:7];
    integer            n, b, b2, two, r;
    logic [15:0]       w;
    logic [7:0]        v;
    begin
      for (int c = 0; c < 8; c++) sum[c] = 0;
      for (int t = 0; t < NT; t++) if (men[t]) begin
        n = 1;
        while (n < 256) begin
          w = mnode[t*256 + n]; v = x[w[13:8]];
          if (v == 255) begin r = w[14]; n_miss = n_miss + 1; end
          else if (w[15]) begin r = (v == w[7:0]); n_eq = n_eq + r; end
          else begin r = (v > w[7:0]); if (v == w[7:0]) n_same = n_same + 1; end
          n = 2*n + r;
        end
        for (int c = 0; c < 8; c++) sum[c] = sum[c] + mleaf[t*2048 + (n - 256)*8 + c];
      end
      b = 0;
      for (int c = 1; c <= mlast; c++) if (sum[c] > sum[b]) b = c;
      two = 0; b2 = 0;
      for (int c = 0; c <= mlast; c++) if (c != b && (two == 0 || sum[c] > b2)) begin b2 = sum[c]; two = 1; end
      if (two == 0) b2 = sum[b];
      if (two == 1 && b2 == sum[b]) n_tie = n_tie + 1;
      n_first[b] = n_first[b] + 1;
      if (sum[b] < smin) smin = sum[b];
      if (sum[b] > smax) smax = sum[b];
      if (sum[b] - b2 > mmax) mmax = sum[b] - b2;
      e_cls[ew % 1024] = b; e_sum[ew % 1024] = sum[b]; e_mar[ew % 1024] = sum[b] - b2; ew = ew + 1;
    end
  endtask

  // ---------------------------------------------------------------- monitor
  integer         now = 0, t_in = 0, t_beat = 0, minlat = 1000000, maxlat = 0, idle = 0, quiet = 0, n_gap8 = 0, t_out = 0;
  integer         t_first [0:1023], bw = 0;
  logic           held = 0, seen = 0;
  logic [2*SW+2:0] was;
  always @(posedge clk) begin
    now <= now + 1;
    out_ready <= (stall == 100) ? 1'b0 : rnd(100) >= stall;
    if (rst) begin
      for (int t = 0; t < NT; t++) men[t] = 0;
      mlast = 7; nb = 0; ew = 0; er = 0; bw = 0; held <= 0; seen <= 1; quiet = 0;
    end else if (seen) begin
      if (in_ready === 1'bx || cfg_ready === 1'bx || out_valid === 1'bx) fail("unknown handshake", 0, 0);
      if (nb != 0 && in_ready !== 1'b1) fail("in_ready low inside a sample", nb, 0);
      if (nb == 0 && cfg_valid && in_ready !== 1'b0) fail("sample accepted before a write", 1, 0);
      if (held && (out_valid !== 1'b1 || {out_class, out_sum, out_margin} !== was)) fail("stalled result changed", out_class, 0);
      held <= out_valid && !out_ready;
      was  <= {out_class, out_sum, out_margin};
      if (cfg_valid && nb == 0 && er == ew) begin
        quiet = quiet + 1;                       // nothing under way: the write must be taken
        if (quiet > 2 && !cfg_ready) fail("cfg_ready stays low", quiet, 0);
      end else quiet = 0;
      if (cfg_valid && !cfg_ready) n_hold = n_hold + 1;
      if (cfg_valid && cfg_ready) begin
        n_cfg = n_cfg + 1;
        if (nb != 0) fail("write inside a sample", nb, 0);
        case (cfg_sel)
          2'd0:    mnode[cfg_tree*256 + cfg_addr[7:0]] = cfg_data;
          2'd1:    mleaf[cfg_tree*2048 + cfg_addr] = cfg_data[7:0];
          2'd2:    men[cfg_tree] = cfg_data[0];
          default: mlast = cfg_data[2:0];
        endcase
      end
      if (out_valid && out_ready) begin
        if (er == ew) fail("result not expected", out_class, 0);
        else begin
          if (out_class !== 3'(e_cls[er % 1024])) fail("class", out_class, e_cls[er % 1024]);
          if (out_sum !== SW'(e_sum[er % 1024])) fail("sum", out_sum, e_sum[er % 1024]);
          if (out_margin !== SW'(e_mar[er % 1024])) fail("margin", out_margin, e_mar[er % 1024]);
          if (now - t_first[er % 1024] < minlat) minlat = now - t_first[er % 1024];
          if (now - t_first[er % 1024] > maxlat) maxlat = now - t_first[er % 1024];
          if (now - t_out == 8) n_gap8 = n_gap8 + 1;
          t_out = now;
          er = er + 1;
        end
      end
      if (in_valid && in_ready) begin
        if (nb == 0) begin t_first[bw % 1024] = now; bw = bw + 1; end
        for (int i = 0; i < 8; i++) x[8*nb + i] = in_data[8*i +: 8];
        nb = nb + 1;
        if (nb == 8) begin nb = 0; n_smp = n_smp + 1; classify; end
      end
    end
  end

  // ---------------------------------------------------------------- drivers
  integer waits;
  integer tail = 150, dstep = 1;                 // clocks watched after the last result; stride of the reset offsets
  task write(input integer sel, tree, addr, data);
    begin
      cfg_valid <= 1; cfg_sel <= 2'(sel); cfg_tree <= (KW+5)'(tree); cfg_addr <= 11'(addr); cfg_data <= 16'(data);
      @(posedge clk); waits = 0;
      while (!cfg_ready) begin
        waits = waits + 1; if (waits > 5000) begin fail("write not taken", sel, 0); $display("FAIL"); $finish; end
        @(posedge clk);
      end
      cfg_valid <= 0;
    end
  endtask
  integer mode = 0;                              // feature values: 0 narrow, 1 full range, 2 mostly missing
  function automatic [7:0] value(input integer m);
    case (m)
      0:       value = (rnd(10) == 0) ? 8'hFF : 8'(rnd(6));
      1:       value = 8'(rnd(256));
      default: value = (rnd(3) != 0) ? 8'hFF : 8'(250 + rnd(5));
    endcase
  endfunction
  task beat8;
    logic [63:0] d;
    begin
      if (gap > 0 && rnd(100) < gap) repeat (1 + rnd(12)) @(posedge clk);
      for (int i = 0; i < 8; i++) d[8*i +: 8] = value(mode);
      in_valid <= 1; in_data <= d;
      @(posedge clk); waits = 0;
      while (!in_ready) begin
        waits = waits + 1; if (waits > 5000) begin fail("in_ready stays low", 0, 1); $display("FAIL"); $finish; end
        @(posedge clk);
      end
      in_valid <= 0;
    end
  endtask
  task samples(input integer n);
    repeat (8*n) beat8;
  endtask
  task drain;
    begin
      stall = 0; waits = 0;
      while (er != ew && waits < 2000) begin @(posedge clk); waits = waits + 1; end
      repeat (tail) @(posedge clk);
      if (er != ew) fail("results missing", er, ew);
      if (out_valid !== 1'b0) fail("result left", 1, 0);
    end
  endtask
  task reset;
    begin
      rst <= 1; in_valid <= 0; cfg_valid <= 0;
      @(posedge clk);
      rst <= 0; n_rst = n_rst + 1;
    end
  endtask
  // thresholds from the same ranges as the features
  function automatic [15:0] rnode(input integer m);
    rnode = {1'(rnd(4) == 0), 1'(rnd(2)), 6'(rnd(64)), (m == 1) ? 8'(rnd(256)) : (m == 0) ? 8'(rnd(6)) : 8'(250 + rnd(6))};
  endfunction
  task load(input integer t);                    // a whole tree through the port
    begin
      for (int n = 1; n < 256; n++) write(0, t, n, rnode(rnd(3)));
      for (int a = 0; a < 2048; a++) write(1, t, a, rnd(256));
      write(2, t, 0, 1);
    end
  endtask
  task left_only(input integer t);               // nodes of the leftmost path never go right
    for (int n = 1; n < 256; n = 2*n) write(0, t, n, {2'b00, 6'(rnd(64)), 8'hFF});
  endtask

  // Writes of all kinds while samples are under way
  task mixed(input integer rounds);
    integer k;
    begin
      for (int r = 0; r < rounds; r++) begin
        mode = rnd(3); gap = (r % 3 == 0) ? 20 : 0; stall = (r % 4 == 1) ? 60 : 0;
        fork
          samples(1 + rnd(20));
          begin
            repeat (rnd(120)) @(posedge clk);
            k = 1 + rnd(6);
            for (int i = 0; i < k; i++)
              case (rnd(5))
                0, 1:    write(0, rnd(NT), 1 + rnd(7), rnode(rnd(3)));       // near the root: many samples see it
                2:       write(1, rnd(NT), rnd(2048), rnd(256));
                3:       write(2, rnd(NT), 0, rnd(4) != 0);
                default: write(3, rnd(NT), rnd(2048), rnd(8) + 8*rnd(100));
              endcase
          end
        join
      end
      gap = 0;
      drain;
    end
  endtask

  // Largest sums of both signs and the largest margin; ties
  integer pk = -1;                               // kind of preset: -1 random, 0..3 all left with constant leaves
  function automatic integer big(input integer k, c);
    big = (k == 0) ? 127 : (k == 1) ? -128 : (c == ((k == 2) ? 5 : 0)) ? 127 : -128;
  endfunction
  task extremes(input integer by_port);
    integer t;
    begin
      for (int t = 0; t < NT; t++) begin
        if (by_port) left_only(t);
        write(2, t, 0, 1);
      end
      mode = 0;
      for (int k = 0; k < 4; k++) begin
        write(3, 0, 0, 7);
        if (by_port) begin for (int t = 0; t < NT; t++) for (int c = 0; c < 8; c++) write(1, t, c, big(k, c)); end
        else begin drain; pk = k; -> preset; #1; @(posedge clk); end
        // 255 with MR = 0 goes left as well
        samples(3);
        write(3, 0, 0, 0); samples(1);
      end
      drain;
      if (smax != 127*NT || smin != -128*NT || mmax != 255*NT) fail("largest sums", smax, 127*NT);
      write(3, 0, 0, 7);
      for (int g = 0; g < CLUSTERS; g++) begin   // one weight changed in each cluster
        t = 32*g + rnd(32); write(1, t, 0, -100 + rnd(200)); samples(1);
      end
      for (int t = 1; t < NT; t++) write(2, t, 0, 0);     // one tree with small weights: many ties
      for (int i = 0; i < (by_port ? 120 : 16); i++) begin
        write(3, 0, 0, i % 8);
        for (int c = 0; c < 8; c++) write(1, 0, c, rnd(3) - 1);
        samples(1);
      end
      write(2, 0, 0, 0); write(3, 0, 0, 7); samples(2);   // no tree at all
      drain;
    end
  endtask

  // Speed: samples without a gap
  task speed(input integer n);
    integer t0, g0;
    begin
      drain; mode = 1; stall = 0; gap = 0;
      minlat = 1000000; maxlat = 0; g0 = n_gap8;
      samples(n); drain;
      if (n_gap8 - g0 != n - 1) fail("results 8 clocks apart", n_gap8 - g0, n - 1);
      if (minlat < 65 + CLUSTERS || maxlat > 72 + CLUSTERS) fail("latency", minlat, maxlat);
      // single samples at all distances: every waiting time for the start occurs
      minlat = 1000000; maxlat = 0;
      for (int i = 0; i < 16; i++) begin samples(1); repeat (110 + i) @(posedge clk); end
      if (minlat != 65 + CLUSTERS) fail("shortest latency", minlat, 65 + CLUSTERS);
      if (maxlat != 72 + CLUSTERS) fail("longest latency", maxlat, 72 + CLUSTERS);
      pile(60);
    end
  endtask

  // The output blocked: samples pile up until the input stops, none is lost
  task pile(input integer n);
    begin
      drain; mode = 1; stall = 100;
      fork
        samples(n);
        begin
          repeat (1000) @(posedge clk);
          if (in_ready !== 1'b0) fail("input not stopped", 1, 0);
          if (cfg_ready !== 1'b0) fail("cfg_ready with samples inside", 1, 0);
          stall = 0;
        end
      join
      drain;
    end
  endtask

  // Reset d clocks after the start of a stream; a write is waiting in every third case. Then the enables are
  // set again from the first clock on, and samples follow at once.
  task resets(input integer dmax, input integer on);
    begin
      for (int d = 0; d < dmax; d += dstep) begin
        mode = d % 3; stall = (d % 5 == 4) ? 100 : 0;
        fork : work
          samples(60);
          begin                                  // begins 20 clocks before the reset, so that samples are inside
            repeat ((d % 3 == 1 && d > 20) ? d - 20 : 2000) @(posedge clk);
            write(2, NT - 1 - d % NT, 0, 1);
            repeat (2000) @(posedge clk);
          end
          repeat (d) @(posedge clk);
        join_any
        disable work;
        reset;
        stall = 0;
        if (d % 2 == 0) for (int i = 0; i < on; i++) write(2, (d + 7*i) % NT, 0, 1);
        samples(3);                              // odd d: all trees are off
        for (int i = 0; i < on; i++) write(2, (d + 7*i + 1) % NT, 0, 1);
        samples(2);
        drain;
      end
      // an enable accepted shortly before the reset does not survive it, wherever the tree is
      for (int d = 0; d < 12; d++) begin
        write(2, (d % 2 == 0) ? NT - 1 - d : d, 0, 1);
        repeat (d / 2) @(posedge clk);
        reset; samples(1); drain;
      end
    end
  endtask

  // A write or a beat offered in the clock of the reset is not taken. The tree goes left everywhere and has
  // one weight; each kind of write would change the result.
  task offered;
    integer t;
    begin
      for (int k = 0; k < 10; k++) begin
        t = (k * 13) % NT;
        left_only(t); write(0, t, 1, {2'b00, 6'd9, 8'hFF});
        for (int c = 0; c < 8; c++) write(1, t, c, (c == 5) ? 50 : 0);
        for (int c = 0; c < 8; c++) write(1, t, 128*8 + c, (c == 2) ? 60 : 0);   // where a wrong root leads
        for (int n = 3; n < 256; n = 2*n) write(0, t, n, 16'h00FF);
        write(3, 0, 0, k % 5);                   // below the answer 5 after the reset, which restores 7
        drain;
        rst <= 1;
        case (k % 5)
          0:       begin cfg_valid <= 1; cfg_sel <= 0; cfg_addr <= 1; cfg_data <= {2'b01, 6'd9, 8'd0}; end
          1:       begin cfg_valid <= 1; cfg_sel <= 1; cfg_addr <= 5; cfg_data <= 16'd77; end
          2:       begin cfg_valid <= 1; cfg_sel <= 2; cfg_addr <= 0; cfg_data <= 16'd1; end
          3:       begin cfg_valid <= 1; cfg_sel <= 3; cfg_addr <= 0; cfg_data <= 16'd2; end
          default: begin in_valid <= 1; in_data <= 64'd1; end
        endcase
        cfg_tree <= (KW+5)'(t);
        @(posedge clk);
        rst <= 0; cfg_valid <= 0; in_valid <= 0; n_rst = n_rst + 1;
        mode = 1;
        samples(1);
        write(2, t, 0, 1); samples(4);
        drain;
      end
    end
  endtask

  // ---------------------------------------------------------------- preset of the RAMs and the model
  event preset;
  logic pen = 0;                                 // the preset also enables every tree
  logic [15:0] vn;
  for (genvar g = 0; g < CLUSTERS; g++) begin : g_p
    for (genvar t = 0; t < 32; t++) begin : g_q
      integer s2;
      always @(preset) begin
        s2 = 1000*g + t;
        for (int n = 0; n < 256; n++) begin
          mnode[(32*g + t)*256 + n] = (pk >= 0) ? 16'h00FF : {2'($random(s2)), 6'($random(s2)), 8'($unsigned($random(s2)) % ((t % 2 == 1) ? 6 : 256))};
          dut.g_cl[g].u.g_t[t].u.node[n] = mnode[(32*g + t)*256 + n];
        end
        for (int a = 0; a < 2048; a++) begin
          mleaf[(32*g + t)*2048 + a] = (pk >= 0) ? 8'(big(pk, a % 8)) : 8'($random(s2));
          dut.g_cl[g].u.g_t[t].u.leaf[a] = mleaf[(32*g + t)*2048 + a];
        end
        if (pen) begin men[32*g + t] = 1; dut.g_cl[g].u.g_t[t].u.en = 1'b1; end
      end
    end
  end

  // With a short tail the wait must begin after the monitor has booked the last sample
  task settle;
    begin @(posedge clk); drain; end
  endtask

  // The larger sizes in few clocks. all = 1: every tree is enabled by the preset; all = 0: only the trees written
  // here. In every gs-th cluster a changed root and an enable, then n samples in a row with latency and spacing.
  // With all = 1 also the largest sums of both signs with the last class written between samples, a leaf changed in
  // every cluster, and a reset with a sample inside.
  task big_size(input integer gs, n, all);
    integer g0, t;
    begin
      if (all != 0) repeat (CLUSTERS + 2) @(posedge clk);          // the reset has passed the last cluster
      tail = 8; pen = (all != 0); pk = -1; -> preset; #1; @(posedge clk);
      write(3, 0, 0, 7);
      for (int g = 0; g < CLUSTERS; g += gs) begin
        t = 32*g + rnd(32); write(0, t, 1, rnode(1)); write(2, (all != 0) ? 32*g + rnd(32) : t, 0, all == 0);
      end
      mode = 1; g0 = n_gap8; minlat = 1000000; maxlat = 0; samples(n); settle;
      if (n_gap8 - g0 != n - 1) fail("results 8 clocks apart", n_gap8 - g0, n - 1);
      if (minlat < 65 + CLUSTERS || maxlat > 72 + CLUSTERS) fail("latency", minlat, maxlat);
      if (all != 0) begin
        smin = 0; smax = 0; mmax = 0; n_tie = 0; n_hold = 0;
        pk = 2; -> preset; #1; @(posedge clk);   // class 5 has 127 in every leaf, the others -128
        fork
          samples(3);
          begin repeat (12) @(posedge clk); write(3, 0, 0, 4); end
        join
        for (int g = 0; g < CLUSTERS; g++) write(1, 32*g + rnd(31), 5, -100 + rnd(200));
        if (smax != 127*NT || smin != -128*NT || mmax != 255*NT) fail("largest sums", smax, 127*NT);
        if (n_tie == 0 || n_hold == 0) fail("a case did not occur", 0, 1);
        write(2, NT - 1, 0, 0); write(3, 0, 0, 7); samples(1); settle;
        write(3, 0, 0, 4); samples(1); repeat (20) @(posedge clk);
        reset;                                   // all trees off, last class 7 again
        write(2, 0, 0, 1); write(2, NT - 2, 0, 1); samples(1); settle;
      end
    end
  endtask

  task begin_run;
    begin
      for (int c = 0; c < 8; c++) n_first[c] = 0;
      run = 1; reset;
    end
  endtask
  task brief;
    begin
      repeat (5) @(posedge clk);
      run = 0;
      $display("%m: %0d trees, %0d samples, %0d writes, %0d errors", NT, n_smp, n_cfg, errors);
    end
  endtask
  task summary;
    begin
      repeat (5) @(posedge clk);
      run = 0;
      for (int c = 0; c < 8; c++) if (n_first[c] == 0) fail("class never the answer", c, 1);
      if (n_miss == 0 || n_eq == 0 || n_same == 0 || n_tie == 0 || n_hold == 0) fail("a case did not occur", 0, 1);
      $display("%m: %0d trees, %0d samples, %0d writes, %0d clocks with a waiting write, visits: %0d missing, %0d category hits, %0d at the threshold; %0d ties, sums %0d..%0d, %0d resets, %0d errors",
               NT, n_smp, n_cfg, n_hold, n_miss, n_eq, n_same, n_tie, smin, smax, n_rst, errors);
    end
  endtask
endmodule

module tb_random_forest;
  rf_harness #(.CLUSTERS(2))  u2 ();
  rf_harness #(.CLUSTERS(4))  u4 ();
  rf_harness #(.CLUSTERS(32)) u32 ();
  rf_harness #(.CLUSTERS(64)) u64 ();
  initial begin
`ifdef RANDOM_FOREST_EXTENDED
    u2.begin_run;
    for (int t = 0; t < 64; t++) u2.load(t);
    for (int m = 0; m < 3; m++) begin u2.mode = m; u2.samples(150); end
    u2.speed(100); u2.mixed(250); u2.resets(240, 6); u2.offered; u2.extremes(1); u2.summary;
    u4.begin_run; -> u4.preset; #1;
    for (int t = 0; t < 128; t++) u4.write(2, t, 0, 1);
    u4.speed(60); u4.mixed(60); u4.extremes(1); u4.summary;
    u32.begin_run; -> u32.preset; #1;
    for (int t = 0; t < 1024; t++) u32.write(2, t, 0, 1);
    u32.speed(30); u32.mixed(12); u32.extremes(0); u32.summary;
    u64.begin_run; -> u64.preset; #1;
    for (int t = 0; t < 2048; t += 31) u64.write(2, t, 0, 1);
    u64.pile(60); u64.brief;
`else
    u2.begin_run; -> u2.preset; #1;
    for (int t = 0; t < 64; t++) if (t % 9 == 0) u2.load(t); else u2.write(2, t, 0, 1);
    for (int m = 0; m < 3; m++) begin u2.mode = m; u2.samples(50); end
    u2.speed(50); u2.mixed(50); u2.dstep = 7; u2.resets(240, 2); u2.offered; u2.extremes(1); u2.summary;
    u4.begin_run; -> u4.preset; #1;
    for (int t = 0; t < 128; t++) u4.write(2, t, 0, 1);
    u4.mixed(10); u4.big_size(1, 8, 1); u4.brief;
    u32.begin_run; u32.big_size(1, 4, 1); u32.brief;
    u64.begin_run; u64.big_size(9, 2, 0); u64.brief;
`endif
    if (u2.errors + u4.errors + u32.errors + u64.errors == 0) $display("PASS");
    else $display("FAIL %0d errors", u2.errors + u4.errors + u32.errors + u64.errors);
    $finish;
  end
  initial begin
    #2000000000;
    $display("FAIL timeout");
    $finish;
  end
endmodule
