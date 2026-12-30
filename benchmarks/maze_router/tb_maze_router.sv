// Self-checking testbench for maze_router.
//  - Model: an own map of the grid (free, blocked, pin, wire and whose), the list of nets and the queue. Before each net a
//    shortest-path search (Dijkstra with buckets) on that map gives the smallest cost or says that there is no route.
//  - Every cell sent is checked: neighbour of the one before by an allowed step, not blocked, no foreign pin, no locked
//    wire; a wire in the way must have been announced as ripped up just before. The cost added up along the route, the
//    reported cost and the smallest cost must agree. Which of several cheapest routes is taken is left open.
//  - Answers of all commands are predicted, legal or not. The number of events is checked at the end of each part.
//  - Command fields that an operation does not use, and all of them once a command is taken, carry random values.
//  - What must have happened is counted and required: answers per operation, events that waited, resets per state of the
//    sequencer, and at the default size every column, row and layer, every net number, a full queue.
`timescale 1ns/1ns

module mr_harness #(parameter int NX = 8, NY = 8, NL = 3, NW = 4) ();
  localparam int XW = $clog2(NX), YW = $clog2(NY), LW = $clog2(NL), AW = XW + YW + LW;
  localparam int DW = (2*AW > 10 + 2*NL) ? 2*AW : 10 + 2*NL;
  localparam int NC = NX*NY*NL, NN = 1 << NW, SWEEP = 1 << ((AW > NW) ? AW : NW);
  logic clk = 0, run = 0, rst = 0;
  always #5 if (run) clk = ~clk;
  logic          cmd_valid = 0, cmd_ready, ev_valid, ev_ready = 1;
  logic [2:0]    cmd_op = 0, ev_kind;
  logic [NW-1:0] cmd_net = 0, ev_net;
  logic [DW-1:0] cmd_data = 0;
  logic [AW-1:0] ev_cell;
  logic [15:0]   ev_cost;
  maze_router #(.NX(NX), .NY(NY), .NL(NL), .NW(NW)) dut (.*);

  integer errors = 0, seed = 11, stall = 0;
  integer n_route = 0, n_failed = 0, n_rip = 0, n_cell = 0, n_reset = 0, n_refused = 0, n_locked = 0, max_cost = 0, max_rips = 0, n_timed = 0;
  task fail(input [8*32-1:0] what, input integer got, input integer exp);
    begin
      errors = errors + 1;
      if (errors <= 12) $display("ERROR %m %0t: %0s got %0d expected %0d", $time, what, got, exp);
      if (errors == 40) begin $display("FAIL too many errors"); $finish; end
    end
  endtask
  function automatic integer rnd(input integer n);
    rnd = $unsigned($random(seed)) % n;
  endfunction

  // ---------------------------------------------------------------- events: taken into a buffer, held while not taken
  logic [2:0]    q_kind [0:4095];
  logic [NW-1:0] q_net  [0:4095];
  logic [AW-1:0] q_cell [0:4095];
  logic [15:0]   q_cost [0:4095];
  integer        q_time [0:4095];
  integer        ew = 0, er = 0, clocks = 0;
  logic          held = 0;
  integer        hold = 0, n_held = 0;
  logic [AW+NW+18:0] was;
  always @(posedge clk) begin
    clocks <= clocks + 1;
    if (ev_valid && ev_ready && !rst) begin
      q_kind[ew % 4096] = ev_kind; q_net[ew % 4096] = ev_net; q_cell[ew % 4096] = ev_cell; q_cost[ew % 4096] = ev_cost;
      q_time[ew % 4096] = clocks; ew = ew + 1;
    end
    if (held && (!ev_valid || {ev_kind, ev_net, ev_cell, ev_cost} !== was)) fail("event changed while waiting", 0, 0);
    held <= ev_valid && !ev_ready && !rst;
    was  <= {ev_kind, ev_net, ev_cell, ev_cost};
    // ready at once, at random, or (hold) a fixed number of clocks after the event has come
    n_held <= (ev_valid && !ev_ready && !rst) ? n_held + 1 : 0;
    if (hold != 0) ev_ready <= ev_valid && !ev_ready && n_held >= hold;
    else ev_ready <= (stall == 0) || rnd(100) >= stall;
  end
  // clocks in which an event of each kind was ready inside the design and the output register was not free (coverage only)
  integer waits [0:7];
  initial for (int i = 0; i < 8; i++) waits[i] = 0;
  always @(posedge clk) if (!rst && dut.e && !dut.room) waits[dut.ek] = waits[dut.ek] + 1;
  // resets per state of the sequencer, with an event waiting, with nets in the queue
  integer in_reset [0:31], r_event = 0, r_queue = 0;
  initial for (int i = 0; i < 32; i++) in_reset[i] = 0;
  always @(posedge clk) if (rst && !$isunknown(dut.state)) begin
    in_reset[dut.state] = in_reset[dut.state] + 1;
    if (ev_valid && !ev_ready) r_event = r_event + 1;
    if (dut.wp != dut.rp) r_queue = r_queue + 1;
  end
  integer k_kind, k_net, k_cell, k_cost, k_time;
  task get;                                      // next event
    integer w;
    begin
      w = 0;
      while (er == ew && w < 20000) begin @(posedge clk); #1; w = w + 1; end
      if (er == ew) begin fail("no event", 0, 1); $display("FAIL stuck"); $finish; end
      k_kind = q_kind[er % 4096]; k_net = q_net[er % 4096]; k_cell = q_cell[er % 4096]; k_cost = q_cost[er % 4096]; k_time = q_time[er % 4096];
      er = er + 1;
    end
  endtask
  task expect_event(input integer kind, net, cost);
    begin
      get;
      if (k_kind !== kind) fail("kind of event", k_kind, kind);
      if (k_net !== net)   fail("net of event", k_net, net);
      if (k_cost !== cost) fail("cost of event", k_cost, cost);
      if (k_cell !== 0)    fail("cell of event", k_cell, 0);
    end
  endtask

  // ---------------------------------------------------------------- model
  localparam M_FREE = 0, M_BLOCK = 1, M_PIN = 2, M_WIRE = 3;
  integer kind [0:NC-1], who [0:NC-1];           // map
  integer used [0:NC-1];                         // cells with a wire when the search began
  integer nv [0:NN-1], nr [0:NN-1], nrip [0:NN-1], ns [0:NN-1], nt [0:NN-1], nlock [0:NN-1];
  integer P = 4, V = 2, R = 3;
  logic [NL-1:0] mx, my;
  function automatic integer at(input integer x, y, l); at = (l*NY + y)*NX + x; endfunction
  function automatic integer xof(input integer c); xof = c % NX; endfunction
  function automatic integer yof(input integer c); yof = (c / NX) % NY; endfunction
  function automatic integer lof(input integer c); lof = c / (NX*NY); endfunction
  function automatic logic [AW-1:0] code_of(input integer c);
    code_of = {LW'(lof(c)), YW'(yof(c)), XW'(xof(c))};
  endfunction
  function automatic integer cell_of(input integer a);        // -1: outside the grid
    integer x, y, l;
    begin
      x = a % (1 << XW); y = (a >> XW) % (1 << YW); l = a >> (XW + YW);
      cell_of = (x < NX && y < NY && l < NL) ? at(x, y, l) : -1;
    end
  endfunction
  // neighbour i of cell c (-1: none), 0..3 within the layer, 4..5 by via
  function automatic integer nb(input integer c, i);
    integer x, y, l;
    begin
      x = xof(c); y = yof(c); l = lof(c); nb = -1;
      case (i)
        0: if (mx[l] && x > 0)      nb = c - 1;
        1: if (mx[l] && x < NX - 1) nb = c + 1;
        2: if (my[l] && y > 0)      nb = c - NX;
        3: if (my[l] && y < NY - 1) nb = c + NX;
        4: if (l > 0)               nb = c - NX*NY;
        default: if (l < NL - 1)    nb = c + NX*NY;
      endcase
    end
  endfunction
  task model_clear;
    begin
      for (int c = 0; c < NC; c++) begin kind[c] = M_FREE; who[c] = -1; end
      for (int n = 0; n < NN; n++) begin nv[n] = 0; nr[n] = 0; nrip[n] = 0; nlock[n] = 0; end
    end
  endtask
  task model_defaults;
    begin P = 4; V = 2; R = 3; for (int l = 0; l < NL; l++) begin mx[l] = l % 2 == 0; my[l] = l % 2 == 1; end end
  endtask
  task take_off(input integer n);                // wires of net n
    begin
      for (int c = 0; c < NC; c++) if (kind[c] == M_WIRE && who[c] == n) begin kind[c] = M_FREE; who[c] = -1; end
      nr[n] = 0;
    end
  endtask

  integer best [0:NC-1];
  integer bucket [0:16*NC-1], bn [0:15];
  task search(input integer s, input integer t); // cheapest cost from s to every cell, until t is settled
    integer c, o, w, left, d;
    begin
      for (int i = 0; i < NC; i++) begin best[i] = 1 << 30; used[i] = kind[i] == M_WIRE; end
      for (int i = 0; i < 16; i++) bn[i] = 0;
      best[s] = 0; bucket[0] = s; bn[0] = 1; left = 1; d = 0;
      while (left > 0 && best[t] >= d) begin
        for (int i = 0; i < bn[d % 16]; i++) begin
          c = bucket[(d % 16)*NC + i]; left = left - 1;
          if (best[c] == d)
            for (int j = 0; j < 6; j++) begin
              o = nb(c, j);
              if (o >= 0) if (o == t || kind[o] == M_FREE || (kind[o] == M_WIRE && nlock[who[o]] == 0)) begin
                w = d + ((j < 4) ? 1 : V) + (used[o] ? P : 0);
                if (w < best[o]) begin
                  best[o] = w; bucket[(w % 16)*NC + bn[w % 16]] = o; bn[w % 16] = bn[w % 16] + 1; left = left + 1;
                end
              end
            end
        end
        bn[d % 16] = 0; d = d + 1;
      end
    end
  endtask

  // ---------------------------------------------------------------- commands
  integer junk = 77, last_op = 0;
  integer n_code [0:7][0:4];                     // answers per operation and code
  initial for (int i = 0; i < 8; i++) for (int j = 0; j < 5; j++) n_code[i][j] = 0;
  task cmd(input integer op, net, input [DW-1:0] data);
    logic [DW-1:0] m;
    begin
      case (op)                                  // bits of cmd_data that count
        0:       m = DW'((64'd1 << (10 + 2*NL)) - 1);
        1, 2:    m = DW'((64'd1 << AW) - 1);
        3:       m = DW'((64'd1 << 2*AW) - 1);
        default: m = '0;
      endcase
      cmd_valid <= 1; cmd_op <= op; cmd_net <= (op == 3 || op == 4) ? NW'(net) : NW'($random(junk));
      cmd_data <= (data & m) | (DW'($random(junk)) & ~m);
      @(posedge clk); while (!cmd_ready) @(posedge clk);
      cmd_valid <= 0; cmd_op <= 3'($random(junk)); cmd_net <= NW'($random(junk)); cmd_data <= DW'($random(junk)); #1;
      last_op = op;
    end
  endtask
  // With defer set the commands follow each other without waiting for the answers, which are compared by settle
  integer defer = 0, nd = 0, n_ahead = 0;
  integer codes [0:1023];
  task answer(input integer code);
    begin
      if (defer != 0) begin
        codes[nd] = code; nd = nd + 1;
        if (nd == 1024) settle;
      end else expect_event(0, 0, code);
      if (code != 0) n_refused = n_refused + 1;
      n_code[last_op][code] = n_code[last_op][code] + 1;
    end
  endtask
  task settle;
    begin for (int i = 0; i < nd; i++) expect_event(0, 0, codes[i]); nd = 0; end
  endtask
  always @(posedge clk) if (cmd_valid && cmd_ready && ev_valid && !ev_ready && !rst) n_ahead <= n_ahead + 1;
  task config_(input integer p, v, r, input [NL-1:0] x, y);
    begin
      cmd(0, rnd(NN), DW'({y, x, 4'(r), 3'(v), 3'(p)})); answer(0);
      P = p; V = (v == 0) ? 1 : v; R = r; mx = x; my = y;
    end
  endtask
  task block(input integer a, input integer on);
    integer c, ok;
    begin
      c = cell_of(a); ok = 0; if (c >= 0) ok = kind[c] == (on ? M_FREE : M_BLOCK);
      cmd(on ? 1 : 2, rnd(NN), DW'(a)); answer(ok ? 0 : 2);
      if (ok) kind[c] = on ? M_BLOCK : M_FREE;
    end
  endtask
  task add(input integer n, a, b);
    integer ca, cb, code;
    begin
      ca = cell_of(a); cb = cell_of(b); code = 0;
      if (nv[n]) code = 1;
      else begin
        if (ca < 0) code = 2; else if (kind[ca] != M_FREE) code = 2;
        if (code == 0) begin
          if (cb < 0) code = 3; else if (kind[cb] != M_FREE) code = 3;
          if (code == 0 && a == b) code = 4;
        end
      end
      cmd(3, n, DW'({AW'(b), AW'(a)})); answer(code);
      if (code == 0) begin
        nv[n] = 1; nr[n] = 0; nrip[n] = 0; nlock[n] = 0; ns[n] = ca; nt[n] = cb;
        kind[ca] = M_PIN; who[ca] = n; kind[cb] = M_PIN; who[cb] = n;
      end
    end
  endtask
  task remove(input integer n);
    begin
      cmd(4, n, DW'($random(seed))); answer(nv[n] ? 0 : 1);
      if (nv[n]) begin
        take_off(n); nv[n] = 0;
        kind[ns[n]] = M_FREE; who[ns[n]] = -1; kind[nt[n]] = M_FREE; who[nt[n]] = -1;
      end
    end
  endtask

  // ---------------------------------------------------------------- the route command
  integer fifo [0:65535], fw, fr;
  integer path [0:NC], np;
  integer late = 0;                              // added to the clock count inside the design
  integer t_last = -1, extra;                    // time of the last result, clocks spent on nets ripped up
  task one_net(input integer n);
    integer c, prev, cost, j, victim, more;
    begin
      search(ns[n], nt[n]);
      extra = 0;
      if (best[nt[n]] == (1 << 30)) begin expect_event(4, n, 0); n_failed = n_failed + 1; t_last = k_time; end
      else begin
        np = 0; prev = -1; cost = 0; victim = -1; more = 1;
        while (more) begin
          get;
          if (k_kind == 2) begin                 // the wires of net k_net go; the next cell must have been one of them
            if (victim >= 0) fail("ripped up without need", victim, -1);
            victim = k_net;
            if (k_cell !== 0) fail("cell of event", k_cell, 0);
            if (!nr[victim] || nlock[victim] || victim == n) fail("this net cannot be ripped up", victim, -1);
            nrip[victim] = nrip[victim] + 1; n_rip = n_rip + 1; if (nrip[victim] > max_rips) max_rips = nrip[victim];
            if (k_cost !== nrip[victim]) fail("times ripped up", k_cost, nrip[victim]);
            fifo[fw % 65536] = victim; fw = fw + 1;
          end else if (k_kind == 1) begin
            c = cell_of(k_cell);
            if (k_net !== n) fail("net of cell", k_net, n);
            if (k_cost !== 0) fail("cost of cell", k_cost, 0);
            if (c < 0) begin fail("cell outside the grid", k_cell, 0); c = 0; end
            if (victim >= 0) begin
              if (kind[c] != M_WIRE || who[c] != victim) fail("cell was not of the net ripped up", who[c], victim);
              for (int i = 0; i < NC; i++) if (kind[i] == M_WIRE && who[i] == victim) extra = extra + 2;
              extra = extra + 9;
              take_off(victim); victim = -1;
            end
            if (prev < 0) begin if (c != nt[n]) fail("route starts at", c, nt[n]); end
            else begin
              if (c != ns[n] && kind[c] != M_FREE) fail("cell is taken", kind[c], M_FREE);
              j = 0; while (j < 6 && nb(c, j) != prev) j = j + 1;
              if (j == 6) fail("no step between cells", c, prev);
              cost = cost + ((j < 4) ? 1 : V) + (used[prev] ? P : 0);
            end
            if (np <= NC) path[np] = c;
            np = np + 1; n_cell = n_cell + 1; prev = c;
            if (c == ns[n]) more = 0;
            if (np > NC) begin fail("endless route", np, NC); more = 0; end
          end else begin fail("kind of event in a route", k_kind, 1); more = 0; end
        end
        if (victim >= 0) fail("ripped up without need", victim, -1);
        if (cost != best[nt[n]]) fail("cost along the route", cost, best[nt[n]]);
        expect_event(3, n, best[nt[n]] + late);
        if (stall == 0 && hold == 0 && t_last >= 0) begin
          if (k_time - t_last != cost + 3*np + 12 + extra) fail("clocks", k_time - t_last, cost + 3*np + 12 + extra);
          n_timed = n_timed + 1;
        end
        t_last = k_time;
        if (cost > max_cost) max_cost = cost;
        for (int i = 1; i < np - 1; i++) begin kind[path[i]] = M_WIRE; who[path[i]] = n; end
        nr[n] = 1; nlock[n] = nrip[n] >= R; n_route = n_route + 1; if (nlock[n] && R > 0) n_locked = n_locked + 1;
      end
    end
  endtask
  task route;
    integer lost, n;
    begin
      cmd(5, rnd(NN), DW'($random(seed))); settle;
      fw = 0; fr = 0; lost = 0; t_last = -1;
      for (int i = 0; i < NN; i++) if (nv[i] && !nr[i]) begin fifo[fw] = i; fw = fw + 1; end
      while (fr < fw) begin n = fifo[fr % 65536]; fr = fr + 1; one_net(n); if (!nr[n]) lost = lost + 1; end
      expect_event(5, 0, lost);
    end
  endtask
  task quiet;                                    // nothing more comes
    begin
      settle; repeat (30) @(posedge clk);
      #1; if (er != ew) fail("events too many", ew - er, 0);
      if (!cmd_ready) fail("not ready when idle", 0, 1);
    end
  endtask
  task clear_all; begin cmd(6, rnd(NN), DW'($random(seed))); answer(0); model_clear; end endtask
  task reset;                                    // one clock
    begin rst <= 1; @(posedge clk); rst <= 0; #1; n_reset = n_reset + 1; er = ew; model_clear; model_defaults; end
  endtask

  // ---------------------------------------------------------------- parts
  function automatic integer any_cell(input integer outside);
    any_cell = outside ? rnd(1 << AW) : code_of(rnd(NC));
  endfunction
  task random_config;
    logic [NL-1:0] x, y;
    begin
      x = NL'($random(seed)); y = NL'($random(seed));
      if (rnd(3) == 0) begin x = '1; y = '1; end
      if (rnd(3) == 0) for (int l = 0; l < NL; l++) begin x[l] = l % 2 == 0; y[l] = l % 2 == 1; end
      config_(rnd(8), rnd(8), (rnd(3) == 0) ? rnd(16) : rnd(4), x, y);
    end
  endtask
  // Random commands of all kinds, a route command now and then, configuration changes between them
  task random_run(input integer len, dense);
    integer r;
    begin
      clear_all; random_config;
      for (int i = 0; i < dense; i++) block(code_of(rnd(NC)), 1);
      defer = rnd(2);
      for (int i = 0; i < len; i++) begin
        r = rnd(100);
        if (rnd(100) == 0) clear_all;            // the configuration stays
        if (r < 50)      add(rnd(NN), any_cell(rnd(8) == 0), any_cell(rnd(8) == 0));
        else if (r < 60) remove(rnd(NN));
        else if (r < 72) block(any_cell(rnd(4) == 0), 1);
        else if (r < 84) block(any_cell(rnd(4) == 0), 0);
        else if (r < 87) random_config;
        else if (r < 89) begin cmd(7, rnd(NN), DW'($random(seed))); answer(0); end
        else route;
      end
      route; quiet; defer = 0;
    end
  endtask

  // Two nets that can only cross in one cell take it from each other until one of them is locked
  task duel(input integer r);
    integer mid;
    begin
      clear_all; config_(3, 1, r, '1, '1);
      for (int l = 0; l < NL; l++) for (int y = 0; y < NY; y++) for (int x = 0; x < NX; x++)
        if (!(l == 0 && (x == 1 || y == 2))) block(code_of(at(x, y, l)), 1);
      add(NN - 1, code_of(at(0, 2, 0)), code_of(at(NX - 1, 2, 0)));
      add(1, code_of(at(1, 0, 0)), code_of(at(1, NY - 1, 0)));
      route;
      // the net with the lower number goes first and is locked first: each has been ripped up r times
      if (!nr[1] || nr[NN-1] || nrip[1] != r || nrip[NN-1] != r) fail("duel: rips", nrip[1]*100 + nrip[NN-1], r*101);
      remove(1); route; quiet;                   // now the other one has its way
      if (!nr[NN-1]) fail("duel: second", 0, 1);
    end
  endtask

  // A corridor winds through layer 0 and, with more than two layers, goes on through layer 2. One net fills it on each
  // of these layers, with pins on layer 1; the last net has to run through all of it and pays for each cell.
  task corridor;
    integer ye, xe, dx, len, full;
    begin
      clear_all; config_(7, 7, 1, '1, '1);
      ye = ((NY - 1)/2)*2; full = NL > 2; len = 0;
      xe = (ye % 4 == 0) ? NX - 1 : 0; dx = (xe == 0) ? 1 : -1;
      for (int l = 0; l < NL; l++) for (int y = 0; y < NY; y++) for (int x = 0; x < NX; x++)
        if (l % 2 == 0 && y <= ye && (y % 2 == 0 || x == ((y % 4 == 1) ? NX - 1 : 0))) len = len + (l == 0);
        else if (!(l == 1 && ((y == 0 && (x == 1 || (x == 2 && full) || (x == 0 && full)))
                           || (y == ye && (x == xe + dx || (x == xe + 2*dx && full))))))
          block(code_of(at(x, y, l)), 1);
      add(0, code_of(at(1, 0, 1)), code_of(at(xe + dx, ye, 1)));
      if (full) add(1, code_of(at(2, 0, 1)), code_of(at(xe + 2*dx, ye, 1)));
      add(3, code_of(at(xe, ye, 0)), full ? code_of(at(xe, ye, 2)) : code_of(at(0, 0, 0)));
      route;
      if (max_cost < 8*(1 + full)*(len - 6)) fail("corridor", max_cost, 8*(1 + full)*(len - 6));
      quiet;
    end
  endtask

  task fill(input integer nets, blocks, span);   // nets with pins at most span apart
    integer x, y, a;
    begin
      for (int i = 0; i < blocks; i++) block(code_of(rnd(NC)), 1);
      for (int i = 0; i < nets; i++) begin
        x = rnd(NX); y = rnd(NY); a = code_of(at(x, y, rnd(NL)));
        x = x + rnd(2*span + 1) - span; y = y + rnd(2*span + 1) - span;
        if (x < 0) x = 0; if (x >= NX) x = NX - 1; if (y < 0) y = 0; if (y >= NY) y = NY - 1;
        add(i % NN, a, code_of(at(x, y, rnd(NL))));
      end
    end
  endtask

  // Events are taken so slowly that each kind has to wait in the router, also those that come after a long silence
  task slow_events(input integer runs, len, blocks, r);
    begin
      stall = 90;
      for (int i = 0; i < runs; i++) random_run(len, (i % 4)*blocks);
      duel(r); stall = 0;
      for (int i = 0; i < 6; i++) if (waits[i] == 0) fail("no event of this kind waited", i, 0);
      $display("%m: clocks waited by answer %0d, cell %0d, ripped up %0d, routed %0d, no route %0d, end %0d",
               waits[0], waits[1], waits[2], waits[3], waits[4], waits[5]);
    end
  endtask

  // Every event is held for 40 clocks, longer than the router needs to the next one on this grid, while commands follow
  // without waiting for their answers: so each kind of event has to wait inside, whatever the random numbers are.
  task held_events(input integer r);
    begin
      for (int i = 0; i < 8; i++) waits[i] = 0;
      hold = 40; defer = 1; duel(r); defer = 0; hold = 0; repeat (3) @(posedge clk);
      for (int i = 0; i < 6; i++) if (waits[i] == 0) fail("no event of this kind waited", i, 0);
      $display("%m: clocks waited by answer %0d, cell %0d, ripped up %0d, routed %0d, no route %0d, end %0d",
               waits[0], waits[1], waits[2], waits[3], waits[4], waits[5]);
    end
  endtask

  // As many nets as there are numbers, taken off again; then every cell must be free: all but a few can be blocked,
  // and a net between two of these few finds no way
  task all_free;
    begin
      clear_all; config_(2, 3, 4, '1, '1); fill(NN, 3, 4); route;
      for (int i = 0; i < NN; i++) if (nv[i]) remove(i);
      for (int i = 0; i < NC; i++) if (kind[i] == M_BLOCK) block(code_of(i), 0);
      for (int i = 2; i < NC - 1; i++) block(code_of(i), 1);
      add(0, code_of(NC - 1), code_of(1)); route;
      for (int i = 2; i < NC - 1; i++) block(code_of(i), 0);
      route; quiet;
      if (!nr[0]) fail("all free", 0, 1);
    end
  endtask

  // Reset for one clock, d clocks after a command was taken, on a grid with nets, wires, blocked cells and another
  // configuration. The next command is offered at once; it is taken after the sweep.
  task one_reset(input integer op, d);
    integer w, n;
    begin
      config_(rnd(8), rnd(8), rnd(3), '1, '1); fill(NN - 1, 3, NX);
      if (op != 5 || d % 2) route;
      if (op == 5) begin                         // some nets anew, so that the queue is in use
        for (int i = 0; i < 3; i++) begin n = rnd(NN); if (nv[n]) remove(n); end
        fill(NN, 0, NX);
      end
      cmd(op, rnd(NN), DW'({$random(seed), AW'(any_cell(0))}));
      repeat (d) @(posedge clk);
      reset;
      for (w = 0; !cmd_ready && w < 2*SWEEP; w = w + 1) begin @(posedge clk); #1; end
      if (w != SWEEP) fail("clocks of the sweep", w, SWEEP);
      if (er != ew) fail("event after a reset", ew - er, 0);
      fill(NN, 2, NX); route;                    // with the configuration after reset
    end
  endtask
  task resets(input integer last);
    begin
      for (int d = 0; d <= last; d++) one_reset(5, d);
      for (int d = 0; d <= SWEEP + 3; d++) one_reset(6, d);
      for (int op = 0; op < 5; op++) for (int d = 0; d <= 9; d++) one_reset(op, d);
      quiet;
    end
  endtask
  // One reset in each state of the sequencer, reached by a fixed command on a fixed grid with two nets that cross
  task state_resets;
    integer w, op;
    begin
      for (int s = 0; s < 32; s++) begin
        clear_all; config_(3, 1, 3, '1, '1);
        for (int l = 0; l < NL; l++) for (int y = 0; y < NY; y++) for (int x = 0; x < NX; x++)
          if (!(l == 0 && (x == 1 || y == 2))) block(code_of(at(x, y, l)), 1);
        add(NN - 1, code_of(at(0, 2, 0)), code_of(at(NX - 1, 2, 0)));
        add(1, code_of(at(1, 0, 0)), code_of(at(1, NY - 1, 0)));
        settle;
        op = (s == dut.SWEEP) ? 6 : (s <= dut.ANSWER) ? 7 : (s <= dut.PUTA) ? 3 : (s <= dut.DEL3) ? 4 : 5;
        if (s != dut.IDLE) cmd(op, (op == 4) ? 1 : 2, DW'({AW'(code_of(at(2, 2, 0))), AW'(code_of(at(1, 1, 0)))}));
        for (w = 0; dut.state != s && w < 1000; w = w + 1) begin @(posedge clk); #1; end
        if (dut.state != s) fail("state not reached", dut.state, s);
        reset;
        for (w = 0; !cmd_ready && w < 2*SWEEP; w = w + 1) begin @(posedge clk); #1; end
        if (w != SWEEP) fail("clocks of the sweep", w, SWEEP);
        if (er != ew) fail("event after a reset", ew - er, 0);
        fill(NN, 2, NX); route;
      end
      quiet;
    end
  endtask
  // Commands offered in the clock of the reset are not taken
  task offered;
    begin
      for (int op = 0; op < 8; op++) begin
        fill(NN, 3, NX); route; repeat (3) @(posedge clk);
        cmd_valid <= 1; cmd_op <= op; cmd_net <= 1; cmd_data <= DW'({$random(seed), AW'(any_cell(0))});
        reset; cmd_valid <= 0;
        if (cmd_ready) fail("ready after a reset", 1, 0);
        fill(NN, 3, NX); route; quiet;
      end
    end
  endtask

  // Upper bits of the cost: the counter of a running search is moved on
  task high_cost;
    begin
      clear_all; config_(0, 7, 0, '1, '1);
      add(NN - 1, code_of(0), code_of(NC - 1));
      cmd(5, 0, 0);
      repeat (2*NN + 14) @(posedge clk);
      #1; late = 32'hD000; dut.t = dut.t + 16'(late); t_last = -1;
      one_net(NN - 1); expect_event(5, 0, 0);
      late = 0; quiet;
    end
  endtask
  // Every net number in use and no steps at all: no net has a route
  task none;
    begin
      clear_all; config_(0, 1, 0, '0, '0);
      for (int i = 0; i < NN; i++) add(i, code_of(i), code_of(NC - 1 - i));
      route; quiet;
      if (n_failed < NN) fail("nets without a route", n_failed, NN);
    end
  endtask

  // The default size. The memories start with used entries; every net number is in use at once, and with no steps allowed
  // all of them wait in the queue and fail; then nets with pins all over the grid under two settings, the second with a
  // slow event consumer. Cells outside the grid are refused.
  logic [NX-1:0] seen_x; logic [NY-1:0] seen_y; logic [NL-1:0] seen_l;
  integer n_queue = 0;
  always @(posedge clk) begin
    if (!rst && (NW+1)'(dut.wp - dut.rp) > n_queue) n_queue = (NW+1)'(dut.wp - dut.rp);
    if (rst) begin seen_x = '0; seen_y = '0; seen_l = '0; end
    else if (ev_valid && ev_ready && ev_kind == 1) begin
      seen_x[ev_cell[XW-1:0]] = 1; seen_y[ev_cell[XW +: YW]] = 1; seen_l[ev_cell[XW+YW +: LW]] = 1;
    end
  end
  function automatic logic [AW-1:0] pin(input integer k); pin = code_of((k*1381 + 7) % NC); endfunction
  task default_size;
    begin
      for (int i = 0; i < (1 << AW); i++) dut.own[i] = '1;
      for (int i = 0; i < NN; i++) begin dut.net[i] = '1; dut.que[i] = '1; end
      run = 1; reset;
      for (int i = NX; i < (1 << XW); i++) add(i, code_of(0) + AW'(i), pin(1));
      for (int i = NY; i < (1 << YW); i++) add(i, pin(2), code_of(0) + AW'(i << XW));
      block(NX, 1); block(NY << XW, 1); block(NX, 0); remove(NN - 1);
      add(NN - 1, code_of(0), code_of(NC - 1));  // settings after reset
      add(NN/2, code_of(NX - 1), code_of(NC - NX)); fill(10, 20, 6); route;
      for (int i = 0; i < NN; i++) if (nv[i]) remove(i);
      for (int i = 0; i < NC; i++) if (kind[i] == M_BLOCK) block(code_of(i), 0);
      config_(5, 1, 9, '0, '0);
      for (int i = 0; i < NN; i++) add(i, pin(i), pin(i + NN));
      route;
      if (n_queue != NN || n_failed != NN) fail("nets in the queue", n_queue, NN);
      for (int i = 0; i < NN; i++) if (i % 12 != 3) remove(i);
      config_(2, 1, 1, NL'(4'b1001), NL'(4'b0110)); route;
      stall = 50;
      for (int i = 0; i < NN; i++) if (nv[i] && i % 24 != 3) remove(i);
      for (int i = 0; i < 6; i++) add(i*40 + 5, pin(i + 40), pin(i + 90));
      config_(6, 3, 2, NL'(4'b0110), NL'(4'b1011)); route; quiet; stall = 0;
      if (seen_x != '1 || seen_y != '1 || seen_l != '1) fail("columns, rows, layers", 0, 1);
      if (n_rip == 0 || n_locked == 0) fail("rip-ups, locked nets", n_rip, n_locked);
    end
  endtask

  // Each operation must have had each answer it can give, and each state of the sequencer a reset
  task need_answers;
    begin
      for (int i = 0; i < 8; i++) for (int j = 0; j < 5; j++)
        if (i != 5 && (j == 0 || i == 3 || (i == 4 && j == 1) || ((i == 1 || i == 2) && j == 2)) && n_code[i][j] == 0)
          fail("answer never given", i*10 + j, 0);
    end
  endtask
  task need_resets;
    begin
      for (int i = 0; i < 32; i++) if (in_reset[i] == 0) fail("no reset in state", i, 0);
      if (r_event == 0 || r_queue == 0) fail("no reset with event or queue", r_event, r_queue);
      $display("%m: resets with an event waiting %0d, with nets in the queue %0d", r_event, r_queue);
    end
  endtask
  task begin_run; begin run = 1; reset; end endtask
  task summary;
    begin
      quiet; run = 0;
      $display("%m: %0d x %0d x %0d, %0d nets routed, %0d without a route, %0d ripped up (at most %0d times), %0d locked, %0d timed, %0d cells sent, largest cost %0d, %0d commands refused, %0d taken before the last answer was, %0d resets, %0d errors",
               NX, NY, NL, n_route, n_failed, n_rip, max_rips, n_locked, n_timed, n_cell, max_cost, n_refused, n_ahead, n_reset, errors);
    end
  endtask
endmodule

module tb_maze_router;
  mr_harness #(.NX(8),  .NY(7),  .NL(3), .NW(4)) a ();   // the thorough part
  mr_harness #(.NX(5),  .NY(4),  .NL(2), .NW(3)) b ();   // resets
  mr_harness #(.NX(4),  .NY(4),  .NL(2), .NW(2)) c ();   // smallest
  mr_harness #(.NX(4),  .NY(5),  .NL(2), .NW(8)) e ();   // more net numbers than cells
  mr_harness #(.NX(24), .NY(24), .NL(4), .NW(8)) d ();   // default
  mr_harness #(.NX(32), .NY(32), .NL(4), .NW(8)) f ();   // largest
  initial begin
`ifdef MAZE_ROUTER_EXTENDED
    a.begin_run;
    for (int i = 0; i < 40; i++) begin a.stall = (i % 3)*30; a.random_run(150, (i % 4)*15); end
    a.stall = 0; a.duel(0); a.duel(3); a.duel(15); a.corridor; a.high_cost; a.none; a.all_free; a.slow_events(12, 150, 15, 3); a.need_answers; a.summary;
    b.begin_run; b.resets(400); b.state_resets; b.stall = 60; b.resets(100); b.stall = 0; b.hold = 12; b.state_resets; b.hold = 0; b.need_resets; b.offered;
    for (int i = 0; i < 20; i++) begin b.stall = (i % 3)*30; b.random_run(100, (i % 4)*3); end
    b.all_free; b.duel(2); b.slow_events(12, 100, 3, 2); b.held_events(2); b.summary;
    c.begin_run; for (int i = 0; i < 20; i++) begin c.stall = (i % 3)*30; c.random_run(100, (i % 4)*3); end
    c.duel(1); c.all_free; c.slow_events(12, 100, 3, 1); c.held_events(1); c.summary;
    e.begin_run; e.random_run(200, 0); e.fill(256, 0, 5); e.route; e.all_free; e.summary;
    d.default_size; d.cmd(5, 0, 0); repeat (530) @(posedge d.clk); d.reset;    // reset in a route command
    d.fill(256, 150, 8); d.route; d.config_(1, 1, 5, 4'b1111, 4'b1111); d.fill(120, 100, 24); d.route; d.none; d.summary;
    f.begin_run; f.corridor; f.clear_all; f.config_(3, 4, 6, 4'b1010, 4'b0101); f.fill(100, 100, 32); f.route; f.summary;
`else
    a.begin_run;
    for (int i = 0; i < 6; i++) begin a.stall = (i % 3)*30; a.random_run(100, (i % 4)*15); end
    a.stall = 0; a.duel(0); a.duel(3); a.duel(15); a.corridor; a.high_cost; a.none; a.all_free; a.need_answers; a.summary;
    b.begin_run; b.state_resets;
    for (int i = 0; i <= 400; i += 7) b.one_reset(5, i);                  // odd and even offsets, one_reset uses both
    for (int i = 0; i <= 67; i += 5) b.one_reset(6, i);
    b.hold = 12; b.state_resets; b.hold = 0; b.stall = 60; for (int i = 0; i <= 120; i += 13) b.one_reset(5, i);
    b.stall = 0; b.need_resets; b.offered;
    for (int i = 0; i < 6; i++) begin b.stall = (i % 3)*30; b.random_run(100, (i % 4)*3); end
    b.stall = 0; b.all_free; b.held_events(2); b.duel(2); b.summary;
    c.begin_run; for (int i = 0; i < 6; i++) begin c.stall = (i % 3)*30; c.random_run(100, (i % 4)*3); end
    c.stall = 0; c.duel(1); c.all_free; c.held_events(1); c.summary;
    e.begin_run; e.random_run(100, 0); e.fill(256, 0, 5); e.route; e.all_free; e.summary;
    d.default_size; d.summary;
`endif
    if (a.errors + b.errors + c.errors + d.errors + e.errors + f.errors == 0) $display("PASS");
    else $display("FAIL %0d errors", a.errors + b.errors + c.errors + d.errors + e.errors + f.errors);
    $finish;
  end
  initial begin #100000000; $display("FAIL timeout"); $finish; end
endmodule
