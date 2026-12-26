// Self-checking testbench for fdtd_maxwell.
//  - Model: the whole grid in plain arrays; a step first computes all H, then all E, cell by cell from the equations in
//    the header with 64-bit integers. Probe values are predicted per step, all fields are compared after each run.
//  - Analytic: a standing wave of the closed grid is set as initial field. In exact arithmetic the leapfrog scheme
//    multiplies it by cos(w n), sin^2(w/2) = db^2 (sin^2(kx/2) + sin^2(ky/2) + sin^2(kz/2)). This does not use the model.
//  - Absorbing layers: energy left after a pulse, with and without the layers.
`timescale 1ns/1ns

module fx_harness #(parameter int PX = 2, PY = 3, LZ = 3) ();
  localparam int NX = 4*PX, NY = 4*PY, NZ = 1 << LZ, NC = NX*NY*NZ, STEP = 2*(16*NZ + 11) + 1;
  logic clk = 0, run = 0, rst = 0;
  always #5 if (run) clk = ~clk;
  logic               cmd_valid = 0, cmd_ready, out_valid, out_ready = 1, busy, overflow;
  logic [2:0]         cmd_op = 0, cmd_sel = 0;
  logic [6:0]         cmd_x = 0, cmd_y = 0;
  logic [LZ-1:0]      cmd_z = 0;
  logic signed [23:0] cmd_data = 0, out_data;
  logic [3:0]         out_tag;
  fdtd_maxwell #(.PX(PX), .PY(PY), .LZ(LZ)) dut (.*);

  integer errors = 0, seed = 7, stall = 0;
  task fail(input [8*32-1:0] what, input integer got, input integer exp);
    begin
      errors = errors + 1;
      if (errors <= 12) $display("ERROR %m %0t: %0s got %0d expected %0d", $time, what, got, exp);
      if (errors == 60) begin $display("FAIL too many errors"); $finish; end
    end
  endtask
  function automatic integer rnd(input integer n);
    rnd = $unsigned($random(seed)) % n;
  endfunction
  function automatic integer srnd(input integer bits);   // signed random of the given width
    srnd = $signed($random(seed)) >>> (32 - bits);
  endfunction

  // ---------------------------------------------------------------- model
  integer m [0:6*NC-1];                          // component*NC + cell
  integer mt [0:NC-1];
  integer ca [0:63], cb [0:63];                  // [32..63] for H
  integer wv [0:1023];
  integer mstep = 0, sc = -1, sx = 0, sy = 0, sz = 0, sm = 0, np = 0, mof = 0;
  integer px [0:7], py [0:7], pz [0:7], pc [0:7];
  integer n_sat = 0, n_src = 0, n_step = 0, n_read = 0, n_probe = 0, n_rst = 0, n_full = 0;
  integer e_val [0:4095], e_tag [0:4095], ew = 0, er = 0;
  function automatic integer at(input integer x, y, z); at = (y*NX + x)*NZ + z; endfunction
  function automatic integer g(input integer c, x, y, z);
    if (x < 0 || y < 0 || z < 0 || x >= NX || y >= NY || z >= NZ) g = 0;
    else g = m[c*NC + at(x, y, z)];
  endfunction
  function automatic integer upd(input integer old, input integer a, b, input longint curl, input integer j);
    longint v;
    begin
      v = (longint'(old)*a + curl*b + longint'(j)*65536 + 32768) >>> 16;
      if (v > 8388607)       begin v = 8388607;  mof = 1; n_sat = n_sat + 1; end
      else if (v < -8388608) begin v = -8388608; mof = 1; n_sat = n_sat + 1; end
      upd = int'(v);
    end
  endfunction
  integer h_new [0:2];
  task model_step;
    integer i, k, j;
    longint c0, c1, c2;
    begin
      // H from E at +1: E is not changed in this loop, so H can be written in place
      for (int y = 0; y < NY; y++) for (int x = 0; x < NX; x++) for (int z = 0; z < NZ; z++) begin
        i = at(x, y, z); k = 32 + mt[i];
        c0 = (longint'(g(1,x,y,z+1)) - g(1,x,y,z)) - (longint'(g(2,x,y+1,z)) - g(2,x,y,z));
        c1 = (longint'(g(2,x+1,y,z)) - g(2,x,y,z)) - (longint'(g(0,x,y,z+1)) - g(0,x,y,z));
        c2 = (longint'(g(0,x,y+1,z)) - g(0,x,y,z)) - (longint'(g(1,x+1,y,z)) - g(1,x,y,z));
        m[3*NC+i] = upd(m[3*NC+i], ca[k], cb[k], c0, 0);
        m[4*NC+i] = upd(m[4*NC+i], ca[k], cb[k], c1, 0);
        m[5*NC+i] = upd(m[5*NC+i], ca[k], cb[k], c2, 0);
      end
      for (int y = 0; y < NY; y++) for (int x = 0; x < NX; x++) for (int z = 0; z < NZ; z++) begin
        i = at(x, y, z); k = mt[i];
        c0 = (longint'(g(5,x,y,z)) - g(5,x,y-1,z)) - (longint'(g(4,x,y,z)) - g(4,x,y,z-1));
        c1 = (longint'(g(3,x,y,z)) - g(3,x,y,z-1)) - (longint'(g(5,x,y,z)) - g(5,x-1,y,z));
        c2 = (longint'(g(4,x,y,z)) - g(4,x-1,y,z)) - (longint'(g(3,x,y,z)) - g(3,x,y-1,z));
        j = 0;
        if (mstep < 1024 && (x == sx || sm[0]) && (y == sy || sm[1]) && (z == sz || sm[2])) begin j = wv[mstep]; if (sc >= 0) n_src = n_src + 1; end
        m[0*NC+i] = upd(m[0*NC+i], ca[k], cb[k], c0, sc == 0 ? j : 0);
        m[1*NC+i] = upd(m[1*NC+i], ca[k], cb[k], c1, sc == 1 ? j : 0);
        m[2*NC+i] = upd(m[2*NC+i], ca[k], cb[k], c2, sc == 2 ? j : 0);
      end
      if (mstep < 1024) mstep = mstep + 1;
      n_step = n_step + 1;
      for (int p = 0; p < np; p++) begin expect_out(8 + p, pc[p] < 6 ? g(pc[p], px[p], py[p], pz[p]) : 0); n_probe = n_probe + 1; end
    end
  endtask
  task expect_out(input integer tag, val);
    begin e_tag[ew % 4096] = tag; e_val[ew % 4096] = val; ew = ew + 1; end
  endtask

  // ---------------------------------------------------------------- monitor
  integer          now = 0, checking = 1;
  logic            held = 0, seen = 0;
  logic [27:0]     was;
  integer          log_v [0:4095];               // values received, for the analytic check
  always @(posedge clk) begin
    now <= now + 1;
    out_ready <= (stall == 100) ? 1'b0 : rnd(100) >= stall;
    if (rst) begin held <= 0; seen <= 1; end
    else if (seen) begin
      if (cmd_ready === 1'bx || out_valid === 1'bx || busy === 1'bx || overflow === 1'bx) fail("unknown status", 0, 0);
      if (held && (out_valid !== 1'b1 || {out_tag, out_data} !== was)) fail("stalled output changed", out_data, 0);
      held <= out_valid && !out_ready;
      was  <= {out_tag, out_data};
      if (out_valid && !out_ready && dut.fill == 16) n_full = n_full + 1;
      if (out_valid && out_ready) begin
        if (er == ew) fail("output not expected", out_data, 0);
        else begin
          if (out_tag !== 4'(e_tag[er % 4096])) fail("tag", out_tag, e_tag[er % 4096]);
          if (checking && out_data !== 24'(e_val[er % 4096])) fail(out_tag[3] ? "probe" : "field", out_data, e_val[er % 4096]);
          if (^out_data === 1'bx) fail("unknown value", 0, 0);
          log_v[er % 4096] = out_data;
          er = er + 1;
        end
      end
    end
  end

  // ---------------------------------------------------------------- commands; the task keeps the model up to date
  integer waits;
  task cmd(input integer op, sel, x, y, z, data);
    begin
      if (data > 8388607 || data < -8388608) fail("bench: data beyond 24 bits", data, 0);
      cmd_valid <= 1; cmd_op <= 3'(op); cmd_sel <= 3'(sel); cmd_x <= 7'(x); cmd_y <= 7'(y); cmd_z <= LZ'(z); cmd_data <= 24'(data);
      @(posedge clk); waits = 0;
      while (!cmd_ready) begin
        waits = waits + 1;
        if (waits > 3000000) begin fail("command not taken", op, 0); $display("FAIL"); $finish; end
        @(posedge clk);
      end
      cmd_valid <= 0;
      case (op)
        0: if (sel < 6 && x < NX && y < NY) m[sel*NC + at(x, y, z)] = data;
        1: if (x < NX && y < NY) mt[at(x, y, z)] = data & 31;
        2: if (sel[0]) cb[(sel[1] ? 32 : 0) + x % 32] = data; else ca[(sel[1] ? 32 : 0) + x % 32] = data;
        3: wv[(y % 32)*32 + x % 32] = data;
        4: begin sc = sel < 3 ? sel : -1; sx = x; sy = y; sz = z; sm = data & 7; end
        5: begin px[data & 7] = x; py[data & 7] = y; pz[data & 7] = z; pc[data & 7] = sel; np = (data >> 4) & 15; if (np > 8) np = 8; end
        6: begin
          if (sel[0]) begin for (int i = 0; i < 6*NC; i++) m[i] = 0; mstep = 0; mof = 0; end
          for (int i = 0; i < data; i++) model_step;
        end
        default: begin expect_out(0, sel < 6 ? g(sel, x, y, z) : 0); n_read = n_read + 1; end
      endcase
    end
  endtask
  task drain;
    begin
      waits = 0;
      @(posedge clk);
      while ((er != ew || busy) && waits < 3000000) begin @(posedge clk); waits = waits + 1; end
      if (overflow !== 1'(mof)) fail("overflow flag", overflow, mof);
      repeat (20) @(posedge clk);
      if (er != ew) fail("outputs missing", er, ew);
      if (out_valid !== 1'b0) fail("output left", 1, 0);
    end
  endtask
  task compare;                                  // every field of every cell through the read port
    begin
      for (int c = 0; c < 6; c++) for (int y = 0; y < NY; y++) for (int x = 0; x < NX; x++) for (int z = 0; z < NZ; z++)
        cmd(7, c, x, y, z, 0);
      drain;
    end
  endtask
  task reset;
    begin rst <= 1; cmd_valid <= 0; @(posedge clk); rst <= 0; n_rst = n_rst + 1; sc = -1; np = 0; mstep = 0; mof = 0; er = 0; ew = 0; end
  endtask

  task all_fields(input integer bits);
    for (int c = 0; c < 6; c++) for (int y = 0; y < NY; y++) for (int x = 0; x < NX; x++) for (int z = 0; z < NZ; z++)
      cmd(0, c, x, y, z, srnd(bits));
  endtask
  task all_materials;
    for (int y = 0; y < NY; y++) for (int x = 0; x < NX; x++) for (int z = 0; z < NZ; z++) cmd(1, 0, x, y, z, srnd(24));
  endtask
  // kind 0: any value; 1: stable media with random loss
  task tables(input integer kind);
    for (int k = 0; k < 32; k++) for (int s = 0; s < 4; s++)
      cmd(2, s, k, 0, 0, (kind == 0) ? srnd(18) : (s[0] ? 8000 + rnd(28000) : 65536 - rnd(6000)));
  endtask
  task waveform(input integer bits);
    for (int i = 0; i < 1024; i++) cmd(3, 0, i % 32, i / 32, 0, srnd(bits));
  endtask
  task probes(input integer n);
    for (int i = 0; i < 8; i++) cmd(5, rnd(7), rnd(NX), rnd(NY), rnd(NZ), 16*n + i);
  endtask

  task random_runs(input integer n);
    integer t0, steps;
    begin
      for (int r = 0; r < n; r++) begin
        case (r % 4)
          0:       begin tables(1); all_materials; all_fields(20); waveform(18); end
          1:       begin tables(0); all_fields(24); end                         // full scale, saturates
          2:       begin tables(1); all_fields(24); waveform(24); end
          default: ;                                                            // goes on from the last state
        endcase
        cmd(4, r % 7, rnd(NX), rnd(NY), rnd(NZ), (r < 24) ? r % 8 : rnd(8));
        probes((r % 5 == 0) ? 9 + r % 7 : r % 9);
        stall = (r % 3 == 1) ? 70 : 0;
        cmd(6, (r % 4 == 3) ? 1 : 0, 0, 0, 0, 1 + rnd(4));
        if (r % 2 == 0) cmd(6, 0, 0, 0, 0, 0);                                  // no step
        stall = 0;
        compare;
      end
    end
  endtask

  // Clocks per step, an output that stays blocked, probes in order
  task speed;
    integer t0, w;
    begin
      drain;
      for (int n = 0; n <= 8; n += 4) begin
        probes(n); drain;
        cmd(6, 0, 0, 0, 0, 3); t0 = now;
        while (busy !== 1'b0 || now - t0 < 5) @(posedge clk);
        if (now - t0 != 3*(STEP + n) + 5) fail("clocks of three steps", now - t0, 3*(STEP + n) + 5);
        drain;
      end
      stall = 100; @(posedge clk);
      cmd(6, 0, 0, 0, 0, 6);
      repeat (4*STEP) @(posedge clk);
      if (dut.fill != 16) fail("output buffer full", dut.fill, 16);
      if (!busy) fail("engine not stopped", busy, 1);
      stall = 50; drain; stall = 0;
      stall = 100; @(posedge clk);
      for (int i = 0; i < 16; i++) cmd(7, i % 8, rnd(NX + 8), rnd(NY + 8), rnd(NZ), 0);
      @(posedge clk); cmd_op <= 7; repeat (12) @(posedge clk);
      if (cmd_ready !== 1'b0) fail("read taken without room", 1, 0);
      cmd_op <= 0; @(posedge clk); @(posedge clk);
      if (cmd_ready !== 1'b1) fail("write not possible", 0, 1);
      stall = 0; compare;
    end
  endtask

  // The waveform ends after 1024 samples
  task long_run;
    begin
      tables(1); waveform(16); cmd(4, 1, NX/2, 1, 2, 0); probes(1);
      cmd(6, 1, 0, 0, 0, 1020); compare;
      cmd(6, 0, 0, 0, 0, 3); cmd(6, 0, 0, 0, 0, 1); compare;
      cmd(6, 0, 0, 0, 0, 5); compare;
    end
  endtask

  // The waveform is used once: more than 2048 steps in all, so that a step number of 11 bits that went on would start it again
  task past_wave;
    begin
      tables(1); all_materials; waveform(16); cmd(4, 1, NX/2, 1, 2, 0); probes(1);
      cmd(6, 1, 0, 0, 0, 2044); compare;
      cmd(6, 0, 0, 0, 0, 8); compare;
    end
  endtask

  // Reset d clocks after a run began; everything the reset clears is set to something else before. Then a new run at once.
  task resets(input integer n, by);
    integer from;
    begin
      tables(0); waveform(20);
      for (int r = 0; r < n; r++) begin
        cmd(4, r % 3, rnd(NX), rnd(NY), rnd(NZ), 7);
        probes(8);
        stall = (r % 4 == 3) ? 100 : 0;
        cmd_valid <= 1; cmd_op <= 6; cmd_sel <= (r % 2); cmd_data <= 24'd9;
        @(posedge clk); while (!cmd_ready) @(posedge clk);
        cmd_valid <= 0;
        checking = 0; from = er;                 // the tags of the probes are checked, the values not
        repeat (r*by) begin @(posedge clk); ew = er + 100; for (int i = 0; i < 100; i++) e_tag[(er + i) % 4096] = 8 + (er + i - from) % 8; end
        reset; checking = 1; stall = 0;
        if (r % 3 == 1) repeat (12) begin        // nothing of the old run arrives late
          @(posedge clk); #1;
          if (busy !== 1'b0 || overflow !== 1'b0 || out_valid !== 1'b0) fail("status after reset", {busy, overflow, out_valid}, 0);
        end
        if (r % 3 == 2) begin                    // new values are not overwritten by updates still under way
          for (int i = 0; i < 12; i++) cmd(0, i % 6, i % NX, (5*i) % NY, i % NZ, 77 + i);
          for (int i = 0; i < 12; i++) cmd(7, i % 6, i % NX, (5*i) % NY, i % NZ, 0);
          drain;
        end
        cmd(6, 1, 0, 0, 0, 1);                   // no source: all fields stay zero
        if (r % 2 == 0) begin
          cmd(0, r % 6, rnd(NX), rnd(NY), rnd(NZ), srnd(24));
          cmd(4, rnd(3), rnd(NX), rnd(NY), rnd(NZ), rnd(8)); probes(3);
          cmd(6, 0, 0, 0, 0, 2);
        end
        if (r % 8 == 0) compare; else begin
          for (int i = 0; i < 40; i++) cmd(7, rnd(6), rnd(NX), rnd(NY), rnd(NZ), 0);
          drain;
        end
      end
      // a field write directly before the reset is completed
      for (int i = 0; i < 6; i++) begin cmd(0, i, i, NY - 1 - i, i, 1000 + i); reset; cmd(7, i, i, NY - 1 - i, i, 0); drain; end
    end
  endtask

  // Each command offered in the clock of a reset: it is not taken
  task offered;
    begin
      tables(1); all_materials; waveform(20); all_fields(20); drain;
      for (int op = 0; op < 8; op++) begin
        reset;
        rst <= 1; cmd_valid <= 1; cmd_op <= 3'(op); cmd_sel <= 0; cmd_x <= 0; cmd_y <= 0; cmd_z <= 0;
        cmd_data <= (op == 5) ? 24'h20 : 24'h3001f;
        @(posedge clk);
        rst <= 0; cmd_valid <= 0; n_rst = n_rst + 1;
        if (op >= 4) cmd(6, 0, 0, 0, 0, 1);      // no source, no probe
        cmd(4, 0, 1, 1, 1, 7);
        cmd(6, 0, 0, 0, 0, 1);
        compare;
      end
    end
  endtask

  // Writes, reads, probes and sources with cells outside the grid
  task outside;
    begin
      tables(1); all_materials; waveform(22); all_fields(20);
      for (int i = 0; i < 400; i++) cmd(i % 2, rnd(8), rnd(128), rnd(128), rnd(NZ), srnd(24));
      for (int i = 0; i < 200; i++) cmd(7, rnd(8), rnd(128), rnd(128), rnd(NZ), 0);
      for (int i = 0; i < 16; i++) begin
        cmd(4, i % 3, (i[0] || NX == 128) ? rnd(NX) : NX + rnd(128 - NX), (i[1] || NY == 128) ? rnd(NY) : NY + rnd(128 - NY), rnd(NZ), i / 2);
        for (int j = 0; j < 8; j++) cmd(5, rnd(8), rnd(128), rnd(128), rnd(NZ), 128 + j);
        cmd(6, 0, 0, 0, 0, 1);
      end
      compare;
    end
  endtask

  // Commands in consecutive clocks that use what the one before has written, at the cells the scan meets first and last
  task order;
    integer x, y;
    begin
      tables(1); all_materials; all_fields(20); waveform(20); probes(0);
      for (int r = 0; r < 42; r++) begin
        cmd(0, r % 6, rnd(NX), rnd(NY), rnd(NZ), srnd(24)); cmd(7, r % 6, cmd_x, cmd_y, cmd_z, 0);
        x = 4*rnd(PX) + ((r % 14 < 7) ? 3 : 0); y = 4*rnd(PY) + ((r % 14 < 7) ? 3 : 0);
        case (r % 7)
          0: cmd(0, rnd(3), x, y, (r % 14 < 7) ? NZ - 1 : 0, srnd(24));
          1: cmd(0, 3 + rnd(3), x, y, (r % 14 < 7) ? NZ - 1 : 0, srnd(24));
          2: cmd(1, 0, x, y, (r % 14 < 7) ? NZ - 1 : 0, rnd(32));
          3: cmd(2, 2 + rnd(2), mt[at(NX-1, NY-1, NZ-1)], 0, 0, 65536 - rnd(30000));
          4: cmd(3, 0, mstep % 32, mstep / 32, 0, srnd(24));
          5: cmd(4, r % 3, x, y, rnd(NZ), r % 8);
          default: cmd(5, r % 6, x, y, NZ - 1, 16);
        endcase
        cmd(6, (r % 14 == 6) ? 1 : 0, 0, 0, 0, (r % 14 == 6) ? 0 : 1);
        cmd(7, r % 6, NX - 1, NY - 1, NZ - 1, 0);   // written last by a run and by a clearing
        cmd(7, rnd(6), x, y, NZ - 1, 0);
        if (r % 14 == 6) begin all_fields(20); probes(0); end
      end
      compare;
    end
  endtask

  // One value alone just below and just at the limit, for each component and sign: value and overflow flag
  task limits;
    integer v, x, y, z;
    begin
      cmd(4, 7, 0, 0, 0, 0); probes(0); cmd(6, 1, 0, 0, 0, 0); drain;
      for (int k = 0; k < 32; k++) for (int j = 0; j < 4; j++) cmd(2, j, k, 0, 0, j[0] ? 0 : 131071);
      all_materials;
      for (int i = 0; i < 24; i++) begin
        v = (i < 6) ? 4194335 : (i < 12) ? 4194336 : (i < 18) ? -4194336 : -4194337;
        x = rnd(NX); y = rnd(NY); z = rnd(NZ);
        cmd(6, 1, 0, 0, 0, 0);
        cmd(0, i % 6, x, y, z, v);
        cmd(6, 0, 0, 0, 0, 1);
        cmd(7, i % 6, x, y, z, 0); drain;
        if (mof != ((i >= 6 && i < 12) || i >= 18)) fail("bench: limit case", i, mof);
      end
      // the largest and the smallest value kept by a coefficient of 1: no overflow
      for (int k = 0; k < 32; k++) begin cmd(2, 0, k, 0, 0, 65536); cmd(2, 2, k, 0, 0, 65536); end
      cmd(6, 1, 0, 0, 0, 0);
      for (int i = 0; i < 12; i++) cmd(0, i % 6, i % NX, i % NY, i % NZ, (i < 6) ? 8388607 : -8388608);
      cmd(6, 0, 0, 0, 0, 2); drain;
      if (mof != 0) fail("bench: limit case", 24, mof);
      // components 6 and 7 are not written
      for (int i = 0; i < 16; i++) cmd(0, 6 + i % 2, i % NX, i % NY, i % NZ, 1000 + i);
      compare;
    end
  endtask

  // Upper bits of the number of steps: a long run is seen to go on and is then shortened inside the design
  task long_count;
    begin
      tables(1); all_materials; all_fields(20); probes(0); drain;
      cmd_valid <= 1; cmd_op <= 6; cmd_sel <= 0; cmd_data <= 24'h800002;
      @(posedge clk); while (!cmd_ready) @(posedge clk);
      cmd_valid <= 0;
      repeat (3*STEP + 40) @(posedge clk);
      #1;
      if (dut.left !== 24'h7fffff) fail("steps left", dut.left, 24'h7fffff);
      dut.left = 1;
      for (int i = 0; i < 4; i++) model_step;
      compare;
    end
  endtask

  // Reset at every clock of two steps while most values saturate: no late flag, value or activity. The fields are never
  // cleared in between, so they stay at the limits.
  integer n_late = 0;
  task saturated_resets;
    begin
      for (int k = 0; k < 32; k++) for (int j = 0; j < 4; j++) cmd(2, j, k, 0, 0, j[0] ? 65536 + rnd(65536) : 131071);
      all_materials; all_fields(24); probes(0); cmd(6, 0, 0, 0, 0, 2); drain;
      for (int d = 0; d <= 2*STEP; d++) begin
        cmd_valid <= 1; cmd_op <= 6; cmd_sel <= 0; cmd_data <= 24'd3;
        @(posedge clk); while (!cmd_ready) @(posedge clk);
        cmd_valid <= 0;
        repeat (d) @(posedge clk);
        reset;
        #1; if (|dut.orow || |dut.of) n_late = n_late + 1;
        repeat (14) begin
          @(posedge clk); #1;
          if (busy !== 1'b0 || overflow !== 1'b0 || out_valid !== 1'b0) fail("late after reset", {busy, overflow, out_valid}, 0);
        end
      end
      if (n_late < STEP) fail("resets with a saturation under way", n_late, STEP);
      cmd(6, 1, 0, 0, 0, 0); compare;
    end
  endtask

  // Reset at every clock of one step with probes, the output free; then at once a run that is checked
  task sweep_resets;
    integer from;
    begin
      tables(1); all_materials; waveform(23);
      for (int d = 0; d <= STEP + 12; d++) begin
        cmd(4, 0, 1, 2, 3, 7); probes(8);
        cmd_valid <= 1; cmd_op <= 6; cmd_sel <= 0; cmd_data <= 24'd2;
        @(posedge clk); while (!cmd_ready) @(posedge clk);
        cmd_valid <= 0;
        checking = 0; from = er;
        repeat (d) begin @(posedge clk); ew = er + 100; for (int i = 0; i < 100; i++) e_tag[(er + i) % 4096] = 8 + (er + i - from) % 8; end
        reset; checking = 1;
        cmd(6, 1, 0, 0, 0, 1);
        cmd(4, 1, rnd(NX), rnd(NY), rnd(NZ), 7); probes(8);
        cmd(6, 0, 0, 0, 0, 1);
        for (int i = 0; i < 24; i++) cmd(7, rnd(6), rnd(NX), rnd(NY), rnd(NZ), 0);
        drain;
      end
      compare;
    end
  endtask

  // Standing wave
  real kx, ky, kz, w, s;
  task cavity(input integer mx, my, mz, steps);
    real ax, ay, az, dev, big;
    integer q, base;
    real    amp [0:7];
    integer sh [0:7];
    begin
      kx = (2*mx + 1)*3.14159265358979/(2*NX + 1); ky = (2*my + 1)*3.14159265358979/(2*NY + 1); kz = (2*mz + 1)*3.14159265358979/(2*NZ + 1);
      s = 0.5;
      w = 2.0*$asin(s*$sqrt($sin(kx/2)**2 + $sin(ky/2)**2 + $sin(kz/2)**2));
      ax = 1.0; ay = 0.7; az = -(ax*$sin(kx/2) + ay*$sin(ky/2))/$sin(kz/2);     // no charge
      big = $sqrt(ax*ax + ay*ay + az*az);
      ax = ax*2.0e6/big; ay = ay*2.0e6/big; az = az*2.0e6/big;
      for (int k = 0; k < 4; k++) cmd(2, k, 3, 0, 0, k[0] ? 32768 : 65536);
      cmd(4, 7, 0, 0, 0, 0); cmd(5, 7, 0, 0, 0, 0); cmd(6, 1, 0, 0, 0, 0);
      for (int y = 0; y < NY; y++) for (int x = 0; x < NX; x++) for (int z = 0; z < NZ; z++) begin
        cmd(1, 0, x, y, z, 3);
        cmd(0, 0, x, y, z, $rtoi($floor(0.5 + ax*$sin(kx*(x+1))*$cos(ky*(y+0.5))*$cos(kz*(z+0.5)))));
        cmd(0, 1, x, y, z, $rtoi($floor(0.5 + ay*$cos(kx*(x+0.5))*$sin(ky*(y+1))*$cos(kz*(z+0.5)))));
        cmd(0, 2, x, y, z, $rtoi($floor(0.5 + az*$cos(kx*(x+0.5))*$cos(ky*(y+0.5))*$sin(kz*(z+1)))));
      end
      // H half a step before: half of what one step from H = 0 gives, with the opposite sign
      for (int y = 0; y < NY; y++) for (int x = 0; x < NX; x++) for (int z = 0; z < NZ; z++) begin
        cmd(0, 3, x, y, z, -(((g(1,x,y,z+1) - g(1,x,y,z)) - (g(2,x,y+1,z) - g(2,x,y,z))) >>> 2));
        cmd(0, 4, x, y, z, -(((g(2,x+1,y,z) - g(2,x,y,z)) - (g(0,x,y,z+1) - g(0,x,y,z))) >>> 2));
        cmd(0, 5, x, y, z, -(((g(0,x,y+1,z) - g(0,x,y,z)) - (g(1,x+1,y,z) - g(1,x,y,z))) >>> 2));
      end
      for (int i = 0; i < 8; i++) begin
        cmd(5, i % 3, rnd(NX), rnd(NY), rnd(NZ), 128 + i);
        amp[i] = g(pc[i], px[i], py[i], pz[i]);
      end
      drain; base = er; dev = 0;
      cmd(6, 0, 0, 0, 0, steps); drain;
      for (int n = 1; n <= steps; n++) for (int i = 0; i < 8; i++) begin
        big = log_v[(base + (n-1)*8 + i) % 4096] - amp[i]*$cos(w*n);
        if (big < 0) big = -big;
        if (big > dev) dev = big;
      end
      $display("%m: mode %0d %0d %0d, w = %0.5f, largest deviation from cos(wn) in %0d steps: %0.1f of 2000000", mx, my, mz, w, steps, dev);
      if (dev > 200.0) fail("standing wave", $rtoi(dev), 200);
    end
  endtask

  // Energy left after a pulse, without and with absorbing layers on all six faces
  task layers(input integer steps, thick);
    real en [0:1];
    integer d, k;
    begin
      cmd(5, 7, 0, 0, 0, 0);
      for (int i = 0; i < 1024; i++)
        cmd(3, 0, i % 32, i / 32, 0, (i < 40) ? $rtoi(400000.0*$sin((i - 20)*0.42)*$exp(-(((i - 20)/7.0)**2))) : 0);
      for (int i = 0; i <= thick; i++) begin     // material i: loss (i/thick)^2, the same for E and H
        s = 0.22*(1.0*i/thick)**2;
        for (int j = 0; j < 4; j++) cmd(2, j, i, 0, 0, $rtoi(65536.0*(j[0] ? 0.5 : 1.0 - s)/(1.0 + s)));
      end
      for (int p = 0; p < 2; p++) begin
        for (int y = 0; y < NY; y++) for (int x = 0; x < NX; x++) for (int z = 0; z < NZ; z++) begin
          k = 0;
          d = x; if (NX - 1 - x < d) d = NX - 1 - x; if (y < d) d = y; if (NY - 1 - y < d) d = NY - 1 - y;
          if (z < d) d = z; if (NZ - 1 - z < d) d = NZ - 1 - z;
          if (p == 1 && d < thick) k = thick - d;
          cmd(1, 0, x, y, z, k);
        end
        cmd(4, 2, NX/2, NY/2, NZ/2, 0);
        cmd(6, 1, 0, 0, 0, steps); compare;
        en[p] = 0;                               // the model equals the design here, compared just now
        for (int i = 0; i < 6*NC; i++) en[p] = en[p] + 1.0*m[i]*m[i];
      end
      $display("%m: energy after %0d steps, %0d layers against closed box: %0.2e", steps, thick, en[1]/en[0]);
      if (en[1] > 0.01*en[0]) fail("absorbing layers", $rtoi(1000.0*en[1]/en[0]), 10);
    end
  endtask

  // ---------------------------------------------------------------- large grids: memories preset and compared directly
  event preset, check;
  for (genvar ty = 0; ty < PY; ty++) begin : g_ty
    for (genvar tx = 0; tx < PX; tx++) begin : g_tx
      integer i, a, v;
      always @(preset)
        for (int y = 0; y < 4; y++) for (int x = 0; x < 4; x++) for (int z = 0; z < NZ; z++) begin
          a = (y*4 + x)*NZ + z; i = at(4*tx + x, 4*ty + y, z);
          dut.g_y[ty].g_x[tx].u.mat[a] = 5'(mt[i]);
          dut.g_y[ty].g_x[tx].u.g_f[0].e[a] = 24'(m[i]);          dut.g_y[ty].g_x[tx].u.x_y[a] = 24'(m[i]);
          dut.g_y[ty].g_x[tx].u.g_f[1].e[a] = 24'(m[NC + i]);     dut.g_y[ty].g_x[tx].u.y_x[a] = 24'(m[NC + i]);
          dut.g_y[ty].g_x[tx].u.g_f[2].e[a] = 24'(m[2*NC + i]);   dut.g_y[ty].g_x[tx].u.z_x[a] = 24'(m[2*NC + i]);
          dut.g_y[ty].g_x[tx].u.z_y[a] = 24'(m[2*NC + i]);
          dut.g_y[ty].g_x[tx].u.g_f[0].h[a] = 24'(m[3*NC + i]);   dut.g_y[ty].g_x[tx].u.x_y[16*NZ + a] = 24'(m[3*NC + i]);
          dut.g_y[ty].g_x[tx].u.g_f[1].h[a] = 24'(m[4*NC + i]);   dut.g_y[ty].g_x[tx].u.y_x[16*NZ + a] = 24'(m[4*NC + i]);
          dut.g_y[ty].g_x[tx].u.g_f[2].h[a] = 24'(m[5*NC + i]);   dut.g_y[ty].g_x[tx].u.z_x[16*NZ + a] = 24'(m[5*NC + i]);
          dut.g_y[ty].g_x[tx].u.z_y[16*NZ + a] = 24'(m[5*NC + i]);
        end
      always @(check)
        for (int y = 0; y < 4; y++) for (int x = 0; x < 4; x++) for (int z = 0; z < NZ; z++) begin
          a = (y*4 + x)*NZ + z; i = at(4*tx + x, 4*ty + y, z);
          if (dut.g_y[ty].g_x[tx].u.g_f[0].e[a] !== 24'(m[i]))        fail("Ex", dut.g_y[ty].g_x[tx].u.g_f[0].e[a], m[i]);
          if (dut.g_y[ty].g_x[tx].u.g_f[1].e[a] !== 24'(m[NC + i]))   fail("Ey", dut.g_y[ty].g_x[tx].u.g_f[1].e[a], m[NC + i]);
          if (dut.g_y[ty].g_x[tx].u.g_f[2].e[a] !== 24'(m[2*NC + i])) fail("Ez", dut.g_y[ty].g_x[tx].u.g_f[2].e[a], m[2*NC + i]);
          if (dut.g_y[ty].g_x[tx].u.g_f[0].h[a] !== 24'(m[3*NC + i])) fail("Hx", dut.g_y[ty].g_x[tx].u.g_f[0].h[a], m[3*NC + i]);
          if (dut.g_y[ty].g_x[tx].u.g_f[1].h[a] !== 24'(m[4*NC + i])) fail("Hy", dut.g_y[ty].g_x[tx].u.g_f[1].h[a], m[4*NC + i]);
          if (dut.g_y[ty].g_x[tx].u.g_f[2].h[a] !== 24'(m[5*NC + i])) fail("Hz", dut.g_y[ty].g_x[tx].u.g_f[2].h[a], m[5*NC + i]);
        end
    end
  end
  task full_size(input integer steps);
    begin
      tables(1); waveform(20);
      for (int i = 0; i < NC; i++) mt[i] = rnd(32);
      for (int i = 0; i < 6*NC; i++) m[i] = srnd(23);
      @(posedge clk); -> preset; #1; @(posedge clk);
      cmd(4, 2, NX - 6, NY - 7, NZ - 2, 0);
      for (int i = 0; i < 8; i++) cmd(5, i % 6, i < 4 ? rnd(NX) : NX - 1, i < 4 ? rnd(NY) : NY - 1, rnd(NZ), 128 + i);
      cmd(6, 0, 0, 0, 0, steps); drain;
      -> check; #1;
      for (int i = 0; i < 300; i++) cmd(7, rnd(6), rnd(NX), rnd(NY), rnd(NZ), 0);
      for (int i = 0; i < 100; i++) cmd(0, rnd(6), rnd(NX), rnd(NY), rnd(NZ), srnd(23));
      for (int i = 0; i < 100; i++) cmd(1, 0, rnd(NX), rnd(NY), rnd(NZ), rnd(32));
      cmd(6, 0, 0, 0, 0, 1); drain;
      -> check; #1;
    end
  endtask

  task begin_run; begin run = 1; reset; end endtask
  task summary;
    begin
      repeat (5) @(posedge clk);
      run = 0;
      $display("%m: grid %0d x %0d x %0d, %0d steps, %0d probe values, %0d reads, %0d source additions, %0d saturations, %0d resets, %0d clocks with a full output, %0d resets with a saturation under way, %0d errors",
               NX, NY, NZ, n_step, n_probe, n_read, n_src, n_sat, n_rst, n_full, n_late, errors);
    end
  endtask
endmodule

module tb_fdtd_maxwell;
  fx_harness #(.PX(2), .PY(3), .LZ(3)) a ();
  fx_harness #(.PX(4), .PY(4), .LZ(4)) b ();
  fx_harness #(.PX(32), .PY(2), .LZ(3)) c ();
  fx_harness #(.PX(2), .PY(32), .LZ(3)) e ();
  fx_harness #(.PX(2), .PY(2), .LZ(8)) f ();
  fx_harness #(.PX(16), .PY(20), .LZ(6)) d ();
  initial begin
    a.begin_run; a.random_runs(32); a.speed; a.long_run; a.cavity(0, 1, 0, 400); a.cavity(2, 0, 1, 400); a.resets(150, 7); a.offered;
    a.outside; a.order; a.limits; a.long_count; a.saturated_resets; a.sweep_resets; a.past_wave; a.summary;
    b.begin_run; b.random_runs(3); b.cavity(1, 0, 2, 200); b.layers(150, 5); b.summary;
    c.begin_run; c.random_runs(3); c.outside; c.summary;
    e.begin_run; e.random_runs(3); e.outside; e.summary;
    f.begin_run; f.random_runs(2); f.summary;
    d.begin_run; d.full_size(2); d.summary;
    if (a.errors + b.errors + c.errors + d.errors + e.errors + f.errors == 0) $display("PASS");
    else $display("FAIL %0d errors", a.errors + b.errors + c.errors + d.errors + e.errors + f.errors);
    $finish;
  end
  initial begin #2000000000; $display("FAIL timeout"); $finish; end
endmodule
