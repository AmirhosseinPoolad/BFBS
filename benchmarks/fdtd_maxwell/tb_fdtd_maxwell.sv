// Self-checking testbench for fdtd_maxwell.
//  - Model: the whole grid in plain arrays; a step first computes all H, then all E, cell by cell from the equations in
//    the header with 64-bit integers. Probe values are predicted per step, all fields are compared after each run.
//  - Analytic: a standing wave of the closed grid is set as initial field. In exact arithmetic the leapfrog scheme
//    multiplies it by cos(w n), sin^2(w/2) = db^2 (sin^2(kx/2) + sin^2(ky/2) + sin^2(kz/2)). This does not use the model.
//  - Absorbing layers: energy left after a pulse, with and without the layers.
//  - Fields that a command does not use carry random values, and so does the command port between commands.
// The ordinary run (scripts/sim.sh) is short: most fields are set and compared directly in the memories (direct = 1), the port
// is used for everything at least once per size. With FDTD_MAXWELL_EXTENDED defined the long sequence runs instead:
// 2052 steps in a row, a reset at every clock of a step, all fields through the port at each size but the default one,
// absorbing layers at 16 x 16 x 16. The tasks fine and coordinates are part of both.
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
  // One new value. live[i] = 0 promises that cell i and its neighbours are zero, so that it can be skipped (wide)
  reg  live [0:NC-1];
  initial for (int i = 0; i < NC; i++) live[i] = 1;
  longint v;
  task clip;
    begin v = (v > 0) ? 8388607 : -8388608; mof = 1; n_sat = n_sat + 1; end
  endtask
  task model_step;
    integer i, k, j, a, b, e0, e1, e2, h0, h1, h2;
    begin
      // H from E at +1: E is not changed in this loop, so H can be written in place
      i = 0;
      for (int y = 0; y < NY; y++) for (int x = 0; x < NX; x++) for (int z = 0; z < NZ; z++) begin
        if (live[i]) begin
          a = ca[32 + mt[i]]; b = cb[32 + mt[i]];
          e0 = m[i]; e1 = m[NC+i]; e2 = m[2*NC+i];
          // curl E, a neighbour outside the grid is 0
          v = 0; if (z < NZ-1) v = m[NC+i+1];     v = v - e1 + e2; if (y < NY-1) v = v - m[2*NC+i+NX*NZ];
          v = (v*b + longint'(m[3*NC+i])*a + 32768) >>> 16;
          if (v > 8388607 || v < -8388608) clip;
          m[3*NC+i] = v;
          v = 0; if (x < NX-1) v = m[2*NC+i+NZ];  v = v - e2 + e0; if (z < NZ-1) v = v - m[i+1];
          v = (v*b + longint'(m[4*NC+i])*a + 32768) >>> 16;
          if (v > 8388607 || v < -8388608) clip;
          m[4*NC+i] = v;
          v = 0; if (y < NY-1) v = m[i+NX*NZ];    v = v - e0 + e1; if (x < NX-1) v = v - m[NC+i+NZ];
          v = (v*b + longint'(m[5*NC+i])*a + 32768) >>> 16;
          if (v > 8388607 || v < -8388608) clip;
          m[5*NC+i] = v;
        end
        i = i + 1;
      end
      // E from H at -1, and the source
      i = 0;
      for (int y = 0; y < NY; y++) for (int x = 0; x < NX; x++) for (int z = 0; z < NZ; z++) begin
        j = 0;
        if (sc >= 0 && mstep < 1024 && (z == sz || sm[2]) && (x == sx || sm[0]) && (y == sy || sm[1])) begin j = wv[mstep]; n_src = n_src + 1; end
        if (live[i] || j != 0) begin
          a = ca[mt[i]]; b = cb[mt[i]];
          h0 = m[3*NC+i]; h1 = m[4*NC+i]; h2 = m[5*NC+i];
          v = h2; v = v - h1; if (y > 0) v = v - m[5*NC+i-NX*NZ]; if (z > 0) v = v + m[4*NC+i-1];
          v = (v*b + longint'(m[i])*a + 32768) >>> 16;      if (sc == 0) v = v + j;
          if (v > 8388607 || v < -8388608) clip;
          m[i] = v;
          v = h0; v = v - h2; if (z > 0) v = v - m[3*NC+i-1]; if (x > 0) v = v + m[5*NC+i-NZ];
          v = (v*b + longint'(m[NC+i])*a + 32768) >>> 16;   if (sc == 1) v = v + j;
          if (v > 8388607 || v < -8388608) clip;
          m[NC+i] = v;
          v = h1; v = v - h0; if (x > 0) v = v - m[4*NC+i-NZ]; if (y > 0) v = v + m[3*NC+i-NX*NZ];
          v = (v*b + longint'(m[2*NC+i])*a + 32768) >>> 16; if (sc == 2) v = v + j;
          if (v > 8388607 || v < -8388608) clip;
          m[2*NC+i] = v;
        end
        i = i + 1;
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
  integer waits, nseed = 99;
  function automatic integer noise(input integer keep, input integer v);   // v in the low bits, random above
    noise = (v & ((1 << keep) - 1)) | ($random(nseed) << keep);
  endfunction
  task idle_port;                                // nothing of this may be taken
    begin
      cmd_valid <= 0; cmd_op <= 3'(noise(0, 0)); cmd_sel <= 3'(noise(0, 0)); cmd_x <= 7'(noise(0, 0)); cmd_y <= 7'(noise(0, 0));
      cmd_z <= LZ'(noise(0, 0)); cmd_data <= 24'(noise(0, 0));
    end
  endtask
  task cmd(input integer op, sel, x, y, z, data);
    begin
      if (data > 8388607 || data < -8388608) fail("bench: data beyond 24 bits", data, 0);
      if (dirty && (op < 2 || op > 5)) flush;
      cmd_valid <= 1; cmd_op <= 3'(op); cmd_sel <= 3'(sel); cmd_x <= 7'(x); cmd_y <= 7'(y); cmd_z <= LZ'(z); cmd_data <= 24'(data);
      case (op)                                  // unused fields and bits
        1: begin cmd_sel <= 3'(noise(0, 0)); cmd_data <= 24'(noise(5, data)); end
        2: begin cmd_sel <= 3'(noise(2, sel)); cmd_x <= 7'(noise(5, x)); cmd_y <= 7'(noise(0, 0)); cmd_z <= LZ'(noise(0, 0)); cmd_data <= 24'(noise(18, data)); end
        3: begin cmd_sel <= 3'(noise(0, 0)); cmd_x <= 7'(noise(5, x)); cmd_y <= 7'(noise(5, y)); cmd_z <= LZ'(noise(0, 0)); end
        4: cmd_data <= 24'(noise(3, data));
        5: cmd_data <= 24'((noise(0, 0) << 8) | (data & 247) | (noise(0, 0) & 8));
        6: begin cmd_sel <= 3'(noise(1, sel)); cmd_x <= 7'(noise(0, 0)); cmd_y <= 7'(noise(0, 0)); cmd_z <= LZ'(noise(0, 0)); end
        7: cmd_data <= 24'(noise(0, 0));
        default: ;
      endcase
      @(posedge clk); waits = 0;
      while (!cmd_ready) begin
        waits = waits + 1;
        if (waits > (direct ? 200000 : 3000000)) begin fail("command not taken", op, 0); $display("FAIL"); $finish; end
        @(posedge clk);
      end
      idle_port;
      case (op)
        0: if (sel < 6 && x < NX && y < NY) m[sel*NC + at(x, y, z)] = data;
        1: if (x < NX && y < NY) mt[at(x, y, z)] = data & 31;
        2: if (sel[0]) cb[(sel[1] ? 32 : 0) + x % 32] = data; else ca[(sel[1] ? 32 : 0) + x % 32] = data;
        3: wv[(y % 32)*32 + x % 32] = data;
        4: begin sc = sel < 3 ? sel : -1; sx = x; sy = y; sz = z; sm = data & 7; end
        5: begin px[data & 7] = x; py[data & 7] = y; pz[data & 7] = z; pc[data & 7] = sel; np = (data >> 4) & 15; if (np > 8) np = 8; end
        6: begin
          if (sel[0]) begin for (int i = 0; i < 6*NC; i++) m[i] = 0; mstep = 0; mof = 0; mixed = 0; end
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
      while ((er != ew || busy) && waits < (direct ? 200000 : 3000000)) begin @(posedge clk); waits = waits + 1; end
      if (overflow !== 1'(mof)) fail("overflow flag", overflow, mof);
      repeat (20) @(posedge clk);
      if (er != ew) fail("outputs missing", er, ew);
      if (out_valid !== 1'b0) fail("output left", 1, 0);
    end
  endtask
  // direct = 1: fields and materials are set and compared in the memories
  event   preset, check;
  integer direct = 0, dirty = 0, mixed = 0;      // mixed: a run was cut off, the fields are not known
  task settle;                                   // the model is about to be changed by hand: compare first what is there
    if (!dirty) begin drain; if (!mixed) begin -> check; #1; end dirty = 1; end
  endtask
  task flush;                                    // model to memories
    begin @(posedge clk); -> preset; #1; dirty = 0; mixed = 0; @(posedge clk); end
  endtask
  task put(input integer c, x, y, z, v);
    if (direct) begin settle; m[c*NC + at(x, y, z)] = v; end else cmd(0, c, x, y, z, v);
  endtask
  task put_mat(input integer x, y, z, v);
    if (direct) begin settle; mt[at(x, y, z)] = v & 31; end else cmd(1, 0, x, y, z, v);
  endtask
  task compare;                                  // every field of every cell through the read port, or in the memories
    if (direct) begin
      if (dirty) flush;
      drain; -> check; #1;
      for (int i = 0; i < 24; i++) cmd(7, i % 6, rnd(NX), rnd(NY), rnd(NZ), 0);
      drain;
    end else begin
      for (int c = 0; c < 6; c++) for (int y = 0; y < NY; y++) for (int x = 0; x < NX; x++) for (int z = 0; z < NZ; z++)
        cmd(7, c, x, y, z, 0);
      drain;
    end
  endtask
  // states that a reset has met, counted in the clock of the reset
  localparam int NS = 25;                       // 13..24: registers of the reset lists away from their reset value
  integer met [0:NS-1];
  initial for (int i = 0; i < NS; i++) met[i] = 0;
  task count_state;
    begin
      case (dut.state)
        dut.IDLE:  met[0] = met[0] + 1;
        dut.CLEAR: met[1] = met[1] + 1;
        dut.SWEEP: if (dut.phase) met[3] = met[3] + 1; else met[2] = met[2] + 1;
        dut.DRAIN: if (dut.phase) met[5] = met[5] + 1; else met[4] = met[4] + 1;
        default:   if (dut.pi == dut.np) met[8] = met[8] + 1; else if (dut.room) met[6] = met[6] + 1; else met[7] = met[7] + 1;
      endcase
      if (dut.rv != 0) met[9] = met[9] + 1;
      if (dut.fill == 16) met[10] = met[10] + 1;
      if (dut.state == dut.IDLE && dut.tail != 0) met[11] = met[11] + 1;
      if (overflow) met[12] = met[12] + 1;
      if (dut.phase)       met[13] = met[13] + 1;
      if (dut.cnt != 0)    met[14] = met[14] + 1;
      if (dut.step != 0)   met[15] = met[15] + 1;
      if (dut.s_comp != 0) met[16] = met[16] + 1;
      if (dut.np != 0)     met[17] = met[17] + 1;
      if (dut.v != 0)      met[18] = met[18] + 1;
      if (dut.tail != 0)   met[19] = met[19] + 1;
      if (dut.wp != 0)     met[20] = met[20] + 1;
      if (dut.rp != 0)     met[21] = met[21] + 1;
      if (dut.fill != 0)   met[22] = met[22] + 1;
      if (dut.cred != 0)   met[23] = met[23] + 1;
      if (dut.quiet != '1) met[24] = met[24] + 1;
    end
  endtask
  task reset;
    begin rst <= 1; idle_port; @(posedge clk); count_state; rst <= 0; n_rst = n_rst + 1; sc = -1; np = 0; mstep = 0; mof = 0; er = 0; ew = 0; end
  endtask

  task all_fields(input integer bits);
    for (int c = 0; c < 6; c++) for (int y = 0; y < NY; y++) for (int x = 0; x < NX; x++) for (int z = 0; z < NZ; z++)
      put(c, x, y, z, srnd(bits));
  endtask
  task all_materials;
    for (int y = 0; y < NY; y++) for (int x = 0; x < NX; x++) for (int z = 0; z < NZ; z++) put_mat(x, y, z, srnd(24));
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
      tables(1); all_materials; waveform(20); all_fields(20); drain; if (dirty) flush;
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
      for (int r = 0; r < (direct ? 28 : 42); r++) begin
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
        if (direct && i % 6 != 0) begin reset; settle; for (int j = 0; j < 6*NC; j++) m[j] = 0; end   // the same, sooner
        else cmd(6, 1, 0, 0, 0, 0);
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
      tables(1); all_materials; all_fields(20); probes(0); drain; if (dirty) flush;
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
        put_mat(x, y, z, 3);
        put(0, x, y, z, $rtoi($floor(0.5 + ax*$sin(kx*(x+1))*$cos(ky*(y+0.5))*$cos(kz*(z+0.5)))));
        put(1, x, y, z, $rtoi($floor(0.5 + ay*$cos(kx*(x+0.5))*$sin(ky*(y+1))*$cos(kz*(z+0.5)))));
        put(2, x, y, z, $rtoi($floor(0.5 + az*$cos(kx*(x+0.5))*$cos(ky*(y+0.5))*$sin(kz*(z+1)))));
      end
      // H half a step before: half of what one step from H = 0 gives, with the opposite sign
      for (int y = 0; y < NY; y++) for (int x = 0; x < NX; x++) for (int z = 0; z < NZ; z++) begin
        put(3, x, y, z, -(((g(1,x,y,z+1) - g(1,x,y,z)) - (g(2,x,y+1,z) - g(2,x,y,z))) >>> 2));
        put(4, x, y, z, -(((g(2,x+1,y,z) - g(2,x,y,z)) - (g(0,x,y,z+1) - g(0,x,y,z))) >>> 2));
        put(5, x, y, z, -(((g(0,x,y+1,z) - g(0,x,y,z)) - (g(1,x+1,y,z) - g(1,x,y,z))) >>> 2));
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
  task layers(input integer steps, thick, input real loss = 0.22, input integer mid = 20);
    real en [0:1];
    integer d, k;
    begin
      cmd(5, 7, 0, 0, 0, 0);
      for (int i = 0; i < (direct ? 64 : 1024); i++)
        cmd(3, 0, i % 32, i / 32, 0, (i < 2*mid) ? $rtoi(400000.0*$sin((i - mid)*0.42)*$exp(-(((i - mid)*20.0/mid/7.0)**2))) : 0);
      for (int i = 0; i <= thick; i++) begin     // material i: loss (i/thick)^2, the same for E and H
        s = loss*(1.0*i/thick)**2;
        for (int j = 0; j < 4; j++) cmd(2, j, i, 0, 0, $rtoi(65536.0*(j[0] ? 0.5 : 1.0 - s)/(1.0 + s)));
      end
      for (int p = 0; p < 2; p++) begin
        for (int y = 0; y < NY; y++) for (int x = 0; x < NX; x++) for (int z = 0; z < NZ; z++) begin
          k = 0;
          d = x; if (NX - 1 - x < d) d = NX - 1 - x; if (y < d) d = y; if (NY - 1 - y < d) d = NY - 1 - y;
          if (z < d) d = z; if (NZ - 1 - z < d) d = NZ - 1 - z;
          if (p == 1 && d < thick) k = thick - d;
          put_mat(x, y, z, k);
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

  // ---------------------------------------------------------------- memories set and compared directly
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
          if (dut.g_y[ty].g_x[tx].u.x_y[a] !== 24'(m[0*NC + i])) fail("copy x_y of E", dut.g_y[ty].g_x[tx].u.x_y[a], m[0*NC + i]);
          if (dut.g_y[ty].g_x[tx].u.x_y[16*NZ + a] !== 24'(m[3*NC + i])) fail("copy x_y of H", dut.g_y[ty].g_x[tx].u.x_y[16*NZ + a], m[3*NC + i]);
          if (dut.g_y[ty].g_x[tx].u.y_x[a] !== 24'(m[1*NC + i])) fail("copy y_x of E", dut.g_y[ty].g_x[tx].u.y_x[a], m[1*NC + i]);
          if (dut.g_y[ty].g_x[tx].u.y_x[16*NZ + a] !== 24'(m[4*NC + i])) fail("copy y_x of H", dut.g_y[ty].g_x[tx].u.y_x[16*NZ + a], m[4*NC + i]);
          if (dut.g_y[ty].g_x[tx].u.z_x[a] !== 24'(m[2*NC + i])) fail("copy z_x of E", dut.g_y[ty].g_x[tx].u.z_x[a], m[2*NC + i]);
          if (dut.g_y[ty].g_x[tx].u.z_x[16*NZ + a] !== 24'(m[5*NC + i])) fail("copy z_x of H", dut.g_y[ty].g_x[tx].u.z_x[16*NZ + a], m[5*NC + i]);
          if (dut.g_y[ty].g_x[tx].u.z_y[a] !== 24'(m[2*NC + i])) fail("copy z_y of E", dut.g_y[ty].g_x[tx].u.z_y[a], m[2*NC + i]);
          if (dut.g_y[ty].g_x[tx].u.z_y[16*NZ + a] !== 24'(m[5*NC + i])) fail("copy z_y of H", dut.g_y[ty].g_x[tx].u.z_y[16*NZ + a], m[5*NC + i]);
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

  // ---------------------------------------------------------------- the ordinary run
  task need(input integer got, least, input [8*32-1:0] what);
    if (got < least) fail(what, got, least);
  endtask

  // Fields and coefficients at the ends of their ranges: the largest curls, products and sums of both signs
  task extremes(input integer n);
    for (int r = 0; r < n; r++) begin
      for (int k = 0; k < 32; k++) for (int j = 0; j < 4; j++) cmd(2, j, k, 0, 0, rnd(2) ? 131071 : -131072);
      all_materials;
      for (int c = 0; c < 6; c++) for (int y = 0; y < NY; y++) for (int x = 0; x < NX; x++) for (int z = 0; z < NZ; z++)
        put(c, x, y, z, rnd(2) ? 8388607 : -8388608);
      for (int i = 0; i < 4; i++) cmd(3, 0, (mstep + i) % 32, (mstep + i) / 32, 0, i[0] ? 8388607 : -8388608);
      cmd(4, r % 3, 0, 0, 0, 7);
      cmd(6, 0, 0, 0, 0, 1 + r % 2);
      compare;
    end
  endtask

  // The waveform at step numbers around every power of two, its end, and step numbers that would start it again. The step
  // number is set by assignment; the extended run gets there step by step.
  task wave_ends;
    begin
      tables(1); waveform(18); cmd(4, 1, NX/2, 1, 2, 0); probes(1); cmd(6, 1, 0, 0, 0, 0);
      for (int k = 3; k <= 9; k++) begin
        drain; dut.step = 11'((1 << k) - 1); mstep = (1 << k) - 1;
        cmd(6, 0, 0, 0, 0, 2);
      end
      drain; dut.step = 11'd1022; mstep = 1022;
      cmd(6, 0, 0, 0, 0, 4); compare;            // two samples, then none
      if (dut.step !== 11'd1024) fail("step number after the end", dut.step, 1024);
      dut.step = 11'd2046;
      cmd(6, 0, 0, 0, 0, 4); compare;
      cmd(6, 1, 0, 0, 0, 2); compare;            // a clearing starts the waveform again
    end
  endtask

  // A run is cut off by a reset d clocks after it was taken, then the next use is checked.
  // pre: reads waiting in the output buffer, which is blocked if there are any
  integer n_cut = 0;
  task cut(input integer d, clearing, pre);
    begin
      cmd(4, n_cut % 3, 0, 0, 0, 7); probes(8);
      if (pre > 0) begin stall = 100; @(posedge clk); for (int i = 0; i < pre; i++) cmd(7, i % 6, rnd(NX), rnd(NY), rnd(NZ), 0); end
      cmd_valid <= 1; cmd_op <= 6; cmd_sel <= 3'(clearing); cmd_data <= 24'd9;
      @(posedge clk); while (!cmd_ready) @(posedge clk);
      idle_port;
      checking = 0; mixed = 1;        // the tags of the probes are checked, the values not
      if (pre == 0) for (int i = 0; i < 200; i++) e_tag[(er + i) % 4096] = 8 + i % 8;
      repeat (d) begin @(posedge clk); if (pre == 0) ew = er + 100; end
      reset; checking = 1; stall = 0;
      if (n_cut % 3 == 0) begin                  // at once a clearing run: no source, no probe
        if (n_cut % 6 == 0) cmd(6, 1, 0, 0, 0, 1);
        else begin settle; for (int j = 0; j < 6*NC; j++) m[j] = 0; cmd(6, 0, 0, 0, 0, 1); end   // stay zero without one
      end else begin
        if (n_cut % 3 == 1) begin                // at once new values: not overwritten by updates under way
          for (int i = 0; i < 12; i++) cmd(0, i % 6, i % NX, (5*i) % NY, i % NZ, 77 + i);
          for (int i = 0; i < 12; i++) cmd(7, i % 6, i % NX, (5*i) % NY, i % NZ, 0);
          drain;
        end else repeat (14) begin               // nothing arrives late
          @(posedge clk); #1;
          if (busy !== 1'b0 || overflow !== 1'b0 || out_valid !== 1'b0) fail("status after reset", {busy, overflow, out_valid}, 0);
        end
        all_fields(20); probes(4); cmd(4, n_cut % 3, rnd(NX), rnd(NY), rnd(NZ), rnd(8));
        cmd(6, 0, 0, 0, 0, 1);                   // not cleared: starts with sample 0
      end
      drain; -> check; #1;
      n_cut = n_cut + 1;
    end
  endtask
  task cuts;
    begin
      tables(1); all_materials; waveform(20); flush;
      for (int d = 0; d < STEP + 26; d++)        // every clock near a change of state, some between them
        if (d < 5 || (d > 16*NZ - 3 && d < 16*NZ + 14) || (d > STEP - 14 && d < STEP + 13) || d % 50 == 0) cut(d, 0, 0);
      for (int d = 0; d < 2*16*NZ + 8; d++) if (d < 3 || d > 2*16*NZ - 4 || d % 100 == 0) cut(d, 1, 0);
      for (int d = 0; d < 3; d++) cut(STEP + 5 + 9*d, 0, 12);                    // stopped by a full output
      for (int d = 0; d < 6; d++) begin          // after the end of a clearing, while busy is still high
        cmd(6, 1, 0, 0, 0, 0); repeat (2*16*NZ + d) @(posedge clk); reset;
        repeat (4) begin @(posedge clk); #1; if (busy !== 1'b0) fail("busy after reset", busy, 0); end
      end
      for (int d = 0; d < 9; d++) begin          // reads on their way, the output blocked
        stall = 100; @(posedge clk);
        for (int i = 0; i < 10 + d % 7; i++) cmd(7, i % 6, rnd(NX), rnd(NY), rnd(NZ), 0);
        repeat (d) @(posedge clk);
        reset; stall = 0;
        repeat (9) begin @(posedge clk); #1; if (out_valid !== 1'b0) fail("read after reset", 1, 0); end
        for (int i = 0; i < 18; i++) cmd(7, i % 6, rnd(NX), rnd(NY), rnd(NZ), 0);
        drain;
      end
    end
  endtask

  // A command in every clock of a run, a clearing and the probes: none is taken
  task offers;
    begin
      tables(1); all_materials; waveform(20); all_fields(20);
      for (int r = 0; r < 4; r++) begin
        cmd(4, r % 3, rnd(NX), rnd(NY), rnd(NZ), r); probes(3);
        cmd(6, r % 2, 0, 0, 0, 2);
        repeat (2*(STEP + 3) - 3 + (r % 2)*32*NZ) begin
          idle_port; cmd_valid <= 1;
          if (rnd(2)) begin cmd_x <= 7'(mstep % 32 + rnd(4)); cmd_y <= 7'(mstep / 32); end    // the samples used next
          @(posedge clk); #1;
          if (cmd_ready !== 1'b0) fail("ready in a run", cmd_ready, 0);
        end
        idle_port; drain;
        cmd(6, 0, 0, 0, 0, 2); compare;          // tables, materials, samples, source and probes as before
      end
    end
  endtask

  // Reset while most values saturate: no late flag
  task saturated_cuts;
    begin
      for (int k = 0; k < 32; k++) for (int j = 0; j < 4; j++) cmd(2, j, k, 0, 0, j[0] ? 65536 + rnd(65536) : 131071);
      all_materials; all_fields(24); probes(0); cmd(6, 0, 0, 0, 0, 2); drain;
      for (int d = 0; d < STEP + 20; d += (d < 25) ? 1 : 25) begin
        cmd_valid <= 1; cmd_op <= 6; cmd_sel <= 0; cmd_data <= 24'd3;
        @(posedge clk); while (!cmd_ready) @(posedge clk);
        idle_port; mixed = 1;
        repeat (d) @(posedge clk);
        reset;
        #1; if (|dut.orow || |dut.of) n_late = n_late + 1;
        repeat (14) begin
          @(posedge clk); #1;
          if (busy !== 1'b0 || overflow !== 1'b0 || out_valid !== 1'b0) fail("late after reset", {busy, overflow, out_valid}, 0);
        end
      end
      need(n_late, 10, "resets, saturation under way");
      cmd(6, 1, 0, 0, 0, 0); compare;
    end
  endtask

  // The largest sizes and the default size: grid coordinates, tile select, faces, full output, one reset, last tile
  integer sparse = 0;
  function automatic integer plane(input integer z);    // planes with values: the two ends and the middle
    plane = !sparse || z == 0 || z == NZ/2 - 1 || z == NZ/2 || z == NZ - 1;
  endfunction
  function automatic integer some_z(input integer dummy);
    do some_z = rnd(NZ); while (!plane(some_z));
  endfunction
  // Part of an E half step, by assignment to phase and counter: only the cells vis[0..n-1] of every tile and the last one are
  // updated. H is zero in the whole grid, so that they become ca*E + J.
  integer vis [0:31];
  task visit(input integer al);
    integer x, y, z, i;
    for (int gy = 0; gy < PY; gy++) for (int gx = 0; gx < PX; gx++) begin
      x = 4*gx + (al / NZ) % 4; y = 4*gy + al / NZ / 4; z = al % NZ; i = at(x, y, z);
      for (int c = 0; c < 3; c++) begin
        v = (longint'(m[c*NC + i])*ca[mt[i]] + 32768) >>> 16;
        if (c == sc && (x == sx || sm[0]) && (y == sy || sm[1]) && (z == sz || sm[2])) begin v = v + wv[mstep]; n_src = n_src + 1; end
        if (v > 8388607 || v < -8388608) clip;
        m[c*NC + i] = v;
      end
    end
  endtask
  task part_step(input integer n);
    begin
      if (dirty) flush;
      cmd_valid <= 1; cmd_op <= 6; cmd_sel <= 0; cmd_data <= 1;
      @(posedge clk); while (!cmd_ready) @(posedge clk);
      idle_port;
      for (int i = 0; i < n; i++) visit(vis[i]);
      visit(16*NZ - 1); mstep = mstep + 1;
      for (int p = 0; p < np; p++) begin expect_out(8 + p, pc[p] < 6 ? g(pc[p], px[p], py[p], pz[p]) : 0); n_probe = n_probe + 1; end
      #1; dut.phase = 1;
      for (int i = 0; i < n; i++) begin dut.cnt = vis[i]; @(posedge clk); #1; end
      dut.cnt = 16*NZ - 1;
    end
  endtask
  // the source cell of the command before, and the cells whose address in the tile differs from it in one bit
  task source_step;
    integer n, l, o;
    begin
      l = ((sy % 4)*4 + sx % 4)*NZ + sz; n = 0;
      for (int b = -1; b < LZ + 4; b++) begin
        o = (b < 0) ? l : l ^ (1 << b);
        if (o != 16*NZ - 1) begin vis[n] = o; n = n + 1; end
      end
      part_step(n);
    end
  endtask
  // Every bit of the coordinates of source, probe and read decided alone, as 0 and as 1, inside and outside the grid; line
  // sources; the overflow flag from the first tile and from one inside. Leaves H zero.
  function automatic integer one_bit(input integer k, n);   // the k-th single bit below n, cyclic
    one_bit = 1 << (k % $clog2(n));
  endfunction
  task coordinates(input integer zero);          // zero = 0: the fields are known to be zero
    integer x, y, z, k, last, in, ox, oy;
    begin
      if (zero && NC < 100000) begin cmd(6, 1, 0, 0, 0, 0); drain; -> check; #1; end
      else if (zero) begin drain; dirty = 1; for (int i = 0; i < 6*NC; i++) m[i] = 0; flush; end
      reset; probes(8);
      in = $clog2(NX); if ($clog2(NY) > in) in = $clog2(NY); if (LZ > in) in = LZ;    // one bit of x, y and z at a time
      ox = 7 - $clog2(NX); oy = 7 - $clog2(NY); last = in + ox + oy + 5;                 // then one bit outside
      for (int i = 0; i < last; i++) cmd(3, 0, i, 0, 0, 8388607 - 4099*i);
      for (int pass = 0; pass < 2; pass++) begin
        for (k = 0; k < last; k++) begin
          x = (k < in) ? one_bit(k, NX) : (k < in + ox) ? (1 << $clog2(NX)) << (k - in) : 0;
          y = (k < in) ? one_bit(k, NY) : (k >= in + ox && k < in + ox + oy) ? (1 << $clog2(NY)) << (k - in - ox) : 0;
          z = (k < in) ? one_bit(k, NZ) : 0;
          case (k - in - ox - oy)                // 4: the first cell
            0: begin x = NX - 1; y = NY - 1; z = NZ - 1; end
            1: begin x = 23 % NX; y = 47 % NY; z = NZ - 2; end              // line in x
            2: begin x = 43 % NX; y = 23 % NY; z = NZ - 3; end              // line in y
            3: begin x = 23 % NX; y = 47 % NY; z = NZ - 4; end
            default: ;
          endcase
          if (pass == 0) begin
            cmd(4, k % 3, x, y, z, (k == last - 4) ? 1 : (k == last - 3) ? 2 : 0);
            cmd(5, k % 3, x, y, z, ((k % 8 == 7 || k == last - 1) ? 128 : 0) + k % 8);   // all read after every eighth
            source_step;
          end else cmd(7, k % 3, x, y, z, 0);
        end
        drain;                                   // no value was saturated
      end
      for (int i = 0; i < 2; i++) begin          // the same source once more: one saturation in one tile
        reset; k = i ? last - 2 : last - 1;
        cmd(4, k % 3, i ? 23 % NX : 0, i ? 47 % NY : 0, i ? NZ - 4 : 0, 0);
        source_step; drain;
        if (!mof) fail("bench: one saturation", mof, 1);
      end
      -> check; #1;
    end
  endtask

  // Every bit of the number of steps: loaded, counted down, and enough by itself to go on, after a step and after a clearing.
  // Phase and counter are moved to the end of the step or the clearing by assignment.
  task counts;
    integer n;
    begin
      tables(1); all_materials; drain; if (dirty) flush; mixed = 1; reset;
      for (int k = 0; k < 24; k++) for (int j = 0; j < 3; j++) begin
        n = (1 << k) + (j == 1);
        cmd_valid <= 1; cmd_op <= 6; cmd_sel <= (j == 2); cmd_data <= 24'(n);
        @(posedge clk); if (cmd_ready !== 1'b1) fail("ready after reset", cmd_ready, 1);
        idle_port; #1;
        if (busy !== 1'b1 || dut.left !== 24'(n)) fail("steps left", dut.left, n);
        if (j == 2) dut.cnt = -1; else begin dut.phase = 1; dut.cnt = 16*NZ - 1; n = n - 1; end
        repeat (20) @(posedge clk);
        #1;
        if (dut.left !== 24'(n)) fail("steps left later", dut.left, n);
        if (busy !== (n != 0) || cmd_ready !== (n == 0)) fail("run goes on", busy, n != 0);
        reset;
      end
      all_fields(20); cmd(6, 0, 0, 0, 0, 1); compare;
    end
  endtask

  // One command of kind k that matters for a cell that a scan or a clearing meets first or last. smp: number of the sample
  task touch(input integer k, j, smp);
    integer x, y, z;
    begin
      case (j % 4)
        0:       begin x = NX - 1; y = NY - 1; z = NZ - 1; end
        1:       begin x = 0;      y = 0;      z = 0;      end
        2:       begin x = 3;      y = 3;      z = NZ - 1; end
        default: begin x = NX - 4; y = NY - 4; z = 0;      end
      endcase
      case (k)
        0, 1:       cmd(0, (j + 3*k) % 6, x, y, z, srnd(22));
        2:          cmd(1, 0, x, y, z, mt[at(x, y, z)] + 1 + rnd(30));
        3, 4, 5, 6: cmd(2, k - 3, mt[at(x, y, z)], 0, 0, k[0] ? 50000 + rnd(9000) : 36000 + rnd(9000));
        7:          cmd(3, 0, smp % 32, smp / 32, 0, srnd(22));
        8:          cmd(4, rnd(3), x, y, z, rnd(8));
        9:          for (int i = 0; i < 2; i++) cmd(5, (j + i) % 6, x, y, z, 32 + i);
        10:         cmd(7, j % 6, x, y, z, 0);
        default:    cmd(6, 0, 0, 0, 0, 1);
      endcase
    end
  endtask
  // Every kind of command in the clock before and after a reset, the first clock after a run and after a clearing, the last one
  // before a run and before a clearing. Memories keep what was written directly before a reset.
  task edges;
    integer n;
    begin
      tables(1); all_materials; waveform(20);
      for (int k = 0; k < 12; k++) begin
        all_fields(20); put_mat(0, 0, 0, k); put_mat(NX - 1, NY - 1, NZ - 1, k + 8);
        put_mat(3, 3, NZ - 1, k + 16); put_mat(NX - 4, NY - 4, 0, k + 24); flush;
        if (k < 11) touch(k, k, 0);              // a run before a reset: cuts
        reset; touch(k, k + 1, 1);
        if (k != 8) cmd(4, k % 3, rnd(NX), rnd(NY), rnd(NZ), 7);
        if (k != 9) probes(3);
        if (k < 7 || k > 9) touch(k, k + 2, 0);
        cmd(6, 0, 0, 0, 0, 1); touch(k, k + 3, 2); cmd(6, 0, 0, 0, 0, (k == 7) ? 2 : 1); compare;
        cmd(4, k % 3, 0, 0, 0, 7);
        touch(k, k + 1, 0); cmd(6, 1, 0, 0, 0, 0); touch(k, k, 1); cmd(6, 0, 0, 0, 0, 2); compare;
      end
      // a read, a write to the same cell and a read in consecutive clocks
      for (int c = 0; c < 6; c++) begin cmd(7, c, c, c, c, 0); cmd(0, c, c, c, c, srnd(24)); cmd(7, c, c, c, c, 0); end
      drain;
      // the second run d clocks after the first moment possible; commands are taken in the 4 clocks in which busy is still high
      probes(1);
      for (int d = 0; d < 6; d++) begin
        cmd(6, 0, 0, 0, 0, 1);
        if (d > 0) begin
          @(posedge clk); while (!cmd_ready) @(posedge clk);
          repeat (d - 1) @(posedge clk);
        end
        cmd(6, 0, 0, 0, 0, 1 + d % 2); compare;
      end
      for (int d = 0; d < 4; d++) begin          // after a run and after a clearing, a write and a read offered
        cmd(6, d / 2, 0, 0, 0, 1 - d / 2);
        cmd_op <= d[0] ? 3'd7 : 3'd0;
        @(posedge clk); while (!cmd_ready && busy) @(posedge clk);
        n = 0;
        while (busy && n < 20) begin
          if (cmd_ready !== 1'b1) fail("ready while still busy", cmd_ready, 1);
          n = n + 1; @(posedge clk);
        end
        if (n != 4) fail("clocks ready and busy", n, 4);
      end
      compare;
    end
  endtask

  // One saturation, in the cell written last: the flag is there when busy falls, stays in the next run, and does not
  // come back after a clearing that follows at once
  task last_flag;
    begin
      reset; probes(0);
      for (int k = 0; k < 32; k++) for (int j = 0; j < 4; j++) cmd(2, j, k, 0, 0, j[0] ? 0 : 131071);
      for (int i = 0; i < 8; i++) begin
        reset; settle; for (int j = 0; j < 6*NC; j++) m[j] = 0;
        flush; cmd(0, i % 3, NX - 1, NY - 1, NZ - 1, i[0] ? 4194336 : -4194337);
        cmd(6, 0, 0, 0, 0, 1);
        if (!mof) fail("bench: last cell", mof, 1);
        if (i == 6) cmd(6, 1, 0, 0, 0, 0);
        if (i == 7) begin cmd(0, 1, NX - 1, NY - 1, NZ - 1, 5); cmd(0, 0, NX - 1, NY - 1, NZ - 1, 5); cmd(6, 0, 0, 0, 0, 1); end
        drain;
      end
      // a saturation in the second step after a clearing sets the flag again
      cmd(3, 0, 0, 0, 0, 8000000); cmd(3, 0, 1, 0, 0, 8000000); cmd(4, 1, 3, 3, 3, 0); cmd(6, 1, 0, 0, 0, 2); drain;
      if (!mof) fail("bench: after a clearing", mof, 1);
      compare;
    end
  endtask

  // Any number of probes 0..15; writes with one bit of a coordinate set, inside and outside the grid
  task small_bits;
    integer x, y;
    begin
      for (int n = 0; n < 16; n++) begin probes(n); part_step(0); end
      all_fields(20);
      for (int i = 0; i < 15; i++) begin
        x = (i < 7) ? 1 << i : 0; y = (i >= 7 && i < 14) ? 1 << (i - 7) : 0;
        cmd(0, i % 6, x, y, i % NZ, srnd(20)); cmd(1, 0, x, y, (i + 3) % NZ, mt[at(x % NX, y % NY, (i + 3) % NZ)] + 1 + rnd(30));
      end
      cmd(6, 0, 0, 0, 0, 1); compare;
    end
  endtask
  task wide(input integer runs);
    integer x, y, z, sat0, n;
    begin
      for (int i = 0; i < NC; i++) mt[i] = 0;    // zeros at first, which simulates faster
      for (int i = 0; i < 6*NC; i++) m[i] = 0;
      flush;
      tables(1); coordinates(0);
      for (int i = 0; i < 4*runs; i++) cmd(3, 0, i, 0, 0, 8388607 - i);
      cmd_valid <= 1; cmd_op <= 6; cmd_sel <= 0; cmd_data <= 24'd5;              // cut off early
      @(posedge clk); while (!cmd_ready) @(posedge clk);
      idle_port; mixed = 1; repeat (30) @(posedge clk);
      if (busy !== 1'b1 || cmd_ready !== 1'b0) fail("status in a run", {busy, cmd_ready}, 2);
      reset;
      repeat (14) begin
        @(posedge clk); #1;
        if (busy !== 1'b0 || overflow !== 1'b0 || out_valid !== 1'b0 || cmd_ready !== 1'b1) fail("status after reset", {busy, overflow, out_valid, cmd_ready}, 1);
      end
      for (int r = 0; r < runs; r++) begin
        // No saturation but the one below. sparse: values only in some planes, zeros elsewhere, which simulates faster
        for (int i = 0; i < NC; i++) begin
          z = i % NZ;
          mt[i] = plane(z) ? rnd(32) : 0;
          for (int c = 0; c < 6; c++) m[c*NC + i] = plane(z) ? srnd(21) : 0;
          live[i] = plane(z) || plane(z - 1) || plane(z + 1) || ((i / NZ) % NX < 2 && i / NZ < 2*NX);  // port writes below
        end
        dirty = 1; sat0 = n_sat;
        // written through the port: each coordinate bit alone, all bits, cells outside the grid
        for (int i = 0; i < 60; i++) begin
          x = (i < 7) ? 1 << i : (i < 22) ? 0 : (i < 24) ? NX - 1 : rnd(i < 48 ? NX : 128);
          y = (i >= 7 && i < 14) ? 1 << (i - 7) : (i < 22) ? 0 : (i < 24) ? NY - 1 : rnd(i < 48 ? NY : 128);
          z = (i >= 14 && i < 14 + LZ) ? 1 << (i - 14) : (i < 22) ? 0 : (i < 24) ? NZ - 1 : some_z(0);
          cmd(0, i % 6, x, y, z, srnd(21)); cmd(1, 0, x, y, z, rnd(32));
          if (i % 3 == 0) cmd(0, 6 + i % 2, x, y, z, srnd(21));
        end
        // source at the last tile, where it saturates
        x = NX - 1 - rnd(4); y = NY - 1 - rnd(4); z = NZ - 1;
        cmd(0, r % 3, x, y, z, 4000000);
        cmd(4, r % 3, x, y, z, 0);
        for (int i = 0; i < 8; i++)
          case (i)
            0: cmd(5, r % 3, x, y, z, 128);
            1: cmd(5, 5, NX - 1, NY - 1, NZ - 1, 129);
            2: cmd(5, 3, 0, 0, 0, 130);
            3: cmd(5, 1, NX % 128, 0, 1, 131);   // outside unless NX = 128
            4: cmd(5, 2, 0, NY % 128, 1, 132);
            5: cmd(5, 7, 1, 1, 1, 133);
            default: cmd(5, 4 - 4*(i % 2), rnd(NX), rnd(NY), rnd(NZ), 128 + i);
          endcase
        stall = 100; @(posedge clk);             // 12 reads wait, the probes find room for four
        for (int i = 0; i < 12; i++) cmd(7, i % 6, (i < 6) ? NX - 1 - i : rnd(128), (i < 6) ? NY - 1 - i : rnd(128), rnd(NZ), 0);
        cmd(6, 0, 0, 0, 0, 1);
        n = 0; repeat (STEP + 30) begin @(posedge clk); if (dut.state !== dut.PROBE) n = n + 1; end
        if (n != STEP - 1) fail("clocks of a step", n, STEP - 1);
        if (dut.fill !== 5'd16) fail("output buffer full", dut.fill, 16);
        if (busy !== 1'b1 || dut.state !== dut.PROBE) fail("engine not stopped", busy, 1);
        if (overflow !== 1'b1 && r == 0) fail("overflow from the last tile", overflow, 1);
        if (r == 0) need(-n_sat, -1 - sat0, "one saturation, the last tile");
        stall = 30; drain; stall = 0; -> check; #1;
        for (int i = 0; i < 40; i++) cmd(7, i % 8, rnd(i < 30 ? NX : 128), rnd(i < 30 ? NY : 128), rnd(NZ), 0);
        for (int i = 0; i < 20; i++) begin
          x = (i < 7) ? 1 << i : (i < 14) ? 0 : rnd(NX); y = (i < 7) ? 0 : (i < 14) ? 1 << (i - 7) : rnd(NY); z = 1 << (i % LZ);
          cmd(7, i % 6, x, y, z, 0);
        end
        for (int i = 0; i < PX || i < PY; i++)   // from every row and every column of tiles
          cmd(7, i % 6, 4*(i % PX) + rnd(4), 4*(i % PY) + rnd(4), some_z(0), 0);
        drain;
      end
      for (int i = 0; i < NC; i++) live[i] = 1;
      // A clearing of nonzero values. At the default size its counter is moved twice: the first cells of E, the last of E and
      // the first of H, the last of H are cleared, all others keep their values
      if (NC < 100000) begin cmd(6, 1, 0, 0, 0, 0); drain; end
      else begin
        for (int i = 0; i < 6*NC; i++) m[i] = srnd(22) | 1;
        flush;
        cmd_valid <= 1; cmd_op <= 6; cmd_sel <= 1; cmd_data <= 0;
        @(posedge clk); while (!cmd_ready) @(posedge clk);
        idle_port;
        repeat (20) @(posedge clk);
        #1; x = dut.cnt; dut.cnt = 16*NZ - 10;
        repeat (20) @(posedge clk);
        #1; if (dut.cnt !== (LZ+5)'(16*NZ + 10)) fail("clearing from E to H", dut.cnt, 16*NZ + 10);
        dut.cnt = -20;
        if (x < 15) fail("clearing under way", x, 19);
        for (int i = 0; i < NC; i++) begin
          y = ((i / (NX*NZ)) % 4)*4 + (i / NZ) % 4; z = y*NZ + i % NZ;            // address in the tile
          for (int c = 0; c < 6; c++) if ((c < 3) ? z < x || z >= 16*NZ - 10 : z < 10 || z >= 16*NZ - 20) m[c*NC + i] = 0;
        end
        mstep = 0; mof = 0; drain;
      end
      -> check; #1;
    end
  endtask

  // A source or a probe command in the clock before a reset leaves nothing: a step with neither follows
  task before_reset;
    begin
      tables(1); waveform(20); all_fields(20);
      for (int k = 8; k < 10; k++) for (int c = 0; c < 3; c++) begin
        touch(k, k + c, 0); reset; cmd(6, 0, 0, 0, 0, 1); compare;
      end
    end
  endtask
  // The overflow flag from every row and every column of tiles: one saturation each time
  task flag_tiles;
    integer s0;
    begin
      drain; dirty = 1; for (int i = 0; i < 6*NC; i++) m[i] = 0;
      flush; tables(1); cmd(3, 0, 0, 0, 0, 8388607);
      for (int i = 0; i < PX || i < PY; i++) begin
        reset; s0 = n_sat;
        cmd(0, i % 3, 4*(i % PX) + i % 4, 4*(i % PY) + 3 - i % 4, i % NZ, 8000000);
        cmd(4, i % 3, 4*(i % PX) + i % 4, 4*(i % PY) + 3 - i % 4, i % NZ, 0);
        vis[0] = ((3 - i % 4)*4 + i % 4)*NZ + i % NZ; part_step(1); drain;
        if (!mof || n_sat != s0 + 1) fail("bench: one saturation in one tile", n_sat - s0, 1);
      end
      -> check; #1;
    end
  endtask
  task fine; begin counts; edges; last_flag; tables(1); coordinates(1); small_bits; end endtask
  task coverage;
    begin
      for (int i = 0; i < NS; i++) need(met[i], i < 13 ? 1 : 3, "resets in one of the states");
      need(n_full, 20, "clocks with a full output");
      need(n_sat, 1000, "saturations");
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
`ifdef FDTD_MAXWELL_EXTENDED
    a.begin_run; a.random_runs(32); a.speed; a.long_run; a.cavity(0, 1, 0, 400); a.cavity(2, 0, 1, 400); a.resets(150, 7); a.offered;
    a.outside; a.order; a.limits; a.long_count; a.saturated_resets; a.sweep_resets; a.past_wave; a.direct = 1; a.fine; a.before_reset; a.flag_tiles; a.summary;
    b.begin_run; b.random_runs(3); b.cavity(1, 0, 2, 200); b.layers(150, 5); b.direct = 1; b.tables(1); b.coordinates(1); b.flag_tiles; b.summary;
    c.begin_run; c.random_runs(1); c.direct = 1; c.random_runs(4); c.outside; c.tables(1); c.coordinates(1); c.flag_tiles; c.summary;
    e.begin_run; e.random_runs(1); e.direct = 1; e.random_runs(4); e.outside; e.tables(1); e.coordinates(1); e.flag_tiles; e.summary;
    f.begin_run; f.random_runs(2); f.direct = 1; f.tables(1); f.coordinates(1); f.flag_tiles; f.summary;
    d.begin_run; d.full_size(2); d.direct = 1; d.coordinates(1); d.flag_tiles; d.summary;
`else
    a.begin_run; a.random_runs(1); a.direct = 1; a.random_runs(12); a.extremes(6); a.speed; a.wave_ends; a.offers;
    a.cavity(0, 1, 0, 40); a.layers(30, 3, 0.5, 8); a.offered; a.outside; a.order; a.limits; a.long_count;
    a.fine; a.cuts; a.saturated_cuts; a.coverage; a.before_reset; a.flag_tiles; a.summary;
    b.begin_run; b.direct = 1; b.wide(1); b.flag_tiles; b.summary;
    c.begin_run; c.direct = 1; c.wide(1); c.flag_tiles; c.summary;
    e.begin_run; e.direct = 1; e.wide(1); e.flag_tiles; e.summary;
    f.begin_run; f.direct = 1; f.sparse = 1; f.wide(1); f.flag_tiles; f.summary;
    d.begin_run; d.direct = 1; d.sparse = 1; d.wide(1); d.summary;
`endif
    if (a.errors + b.errors + c.errors + d.errors + e.errors + f.errors == 0) $display("PASS");
    else $display("FAIL %0d errors", a.errors + b.errors + c.errors + d.errors + e.errors + f.errors);
    $finish;
  end
  initial begin #2000000000; $display("FAIL timeout"); $finish; end
endmodule
