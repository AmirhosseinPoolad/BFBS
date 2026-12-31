// fdtd_maxwell: Maxwell's equations in three dimensions by the finite-difference time-domain method (Yee grid),
// on a mesh of PX x PY tiles that each hold and update their own part of the volume.
//
// Function
//   The grid has 4*PX x 4*PY x 2^LZ cells (default 64 x 80 x 64). Cell (x,y,z) holds Ex, Ey, Ez, Hx, Hy, Hz in the usual
//   Yee arrangement and a material number. One time step is
//       H = da*H - db*curl E       (E at the cell and at +1 in x, y, z)
//       E = ca*E + cb*curl H + J   (H at the cell and at -1 in x, y, z)
//   e.g.  Hx = da*Hx + db*(Ey[z+1] - Ey - Ez[y+1] + Ez),   Ex = ca*Ex + cb*(Hz - Hz[y-1] - Hy + Hy[z-1]) + J.
//   da, db, ca, cb come from a table of 32 materials. E is meant in units in which free space has da = ca = 1 and
//   db = cb = c*dt/dx, which has to be below 1/sqrt(3).
//   Numbers: fields are 24-bit signed integers, coefficients signed with 16 fraction bits (-2 to 2). The three terms are added
//   exactly, rounded once (to nearest, halves up) and saturated to 24 bits.
//   Boundary: every field outside the grid is zero. That is an electric wall at the high faces and a magnetic wall at
//   the low faces. Open space is modelled with layers of materials of rising, matched electric and magnetic loss
//   (sigma/eps = sigma_m/mu) in front of the walls. This absorbs well near normal incidence; it is not a PML.
//   J: sample number n of the waveform table is added in step n, for n < 1024, to one E component of one cell, or of all
//   cells of a line, plane or the volume, when axes are masked.
//
// Commands, one per clock of cmd_valid & cmd_ready; cmd_x, cmd_y, cmd_z name a cell where one is needed:
//   op 0  field      cmd_sel = 0..5 for Ex Ey Ez Hx Hy Hz (6, 7: nothing), cmd_data = value
//   op 1  material   cmd_data[4:0] = material of the cell
//   op 2  table      cmd_sel[0] = 0: ca/da, 1: cb/db; cmd_sel[1] = 1 for the H pair; cmd_x[4:0] = material, cmd_data[17:0]
//   op 3  waveform   cmd_data = sample, number {cmd_y[4:0], cmd_x[4:0]}
//   op 4  source     cell, cmd_sel = 0..2 for the component (others: no source), cmd_data[2:0] = {z, y, x} axes masked
//   op 5  probe      number cmd_data[2:0], cell and cmd_sel = component as in op 0; cmd_data[7:4] = probes in use, 0..8 (more: 8)
//   op 6  run        cmd_data = number of steps, unsigned
//   op 7  read       cell and cmd_sel as in op 0; the value appears at the output (6, 7 and cells outside the grid: 0)
//   A run with cmd_sel[0] = 1 first sets all fields, the step number and the overflow flag to zero.
//   cmd_ready is low during a run and while the output buffer has no room for a read.
// Output: out_data with out_tag = 0 for a read, 8 + i for probe i. After each step the probes 0, 1, .. in use are
//   sent in this order; a full output buffer stops the engine between two steps. Held until out_ready.
//   overflow: a value has been saturated since the last clearing. Complete when busy is low; busy stays high for 4 clocks
//   after the end of a run, in which commands are taken already.
//   rst: synchronous, one clock is enough. Ends a run, drops the output, sets step number, source, probes and overflow to
//   zero (no source, no probes). The memories keep their contents, but a run that was cut off leaves a mix of two steps
//   in the fields. Nothing is taken in a clock with rst.
//
// Structure
//   A tile owns 4 x 4 columns and updates one cell per clock, all tiles in lock-step. The two halves of a step use
//   the same three update units: with the scan running up for E and down for H, both need "the cell and its
//   three neighbours behind it" and the same signs. The z neighbour is the cell before; x and y neighbours come from extra
//   copies of the fields, read at (x -/+ 1) mod 4. At the edge of a tile the wanted value is the one that the next tile
//   reads in the same clock, so the tiles exchange faces without any extra clock.
//   A step takes 2*(16*2^LZ + 11) + 1 clocks, plus one per probe while the output is free.
//   The small output buffer is a distributed RAM read asynchronously; all other memories have clocked reads.
// Parameters: PX, PY 2..32 tiles, LZ 3..8.
module fdtd_maxwell #(
  parameter int PX = 16, PY = 20, LZ = 6
) (
  input  logic               clk,
  input  logic               rst,
  input  logic               cmd_valid,
  output logic               cmd_ready,
  input  logic [2:0]         cmd_op,
  input  logic [2:0]         cmd_sel,
  input  logic [6:0]         cmd_x,
  input  logic [6:0]         cmd_y,
  input  logic [LZ-1:0]      cmd_z,
  input  logic signed [23:0] cmd_data,
  output logic               out_valid,
  input  logic               out_ready,
  output logic [3:0]         out_tag,
  output logic signed [23:0] out_data,
  output logic               busy,
  output logic               overflow
);
  localparam int AW  = LZ + 4;                   // cell address in a tile: {y[1:0], x[1:0], z}
  localparam int WL  = 10;                       // read address to write of the new value
  localparam int RL  = 7;                        // read command to its value at the output buffer

  // broadcast to the tiles, equal for all of them
  typedef struct packed {
    logic          phase;                        // 0: H from E, 1: E from H
    logic [AW-1:0] ra;                           // cell read
    logic [1:0]    xn, yn;                       // x and y of the neighbours
    logic          ex, ey, fz;                   // neighbour outside the tile / column; two clocks after ra
    logic [2:0]    rc;                           // component for a read
    logic          we, upd;                      // field write; of the updated values
    logic [AW:0]   wa;                           // {H, cell}
    logic [2:0]    wc;                           // components written
    logic          wm;                           // material write
    logic [1:0]    wt;                           // table write
    logic [2:0]    src;                          // component with source, in the clock of the sum
    logic [23:0]   d;                            // data written, or source sample
  } bus_t;

  // ---------------------------------------------------------------- commands and registers
  typedef enum logic [2:0] {IDLE, CLEAR, SWEEP, DRAIN, PROBE} state_t;
  state_t        state;
  logic          phase;
  logic [AW:0]   cnt;
  logic [3:0]    dcnt;
  logic [23:0]   left;
  logic [10:0]   step;                           // stops at 1024
  logic [2:0]    s_comp;                         // one hot, 0: no source
  logic [6:0]    s_x, s_y;
  logic [LZ-1:0] s_z;
  logic [2:0]    s_mask;
  logic [3:0]    np, pi;
  logic [7:0][6:0]    p_x, p_y;
  logic [7:0][LZ-1:0] p_z;
  logic [7:0][2:0]    p_c;
  logic          take, room, rd_host, rd_probe, sweep_end, pop;
  logic [4:0]    cred;                           // reads under way or in the output buffer
  assign room      = !cred[4];
  assign cmd_ready = state == IDLE && (cmd_op != 3'd7 || room);
  assign take      = cmd_valid && cmd_ready && !rst;
  assign rd_host   = take && cmd_op == 3'd7;
  assign rd_probe  = state == PROBE && pi != np && room;
  assign sweep_end = cnt[AW-1:0] == '1;

  always_ff @(posedge clk) begin
    case (state)
      IDLE: if (take) begin
        case (cmd_op)
          3'd4: begin
            s_comp <= (cmd_sel == 3'd0) ? 3'b001 : (cmd_sel == 3'd1) ? 3'b010 : (cmd_sel == 3'd2) ? 3'b100 : 3'b000;
            s_x <= cmd_x; s_y <= cmd_y; s_z <= cmd_z; s_mask <= cmd_data[2:0];
          end
          3'd5: begin
            p_x[cmd_data[2:0]] <= cmd_x; p_y[cmd_data[2:0]] <= cmd_y; p_z[cmd_data[2:0]] <= cmd_z;
            p_c[cmd_data[2:0]] <= cmd_sel; np <= cmd_data[7] ? 4'd8 : cmd_data[7:4];
          end
          3'd6: begin
            left <= cmd_data; cnt <= '0; phase <= 1'b0;
            if (cmd_sel[0]) begin state <= CLEAR; step <= '0; end
            else if (cmd_data != '0) state <= SWEEP;
          end
          default: ;
        endcase
      end
      CLEAR: begin
        cnt <= cnt + 1'b1;
        if (cnt == '1) state <= (left != '0) ? SWEEP : IDLE;
      end
      SWEEP: begin
        cnt <= {1'b0, cnt[AW-1:0] + 1'b1};
        dcnt <= 4'(WL);
        if (sweep_end) state <= DRAIN;
      end
      DRAIN: begin                               // until the last cell is written
        dcnt <= dcnt - 1'b1;
        pi <= '0;
        if (dcnt == '0) begin
          phase <= !phase;
          state <= phase ? PROBE : SWEEP;
          if (phase) begin
            left <= left - 1'b1;
            if (!step[10]) step <= step + 1'b1;
          end
        end
      end
      default: begin                             // PROBE
        if (rd_probe) pi <= pi + 1'b1;
        if (pi == np) state <= (left != '0) ? SWEEP : IDLE;
      end
    endcase
    if (rst) begin
      state <= IDLE; phase <= 1'b0; cnt <= '0; step <= '0; s_comp <= '0; np <= '0;
    end
  end

  logic signed [23:0] wave [0:1023];
  logic signed [23:0] wave_q;
  always_ff @(posedge clk) begin
    if (take && cmd_op == 3'd3) wave[{cmd_y[4:0], cmd_x[4:0]}] <= cmd_data;
    wave_q <= wave[step[9:0]];
  end

  // ---------------------------------------------------------------- broadcast
  logic [AW-1:0]   cell_a;                       // cell of the sweep: up for E, down for H
  logic [WL:0]     v;                            // sweep pipeline
  logic [WL:0][AW-1:0] a;
  logic [2:0]      ex_d, ey_d, fz_d;
  logic            src_hit;
  bus_t            b0;
  logic [PX-1:0]   cs0;
  logic [PY-1:0]   rs0;
  logic [6:0]      sx, sy;
  logic [LZ-1:0]   sz;
  logic [2:0]      sc;
  assign cell_a = phase ? cnt[AW-1:0] : ~cnt[AW-1:0];
  // the cell of a command, or of a probe
  assign sx = (state == PROBE) ? p_x[pi[2:0]] : (state == IDLE) ? cmd_x : s_x;
  assign sy = (state == PROBE) ? p_y[pi[2:0]] : (state == IDLE) ? cmd_y : s_y;
  assign sz = (state == PROBE) ? p_z[pi[2:0]] : cmd_z;
  assign sc = (state == PROBE) ? p_c[pi[2:0]] : cmd_sel;
  assign src_hit = v[6] && phase && !step[10] && (s_mask[2] || a[6][LZ-1:0] == s_z)
                   && (s_mask[0] || a[6][LZ +: 2] == s_x[1:0]) && (s_mask[1] || a[6][LZ+2 +: 2] == s_y[1:0]);

  // index 0 of the pipeline is the clock after the address was formed, together with b0.ra
  always_ff @(posedge clk) begin
    v <= {v[WL-1:0], state == SWEEP};
    a <= {a[WL-1:0], cell_a};
    ex_d <= {ex_d[1:0], cell_a[LZ +: 2]   == (phase ? 2'd0 : 2'd3)};
    ey_d <= {ey_d[1:0], cell_a[LZ+2 +: 2] == (phase ? 2'd0 : 2'd3)};
    fz_d <= {fz_d[1:0], cell_a[LZ-1:0]    == (phase ? '0 : '1)};

    b0.phase <= phase;
    b0.ra    <= (state == SWEEP) ? cell_a : {sy[1:0], sx[1:0], sz};
    b0.xn    <= phase ? cell_a[LZ +: 2]   - 2'd1 : cell_a[LZ +: 2]   + 2'd1;
    b0.yn    <= phase ? cell_a[LZ+2 +: 2] - 2'd1 : cell_a[LZ+2 +: 2] + 2'd1;
    b0.ex    <= ex_d[1];
    b0.ey    <= ey_d[1];
    b0.fz    <= fz_d[1];
    b0.rc    <= sc;
    b0.src   <= src_hit ? s_comp : 3'b000;
    b0.upd   <= v[WL-1];
    b0.we    <= v[WL-1] || state == CLEAR || (take && cmd_op == 3'd0);
    b0.wm    <= take && cmd_op == 3'd1;
    b0.wt    <= (take && cmd_op == 3'd2) ? {cmd_sel[0], !cmd_sel[0]} : 2'b00;
    b0.d     <= (state == IDLE) ? cmd_data : (state == CLEAR) ? '0 : wave_q;
    if (state == IDLE) begin
      b0.wa <= (cmd_op == 3'd2) ? (AW+1)'({cmd_sel[1], cmd_x[4:0]}) : {cmd_sel >= 3'd3, sy[1:0], sx[1:0], sz};
      b0.wc <= {cmd_sel == 3'd2 || cmd_sel == 3'd5, cmd_sel == 3'd1 || cmd_sel == 3'd4, cmd_sel == 3'd0 || cmd_sel == 3'd3};
    end else begin
      b0.wa <= (state == CLEAR) ? cnt : {!phase, a[WL-1]};
      b0.wc <= 3'b111;
    end
    // tiles addressed: that of the cell, or all those with a source
    for (int i = 0; i < PX; i++)
      cs0[i] <= sx[6:2] == 5'(i) || state == CLEAR || (state != IDLE && state != PROBE && s_mask[0]);
    for (int i = 0; i < PY; i++)
      rs0[i] <= sy[6:2] == 5'(i) || state == CLEAR || (state != IDLE && state != PROBE && s_mask[1]);
    if (rst) v <= '0;                            // writes already sent to the tiles are completed
  end

  // ---------------------------------------------------------------- tiles
  // values of the neighbour copies that cross tile borders: component y and z at x-/+1, x and z at y-/+1
  logic [PY+1:0][PX+1:0][47:0] fx, fy;
  logic [PY-1:0][PX-1:0][23:0] rq;
  logic [PY-1:0][PX-1:0]       of;
  logic [PY-1:0][23:0]         rrow;
  logic [PY-1:0]               orow;
  logic [23:0]                 rsum;
  logic [4:0]                  quiet;             // saturations from before a reset are still on their way
  logic [3:0]                  tail;
  for (genvar y = 0; y <= PY + 1; y++) begin : g_edge_y
    assign fx[y][0] = '0;
    assign fx[y][PX+1] = '0;
  end
  for (genvar x = 0; x <= PX + 1; x++) begin : g_edge_x
    assign fy[0][x] = '0;
    assign fy[PY+1][x] = '0;
  end
  for (genvar y = 0; y < PY; y++) begin : g_y
    bus_t          br;
    logic [PX-1:0] csr;
    logic          rsr;
    always_ff @(posedge clk) begin
      br <= b0; csr <= cs0; rsr <= rs0[y];
    end
    for (genvar x = 0; x < PX; x++) begin : g_x
      bus_t bt;
      logic sel;
      always_ff @(posedge clk) begin
        bt <= br; sel <= csr[x] && rsr;
      end
      fd_tile #(.LZ(LZ)) u (
        .clk, .sel, .phase(bt.phase), .ra(bt.ra), .xn(bt.xn), .yn(bt.yn), .ex(bt.ex), .ey(bt.ey), .fz(bt.fz), .rc(bt.rc),
        .we(bt.we), .upd(bt.upd), .wa(bt.wa), .wc(bt.wc), .wm(bt.wm), .wt(bt.wt), .src(bt.src), .d(bt.d),
        .fx_o(fx[y+1][x+1]), .fy_o(fy[y+1][x+1]),
        .fx_lo(fx[y+1][x]), .fx_hi(fx[y+1][x+2]), .fy_lo(fy[y][x+1]), .fy_hi(fy[y+2][x+1]),
        .rq(rq[y][x]), .of(of[y][x]));
    end
    logic [23:0] ror;
    always_comb begin
      ror = '0;
      for (int i = 0; i < PX; i++) ror |= rq[y][i];
    end
    always_ff @(posedge clk) begin rrow[y] <= ror; orow[y] <= |of[y]; end
  end
  logic [23:0] cor;
  always_comb begin
    cor = '0;
    for (int i = 0; i < PY; i++) cor |= rrow[i];
  end
  assign busy = state != IDLE || tail != '0;
  always_ff @(posedge clk) begin
    rsum <= cor;
    tail  <= {tail[2:0], state != IDLE};
    quiet <= {quiet[3:0], 1'b0};
    if (|orow) overflow <= 1'b1;
    if (rst || quiet != '0 || state == CLEAR) overflow <= 1'b0;
    if (rst) begin quiet <= '1; tail <= '0; end
  end

  // ---------------------------------------------------------------- output buffer, a small distributed RAM
  logic [RL-1:0]      rv;
  logic [RL-1:0][3:0] rt;
  logic [27:0]        fifo [0:15];
  logic [3:0]         wp, rp;
  logic [4:0]         fill;
  assign pop       = out_valid && out_ready;
  assign out_valid = fill != '0;
  assign {out_tag, out_data} = fifo[rp];
  always_ff @(posedge clk) begin
    rv <= {rv[RL-2:0], rd_host || rd_probe};
    rt <= {rt[RL-2:0], rd_probe ? {1'b1, pi[2:0]} : 4'd0};
    if (rv[RL-1]) fifo[wp] <= {rt[RL-1], rsum};
    wp   <= wp + 4'(rv[RL-1]);
    rp   <= rp + 4'(pop);
    fill <= fill + 5'(rv[RL-1]) - 5'(pop);
    cred <= cred + 5'(rd_host || rd_probe) - 5'(pop);
    if (rst) begin rv <= '0; wp <= '0; rp <= '0; fill <= '0; cred <= '0; end
  end
endmodule

// One tile: 16 columns of 2^LZ cells. Stage numbers count clocks from the read address.
module fd_tile #(
  parameter int LZ = 6
) (
  input  logic          clk,
  input  logic          sel,
  input  logic          phase,
  input  logic [LZ+3:0] ra,
  input  logic [1:0]    xn, yn,
  input  logic          ex, ey, fz,
  input  logic [2:0]    rc,
  input  logic          we, upd,
  input  logic [LZ+4:0] wa,
  input  logic [2:0]    wc,
  input  logic          wm,
  input  logic [1:0]    wt,
  input  logic [2:0]    src,
  input  logic [23:0]   d,
  output logic [47:0]   fx_o, fy_o,              // {z, y} at x-/+1, {z, x} at y-/+1
  input  logic [47:0]   fx_lo, fx_hi, fy_lo, fy_hi,
  output logic [23:0]   rq,
  output logic          of
);
  localparam int N = 1 << (LZ + 4);
  logic [2:0]          wf;
  logic [2:0][23:0]    wd;
  logic [2:0][23:0]    q_e, q_h;                 // 1: the cell itself
  logic signed [2:0][23:0] nw;                   // 10: new values
  always_comb
    for (int i = 0; i < 3; i++) begin
      wf[i] = we && wc[i] && (sel || upd);
      wd[i] = upd ? nw[i] : d;
    end

  for (genvar c = 0; c < 3; c++) begin : g_f
    logic [23:0] e [0:N-1];
    logic [23:0] h [0:N-1];
    always_ff @(posedge clk) begin
      if (wf[c] && !wa[LZ+4]) e[wa[LZ+3:0]] <= wd[c];
      if (wf[c] &&  wa[LZ+4]) h[wa[LZ+3:0]] <= wd[c];
      q_e[c] <= e[ra];
      q_h[c] <= h[ra];
    end
  end

  // copies for the neighbours in x and y, both fields in one memory
  logic [23:0] y_x [0:2*N-1];
  logic [23:0] z_x [0:2*N-1];
  logic [23:0] x_y [0:2*N-1];
  logic [23:0] z_y [0:2*N-1];
  logic [LZ+4:0] ax, ay;
  assign ax = {phase, ra[LZ+3:LZ+2], xn, ra[LZ-1:0]};
  assign ay = {phase, yn, ra[LZ+1:0]};
  logic [47:0] fx1, fy1;
  always_ff @(posedge clk) begin
    if (wf[1]) y_x[wa] <= wd[1];
    if (wf[2]) z_x[wa] <= wd[2];
    if (wf[0]) x_y[wa] <= wd[0];
    if (wf[2]) z_y[wa] <= wd[2];
    fx1 <= {z_x[ax], y_x[ax]};
    fy1 <= {z_y[ay], x_y[ay]};
    fx_o <= fx1;                                 // 2
    fy_o <= fy1;
  end

  logic [4:0]  mat [0:N-1];
  logic [17:0] tca [0:63];                       // {H pair, material}
  logic [17:0] tcb [0:63];
  logic [4:0]  m1;
  logic signed [17:0] ca2, cb2, ca3, cb3, ca4, cb4, ca5, cb5;
  always_ff @(posedge clk) begin
    if (wm && sel) mat[wa[LZ+3:0]] <= d[4:0];
    if (wt[0]) tca[wa[5:0]] <= d[17:0];
    if (wt[1]) tcb[wa[5:0]] <= d[17:0];
    m1  <= mat[ra];
    ca2 <= tca[{!phase, m1}];
    cb2 <= tcb[{!phase, m1}];
    {ca3, ca4, ca5} <= {ca2, ca3, ca4};
    {cb3, cb4, cb5} <= {cb2, cb3, cb4};
  end

  // read by the host or for a probe
  logic       sel1;
  logic [2:0] rc1;
  always_ff @(posedge clk) begin
    sel1 <= sel; rc1 <= rc;
    rq   <= '0;
    if (sel1)
      case (rc1)
        3'd0: rq <= q_e[0];
        3'd1: rq <= q_e[1];
        3'd2: rq <= q_e[2];
        3'd3: rq <= q_h[0];
        3'd4: rq <= q_h[1];
        3'd5: rq <= q_h[2];
        default: ;
      endcase
  end

  // s: field that drives the update, t: field that is updated; nx, ny, nz: s behind the cell in x, y, z
  logic signed [2:0][23:0] s2, s3, t2, t3, t4, t5, nz3;
  logic [47:0]             nx3, ny3;
  always_ff @(posedge clk) begin
    s2 <= phase ? q_h : q_e;
    t2 <= phase ? q_e : q_h;
    s3 <= s2;
    nz3 <= fz ? '0 : s3;                         // the cell of the clock before
    nx3 <= !ex ? fx_o : phase ? fx_lo : fx_hi;
    ny3 <= !ey ? fy_o : phase ? fy_lo : fy_hi;
    {t3, t4, t5} <= {t2, t3, t4};
  end

  // component i: n(i+1 along i+2) - (i+1) - n(i+2 along i+1) + (i+2), indices mod 3
  logic signed [2:0][23:0] na, nb;
  assign na = {ny3[23:0], nx3[47:24], nz3[1]};
  assign nb = {nx3[23:0], nz3[0], ny3[47:24]};
  for (genvar c = 0; c < 3; c++) begin : g_u
    localparam int C1 = (c + 1) % 3, C2 = (c + 2) % 3;
    logic signed [24:0] da4, db4;
    logic signed [25:0] cu5;
    logic signed [41:0] pa6, pa7;
    logic signed [43:0] pb6, pb7;
    logic signed [44:0] su8;
    logic signed [45:0] su9;
    logic [23:0]        j8;
    logic               big;
    assign big = su9[45:39] != {7{su9[39]}};
    always_ff @(posedge clk) begin
      da4 <= 25'($signed(na[c])) - 25'($signed(s3[C1]));
      db4 <= 25'($signed(s3[C2])) - 25'($signed(nb[c]));
      cu5 <= 26'(da4) + 26'(db4);
      pa6 <= ca5 * $signed(t5[c]);
      pb6 <= cb5 * cu5;
      pa7 <= pa6;
      pb7 <= pb6;
      su8 <= 45'(pa7) + 45'(pb7);
      j8  <= (src[c] && sel) ? d : '0;
      su9 <= 46'(su8) + 46'($signed({j8, 16'h8000}));
      nw[c] <= big ? {su9[45], {23{!su9[45]}}} : su9[39:16];
    end
    logic ov;
    always_ff @(posedge clk) ov <= big;
  end
  always_ff @(posedge clk) of <= upd && we && (g_u[0].ov || g_u[1].ov || g_u[2].ov);
endmodule
