// nufft_mri: image reconstruction for magnetic resonance imaging with samples on any k-space trajectory (radial, spiral, ...).
//
// Computes the adjoint non-uniform Fourier transform of each receive coil and combines the coils. For a frame of samples s_c(i) at
// positions k(i) = (kx, ky) with density weights w(i), the pixel at (x, y), -N/2 <= x, y < N/2, N = G/2, is
//
//   m_c(x, y) = sum over i of  w(i) s_c(i) exp(+j 2 pi (kx(i) x + ky(i) y) / G)        image(x, y) = sqrt(sum over c of |m_c|^2)
//
// in four steps: gridding with a Kaiser-Bessel window, inverse 2-D FFT on the grid of G x G points (oversampling 2), division by the
// transform of the window (deapodization) and root of the sum of squares over the coils.
//
// Input, valid / ready, one sample position per clock:
//   in_kx, in_ky   position in grid cells, two's complement, 10 fraction bits, -G/2 <= k < G/2; the grid is periodic
//   in_dcf         density weight, unsigned, 16 fraction bits
//   in_data        per coil {imaginary, real}, 16 bits each, two's complement; coil 0 in the low bits
//   in_last        last sample of the frame
// Output, valid / ready: N x N pixels, x fastest, both from -N/2 up; out_last marks the last one.
//   out_mag        magnitude, 24 bits unsigned, rounded down
//   out_exp        exponent of the frame, two's complement, the same for all of its pixels
//   out_sat        a grid point of this frame reached the limit of its number range; the image is not reliable
//   image(x, y) = out_mag * 2^(out_exp - 5) / F^2 with F = 0.99756 (transform of the window at the image edge), in units of the samples
// Accuracy: the window of 4 cells is an approximation; it adds an error of up to 0.5% of what each sample contributes (worst at the
// image edge for samples on grid lines, 0.05% typical), to which the rounding of the words comes.
//
// Gridding. The window is 4 cells wide, so a sample goes to 16 grid points, those with |distance| < 2 in both axes. The grid of a coil is
// kept in 4 x 4 banks (low two address bits of x and y), of which a sample needs one word each. The window comes from a table with
// all 1024 positions inside a cell, so the position is not rounded. Grid words have 24 bits per component with 5 fraction bits,
// that is 8 times the sample range, and stop at +-(2^23 - 1). Read, add and write take several clocks; sums still on their
// way to the memory are forwarded, so samples may fall on the same points in consecutive clocks.
//
// Transform. Radix 4, decimation in frequency, in place, rows first. A pass reads one tile of 4 x 4 points per clock and coil and
// runs four butterflies. The four points of a butterfly are in one tile only in the last pass of a direction; in the others
// a 4 x 4 commutator collects them from four tiles and a second one restores the tiles. Block floating point: the
// words of all coils have one exponent. Before a pass the largest magnitude decides how far the words can go up (more than 3 free
// bits) or how far the results must come down (fewer), so nothing overflows and small images keep their precision. Results are rounded.
//
// Two grids per coil: one takes samples while the other is transformed, read and cleared. With L = log2(G) that takes
// L * (G*G/16 + 22) + N*N + G*G/16 + 1 clocks if the output is not held up (53425 clocks for G = 256, about 200 radial lines of 256 samples).
// in_ready is low from the last sample of a frame for 14 clocks, or until the other grid is free.
//
// Reset (one clock is enough) drops all frames. Both grids are then cleared, G*G/16 clocks, before in_ready rises.
//
// Parameters: LOGG = log2(G) = 4, 6 or 8; COILS = 1 to 4.

module nufft_mri #(
  parameter int LOGG  = 8,
  parameter int COILS = 4
) (
  input  logic                         clk,
  input  logic                         rst,
  input  logic                         in_valid,
  output logic                         in_ready,
  input  logic                         in_last,
  input  logic signed [LOGG+9:0]       in_kx,
  input  logic signed [LOGG+9:0]       in_ky,
  input  logic        [15:0]           in_dcf,
  input  logic        [COILS-1:0][31:0] in_data,
  output logic                         out_valid,
  input  logic                         out_ready,
  output logic                         out_last,
  output logic                         out_sat,
  output logic signed [5:0]            out_exp,
  output logic        [23:0]           out_mag
);
  localparam int LT = LOGG - 2;                    // tile coordinate bits per axis
  localparam int TB = 2 * LT;                      // tile address bits
  localparam int DG = LOGG / 2;                    // base-4 digits per axis
  localparam int PB = 2 * (LOGG - 1);              // pixel counter bits
  localparam int NW = COILS * 32;                  // real words per tile over all coils

  typedef logic [15:0][47:0] tile_t;               // point {y[1:0], x[1:0]}, {imaginary, real}
  function automatic tile_t transpose(input tile_t t);
    for (int i = 0; i < 16; i++) transpose[i] = t[{i[1:0], i[3:2]}];
  endfunction

  // ------------------------------------------------------------------------------------------------------------------ frame control
  logic [1:0]       clean, full;                   // grid is cleared and free / holds a complete frame
  logic             gsel, rsel;                    // grid that takes samples / that is transformed and read
  logic [1:0]       g_sat;
  logic [1:0][22:0] g_or;                          // OR of the magnitudes written, per grid
  logic [1:0]       freed;                         // grid has been cleared after its read-out
  logic             init_done;

  logic [11:0]      v;                             // valid bits of the gridding pipeline
  logic             draining;
  logic             take;
  assign take = in_valid && in_ready;

  always_ff @(posedge clk) begin
    v <= {v[10:0], take};
    if (take && in_last) begin
      in_ready <= 1'b0;
      draining <= 1'b1;
    end else if (draining) begin
      if (v == '0) begin
        draining   <= 1'b0;
        full[gsel] <= 1'b1;
        clean[gsel] <= 1'b0;
        gsel       <= !gsel;
      end
    end else in_ready <= clean[gsel];
    for (int p = 0; p < 2; p++)
      if (freed[p]) begin
        full[p]  <= 1'b0;
        clean[p] <= 1'b1;
      end
    if (init_done) clean <= 2'b11;
    if (rst) begin
      v        <= '0;
      in_ready <= 1'b0;
      draining <= 1'b0;
      full     <= '0;
      clean    <= '0;
      gsel     <= 1'b0;
    end
  end

  // ---------------------------------------------------------------------------------------------------------- gridding: 16 weights
  logic signed [LOGG+9:0]     kx0, ky0;
  logic [15:0]                dcf0, dcf1, dcf2;
  logic [LOGG-1:0]            ix1, iy1;            // first grid column and row of the window
  logic [3:0][16:0]           tx1, ty1;            // window values, first to last point
  logic [3:0][16:0]           wx2, wy2, wy3, wy4;  // the same by bank
  logic [3:0][32:0]           px3;
  logic [3:0][23:0]           wx4;
  logic [3:0][LT-1:0]         gx2, gy2;            // tile coordinates by bank
  logic [10:3][3:0][LT-1:0]   gx, gy;              // the same, pipeline stages 3 to 10
  logic [7:0][COILS-1:0][31:0] sd;                 // samples, stages 0 to 6 used

  nufft_window u_wx (.clk, .phase(kx0[9:0]), .tap(tx1));
  nufft_window u_wy (.clk, .phase(ky0[9:0]), .tap(ty1));

  always_ff @(posedge clk) begin
    kx0  <= in_kx;
    ky0  <= in_ky;
    dcf0 <= in_dcf;
    dcf1 <= dcf0;
    dcf2 <= dcf1;
    sd   <= {sd[6:0], in_data};
    ix1  <= kx0[LOGG+9:10] - 1'b1;
    iy1  <= ky0[LOGG+9:10] - 1'b1;
    for (int b = 0; b < 4; b++) begin
      wx2[b] <= tx1[2'(b) - ix1[1:0]];
      wy2[b] <= ty1[2'(b) - iy1[1:0]];
      // a bank below the start of the window holds a point of the next tile
      gx2[b] <= ix1[LOGG-1:2] + LT'(2'(b) < ix1[1:0]);
      gy2[b] <= iy1[LOGG-1:2] + LT'(2'(b) < iy1[1:0]);
      px3[b] <= dcf2 * wx2[b];
      wx4[b] <= 24'((px3[b] + 33'd256) >> 9);
    end
    wy3 <= wy2;
    wy4 <= wy3;
    gx  <= {gx[9:3], gx2};
    gy  <= {gy[9:3], gy2};
  end

  // forwarding: a word read in stage 6 misses the writes of the three samples before it
  logic [3:1][3:0] eqx, eqy;                       // same tile column / row as the sample 1, 2 or 3 places ahead
  always_comb
    for (int b = 0; b < 4; b++) begin
      eqx[1][b] = gx[7][b] == gx[8][b];
      eqx[2][b] = gx[7][b] == gx[9][b];
      eqx[3][b] = gx[7][b] == gx[10][b];
      eqy[1][b] = gy[7][b] == gy[8][b];
      eqy[2][b] = gy[7][b] == gy[9][b];
      eqy[3][b] = gy[7][b] == gy[10][b];
    end
  for (genvar b = 0; b < 4; b++) begin : g_col
    for (genvar a = 0; a < 4; a++) begin : g_row
      logic [40:0] pw5;
      logic [23:0] w;                              // stage 6
      logic [3:1]  f;                              // stage 8: take the sum that is 1, 2 or 3 places ahead
      always_ff @(posedge clk) begin
        pw5  <= wx4[b] * wy4[a];
        w    <= 24'((pw5 + 41'd65536) >> 17);
        f[1] <= v[8]  && eqx[1][b] && eqy[1][a];
        f[2] <= v[9]  && eqx[2][b] && eqy[2][a];
        f[3] <= v[10] && eqx[3][b] && eqy[3][a];
      end
    end
  end

  // ----------------------------------------------------------------------------------------------------- grid memories and their adders
  tile_t [COILS-1:0]      fq;                      // tile read for the transform and the read-out
  tile_t [COILS-1:0]      fout;                    // results of a transform pass
  logic [TB-1:0]          ra, wa;                  // addresses of the transform and the read-out
  logic                   fwe;
  logic [1:0]             cwe;                     // clearing
  logic [TB-1:0]          ca;
  logic [1:0]             take_en, tran_we;        // grid takes samples / takes results
  logic [COILS-1:0][22:0] gor10;                   // OR of the magnitudes of the new words of a coil
  logic [COILS-1:0]       clip10;
  assign take_en = clean & {gsel, !gsel};
  assign tran_we = {fwe && rsel, fwe && !rsel};

  for (genvar c = 0; c < COILS; c++) begin : g_coil
    logic [15:0][22:0] mag;
    logic [15:0]       clip;
    for (genvar b = 0; b < 16; b++) begin : g_bank
      logic [47:0] word;
      logic [22:0] m;
      logic        cl;
      nufft_bank #(.AW(TB)) u_bank (
        .clk, .take_en, .gsel, .rsel, .cwe, .ca,
        .gra({gy[6][b/4], gx[6][b%4]}), .gwa({gy[9][b/4], gx[9][b%4]}), .gwe(v[9]), .fwd(g_col[b%4].g_row[b/4].f), .weight(g_col[b%4].g_row[b/4].w), .sample(sd[6][c]),
        .mag(m), .clip(cl),
        .tra(ra), .twa(wa), .twe(tran_we), .twd(fout[c][b]), .q(word));
    end
    // whole words instead of an assignment per slice: much faster in event-driven simulators
    assign fq[c] = {g_bank[15].word, g_bank[14].word, g_bank[13].word, g_bank[12].word, g_bank[11].word, g_bank[10].word, g_bank[9].word, g_bank[8].word,
                    g_bank[7].word, g_bank[6].word, g_bank[5].word, g_bank[4].word, g_bank[3].word, g_bank[2].word, g_bank[1].word, g_bank[0].word};
    assign mag   = {g_bank[15].m, g_bank[14].m, g_bank[13].m, g_bank[12].m, g_bank[11].m, g_bank[10].m, g_bank[9].m, g_bank[8].m,
                    g_bank[7].m, g_bank[6].m, g_bank[5].m, g_bank[4].m, g_bank[3].m, g_bank[2].m, g_bank[1].m, g_bank[0].m};
    assign clip  = {g_bank[15].cl, g_bank[14].cl, g_bank[13].cl, g_bank[12].cl, g_bank[11].cl, g_bank[10].cl, g_bank[9].cl, g_bank[8].cl,
                    g_bank[7].cl, g_bank[6].cl, g_bank[5].cl, g_bank[4].cl, g_bank[3].cl, g_bank[2].cl, g_bank[1].cl, g_bank[0].cl};
    always_ff @(posedge clk) begin
      logic [22:0] o;
      o = '0;
      for (int b = 0; b < 16; b++) o |= mag[b];
      gor10[c]  <= o;
      clip10[c] <= |clip;
    end
  end

  always_ff @(posedge clk) begin
    if (v[10]) begin
      logic [22:0] o;
      o = '0;
      for (int c = 0; c < COILS; c++) o |= gor10[c];
      g_or[gsel]  <= g_or[gsel] | o;
      g_sat[gsel] <= g_sat[gsel] || clip10 != '0;
    end
    for (int p = 0; p < 2; p++)
      if (cwe[p]) begin
        g_or[p]  <= '0;
        g_sat[p] <= 1'b0;
      end
  end

  // -------------------------------------------------------------------------------------------------- sequence of transform and read-out
  typedef enum logic [2:0] {INIT, IDLE, PREP, PASS, FLUSH, READ, CLEAR} state_t;
  localparam int FLUSH_CLOCKS = 20;                // until the last results are in f_or

  state_t                st;
  logic [TB-1:0]         cnt;
  logic [PB-1:0]         pix;
  logic [4:0]            wait_cnt;
  logic                  col;                      // direction: 0 along x, 1 along y
  logic [$clog2(DG)-1:0] dig;                      // digit of the pass, DG-1 first
  logic [22:0]           f_or;                     // OR of the magnitudes in the grid
  logic signed [5:0]     bexp;
  logic                  bsat;
  logic signed [5:0]     oexp;                     // the two for the frame in the output pipeline
  logic                  osat;
  logic [4:0]            lsh, room;
  logic [1:0]            rsh;
  logic                  credit_ok, issue;

  always_comb begin
    room = 5'd3;                                   // free bits; a grid of zeros is left alone
    for (int i = 0; i < 23; i++) if (f_or[i]) room = 5'(22 - i);
  end
  assign issue = st == READ && credit_ok;

  logic fwe_or;
  logic [22:0] f_or_new;
  always_ff @(posedge clk) begin
    freed     <= '0;
    init_done <= 1'b0;
    if (fwe_or) f_or <= f_or | f_or_new;
    case (st)
      INIT: begin
        cnt <= cnt + 1'b1;
        if (&cnt) begin
          st        <= IDLE;
          init_done <= 1'b1;
        end
      end
      IDLE: begin
        cnt  <= '0;
        pix  <= '0;
        col  <= 1'b0;
        dig  <= $clog2(DG)'(DG - 1);
        bexp <= '0;
        f_or <= g_or[rsel];
        bsat <= g_sat[rsel];
        if (full[rsel]) st <= PREP;
      end
      PREP: begin
        lsh  <= room > 5'd3 ? room - 5'd3 : 5'd0;
        rsh  <= room < 5'd3 ? 2'(5'd3 - room) : 2'd0;
        bexp <= bexp + 6'sd3 - $signed({1'b0, room});
        f_or <= '0;
        st   <= PASS;
      end
      PASS: begin
        cnt      <= cnt + 1'b1;
        wait_cnt <= '0;
        if (&cnt) st <= FLUSH;
      end
      FLUSH: begin
        cnt      <= cnt + 1'b1;                    // keeps the commutators turning
        wait_cnt <= wait_cnt + 1'b1;
        if (wait_cnt == 5'(FLUSH_CLOCKS)) begin
          cnt <= '0;
          dig <= dig - 1'b1;
          st  <= PREP;
          if (dig == '0) begin
            col <= 1'b1;
            dig <= $clog2(DG)'(DG - 1);
            if (col) begin
              st   <= READ;
              oexp <= bexp;
              osat <= bsat;
            end
          end
        end
      end
      READ:
        if (issue) begin
          pix <= pix + 1'b1;
          if (&pix) st <= CLEAR;
        end
      CLEAR: begin
        cnt <= cnt + 1'b1;
        if (&cnt) begin
          st    <= IDLE;
          freed <= {rsel, !rsel};
          rsel  <= !rsel;
        end
      end
      default: st <= INIT;
    endcase
    ca  <= cnt;
    cwe <= st == INIT ? 2'b11 : st == CLEAR ? {rsel, !rsel} : 2'b00;
    if (rst) begin
      st        <= INIT;
      cnt       <= '0;
      rsel      <= 1'b0;
      freed     <= '0;
      init_done <= 1'b0;
      cwe       <= '0;
    end
  end

  // ------------------------------------------------------------------------------------------------------------ addresses of a pass
  // The tiles of one group of four follow each other: they differ in digit dig of the coordinate along the pass.
  logic [LT-1:0]            u, uo;
  logic [LOGG-1:0]          low;                   // digits below dig: the exponent of the twiddle factor
  logic [LOGG-2:0]          px, py;
  logic [LOGG-1:0]          nx, ny, lx, ly;
  logic [18:0][TB-1:0]      wad;                   // write address, taken at 18
  logic [19:0]              pv;                    // valid bits of the transform pipeline
  logic [14:1][1:0]         ph;
  logic [8:1][LOGG-3:0]     ex;

  always_comb begin
    u  = cnt[LT-1:0];
    uo = cnt[TB-1:LT];
    for (int i = 1; i < DG; i++)
      if (dig == $clog2(DG)'(i)) begin
        u[1:0]      = cnt[2*(i-1)+:2];
        u[2*(i-1)+:2] = cnt[1:0];
      end
    low = '0;
    for (int i = 1; i < DG; i++)
      if (dig == $clog2(DG)'(i)) begin
        low = {u, cnt[1:0]} & LOGG'((1 << (2 * i)) - 1);
        low = low << (2 * (DG - 1 - i));
      end
    // read-out: image position modulo G, its digits in reverse order
    {py, px} = pix;
    nx = {{2{!px[LOGG-2]}}, px[LOGG-3:0]};
    ny = {{2{!py[LOGG-2]}}, py[LOGG-3:0]};
    for (int i = 0; i < DG; i++) begin
      lx[2*i+:2] = nx[2*(DG-1-i)+:2];
      ly[2*i+:2] = ny[2*(DG-1-i)+:2];
    end
  end

  always_ff @(posedge clk) begin
    ra  <= st == READ ? {ly[LOGG-1:2], lx[LOGG-1:2]} : col ? {u, uo} : {uo, u};
    wad <= {wad[17:0], ra};
    pv  <= {pv[18:0], st == PASS};
    ph  <= {ph[13:1], cnt[1:0]};
    ex  <= {ex[7:1], low[LOGG-3:0]};
    if (rst) pv <= '0;
  end
  assign wa  = wad[17];
  assign fwe = pv[18];

  // ---------------------------------------------------------------------------------------------------------------- twiddle factors
  logic [3:1][LOGG-1:0] tk;
  logic [3:1][35:0]     tw;
  always_ff @(posedge clk) begin
    tk[1] <= LOGG'(ex[8]);
    tk[2] <= {1'b0, ex[8], 1'b0};
    tk[3] <= LOGG'(ex[8]) + {1'b0, ex[8], 1'b0};
  end
  for (genvar k = 1; k <= 3; k++) begin : g_tw
    logic [35:0] w;
    nufft_twiddle u_tw (.clk, .k(8'(tk[k]) << (8 - LOGG)), .w);
  end
  assign tw = {g_tw[3].w, g_tw[2].w, g_tw[1].w};

  // ------------------------------------------------------------------------------------------------------------ butterflies, 4 per coil
  logic turn;
  assign turn = dig != '0;                         // in the last pass of a direction the four points are in one tile
  logic [COILS-1:0][22:0] for20;
  for (genvar c = 0; c < COILS; c++) begin : g_fft
    logic [767:0] fo;
    assign fo = fout[c];
    tile_t f4, f18;                                // butterfly in the upper index bits, point in the lower; the number is the stage
    always_ff @(posedge clk) begin
      f4      <= col ? transpose(fq[c]) : fq[c];
      fout[c] <= col ? transpose(f18) : f18;
    end
    for (genvar l = 0; l < 4; l++) begin : g_lane
      logic [3:0][47:0] x4, f5, f9, f14, y18;
      assign x4 = f4[4*l+:4];
      always_ff @(posedge clk)
        f5 <= {x4[3][47:24] << lsh, x4[3][23:0] << lsh, x4[2][47:24] << lsh, x4[2][23:0] << lsh,
               x4[1][47:24] << lsh, x4[1][23:0] << lsh, x4[0][47:24] << lsh, x4[0][23:0] << lsh};
      nufft_commutator u_in  (.clk, .turn, .phase(ph[5]), .x(f5), .y(f9));
      nufft_butterfly  u_bf  (.clk, .rsh, .tw, .x(f9), .y(f14));
      nufft_commutator u_out (.clk, .turn, .phase(ph[14]), .x(f14), .y(y18));
    end
    assign f18 = {g_lane[3].y18, g_lane[2].y18, g_lane[1].y18, g_lane[0].y18};
    always_ff @(posedge clk) begin
      logic [22:0] o;
      o = '0;
      for (int i = 0; i < 16; i++) o |= (fo[48*i+:23] ^ {23{fo[48*i+23]}}) | (fo[48*i+24+:23] ^ {23{fo[48*i+47]}});
      for20[c] <= o;
    end
  end
  always_ff @(posedge clk) begin
    logic [22:0] o;
    o = '0;
    for (int c = 0; c < COILS; c++) o |= for20[c];
    f_or_new <= o;
    fwe_or   <= pv[19];
  end

  // ---------------------------------------------------------------------- read-out: deapodization and root of the sum of the squares
  localparam int RT = 9;                           // stage of the radicand
  logic [RT+24:1]           rv, rl;                // valid and last bits of the read-out pipeline
  logic [3:1][3:0]          rb;                    // bank of the pixel
  logic [16:0]              dx2, dy2;
  logic [33:0]              da3;
  logic [17:0]              da4;
  logic [COILS-1:0][47:0]   r4;
  logic [COILS-1:0][1:0][23:0] r6;
  logic [COILS-1:0][1:0][46:0] r7;
  logic [COILS-1:0][47:0]   r8;
  logic [47:0]              r9;
  logic [23:0]              root;

  nufft_deapod u_dx (.clk, .n(7'(px) << (8 - LOGG)), .w(dx2));
  nufft_deapod u_dy (.clk, .n(7'(py) << (8 - LOGG)), .w(dy2));

  always_ff @(posedge clk) begin
    rv  <= {rv[RT+23:1], issue};
    rl  <= {rl[RT+23:1], &pix};
    rb  <= {rb[2:1], ly[1:0], lx[1:0]};
    da3 <= dx2 * dy2;
    da4 <= {1'b0, 17'((da3 + 34'd65536) >> 17)};
    if (rst) rv <= '0;
  end
  for (genvar c = 0; c < COILS; c++) begin : g_post
    logic signed [1:0][41:0] p5;
    always_ff @(posedge clk) begin
      r4[c] <= fq[c][rb[3]];
      for (int h = 0; h < 2; h++) begin
        p5[h]    <= $signed(r4[c][24*h+:24]) * $signed(da4);
        r6[c][h] <= 24'(($signed(p5[h]) + 42'sd65536) >>> 17);
        r7[c][h] <= $signed(r6[c][h]) * $signed(r6[c][h]);
      end
      r8[c] <= r7[c][0] + r7[c][1];
    end
  end
  always_ff @(posedge clk) begin
    logic [47:0] t;
    t = '0;
    for (int c = 0; c < COILS; c++) t += r8[c];
    r9 <= t;
  end
  nufft_sqrt u_sqrt (.clk, .x(r9), .y(root));

  // --------------------------------------------------------------------------------------------- output FIFO, 64 pixels, with credits
  logic [31:0] fifo [64];
  logic [31:0] head;
  logic [6:0]  wp, rp;                             // one bit more than the address: 64 pixels are full, not empty
  logic [6:0]  used;                               // pixels in the pipeline and in the FIFO
  logic        pop;
  assign pop       = wp != rp && (!out_valid || out_ready);
  assign credit_ok = !used[6];
  assign {out_last, out_sat, out_exp, out_mag} = head;
  always_ff @(posedge clk) begin
    if (rv[RT+24]) fifo[wp[5:0]] <= {rl[RT+24], osat, oexp, root};
    if (pop) head <= fifo[rp[5:0]];
  end
  always_ff @(posedge clk) begin
    wp   <= wp + 7'(rv[RT+24]);
    rp   <= rp + 7'(pop);
    used <= used + 7'(issue) - 7'(pop);
    if (pop) out_valid <= 1'b1;
    else if (out_ready) out_valid <= 1'b0;
    if (rst) begin
      wp        <= '0;
      rp        <= '0;
      used      <= '0;
      out_valid <= 1'b0;
    end
  end
endmodule

// One bank of both grids of a coil and the adder for the samples. Each grid belongs either to the samples or to the transform.
module nufft_bank #(parameter int AW = 12) (
  input  logic          clk,
  input  logic [1:0]    take_en,                   // grid takes samples
  input  logic          gsel, rsel,
  input  logic [1:0]    cwe,                       // write zero at ca
  input  logic [AW-1:0] ca,
  input  logic [AW-1:0] gra, gwa,                  // samples: read address (stage 6), write address (stage 9)
  input  logic          gwe,
  input  logic [3:1]    fwd,                       // the word read is out of date, take the sum 1, 2 or 3 places ahead
  input  logic [23:0]   weight,                    // stage 6
  input  logic [31:0]   sample,
  output logic [22:0]   mag,                       // stage 9: OR of the magnitudes of both parts
  output logic          clip,
  input  logic [AW-1:0] tra, twa,                  // transform: read and write address
  input  logic [1:0]    twe,
  input  logic [47:0]   twd,
  output logic [47:0]   q                          // word of grid rsel, 2 clocks after tra
);
  logic [47:0] q0, q1, gq, sum9;
  logic [1:0]  over;
  nufft_ram #(.AW(AW), .DW(48)) u_ram0 (.clk, .raddr(take_en[0] ? gra : tra), .q(q0), .we(cwe[0] || (take_en[0] ? gwe : twe[0])),
    .waddr(cwe[0] ? ca : take_en[0] ? gwa : twa), .wdata(cwe[0] ? 48'd0 : take_en[0] ? sum9 : twd));
  nufft_ram #(.AW(AW), .DW(48)) u_ram1 (.clk, .raddr(take_en[1] ? gra : tra), .q(q1), .we(cwe[1] || (take_en[1] ? gwe : twe[1])),
    .waddr(cwe[1] ? ca : take_en[1] ? gwa : twa), .wdata(cwe[1] ? 48'd0 : take_en[1] ? sum9 : twd));
  assign gq = gsel ? q1 : q0;
  assign q  = rsel ? q1 : q0;
  for (genvar h = 0; h < 2; h++) begin : g_part
    logic signed [40:0] pr;
    logic signed [21:0] inc;
    logic signed [23:0] base, s9, s10, s11;
    logic signed [24:0] sum;
    logic               hi, lo;
    assign base = fwd[1] ? s9 : fwd[2] ? s10 : fwd[3] ? s11 : $signed(gq[24*h+:24]);
    assign sum  = base + inc;
    assign hi   = !sum[24] && sum[23];
    assign lo   = sum[24] && (!sum[23] || sum[22:0] == '0);
    always_ff @(posedge clk) begin
      pr      <= $signed(sample[16*h+:16]) * $signed({1'b0, weight});
      inc     <= 22'((pr + 41'sd262144) >>> 19);
      s9      <= hi ? 24'sh7fffff : lo ? 24'sh800001 : sum[23:0];
      s10     <= s9;
      s11     <= s10;
      over[h] <= hi || lo;
    end
  end
  assign sum9 = {g_part[1].s9, g_part[0].s9};
  assign clip = over != '0;
  assign mag  = (sum9[22:0] ^ {23{sum9[23]}}) | (sum9[46:24] ^ {23{sum9[47]}});
endmodule

// memory of one bank: 2 clocks from the address to the word, old word if the same address is written
module nufft_ram #(parameter int AW = 12, DW = 48) (
  input  logic          clk,
  input  logic [AW-1:0] raddr,
  output logic [DW-1:0] q,
  input  logic          we,
  input  logic [AW-1:0] waddr,
  input  logic [DW-1:0] wdata
);
  logic [DW-1:0] mem [2**AW];
  logic [DW-1:0] q1;
  always_ff @(posedge clk) begin
    if (we) mem[waddr] <= wdata;
    q1 <= mem[raddr];
    q  <= q1;
  end
endmodule

// gridding window: weights of the four grid points around a position with the given fraction, tap 0 is the first point
module nufft_window (
  input  logic             clk,
  input  logic [9:0]       phase,
  output logic [3:0][16:0] tap
);
  logic [67:0] rom [1024];
  initial begin
    `include "window.vh"
  end
  always_ff @(posedge clk) tap <= rom[phase];
endmodule

// exp(j 2 pi k / 256) = {sin, cos} with 16 fraction bits, 2 clocks
module nufft_twiddle (
  input  logic        clk,
  input  logic [7:0]  k,
  output logic [35:0] w
);
  logic [35:0] rom [256];
  logic [35:0] w1;
  initial begin
    `include "twiddle.vh"
  end
  always_ff @(posedge clk) begin
    w1 <= rom[k];
    w  <= w1;
  end
endmodule

// deapodization factor along one axis, 2 clocks
module nufft_deapod (
  input  logic        clk,
  input  logic [6:0]  n,
  output logic [16:0] w
);
  logic [16:0] rom [128];
  logic [16:0] w1;
  initial begin
    `include "deapod.vh"
  end
  always_ff @(posedge clk) begin
    w1 <= rom[n];
    w  <= w1;
  end
endmodule

// 4 x 4 commutator, 4 clocks: with turn = 1 word i of clock t of a group leaves as word t of clock i, otherwise words keep their places
module nufft_commutator (
  input  logic             clk,
  input  logic             turn,
  input  logic [1:0]       phase,                  // clock t of the group at x; must go on counting after the last group
  input  logic [3:0][47:0] x,
  output logic [3:0][47:0] y
);
  logic [47:0]      a1, b3;
  logic [1:0][47:0] a2, b2;                        // delay lines, newest word at 0
  logic [2:0][47:0] a3, b1;
  logic [3:0][47:0] b0;
  logic [3:0][47:0] d, m;
  assign d = {a3[2], a2[1], a1, x[0]};
  always_comb
    for (int j = 0; j < 4; j++) m[j] = turn ? d[phase - 2'(j)] : d[j];
  always_ff @(posedge clk) begin
    a1 <= x[1];
    a2 <= {a2[0], x[2]};
    a3 <= {a3[1:0], x[3]};
    b0 <= {b0[2:0], m[0]};
    b1 <= {b1[1:0], m[1]};
    b2 <= {b2[0], m[2]};
    b3 <= m[3];
  end
  assign y = {b3, b2[1], b1[2], b0[3]};
endmodule

// radix-4 butterfly of the inverse transform, 5 clocks: y[k] = w^k * sum of x[d] * j^(d k), then divided by 2^rsh and rounded.
// Components of x up to 2^(20 + rsh) in magnitude cannot overflow: the sum grows by 4, the rotation by sqrt 2.
module nufft_butterfly (
  input  logic             clk,
  input  logic [1:0]       rsh,
  input  logic [3:1][35:0] tw,                     // valid 2 clocks after x
  input  logic [3:0][47:0] x,
  output logic [3:0][47:0] y
);
  logic signed [23:0] xr0, xi0, xr1, xi1, xr2, xi2, xr3, xi3;
  logic signed [24:0] ar0, ai0, ar1, ai1, ar2, ai2, ar3, ai3;
  logic [3:0][25:0]   br, bi;
  logic signed [25:0] zr3, zi3;
  logic signed [26:0] zr4, zi4;
  assign {xi3, xr3, xi2, xr2, xi1, xr1, xi0, xr0} = x;
  always_ff @(posedge clk) begin
    ar0 <= xr0 + xr2;
    ai0 <= xi0 + xi2;
    ar1 <= xr0 - xr2;
    ai1 <= xi0 - xi2;
    ar2 <= xr1 + xr3;
    ai2 <= xi1 + xi3;
    ar3 <= xr1 - xr3;
    ai3 <= xi1 - xi3;
    br[0] <= ar0 + ar2;
    bi[0] <= ai0 + ai2;
    br[1] <= ar1 - ai3;
    bi[1] <= ai1 + ar3;
    br[2] <= ar0 - ar2;
    bi[2] <= ai0 - ai2;
    br[3] <= ar1 + ai3;
    bi[3] <= ai1 - ar3;
    // the first output has no factor
    zr3 <= br[0];
    zi3 <= bi[0];
    zr4 <= zr3 + $signed({1'b0, 3'b100 >> (2'd3 - rsh)});
    zi4 <= zi3 + $signed({1'b0, 3'b100 >> (2'd3 - rsh)});
    y[0] <= {24'(zi4 >>> rsh), 24'(zr4 >>> rsh)};
  end
  for (genvar k = 1; k < 4; k++) begin : g_rot
    logic signed [17:0] wr, wi;
    logic signed [43:0] rr, ii, ri, ir;
    logic signed [44:0] sr, si;
    assign {wi, wr} = tw[k];
    always_ff @(posedge clk) begin
      rr <= $signed(br[k]) * wr;
      ii <= $signed(bi[k]) * wi;
      ri <= $signed(br[k]) * wi;
      ir <= $signed(bi[k]) * wr;
      sr <= rr - ii + (45'sd32768 <<< rsh);
      si <= ri + ir + (45'sd32768 <<< rsh);
      y[k] <= {24'(si >>> (5'd16 + rsh)), 24'(sr >>> (5'd16 + rsh))};
    end
  end
endmodule

// integer square root, one result bit per stage, 24 clocks
module nufft_sqrt (
  input  logic        clk,
  input  logic [47:0] x,
  output logic [23:0] y
);
  for (genvar i = 1; i <= 24; i++) begin : g_step
    logic [47:0]        a, rad;                    // the two top bits go in next
    logic [24:0]        r, rem;
    logic [23:0]        t, root;
    logic signed [27:0] diff;
    if (i == 1) begin : g_first
      assign a = x;
      assign r = '0;
      assign t = '0;
    end else begin : g_next
      assign a = g_step[i-1].rad;
      assign r = g_step[i-1].rem;
      assign t = g_step[i-1].root;
    end
    assign diff = $signed({1'b0, r, a[47:46]}) - $signed({2'b00, t, 2'b01});
    always_ff @(posedge clk) begin
      rad  <= {a[45:0], 2'b00};
      rem  <= diff[27] ? {r[22:0], a[47:46]} : diff[24:0];
      root <= {t[22:0], !diff[27]};
    end
  end
  assign y = g_step[24].root;
endmodule
