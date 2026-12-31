// turbo_dec: decoder for the turbo code of LTE (3GPP TS 36.212, 5.1.3), all 188 block sizes K = 40 .. 6144.
//
// The code has rate 1/3: two recursive convolutional encoders with 8 states (feedback 1 + D^2 + D^3, output 1 + D + D^3), the second
// one behind the quadratic permutation interleaver Pi(i) = (f1 i + f2 i^2) mod K, each brought back to state 0 with 3 tail bits.
// The decoder runs the max-log-MAP algorithm on the two codes in turn (half iterations) and passes extrinsic values between them.
//
// Input, valid / ready, two steps per clock, (K + 4) / 2 beats per block:
//   in_llr[s][n]   soft bit of stream d(n) of the standard at step 2 * beat + s, two's complement, positive: the bit is 1. Steps K to
//                  K + 3 carry the 12 tail bits in the order of the standard
//   in_k, in_iter, in_stop, in_crc    taken with the first beat: block size, largest number of iterations (1 to 15; 0 counts as 1),
//                  stop when two half iterations in a row give the same bits, checksum 0: CRC24A, 1: CRC24B
//   A first beat with a size that LTE does not have is dropped, in_error is high in the next clock and a first beat is expected again.
// Output, valid / ready, two bits per clock, K / 2 beats, out_bit[0] is the earlier one. With out_last:
//   out_crc_ok     the K bits, of which the last 24 are the checksum, leave no remainder
//   out_half       half iterations done
// Rate matching, removal of filler bits and the division into blocks are outside of this unit.
//
// Parallel operation. A block is cut into P windows of W = K / P steps, each with a decoder unit and a memory bank of its own:
// P = 8 up to K = 512, 16 up to 1024 and 32 above, but not more than NP. In interleaved order all units read the same address of
// different banks: with Pi(j + t W) = r + W b(t), the address r does not depend on t and b(t) = b(0) + c(j) t + W f2 t^2 mod P. c is
// odd and f2 even, so bit k of b(t) is bit k of t, inverted or not depending on the lower bits of t only. log2(P) layers of
// 2 x 2 switches therefore do the permutation, and the same layers in reverse order undo it.
//
// Unit. Sub-windows of 32 steps: the forward metrics are computed as the data arrive and are stored with them, then the backward
// recursion runs over the sub-window and gives the extrinsic values. The metrics at the borders of windows and
// sub-windows are those of the previous iteration (0 in the first one). State metrics are 12 bits wide and wrap around; their
// differences stay below 1760. Extrinsic values are multiplied by 3/4 and limited to -128 .. 127.
//
// Time for a half iteration: W + min(W, 32) + 24 clocks if W is up to 32 or a multiple of 32, otherwise W rounded up to a
// multiple of 32, plus W mod 32, plus 24. A block takes 21 clocks more, from its last input
// beat to its first output bits. Two blocks of input and of output are stored, so that input,
// decoding and output of successive blocks overlap.
//
// Reset: one clock is enough; it drops all blocks.
//
// Parameter: NP = 8, 16 or 32 decoder units.

module turbo_dec #(
  parameter int NP = 32
) (
  input  logic                 clk,
  input  logic                 rst,
  input  logic                 in_valid,
  output logic                 in_ready,
  input  logic [1:0][2:0][5:0] in_llr,
  input  logic [12:0]          in_k,
  input  logic [3:0]           in_iter,
  input  logic                 in_stop,
  input  logic                 in_crc,
  output logic                 in_error,
  output logic                 out_valid,
  input  logic                 out_ready,
  output logic [1:0]           out_bit,
  output logic                 out_last,
  output logic                 out_crc_ok,
  output logic [4:0]           out_half
);
  localparam int PB = $clog2(NP);                  // bits of a bank number
  localparam int LW = 13 - PB;                     // bits of a window length and of a position in a window
  localparam int SB = LW - 5;                      // bits of a sub-window number

  typedef struct packed {
    logic [11:0]   half_k;                         // K / 2
    logic [LW-1:0] w;                              // window length
    logic [PB-1:0] pmask;                          // P - 1
    logic [7:0]    size;                           // line of the interleaver table
    logic [3:0]    iter;
    logic          stop;
    logic          crc;
  } cfg_t;

  // --------------------------------------------------------------------------------------------------------------- block size
  cfg_t in_cfg;
  logic in_legal;
  always_comb begin
    in_cfg.half_k = in_k[12:1];
    in_cfg.iter   = in_iter == '0 ? 4'd1 : in_iter;
    in_cfg.stop   = in_stop;
    in_cfg.crc    = in_crc;
    if (in_k <= 13'd512) begin
      in_legal    = in_k >= 13'd40 && in_k[2:0] == '0;
      in_cfg.size = 8'(in_k[12:3]) - 8'd5;
    end else if (in_k <= 13'd1024) begin
      in_legal    = in_k[3:0] == '0;
      in_cfg.size = 8'(in_k[12:4]) + 8'd27;
    end else if (in_k <= 13'd2048) begin
      in_legal    = in_k[4:0] == '0;
      in_cfg.size = 8'(in_k[12:5]) + 8'd59;
    end else begin
      in_legal    = in_k <= 13'd6144 && in_k[5:0] == '0;
      in_cfg.size = 8'(in_k[12:6]) + 8'd91;
    end
    if (in_k <= 13'd512 || NP == 8) begin
      in_cfg.w     = LW'(in_k >> 3);
      in_cfg.pmask = PB'(7);
    end else if (in_k <= 13'd1024 || NP == 16) begin
      in_cfg.w     = LW'(in_k >> 4);
      in_cfg.pmask = PB'(15);
    end else begin
      in_cfg.w     = LW'(in_k >> 5);
      in_cfg.pmask = PB'(31);
    end
  end

  // -------------------------------------------------------------------------------------------------------- input, two buffers
  cfg_t [1:0]       cfg;
  cfg_t             lcfg;                          // block being loaded
  logic [1:0]       full;                          // buffer holds a complete block
  logic             lb, db;                        // buffer that is loaded / decoded
  logic [3:0][35:0] tail;                          // by {buffer, encoder}: x, z, x, z, x, z of the tail
  logic             lrun;                          // first beat has been taken
  logic [11:0]      lcnt;                          // beat
  logic [PB-1:0]    lt0, lt1;                      // bank and position of the two steps
  logic [LW-1:0]    lj0, lj1;
  logic             take, start_ok;
  logic             block_done;

  assign lcfg     = cfg[lb];
  assign in_ready = !full[lb];
  assign take     = in_valid && in_ready;
  assign start_ok = take && !lrun && in_legal;

  turbo_walk #(.PB(PB), .LW(LW)) u_lwalk (.clk, .clear(take && !lrun && !in_legal || rst), .step(take), .w(lrun ? lcfg.w : '1),
    .t0(lt0), .j0(lj0), .t1(lt1), .j1(lj1), .rewind(take && lrun && lcnt == lcfg.half_k + 12'd1));

  always_ff @(posedge clk) begin
    in_error <= take && !lrun && !in_legal;
    if (start_ok) begin
      cfg[lb] <= in_cfg;
      lrun    <= 1'b1;
      lcnt    <= 12'd1;
    end else if (take && lrun) begin
      lcnt <= lcnt + 1'b1;
      if (lcnt == lcfg.half_k)         tail[{lb, 1'b0}] <= in_llr;
      if (lcnt == lcfg.half_k + 12'd1) begin
        tail[{lb, 1'b1}] <= in_llr;
        lrun        <= 1'b0;
        full[lb]    <= 1'b1;
        lb          <= !lb;
      end
    end
    if (block_done) full[db] <= 1'b0;
    if (rst) begin
      in_error <= 1'b0;
      lrun     <= 1'b0;
      full     <= '0;
      lb       <= 1'b0;
    end
  end

  // write port of the channel memories, one clock later
  logic                   lwe;
  logic                   wb;
  logic [PB-1:0]          wt0, wt1;
  logic [LW-1:0]          wj0, wj1;
  logic [1:0][2:0][5:0]   wd;
  always_ff @(posedge clk) begin
    lwe <= start_ok || take && lrun && lcnt < lcfg.half_k;
    wb  <= lb;
    wt0 <= lt0;
    wt1 <= lt1;
    wj0 <= lj0;
    wj1 <= lj1;
    wd  <= in_llr;
    if (rst) lwe <= 1'b0;
  end

  // ------------------------------------------------------------------------------------------------- sequence of half iterations
  typedef enum logic [2:0] {IDLE, TABLE, DIVIDE, PREPARE, START, RUN, NEXT} state_t;
  state_t        st;
  cfg_t          c;                                // block being decoded
  logic [3:0]    cnt;
  logic [4:0]    hc;                               // half iterations before the present one
  logic          half, it;                         // code 0 or 1; lowest bit of the iteration
  logic          first;                            // first iteration: no values from the one before
  logic          ob;                               // output buffer written
  logic [1:0]    ofull;                            // output buffer waits for its read-out or is read
  logic          half_done;
  logic          differ;                           // a bit of this half iteration is not that of the one before
  logic          enough;

  assign half   = hc[0];
  assign it     = hc[1];
  assign first  = hc[4:1] == '0;
  assign enough = hc == {c.iter, 1'b0} - 5'd1 || c.stop && hc != '0 && !differ;
  assign block_done = st == NEXT && enough;

  always_ff @(posedge clk) begin
    cnt <= cnt + 1'b1;
    case (st)
      IDLE: begin
        c   <= cfg[db];
        hc  <= '0;
        cnt <= '0;
        if (full[db] && !ofull[ob]) st <= TABLE;
      end
      TABLE: if (cnt[1:0] == 2'd2) begin
        st  <= DIVIDE;
        cnt <= '0;
      end
      DIVIDE:  if (cnt == 4'd10) st <= PREPARE;
      PREPARE: st <= START;
      START:   st <= RUN;
      RUN:     if (half_done) st <= NEXT;
      NEXT: begin
        hc <= hc + 1'b1;
        st <= enough ? IDLE : START;
        if (enough) begin
          db <= !db;
          ob <= !ob;
        end
      end
      default: st <= IDLE;
    endcase
    if (rst) begin
      st <= IDLE;
      db <= 1'b0;
      ob <= 1'b0;
    end
  end

  // -------------------------------------------------------------------------------------------------------------- interleaver
  // f1 + f2 and 2 f2 are divided by W; from then on positions are kept as quotient (bank, modulo P) and remainder (address).
  logic [8:0]              f1;
  logic [9:0]              f2;
  logic [1:0][10:0]        num;                    // dividends, quotients come in from the right
  logic [1:0][LW-1:0]      rem;
  logic [1:0][LW:0]        dif;
  logic [LW-1:0]           pr, gr;                 // Pi(j) and its difference to Pi(j + 1): remainders
  logic [PB-1:0]           pq, gq;                 // and quotients
  logic [LW:0]             ps, gs;
  logic                    pc, gc;
  logic [PB-1:0]           wf;                     // W f2
  logic [NP/2-1:0][PB-1:0] e0, e;                  // c(j) t + W f2 t^2 for bank t: value for j = 0 and running value
  logic [NP/2-1:0][PB-1:0] bank;
  logic                    fv;                     // a step is read
  logic [LW-1:0]           fj;                     // its position

  // product modulo NP, 3 to 5 bits: a few adders, not worth a multiplier block
  function automatic logic [PB-1:0] times(input logic [PB-1:0] a, input logic [PB-1:0] b);
    times = '0;
    for (int k = 0; k < PB; k++) if (a[k]) times = times + PB'(b << k);
  endfunction

  turbo_table u_table (.clk, .size(c.size), .f1, .f2);

  always_comb begin
    dif[0] = {rem[0], num[0][10]} - {1'b0, c.w};
    dif[1] = {rem[1], num[1][10]} - {1'b0, c.w};
    ps = pr + gr;
    pc = ps >= {1'b0, c.w};
    gs = gr + rem[1];
    gc = gs >= {1'b0, c.w};
    for (int t = 0; t < NP / 2; t++) bank[t] = (pq + e[t]) & c.pmask;
  end
  always_ff @(posedge clk) begin
    if (st == TABLE) begin
      num[0] <= 11'(f1) + 11'(f2);
      num[1] <= {f2, 1'b0};
      rem    <= '0;
    end else if (st == DIVIDE) begin
      num[0] <= {num[0][9:0], !dif[0][LW]};
      num[1] <= {num[1][9:0], !dif[1][LW]};
      rem[0] <= dif[0][LW] ? {rem[0][LW-2:0], num[0][10]} : dif[0][LW-1:0];
      rem[1] <= dif[1][LW] ? {rem[1][LW-2:0], num[1][10]} : dif[1][LW-1:0];
    end
    wf <= times(PB'(c.w), PB'(f2));
    if (st == PREPARE)
      for (int t = 0; t < NP / 2; t++) e0[t] <= times(PB'(t), PB'(f1)) + times(PB'(t * t), wf);
    if (st == START) begin
      pr <= '0;
      pq <= '0;
      gr <= rem[0];
      gq <= PB'(num[0]);
      e  <= e0;
    end else begin
      pr <= pc ? LW'(ps - {1'b0, c.w}) : LW'(ps);
      pq <= pq + gq + PB'(pc);
      gr <= gc ? LW'(gs - {1'b0, c.w}) : LW'(gs);
      gq <= gq + PB'(num[1]) + PB'(gc);
      for (int t = 0; t < NP / 2; t++) e[t] <= e[t] + times(PB'(2 * t), PB'(f2));
    end
  end

  // ------------------------------------------------------------------------------- forward pass: read, permutation, forward metrics
  logic [LW-1:0]           last_j;                 // W - 1
  logic [6:1]              v, vlast;               // stages: 1 address, 3 memory output, 5 permuted, 6 sum of the soft values
  logic                    vfirst5;
  logic [6:1][LW-1:0]      vj;
  logic [6:1][LW-1:0]      va;                     // memory address of the step
  logic [6:1][NP/2-1:0][PB-1:0] vb;                // banks of the lower half of the units
  assign last_j = c.w - 1'b1;

  always_ff @(posedge clk) begin
    if (st == START) begin
      fv <= 1'b1;
      fj <= '0;
    end else if (fv) begin
      fj <= fj + 1'b1;
      if (fj == last_j) fv <= 1'b0;
    end
    v       <= {v[5:1], fv};
    vlast   <= {vlast[5:1], fj == last_j};
    vj      <= {vj[5:1], fj};
    va      <= {va[5:1], half ? pr : fj};
    vb      <= {vb[5:1], half ? bank : '0};
    vfirst5 <= vj[4] == '0;
    if (rst) begin
      fv <= 1'b0;
      v  <= '0;
    end
  end

  // ---------------------------------------------------------------------------- backward pass: one sub-window after the other
  logic [SB:0]        ready_sw, next_sw;           // sub-windows stored, sub-windows started
  logic [SB-1:0]      last_sw;
  logic               bv;                          // a step goes to the backward recursion
  logic [4:0]         bpos;
  logic [SB-1:0]      bsw;
  logic               bfirst;                      // first step taken, that is the last one of the sub-window
  logic [15:1]        w, wend;                     // stages of the backward pass; end: last step of the half iteration
  logic [4:1]         wfirst, wzero;
  logic [4:1][SB-1:0] wsw;
  logic [2:1][4:0]    wpos;
  assign last_sw = last_j[LW-1:5];

  always_ff @(posedge clk) begin
    if (v[6] && (&vj[6][4:0] || vlast[6])) ready_sw <= ready_sw + 1'b1;
    if (!bv || bpos == '0) begin
      bv     <= next_sw != ready_sw;
      bfirst <= 1'b1;
      bsw    <= next_sw[SB-1:0];
      bpos   <= next_sw[SB-1:0] == last_sw ? last_j[4:0] : 5'd31;
      if (next_sw != ready_sw) next_sw <= next_sw + 1'b1;
    end else begin
      bpos   <= bpos - 1'b1;
      bfirst <= 1'b0;
    end
    if (st == START) begin
      ready_sw <= '0;
      next_sw  <= '0;
    end
    w      <= {w[14:1], bv};
    wend   <= {wend[14:1], bpos == '0 && bsw == last_sw};
    wfirst <= {wfirst[3:1], bfirst};
    wzero  <= {wzero[3:1], bpos == '0};
    wsw    <= {wsw[3:1], bsw};
    wpos   <= {wpos[1], bpos};
    if (rst) begin
      ready_sw <= '0;
      next_sw  <= '0;
      bv       <= 1'b0;
      w        <= '0;
    end
  end
  assign half_done = w[15] && wend[15];

  // address and permutation of the steps, for the way back
  logic [LW-1:0]                 ba4;
  logic [NP/2-1:0][PB-1:0]       bb4;
  logic [15:5][LW-1:0]           ba;
  logic [13:5][NP/2-1:0][PB-1:0] bb;
  turbo_ram #(.AW(7), .DW(LW + NP / 2 * PB)) u_steps (.clk, .en(1'b1), .we(v[6]), .waddr(vj[6][6:0]), .wdata({vb[6], va[6]}),
    .raddr({wsw[2][1:0], wpos[2]}), .q({bb4, ba4}));
  always_ff @(posedge clk) begin
    ba <= {ba[14:5], ba4};
    bb <= {bb[12:5], bb4};
  end

  // metrics at the end of the block from the tail bits of the code that is decoded; state = {newest, .., oldest register}
  logic [5:0][5:0]       tb;
  logic signed [7:0]     tx2;
  logic [7:0][11:0]      tail_beta;
  always_ff @(posedge clk) begin
    tb  <= tail[{db, half}];
    tx2 <= 8'($signed(tb[4])) + 8'($signed(tb[5]));
    for (int s = 0; s < 8; s++)
      tail_beta[s] <= (s[1] ^ s[0] ? 12'($signed(tb[0])) : 12'd0) + (s[2] ^ s[0] ? 12'($signed(tb[1])) : 12'd0)
                    + (s[2] ^ s[1] ? 12'($signed(tb[2])) : 12'd0) + (s[1] ? 12'($signed(tb[3])) : 12'd0) + (s[2] ? 12'(tx2) : 12'd0);
  end

  // ------------------------------------------------------------------------------------------------------------ banks and units
  logic [NP-1:0][5:0]       sys3;
  logic [NP-1:0][8:0]       ext3;                  // {bit, extrinsic value}
  logic [NP-1:0][14:0]      rd3, rd5;              // before and after the permutation
  logic [NP-1:0][8:0]       new12, new14, new15;
  logic [NP-1:0]            diff12;
  logic [NP:0][95:0]        beta_old;              // backward metrics of the previous iteration
  logic [NP:0][95:0]        alpha_old;             // forward metrics at the window ends
  logic [NP-1:0]            active;
  logic [LW-1:0]            oj0, oj1;
  logic [PB-1:0]            ot0;
  logic                     oce, rb;
  logic [2*NP-1:0]          obits;
  assign alpha_old[0] = '0;                        // not used: the ends of the block are known
  assign beta_old[NP] = '0;

  for (genvar t = 0; t < NP; t++) begin : g_unit
    logic             at0, at1, final_unit;
    logic [1:0][5:0]  sq;
    logic [1:0][11:0] pq2;
    assign at0 = wt0 == PB'(t);
    assign at1 = wt1 == PB'(t);
    assign active[t]  = PB'(t) <= c.pmask;
    assign final_unit = PB'(t) == c.pmask;
    for (genvar s = 0; s < 2; s++) begin : g_sub   // even and odd positions
      logic          hit0, hit1;
      logic [LW-1:0] oj;
      logic          oq;
      assign hit0 = at0 && wj0[0] == 1'(s);
      assign hit1 = at1 && wj1[0] == 1'(s);
      turbo_ram #(.AW(LW), .DW(6)) u_sys (.clk, .en(1'b1), .we(lwe && (hit0 || hit1)), .waddr({wb, hit0 ? wj0[LW-1:1] : wj1[LW-1:1]}),
        .wdata(hit0 ? wd[0][0] : wd[1][0]), .raddr({db, va[1][LW-1:1]}), .q(sq[s]));
      turbo_ram #(.AW(LW), .DW(12)) u_par (.clk, .en(1'b1), .we(lwe && (hit0 || hit1)), .waddr({wb, hit0 ? wj0[LW-1:1] : wj1[LW-1:1]}),
        .wdata(hit0 ? wd[0][2:1] : wd[1][2:1]), .raddr({db, vj[1][LW-1:1]}), .q(pq2[s]));
      assign oj = ot0 == PB'(t) && oj0[0] == 1'(s) ? oj0 : oj1;
      turbo_ram #(.AW(LW), .DW(1)) u_bit (.clk, .en(oce), .we(w[15] && active[t] && ba[15][0] == 1'(s)), .waddr({ob, ba[15][LW-1:1]}),
        .wdata(new15[t][8]), .raddr({rb, oj[LW-1:1]}), .q(oq));
      assign obits[2*t+s] = oq;
    end
    assign sys3[t] = sq[va[3][0]];
    turbo_ram #(.AW(LW), .DW(9)) u_ext (.clk, .en(1'b1), .we(w[15] && active[t]), .waddr(ba[15]), .wdata(new15[t]), .raddr(va[1]), .q(ext3[t]));
    logic [11:0] par3;
    logic [5:0]  par4, par5;
    assign par3 = pq2[vj[3][0]];
    always_ff @(posedge clk) begin
      par4 <= half ? par3[11:6] : par3[5:0];
      par5 <= par4;
    end
    assign rd3[t] = {ext3[t], sys3[t]};
    turbo_unit #(.SB(SB), .FIRST(t == 0)) u_unit (.clk, .first, .half, .it,
      .v5(v[5]), .first5(vfirst5), .v6(v[6]), .last6(vlast[6]), .j6(vj[6][6:0]),
      .sys(rd5[t][5:0]), .ext(rd5[t][13:6]), .old(rd5[t][14]), .par(par5),
      .alpha_left(alpha_old[t]), .alpha_end(alpha_old[t+1]),
      .bsw, .last_sw, .final_unit, .tail_beta, .beta_right(beta_old[t+1]), .beta_old(beta_old[t]),
      .raddr({wsw[2][1:0], wpos[2]}), .wfirst3(wfirst[3]), .final_sw2(wsw[2] == last_sw), .w4(w[4]), .wzero4(wzero[4]), .wsw4(wsw[4]),
      .result(new12[t]), .diff(diff12[t]));
  end

  turbo_permute #(.NP(NP), .DW(15), .INVERSE(0)) u_read  (.clk, .bank0(vb[3]), .bank1(vb[4]), .x(rd3), .y(rd5));
  turbo_permute #(.NP(NP), .DW(9),  .INVERSE(1)) u_write (.clk, .bank0(bb[12]), .bank1(bb[13]), .x(new12), .y(new14));

  logic diff13;
  always_ff @(posedge clk) begin
    new15  <= new14;
    diff13 <= w[12] && (diff12 & active) != '0;
    if (st == START) differ <= 1'b0;
    else if (diff13) differ <= 1'b1;
  end

  // ------------------------------------------------------------------------------------------------------------- output, two buffers
  typedef struct packed {
    logic [11:0]   half_k;
    logic [LW-1:0] w;
    logic          crc;
    logic [4:0]    halves;
  } ocfg_t;
  ocfg_t [1:0]      ocfg;
  ocfg_t            oc;
  logic             orun;                          // buffer rb is read
  logic [11:0]      ocnt;
  logic [PB-1:0]    ot1;
  logic [3:1]       ov, ol, of;                    // stages of the read-out: 2 memory output, 3 selected bits
  logic [2:1]       os0, os1;                      // even or odd half
  logic [2:1][PB-1:0] ou0, ou1;
  logic [1:0]       obit3;
  logic [23:0]      crc, crc_in, crc_next;
  logic             ostep, oend;
  logic             ocrc1, ocrc2, ocrc3;
  logic [4:0]       ohalf1, ohalf2, ohalf3;

  assign oce   = !out_valid || out_ready;
  assign oc    = ocfg[rb];
  assign orun  = ofull[rb];
  assign ostep = oce && orun;
  assign oend  = ocnt == oc.half_k - 12'd1;
  turbo_walk #(.PB(PB), .LW(LW)) u_owalk (.clk, .clear(rst), .step(ostep), .w(oc.w), .t0(ot0), .j0(oj0), .t1(ot1), .j1(oj1), .rewind(ostep && oend));

  // remainder after two more bits, most significant coefficient first
  function automatic logic [23:0] crc_bit(input logic [23:0] r, input logic b, input logic kind);
    crc_bit = {r[22:0], b} ^ (r[23] ? (kind ? 24'h800063 : 24'h864CFB) : 24'd0);
  endfunction
  assign crc_in   = of[3] ? 24'd0 : crc;
  assign crc_next = crc_bit(crc_bit(crc_in, obit3[0], ocrc3), obit3[1], ocrc3);

  always_ff @(posedge clk) begin
    if (block_done) begin
      ofull[ob] <= 1'b1;
      ocfg[ob]  <= {c.half_k, c.w, c.crc, hc + 5'd1};
    end
    if (ostep) begin
      ocnt <= ocnt + 1'b1;
      if (oend) begin
        ocnt      <= '0;
        ofull[rb] <= 1'b0;
        rb        <= !rb;
      end
    end
    if (oce) begin
      ov     <= {ov[2:1], ostep};
      ol     <= {ol[2:1], oend};
      of     <= {of[2:1], ocnt == '0};
      os0    <= {os0[1], oj0[0]};
      os1    <= {os1[1], oj1[0]};
      ou0    <= {ou0[1], ot0};
      ou1    <= {ou1[1], ot1};
      {ocrc3, ocrc2, ocrc1}    <= {ocrc2, ocrc1, oc.crc};
      {ohalf3, ohalf2, ohalf1} <= {ohalf2, ohalf1, oc.halves};
      obit3  <= {obits[{ou1[2], os1[2]}], obits[{ou0[2], os0[2]}]};
      if (ov[3]) crc <= crc_next;
      out_valid  <= ov[3];
      out_bit    <= obit3;
      out_last   <= ol[3];
      out_crc_ok <= ol[3] && crc_next == '0;
      out_half   <= ohalf3;
    end
    if (rst) begin
      ofull     <= '0;
      rb        <= 1'b0;
      ocnt      <= '0;
      ov        <= '0;
      out_valid <= 1'b0;
    end
  end
endmodule

// One max-log-MAP unit. State s = {s1, s2, s3}, s1 the newest register. For input u: a = u ^ s2 ^ s3, next state {a, s1, s2}, parity bit
// a ^ s1 ^ s3. A branch with u = 1 adds the soft value of the input, one with parity 1 that of the parity bit.
module turbo_unit #(
  parameter int SB    = 3,
  parameter bit FIRST = 0                          // first unit: the block starts in state 0
) (
  input  logic             clk,
  input  logic             first, half, it,
  input  logic             v5, first5, v6, last6,  // forward pass
  input  logic [6:0]       j6,
  input  logic [5:0]       sys,                    // stage 5
  input  logic [7:0]       ext,
  input  logic             old,                    // bit of the previous half iteration
  input  logic [5:0]       par,
  input  logic [95:0]      alpha_left,             // of the unit before, previous iteration
  output logic [95:0]      alpha_end,
  input  logic [SB-1:0]    bsw, last_sw,           // backward pass
  input  logic             final_unit,
  input  logic [7:0][11:0] tail_beta,
  input  logic [95:0]      beta_right,             // of the unit behind
  output logic [95:0]      beta_old,
  input  logic [6:0]       raddr,
  input  logic             wfirst3, final_sw2, w4, wzero4,
  input  logic [SB-1:0]    wsw4,
  output logic [8:0]       result,                 // stage 12: {bit, extrinsic value}
  output logic             diff
);
  typedef logic [7:0][11:0] metric_t;
  function automatic logic [11:0] larger(input logic [11:0] a, input logic [11:0] b);
    logic [11:0] d;
    d = a - b;                                     // the values wrap around, their difference does not
    larger = d[11] ? b : a;
  endfunction

  // one step: metrics x, soft value a of the input bit, p of the parity bit, ap = a + p
  function automatic logic [95:0] forward(input logic [95:0] x, input logic [11:0] a, input logic [11:0] ap, input logic [11:0] p);
    logic [11:0] m0, m1;
    logic        u, z;
    for (int n = 0; n < 8; n++) begin              // next state {a, s1, s2}; from s3 = 0 and, with u and z inverted, from s3 = 1
      u  = n[2] ^ n[0];
      z  = n[2] ^ n[1];
      m0 = x[24*(n%4)+:12] + (u ? (z ? ap : a) : (z ? p : 12'd0));
      m1 = x[24*(n%4)+12+:12] + (u ? (z ? 12'd0 : p) : (z ? a : ap));
      forward[12*n+:12] = larger(m0, m1);
    end
  endfunction
  function automatic logic [95:0] backward(input logic [95:0] x, input logic [11:0] a, input logic [11:0] ap, input logic [11:0] p);
    logic [11:0] m0, m1;
    logic        f, z;
    for (int s = 0; s < 8; s++) begin              // state {s1, s2, s3}; input 0 and, with z inverted, 1
      f  = s[1] ^ s[0];
      z  = f ^ s[2] ^ s[0];
      m0 = x[12*(4*int'(f)+s/2)+:12] + (z ? p : 12'd0);
      m1 = x[12*(4*int'(!f)+s/2)+:12] + (z ? a : ap);
      backward[12*s+:12] = larger(m0, m1);
    end
  endfunction

  // ---------------------------------------------------------------------------------------------------------- forward recursion
  logic signed [8:0] a6, ap6;                      // soft value of the input; with that of the parity bit
  logic signed [5:0] p6;
  logic              old6;
  metric_t           alpha, alpha_next, alpha_start;
  logic [1:0][95:0]  alpha_store;                  // at the end of the window, one per code

  assign alpha_next = forward(alpha, 12'(a6), 12'(ap6), 12'(p6));
  if (FIRST) begin : g_start
    assign alpha_start = {{7{12'hd00}}, 12'd0};     // the other states: -768
  end else begin : g_inner
    assign alpha_start = first ? '0 : alpha_left;
  end
  assign alpha_end = alpha_store[half];
  always_ff @(posedge clk) begin
    a6   <= 9'($signed(sys)) + (first && !half ? 9'd0 : 9'($signed(ext)));
    ap6  <= 9'($signed(sys)) + (first && !half ? 9'd0 : 9'($signed(ext))) + 9'($signed(par));
    p6   <= par;
    old6 <= old;
    if (v5 && first5) alpha <= alpha_start;
    else if (v6)      alpha <= alpha_next;
    if (v6 && last6) alpha_store[half] <= alpha_next;
  end

  // ------------------------------------------------------------------------------------------- store of the sub-windows, 4 x 32 steps
  metric_t           alpha4;
  logic signed [8:0] a4, ap4;
  logic signed [5:0] p4;
  logic              old4;
  turbo_ram #(.AW(7), .DW(121)) u_store (.clk, .en(1'b1), .we(v6), .waddr(j6), .wdata({alpha, a6, ap6, p6, old6}), .raddr, .q({alpha4, a4, ap4, p4, old4}));

  // --------------------------------------------------------------------------------------------------------- backward recursion
  metric_t       beta, beta_next, beta_save;
  logic [95:0]   beta_start;
  logic          save5;
  logic [SB-1:0] wsw5;
  turbo_ram #(.AW(SB + 2), .DW(96)) u_border (.clk, .en(1'b1), .we(save5), .waddr({it, half, wsw5}), .wdata(beta_save),
    .raddr({!it, half, bsw == last_sw ? SB'(0) : bsw + 1'b1}), .q(beta_old));

  assign beta_next = backward(beta, 12'(a4), 12'(ap4), 12'(p4));
  always_ff @(posedge clk) begin
    beta_start <= final_sw2 && final_unit ? tail_beta : first ? '0 : final_sw2 ? beta_right : beta_old;
    beta       <= wfirst3 ? beta_start : beta_next;
    beta_save  <= beta_next;
    save5      <= w4 && wzero4;
    wsw5       <= wsw4;
  end

  // ------------------------------------------------------------------------------------------- soft output, stages 5 to 12
  logic [15:0][11:0]          b5;                  // by {u, z, s3, s2}: input bit, parity bit, state
  logic [7:0][11:0]           b6;                  // {u, z, s3}
  logic [3:0][11:0]           b7, b8;              // {u, z}
  logic [1:0][11:0]           b9;
  logic signed [11:0]         e10;
  logic signed [12:0]         e11, l10;
  logic                       bit11;
  logic signed [5:0]          p5, p7, p6b;
  logic signed [10:5][8:0]    ad;
  logic [11:5]                oldd;
  logic signed [13:0]         e11_next;            // three times e10
  assign e11_next = 14'(e10) + 14'(e10) + 14'(e10);
  assign l10 = 13'(e10) + 13'($signed(ad[10]));
  always_ff @(posedge clk) begin
    for (int i = 0; i < 16; i++) begin
      logic a, s1, u, z, s3, s2;
      {u, z, s3, s2} = i[3:0];
      s1 = u ^ z ^ s2;                             // from z = u ^ s1 ^ s2
      a  = u ^ s2 ^ s3;
      b5[i] <= alpha4[{s1, s2, s3}] + beta[{a, s1, s2}];
    end
    for (int i = 0; i < 8; i++) b6[i] <= larger(b5[2*i], b5[2*i+1]);
    for (int i = 0; i < 4; i++) begin
      b7[i] <= larger(b6[2*i], b6[2*i+1]);
      b8[i] <= b7[i] + (i[0] ? 12'(p7) : 12'd0);
    end
    for (int i = 0; i < 2; i++) b9[i] <= larger(b8[2*i], b8[2*i+1]);
    {p7, p6b, p5} <= {p6b, p5, p4};
    ad    <= {ad[9:5], a4};
    oldd  <= {oldd[10:5], old4};
    e10   <= b9[1] - b9[0];
    e11   <= 13'(e11_next >>> 2);
    bit11 <= l10 > 0;
    result <= {bit11, e11 > 13'sd127 ? 8'h7f : e11 < -13'sd128 ? 8'h80 : e11[7:0]};
    diff   <= bit11 != oldd[11];
  end
endmodule

// Permutation of the banks, 2 clocks. bank0 and bank1 hold b(t) for the units of the lower half, bank1 one clock later.
// INVERSE = 0: y[t] = x[b(t)]; INVERSE = 1: y[b(t)] = x[t].
module turbo_permute #(parameter int NP = 32, DW = 15, parameter bit INVERSE = 0) (
  input  logic                            clk,
  input  logic [NP/2-1:0][$clog2(NP)-1:0] bank0, bank1,
  input  logic [NP-1:0][DW-1:0]           x,
  output logic [NP-1:0][DW-1:0]           y
);
  localparam int PB = $clog2(NP);
  localparam int CUT = PB / 2;                     // layers before the register
  for (genvar l = 0; l < PB; l++) begin : g_layer
    localparam int K = INVERSE ? PB - 1 - l : l;   // bit of the bank number
    logic [NP-1:0][DW-1:0] i, o;
    logic [NP/2-1:0][PB-1:0] bank;
    assign bank = l < CUT ? bank0 : bank1;
    if (l == 0) begin : g_in
      assign i = x;
    end else if (l == CUT) begin : g_reg
      always_ff @(posedge clk) i <= g_layer[l-1].o;
    end else begin : g_wire
      assign i = g_layer[l-1].o;
    end
    for (genvar t = 0; t < NP; t++) begin : g_t
      assign o[t] = bank[t % (1 << K)][K] ? i[t ^ (1 << K)] : i[t];
    end
  end
  always_ff @(posedge clk) y <= g_layer[PB-1].o;
endmodule

// Bank and position of two successive steps of a block that is cut into windows of w steps
module turbo_walk #(parameter int PB = 5, LW = 8) (
  input  logic          clk,
  input  logic          clear, rewind,             // back to step 0
  input  logic          step,                      // two steps on
  input  logic [LW-1:0] w,
  output logic [PB-1:0] t0, t1,
  output logic [LW-1:0] j0, j1
);
  logic [LW:0] j2;
  logic        wrap1, wrap2;
  assign j2    = {1'b0, j0} + (LW+1)'(2);
  assign wrap1 = j0 == w - 1'b1;
  assign wrap2 = j2 >= {1'b0, w};
  assign j1    = wrap1 ? '0 : j0 + 1'b1;
  assign t1    = t0 + PB'(wrap1);
  always_ff @(posedge clk)
    if (clear || rewind) begin
      t0 <= '0;
      j0 <= '0;
    end else if (step) begin
      t0 <= t0 + PB'(wrap2);
      j0 <= wrap2 ? LW'(j2 - {1'b0, w}) : LW'(j2);
    end
endmodule

// memory with one write and one read port, 2 clocks from the address to the word
module turbo_ram #(parameter int AW = 8, DW = 9) (
  input  logic          clk,
  input  logic          en,                        // read port
  input  logic          we,
  input  logic [AW-1:0] waddr,
  input  logic [DW-1:0] wdata,
  input  logic [AW-1:0] raddr,
  output logic [DW-1:0] q
);
  logic [DW-1:0] mem [2**AW];
  logic [DW-1:0] q1;
  always_ff @(posedge clk) begin
    if (we) mem[waddr] <= wdata;
    if (en) begin
      q1 <= mem[raddr];
      q  <= q1;
    end
  end
endmodule

// f1 and f2 of the 188 block sizes, 1 clock
module turbo_table (
  input  logic       clk,
  input  logic [7:0] size,
  output logic [8:0] f1,
  output logic [9:0] f2
);
  logic [18:0] rom [256];
  initial begin
    `include "qpp.vh"
  end
  always_ff @(posedge clk) {f1, f2} <= rom[size];
endmodule
