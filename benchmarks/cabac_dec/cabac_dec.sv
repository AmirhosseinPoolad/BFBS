// H.264 / AVC CABAC syntax element decoder (ITU-T H.264 clause 9.3).
//
// The block turns the slice data of an H.264 stream coded with entropy_coding_mode_flag = 1 into syntax element
// values. It holds the arithmetic decoding engine, the 1024 adaptive context models with their initialisation,
// the binarisation of every slice_data( ) element, and the context selection that depends on bins of the same
// element or block (significance map, level and coded_block_pattern contexts included). A macroblock parser drives
// it with one command per element.
//
// Clocking: one bin per clock, regular, bypass or terminating, plus one clock per command. The context of the next
// bin depends on the bin being decoded, so two copies of the walker (cabac_walk) work out the successor for bin = 0
// and for bin = 1, both contexts are read from two copies of the context memory, and the decoded bin selects one.
// A context used twice in a row is forwarded. A result beat leaves two clocks after its last bin. START takes about
// 1035 clocks for the context initialisation, a PCM byte two clocks.
//
// Command port (valid/ready). Each command returns one beat, a residual block one beat per nonzero coefficient.
//   op               cmd_arg                                            m_value
//   0  START         [6:0] SliceQPY (signed), [8:7] cabac_init_idc,     0
//                    3 = I or SI slice
//   1  ENGINE        -            restart after the last I_PCM byte     0
//   2  PCM           -            next byte-aligned I_PCM sample        byte
//   3  SKIP_P        [1:0] inc    mb_skip_flag in P and SP slices       flag
//   4  SKIP_B        [1:0] inc    mb_skip_flag in B slices              flag
//   5  FIELD         [1:0] inc    mb_field_decoding_flag                flag
//   6  MB_SI         [1:0] inc, [3:2] inc of the I suffix               mb_type 0..26
//   7  MB_I          [1:0] inc                                          mb_type 0..25
//   8  MB_P          -                                                  mb_type 0..3, 5..30 (intra)
//   9  MB_B          [1:0] inc                                          mb_type 0..22, 23..48 (intra)
//   10 SUB_P         -                                                  sub_mb_type 0..3
//   11 SUB_B         -                                                  sub_mb_type 0..12
//   12 REF           [1:0] inc                                          ref_idx 0..31
//   13 MVDX, 14 MVDY [6:0] absMvdCompA + absMvdCompB, saturated at 127  mvd
//   15 QPD           [0] inc                                            mb_qp_delta
//   16 IPRED         -                                                  8 = prev_intra_pred_mode_flag, else rem 0..7
//   17 ICHROMA       [1:0] inc                                          intra_chroma_pred_mode 0..3
//   18 CBP           condTermFlags: [0] A of block 0, [1] A of block 2, {chroma, luma} coded_block_pattern
//                    [2] B of block 0, [3] B of block 1, chroma bin 0:
//                    [4] A, [5] B, bin 1: [6] A, [7] B,
//                    [8] chroma part present
//   19 T8            [1:0] inc                                          transform_size_8x8_flag
//   20 EOS           -                                                  end_of_slice_flag
//   21 RESID         [3:0] ctxBlockCat 0..13, [4] field macroblock,     signed level, m_pos = index in the block,
//                    [6:5] coded_block_flag inc, [7] coded_block_flag   highest index first; an empty block gives one
//                    present, [8] 8 chroma DC levels (4:2:2)            beat with level 0
// "inc" is ctxIdxInc as formed from the neighbouring macroblocks (9.3.3.1.1). Deriving it needs the picture
// geometry and stays with the parser, as does everything outside slice_data( ).
//
// Stream port: slice data as RBSP bytes (emulation prevention removed) starting after cabac_alignment_one_bit,
// s_last on the last byte of the slice. Bytes are accepted from START on. A START that comes before s_last of the
// previous slice first discards the rest of that slice, which covers cabac_zero_words and slices given up early.
//
// m_last marks the last beat of a command. m_err reports a stream the standard does not allow: bits read beyond
// s_last (stays set until the next START), offset 510 or 511 after START or ENGINE, a terminating 1 whose
// last bit read is not the stop bit 1, ref_idx above 31, mb_qp_delta outside -44..44, an Exp-Golomb order above 21, ctxBlockCat
// 14 or 15, or an unknown op. A command always ends, whatever the stream holds. Elements read after an error in the
// slice are decoded on, but mean nothing.
//
// After end_of_slice_flag = 1 or an I_PCM mb_type the arithmetic code has ended: only START, PCM and ENGINE make sense.
//
// rst is synchronous, active high. After rst the first command has to be START.

package cabac_pkg;
  localparam int LW = 24;                       // level and mvd width, sign included
  localparam logic [1:0] M_REG = 2'd0, M_BYP = 2'd1, M_TERM = 2'd2;

  localparam logic [4:0] OP_START = 5'd0,  OP_ENGINE = 5'd1, OP_PCM = 5'd2,   OP_SKIP_P = 5'd3, OP_SKIP_B = 5'd4,
                         OP_FIELD = 5'd5,  OP_MB_SI = 5'd6,  OP_MB_I = 5'd7,  OP_MB_P = 5'd8,   OP_MB_B = 5'd9,
                         OP_SUB_P = 5'd10, OP_SUB_B = 5'd11, OP_REF = 5'd12,  OP_MVDX = 5'd13,  OP_MVDY = 5'd14,
                         OP_QPD = 5'd15,   OP_IPRED = 5'd16, OP_ICHR = 5'd17, OP_CBP = 5'd18,   OP_T8 = 5'd19,
                         OP_EOS = 5'd20,   OP_RESID = 5'd21;

  // Walker states: what the bin being decoded means.
  typedef enum logic [5:0] {
    W_ADD1, W_ADD2,                             // value += bin, value += 2 * bin
    W_SI, W_I0, W_IT, W_IL, W_IC, W_IC2,        // mb_type of I macroblocks, also as suffix
    W_P0, W_P1, W_P2,                           // mb_type, P
    W_B0, W_B1, W_B4,                           // mb_type, B
    W_SP0, W_SP1, W_SP2,                        // sub_mb_type, P
    W_SB0, W_SB1, W_SB3, W_SB4,                 // sub_mb_type, B
    W_REF, W_QPD,                               // unary
    W_IP0, W_IP1,                               // prev_intra_pred_mode_flag, rem_intra_pred_mode
    W_IH0, W_IH1,                               // intra_chroma_pred_mode
    W_CL, W_CC, W_CC2,                          // coded_block_pattern
    W_MVD, W_EGP, W_EGS, W_SIGN,                // mvd prefix, Exp-Golomb prefix and suffix, sign
    W_CBF, W_SIG, W_LAST, W_LV0, W_LV1,         // residual block
    W_EOS
  } wst_t;

  typedef struct packed {
    wst_t          st;
    logic [1:0]    mode;                        // how the bin is coded
    logic [9:0]    ctx;                         // its context
    logic [LW-1:0] val;                         // value or magnitude so far
    logic [5:0]    cnt;                         // coefficient index or bin count
    logic [4:0]    k;                           // Exp-Golomb order
    logic [6:0]    rem;                         // coefficients found and not yet decoded
    logic [2:0]    eq1;                         // levels of magnitude 1 so far, saturating at 4
    logic [2:0]    gt1;                         // levels above 1 so far, saturating at 4
    logic          big;                         // current level is above 1
  } walk_t;

  typedef struct packed {                       // fixed while a command runs
    logic [4:0] op;
    logic [8:0] arg;
    logic [9:0] sig_base;
    logic [9:0] last_base;
    logic [9:0] abs_base;
    logic [5:0] top;                            // highest coefficient index
    logic       is64;
    logic       dc;                             // chroma DC block
  } cfg_t;

  typedef struct packed {
    logic          emit;                        // a level leaves with this bin
    logic          done;                        // the command ends with this bin, with a result beat
    logic          neg;
    logic          err;
    logic          push;                        // a coefficient index is found
    logic [5:0]    push_idx;
  } act_t;
endpackage

// ---------------------------------------------------------------------------------------------------------------------
// Successor of a walker state for one value of the bin.
module cabac_walk
  import cabac_pkg::*;
(
  input  walk_t s,
  input  cfg_t  c,
  input  logic  b,
  output walk_t n,
  output act_t  a
);
  // Table 9-43: context increments of 8x8 blocks, index 0 on the left.
  localparam logic [255:0] SIG8_FRAME = 256'h0123455443344455_444433677789a987_76bcdb6789ea986b_cdb69ea9bcdbeac0;
  localparam logic [255:0] SIG8_FIELD = 256'h0112233456777845_69aa8bcb99aa8bcb_99aa8bcb99aa8dd9_9aa8dd99aaeeeee0;
  localparam logic [255:0] LAST8      = 256'h0111111111111111_2222222222222222_3333333344444444_5555666677778880;

  logic [5:0] i, ni;
  logic       at_end;
  logic [9:0] sig_inc, last_inc;
  logic [2:0] eq_n, gt_n;
  logic [2:0] gt_cap;
  logic       isuf;                             // the I macroblock tree uses the suffix contexts
  logic [9:0] iofs;
  logic [LW-1:0] ibase;

  // Contexts of significant_coeff_flag at the following index and of last_significant_coeff_flag at this one.
  always_comb begin
    i      = s.cnt;
    ni     = (s.st == W_CBF) ? 6'd0 : s.cnt + 6'd1;
    at_end = (ni == c.top);
    if (c.dc)        sig_inc = c.top[2] ? 10'(ni[2:1]) : 10'(ni[1:0]);
    else if (c.is64) sig_inc = 10'(c.arg[4] ? SIG8_FIELD[{~ni, 2'b11} -: 4] : SIG8_FRAME[{~ni, 2'b11} -: 4]);
    else             sig_inc = 10'(ni);
    if (c.dc)        last_inc = c.top[2] ? 10'(i[2:1]) : 10'(i[1:0]);
    else if (c.is64) last_inc = 10'(LAST8[{~i, 2'b11} -: 4]);
    else             last_inc = 10'(i);
    // Seven indices of a 4:2:2 chroma DC block give i / 2 = 0..3, limited to 2.
    if (c.dc && c.top[2] && ni[2:1] == 2'd3) sig_inc = 10'd2;
    if (c.dc && c.top[2] && i[2:1] == 2'd3)  last_inc = 10'd2;
  end

  always_comb begin
    eq_n   = (!s.big && s.eq1 != 3'd4) ? s.eq1 + 3'd1 : s.eq1;
    gt_n   = ( s.big && s.gt1 != 3'd4) ? s.gt1 + 3'd1 : s.gt1;
    gt_cap = (c.dc && s.gt1 == 3'd4) ? 3'd3 : s.gt1;
  end

  always_comb begin
    isuf = (c.op == OP_MB_P) || (c.op == OP_MB_B);
    case (c.op)
      OP_MB_P: begin iofs = 10'd17; ibase = LW'(5); end
      OP_MB_B: begin iofs = 10'd32; ibase = LW'(23); end
      OP_MB_SI: begin iofs = 10'd3; ibase = LW'(1); end
      default: begin iofs = 10'd3;  ibase = LW'(0); end
    endcase
  end

  always_comb begin
    n          = s;
    n.mode     = M_REG;
    a          = '0;
    case (s.st)
      W_ADD1: begin n.val = s.val + LW'(b); a.done = 1'b1; end
      W_ADD2: begin
        n.val = s.val + LW'({b, 1'b0});
        n.st  = W_ADD1;
        n.ctx = (c.op == OP_MB_I || c.op == OP_MB_SI) ? 10'd10 : s.ctx;
      end

      // ---- mb_type ----
      W_SI: begin
        n.val = '0; n.st = W_I0; n.ctx = 10'd3 + 10'(c.arg[3:2]);
        a.done = !b;
      end
      W_I0: begin
        n.val = ibase; n.st = W_IT; n.mode = M_TERM;
        a.done = !b;
      end
      W_IT: begin
        n.val = b ? s.val + LW'(25) : s.val + LW'(1);
        n.st = W_IL; n.ctx = isuf ? iofs + 10'd1 : 10'd6;
        a.done = b;
      end
      W_IL: begin
        n.val = b ? s.val + LW'(12) : s.val;
        n.st = W_IC; n.ctx = isuf ? iofs + 10'd2 : 10'd7;
      end
      W_IC: begin
        n.st  = b ? W_IC2 : W_ADD2;
        n.ctx = isuf ? (b ? iofs + 10'd2 : iofs + 10'd3) : (b ? 10'd8 : 10'd9);
      end
      W_IC2: begin
        n.val = b ? s.val + LW'(8) : s.val + LW'(4);
        n.st = W_ADD2; n.ctx = isuf ? iofs + 10'd3 : 10'd9;
      end
      W_P0: begin n.st = b ? W_I0 : W_P1; n.ctx = b ? 10'd17 : 10'd15; end
      W_P1: begin n.st = W_P2; n.cnt[0] = b; n.ctx = b ? 10'd17 : 10'd16; end
      W_P2: begin
        n.val = s.cnt[0] ? (b ? LW'(1) : LW'(2)) : (b ? LW'(3) : LW'(0));
        a.done = 1'b1;
      end
      W_B0: begin n.val = '0; n.st = W_B1; n.ctx = 10'd30; a.done = !b; end
      W_B1: begin
        n.st = b ? W_B4 : W_ADD1; n.val = b ? '0 : LW'(1); n.cnt = '0;
        n.ctx = b ? 10'd31 : 10'd32;
      end
      W_B4: begin                                         // four bins, then a fifth or an escape
        n.val = LW'({s.val[2:0], b}); n.cnt = s.cnt + 6'd1; n.ctx = 10'd32;
        if (s.cnt[1:0] == 2'd3) begin
          if (!s.val[2])                  begin n.val = LW'({s.val[1:0], b}) + LW'(3); a.done = 1'b1; end
          else if ({s.val[1:0], b} == 3'd5) n.st = W_I0;
          else if ({s.val[1:0], b} == 3'd6) begin n.val = LW'(11); a.done = 1'b1; end
          else if ({s.val[1:0], b} == 3'd7) begin n.val = LW'(22); a.done = 1'b1; end
          else                            begin n.val = LW'({s.val[2:0], b, 1'b0}) - LW'(4); n.st = W_ADD1; end
        end
      end

      // ---- sub_mb_type ----
      W_SP0: begin n.val = '0;    n.st = W_SP1; n.ctx = 10'd22; a.done = b; end
      W_SP1: begin n.val = LW'(1); n.st = W_SP2; n.ctx = 10'd23; a.done = !b; end
      W_SP2: begin n.val = b ? LW'(2) : LW'(3); a.done = 1'b1; end
      W_SB0: begin n.val = '0; n.st = W_SB1; n.ctx = 10'd37; a.done = !b; end
      W_SB1: begin n.val = LW'(1); n.st = b ? W_SB3 : W_ADD1; n.ctx = b ? 10'd38 : 10'd39; end
      W_SB3: begin n.val = LW'(3); n.st = b ? W_SB4 : W_ADD2; n.ctx = 10'd39; end
      W_SB4: begin n.val = b ? LW'(11) : LW'(7); n.st = b ? W_ADD1 : W_ADD2; end

      // ---- short elements ----
      W_REF: begin
        n.ctx = (s.val == '0) ? 10'd58 : 10'd59;
        n.val = s.val + LW'(b);
        a.err = b && (s.val[4:0] == 5'd31);
        a.done = !b || (s.val[4:0] == 5'd31);
      end
      W_QPD: begin                                        // 1, 2, 3, 4 .. stand for 1, -1, 2, -2 ..
        n.ctx  = (s.val == '0) ? 10'd62 : 10'd63;
        n.val  = b ? s.val + LW'(1) : LW'(s.val[6:1]) + LW'(s.val[0]);
        a.neg  = !b && !s.val[0];
        a.err  = b && (s.val[6:0] == 7'd88);
        a.done = !b || (s.val[6:0] == 7'd88);
      end
      W_IP0: begin n.val = b ? LW'(8) : '0; n.st = W_IP1; n.cnt = '0; n.ctx = 10'd69; a.done = b; end
      W_IP1: begin
        n.val = s.val | (LW'(b) << s.cnt[1:0]);
        n.cnt = s.cnt + 6'd1;
        a.done = (s.cnt[1:0] == 2'd2);
      end
      W_IH0: begin n.val = '0;    n.st = W_IH1; n.ctx = 10'd67; a.done = !b; end
      W_IH1: begin n.val = b ? LW'(2) : LW'(1); n.st = W_ADD1; a.done = !b; end

      // ---- coded_block_pattern ----
      W_CL: begin
        n.val = s.val | (LW'(b) << s.cnt[1:0]);
        n.cnt = s.cnt + 6'd1;
        case (s.cnt[1:0])
          2'd0:    n.ctx = 10'd73 + 10'({c.arg[3], !b});
          2'd1:    n.ctx = 10'd73 + 10'({!s.val[0], c.arg[1]});
          2'd2:    n.ctx = 10'd73 + 10'({!s.val[1], !b});
          default: begin
            n.st = W_CC; n.ctx = 10'd77 + 10'(c.arg[5:4]);
            a.done = !c.arg[8];
          end
        endcase
      end
      W_CC:  begin n.st = W_CC2; n.ctx = 10'd81 + 10'(c.arg[7:6]); a.done = !b; end
      W_CC2: begin n.val[5:4] = {b, !b}; a.done = 1'b1; end

      // ---- mvd, and the parts it shares with coefficient levels ----
      W_MVD: begin
        n.val = s.val + LW'(b);
        n.ctx = ((c.op == OP_MVDX) ? 10'd40 : 10'd47) + ((s.val[3:0] >= 4'd3) ? 10'd6 : 10'd3 + 10'(s.val[1:0]));
        n.k   = 5'd3;
        if (!b) begin
          n.st = W_SIGN; n.mode = M_BYP; a.done = (s.val == '0);
        end else if (s.val[3:0] == 4'd8) begin
          n.st = W_EGP; n.mode = M_BYP;
        end
      end
      W_EGP: begin
        n.mode = M_BYP;
        if (b) begin
          n.val = s.val + (LW'(1) << s.k);
          n.k   = s.k + 5'd1;
          a.err = (s.k == 5'd21);
          a.done = (s.k == 5'd21);
        end else
          n.st = (s.k == '0) ? W_SIGN : W_EGS;
      end
      W_EGS: begin
        n.mode = M_BYP;
        n.k    = s.k - 5'd1;
        n.val  = s.val + (LW'(b) << (s.k - 5'd1));
        if (s.k == 5'd1) n.st = W_SIGN;
      end
      W_SIGN: begin
        a.neg  = b;
        n.rem  = s.rem - 7'd1;
        n.eq1  = eq_n;
        n.gt1  = gt_n;
        n.st   = W_LV0;
        n.ctx  = c.abs_base + ((gt_n != '0) ? 10'd0 : (eq_n == 3'd4) ? 10'd4 : 10'(eq_n) + 10'd1);
        a.emit = 1'b1;
        a.done = (c.op != OP_RESID) || (s.rem == 7'd1);
      end

      // ---- residual block ----
      W_CBF: begin
        n.val = '0; n.cnt = '0; n.st = W_SIG; n.ctx = c.sig_base + sig_inc;
        a.done = !b;
      end
      W_SIG: begin
        if (b) begin
          n.st = W_LAST; n.ctx = c.last_base + last_inc;
          n.rem = s.rem + 7'd1; a.push = 1'b1; a.push_idx = i;
        end else begin
          n.cnt = ni; n.ctx = c.sig_base + sig_inc;
          if (at_end) begin
            n.st = W_LV0; n.ctx = c.abs_base + 10'd1;
            n.rem = s.rem + 7'd1; a.push = 1'b1; a.push_idx = ni;
          end
        end
      end
      W_LAST: begin
        n.cnt = ni; n.st = W_SIG; n.ctx = c.sig_base + sig_inc;
        if (b || at_end) begin n.st = W_LV0; n.ctx = c.abs_base + 10'd1; end
        if (!b && at_end) begin n.rem = s.rem + 7'd1; a.push = 1'b1; a.push_idx = ni; end
      end
      W_LV0: begin
        n.val = b ? LW'(2) : LW'(1); n.big = b; n.k = '0;
        n.st  = b ? W_LV1 : W_SIGN;
        n.mode = b ? M_REG : M_BYP;
        n.ctx = c.abs_base + 10'd5 + 10'(gt_cap);
      end
      W_LV1: begin
        n.val = s.val + LW'(b);
        if (!b)                        begin n.st = W_SIGN; n.mode = M_BYP; end
        else if (s.val[3:0] == 4'd14)  begin n.st = W_EGP;  n.mode = M_BYP; end
      end

      default: begin n.val = LW'(b); a.done = 1'b1; end   // W_EOS
    endcase
  end
endmodule

// ---------------------------------------------------------------------------------------------------------------------
module cabac_dec
  import cabac_pkg::*;
(
  input  logic                 clk,
  input  logic                 rst,
  input  logic                 cmd_valid,
  output logic                 cmd_ready,
  input  logic [4:0]           cmd_op,
  input  logic [8:0]           cmd_arg,
  input  logic                 s_valid,
  output logic                 s_ready,
  input  logic [7:0]           s_data,
  input  logic                 s_last,
  output logic                 m_valid,
  input  logic                 m_ready,
  output logic signed [LW-1:0] m_value,
  output logic [5:0]           m_pos,
  output logic                 m_last,
  output logic                 m_err
);
  `include "cabac_init.svh"

  typedef enum logic [2:0] {C_IDLE, C_WALK, C_DRAIN, C_INIT, C_ALIGN, C_LOAD, C_PCM, C_BAD} ctl_t;
  ctl_t  ctl;
  cfg_t  cfg, cfg_n;
  walk_t w, w0, w1, w_first, w_next;
  act_t  a0, a1, act;

  logic accept, step, bin, slot;
  assign cmd_ready = (ctl == C_IDLE);
  assign accept    = cmd_valid && cmd_ready;

  // -------------------------------------------------------------------------------------------------------------------
  // Bit buffer: bits are left-aligned in bb, cnt of them valid. It takes a byte per clock and gives up to 9 bits.
  // After the last byte the buffer reads as zeros and any use of them is an overrun.
  localparam int BW = 24;
  logic [BW-1:0] bb, bb_in, bb_next;
  logic [4:0]    cnt, cnt_in;
  logic          open, ended, overrun, over_now;
  logic          take;
  logic [3:0]    sh;                            // bits removed in this clock

  assign take     = s_valid && s_ready && (ctl != C_DRAIN);
  assign s_ready  = open && !ended && ((ctl == C_DRAIN) || (cnt <= 5'(BW - 8)));
  assign bb_in    = take ? (bb | ({s_data, {(BW-8){1'b0}}} >> cnt)) : bb;
  assign cnt_in   = cnt + {1'b0, take, 3'b000};
  assign bb_next  = bb_in << sh;
  assign over_now = ({1'b0, sh} > cnt_in);

  always_ff @(posedge clk) begin
    bb  <= bb_next;
    cnt <= over_now ? 5'd0 : cnt_in - {1'b0, sh};
    if (over_now)                    overrun <= 1'b1;
    if (s_valid && s_ready && s_last) ended  <= 1'b1;
    if (rst) begin
      open <= 1'b0; ended <= 1'b0;
    end
    // START takes effect here once the previous slice is out of the way.
    if (rst || (ctl == C_DRAIN && (!open || ended))) begin
      open    <= !rst;
      ended   <= 1'b0;
      overrun <= 1'b0;
      cnt     <= '0;
      bb      <= '0;
    end
  end

  // -------------------------------------------------------------------------------------------------------------------
  // Context initialisation: preCtxState = Clip3( 1, 126, ( ( m * Clip3( 0, 51, SliceQPY ) ) >> 4 ) + n ).
  logic [15:0] mn_rom [4096];
  logic [255:0] mn_row;
  initial begin
    for (int r = 0; r < 256; r++) begin
      mn_row = init_row(8'(r));
      for (int e = 0; e < 16; e++) mn_rom[16 * r + e] = mn_row[255 - 16 * e -: 16];
    end
  end

  logic [15:0]        mn_q;
  logic signed [6:0]  qp_in;
  logic [5:0]         qp;
  logic [1:0]         idc;
  logic [10:0]        ini_idx;
  logic [3:0]         ini_v;
  logic [9:0]         ini_a1, ini_a2, ini_a3, ini_a4;
  logic signed [14:0] ini_prod;
  logic signed [7:0]  ini_n;
  logic signed [11:0] ini_sum;
  logic [6:0]         ini_pre, ini_state;

  assign qp_in = cmd_arg[6:0];
  always_ff @(posedge clk) mn_q <= mn_rom[{idc, ini_idx[9:0]}];
  always_ff @(posedge clk) begin
    if (accept) begin
      idc <= cmd_arg[8:7];
      qp  <= qp_in[6] ? 6'd0 : (qp_in > 7'sd51) ? 6'd51 : qp_in[5:0];
    end
    ini_idx  <= (ctl != C_INIT) ? '0 : ini_idx[10] ? ini_idx : ini_idx + 11'd1;
    ini_v    <= {ini_v[2:0], (ctl == C_INIT) && !ini_idx[10]};
    ini_a1   <= ini_idx[9:0];
    ini_a2   <= ini_a1;
    ini_a3   <= ini_a2;
    ini_a4   <= ini_a3;
    ini_prod <= $signed(mn_q[15:8]) * $signed({1'b0, qp});
    ini_n    <= mn_q[7:0];
    ini_sum  <= 12'(ini_prod >>> 4) + 12'(ini_n);
    ini_state <= ini_pre[6] ? {ini_pre[5:0], 1'b1} : {~ini_pre[5:0], 1'b0};
    if (rst) ini_v <= '0;
  end
  assign ini_pre = (ini_sum < 12'sd1) ? 7'd1 : (ini_sum > 12'sd126) ? 7'd126 : ini_sum[6:0];

  // -------------------------------------------------------------------------------------------------------------------
  // Context memories {pStateIdx, valMPS}: two equal copies, read for bin = 0 and bin = 1.
  logic [6:0] ctx_mem0 [1024];
  logic [6:0] ctx_mem1 [1024];
  logic [6:0] rd0, rd1, fwd, cs, cs_next, wd;
  logic       sel, use_fwd, we, re;
  logic [9:0] wa, ra0, ra1;

  assign re  = accept || step;
  assign ra0 = accept ? w_first.ctx : w0.ctx;
  assign ra1 = w1.ctx;
  assign we  = ini_v[3] || (step && w.mode == M_REG);
  assign wa  = ini_v[3] ? ini_a4 : w.ctx;
  assign wd  = ini_v[3] ? ini_state : cs_next;
  always_ff @(posedge clk) begin
    if (we) ctx_mem0[wa] <= wd;
    if (re) rd0 <= ctx_mem0[ra0];
  end
  always_ff @(posedge clk) begin
    if (we) ctx_mem1[wa] <= wd;
    if (re) rd1 <= ctx_mem1[ra1];
  end
  always_ff @(posedge clk) begin
    if (accept) begin
      sel     <= 1'b0;
      use_fwd <= 1'b0;
    end else if (step) begin
      sel     <= bin;
      use_fwd <= (w.mode == M_REG) && (w_next.ctx == w.ctx);
      fwd     <= cs_next;
    end
  end
  assign cs = use_fwd ? fwd : sel ? rd1 : rd0;

  // -------------------------------------------------------------------------------------------------------------------
  // Arithmetic decoding engine (9.3.3.2). Table 9-44 as {q=0, q=1, q=2, q=3} per state, table 9-45 for the LPS path;
  // state 0 is on the left in both.
  localparam logic [2047:0] RANGE_LPS = {
    256'h80b0d0f0_80a7c5e3_809ebbd8_7b96b2cd_748ea9c3_6f87a0b9_698098af_647a90a6,
    256'h5f74899e_5a6e8296_55687b8e_51637587_4d5e6f80_4959697a_45556474_42505f6e,
    256'h3e4c5a68_3b485663_3845515e_35414d59_333e4955_303b4550_2e38424c_2b353f48,
    256'h29323b45_27303841_252d363e_232b333b_21293038_20272e35_1e252b32_1d232930,
    256'h1b21272d_1a1f252b_181e2329_171c2127_161b2025_151a1e23_14181d21_13171b1f,
    256'h12161a1e_1115191c_1014171b_0f131619_0e121518_0e111417_0d101316_0c0f1215,
    256'h0c0e1114_0b0e1013_0b0d0f12_0a0c0f11_0a0c0e10_090b0d0f_090b0c0e_080a0c0e,
    256'h08090b0d_07090b0c_07090a0c_07080a0b_0608090b_0607090a_06070809_02020202};
  localparam logic [511:0] NEXT_LPS = {
    256'h00000102_02040405_06070809_090b0b0c_0d0d0f0f_10101212_13131515_16161718,
    256'h18191a1a_1b1b1c1d_1d1e1e1e_1f202021_21212222_23232324_24242525_2526263f};

  logic [8:0]  rng, ofs, rng_sub, rng_n, ofs_n;
  logic [31:0] lps_row;
  logic [7:0]  rlps;
  logic [10:0] diff;                            // offset minus the lower part of the interval, bit 10 = borrow
  logic [9:0]  ofs_in;
  logic [3:0]  sh_bin, sh_lps;
  logic [8:0]  rng_sel, ofs_sel;
  logic        upper, stop_bad;
  logic        last_bit;                        // the bit most recently shifted into the offset

  always_comb begin
    lps_row = RANGE_LPS[{~cs[6:1], 5'd31} -: 32];
    case (rng[7:6])
      2'd0:    rlps = lps_row[31:24];
      2'd1:    rlps = lps_row[23:16];
      2'd2:    rlps = lps_row[15:8];
      default: rlps = lps_row[7:0];
    endcase
    // The offset lies in the upper part of the interval: LPS, bypass bin 1 or terminating bin 1.
    rng_sub = (w.mode == M_REG)  ? rng - {1'b0, rlps} :
              (w.mode == M_TERM) ? rng - 9'd2 : rng;
    ofs_in  = (w.mode == M_BYP)  ? {ofs, bb[BW-1]} : {1'b0, ofs};
    diff    = {1'b0, ofs_in} - {2'b00, rng_sub};
    upper   = !diff[10];
    bin     = (w.mode == M_REG) ? cs[0] ^ upper : upper;

    casez (rlps[7:2])
      6'b1?????: sh_lps = 4'd1;
      6'b01????: sh_lps = 4'd2;
      6'b001???: sh_lps = 4'd3;
      6'b0001??: sh_lps = 4'd4;
      6'b00001?: sh_lps = 4'd5;
      default:   sh_lps = 4'd6;
    endcase

    case (w.mode)
      M_REG:   sh_bin = upper ? sh_lps : {3'd0, !rng_sub[8]};
      M_BYP:   sh_bin = 4'd1;
      default: sh_bin = upper ? 4'd0 : {3'd0, !rng_sub[8]};
    endcase
    rng_sel = (w.mode == M_REG && upper) ? {1'b0, rlps} : rng_sub;
    ofs_sel = upper ? diff[8:0] : ofs_in[8:0];
    if (w.mode == M_BYP) begin
      rng_n = rng;
      ofs_n = ofs_sel;
    end else begin
      rng_n = rng_sel << sh_bin;
      ofs_n = 9'({ofs_sel, bb[BW-1 -: 6]} >> (4'd6 - sh_bin));
    end
    if (upper) cs_next = {6'(NEXT_LPS[{~cs[6:1], 3'd7} -: 8]), cs[0] ^ (cs[6:1] == 6'd0)};
    else       cs_next = {(cs[6:1] == 6'd62) ? 6'd62 : cs[6:1] + 6'd1, cs[0]};
    stop_bad = (w.mode == M_TERM) && upper && !last_bit;
  end

  assign step = (ctl == C_WALK) && slot && (cnt >= 5'd6 || ended);

  logic load_go, pcm_go;
  assign load_go = (ctl == C_LOAD) && slot && (cnt >= 5'd9 || ended);
  assign pcm_go  = (ctl == C_PCM) && slot && (cnt[2:0] == 3'd0) && (cnt >= 5'd8 || ended);
  always_comb begin
    sh = 4'd0;
    if (step)                                              sh = sh_bin;
    else if (load_go)                                      sh = 4'd9;
    else if (pcm_go)                                       sh = 4'd8;
    else if (ctl == C_ALIGN || (ctl == C_PCM && slot))     sh = {1'b0, cnt[2:0]};
  end

  always_ff @(posedge clk) begin
    if (load_go) begin
      rng <= 9'd510;
      ofs <= bb[BW-1 -: 9];
      last_bit <= bb[BW-9];
    end else if (step) begin
      rng <= rng_n;
      ofs <= ofs_n;
      case (sh_bin)
        4'd0:    ;
        4'd1:    last_bit <= bb[BW-1];
        4'd2:    last_bit <= bb[BW-2];
        4'd3:    last_bit <= bb[BW-3];
        4'd4:    last_bit <= bb[BW-4];
        4'd5:    last_bit <= bb[BW-5];
        default: last_bit <= bb[BW-6];
      endcase
    end
  end

  // -------------------------------------------------------------------------------------------------------------------
  // First bin of a command.
  logic [9:0] cbf_ctx;
  logic [3:0] cat;
  assign cat = cmd_arg[3:0];
  always_comb begin
    cfg_n     = '0;
    cfg_n.op  = cmd_op;
    cfg_n.arg = cmd_arg;
    cfg_n.dc  = (cat == 4'd3);
    cfg_n.is64 = (cat == 4'd5) || (cat == 4'd9) || (cat == 4'd13);
    cfg_n.top = 6'd15;
    // Tables 9-34 and 9-40: ctxIdxOffset + ctxIdxBlockCatOffset per block category, {frame, field} for the maps.
    case (cat)
      4'd0:    begin cbf_ctx = 10'd85;   cfg_n.abs_base = 10'd227;  {cfg_n.sig_base, cfg_n.last_base} = cmd_arg[4] ? {10'd277, 10'd338} : {10'd105, 10'd166}; end
      4'd1:    begin cbf_ctx = 10'd89;   cfg_n.abs_base = 10'd237;  {cfg_n.sig_base, cfg_n.last_base} = cmd_arg[4] ? {10'd292, 10'd353} : {10'd120, 10'd181}; cfg_n.top = 6'd14; end
      4'd2:    begin cbf_ctx = 10'd93;   cfg_n.abs_base = 10'd247;  {cfg_n.sig_base, cfg_n.last_base} = cmd_arg[4] ? {10'd306, 10'd367} : {10'd134, 10'd195}; end
      4'd3:    begin cbf_ctx = 10'd97;   cfg_n.abs_base = 10'd257;  {cfg_n.sig_base, cfg_n.last_base} = cmd_arg[4] ? {10'd321, 10'd382} : {10'd149, 10'd210}; cfg_n.top = cmd_arg[8] ? 6'd7 : 6'd3; end
      4'd4:    begin cbf_ctx = 10'd101;  cfg_n.abs_base = 10'd266;  {cfg_n.sig_base, cfg_n.last_base} = cmd_arg[4] ? {10'd324, 10'd385} : {10'd152, 10'd213}; cfg_n.top = 6'd14; end
      4'd5:    begin cbf_ctx = 10'd1012; cfg_n.abs_base = 10'd426;  {cfg_n.sig_base, cfg_n.last_base} = cmd_arg[4] ? {10'd436, 10'd451} : {10'd402, 10'd417}; cfg_n.top = 6'd63; end
      4'd6:    begin cbf_ctx = 10'd460;  cfg_n.abs_base = 10'd952;  {cfg_n.sig_base, cfg_n.last_base} = cmd_arg[4] ? {10'd776, 10'd864} : {10'd484, 10'd572}; end
      4'd7:    begin cbf_ctx = 10'd464;  cfg_n.abs_base = 10'd962;  {cfg_n.sig_base, cfg_n.last_base} = cmd_arg[4] ? {10'd791, 10'd879} : {10'd499, 10'd587}; cfg_n.top = 6'd14; end
      4'd8:    begin cbf_ctx = 10'd468;  cfg_n.abs_base = 10'd972;  {cfg_n.sig_base, cfg_n.last_base} = cmd_arg[4] ? {10'd805, 10'd893} : {10'd513, 10'd601}; end
      4'd9:    begin cbf_ctx = 10'd1016; cfg_n.abs_base = 10'd708;  {cfg_n.sig_base, cfg_n.last_base} = cmd_arg[4] ? {10'd675, 10'd699} : {10'd660, 10'd690}; cfg_n.top = 6'd63; end
      4'd10:   begin cbf_ctx = 10'd472;  cfg_n.abs_base = 10'd982;  {cfg_n.sig_base, cfg_n.last_base} = cmd_arg[4] ? {10'd820, 10'd908} : {10'd528, 10'd616}; end
      4'd11:   begin cbf_ctx = 10'd476;  cfg_n.abs_base = 10'd992;  {cfg_n.sig_base, cfg_n.last_base} = cmd_arg[4] ? {10'd835, 10'd923} : {10'd543, 10'd631}; cfg_n.top = 6'd14; end
      4'd12:   begin cbf_ctx = 10'd480;  cfg_n.abs_base = 10'd1002; {cfg_n.sig_base, cfg_n.last_base} = cmd_arg[4] ? {10'd849, 10'd937} : {10'd557, 10'd645}; end
      default: begin cbf_ctx = 10'd1020; cfg_n.abs_base = 10'd766;  {cfg_n.sig_base, cfg_n.last_base} = cmd_arg[4] ? {10'd733, 10'd757} : {10'd718, 10'd748}; cfg_n.top = 6'd63; end
    endcase
  end

  ctl_t ctl_first;
  always_comb begin
    w_first      = '0;
    w_first.st   = W_ADD1;                      // flags: one bin into bit 0
    w_first.mode = M_REG;
    ctl_first    = C_WALK;
    case (cmd_op)
      OP_START:  ctl_first = C_DRAIN;
      OP_ENGINE: ctl_first = C_ALIGN;
      OP_PCM:    ctl_first = C_PCM;
      OP_SKIP_P: w_first.ctx = 10'd11 + 10'(cmd_arg[1:0]);
      OP_SKIP_B: w_first.ctx = 10'd24 + 10'(cmd_arg[1:0]);
      OP_FIELD:  w_first.ctx = 10'd70 + 10'(cmd_arg[1:0]);
      OP_T8:     w_first.ctx = 10'd399 + 10'(cmd_arg[1:0]);
      OP_MB_SI:  begin w_first.st = W_SI;  w_first.ctx = 10'(cmd_arg[1:0]); end
      OP_MB_I:   begin w_first.st = W_I0;  w_first.ctx = 10'd3 + 10'(cmd_arg[1:0]); end
      OP_MB_P:   begin w_first.st = W_P0;  w_first.ctx = 10'd14; end
      OP_MB_B:   begin w_first.st = W_B0;  w_first.ctx = 10'd27 + 10'(cmd_arg[1:0]); end
      OP_SUB_P:  begin w_first.st = W_SP0; w_first.ctx = 10'd21; end
      OP_SUB_B:  begin w_first.st = W_SB0; w_first.ctx = 10'd36; end
      OP_REF:    begin w_first.st = W_REF; w_first.ctx = 10'd54 + 10'(cmd_arg[1:0]); end
      OP_QPD:    begin w_first.st = W_QPD; w_first.ctx = 10'd60 + 10'(cmd_arg[0]); end
      OP_MVDX, OP_MVDY: begin
        w_first.st  = W_MVD;
        w_first.ctx = ((cmd_op == OP_MVDX) ? 10'd40 : 10'd47) +
                      ((cmd_arg[6:0] < 7'd3) ? 10'd0 : (cmd_arg[6:0] <= 7'd32) ? 10'd1 : 10'd2);
      end
      OP_IPRED:  begin w_first.st = W_IP0; w_first.ctx = 10'd68; end
      OP_ICHR:   begin w_first.st = W_IH0; w_first.ctx = 10'd64 + 10'(cmd_arg[1:0]); end
      OP_CBP:    begin w_first.st = W_CL;  w_first.ctx = 10'd73 + 10'({cmd_arg[2], cmd_arg[0]}); end
      OP_EOS:    begin w_first.st = W_EOS; w_first.mode = M_TERM; end
      OP_RESID: begin
        w_first.st  = cmd_arg[7] ? W_CBF : W_SIG;
        w_first.ctx = cmd_arg[7] ? cbf_ctx + 10'(cmd_arg[6:5]) : cfg_n.sig_base;
        if (cat > 4'd13) ctl_first = C_BAD;
      end
      default:   ctl_first = C_BAD;
    endcase
  end

  // -------------------------------------------------------------------------------------------------------------------
  // Walk through the bins of a command.
  cabac_walk u_walk0 (.s(w), .c(cfg), .b(1'b0), .n(w0), .a(a0));
  cabac_walk u_walk1 (.s(w), .c(cfg), .b(1'b1), .n(w1), .a(a1));
  assign w_next = bin ? w1 : w0;
  assign act    = bin ? a1 : a0;

  always_ff @(posedge clk) begin
    if (accept) begin
      w   <= w_first;
      cfg <= cfg_n;
    end else if (step)
      w   <= w_next;
  end

  always_ff @(posedge clk) begin
    case (ctl)
      C_IDLE:  if (cmd_valid) ctl <= ctl_first;
      C_WALK:  if (step && act.done) ctl <= C_IDLE;
      C_DRAIN: if (!open || ended) ctl <= C_INIT;
      C_INIT:  if (ini_idx[10] && ini_v == '0) ctl <= C_ALIGN;
      C_ALIGN: ctl <= C_LOAD;
      C_LOAD:  if (load_go) ctl <= C_IDLE;
      C_PCM:   if (pcm_go) ctl <= C_IDLE;
      default: if (slot) ctl <= C_IDLE;
    endcase
    if (rst) ctl <= C_IDLE;
  end

  // Indices of the nonzero coefficients, found in rising order and taken back from the end.
  logic [5:0] idx_mem [64];
  logic [5:0] idx_q;
  always_ff @(posedge clk) begin
    if (step && act.push) idx_mem[w.rem[5:0]] <= act.push_idx;
    idx_q <= idx_mem[6'(w.rem[5:0] - 6'd1)];
  end

  // -------------------------------------------------------------------------------------------------------------------
  // Result pipeline: magnitude and sign, then the signed value.
  logic          e_valid, e_neg, e_last, e_err;
  logic [LW-1:0] e_mag;
  logic [5:0]    e_pos;
  logic          m_free;
  assign m_free = !m_valid || m_ready;
  assign slot   = !e_valid || m_free;

  always_ff @(posedge clk) begin
    if (slot) begin
      e_valid <= (step && (act.emit || act.done)) || load_go || pcm_go || (ctl == C_BAD);
      e_mag   <= step ? w_next.val : pcm_go ? LW'(bb[BW-1 -: 8]) : '0;
      e_neg   <= step && act.neg;
      e_pos   <= (step && cfg.op == OP_RESID && w.st == W_SIGN) ? idx_q : '0;
      e_last  <= !step || act.done;
      e_err   <= overrun || over_now || (ctl == C_BAD) || (step && (act.err || stop_bad)) ||
                 (load_go && bb[BW-1 -: 8] == 8'hff);
    end
    if (m_free) begin
      m_valid <= e_valid;
      m_value <= e_neg ? -$signed(e_mag) : $signed(e_mag);
      m_pos   <= e_pos;
      m_last  <= e_last;
      m_err   <= e_err;
    end
    if (rst) begin
      e_valid <= 1'b0;
      m_valid <= 1'b0;
    end
  end
endmodule
