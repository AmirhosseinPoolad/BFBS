// HEVC / H.265 inverse transform (ITU-T H.265, 8.6.4.2): inverse DCT of 4x4, 8x8, 16x16 and
// 32x32 blocks and the 4x4 inverse DST of intra luma blocks, bit exact.
//
//   in_*  -> coefficient memory -> column pass -> transpose memory -> row pass -> FIFO -> out_*
//
// Each pass is a 1-D unit of 22 multiplier tiles (4x4 each, 352 multipliers) that takes 32
// samples per clock: one 32-point line, two 16-point lines, four 8-point lines or four 4-point
// lines. A block therefore occupies a pass for 32, 8, 2 or 1 clocks.
//
// Input. A block is a list of strips of four vertically adjacent coefficients: column in_x, rows
// 4*in_y .. 4*in_y+3, row 4*in_y in in_coef[0]. Strips may come in any order, and strips that are
// not sent are zero, so the usual sparse block takes only a few clocks. in_last marks the last strip;
// a block has at least one. in_ready can go low only between blocks. in_size (0: 4x4, 1: 8x8, 2: 16x16, 3: 32x32), in_dst (DST instead of
// DCT, 4x4 only) and in_tag are taken from the first strip of a block. in_x and in_y must lie
// inside the block.
//
// Output. Blocks leave in input order. One beat holds complete rows, top row first:
//   32x32  1 row          row r            in out_res[c]
//   16x16  2 rows         row l of the beat in out_res[16*l + c]
//   8x8    4 rows         row l of the beat in out_res[8*l + c]
//   4x4    4 rows         row l             in out_res[8*l + c], c < 4, the other lanes are zero
// Residuals are saturated to BIT_DEPTH+1 bits. This does not change the reconstructed picture:
// the prediction is in 0 .. 2^BIT_DEPTH-1 and the sum is clipped to the same range.
//
// Parameters: BIT_DEPTH 8 .. 12; COEF_DEPTH and TR_DEPTH powers of two >= 32 (a block takes
// 32, 8, 2 or 1 words of each); OUT_DEPTH a power of two >= 2. rst is synchronous and drops everything.

module hevc_itx #(
  parameter int BIT_DEPTH  = 8,
  parameter int TAG_W      = 4,
  parameter int COEF_DEPTH = 128,
  parameter int TR_DEPTH   = 128,
  parameter int OUT_DEPTH  = 64
) (
  input  logic                         clk,
  input  logic                         rst,
  input  logic                         in_valid,
  output logic                         in_ready,
  input  logic [1:0]                   in_size,
  input  logic                         in_dst,
  input  logic [TAG_W-1:0]             in_tag,
  input  logic [4:0]                   in_x,
  input  logic [2:0]                   in_y,
  input  logic                         in_last,
  input  logic [3:0][15:0]             in_coef,
  output logic                         out_valid,
  input  logic                         out_ready,
  output logic [1:0]                   out_size,
  output logic [TAG_W-1:0]             out_tag,
  output logic                         out_last,
  output logic [31:0][BIT_DEPTH:0]     out_res
);
  localparam int CA = $clog2(COEF_DEPTH);
  localparam int TA = $clog2(TR_DEPTH);
  localparam int OA = $clog2(OUT_DEPTH);
  localparam int LAT = 10;                     // latency of itx_1d

  // Clocks per pass, which is also the number of memory words of a block.
  function automatic logic [5:0] beats(input logic [1:0] size);
    case (size)
      2'd0:    beats = 6'd1;
      2'd1:    beats = 6'd2;
      2'd2:    beats = 6'd8;
      default: beats = 6'd32;
    endcase
  endfunction

  // ------------------------------------------------------------------------------------------
  // Coefficient memory: 8 banks of one strip per word, used as a ring. Word k of a block holds the
  // columns that enter the column pass together: 1, 2, 4 or 4 columns.
  // ------------------------------------------------------------------------------------------
  logic              fill_open;                // a block is partly received
  logic [1:0]        fill_size_q;
  logic              fill_dst_q;
  logic [TAG_W-1:0]  fill_tag_q;
  logic [CA-1:0]     fill_base;
  logic [CA:0]       coef_free;

  wire               in_fire   = in_valid && in_ready;
  wire [1:0]         fill_size = fill_open ? fill_size_q : in_size;
  wire               fill_dst  = fill_open ? fill_dst_q  : in_dst;
  wire [TAG_W-1:0]   fill_tag  = fill_open ? fill_tag_q  : in_tag;

  // Room for the largest block is required before a block is started.
  assign in_ready = fill_open || (coef_free >= (CA+1)'(32));

  wire [2:0] fill_bank = fill_size == 2'd3 ? in_y :
                         fill_size == 2'd2 ? {in_x[0], in_y[1:0]} :
                         fill_size == 2'd1 ? {in_x[1:0], in_y[0]} : {in_x[1:0], 1'b0};
  wire [4:0] fill_word = fill_size == 2'd3 ? in_x :
                         fill_size == 2'd2 ? {2'd0, in_x[3:1]} :
                         fill_size == 2'd1 ? {4'd0, in_x[2]} : 5'd0;
  wire [CA-1:0] fill_addr = fill_base + CA'(fill_word);

  // Column pass control
  logic              cd_valid, cd_dst;         // oldest complete block
  logic [1:0]        cd_size;
  logic [TAG_W-1:0]  cd_tag;
  logic [CA-1:0]     col_base;
  logic [TA-1:0]     tr_wbase;
  logic [TA:0]       tr_free;
  logic [4:0]        col_k;
  wire               col_go   = cd_valid && (col_k != 5'd0 || tr_free >= (TA+1)'(beats(cd_size)));
  wire               col_last = {1'b0, col_k} == beats(cd_size) - 6'd1;
  wire [CA-1:0]      col_addr = col_base + CA'(col_k);

  itx_fifo #(.W(TAG_W+3), .D(COEF_DEPTH)) u_cdesc (
    .clk, .rst,
    .push(in_fire && in_last), .din({fill_tag, fill_dst, fill_size}),
    .valid(cd_valid), .pop(col_go && col_last), .dout({cd_tag, cd_dst, cd_size})
  );

  logic [7:0][COEF_DEPTH-1:0] strip_set;       // strips received
  logic [7:0]                 strip_set_q;
  logic [7:0][3:0][15:0]      coef_q;
  for (genvar b = 0; b < 8; b++) begin : g_coef
    itx_ram #(.W(64), .D(COEF_DEPTH)) u_ram (
      .clk, .we(in_fire && fill_bank == 3'(b)), .waddr(fill_addr), .wdata(in_coef),
      .re(col_go), .raddr(col_addr), .rdata(coef_q[b])
    );
    always_ff @(posedge clk) begin
      strip_set_q[b] <= strip_set[b][col_addr];
      if (col_go) strip_set[b][col_addr] <= 1'b0;
      if (in_fire && fill_bank == 3'(b)) strip_set[b][fill_addr] <= 1'b1;
      if (rst) strip_set[b] <= '0;
    end
  end

  always_ff @(posedge clk) begin
    if (in_fire) begin
      fill_open <= !in_last;
      if (!fill_open) begin
        fill_size_q <= in_size;
        fill_dst_q  <= in_dst;
        fill_tag_q  <= in_tag;
      end
      if (in_last) fill_base <= fill_base + CA'(beats(fill_size));
    end
    if (col_go) begin
      col_k <= col_last ? 5'd0 : col_k + 5'd1;
      if (col_last) begin
        col_base <= col_base + CA'(beats(cd_size));
        tr_wbase <= tr_wbase + TA'(beats(cd_size));
      end
    end
    coef_free <= coef_free - ((in_fire && in_last)  ? (CA+1)'(beats(fill_size)) : '0)
                           + ((col_go && col_last) ? (CA+1)'(beats(cd_size))   : '0);
    if (rst) begin
      fill_open <= 1'b0;
      fill_base <= '0;
      col_base  <= '0;
      tr_wbase  <= '0;
      col_k     <= '0;
      coef_free <= (CA+1)'(COEF_DEPTH);
    end
  end

  // ------------------------------------------------------------------------------------------
  // Column pass
  // ------------------------------------------------------------------------------------------
  typedef struct packed {
    logic             last;
    logic [1:0]       size;
    logic             dst;
    logic [TAG_W-1:0] tag;
    logic [4:0]       k;
    logic [TA-1:0]    addr;
  } col_meta_t;

  col_meta_t  cm0, cm1, cm2, cm3, cm4;
  logic       cv1, cv2, cv3, cv4;
  assign cm0 = {col_last, cd_size, cd_dst, cd_tag, col_k, tr_wbase + TA'(col_k)};
  always_ff @(posedge clk) begin
    cm1 <= cm0;
    cv1 <= col_go && !rst;
  end

  logic [31:0][15:0] col_x, col_y;
  for (genvar b = 0; b < 8; b++) begin : g_colx
    assign col_x[4*b +: 4] = strip_set_q[b] ? coef_q[b] : 64'd0;
  end

  itx_1d #(.SHIFT(7), .OW(16)) u_col (.clk, .size(cm1.size), .dst(cm1.dst), .x(col_x), .y(col_y));
  itx_pipe #(.W($bits(col_meta_t)), .N(LAT)) u_cpipe (
    .clk, .rst, .vi(cv1), .di(cm1), .vo(cv2), .dout(cm2));

  // ------------------------------------------------------------------------------------------
  // Transpose memory: 32 banks of one 16-bit sample, used as a ring. A block is divided into
  // squares of 1, 2, 4 or 4 samples a side; word C of a block holds square column C, and square row
  // R sits 'R + C squares' further round the banks. A write then touches every bank once, and so
  // does a read of one square row, with a different word in each bank.
  // ------------------------------------------------------------------------------------------
  function automatic logic [4:0] turn(input logic [1:0] size, input logic [4:0] k);
    case (size)
      2'd0:    turn = 5'd0;
      2'd1:    turn = {k[0], 4'd0};
      2'd2:    turn = {k[2:0], 2'd0};
      default: turn = k;
    endcase
  endfunction

  // Square column (or row) that a lane belongs to
  function automatic logic [4:0] square(input logic [1:0] size, input logic [4:0] lane);
    case (size)
      2'd0:    square = 5'd0;
      2'd1:    square = {4'd0, lane[4]};
      2'd2:    square = {2'd0, lane[4:2]};
      default: square = lane;
    endcase
  endfunction

  // Lane i of the result is lane i + by of v
  function automatic logic [31:0][15:0] rotate(input logic [31:0][15:0] v, input logic [4:0] by);
    for (int i = 0; i < 32; i++) rotate[i] = v[5'(i) + by];
  endfunction

  // Lines of a 1-D unit (sample r of line l in lane l*N + r) to squares (R, r within, l) and back
  function automatic logic [31:0][15:0] from_lines(input logic [31:0][15:0] v, input logic [1:0] size);
    for (int i = 0; i < 32; i++)
      from_lines[i] = size == 2'd3 ? v[i] : size == 2'd2 ? v[16*(i%2) + i/2] : v[8*(i%4) + i/4];
  endfunction

  function automatic logic [31:0][15:0] to_lines(input logic [31:0][15:0] v, input logic [1:0] size);
    for (int i = 0; i < 32; i++)
      to_lines[i] = size == 2'd3 ? v[i] :
                    size == 2'd2 ? v[4*(i%16/2) + 2*(i/16) + i%2] :
                    (size == 2'd1 || i%8 < 4) ? v[16*(i%8/4) + 4*(i/8) + i%4] : 16'd0;
  endfunction

  logic [31:0][15:0] wr_a, wr_b;
  wire  [4:0]        wr_t2 = turn(cm2.size, cm2.k);
  wire  [4:0]        wr_t3 = turn(cm3.size, cm3.k);
  always_ff @(posedge clk) begin
    wr_a <= rotate(from_lines(col_y, cm2.size), 5'd0 - {wr_t2[4:3], 3'd0});
    wr_b <= rotate(wr_a, 5'd0 - {2'd0, wr_t3[2:0]});
    cm3 <= cm2;
    cm4 <= cm3;
    cv3 <= cv2 && !rst;
    cv4 <= cv3 && !rst;
  end

  // Row pass control: a block is started once its last column has been written
  logic              rd_valid;
  logic [1:0]        rd_size;
  logic [TAG_W-1:0]  rd_tag;
  logic              rd_dst;
  logic [TA-1:0]     tr_rbase;
  logic [4:0]        row_k;
  logic [OA:0]       out_free;
  wire               row_go   = rd_valid && out_free != '0;
  wire               row_last = {1'b0, row_k} == beats(rd_size) - 6'd1;

  itx_fifo #(.W(TAG_W+3), .D(TR_DEPTH)) u_rdesc (
    .clk, .rst,
    .push(cv4 && cm4.last), .din({cm4.tag, cm4.dst, cm4.size}),
    .valid(rd_valid), .pop(row_go && row_last), .dout({rd_tag, rd_dst, rd_size})
  );

  wire out_pop = out_valid && out_ready;
  always_ff @(posedge clk) begin
    if (row_go) begin
      row_k <= row_last ? 5'd0 : row_k + 5'd1;
      if (row_last) tr_rbase <= tr_rbase + TA'(beats(rd_size));
    end
    tr_free  <= tr_free - ((col_go && col_k == 5'd0) ? (TA+1)'(beats(cd_size)) : '0)
                        + ((row_go && row_last)      ? (TA+1)'(beats(rd_size)) : '0);
    out_free <= out_free - (OA+1)'(row_go) + (OA+1)'(out_pop);
    if (rst) begin
      row_k    <= '0;
      tr_rbase <= '0;
      tr_free  <= (TA+1)'(TR_DEPTH);
      out_free <= (OA+1)'(OUT_DEPTH);
    end
  end

  typedef struct packed {
    logic             last;
    logic [1:0]       size;
    logic             dst;
    logic [TAG_W-1:0] tag;
    logic [4:0]       t;
  } row_meta_t;

  row_meta_t rm0, rm1, rm2, rm3, rm4, rm5;
  logic      rv1, rv2, rv3, rv4, rv5;
  assign rm0 = {row_last, rd_size, rd_dst, rd_tag, turn(rd_size, row_k)};

  logic [31:0][TA-1:0] tr_raddr;
  logic [31:0][15:0]   tr_q, rd_a, rd_b, row_x;
  for (genvar b = 0; b < 32; b++) begin : g_tr
    wire [4:0] lane = 5'(b) - turn(rd_size, row_k);
    always_ff @(posedge clk) tr_raddr[b] <= tr_rbase + TA'(square(rd_size, lane));
    itx_ram #(.W(16), .D(TR_DEPTH)) u_ram (
      .clk, .we(cv4), .waddr(cm4.addr), .wdata(wr_b[b]),
      .re(rv1), .raddr(tr_raddr[b]), .rdata(tr_q[b])
    );
  end

  always_ff @(posedge clk) begin
    rd_a <= rotate(tr_q, {rm2.t[4:3], 3'd0});
    rd_b <= rotate(rd_a, {2'd0, rm3.t[2:0]});
    rm1 <= rm0;
    rm2 <= rm1;
    rm3 <= rm2;
    rm4 <= rm3;
    rv1 <= row_go && !rst;
    rv2 <= rv1 && !rst;
    rv3 <= rv2 && !rst;
    rv4 <= rv3 && !rst;
  end

  assign row_x = to_lines(rd_b, rm4.size);

  // ------------------------------------------------------------------------------------------
  // Row pass and output FIFO. A row is started only when the FIFO has room for it.
  // ------------------------------------------------------------------------------------------
  logic [31:0][BIT_DEPTH:0] row_y;
  itx_1d #(.SHIFT(20-BIT_DEPTH), .OW(BIT_DEPTH+1)) u_row (
    .clk, .size(rm4.size), .dst(rm4.dst), .x(row_x), .y(row_y));
  itx_pipe #(.W($bits(row_meta_t)), .N(LAT)) u_rpipe (
    .clk, .rst, .vi(rv4), .di(rm4), .vo(rv5), .dout(rm5));

  itx_fifo #(.W(32*(BIT_DEPTH+1) + TAG_W + 3), .D(OUT_DEPTH)) u_out (
    .clk, .rst,
    .push(rv5), .din({rm5.last, rm5.size, rm5.tag, row_y}),
    .valid(out_valid), .pop(out_pop), .dout({out_last, out_size, out_tag, out_res})
  );
endmodule

// --------------------------------------------------------------------------------------------
// 1-D inverse transform of 32 samples per clock, latency 10. Line l starts at x[l*N]; 4-point
// lines start at x[8*l], and lanes 4..7 of each group of eight are zero at the output.
//
// Even-odd decomposition: the N-point transform is the N/2-point transform of the even inputs
// plus and minus an N/2 x N/2 matrix product of the odd inputs. Tiles of 4x4 multipliers:
//   tile 0       4-point transform (DCT or DST) of line 0
//   tile 1       odd part of the 8-point transform of line 0
//   tiles 2-5    odd part of the 16-point transform of line 0
//   tiles 6-21   odd part of the 32-point transform; for shorter lines the first ten of them are the
//                4-, 8- and 16-point parts of line 1 and the 4- and 8-point parts of lines 2 and 3
// Parts that a size does not need get zero coefficients, so their sums drop out.
// --------------------------------------------------------------------------------------------
module itx_1d #(
  parameter int SHIFT = 7,
  parameter int OW    = 16
) (
  input  logic                     clk,
  input  logic [1:0]               size,
  input  logic                     dst,
  input  logic [31:0][15:0]        x,
  output logic [31:0][OW-1:0]      y
);
  // Element (k, n) of the 32-point matrix: +-amp((2n+1)k), the angle in units of pi/64. Row k
  // of an N-point matrix is row k*32/N of the 32-point one.
  function automatic logic signed [7:0] amp(input logic [5:0] a);
    case (a)
      6'd0:  amp = 8'sd64;   6'd1:  amp = 8'sd90;   6'd2:  amp = 8'sd90;   6'd3:  amp = 8'sd90;
      6'd4:  amp = 8'sd89;   6'd5:  amp = 8'sd88;   6'd6:  amp = 8'sd87;   6'd7:  amp = 8'sd85;
      6'd8:  amp = 8'sd83;   6'd9:  amp = 8'sd82;   6'd10: amp = 8'sd80;   6'd11: amp = 8'sd78;
      6'd12: amp = 8'sd75;   6'd13: amp = 8'sd73;   6'd14: amp = 8'sd70;   6'd15: amp = 8'sd67;
      6'd16: amp = 8'sd64;   6'd17: amp = 8'sd61;   6'd18: amp = 8'sd57;   6'd19: amp = 8'sd54;
      6'd20: amp = 8'sd50;   6'd21: amp = 8'sd46;   6'd22: amp = 8'sd43;   6'd23: amp = 8'sd38;
      6'd24: amp = 8'sd36;   6'd25: amp = 8'sd31;   6'd26: amp = 8'sd25;   6'd27: amp = 8'sd22;
      6'd28: amp = 8'sd18;   6'd29: amp = 8'sd13;   6'd30: amp = 8'sd9;    6'd31: amp = 8'sd4;
      default: amp = 8'sd0;
    endcase
  endfunction

  function automatic logic signed [7:0] dct(input int k, input int n);
    logic [6:0] a;
    a = 7'((2*n+1)*k);
    if (a > 7'd64) a = 7'd0 - a;               // cos(2*pi - v) = cos(v)
    if (a > 7'd32) dct = -amp(6'(7'd64 - a));  // cos(pi - v) = -cos(v)
    else           dct = amp(6'(a));
  endfunction

  // Element (k, n) of the 4-point DST matrix
  function automatic logic signed [7:0] dst4(input int k, input int n);
    case (4*k + n)
      0:  dst4 = 8'sd29;   1:  dst4 = 8'sd55;    2:  dst4 = 8'sd74;    3:  dst4 = 8'sd84;
      4:  dst4 = 8'sd74;   5:  dst4 = 8'sd74;    6:  dst4 = 8'sd0;     7:  dst4 = -8'sd74;
      8:  dst4 = 8'sd84;   9:  dst4 = -8'sd29;   10: dst4 = -8'sd74;   11: dst4 = 8'sd55;
      12: dst4 = 8'sd55;   13: dst4 = -8'sd84;   14: dst4 = 8'sd74;    default: dst4 = -8'sd29;
    endcase
  endfunction

  wire s32 = size == 2'd3;
  wire s16 = size == 2'd2;
  wire s8  = size == 2'd1;

  // Tile t multiplies part P of a line (4: the 4-point transform, else the odd part of the P-point
  // transform) at tile column H and tile row V of that product. In 32-point mode all tiles work on
  // the one line (PL, HL, VL); for shorter lines tiles 0-5, 6-11, 12-13 and 14-15 serve lines
  // 0 to 3 (PS, HS, VS), and the last six have nothing to do.
  for (genvar t = 0; t < 22; t++) begin : g_tile        // clocks 1..4
    localparam int LINE = t < 6 ? 0 : t < 12 ? 1 : t < 14 ? 2 : 3;
    localparam int R    = t < 6 ? t : t < 12 ? t-6 : t < 16 ? (t-12)%2 : 6;
    localparam int PS   = R == 0 ? 4 : R == 1 ? 8 : R < 6 ? 16 : 32;
    localparam int HS   = PS == 16 ? (R-2)%2 : 0;
    localparam int VS   = PS == 16 ? (R-2)/2 : 0;
    localparam int PL   = t < 6 ? PS : 32;
    localparam int HL   = t < 6 ? HS : (t-6)%4;
    localparam int VL   = t < 6 ? VS : (t-6)/4;
    localparam bit IN16 = LINE < 2 && PS != 32;         // has a part in lines of this length
    localparam bit IN8  = PS == 4 || PS == 8;
    localparam bit IN4  = PS == 4;
    wire [3:0][15:0]     xt;
    wire [3:0][3:0][7:0] ct;                            // output, input
    wire [3:0][24:0]     y;
    for (genvar i = 0; i < 4; i++) begin : g_in
      // Input of the line, and lane of the unit, that operand i is taken from
      localparam int K32 = PL == 4 ? 8*i : (32/PL)*(2*(4*HL+i)+1);
      localparam int K16 = !IN16 ? K32 : 16*LINE + (PS == 4 ? 4*i : (16/PS)*(2*(4*HS+i)+1));
      localparam int K8  = !IN8  ? K32 :  8*LINE + (PS == 4 ? 2*i : 2*i+1);
      localparam int K4  = !IN4  ? K32 :  8*LINE + i;
      assign xt[i] = s32 ? x[K32] : s16 ? x[K16] : s8 ? x[K8] : x[K4];
      for (genvar o = 0; o < 4; o++) begin : g_out
        localparam logic [7:0] C32 = PL == 4 ? dct(8*i, o) : dct((32/PL)*(2*(4*HL+i)+1), 4*VL+o);
        localparam logic [7:0] CS  = PS == 4 ? dct(8*i, o) :
                                               dct((32/PS)*(2*(4*HS+i)+1), 4*VS+o);
        localparam logic [7:0] C16 = IN16 ? CS : 8'd0;
        localparam logic [7:0] C8  = IN8  ? CS : 8'd0;
        localparam logic [7:0] C4  = IN4  ? CS : 8'd0;
        localparam logic [7:0] S4  = IN4  ? dst4(i, o) : 8'd0;
        assign ct[o][i] = s32 ? C32 : s16 ? C16 : s8 ? C8 : dst ? S4 : C4;
      end
    end
    itx_tile u_tile (.clk, .x(xt), .c(ct), .y);
  end

  // Butterflies. The sum of the coefficient magnitudes of one output is at most 479 for 8 points,
  // 940 for 16 and 1862 for 32 (odd parts 232, 462 and 922), times 2^15.
  logic [6:0][1:0]        sz;                  // size, clocks 1..7
  logic [3:0][7:0][24:0]  e8;                  // line, output
  logic [1:0][7:0][24:0]  o16;
  logic [1:0][15:0][25:0] o32h;
  logic [1:0][15:0][25:0] e16, e16d;
  logic [1:0][7:0][24:0]  e8d, e8e;            // lines 2 and 3
  logic [15:0][25:0]      o32;
  logic [31:0][26:0]      e32, pick, rnd;

  localparam logic signed [26:0] HI = 27'((1 << (OW-1)) - 1);
  localparam logic signed [26:0] LO = -27'(1 << (OW-1));

  always_ff @(posedge clk) begin
    sz   <= {sz[5:0], size};
    e8d  <= {e8[3], e8[2]};
    e8e  <= e8d;
    e16d <= e16;
  end

  for (genvar o = 0; o < 4; o++) begin : g_s5             // clock 5
    for (genvar l = 0; l < 4; l++) begin : g_l
      localparam int T4 = l == 0 ? 0 : l == 1 ? 6 : l == 2 ? 12 : 14;
      always_ff @(posedge clk) begin
        e8[l][o]   <= g_tile[T4].y[o] + g_tile[T4+1].y[o];
        e8[l][7-o] <= g_tile[T4].y[o] - g_tile[T4+1].y[o];
      end
    end
    for (genvar v = 0; v < 2; v++) begin : g_o16
      always_ff @(posedge clk) begin
        o16[0][4*v+o] <= g_tile[2+2*v].y[o] + g_tile[3+2*v].y[o];
        o16[1][4*v+o] <= g_tile[8+2*v].y[o] + g_tile[9+2*v].y[o];
      end
    end
    for (genvar v = 0; v < 4; v++) begin : g_o32
      for (genvar h = 0; h < 2; h++) begin : g_h
        always_ff @(posedge clk)
          o32h[h][4*v+o] <= 26'($signed(g_tile[6+4*v+2*h].y[o])) + 26'($signed(g_tile[7+4*v+2*h].y[o]));
      end
    end
  end

  for (genvar o = 0; o < 8; o++) begin : g_s6             // clock 6
    for (genvar l = 0; l < 2; l++) begin : g_l
      always_ff @(posedge clk) begin
        e16[l][o]    <= 26'($signed(e8[l][o])) + 26'($signed(o16[l][o]));
        e16[l][15-o] <= 26'($signed(e8[l][o])) - 26'($signed(o16[l][o]));
      end
    end
  end

  for (genvar o = 0; o < 16; o++) begin : g_s7            // clocks 6 and 7
    always_ff @(posedge clk) begin
      o32[o]    <= o32h[0][o] + o32h[1][o];
      e32[o]    <= 27'($signed(e16[0][o])) + 27'($signed(o32[o]));
      e32[31-o] <= 27'($signed(e16[0][o])) - 27'($signed(o32[o]));
    end
  end

  // Clock 8 picks the lines of the selected size, clocks 9 and 10 round, shift and clip. With zero
  // odd parts the first eight outputs of a 16-point stage are those of the 8-point stage, and
  // the first four of these are the 4-point ones.
  for (genvar i = 0; i < 32; i++) begin : g_out
    wire [26:0] v16 = 27'($signed(e16d[i/16][i%16]));
    wire [26:0] v8;
    if (i < 16) begin : g_lo assign v8 = 27'($signed(e16d[i/8][i%8]));  end
    else        begin : g_hi assign v8 = 27'($signed(e8e[i/8-2][i%8])); end
    wire        v4 = i % 8 < 4;                // lane used by 4-point lines
    always_ff @(posedge clk) begin
      pick[i] <= sz[6] == 2'd3 ? e32[i] : sz[6] == 2'd2 ? v16 : (sz[6] == 2'd1 || v4) ? v8 : 27'd0;
      rnd[i]  <= 27'($signed(pick[i] + 27'(1 << (SHIFT-1))) >>> SHIFT);
    end
  end
  function automatic logic [31:0][OW-1:0] clip(input logic [31:0][26:0] v);
    for (int i = 0; i < 32; i++)
      clip[i] = $signed(v[i]) > HI ? OW'(HI) : $signed(v[i]) < LO ? OW'(LO) : OW'(v[i]);
  endfunction
  always_ff @(posedge clk) y <= clip(rnd);
endmodule

// 4x4 matrix times vector, 16 multipliers, latency 4: operands, products, two adder levels
module itx_tile (
  input  logic                    clk,
  input  logic [3:0][15:0]        x,
  input  logic [3:0][3:0][7:0]    c,           // output, input
  output logic [3:0][24:0]        y
);
  logic [3:0][15:0]      xq;
  logic [3:0][3:0][7:0]  cq;
  logic [3:0][3:0][22:0] p;                    // |c| <= 90, so 23 bits hold the product
  logic [3:0][1:0][23:0] s;
  always_ff @(posedge clk) begin
    xq <= x;
    cq <= c;
  end
  for (genvar o = 0; o < 4; o++) begin : g_o
    for (genvar i = 0; i < 4; i++) begin : g_i
      always_ff @(posedge clk) p[o][i] <= 23'($signed(xq[i]) * $signed(cq[o][i]));
    end
    always_ff @(posedge clk) begin
      s[o][0] <= 24'($signed(p[o][0])) + 24'($signed(p[o][1]));
      s[o][1] <= 24'($signed(p[o][2])) + 24'($signed(p[o][3]));
    end
  end
  always_ff @(posedge clk)
    y <= {25'($signed(s[3][0])) + 25'($signed(s[3][1])), 25'($signed(s[2][0])) + 25'($signed(s[2][1])),
          25'($signed(s[1][0])) + 25'($signed(s[1][1])), 25'($signed(s[0][0])) + 25'($signed(s[0][1]))};
endmodule

// One write port, one read port with registered output that holds while re is low
module itx_ram #(
  parameter int W = 16,
  parameter int D = 128
) (
  input  logic                  clk,
  input  logic                  we,
  input  logic [$clog2(D)-1:0]  waddr,
  input  logic [W-1:0]          wdata,
  input  logic                  re,
  input  logic [$clog2(D)-1:0]  raddr,
  output logic [W-1:0]          rdata
);
  logic [W-1:0] mem [D];
  always_ff @(posedge clk) begin
    if (we) mem[waddr] <= wdata;
    if (re) rdata <= mem[raddr];
  end
endmodule

// FIFO of D words plus the memory's output register, which presents the oldest word. The users
// never push more than D words that have not been popped, so there is no full flag.
module itx_fifo #(
  parameter int W = 8,
  parameter int D = 128
) (
  input  logic         clk,
  input  logic         rst,
  input  logic         push,
  input  logic [W-1:0] din,
  output logic         valid,
  input  logic         pop,
  output logic [W-1:0] dout
);
  localparam int A = $clog2(D);
  logic [A:0] wp, rp;
  wire re = (wp != rp) && (!valid || pop);
  itx_ram #(.W(W), .D(D)) u_ram (
    .clk, .we(push), .waddr(wp[A-1:0]), .wdata(din), .re, .raddr(rp[A-1:0]), .rdata(dout));
  always_ff @(posedge clk) begin
    if (push) wp <= wp + (A+1)'(1);
    if (re)   rp <= rp + (A+1)'(1);
    if (re)       valid <= 1'b1;
    else if (pop) valid <= 1'b0;
    if (rst) begin
      wp    <= '0;
      rp    <= '0;
      valid <= 1'b0;
    end
  end
endmodule

// N-clock delay of a data word and its valid bit; rst clears the valid bits
module itx_pipe #(
  parameter int W = 8,
  parameter int N = 10
) (
  input  logic         clk,
  input  logic         rst,
  input  logic         vi,
  input  logic [W-1:0] di,
  output logic         vo,
  output logic [W-1:0] dout
);
  logic [N-1:0]        v;
  logic [N-1:0][W-1:0] d;
  assign vo   = v[N-1];
  assign dout = d[N-1];
  always_ff @(posedge clk) begin
    d <= {d[N-2:0], di};
    v <= rst ? '0 : {v[N-2:0], vi};
  end
endmodule
