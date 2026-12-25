// Fused multiply-add for posits: r = (+-)(a * b) (+-) c with a single rounding.
//
// Numbers: posit<N,2>, format and rounding of the Posit Standard (2022), which fixes two exponent bits for every
// N. posit32 is the default. The standard reaches this result through its quire; here a * b + c is formed exactly as
// far as it matters for the rounding, without a quire.
//  - Rounding: to the nearest posit, where the border between two neighbours is the (N+1)-bit posit between them;
//    on the border, to the one whose last bit is 0. Results other than zero are never rounded to zero or NaR: they
//    are limited to minpos and maxpos.
//  - NaR (1 followed by zeros) in any operand gives NaR. There are no flags and there is one zero.
//  - neg_p negates the product and neg_c the addend: 00 a*b + c, 01 a*b - c, 10 c - a*b, 11 -(a*b) - c for
//    {neg_p, neg_c}. Changing the sign of a posit is exact, so these are single roundings too.
//
// Interface: operands are taken with in_valid && in_ready, the result is given with out_valid && out_ready, in
// order. One operation per clock; the result is at the output 8 clocks after its operands were taken if the output does
// not stall. A stalled output stops the whole pipeline (in_ready = out_ready || !out_valid), so gaps between operations are
// kept. rst (synchronous) drops everything under way, and operands offered while rst is high.
//
// Pipeline: 1 operands; 2 decoding, a normaliser counts the regime; 3 product of the fractions, exponents; 4 cross
// terms of the product, addend aligned; 5 sum or difference as sign and magnitude; 6 leading one; 7 regime shifted
// in; 8 rounding and sign.
//
// Significands are 1.f with F = N-5 bits in f, the longest fraction of the format. The hidden ones are kept out of
// the multiplier, which is F x F (27 x 27 for posit32).
//
// Parameter: N = 8 .. 64.

// Shifts d left until its top bit is 1, by up to 2^S - 1 places, and gives the number of places. fill comes in from
// the right. If d has no 1, n = W with fill = 1 and is of no use with fill = 0.
module posit_norm #(parameter int W = 31, S = $clog2(W+1)) (
  input  logic [W-1:0] d,
  input  logic         fill,
  output logic [S-1:0] n,
  output logic [W-1:0] q
);
  always_comb begin
    q = d;
    n = '0;
    for (int i = S-1; i >= 0; i--)
      if (q >> (W - (1 << i)) == '0) begin
        n[i] = 1'b1;
        q    = q << (1 << i) | (fill ? (W'(1) << (1 << i)) - W'(1) : '0);
      end
  end
endmodule

// Value of a posit: (-1)^s * 1.f * 2^e; zero and nar are separate, e and f are of no use then.
module posit_decode #(parameter int N = 32, F = N-5, EW = $clog2(N) + 3) (
  input  logic [N-1:0]         x,
  output logic                 s, zero, nar,
  output logic signed [EW-1:0] e,
  output logic [F-1:0]         f
);
  localparam int S = $clog2(N);
  logic [N-2:0] mag, t;
  logic [S-1:0] n;                                     // length of the regime
  assign s    = x[N-1];
  assign zero = x == '0;
  assign nar  = x == {1'b1, (N-1)'(0)};
  assign mag  = s ? -x[N-2:0] : x[N-2:0];
  wire   r    = mag[N-2];
  posit_norm #(.W(N-1), .S(S)) u_n (.d(mag ^ {(N-1){r}}), .fill(r), .n, .q(t));
  // the bit that ends the regime is on top now, two exponent bits and the fraction follow
  wire [N-3:0] rest = t[N-3:0] ^ {(N-2){r}};
  wire [EW-3:0] k = r ? (EW-2)'(n) - (EW-2)'(1) : -(EW-2)'(n);
  assign e = {k, rest[N-3:N-4]};
  assign f = rest[N-5 -: F];
endmodule

module posit_fma #(
  parameter int N = 32
) (
  input  logic         clk,
  input  logic         rst,
  input  logic         in_valid,
  output logic         in_ready,
  input  logic         neg_p,
  input  logic         neg_c,
  input  logic [N-1:0] a,
  input  logic [N-1:0] b,
  input  logic [N-1:0] c,
  output logic         out_valid,
  input  logic         out_ready,
  output logic [N-1:0] r
);
  localparam int F  = N - 5;
  localparam int EW = $clog2(N) + 3;                   // exponent of a posit: -4(N-2) .. 4(N-2)
  localparam int XW = EW + 2;                          // exponents of product, frame and result
  // Frame of the sum: the product has 2F fraction bits in 2F+2 bits at the bottom. The addend moves down from the top,
  // where two bits separate it from the product: if it is larger still, the product only decides between just
  // above and just below the addend, and may stay where it is. One bit below the frame holds the OR of what the
  // addend loses at the bottom.
  localparam int FW = 3*F + 5;
  localparam int LS = $clog2(FW + 2);

  logic [8:1] v;
  wire en = out_ready || !v[8];
  assign in_ready  = en;
  assign out_valid = v[8];
  always_ff @(posedge clk)
    if (rst) v <= '0;
    else if (en) v <= {v[7:1], in_valid};

  // 1: operands
  logic [N-1:0] a1, b1, c1;
  logic         np1, nc1;
  always_ff @(posedge clk) if (en) begin
    a1 <= a; b1 <= b; c1 <= c; np1 <= neg_p; nc1 <= neg_c;
  end

  // 2: decoding
  logic                 sa, sb, sc, za, zb, zc, na, nb, nc;
  logic signed [EW-1:0] ea, eb, ec, ea2, eb2, ec2;
  logic [F-1:0]         fa, fb, fc, fa2, fb2, fc2;
  logic                 sp2, sc2, zp2, zc2, nar2;
  posit_decode #(.N(N)) u_a (.x(a1), .s(sa), .zero(za), .nar(na), .e(ea), .f(fa));
  posit_decode #(.N(N)) u_b (.x(b1), .s(sb), .zero(zb), .nar(nb), .e(eb), .f(fb));
  posit_decode #(.N(N)) u_c (.x(c1), .s(sc), .zero(zc), .nar(nc), .e(ec), .f(fc));
  always_ff @(posedge clk) if (en) begin
    ea2 <= ea; eb2 <= eb; ec2 <= ec;
    fa2 <= fa; fb2 <= fb; fc2 <= fc;
    sp2 <= sa ^ sb ^ np1;
    sc2 <= sc ^ nc1;
    zp2 <= za || zb;
    zc2 <= zc;
    nar2 <= na || nb || nc;
  end

  // 3: product of the fractions, exponent of the top of the frame if the product sets it, distance of the addend
  logic [2*F-1:0]       m3;
  logic [F:0]           fs3;
  logic [F-1:0]         fc3;
  logic signed [XW-1:0] ep3, d3;
  logic signed [EW-1:0] ec3;
  logic                 sp3, sc3, zp3, zc3, nar3;
  wire signed [XW-1:0]  ep = XW'(ea2) + XW'(eb2) + XW'(F + 4);
  always_ff @(posedge clk) if (en) begin
    m3  <= fa2 * fb2;
    fs3 <= (F+1)'(fa2) + (F+1)'(fb2);
    ep3 <= ep;
    d3  <= ep - XW'(ec2);
    ec3 <= ec2; fc3 <= fc2;
    sp3 <= sp2; sc3 <= sc2; zp3 <= zp2; zc3 <= zc2; nar3 <= nar2;
  end

  // 4: (1 + fa)(1 + fb) = 1 + (fa + fb) + fa fb; addend shifted into place
  logic [2*F+1:0]       p4;
  logic [FW:0]          c4;
  logic signed [XW-1:0] e4;
  logic                 sp4, sc4, nar4;
  // The addend sets the exponent. A zero addend can do so only for products far below minpos: its exponent, as
  // decoded, is below that of minpos too, so the result is limited to minpos either way.
  wire                  on_top = zp3 || d3[XW-1];
  wire                  gone   = !d3[XW-1] && d3[XW-2:0] > (XW-1)'(FW);
  wire [LS-1:0]         shift  = on_top ? '0 : gone ? LS'(FW) : d3[LS-1:0];
  wire [2*FW-1:0]       cs     = {!zc3, fc3, (2*FW-F-1)'(0)} >> shift;
  always_ff @(posedge clk) if (en) begin
    p4  <= zp3 ? '0 : {2'b01, m3} + {1'b0, fs3, F'(0)};
    c4  <= {cs[2*FW-1:FW], |cs[FW-1:0]};
    e4  <= on_top ? XW'(ec3) : ep3;
    sp4 <= sp3; sc4 <= sc3; nar4 <= nar3;
  end

  // 5: magnitude and sign of the sum
  logic [FW:0]          m5;
  logic signed [XW-1:0] e5;
  logic                 s5, nar5;
  wire [FW:0]           pe  = {(F+3)'(0), p4, 1'b0};
  wire                  sub = sp4 ^ sc4;
  wire [FW+1:0]         pc  = {1'b0, pe} + ({1'b0, c4} ^ {(FW+2){sub}}) + (FW+2)'(sub);
  wire [FW:0]           cp  = c4 - pe;
  wire                  neg = sub && pc[FW+1];         // the addend is larger
  always_ff @(posedge clk) if (en) begin
    m5 <= neg ? cp : pc[FW:0];
    s5 <= neg ? sc4 : sp4;
    e5 <= e4; nar5 <= nar4;
  end

  // 6: leading one
  logic [LS-1:0]        lz;
  logic [FW:0]          nm;
  logic [F+1:0]         f6;                            // fraction, one more bit and the OR of the rest
  logic signed [XW-1:0] e6;
  logic                 s6, zero6, nar6;
  posit_norm #(.W(FW+1), .S(LS)) u_n (.d(m5), .fill(1'b0), .n(lz), .q(nm));
  always_ff @(posedge clk) if (en) begin
    f6    <= {nm[FW-1 -: F+1], |nm[FW-F-2:0]};
    e6    <= e5 - XW'(lz);
    zero6 <= !nm[FW];
    s6    <= s5; nar6 <= nar5;
  end

  // 7: regime, exponent and fraction as a string of bits: N-1 bits of the posit, the next bit, the OR of the rest
  logic [N-2:0]         q7;
  logic                 g7, t7, s7, zero7, nar7;
  wire signed [XW-3:0]  k  = e6[XW-1:2];
  wire                  up = !k[XW-3];
  wire [XW-3:0]         sh = up ? k : ~k;              // places to repeat the first regime bit: k or -k-1
  wire                  big = up ? sh > (XW-2)'(N-2) : sh > (XW-2)'(N-3);
  wire signed [2*N-1:0] bits = $signed({up, !up, e6[1:0], f6, (N-1)'(0)}) >>> sh[$clog2(N)-1:0];
  always_ff @(posedge clk) if (en) begin
    q7    <= big ? (up ? '1 : (N-1)'(1)) : bits[2*N-1 -: N-1];
    g7    <= !big && bits[N];
    t7    <= |bits[N-1:0];
    s7    <= s6; zero7 <= zero6; nar7 <= nar6;
  end

  // 8: rounding; for a negative result -(q + inc) = ~q + !inc
  wire inc = g7 && (t7 || q7[0]);
  always_ff @(posedge clk) if (en)
    r <= nar7 ? {1'b1, (N-1)'(0)} : zero7 ? '0 : {s7, q7 ^ {(N-1){s7}}} + N'(inc ^ s7);
endmodule
