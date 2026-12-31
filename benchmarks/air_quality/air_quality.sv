// air_quality: three-dimensional chemical transport model. Eight species are carried by the wind, mixed over the height, emitted, deposited
// and turned over by photochemistry, one whole vertical column (all levels, all species) per clock.
//
// Function
//   The grid has nx x ny columns (up to 2^LX x 2^LY) of NZ levels, level 0 at the ground. A cell holds the concentrations of
//     0 ROC reactive organics, 1 RP radical pool, 2 NO, 3 NO2, 4 O3, 5 SGN stable gaseous nitrogen, 6 SNGN non-gaseous nitrogen, 7 a passive tracer.
//   One time step takes every column through these operators, in this order:
//   1. Advection in x, then in y, in flux form. u is the Courant number on the face between a cell and the next one (i+1, or j+1):
//        flux = u * face,  face = c[i] + (1 - u) s[i] / 2 for u >= 0,  c[i+1] - (1 + u) s[i+1] / 2 for u < 0,  c' = c - flux + flux of the face before.
//        s is the monotonized central slope: 0 at an extremum, else the smallest of 2|a|, 2|b| and |a + b| / 2 with the sign of a and b, the
//        differences to the cell before and the cell after. Both cells of a face use the same rounded flux, so nothing is lost.
//   2. Ground: level 0 is multiplied by the retention factors of the column's deposition class; then the emissions of the column go into one level.
//   3. Vertical exchange, implicit: up[k] is the fraction that goes from level k to k+1 in a step, dn[k] from k+1 to k (diffusion and vertical wind):
//        (1 + up[k] + dn[k-1]) c[k] - up[k-1] c[k-1] - dn[k] c[k+1] = old c[k].  Solved by fixed-point tridiagonal elimination in each column.
//   4. Chemistry: the Generic Reaction Set (Azzi, Johnson, Cope 1992),
//        ROC + light -> ROC + RP (a1)   RP + NO -> NO2 (a2)   NO2 + light -> NO + O3 (a3)   NO + O3 -> NO2 (a4)
//        RP + RP -> RP (a5)             RP + NO2 -> SGN, RP + NO2 -> SNGN (together a67, fraction f6 to SGN)
//        as one implicit Euler step (a = rate constant times time step). NITER rounds, each a Newton step for RP and one for NO with O3 and NO2
//        eliminated. Sum of nitrogen (2, 3, 5, 6) and NO + O3 balance are kept to the last bit. Three rounds leave at most a few 0.01 ppb for steps of a
//        minute; long steps need more. RP changes from round to round, so NO can be below its root with a small denominator; the quotient
//        a4 NO (1 + a2 RP) / denominator is then limited below 2, which shortens that Newton step and leaves the solution as it is.
//   Columns less than two cells from the edge are never written: they hold the boundary concentrations. The y advection sees them after the x advection.
//
// Numbers
//   Concentrations: 26 bits unsigned with 16 fraction bits (ppb, below 1024); RP with 24 fraction bits (below 4).
//   u: 16 bits signed, 15 fraction bits. up, dn: 18 bits, 14 fraction bits. Retention factors: 18 bits, 17 fraction bits (1.0 = 2^17).
//   Emissions: 16 bits, 12 fraction bits, per step. a1 24, a2 12, a3 16, a4 18, a5 12, a67 17, f6 18 fraction bits, 18 bits each, unsigned.
//   Results outside the range are limited. A negative value (outflow through both faces of more than there is) becomes 0. A value above the range is
//   cut and sets the overflow flag if the column is one that is written; the flag is cleared by a start.
//
// Host port: one transfer per clock with cfg_valid and cfg_ready; cfg_ready = !busy. Read data comes with rd_valid 7 clocks after the transfer.
//   cfg_addr = {kind (3 bits), column (y, x; LY + LX bits), level (5 bits), word (3 bits)}
//   kind 0  concentration, word = species; read and write
//        1  transport of a cell: word 0 u in x, 1 u in y, 2 up, 3 dn (up and dn of the highest level are not used)
//        2  ground of a column: word s = emission of species s; word 1 = {deposition class (3), level of the emissions (5)}
//        3  chemistry: column[5:0] = time slot, level, word 0..6 = a1 a2 a3 a4 a5 a67 f6
//        4  retention factor: column[2:0] = class, word = species
//        5  registers: word 0 nx, 1 ny (5 up to the size of the memory), 2 steps, 3 time slot, 4 steps per time slot less one, 5 start
//   Kinds 1 to 4 are write only; a read of any kind but 0 gives {overflow, number of steps finished since the last start (16)}.
//   start with steps = 0 does nothing. After every (steps per slot) steps the time slot goes on by one (from 63 to 0), across runs; writing the slot starts the count again.
//
// Timing: a step takes nx * ny + 2 nx + 15 NZ + 45 NITER + 34 clocks. busy is high from the clock after the start until the last step is written.
// Reset: synchronous, one clock is enough. Ends a run; the grid is then a mixture of two steps. busy stays high for 2^(LX+1) + 15 NZ + 45 NITER + 64 clocks, while
//   old data leaves the delay memories. nx and ny become the size of the memory, steps, slot and steps per slot 0; the memories keep their contents.
//   Nothing is taken in a clock with rst.
//
// Structure: a level (aq_level) has its own part of the grid and of the tables, two advection units, one link of the elimination chain and a chemistry unit.
//   The chain goes up with 12 clocks per level and down with 3, so the levels work on different columns and write back at different times.
//   Rows and long delays are memories with clocked reads.
// Parameters: LX, LY 3 and up (LX + LY >= 6), NZ 2..32, NITER 1 and up.
// Multipliers per level: 32 advection, 29 vertical exchange, 20 NITER + 4 chemistry; 8 deposition.

package aq_pkg;
  localparam logic [25:0] CMAX = '1;
  typedef logic [7:0][25:0] cell_t;               // the species of a cell
  typedef enum logic [2:0] {ROC, RP, NO, NO2, O3, SGN, SNGN, TRC} species_t;
endpackage

// product of two unsigned numbers, one clock
module aq_mul #(parameter int A = 18, B = 18) (
  input  logic           clk,
  input  logic [A-1:0]   a,
  input  logic [B-1:0]   b,
  output logic [A+B-1:0] p
);
  wire signed [A:0] sa = {1'b0, a};
  wire signed [B:0] sb = {1'b0, b};
  wire signed [A+B+1:0] full = sa * sb;
  always_ff @(posedge clk) p <= full[A+B-1:0];
endmodule

// delay by N clocks
module aq_dly #(parameter int W = 8, N = 4) (
  input  logic         clk,
  input  logic         rst,
  input  logic [W-1:0] d,
  output logic [W-1:0] q
);
  if (N == 0) begin : g_wire
    assign q = d;
  end else if (N <= 3) begin : g_reg
    logic [N-1:0][W-1:0] r;
    always_ff @(posedge clk) begin
      r[0] <= d;
      for (int i = 1; i < N; i++) r[i] <= r[i-1];
    end
    assign q = r[N-1];
  end else begin : g_mem
    localparam int AW = $clog2(N);
    logic [W-1:0]  mem [N];
    logic [AW-1:0] wp, rp;                        // rp is one ahead of wp
    always_ff @(posedge clk) begin
      wp <= rp;
      rp <= rp == AW'(N - 1) ? '0 : rp + 1'b1;
      if (rst) begin
        wp <= '0;
        rp <= AW'(1);
      end
      mem[wp] <= d;
      q       <= mem[rp];
    end
  end
endmodule

// the same item of the cell before: one clock earlier (Y = 0) or one row earlier (Y = 1; wp counts modulo the length of a row, rp is one ahead)
module aq_prev #(parameter int W = 8, LX = 7, bit Y = 0) (
  input  logic          clk,
  input  logic [LX-1:0] wp,
  input  logic [LX-1:0] rp,
  input  logic [W-1:0]  d,
  output logic [W-1:0]  q
);
  if (Y) begin : g_row
    logic [W-1:0] mem [2**LX];
    always_ff @(posedge clk) begin
      mem[wp] <= d;
      q       <= mem[rp];
    end
  end else begin : g_reg
    always_ff @(posedge clk) q <= d;
  end
endmodule

// 1 / d for d >= 1 with F fraction bits: m * 2^-e, m = 2^22 / mantissa in (2^21, 2^22]. Six clocks.
module aq_recip #(parameter int W = 24, F = 18) (
  input  logic         clk,
  input  logic [W-1:0] d,
  output logic [22:0]  m,
  output logic [4:0]   e
);
  logic [35:0] rom [1024];                        // {difference to the next entry, 2^22 / (1 + i / 1024)}
  initial begin
    longint t0, t1;
    for (int i = 0; i < 1024; i++) begin
      t0 = (64'sd8589934592 / (1024 + i) + 1) / 2;
      t1 = (64'sd8589934592 / (1025 + i) + 1) / 2;
      rom[i] = {13'(t0 - t1), 23'(t0)};
    end
  end

  logic [4:0] lead;                               // position of the leading one, F and up
  always_comb begin
    lead = 5'd0;
    for (int i = F; i < W; i++) if (d[i]) lead = 5'(i - F);
  end

  logic [W-1:0]      d1;
  logic [4:0]        e1, e2, e3, e4, e5;
  logic [23:0]       n2;                          // mantissa without its leading one
  logic [13:0]       f3, f4;
  logic [35:0]       q3, q4;
  logic [22:0]       t5;
  logic [26:0]       c5;
  wire  [W+23:0]     wide = {d1, 24'b0} >> (F + e1);
  aq_mul #(13, 14) u_c (clk, q4[35:23], f4, c5);
  always_ff @(posedge clk) begin
    d1 <= d;        e1 <= lead;
    n2 <= wide[23:0]; e2 <= e1;
    q3 <= rom[n2[23:14]]; f3 <= n2[13:0]; e3 <= e2;
    q4 <= q3; f4 <= f3; e4 <= e3;
    t5 <= q4[22:0]; e5 <= e4;
    m  <= t5 - 23'((c5 + 27'd8192) >> 14); e <= e5;
  end
endmodule

// advection of the eight species of one level along one direction. Cell n comes in at clock t, cell n-2 leaves at t+13;
// u, for the face between n-2 and n-1, is wanted at t+5. A set `sat` stays with its cell.
module aq_advect #(parameter int LX = 7, bit Y = 0) (
  input  logic               clk,
  input  logic               rst,
  input  logic [LX-1:0]      wp,
  input  logic [LX-1:0]      rp,
  input  aq_pkg::cell_t      c,
  input  logic               sat,
  input  logic signed [15:0] u,
  output aq_pkg::cell_t      q,
  output logic               q_sat
);
  logic [LX-1:0] w, r;                            // own copy, any phase will do
  always_ff @(posedge clk) begin
    w <= wp;
    r <= rp;
  end

  logic               pos6;
  logic [15:0]        au6;
  logic signed [17:0] om6;
  logic signed [15:0] u6, u7, u8;
  logic [7:0]         over;
  logic               s1, s2, s12;
  assign au6 = u[15] ? -u : u;
  always_ff @(posedge clk) begin
    om6 <= 18'sd32768 - $signed({2'b0, au6});
    u6  <= u;
    u7  <= u6;
    u8  <= u7;
  end
  aq_prev #(1, LX, Y) u_s1 (clk, w, r, sat, s1);
  aq_prev #(1, LX, Y) u_s2 (clk, w, r, s1, s2);
  aq_dly  #(1, 12)    u_sd (clk, rst, s2, s12);

  assign pos6 = !u[15];
  for (genvar s = 0; s < 8; s++) begin : g_s
    logic [25:0]        c1, c2, ca, cb, cb11, ad, ap, h, mag, up6, up7;
    logic [26:0]        mn;
    logic signed [26:0] d, dp, sa, sb, sl6, face8, f10, fp10;
    logic               neg2, same2, neg3, same3, neg4;
    logic signed [44:0] pr7;
    logic signed [42:0] fl9;
    logic signed [27:0] df11;
    logic signed [28:0] sum12;
    aq_prev #(26, LX, Y) u_c1 (clk, w, r, c[s], c1);
    aq_prev #(26, LX, Y) u_c2 (clk, w, r, c1, c2);
    aq_prev #(27, LX, Y) u_sl (clk, w, r, sa, sb);
    aq_prev #(27, LX, Y) u_fl (clk, w, r, f10, fp10);
    aq_dly  #(52, 5)     u_ca (clk, rst, {c1, c2}, {ca, cb});
    aq_dly  #(26, 6)     u_cb (clk, rst, cb, cb11);
    always_ff @(posedge clk) begin
      d     <= $signed({1'b0, c[s]}) - $signed({1'b0, c1});
      dp    <= $signed({1'b0, c1}) - $signed({1'b0, c2});
      ad    <= 26'(d[26] ? -d : d);
      ap    <= 26'(dp[26] ? -dp : dp);
      neg2  <= d[26];
      same2 <= d[26] == dp[26];
      h     <= 26'(({1'b0, ad} + {1'b0, ap}) >> 1);
      mn    <= {ad < ap ? ad : ap, 1'b0};
      neg3  <= neg2;
      same3 <= same2;
      mag   <= !same3 ? '0 : {1'b0, h} < mn ? h : mn[25:0];
      neg4  <= neg3;
      sa    <= neg4 ? -$signed({1'b0, mag}) : $signed({1'b0, mag});
      // face value
      up6   <= pos6 ? cb : ca;
      sl6   <= pos6 ? sb : -sa;
      pr7   <= sl6 * om6;
      up7   <= up6;
      face8 <= $signed({1'b0, up7}) + 27'((pr7 + 45'sd32768) >>> 16);
      fl9   <= face8 * u8;
      f10   <= 27'((fl9 + 43'sd16384) >>> 15);
      df11  <= fp10 - f10;
      sum12 <= $signed({3'b0, cb11}) + df11;
      q[s]  <= sum12[28] ? '0 : |sum12[27:26] ? aq_pkg::CMAX : sum12[25:0];
      over[s] <= !sum12[28] && |sum12[27:26];
    end
  end
  logic s13;
  always_ff @(posedge clk) s13 <= s12;
  assign q_sat = s13 || |over;
endmodule

// one round of the chemistry, 45 clocks
module aq_round (
  input  logic               clk,
  input  logic               rst,
  input  logic [6:0][17:0]   a,                   // a1 a2 a3 a4 a5 a67 f6
  // constant over the rounds
  input  logic [26:0]        src,                 // RP at the start + a1 ROC, 24 fraction bits
  input  logic [25:0]        no0,                 // NO at the start
  input  logic [26:0]        tot,                 // NO + NO2 at the start
  input  logic signed [27:0] ad,                  // a4 (O3 - NO), 16 fraction bits
  // iterates
  input  logic [25:0]        r,
  input  logic [25:0]        x,
  input  logic [25:0]        n,
  input  logic               sat,
  output logic [25:0]        r_o,
  output logic [25:0]        x_o,
  output logic [25:0]        n_o,
  output logic [25:0]        p_o,                 // a2 RP, 18 fraction bits
  output logic [26:0]        l_o,                 // NO2 lost to SGN and SNGN
  output logic               sat_o
);
  // RP
  logic [43:0] p_ax, p_an, p_q;
  logic [31:0] ax2;
  logic [26:0] an2;
  logic [25:0] q2, q10, r12, r14;
  logic [32:0] ls3, dr4;
  logic [25:0] q3;
  logic [22:0] mr, mb, mx;
  logic [4:0]  er, eb, ex, er11, ex36;
  logic [26:0] src10;
  logic [48:0] p_g;
  logic [49:0] p_s;
  logic [24:0] g12;
  logic [27:0] s12, s13;
  logic [50:0] p_rg;
  logic        c14, c44, c45, cx41, cx44;
  logic [28:0] rsum;
  assign rsum = 29'(s13) + 29'((p_rg + 51'd8388608) >> 24);
  aq_mul #(18, 26) u_ax (clk, a[1], x, p_ax);
  aq_mul #(18, 26) u_an (clk, a[5], n, p_an);
  aq_mul #(18, 26) u_q  (clk, a[4], r, p_q);
  aq_recip #(33, 16) u_rr (clk, dr4, mr, er);
  aq_dly #(26, 8)  u_q10 (clk, rst, q2, q10);
  aq_dly #(27, 10) u_s10 (clk, rst, src, src10);
  aq_dly #(26, 12) u_r12 (clk, rst, r, r12);
  aq_mul #(26, 23) u_g  (clk, q10, mr, p_g);
  aq_mul #(27, 23) u_s  (clk, src10, mr, p_s);
  aq_mul #(26, 25) u_rg (clk, r12, g12, p_rg);
  always_ff @(posedge clk) begin
    ax2  <= 32'((p_ax + 44'd2048) >> 12);
    an2  <= 27'((p_an + 44'd65536) >> 17);
    q2   <= 26'((p_q + 44'd131072) >> 18);
    ls3  <= 33'(ax2) + 33'(an2);
    q3   <= q2;
    dr4  <= ls3 + 33'd65536 + 33'((q3 + 27'd1) >> 1);
    er11 <= er;
    g12  <= 25'(((p_g >> (6'd15 + er11)) + 1'b1) >> 1);
    s12  <= 28'(((p_s >> (6'd21 + er11)) + 1'b1) >> 1);
    s13  <= s12;
    r14  <= |rsum[28:26] ? aq_pkg::CMAX : rsum[25:0];
    c14  <= |rsum[28:26];
  end

  // 1 / (1 + a67 RP) and NO (1 + a2 RP)
  logic [43:0] p_p, p_be;
  logic [25:0] p16, p26, x16, x17;
  logic [24:0] be16;
  logic [25:0] db17;
  logic [51:0] p_xp;
  logic [28:0] zsum;
  logic [26:0] z18;
  logic [44:0] p_az;
  logic [26:0] az20;
  logic [22:0] b24, cb25;
  assign zsum = 29'(x17) + 29'((p_xp + 52'd131072) >> 18);
  aq_mul #(18, 26) u_p  (clk, a[1], r14, p_p);
  aq_mul #(18, 26) u_be (clk, a[5], r14, p_be);
  aq_dly #(26, 16) u_x16 (clk, rst, x, x16);
  aq_mul #(26, 26) u_xp (clk, x16, p16, p_xp);
  aq_mul #(18, 27) u_az (clk, a[3], z18, p_az);
  aq_recip #(26, 22) u_rb (clk, db17, mb, eb);
  always_ff @(posedge clk) begin
    p16  <= 26'((p_p + 44'd131072) >> 18);
    be16 <= 25'((p_be + 44'd262144) >> 19);
    db17 <= 26'(be16) + 26'd4194304;
    x17  <= x16;
    z18  <= |zsum[28:27] ? '1 : zsum[26:0];
    az20 <= 27'((p_az + 45'd131072) >> 18);
    b24  <= 23'((({mb, 1'b0} >> eb) + 1'b1) >> 1);
    cb25 <= 23'd4194304 - b24;
  end

  // NO
  logic [40:0]        p_ab;
  logic [19:0]        ab26, ab35;
  logic [26:0]        az26, az35;
  logic [26:0]        lp27;
  logic signed [29:0] la27, d28;
  logic [28:0]        dx29;
  logic signed [27:0] ad26;
  logic [25:0]        no35, x37;
  logic [48:0]        p_n;
  logic [49:0]        p_h;
  logic [42:0]        p_hb;
  logic [26:0]        n37, n38, n39, tot37, tot40, tot41;
  logic [49:0]        h36;                       // a4 NO (1 + a2 RP) / denominator, 24 fraction bits
  logic [24:0]        h37, hb37;                 // h37: limited below 2
  assign h36 = ((p_h >> (6'd13 + ex36)) + 1'b1) >> 1;
  logic [50:0]        p_xh, p_th;
  logic [28:0]        s39, s40;
  logic [25:0]        x41, x45;
  aq_mul #(18, 23) u_ab (clk, a[2], b24, p_ab);
  aq_dly #(26, 10) u_p26  (clk, rst, p16, p26);
  aq_dly #(27, 6)  u_az26 (clk, rst, az20, az26);
  aq_dly #(28, 26) u_ad   (clk, rst, ad, ad26);
  aq_recip #(29, 16) u_rx (clk, dx29, mx, ex);
  aq_dly #(47, 9)  u_35   (clk, rst, {ab26, az26}, {ab35, az35});
  aq_dly #(26, 35) u_no   (clk, rst, no0, no35);
  aq_dly #(26, 37) u_x37  (clk, rst, x, x37);
  aq_dly #(27, 37) u_t37  (clk, rst, tot, tot37);
  aq_dly #(27, 3)  u_t40  (clk, rst, tot37, tot40);
  aq_mul #(26, 23) u_n    (clk, no35, mx, p_n);
  aq_mul #(27, 23) u_h    (clk, az35, mx, p_h);
  aq_mul #(20, 23) u_hb   (clk, ab35, mx, p_hb);
  aq_mul #(26, 25) u_xh   (clk, x37, h37, p_xh);
  aq_mul #(26, 25) u_th   (clk, tot37[26:1], hb37, p_th);
  always_ff @(posedge clk) begin
    ab26 <= 20'((p_ab + 41'd524288) >> 20);
    lp27 <= 27'd65536 + 27'((p26 + 27'd2) >> 2) + 27'((ab26 + 21'd2) >> 2);
    la27 <= 30'(ad26) + $signed({2'b0, az26, 1'b0});
    d28  <= $signed({3'b0, lp27}) + la27;
    dx29 <= d28 < 30'sd65536 ? 29'd65536 : d28[28:0];      // below 1 only by rounding
    ex36 <= ex;
    n37  <= 27'(((p_n >> (6'd21 + ex36)) + 1'b1) >> 1);
    h37  <= |h36[49:25] ? '1 : h36[24:0];
    hb37 <= 25'(((p_hb >> (6'd15 + ex36)) + 1'b1) >> 1);
    n38  <= n37;
    s39  <= 29'((p_xh + 51'd8388608) >> 24) + 29'((p_th + 51'd4194304) >> 23);
    n39  <= n38;
    s40  <= s39 + 29'(n39);
    x41  <= s40 > 29'(tot40) ? (tot40[26] ? aq_pkg::CMAX : tot40[25:0]) : |s40[28:26] ? aq_pkg::CMAX : s40[25:0];
    tot41 <= tot40;
    cx41 <= s40 > 29'(tot40) ? tot40[26] : |s40[28:26];
  end

  // NO2 = what is left, less the share that RP turns into SGN and SNGN
  logic [26:0] w42, w43, w44, l44, l45;
  logic [22:0] cb42;
  logic [48:0] p_l;
  logic [27:0] n45w;
  logic [25:0] n45;
  assign n45w = {1'b0, w44} - {1'b0, l44};
  aq_dly #(23, 17) u_cb (clk, rst, cb25, cb42);
  aq_mul #(26, 23) u_l  (clk, w42[26:1], cb42, p_l);
  aq_dly #(26, 31) u_ro (clk, rst, r14, r_o);
  aq_dly #(26, 19) u_po (clk, rst, p26, p_o);
  aq_dly #(26, 4)  u_xo (clk, rst, x41, x45);
  aq_dly #(1, 30)  u_c  (clk, rst, c14, c44);
  aq_dly #(1, 3)   u_cx (clk, rst, cx41, cx44);
  logic sat44;
  aq_dly #(1, 44)  u_sat (clk, rst, sat, sat44);
  always_ff @(posedge clk) begin
    w42 <= tot41 - 27'(x41);
    w43 <= w42;
    w44 <= w43;
    l44 <= 27'((p_l + 49'd1048576) >> 21);
    l45 <= l44;
    n45 <= n45w[26] ? aq_pkg::CMAX : n45w[25:0];
    c45 <= sat44 || c44 || cx44 || n45w[26];
  end
  assign x_o   = x45;
  assign n_o   = n45;
  assign l_o   = l45;
  assign sat_o = c45;
endmodule

// chemistry of one level, 8 + 45 NITER clocks
module aq_chem #(parameter int NITER = 3) (
  input  logic             clk,
  input  logic             rst,
  input  logic [6:0][17:0] a,
  input  aq_pkg::cell_t    c,
  input  logic             sat,
  output aq_pkg::cell_t    q,
  output logic             q_sat
);
  import aq_pkg::*;
  // before the first round
  logic [43:0]        p_a1;
  logic [25:0]        rp1;
  logic [26:0]        tot1, tot3;
  logic signed [26:0] dl1, dl3;
  logic signed [18:0] a4s;
  logic signed [45:0] p_ad;
  logic signed [27:0] ad3;
  logic [28:0]        ssum;
  logic [26:0]        src2, src3;
  logic               c2, c3, sat2;
  logic [25:0]        r3, x3, n3;
  assign a4s  = {1'b0, a[3]};
  assign ssum = 29'(rp1) + 29'((p_a1 + 44'd32768) >> 16);
  aq_mul #(18, 26) u_a1 (clk, a[0], c[ROC], p_a1);
  aq_dly #(1, 2)   u_c2 (clk, rst, sat, sat2);
  aq_dly #(78, 3)  u_i3 (clk, rst, {c[RP], c[NO], c[NO2]}, {r3, x3, n3});
  aq_dly #(54, 2)  u_t3 (clk, rst, {tot1, dl1}, {tot3, dl3});
  always_ff @(posedge clk) begin
    rp1  <= c[RP];
    tot1 <= 27'(c[NO]) + 27'(c[NO2]);
    dl1  <= $signed({1'b0, c[O3]}) - $signed({1'b0, c[NO]});
    src2 <= |ssum[28:27] ? '1 : ssum[26:0];
    c2   <= |ssum[28:27];
    p_ad <= dl1 * a4s;
    src3 <= src2;
    c3   <= c2 || sat2;
    ad3  <= 28'((p_ad + 46'sd131072) >>> 18);
  end

  // rounds
  logic [NITER:0][25:0]        r, x, n;
  logic [NITER:0][26:0]        src, tot;
  logic [NITER:0][25:0]        no0;
  logic [NITER:0][27:0]        ad;
  logic [NITER:0]              st;
  logic [NITER-1:0][25:0]      p;
  logic [NITER-1:0][26:0]      l;
  assign r[0]   = r3;
  assign x[0]   = x3;
  assign n[0]   = n3;
  assign src[0] = src3;
  assign tot[0] = tot3;
  assign no0[0] = x3;
  assign ad[0]  = ad3;
  assign st[0]  = c3;
  for (genvar i = 0; i < NITER; i++) begin : g_r
    aq_round u_r (.clk, .rst, .a, .src(src[i]), .no0(no0[i]), .tot(tot[i]), .ad(ad[i]), .r(r[i]), .x(x[i]), .n(n[i]), .sat(st[i]),
                  .r_o(r[i+1]), .x_o(x[i+1]), .n_o(n[i+1]), .p_o(p[i]), .l_o(l[i]), .sat_o(st[i+1]));
    if (i < NITER - 1) begin : g_d
      aq_dly #(108, 45) u_d (clk, rst, {src[i], tot[i], no0[i], ad[i]}, {src[i+1], tot[i+1], no0[i+1], ad[i+1]});
    end else begin : g_e
      assign {src[i+1], tot[i+1], no0[i+1], ad[i+1]} = '0;
    end
  end

  // after the last round: O3, SGN and SNGN
  localparam int LE = 3 + 45 * NITER;             // clock of the last iterates
  logic [25:0]        x1, x2, xe;
  logic [26:0]        l1, l2, r63, r73;
  logic signed [26:0] dle;
  logic [51:0]        p_xp;
  logic [44:0]        p_l6;
  logic signed [35:0] o3s, o4;
  logic [27:0]        g4, h4;
  logic [25:0]        roc4, trc4, sgn3, sng3, r5, x5, n5;
  logic               s4;
  assign xe = x[NITER];
  aq_mul #(26, 26) u_xp (clk, xe, p[NITER-1], p_xp);
  aq_mul #(27, 18) u_l6 (clk, l[NITER-1], a[6], p_l6);
  aq_dly #(27, LE - 1) u_dl (clk, rst, dl3, dle);   // from clock 3 to LE + 2
  aq_dly #(52, LE + 4) u_in (clk, rst, {c[ROC], c[TRC]}, {roc4, trc4});
  aq_dly #(52, LE + 3) u_sg (clk, rst, {c[SGN], c[SNGN]}, {sgn3, sng3});
  aq_dly #(78, 4) u_it (clk, rst, {r[NITER], xe, n[NITER]}, {r5, x5, n5});
  aq_dly #(1, 4)  u_st (clk, rst, st[NITER], s4);
  logic [33:0]        xp2;
  logic [26:0]        l62;
  always_ff @(posedge clk) begin
    x1  <= xe;
    l1  <= l[NITER-1];
    x2  <= x1;
    l2  <= l1;
    xp2 <= 34'((p_xp + 52'd131072) >> 18);
    l62 <= 27'((p_l6 + 45'd131072) >> 18);
    o3s <= $signed({2'b0, xp2}) + $signed({10'b0, x2}) + 36'(dle);
    r63 <= l62;
    r73 <= l2 - l62;
    o4  <= o3s;
    g4  <= 28'(sgn3) + 28'(r63);
    h4  <= 28'(sng3) + 28'(r73);
    q[ROC]  <= roc4;
    q[TRC]  <= trc4;
    q[RP]   <= r5;
    q[NO]   <= x5;
    q[NO2]  <= n5;
    q[O3]   <= o4[35] ? '0 : |o4[34:26] ? CMAX : o4[25:0];
    q[SGN]  <= |g4[27:26] ? CMAX : g4[25:0];
    q[SNGN] <= |h4[27:26] ? CMAX : h4[25:0];
    q_sat   <= s4 || (!o4[35] && |o4[34:26]) || |g4[27:26] || |h4[27:26];
  end
endmodule

// level K
module aq_level #(parameter int LX = 7, LY = 7, NZ = 20, NITER = 3, K = 0, localparam int AW = LX + LY) (
  input  logic              clk,
  input  logic              rst,
  // host, held in registers
  input  logic              h_we,
  input  logic [2:0]        h_kind,
  input  logic [AW-1:0]     h_col,
  input  logic [4:0]        h_lev,
  input  logic [2:0]        h_word,
  input  logic [25:0]       h_data,
  input  logic [2:0]        r_word,               // species of a read, with the data
  output logic [25:0]       r_data,
  // pass
  input  logic              run,                  // results may be written
  input  logic [5:0]        slot,
  input  logic [LX-1:0]     wp,
  input  logic [LX-1:0]     rp,
  input  logic [AW-1:0]     a_c,                  // address of the column read
  input  logic [AW-1:0]     a_u,                  // ... of the winds in x and y
  input  logic [AW-1:0]     a_v,
  input  logic [7:0][17:0]  keep,                 // retention factors (level 0)
  input  logic [7:0][15:0]  emis,                 // emissions and their level
  input  logic [4:0]        elev,
  input  logic [AW+2:0]     tag,                  // {last, inner, valid, column} at the start of the level's elimination
  output logic [AW+2:0]     tag_o,                // 12 clocks later, for the next level
  // elimination chain
  input  logic [22:0]       w_i,
  input  logic [17:0]       up_i,
  input  aq_pkg::cell_t     y_i,
  output logic [22:0]       w_o,
  output logic [17:0]       up_o,
  output aq_pkg::cell_t     y_o,
  input  aq_pkg::cell_t     c_i,                  // from the level above
  output aq_pkg::cell_t     c_o,
  output logic              done,                 // last column written
  output logic              over
);
  import aq_pkg::*;
  localparam int U  = NZ - 1 - K;                 // levels above
  localparam int LC = 8 + 45 * NITER;

  // ---------------------------------------------------------------- grid, winds, chemistry coefficients
  wire           h_me = h_we && h_lev == 5'(K);
  cell_t         c1, c0, wd;
  logic [7:0]    we;
  logic [AW-1:0] wa;
  for (genvar s = 0; s < 8; s++) begin : g_mem
    logic [25:0] mem [2**AW];
    always_ff @(posedge clk) begin
      if (we[s]) mem[wa] <= wd[s];
      c1[s] <= mem[a_c];
      c0[s] <= c1[s];
    end
  end
  always_ff @(posedge clk) r_data <= c0[r_word];

  logic signed [15:0] umem [2**AW], vmem [2**AW], u1, u2, v1, v2;
  always_ff @(posedge clk) begin
    if (h_me && h_kind == 3'd1 && h_word == 3'd0) umem[h_col] <= h_data[15:0];
    if (h_me && h_kind == 3'd1 && h_word == 3'd1) vmem[h_col] <= h_data[15:0];
    u1 <= umem[a_u];
    u2 <= u1;
    v1 <= vmem[a_v];
    v2 <= v1;
  end

  logic [6:0][17:0] a1, a;
  for (genvar i = 0; i < 7; i++) begin : g_a
    logic [17:0] mem [64];
    always_ff @(posedge clk) begin
      if (h_me && h_kind == 3'd3 && h_word == 3'(i)) mem[h_col[5:0]] <= h_data[17:0];
      a1[i] <= mem[slot];
      a[i]  <= a1[i];
    end
  end

  // ---------------------------------------------------------------- horizontal advection
  cell_t cx, cy;
  logic  sx, sy;
  aq_advect #(LX, 1'b0) u_x (.clk, .rst, .wp, .rp, .c(c0), .sat(1'b0), .u(u2), .q(cx), .q_sat(sx));
  aq_advect #(LX, 1'b1) u_y (.clk, .rst, .wp, .rp, .c(cx), .sat(sx), .u(v2), .q(cy), .q_sat(sy));

  // ---------------------------------------------------------------- deposition and emission, 3 clocks
  cell_t      ce2, z;
  logic       se2, sz;
  logic [7:0] ov3;
  logic       so3;
  logic [7:0] od2;
  assign sz = so3 || |ov3;
  if (K == 0) begin : g_dep
    for (genvar s = 0; s < 8; s++) begin : g_s
      logic [43:0] pd;
      aq_mul #(26, 18) u_d (clk, cy[s], keep[s], pd);
      wire [26:0] pr = 27'((pd + 44'd65536) >> 17);
      always_ff @(posedge clk) begin
        ce2[s] <= pr[26] ? CMAX : pr[25:0];
        od2[s] <= pr[26];
      end
    end
  end else begin : g_no
    assign od2 = '0;
    aq_dly #(208, 2) u_d (clk, rst, cy, ce2);
  end
  aq_dly #(1, 2) u_se (clk, rst, sy, se2);
  logic here;
  always_ff @(posedge clk) begin
    here <= elev == 5'(K);
    so3  <= se2 || |od2;
  end
  for (genvar s = 0; s < 8; s++) begin : g_em
    logic [26:0] sum;
    assign sum = 27'(ce2[s]) + (here ? {7'b0, emis[s], 4'b0} : 27'd0);
    always_ff @(posedge clk) begin
      z[s]   <= sum[26] ? CMAX : sum[25:0];
      ov3[s] <= sum[26];
    end
  end

  // ---------------------------------------------------------------- elimination upwards; t = 0 when `tag` is there
  aq_dly #(AW + 3, 12) u_tag (clk, rst, tag, tag_o);
  logic [17:0] up2, dn2, up9, dn9;
  if (U > 0) begin : g_kz
    logic [17:0] um [2**AW], dm [2**AW], up1, dn1;
    always_ff @(posedge clk) begin
      if (h_me && h_kind == 3'd1 && h_word == 3'd2) um[h_col] <= h_data[17:0];
      if (h_me && h_kind == 3'd1 && h_word == 3'd3) dm[h_col] <= h_data[17:0];
      up1 <= um[tag[AW-1:0]];
      dn1 <= dm[tag[AW-1:0]];
      up2 <= up1;
      dn2 <= dn1;
    end
  end else begin : g_top
    assign up2 = '0;
    assign dn2 = '0;
  end
  logic [23:0] piv3;
  logic [22:0] m9, m11;
  logic [4:0]  e9, e10, e11, e12;
  always_ff @(posedge clk) begin
    piv3 <= 24'd262144 + {2'b0, up2, 4'b0} + 24'(w_i);
    e10  <= e9;
    e12  <= e11;
  end
  aq_recip #(24, 18) u_rp (clk, piv3, m9, e9);
  aq_dly #(36, 7) u_ud (clk, rst, {up2, dn2}, {up9, dn9});
  aq_dly #(28, 2) u_me (clk, rst, {m9, e9}, {m11, e11});
  assign up_o = up9;

  // With 23 fractional bits, rounding a factor adds at most four concentration counts
  // when multiplied by a full-scale 26-bit sample. Both factors can approach 16.
  logic [26:0] g11;                               // dn / pivot, UQ4.23
  if (U > 0) begin : g_fac
    logic [40:0] p_v, p_g, p_w;
    logic [20:0] v11, nv12;
    logic [17:0] dn12;
    logic [38:0] p_w13;
    aq_mul #(18, 23) u_v (clk, up9, m9, p_v);
    aq_mul #(18, 23) u_g (clk, dn9, m9, p_g);
    aq_dly #(18, 3)  u_d (clk, rst, dn9, dn12);
    aq_mul #(18, 21) u_w (clk, dn12, nv12, p_w13);
    always_ff @(posedge clk) begin
      v11  <= 21'(((p_v >> (6'd15 + e10)) + 1'b1) >> 1);
      g11  <= 27'(((p_g >> (6'd12 + e10)) + 1'b1) >> 1);
      nv12 <= 21'd1048576 - v11;                  // share of level K that does not go up
      w_o  <= 23'((p_w13 + 39'd32768) >> 16);
    end
  end else begin : g_nofac
    assign g11 = '0;
    assign w_o = '0;
  end

  cell_t       d11, y14, yi11;
  logic        sd11, sd13, sy14;
  logic [7:0]  ovy;
  logic [26:0] h11;                               // up of the level below / pivot, UQ4.23
  aq_dly #(209, 12 * K) u_d (clk, rst, {sz, z}, {sd11, d11});
  aq_dly #(1, 2) u_sd (clk, rst, sd11, sd13);
  always_ff @(posedge clk) sy14 <= sd13;
  if (K > 0) begin : g_h
    logic [17:0] ub9;
    logic [40:0] p_u;
    aq_dly #(18, 12)  u_ub (clk, rst, up_i, ub9);
    aq_mul #(18, 23)  u_u  (clk, ub9, m9, p_u);
    aq_dly #(208, 9)  u_yi (clk, rst, y_i, yi11);
    always_ff @(posedge clk) h11 <= 27'(((p_u >> (6'd12 + e10)) + 1'b1) >> 1);
  end else begin : g_noh
    assign h11  = '0;
    assign yi11 = '0;
  end
  for (genvar s = 0; s < 8; s++) begin : g_y
    logic [48:0] p_d;
    logic [52:0] p_y;
    logic [26:0] ds13;
    logic [29:0] ys13;
    logic [30:0] sum;
    aq_mul #(26, 23) u_d (clk, d11[s], m11, p_d);
    if (K > 0) begin : g_b
      aq_mul #(26, 27) u_y (clk, yi11[s], h11, p_y);
    end else begin : g_nb
      assign p_y = '0;
    end
    assign sum = 31'(ds13) + 31'(ys13);
    always_ff @(posedge clk) begin
      ds13   <= 27'(((p_d >> (6'd21 + e12)) + 1'b1) >> 1);
      ys13   <= 30'((p_y + 53'd4194304) >> 23);
      y14[s] <= |sum[30:26] ? CMAX : sum[25:0];
      ovy[s] <= |sum[30:26];
    end
  end
  assign y_o = y14;

  // ---------------------------------------------------------------- substitution downwards; c_i is there at t = 15 U + 11
  cell_t cv;
  logic  sv;
  if (U > 0) begin : g_back
    cell_t       yb;
    logic        sb, sb3;
    logic [26:0] gb;
    logic [7:0]  ovc;
    aq_dly #(27, 15 * U)      u_g (clk, rst, g11, gb);
    aq_dly #(209, 15 * U - 2) u_y (clk, rst, {sy14 || |ovy, y14}, {sb, yb});
    for (genvar s = 0; s < 8; s++) begin : g_s
      logic [52:0] p_c;
      logic [30:0] sum;
      aq_mul #(26, 27) u_c (clk, c_i[s], gb, p_c);
      always_ff @(posedge clk) begin
        sum    <= 31'(yb[s]) + 31'((p_c + 53'd4194304) >> 23);
        cv[s]  <= |sum[30:26] ? CMAX : sum[25:0];
        ovc[s] <= |sum[30:26];
      end
    end
    aq_dly #(1, 2) u_s (clk, rst, sb, sb3);
    assign sv = sb3 || |ovc;
  end else begin : g_high
    assign cv = y14;
    assign sv = sy14 || |ovy;
  end
  assign c_o = cv;

  // ---------------------------------------------------------------- chemistry and write back
  cell_t         q;
  logic          sq;
  logic [AW+2:0] tw;
  aq_chem #(NITER) u_chem (.clk, .rst, .a, .c(cv), .sat(sv), .q(q), .q_sat(sq));
  aq_dly #(AW + 3, 15 * U + 14 + LC) u_tw (clk, rst, tag, tw);
  wire put = run && tw[AW] && tw[AW+1];
  always_ff @(posedge clk) begin
    for (int s = 0; s < 8; s++) we[s] <= put || (h_me && h_kind == 3'd0 && h_word == 3'(s));
    wa   <= run ? tw[AW-1:0] : h_col;
    wd   <= run ? q : {8{h_data}};
    over <= put && sq;
    done <= run && tw[AW] && tw[AW+2];
  end
endmodule

module air_quality #(
  parameter int LX = 7, LY = 7, NZ = 20, NITER = 3,
  localparam int AW = LX + LY
) (
  input  logic          clk,
  input  logic          rst,
  input  logic          cfg_valid,
  output logic          cfg_ready,
  input  logic          cfg_we,
  input  logic [AW+10:0] cfg_addr,
  input  logic [25:0]   cfg_wdata,
  output logic          rd_valid,
  output logic [25:0]   rd_data,
  output logic          busy
);
  import aq_pkg::*;
  // ---------------------------------------------------------------- host port
  typedef enum logic [2:0] {FLUSH, IDLE, PREP, SCAN, DRAIN} state_t;
  state_t        state;
  logic          h_we;
  logic [2:0]    h_kind, h_word;
  logic [AW-1:0] h_col;
  logic [4:0]    h_lev;
  logic [25:0]   h_data;
  wire           take  = cfg_valid && cfg_ready && !rst;
  wire [2:0]     kind  = cfg_addr[AW+10 -: 3];
  wire [2:0]     word  = cfg_addr[2:0];
  wire           regw  = take && cfg_we && kind == 3'd5;
  logic [15:0]   steps, left, count, hold, held;
  logic [LX:0]   nx;
  logic [LY:0]   ny;
  logic [5:0]    slot;
  logic          sticky;
  wire           start = regw && word == 3'd5 && steps != '0;
  assign cfg_ready = state == IDLE;
  assign busy      = state != IDLE;
  always_ff @(posedge clk) begin
    h_we   <= take && cfg_we;
    h_kind <= kind;
    h_col  <= cfg_addr[8 +: AW];
    h_lev  <= cfg_addr[7:3];
    h_word <= word;
    h_data <= cfg_wdata;
  end

  // ---------------------------------------------------------------- sequence of the steps
  localparam int NF = 2 * 2**LX + 15 * NZ + 45 * NITER + 64;
  localparam int FW = $clog2(NF + 1);
  logic [FW-1:0] fcnt;
  logic [1:0]    prep;
  logic [LX-1:0] i;
  logic [LY-1:0] j;
  logic [NZ-1:0] lv_done, lv_over;
  logic          run, step_end;
  wire           i_last = {1'b0, i} == nx - 1'b1;
  wire           j_last = {1'b0, j} == ny - 1'b1;
  assign step_end = state == DRAIN && lv_done[0];      // level 0 is the last to be written
  always_ff @(posedge clk) begin
    run <= state == PREP || state == SCAN || state == DRAIN;
    case (state)
      FLUSH: begin
        fcnt <= fcnt - 1'b1;
        if (fcnt == FW'(1)) state <= IDLE;
      end
      IDLE: if (start) state <= PREP;
      PREP: begin
        prep <= prep - 1'b1;
        if (prep == '0) state <= SCAN;
      end
      SCAN: begin
        i <= i_last ? '0 : i + 1'b1;
        if (i_last) j <= j_last ? '0 : j + 1'b1;
        if (i_last && j_last) state <= DRAIN;
      end
      default: if (lv_done[0]) state <= left == 16'd1 ? IDLE : PREP;
    endcase
    if (state == IDLE || state == DRAIN) prep <= 2'd2;
    if (|lv_over) sticky <= 1'b1;
    if (step_end) begin
      left  <= left - 1'b1;
      count <= count + 1'b1;
      held  <= held == hold ? '0 : held + 1'b1;
      if (held == hold) slot <= slot + 1'b1;
    end
    if (start) begin
      left   <= steps;
      count  <= '0;
      sticky <= 1'b0;
    end
    if (regw)
      case (word)
        3'd0: nx    <= cfg_wdata[LX:0];
        3'd1: ny    <= cfg_wdata[LY:0];
        3'd2: steps <= cfg_wdata[15:0];
        3'd3: begin
          slot <= cfg_wdata[5:0];
          held <= '0;
        end
        3'd4: hold <= cfg_wdata[15:0];
        default: ;
      endcase
    if (rst) begin
      state  <= FLUSH;
      fcnt   <= FW'(NF);
      run    <= 1'b0;
      i      <= '0;
      j      <= '0;
      nx     <= (LX+1)'(2**LX);
      ny     <= (LY+1)'(2**LY);
      steps  <= '0;
      count  <= '0;
      slot   <= '0;
      hold   <= '0;
      held   <= '0;
      sticky <= 1'b0;
    end
  end

  // pointers of the row memories
  logic [LX-1:0] wp, rp;
  always_ff @(posedge clk) begin
    wp <= rp;
    rp <= {1'b0, rp} == nx - 1'b1 ? '0 : rp + 1'b1;
    if (rst || start) begin
      wp <= '0;
      rp <= LX'(1);
    end
  end

  // ---------------------------------------------------------------- way of a column: {last, inner, valid, column}
  typedef struct packed {
    logic          last, inner, valid;
    logic [AW-1:0] col;
  } tag_t;
  tag_t tag, ty, ty1, ty2, tl, tu, tv, tg;
  wire i_in = i >= LX'(2) && {1'b0, i} + (LX+1)'(2) < nx;
  wire j_in = j >= LY'(2) && {1'b0, j} + (LY+1)'(2) < ny;
  always_ff @(posedge clk) begin
    tag.col   <= state == SCAN ? {j, i} : h_col;
    tag.valid <= state == SCAN && !rst;
    tag.inner <= i_in && j_in;
    tag.last  <= i_last && j_last;
  end
  // Column m reaches the y advection 17 clocks after its address, and two rows later (ty2) it is the cell that is finished 13 clocks on.
  aq_dly  #(AW + 3, 7)       u_tu (clk, rst, tag, tu);
  aq_dly  #(AW + 3, 17)      u_ty (clk, rst, tag, ty);
  aq_prev #(AW + 3, LX, 1'b1) u_t1 (clk, wp, rp, ty, ty1);
  aq_prev #(AW + 3, LX, 1'b1) u_t2 (clk, wp, rp, ty1, ty2);
  aq_dly  #(AW + 3, 3)       u_tv (clk, rst, ty2, tv);
  aq_dly  #(AW + 3, 5)       u_tl (clk, rst, ty2, tl);
  aq_dly  #(AW + 3, 9)       u_tg (clk, rst, ty2, tg);

  // ---------------------------------------------------------------- ground: emissions, their level, deposition class
  logic [7:0][15:0] em1, em2, em;
  for (genvar s = 0; s < 8; s++) begin : g_ground
    localparam int W = s == RP ? 8 : 16;
    logic [W-1:0] mem [2**AW];
    always_ff @(posedge clk) begin
      if (h_we && h_kind == 3'd2 && h_word == 3'(s)) mem[h_col] <= h_data[W-1:0];
      em1[s] <= 16'(mem[tg.col]);
      em2[s] <= em1[s];
    end
  end
  logic [7:0][15:0] em_d;
  logic [7:0][17:0] kp1, keep;
  aq_dly #(128, 4) u_em (clk, rst, em2, em);      // with the clock after the deposition
  logic [4:0] elev;
  aq_dly #(5, 3) u_el (clk, rst, em2[RP][4:0], elev);
  always_comb begin
    em_d     = em;
    em_d[RP] = '0;                                // no emission of radicals; the word holds class and level
  end
  for (genvar s = 0; s < 8; s++) begin : g_keep
    logic [17:0] mem [8];
    always_ff @(posedge clk) begin
      if (h_we && h_kind == 3'd4 && h_word == 3'(s)) mem[h_col[2:0]] <= h_data[17:0];
      kp1[s]  <= mem[em2[RP][7:5]];
      keep[s] <= kp1[s];
    end
  end

  // ---------------------------------------------------------------- levels
  logic  [NZ:0][AW+2:0] tz;
  logic  [NZ:0][22:0]   w;
  logic  [NZ:0][17:0]   up;
  cell_t [NZ:0]         y, c;
  logic  [NZ-1:0][25:0] r_lev;
  logic  [2:0]          rw1, rw2, rw3;
  assign tz[0] = tl;
  assign w[0]  = '0;
  assign up[0] = '0;
  assign y[0]  = '0;
  assign c[NZ] = '0;
  for (genvar k = 0; k < NZ; k++) begin : g_lev
    aq_level #(.LX(LX), .LY(LY), .NZ(NZ), .NITER(NITER), .K(k)) u_l (
      .clk, .rst, .h_we, .h_kind, .h_col, .h_lev, .h_word, .h_data, .r_word(rw3), .r_data(r_lev[k]),
      .run, .slot, .wp, .rp, .a_c(tag.col), .a_u(tu.col), .a_v(tv.col), .keep, .emis(em_d), .elev,
      .tag(tz[k]), .tag_o(tz[k+1]), .w_i(w[k]), .up_i(up[k]), .y_i(y[k]), .w_o(w[k+1]), .up_o(up[k+1]), .y_o(y[k+1]),
      .c_i(c[k+1]), .c_o(c[k]), .done(lv_done[k]), .over(lv_over[k]));
  end

  // ---------------------------------------------------------------- reads: request, address, memory (2), species, level, output
  logic [5:0] rv;
  logic [4:0] rl1, rl2, rl3, rl4;
  logic [4:0] rk;                                 // a concentration is read
  logic [25:0] lev5, rd_mux;
  always_ff @(posedge clk) begin
    rv  <= {rv[4:0], take && !cfg_we};
    rk  <= {rk[3:0], h_kind == 3'd0};
    rw1 <= h_word;
    rw2 <= rw1;
    rw3 <= rw2;
    rl1 <= h_lev;
    rl2 <= rl1;
    rl3 <= rl2;
    rl4 <= rl3;
    rd_valid <= rv[5];
    rd_data  <= rd_mux;
    if (rst) begin
      rv       <= '0;
      rd_valid <= 1'b0;
    end
  end
  always_ff @(posedge clk) lev5 <= rl4 < 5'(NZ) || NZ == 32 ? r_lev[rl4] : '0;
  assign rd_mux = rk[4] ? lev5 : {9'b0, sticky, count};
endmodule
