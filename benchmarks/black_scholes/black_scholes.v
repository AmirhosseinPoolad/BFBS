// black_scholes: scenario risk engine for a European option book (finance).
//
// The option book (S, K, T, sigma, call/put, quantity) is stored in on-chip RAM and streamed,
// one option per clock, to NS scenario engines in parallel (broadcast). Each engine applies its
// scenario (relative spot shift, additive volatility and rate shifts) and prices the option
// with the closed-form Black-Scholes formula in a fully pipelined fixed-point datapath:
//   d1 = (ln S - ln K + (r + sigma^2/2) T) / (sigma sqrt T),  d2 = d1 - sigma sqrt T
//   call = S N(d1) - K e^{-rT} N(d2),   put = call - S + K e^{-rT}
// ln, sqrt, 2^x and the normal CDF N(x) use leading-one normalization and 1024-segment
// piecewise-linear BRAM tables with interpolation multipliers; d1 uses a 32-step restoring
// divider pipelined over 4 stages. Each engine accumulates sum(quantity * price) (64 bit).
// Formats: S, K, prices Q16.16; T Q8.24 years; sigma, r Q4.28; spot shift Q0.16 (signed);
// internal ln/d Q8.24; N(x) Q1.31; discount Q2.30.
// Host: book_we/book_addr/book_word (0 S, 1 K, 2 T, 3 sigma, 4 {call/put, qty[15:0]} commits)
//       sc_we/sc_idx/sc_sel (0 spot shift, 1 vol shift, 2 rate) /sc_data
//       nopt; start -> busy; rd_idx -> rd_data (scenario value, 64 bit) two clocks later.

module bs_rom #(parameter W = 56, KIND = 0) (
    input              clk,
    input      [9:0]   a,
    output reg [W-1:0] q
);
    reg [W-1:0] rom [0:1023];
    initial begin
        if (KIND == 0) begin
`include "ln_rom.vh"
        end else if (KIND == 1) begin
`include "sqrt_rom.vh"
        end else if (KIND == 2) begin
`include "exp2_rom.vh"
        end else begin
`include "cdf_rom.vh"
        end
    end
    always @(posedge clk) q <= rom[a];
endmodule

module bs_engine (
    input              clk,
    input              clr,
    input              iv,
    input      [31:0]  s_in, k_in, t_in, sg_in,
    input              put_in,
    input      [15:0]  qty_in,
    input      [15:0]  dspot,         // Q0.16 signed
    input      [31:0]  dvol,          // Q4.28 signed
    input      [31:0]  rate,          // Q4.28 signed (>= 0 expected)
    output reg [63:0]  acc
);
    // pipeline valid and side-band shift register (put flag, quantity)
    localparam NST = 16;
    reg [NST-1:0] v;
    reg [17*NST-1:0] sb;
    always @(posedge clk) begin
        v  <= {v[NST-2:0], iv};
        sb <= {sb[17*(NST-1)-1:0], put_in, qty_in};
    end

    function [5:0] msb(input [31:0] x);
        integer i;
        begin msb = 0; for (i = 0; i < 32; i = i + 1) if (x[i]) msb = i; end
    endfunction

    // ---- 1: scenario ----
    reg [31:0] s1, k1, t1, sg1;
    wire signed [17:0] fac = 18'sd65536 + $signed(dspot);           // 1 + spot shift, Q2.16
    wire signed [50:0] sp = $signed({1'b0, s_in}) * fac;
    wire signed [32:0] sgs = $signed({1'b0, sg_in}) + $signed(dvol);
    always @(posedge clk) begin
        s1 <= sp[47:16]; k1 <= k_in; t1 <= t_in;
        sg1 <= sgs[32] ? 32'd1 : sgs[31:0];
    end

    // ---- 2: normalize S, K, T; sigma^2; r*T ----
    wire [5:0]  ps = msb(s1), pk = msb(k1), pt = msb(t1);
    wire [31:0] ms = s1 << (6'd31 - ps), mk = k1 << (6'd31 - pk), mt = t1 << (6'd31 - pt);
    wire signed [7:0] et = $signed({2'b00, pt}) - 8'sd24;          // T = mt/2^31 * 2^et
    wire        odd = et[0];
    wire signed [7:0] eh = (et - $signed({7'd0, odd})) >>> 1;        // E'/2
    wire [63:0] sg2 = sg1 * sg1;                                    // Q8.56
    wire signed [63:0] rt = $signed(rate) * $signed({1'b0, t1});    // Q12.52
    reg  [5:0]  ps2, pk2;
    reg  [20:0] frs2, frk2;
    reg  [21:0] frt2;
    reg  signed [7:0] eh2;
    reg  [31:0] t2, sg2r, s2, k2;
    reg  signed [31:0] rh2, rt2;
    wire [9:0]  as = ms[30:21], ak = mk[30:21], at = {odd, mt[30:22]};
    always @(posedge clk) begin
        ps2 <= ps; pk2 <= pk; frs2 <= ms[20:0]; frk2 <= mk[20:0]; frt2 <= mt[21:0]; eh2 <= eh;
        t2 <= t1; sg2r <= sg1; s2 <= s1; k2 <= k1;
        rh2 <= ($signed(rate) >>> 4) + $signed({1'b0, sg2[63:33]});    // r + sigma^2/2, Q8.24
        rt2 <= rt >>> 28;                                               // r*T, Q8.24
    end
    wire [39:0] qls, qlk;
    wire [55:0] qsq;
    bs_rom #(.W(40), .KIND(0)) u_lns(.clk(clk), .a(as), .q(qls));
    bs_rom #(.W(40), .KIND(0)) u_lnk(.clk(clk), .a(ak), .q(qlk));
    bs_rom #(.W(56), .KIND(1)) u_sq (.clk(clk), .a(at), .q(qsq));

    // ---- 3: interpolate ln S, ln K, sqrt T; (r + s^2/2) T; exp argument ----
    localparam signed [31:0] LN2 = 32'sd11629080;                  // ln 2, Q8.24
    localparam [31:0] LOG2E = 32'd1549082005;                       // log2 e, Q2.30
    wire [36:0] ils = qls[15:0] * frs2, ilk = qlk[15:0] * frk2;
    wire [45:0] isq = qsq[23:0] * frt2;
    wire signed [31:0] lns = $signed({8'd0, qls[39:16]}) + $signed({16'd0, ils[36:21]}) + ($signed({2'b00, ps2}) - 32'sd16) * LN2;
    wire signed [31:0] lnk = $signed({8'd0, qlk[39:16]}) + $signed({16'd0, ilk[36:21]}) + ($signed({2'b00, pk2}) - 32'sd16) * LN2;
    wire [31:0] sqm = qsq[55:24] + isq[45:22];                      // sqrt(m'), Q2.30
    wire [5:0]  shr = 6'd6 - eh2[5:0];                              // Q2.30 -> Q8.24 with 2^(E'/2)
    wire signed [63:0] rht = rh2 * $signed({1'b0, t2});             // Q16.48
    wire signed [63:0] ye  = rt2 * $signed({1'b0, LOG2E});           // Q10.54
    reg signed [31:0] num3, y3;
    reg [31:0] sqt3, sg3, s3, k3;
    always @(posedge clk) begin
        num3 <= lns - lnk + (rht >>> 24);
        sqt3 <= sqm >> shr;
        y3   <= -(ye >>> 30);                                       // -rT log2 e, Q8.24
        sg3 <= sg2r; s3 <= s2; k3 <= k2;
    end

    // ---- 4: vs = sigma sqrt T; 2^y table ----
    wire [63:0] vsp = sg3 * sqt3;                                   // Q12.52
    wire signed [7:0] yn = y3[31:24];                               // floor
    reg  [31:0] vs4, s4, k4;
    reg  signed [31:0] num4;
    reg  signed [7:0] yn4;
    reg  [13:0] yf4;
    always @(posedge clk) begin
        vs4 <= (vsp[59:28] == 0) ? 32'd1 : vsp[59:28];
        num4 <= num3; yn4 <= yn; yf4 <= y3[13:0]; s4 <= s3; k4 <= k3;
    end
    wire [55:0] qex;
    bs_rom #(.W(56), .KIND(2)) u_ex(.clk(clk), .a(y3[23:14]), .q(qex));

    // ---- 5..8: d1 = num / vs (signed Q8.24), restoring division in 4 stages of 8 bits;
    //            discount = 2^y alongside ----
    wire [37:0] iex = qex[23:0] * yf4;
    wire [31:0] e2  = qex[55:24] + iex[37:14];                      // 2^frac, Q2.30
    wire [31:0] disc = (yn4 > 0) ? 32'hffffffff : (e2 >> (-yn4));
    wire [31:0] an  = num4[31] ? -num4 : num4;
    wire        ovf = (an[31:7] >= vs4);                            // |d1| >= 128
    (* mem2reg *) reg  [55:0] dv [0:4];
    (* mem2reg *) reg  [32:0] rr [0:4];
    (* mem2reg *) reg  [31:0] qq [0:4];
    (* mem2reg *) reg  [31:0] dvs [0:4];
    (* mem2reg *) reg  [31:0] dsc [0:4];
    (* mem2reg *) reg  [31:0] ss [0:4];
    (* mem2reg *) reg  [31:0] kk [0:4];
    reg  [4:0]  sgn, ov;
    integer st, i;
    reg [32:0] rt_, rn_;
    reg [31:0] qt_;
    always @(posedge clk) begin
        // stage 0 load
        dv[0] <= {an, 24'd0}; rr[0] <= {9'd0, an[31:8]}; qq[0] <= 0; dvs[0] <= vs4;
        sgn[0] <= num4[31]; ov[0] <= ovf; dsc[0] <= disc; ss[0] <= s4; kk[0] <= k4;
        for (st = 1; st <= 4; st = st + 1) begin
            rn_ = rr[st-1]; qt_ = qq[st-1];
            for (i = 0; i < 8; i = i + 1) begin
                rt_ = {rn_[31:0], dv[st-1][31 - 8*(st-1) - i]};
                if (rt_ >= {1'b0, dvs[st-1]}) begin rn_ = rt_ - {1'b0, dvs[st-1]}; qt_[31 - 8*(st-1) - i] = 1'b1; end
                else rn_ = rt_;
            end
            rr[st] <= rn_; qq[st] <= qt_; dv[st] <= dv[st-1]; dvs[st] <= dvs[st-1];
            sgn[st] <= sgn[st-1]; ov[st] <= ov[st-1]; dsc[st] <= dsc[st-1]; ss[st] <= ss[st-1]; kk[st] <= kk[st-1];
        end
    end

    // ---- 9: d1, d2 -> CDF tables; K e^{-rT} ----
    wire [31:0] qd = (ov[4] || qq[4][31]) ? 32'h7fffffff : qq[4];
    wire signed [31:0] d1 = sgn[4] ? -$signed(qd) : $signed(qd);
    wire signed [32:0] d2w = d1 - $signed({1'b0, dvs[4]});
    wire signed [31:0] d2 = (d2w < -33'sd2147483647) ? -32'sd2147483647 : d2w[31:0];
    wire [31:0] a1 = d1[31] ? -d1 : d1, a2 = d2[31] ? -d2 : d2;
    wire [63:0] kdp = kk[4] * dsc[4];                               // Q18.46
    reg  [16:0] f19, f29;
    reg         n19, n29, b19, b29;
    reg  [31:0] kd9, s9;
    always @(posedge clk) begin
        f19 <= a1[16:0]; f29 <= a2[16:0]; n19 <= d1[31]; n29 <= d2[31];
        b19 <= a1[31:27] != 0; b29 <= a2[31:27] != 0;
        kd9 <= kdp[61:30]; s9 <= ss[4];
    end
    wire [55:0] qc1, qc2;
    bs_rom #(.W(56), .KIND(3)) u_c1(.clk(clk), .a(a1[26:17]), .q(qc1));
    bs_rom #(.W(56), .KIND(3)) u_c2(.clk(clk), .a(a2[26:17]), .q(qc2));

    // ---- 10: N(d1), N(d2) ----
    wire [40:0] ic1 = qc1[23:0] * f19, ic2 = qc2[23:0] * f29;
    wire [31:0] p1 = b19 ? 32'h80000000 : qc1[55:24] + ic1[40:17];
    wire [31:0] p2 = b29 ? 32'h80000000 : qc2[55:24] + ic2[40:17];
    reg  [31:0] nd1, nd2, kd10, s10;
    always @(posedge clk) begin
        nd1 <= n19 ? 32'h80000000 - p1 : p1;
        nd2 <= n29 ? 32'h80000000 - p2 : p2;
        kd10 <= kd9; s10 <= s9;
    end

    // ---- 11: prices ----
    wire [63:0] sn = s10 * nd1, kn = kd10 * nd2;                    // Q17.47
    wire signed [33:0] cw = $signed({1'b0, sn[63:31]}) - $signed({1'b0, kn[63:31]});
    wire signed [33:0] call = (cw < 0) ? 34'sd0 : cw;
    reg  signed [33:0] c11, p11;
    always @(posedge clk) begin
        c11 <= call;
        p11 <= call - $signed({2'b00, s10}) + $signed({2'b00, kd10});
    end

    // ---- 12: accumulate quantity * price ----
    wire        pt12 = sb[17*11 + 16];
    wire [15:0] qt12 = sb[17*11 +: 16];
    wire signed [49:0] pq = $signed(qt12) * (pt12 ? (p11 < 0 ? 34'sd0 : p11) : c11);
    always @(posedge clk) begin
        if (clr) acc <= 64'd0;
        else if (v[11]) acc <= acc + {{14{pq[49]}}, pq};
    end
endmodule

module black_scholes #(
    parameter NS  = 368,              // scenarios (engines)
    parameter SW  = 9,
    parameter BAW = 12                // book address width (4096 options)
) (
    input              clk,
    input              rst,
    input              book_we,
    input      [BAW-1:0] book_addr,
    input      [2:0]   book_word,
    input      [31:0]  book_data,
    input              sc_we,
    input      [SW-1:0] sc_idx,
    input      [1:0]   sc_sel,
    input      [31:0]  sc_data,
    input      [BAW:0] nopt,
    input              start,
    output             busy,
    input      [SW-1:0] rd_idx,
    output reg [63:0]  rd_data
);
    // registered host bus
    reg            bwe, swe;
    reg [BAW-1:0]  ba;
    reg [2:0]      bw;
    reg [SW-1:0]   si;
    reg [1:0]      ss;
    reg [31:0]     bd, sd;
    always @(posedge clk) begin
        bwe <= book_we && !rst; swe <= sc_we && !rst; ba <= book_addr; bw <= book_word;
        si <= sc_idx; ss <= sc_sel; bd <= book_data; sd <= sc_data;
    end

    // option book: {put, qty, sigma, T, K, S}
    reg [127:0] stage;
    reg [144:0] book [0:(1<<BAW)-1];
    reg [144:0] bq;
    reg [BAW:0] oc;
    always @(posedge clk) begin
        if (bwe) case (bw)
            3'd0: stage[31:0] <= bd; 3'd1: stage[63:32] <= bd; 3'd2: stage[95:64] <= bd; 3'd3: stage[127:96] <= bd;
            default: book[ba] <= {bd[16:0], stage};
        endcase
        bq <= book[oc[BAW-1:0]];
    end

    reg run, rv, clr;
    reg [4:0] drain;
    always @(posedge clk) begin
        if (rst) begin run <= 1'b0; rv <= 1'b0; clr <= 1'b0; end
        else begin
            clr <= start && !busy;
            rv  <= run && oc < nopt;
            if (clr) begin run <= 1'b1; oc <= 0; drain <= 5'd20; end
            else if (run) begin
                if (oc < nopt) oc <= oc + 1'b1;
                else if (drain != 0) drain <= drain - 1'b1;
                else run <= 1'b0;
            end
        end
    end
    assign busy = run || clr;

    wire [64*NS-1:0] acc;
    genvar e;
    generate for (e = 0; e < NS; e = e + 1) begin : g_e
        reg [15:0] dsp;
        reg [31:0] dvl, rte;
        always @(posedge clk) if (swe && si == e) case (ss)
            2'd0: dsp <= sd[15:0]; 2'd1: dvl <= sd; default: rte <= sd;
        endcase
        bs_engine u_e(.clk(clk), .clr(clr), .iv(rv), .s_in(bq[31:0]), .k_in(bq[63:32]), .t_in(bq[95:64]),
            .sg_in(bq[127:96]), .put_in(bq[144]), .qty_in(bq[143:128]), .dspot(dsp), .dvol(dvl), .rate(rte),
            .acc(acc[64*e +: 64]));
    end endgenerate

    reg [63:0] sel;
    integer k;
    always @(posedge clk) begin
        sel <= 64'd0;
        for (k = 0; k < NS; k = k + 1) if (rd_idx == k) sel <= acc[64*k +: 64];
        rd_data <= sel;
    end
endmodule
