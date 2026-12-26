// qpsk_rx: QPSK receiver with matched filter, Gardner symbol timing recovery and Costas carrier recovery.
//
// Input: complex baseband samples, 12 bits signed per rail, nominally 4 per symbol, root raised cosine pulses with roll-off 0.35.
// The loops can follow a sample clock that is off by 1.5 % and a carrier that is off by 1/32 turn per symbol (see "Loops").
//
// Datapath
//   matched filter  x = sum over k < 32 of TAPS[k] s[n-k] / 2^14; root raised cosine over 8 symbols, symmetrical, largest tap 31000.
//                   A pulse of the transmitter with peak A gives a symbol of about 6.6 A.
//   interpolator    piecewise parabolic (Farrow structure, alpha = 1/2) between the two middle ones of the last four x, position mu
//                   in 1/4096 sample. Interpolants come every 2 samples plus corrections; every second one is a symbol, the
//                   others lie halfway between two symbols.
//   timing error    et = (mid * (before - now)) / 2^16, summed over both rails (Gardner): before and now are successive symbols, mid the
//                   interpolant between them. Positive if the interpolants are early. A rotation of the constellation does not matter.
//   rotation        (I + iQ) = y exp(-2 pi i theta) for the symbols, theta quantized to 1/1024 turn
//   carrier error   ec = sgn(I) Q - sgn(Q) I  (sgn(0) = 1)
//   No word on this way can overflow: with every sample at full scale and the worst signs |x| is at most 21450, an interpolant
//   22453, a rotated symbol 31753 and et about 15100. Only the two integrators and the correction of the timing are limited.
//
// Loops. Both are proportional-integral with shifts as gains, set by register 0:
//   timing    D = D + 2^TKI et (LSB 2^-28 sample, limited to 24 bits = 1/32 sample), and the distance from a symbol to the next interpolant
//             is 2 + D + 2^(TKP+1) et (LSB 2^-20 sample; this last term limited to +-1/2 sample). From a midpoint it is 2 + D.
//             et is the one of the symbol before.
//   carrier   theta = theta + F + 2^(CKP+2) ec (LSB 2^-28 turn), then F = F + 2^CKI ec (LSB 2^-36 turn, limited to 32 bits = 1/32 turn)
//   The errors grow with the amplitude (et with its square). The reset values suit symbols of about +-6600 per rail, that is pulses
//   with a peak of 1000 per rail: damping 0.8, noise bandwidth 0.4 % (timing) and 0.7 % (carrier) of the symbol rate. With them the loops
//   pull in from a clock offset of 0.3 % and a carrier offset of 0.004 turn per symbol. For more, raise the timing gains (TKI = 7,
//   TKP = 6 pull in from 1.4 %) and write an estimate of the carrier offset to F.
//   A QPSK carrier loop can lock in four positions. m_quad depends on the position, m_diff does not.
//
// Interface
//   s_*     valid / ready. A sample takes 8 clocks: s_ready is low for 7 clocks after each one. The results do not depend on gaps.
//   m_*     one clock of m_valid per symbol, no ready. m_i, m_q: rotated symbol. m_quad: its quadrant, 0 for I, Q >= 0, then
//           counting counterclockwise. m_diff: m_quad minus the one of the symbol before, modulo 4 (0 before the first symbol).
//   lock    the constellation stands still: the mean of 4 ||I| - |Q|| is smaller than that of |I| + |Q|. The difference is summed between
//           0 and 2^20; lock goes on at 3/4 and off below 1/4 of it. Valid with m_valid, this symbol included.
//   freq    F / 2^16, that is 2^-20 turn per symbol.      period   D / 2^8, 2^-20 sample per half symbol.
//   cfg_*   always taken. Register 0: {CKI[3:0], CKP[2:0], TKI[3:0], TKP[2:0]}, 14 bits, after reset 7, 4, 4, 4.
//           Register 1: writes F (as freq reads it); wins over an update of the loop in the same clock.
//           Counted from the clock in which the sample that completes a symbol is taken, the timing loop is updated in clock 12 and the
//           carrier loop in clock 22. New gains act on an update that comes at least 4 (TKI), 3 (TKP), 2 (CKI, CKP) clocks after the write.
//   rst     synchronous, one clock is enough. Everything starts from zero, the samples in the filters too. s_ready can be high in a
//           reset clock, but a sample or a register write offered in it is lost.
//   m_valid is high 23 clocks after the clock in which the sample that completes the symbol is taken.
module qpsk_rx (
    input  logic               clk,
    input  logic               rst,

    input  logic               cfg_valid,
    input  logic               cfg_addr,
    input  logic [15:0]        cfg_data,

    input  logic               s_valid,
    output logic               s_ready,
    input  logic signed [11:0] s_i, s_q,

    output logic               m_valid,
    output logic signed [15:0] m_i, m_q,
    output logic [1:0]         m_quad, m_diff,
    output logic               lock,
    output logic signed [15:0] freq, period
);
    `include "qpsk_rom.vh"

    logic [3:0] cki, tki;
    logic [2:0] ckp, tkp;
    always_ff @(posedge clk)
        if (rst) {cki, ckp, tki, tkp} <= {4'd7, 3'd4, 4'd4, 3'd4};
        else if (cfg_valid && !cfg_addr) {cki, ckp, tki, tkp} <= cfg_data[13:0];

    // ---------------------------------------------------------------- matched filter: taps 2k and 2k+1 with their mirror images in clock k
    logic [31:0][11:0]  di, dq;
    logic [2:0]         k;
    logic               run, take, v1, v2, v3, l1, l2, l3, hv;
    logic signed [12:0] ai0, ai1, aq0, aq1;
    logic signed [15:0] c0, c1;
    logic signed [27:0] pi0, pi1, pq0, pq1;       // at most 4096 * 31000
    logic signed [29:0] acc_i, acc_q;             // at most 3.52e8
    logic [3:0][15:0]   xi, xq;                   // filter output, 3 = newest
    assign take    = s_valid && s_ready;
    assign s_ready = !run || k == 3'd7;
    function automatic logic signed [12:0] pair(input logic [31:0][11:0] d, input logic [3:0] n);
        pair = 13'($signed(d[{1'b0, n}])) + 13'($signed(d[{1'b1, ~n}]));
    endfunction
    always_ff @(posedge clk) begin
        ai0 <= pair(di, {k, 1'b0}); ai1 <= pair(di, {k, 1'b1});
        aq0 <= pair(dq, {k, 1'b0}); aq1 <= pair(dq, {k, 1'b1});
        c0  <= TAPS[{k, 1'b0} * 16 +: 16];
        c1  <= TAPS[{k, 1'b1} * 16 +: 16];
        pi0 <= ai0 * c0; pi1 <= ai1 * c1;
        pq0 <= aq0 * c0; pq1 <= aq1 * c1;
        if (rst) begin
            run <= 1'b0; k <= '0; di <= '0; dq <= '0; xi <= '0; xq <= '0; acc_i <= '0; acc_q <= '0;
            {v1, v2, v3, l1, l2, l3, hv} <= '0;
        end else begin
            k <= run ? k + 1'b1 : '0;
            if (take) begin
                run <= 1'b1; di <= {di[30:0], s_i}; dq <= {dq[30:0], s_q};
            end else if (k == 3'd7) run <= 1'b0;
            v1 <= run; l1 <= run && k == 3'd7;
            v2 <= v1;  l2 <= l1;
            l3 <= l2;  v3 <= v2;
            if (v2) begin
                acc_i <= (v3 && !l3 ? acc_i : 30'sd0) + 30'(pi0) + 30'(pi1);
                acc_q <= (v3 && !l3 ? acc_q : 30'sd0) + 30'(pq0) + 30'(pq1);
            end
            hv <= l3;
            if (l3) begin
                xi <= {16'((acc_i + 30'sd8192) >>> 14), xi[3:1]};
                xq <= {16'((acc_q + 30'sd8192) >>> 14), xq[3:1]};
            end
        end
    end

    // ---------------------------------------------------------------- time of the next interpolant and timing loop
    logic               strobe, half, v_a, v_b, v_c, v_d, v_y, sym;
    logic [1:0]         cnt;                      // samples to wait
    logic [19:0]        tau;                      // fraction of a sample
    logic [21:0]        tnext;
    logic signed [23:0] tint, tint_n;
    logic signed [14:0] et;
    logic signed [30:0] tshift, tsum;
    logic signed [22:0] tp_w;
    logic signed [19:0] tprop;
    assign strobe = hv && cnt == 2'd0;
    always_ff @(posedge clk) begin                // et is there 16 clocks before the next symbol: three steps
        tshift <= 31'(et) <<< tki;
        tsum   <= 31'(tint) + tshift;
        tint_n <= tsum > 31'sd8388607 ? 24'sh7fffff : tsum < -31'sd8388608 ? 24'sh800000 : tsum[23:0];
        tp_w   <= 23'(et) <<< (4'(tkp) + 4'd1);
        tprop  <= tp_w > 23'sd524287 ? 20'sh7ffff : tp_w < -23'sd524288 ? 20'sh80000 : tp_w[19:0];
    end
    assign tnext  = 22'(tau) + 22'h200000 + (half ? 22'(tint >>> 8) : 22'(tint_n >>> 8) + 22'(tprop));
    assign period = tint[23:8];
    always_ff @(posedge clk)
        if (rst) begin
            cnt <= '0; tau <= '0; tint <= '0; half <= 1'b0;
        end else if (hv) begin
            if (strobe) begin
                cnt  <= tnext[21:20] - 2'd1; tau <= tnext[19:0];
                half <= !half;
                if (!half) tint <= tint_n;
            end else cnt <= cnt - 2'd1;
        end

    // ---------------------------------------------------------------- interpolator: y = x1 + mu (w1 + mu w2) / 2; operands stay for 8 clocks
    // |w1| <= 28715 and |w2| <= 15826 because x is a filtered signal, so the sums may be taken modulo 2^16
    logic signed [12:0] mu;
    logic signed [14:0] w2i, w2q;
    logic signed [15:0] w1i, w1q, si, sq, w0i, w0q, yi, yq;
    logic signed [27:0] ri, rq;
    logic signed [28:0] ui, uq;
    function automatic logic signed [15:0] slope(input logic [3:0][15:0] x);          // 3 x2 - x3 - x1 - x0
        slope = x[2] + {x[2][14:0], 1'b0} - x[3] - x[1] - x[0];
    endfunction
    function automatic logic signed [14:0] bend(input logic [3:0][15:0] x);           // x3 - x2 - x1 + x0
        bend = 15'(x[3] - x[2] - x[1] + x[0]);
    endfunction
    always_ff @(posedge clk) begin
        if (strobe) begin
            mu  <= {1'b0, tau[19:8]}; sym <= !half;
            w2i <= bend(xi); w1i <= slope(xi); w0i <= xi[1];
            w2q <= bend(xq); w1q <= slope(xq); w0q <= xq[1];
        end
        ri <= w2i * mu;
        rq <= w2q * mu;
        si <= w1i + 16'((ri + 28'sd2048) >>> 12);
        sq <= w1q + 16'((rq + 28'sd2048) >>> 12);
        ui <= si * mu;
        uq <= sq * mu;
        yi <= w0i + 16'((ui + 29'sd4096) >>> 13);
        yq <= w0q + 16'((uq + 29'sd4096) >>> 13);
        if (rst) {v_a, v_b, v_c, v_d, v_y} <= '0;
        else     {v_a, v_b, v_c, v_d, v_y} <= {strobe, v_a, v_b, v_c, v_d};
    end

    // ---------------------------------------------------------------- timing error; et is ready long before the next symbol uses it
    logic signed [15:0] bi, bq, mi, mq;           // symbol before, midpoint
    logic signed [16:0] ei, eq;
    logic signed [32:0] gi, gq;
    logic               g1, g2, g3;
    always_ff @(posedge clk) begin
        if (v_y && sym) begin
            ei <= 17'(bi) - 17'(yi);
            eq <= 17'(bq) - 17'(yq);
        end
        gi <= ei * mi;
        gq <= eq * mq;
        if (rst) begin
            {g1, g2, g3} <= '0; et <= '0;
            bi <= '0; bq <= '0; mi <= '0; mq <= '0;
        end else begin
            {g1, g2, g3} <= {v_y && sym, g1, g2};
            if (g2) et <= 15'((34'(gi) + 34'(gq)) >>> 16);
            if (g3) begin bi <= yi; bq <= yq; end
            if (v_y && !sym) begin mi <= yi; mq <= yq; end
        end
    end

    // ---------------------------------------------------------------- rotation of the symbols
    logic [29:0]        wave [256];
    logic [29:0]        wv;
    logic [27:0]        theta;
    logic signed [15:0] co, sn;
    logic signed [31:0] ic, is, qc, qs;
    logic signed [15:0] zi, zq;
    initial for (int i = 0; i < 256; i++) wave[i] = WAVE[i * 30 +: 30];
    always_ff @(posedge clk) begin
        wv <= wave[theta[25:18]];
        case (theta[27:26])
            2'd0:    begin co <=  $signed({1'b0, wv[29:15]}); sn <=  $signed({1'b0, wv[14:0]}); end
            2'd1:    begin co <= -$signed({1'b0, wv[14:0]});  sn <=  $signed({1'b0, wv[29:15]}); end
            2'd2:    begin co <= -$signed({1'b0, wv[29:15]}); sn <= -$signed({1'b0, wv[14:0]}); end
            default: begin co <=  $signed({1'b0, wv[14:0]});  sn <= -$signed({1'b0, wv[29:15]}); end
        endcase
        ic <= yi * co; is <= yi * sn;
        qc <= yq * co; qs <= yq * sn;
        zi <= 16'((33'(ic) + 33'(qs) + 33'sd16384) >>> 15);
        zq <= 16'((33'(qc) - 33'(is) + 33'sd16384) >>> 15);
    end

    // ---------------------------------------------------------------- decision, carrier loop, lock
    logic signed [15:0] ec;
    logic [15:0]        abs_i, abs_q, dif, sum;
    logic signed [31:0] fint;
    logic signed [33:0] fshift, fsum;
    logic [27:0]        pstep;
    logic signed [21:0] lsum;
    logic [19:0]        lm, lm_n;
    logic [1:0]         quad, last;
    logic               first, c4, c5, c6;
    assign quad  = {zq[15], zq[15] ^ zi[15]};
    always_ff @(posedge clk) begin                // zi and zq belong to the symbol from c4 on; they move again after theta changes at c6
        ec    <= (zi[15] ? -zq : zq) - (zq[15] ? -zi : zi);
        abs_i <= zi[15] ? -zi : zi;
        abs_q <= zq[15] ? -zq : zq;
        sum   <= abs_i + abs_q;
        dif   <= abs_i > abs_q ? abs_i - abs_q : abs_q - abs_i;
        fshift <= 34'(ec) <<< cki;
        pstep  <= 28'(ec) <<< (4'(ckp) + 4'd2);
    end
    assign lsum  = 22'(lm) + 22'(sum) - 22'({dif, 2'b00});
    assign lm_n  = lsum < 0 ? '0 : lsum > 22'sd1048575 ? '1 : lsum[19:0];
    assign fsum  = 34'(fint) + fshift;
    assign freq  = fint[31:16];
    always_ff @(posedge clk)
        if (rst) begin
            {c4, c5, c6} <= '0; m_valid <= 1'b0; first <= 1'b1; lock <= 1'b0; lm <= '0; theta <= '0; fint <= '0;
        end else begin
            {c4, c5, c6} <= {g2, c4, c5};         // c4: zi, zq belong to the symbol, c5: ec, c6: sum, dif and the steps
            m_valid <= c6;
            if (c6) begin
                m_i <= zi; m_q <= zq;
                m_quad <= quad; m_diff <= first ? 2'd0 : quad - last;
                last <= quad; first <= 1'b0;
                lm   <= lm_n;
                lock <= lm_n >= 20'hc0000 || (lock && lm_n >= 20'h40000);
                fint <= fsum > 34'sd2147483647 ? 32'sh7fffffff : fsum < -34'sd2147483648 ? 32'sh80000000 : fsum[31:0];
                theta <= theta + 28'(fint >>> 8) + pstep;
            end
            if (cfg_valid && cfg_addr) fint <= {cfg_data, 16'd0};
        end
endmodule
