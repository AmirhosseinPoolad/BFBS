// ECG QRS (heartbeat) detector after Pan & Tompkins (IEEE TBME 1985), integer form for a 200 Hz
// 12-bit ECG, one sample per clock (the design is clocked at the sample rate; no enables in the
// filter delay lines). Datapath:
//   low-pass  lp(n) = 2lp(n-1) - lp(n-2) + x(n) - 2x(n-6) + x(n-12)            a = lp >>> 3
//   high-pass hp(n) = 32 a(n-16) - S(n),  S(n) = sum of a(n-31..n)               h = hp >>> 5
//   derivative d(n) = 2h(n) + h(n-1) - h(n-3) - 2h(n-4)                          e = d >>> 3
//   squaring  q(n) = (e*e) >> 8;   moving-window integrator m(n) = (sum of q over 30) >> 5
// Decision logic on m: local-maximum peaks; 2 s learning phase (SPKI = max/2, NPKI = max/8);
// a peak above THR1 = NPKI + (SPKI-NPKI)/4 outside the 200 ms refractory period is a QRS
// (SPKI += (pk-SPKI)/8), otherwise a noise peak (NPKI += (pk-NPKI)/8); RR intervals averaged
// over the last 8 beats; search-back: when no QRS for 1.66 x RR average, the largest noise
// peak since the last QRS is taken as a QRS if above THR2 = THR1/2 (SPKI += (pk-SPKI)/4).
// rst must be held for >= 64 clocks with x = 0 (flushes the delay lines).
// Reported qrs_time is the input sample index of the m(n) peak.
module qrs_detect (
    input  wire               clk,
    input  wire               rst,
    input  wire signed [11:0] x,
    output reg                qrs_valid,
    output reg  [31:0]        qrs_time,
    output reg  [15:0]        qrs_rr,
    output reg  [23:0]        qrs_amp,
    output reg                qrs_sb,
    output reg  [23:0]        thr1_out
);
    // ---- stage 1: low-pass (x line of 12)
    reg [12*12-1:0] xl;                                   // xl[k-1] = x(n-k)
    always @(posedge clk) xl <= {xl[11*12-1:0], x};
    wire signed [11:0] x6 = xl[5*12 +: 12], x12 = xl[11*12 +: 12];
    reg signed [19:0] lp1, lp2;
    wire signed [19:0] lp_c = 2 * lp1 - lp2 + x - 2 * x6 + x12;
    always @(posedge clk) begin
        if (rst) begin lp1 <= 0; lp2 <= 0; end
        else begin lp1 <= lp_c; lp2 <= lp1; end
    end

    // ---- stage 2: high-pass (a line of 32)
    wire signed [16:0] a = lp1 >>> 3;
    reg [32*17-1:0] al;                                   // al[j] = a(u-1-j)
    always @(posedge clk) al <= {al[31*17-1:0], a};
    reg signed [22:0] s;
    wire signed [22:0] s_c = s + a - $signed(al[31*17 +: 17]);
    wire signed [23:0] hp = 32 * $signed(al[15*17 +: 17]) - s_c;
    reg signed [18:0] h1;
    always @(posedge clk) begin
        if (rst) begin s <= 0; h1 <= 0; end
        else begin s <= s_c; h1 <= hp >>> 5; end
    end

    // ---- stage 3: derivative (h line of 4)
    reg [4*19-1:0] hl;
    always @(posedge clk) hl <= {hl[3*19-1:0], h1};
    wire signed [21:0] d = 2 * h1 + $signed(hl[0 +: 19]) - $signed(hl[2*19 +: 19]) - 2 * $signed(hl[3*19 +: 19]);
    reg signed [18:0] e1;
    always @(posedge clk) e1 <= rst ? 19'sd0 : d >>> 3;

    // ---- stage 4: squaring
    wire [37:0] sq = e1 * e1;
    reg  [29:0] q1;
    always @(posedge clk) q1 <= rst ? 30'd0 : sq[37:8];

    // ---- stage 5: moving-window integrator (q line of 30)
    reg [30*30-1:0] ql;
    always @(posedge clk) ql <= {ql[29*30-1:0], q1};
    reg [34:0] ms;
    wire [34:0] ms_c = ms + q1 - ql[29*30 +: 30];
    reg [23:0] m0, m1, m2;
    wire [29:0] msh = ms_c[34:5];
    always @(posedge clk) begin
        if (rst) begin ms <= 0; m0 <= 0; m1 <= 0; m2 <= 0; end
        else begin
            ms <= ms_c;
            m0 <= (msh > 30'hFFFFFF) ? 24'hFFFFFF : msh[23:0];   // m(T), T = n - 5
            m1 <= m0; m2 <= m1;
        end
    end

    // ---- decision logic (time T = sample index of m0)
    reg signed [31:0] T;
    reg signed [24:0] spki, npki;
    reg [23:0] lmax;
    reg [31:0] last_qrs; reg have_qrs;
    reg [8*16-1:0] rr; reg [18:0] rr_sum; reg [3:0] nrr;
    reg [23:0] sb_pk; reg [31:0] sb_t; reg sb_valid;

    wire signed [24:0] thr1 = npki + ((spki - npki) >>> 2);
    wire signed [24:0] thr2 = thr1 >>> 1;
    wire [15:0] rr_avg = rr_sum[18:3];
    wire [17:0] rr_lim = rr_avg + (rr_avg >> 1) + (rr_avg >> 3) + (rr_avg >> 5);
    wire [31:0] p = T - 1;                                // candidate peak sample
    wire learning = T < 400;
    wire cand = !learning && m1 > m2 && m1 >= m0;
    wire refr = have_qrs && (p - last_qrs) < 40;
    wire is_qrs = cand && !refr && $signed({1'b0, m1}) > thr1;
    wire sb_fire = !learning && nrr == 8 && (T - last_qrs) > rr_lim && sb_valid && $signed({1'b0, sb_pk}) > thr2;
    wire is_noise = cand && !refr;
    wire do_qrs = is_qrs || sb_fire;
    wire [31:0] qt = is_qrs ? p : sb_t;
    wire [23:0] qa = is_qrs ? m1 : sb_pk;
    wire [31:0] rr_new = qt - last_qrs;
    wire [15:0] rr_c = (rr_new > 32'hFFFF) ? 16'hFFFF : rr_new[15:0];

    always @(posedge clk) begin
        qrs_valid <= 1'b0;
        thr1_out  <= thr1[23:0];
        if (rst) begin
            T <= -32'sd5; lmax <= 0; spki <= 0; npki <= 0; have_qrs <= 1'b0; last_qrs <= 0;
            rr_sum <= 0; nrr <= 0; sb_valid <= 1'b0; sb_pk <= 0; sb_t <= 0;
        end else begin
            T <= T + 1;
            if (T >= 0 && learning) begin
                if (m0 > lmax) lmax <= m0;
                if (T == 399) begin
                    spki <= $signed({1'b0, (m0 > lmax ? m0 : lmax)}) >>> 1;
                    npki <= $signed({1'b0, (m0 > lmax ? m0 : lmax)}) >>> 3;
                end
            end
            if (do_qrs) begin
                spki <= is_qrs ? spki - (spki >>> 3) + ($signed({1'b0, qa}) >>> 3)
                               : spki - (spki >>> 2) + ($signed({1'b0, qa}) >>> 2);
                if (have_qrs) begin
                    rr     <= {rr[7*16-1:0], rr_c};
                    rr_sum <= rr_sum + rr_c - (nrr == 8 ? rr[7*16 +: 16] : 16'd0);
                    if (nrr != 8) nrr <= nrr + 1'b1;
                end
                last_qrs <= qt; have_qrs <= 1'b1; sb_valid <= 1'b0;
                qrs_valid <= 1'b1; qrs_time <= qt; qrs_rr <= have_qrs ? rr_c : 16'd0;
                qrs_amp <= qa; qrs_sb <= !is_qrs;
            end else if (is_noise) begin
                npki <= npki - (npki >>> 3) + ($signed({1'b0, m1}) >>> 3);
                if (!sb_valid || m1 > sb_pk) begin sb_valid <= 1'b1; sb_pk <= m1; sb_t <= p; end
            end
        end
    end
endmodule
