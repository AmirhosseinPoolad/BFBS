// nlms_aec: acoustic echo canceller for many channels, time-shared, normalised LMS (NLMS).
//
// For every channel the far-end samples x (what the loudspeaker plays) go through an adaptive FIR filter w of TAPS
// taps that imitates the echo path from loudspeaker to microphone. Its output y is subtracted from the microphone
// sample d, and what remains, e, is sent out and adapts the filter:
//     y(n) = sum over k of w_k(n) * x(n-k)         e(n) = d(n) - y(n)
//     w_k(n+1) = w_k(n) + mu * e(n) * x(n-k) / (2^17 + sum over k of x(n-k)^2)
// While the near end speaks the error is no measure of the filter, so a Geigel detector holds the adaptation.
//
// One pass over the taps handles one sample of one channel, P taps (a row) per clock. The pass reads w_k(n-1) and
// x(n-1-k), finishes the update of the previous sample with them, filters with the new weights, and writes back the
// weights and the samples moved on by one tap. The update is therefore not a delayed one, and every memory needs one
// read and one write port only.
//
// Interface (synchronous, active-high reset)
//   in_valid/in_ready  one sample pair of one channel, channels in any order:
//     in_chan          channel, below CHANNELS
//     in_far, in_mic   x and d, 16-bit signed
//     in_mu            step size of the update this sample causes, 0 .. 255/128, 7 fraction bits; 0: no adaptation
//     in_dt            double-talk detector: 0 off, else near-end speech is assumed when |d| exceeds the largest
//                      |x| of the last TAPS samples times 1 (in_dt = 1), 1/2 (2) or 1/4 (3)
//     in_restart       forget samples, weights and detector state of the channel before this sample. The first sample
//                      of a channel after reset always does that.
//   out_valid/out_ready  one result per sample pair, in input order; the outputs hold while out_ready is low:
//     out_chan, out_err (e), out_echo (y), both limited to 16 bits
//     out_held         the detector kept this sample from adapting: a detection now, or one among the last HANG
//                      samples of the channel. A sample with in_dt = 0 ends the hold.
//
// Timing, R = TAPS/P, L = log2(P):
//   samples of different channels    one every R clocks (128 with the defaults: 64 channels at 16 kHz need 131 MHz).
//                      At most four samples are between their start and the output, so this holds for 3*R >= L + 12.
//   samples of the same channel      one every R + L + 15 clocks
//   accepted to out_valid            R + L + 12 clocks when nothing is waiting
//
// Number formats: weights 27 bits with 25 fraction bits (-2 .. 2, limited); the sum y is exact, then rounded to 3
// fraction bits; e has 3 fraction bits and is limited to -32768 .. 32767. The sum of squares is exact. Its reciprocal
// comes from a table with 1024 entries (relative error below 0.05 %). mu * e / power is a 25-bit number with an
// exponent in steps of 8 bits; the update of a weight is rounded to nearest.
//
// Parameters: TAPS and P powers of two, P >= 2, TAPS/P >= 2, TAPS <= 2048; CHANNELS >= 2; HANG >= 1.

// memory with one write and one clocked read port; reading an address in the clock it is written gives the old word
module aec_ram #(parameter int D = 64, W = 16) (
    input  logic                 clk, we,
    input  logic [$clog2(D)-1:0] wa, ra,
    input  logic [W-1:0]         wd,
    output logic [W-1:0]         rd
);
    logic [W-1:0] mem [0:D-1];
    always_ff @(posedge clk) begin
        if (we) mem[wa] <= wd;
        rd <= mem[ra];
    end
endmodule

// ---------------------------------------------------------------------------------------------
// One of the P lanes: weight and sample memory, weight update, filter product.
// The number behind a name is the pipeline stage; the row is read in stage 0.
// ---------------------------------------------------------------------------------------------
module aec_lane #(parameter int D = 8192) (
    input  logic                 clk,
    input  logic [$clog2(D)-1:0] a0, a2, a6,        // address of the row
    input  logic                 v2, v6,
    input  logic                 zero1,             // the channel restarts: memories count as zero
    input  logic signed [24:0]   gm2,               // mu * e / power of the previous sample, mantissa
    input  logic [1:0]           gc3,               // its exponent: 2^(-8*gc3)
    input  logic signed [15:0]   nb1,               // previous content of the tap before this one
    output logic signed [15:0]   xo1,               // previous content of this tap
    output logic signed [15:0]   xn6,
    output logic signed [42:0]   y7
);
    logic [15:0]        xq;
    logic [26:0]        wq;
    logic signed [26:0] w2, w3, w4, w6;
    logic signed [15:0] xo2, xn2, xn3, xn4, xn5;
    logic signed [40:0] p3, d4;
    logic               h4;                         // the bit behind the binary point
    logic signed [42:0] s5;
    aec_ram #(.D(D), .W(16)) u_x (.clk, .we(v2), .wa(a2), .wd(xn2), .ra(a0), .rd(xq));
    aec_ram #(.D(D), .W(27)) u_w (.clk, .we(v6), .wa(a6), .wd(w6), .ra(a0), .rd(wq));
    assign xo1 = zero1 ? '0 : xq;
    always_ff @(posedge clk) begin
        w2 <= zero1 ? '0 : wq; xo2 <= xo1; xn2 <= nb1;
        p3 <= gm2 * xo2; w3 <= w2;
        case (gc3)
            2'd0:    begin d4 <= p3;        h4 <= 1'b0;   end
            2'd1:    begin d4 <= p3 >>> 8;  h4 <= p3[7];  end
            default: begin d4 <= p3 >>> 16; h4 <= p3[15]; end
        endcase
        w4 <= w3;
        s5 <= {{15{w4[26]}}, w4, 1'b1} + {d4[40], d4, h4};           // the last bit makes the rounding carry
        if (s5[42:27] == '0 || s5[42:27] == '1) w6 <= s5[27:1];
        else                                    w6 <= {s5[42], {26{!s5[42]}}};
        xn3 <= xn2; xn4 <= xn3; xn5 <= xn4; xn6 <= xn5;
        y7 <= w6 * xn6;
    end
endmodule

// ---------------------------------------------------------------------------------------------
module nlms_aec #(
    parameter int TAPS     = 2048,
    parameter int P        = 16,
    parameter int CHANNELS = 64,
    parameter int HANG     = 240
) (
    input  logic                        clk,
    input  logic                        rst,
    input  logic                        in_valid,
    output logic                        in_ready,
    input  logic [$clog2(CHANNELS)-1:0] in_chan,
    input  logic signed [15:0]          in_far,
    input  logic signed [15:0]          in_mic,
    input  logic [7:0]                  in_mu,
    input  logic [1:0]                  in_dt,
    input  logic                        in_restart,
    output logic                        out_valid,
    input  logic                        out_ready,
    output logic [$clog2(CHANNELS)-1:0] out_chan,
    output logic signed [15:0]          out_err,
    output logic signed [15:0]          out_echo,
    output logic                        out_held
);
    localparam int R = TAPS / P, LR = $clog2(R), L = $clog2(P), CW = $clog2(CHANNELS), HW = $clog2(HANG + 1);
    localparam int YS = 8 + L;                      // stage in which the sum of the last row is complete
    localparam int SW = 43 + $clog2(TAPS);

    // --- sample waiting for its pass ---
    typedef struct packed {
        logic [CW-1:0]      chan;
        logic signed [15:0] far, mic;
        logic [7:0]         mu;
        logic [1:0]         dt;
    } job_t;
    job_t                hj, j0;
    logic                hv, hr;
    logic [CHANNELS-1:0] busy, seen;                // update of the channel under way; channel used since reset
    logic [2:0]          used;                      // samples between start and output, at most 4
    logic                run;
    logic [LR-1:0]       row;
    logic                zero0;
    logic                step_we;
    logic [CW-1:0]       step_wa;
    wire  start = hv && !busy[hj.chan] && (!run || (&row)) && (used != 3'd4);
    wire  pop   = out_valid && out_ready;
    assign in_ready = !hv || start;
    always_ff @(posedge clk) begin
        if (in_ready) begin
            hv <= in_valid; hr <= in_restart;
            hj <= {in_chan, in_far, in_mic, in_mu, in_dt};
        end
        if (run) row <= row + 1'b1;
        if (&row) run <= 1'b0;
        if (step_we) busy[step_wa] <= 1'b0;
        if (start) begin
            run <= 1'b1; row <= '0; j0 <= hj; zero0 <= hr || !seen[hj.chan];
            busy[hj.chan] <= 1'b1; seen[hj.chan] <= 1'b1;
        end
        used <= used + 3'(start) - 3'(pop);
        if (rst) begin hv <= 1'b0; run <= 1'b0; busy <= '0; seen <= '0; used <= '0; end
    end

    // --- what the previous sample of the channel left: mu * e / power and the hold counter ---
    logic signed [24:0] sm_d, gm1, gm2;
    logic [1:0]         sc_d, gc1, gc2, gc3;
    logic [HW-1:0]      sh_d;
    logic [HW+26:0]     sq;
    aec_ram #(.D(1 << CW), .W(HW + 27)) u_step (
        .clk, .we(step_we), .wa(step_wa), .wd({sh_d, sc_d, sm_d}), .ra(hj.chan), .rd(sq));

    // --- row pipeline: valid, first and last row, address ---
    logic [YS:1]                va, la;
    logic [YS-1:1]              fa;
    logic [6:1][CW+LR-1:0]      aa;
    logic                       zero1;
    logic signed [15:0]         far1, end2;
    logic [CW-1:0]              chan1;
    wire  first0 = run && (row == '0);
    wire  [CW+LR-1:0] a0 = {j0.chan, row};
    always_ff @(posedge clk) begin
        va <= {va[YS-1:1], run}; la <= {la[YS-1:1], run && (&row)}; fa <= {fa[YS-2:1], first0};
        aa <= {aa[5:1], a0};
        if (first0) begin
            zero1 <= zero0; far1 <= j0.far; chan1 <= j0.chan;
            // the step of an unused channel is unknown in simulation; the value has no effect, its samples count as zero
            gm1 <= zero0 ? '0 : sq[24:0]; gc1 <= sq[26:25];
        end
        gm2 <= gm1; gc2 <= gc1; gc3 <= gc2;
        if (rst) begin va <= '0; la <= '0; end
    end

    // --- lanes ---
    logic [P-1:0][15:0] xo1, xn6;
    logic [P-1:0][42:0] y7;
    for (genvar i = 0; i < P; i++) begin : g_lane
        logic signed [15:0] nb;
        if (i == 0) begin : g_nb
            assign nb = fa[1] ? far1 : end2;        // end2: last tap of the row before
        end else begin : g_nb
            assign nb = xo1[i-1];
        end
        aec_lane #(.D(R << CW)) u_lane (
            .clk, .a0, .a2(aa[2]), .a6(aa[6]), .v2(va[2]), .v6(va[6]), .zero1, .gm2, .gc3, .nb1(nb),
            .xo1(xo1[i]), .xn6(xn6[i]), .y7(y7[i]));
    end
    always_ff @(posedge clk) end2 <= xo1[P-1];

    // --- adder tree over the lanes and sum over the rows; same for the largest |x| ---
    for (genvar v = 0; v <= L; v++) begin : g_tree
        logic [(P>>v)-1:0][42+L:0] s;
        logic [(P>>v)-1:0][15:0]   m;
        if (v == 0) begin : g_in
            for (genvar i = 0; i < P; i++) begin : g_i
                assign s[i] = {{L{y7[i][42]}}, y7[i]};
                always_ff @(posedge clk) m[i] <= xn6[i][15] ? -xn6[i] : xn6[i];
            end
        end else begin : g_add
            for (genvar i = 0; i < (P >> v); i++) begin : g_i
                wire [15:0] ma = g_tree[v-1].m[2*i], mb = g_tree[v-1].m[2*i+1];
                always_ff @(posedge clk) begin
                    s[i] <= g_tree[v-1].s[2*i] + g_tree[v-1].s[2*i+1];
                    m[i] <= (ma > mb) ? ma : mb;
                end
            end
        end
    end
    logic signed [SW-1:0] acc;
    logic [15:0]          mx;
    wire  signed [42+L:0] rsum = g_tree[L].s[0];
    wire         [15:0]   rmax = g_tree[L].m[0];
    always_ff @(posedge clk) begin
        acc <= (fa[YS-1] ? '0 : acc) + SW'(rsum);
        mx  <= (fa[YS-1] || rmax > mx) ? rmax : mx;
    end

    // --- what the end of the pass needs, one entry per sample under way ---
    typedef struct packed {
        logic [CW-1:0]      chan;
        logic signed [15:0] mic;
        logic [7:0]         mu;
        logic [1:0]         dt;
        logic [HW-1:0]      hold;
    } end_t;
    end_t [3:0] ends;
    logic [1:0] ew, er;
    wire  end_t e0 = ends[er];
    always_ff @(posedge clk) begin
        if (first0) begin
            ends[ew] <= {j0.chan, j0.mic, j0.mu, j0.dt, zero0 ? HW'(0) : sq[HW+26:27]};
            ew <= ew + 1'b1;
        end
        if (la[YS]) er <= er + 1'b1;
        if (rst) begin ew <= '0; er <= '0; end
    end

    // --- power of the last TAPS samples, from the end of the pass: add the newest square, take off the oldest ---
    logic                zero2, zero3;
    logic [CW-1:0]       chan2, chan3, chan4;
    logic signed [16:0]  dif2, sum2;
    logic signed [33:0]  sqr3;
    logic [41:0]         pq, pq3, pw4, pd5, pd6;
    logic [4:0]          sh6;
    logic [9:0]          ix7;
    logic [4:0]          sh7;
    logic [17:0]         rec [0:1023];
    logic [17:0]         rc8;
    initial for (int i = 0; i < 1024; i++) rec[i] = 18'(((64'sd1 << 35) + (131136 + 128 * i) / 2) / (131136 + 128 * i));
    aec_ram #(.D(1 << CW), .W(42)) u_pow (.clk, .we(la[4]), .wa(chan4), .wd(pw4), .ra(chan1), .rd(pq));
    logic [4:0]          msb;                       // position of the leading one of pd5, minus 17
    logic [41:0]         nrm;
    always_comb begin
        msb = '0;
        for (int i = 18; i < 42; i++) if (pd5[i]) msb = 5'(i - 17);
        nrm = pd6 >> sh6;
    end
    localparam int WAIT = YS + 3 - 8;               // the table is read WAIT clocks before the error is ready
    logic [WAIT:1][22:0] rs;
    logic [4:0]          sh8;
    always_ff @(posedge clk) begin
        zero2 <= zero1; zero3 <= zero2; chan2 <= chan1; chan3 <= chan2; chan4 <= chan3;
        dif2 <= far1 - $signed(xo1[P-1]); sum2 <= far1 + $signed(xo1[P-1]);
        sqr3 <= dif2 * sum2; pq3 <= pq;
        pw4 <= (zero3 ? '0 : pq3) + {{8{sqr3[33]}}, sqr3};
        pd5 <= pw4 + 42'd131072;
        pd6 <= pd5; sh6 <= msb;
        ix7 <= nrm[16:7]; sh7 <= sh6;
        rc8 <= rec[ix7]; sh8 <= sh7;
        rs <= {rs[WAIT-1:1], sh8, rc8};
    end

    // --- error, detector, step; stages counted from the complete sum ---
    logic [6:1]           vb;
    logic [5:1][CW-1:0]   cb;
    wire  signed [SW:0]    yrnd = acc + (SW+1)'(1 << 21);
    wire  signed [SW-22:0] ye0  = yrnd[SW:22];                  // 3 fraction bits
    logic signed [SW-22:0] ye1;
    logic signed [SW-21:0] er1;
    logic [15:0]          ad1, mx1;
    logic [1:0]           dt1;
    logic [7:0]           mu1, mu2;
    logic [HW-1:0]        ho1, ho2;
    logic [5:2][HW-1:0]   hn;
    logic signed [18:0]   er2;
    logic signed [15:0]   yo2;
    logic                 held2, held3, held4;
    logic signed [26:0]   me3;
    logic signed [44:0]   g4;
    logic [4:0]           sh4;
    logic signed [40:0]   g5;
    wire  signed [SW-22:0] yo1 = (ye1 + (SW-21)'(4)) >>> 3;
    wire  [17:0]          lvl1 = 18'(ad1) << (dt1 - 2'd1);
    wire                  hit1 = (dt1 != '0) && (lvl1 > 18'(mx1));
    always_ff @(posedge clk) begin
        vb <= {vb[5:1], la[YS]}; cb <= {cb[4:1], e0.chan};
        // 1
        ye1 <= ye0; er1 <= $signed({{(SW-39){e0.mic[15]}}, e0.mic, 3'b000}) - ye0;
        ad1 <= e0.mic[15] ? -e0.mic : e0.mic; mx1 <= mx; dt1 <= e0.dt; mu1 <= e0.mu; ho1 <= e0.hold;
        // 2
        if (er1 > 262136)       er2 <= 19'sd262136;
        else if (er1 < -262144) er2 <= -19'sd262144;
        else                    er2 <= er1[18:0];
        if (yo1 > 32767)        yo2 <= 16'sh7fff;
        else if (yo1 < -32768)  yo2 <= 16'sh8000;
        else                    yo2 <= yo1[15:0];
        held2 <= hit1 || (dt1 != '0 && ho1 != '0);
        hn[2] <= (dt1 == '0) ? '0 : hit1 ? HW'(HANG) : (ho1 != '0) ? ho1 - 1'b1 : '0;
        mu2 <= mu1;
        // 3, 4, 5
        me3 <= er2 * $signed({1'b0, mu2}); held3 <= held2;
        g4 <= me3 * $signed({1'b0, rs[WAIT][17:0]}); sh4 <= rs[WAIT][22:18]; held4 <= held3;
        g5 <= held4 ? '0 : 41'((g4 >>> 4) >>> sh4);              // 16 fraction bits
        hn[5:3] <= hn[4:2];
        // 6: the exponent that leaves most bits
        step_wa <= cb[5]; sh_d <= hn[5];
        if (g5[40:24] == '0 || g5[40:24] == '1)      begin sm_d <= g5[24:0];  sc_d <= 2'd2; end
        else if (g5[40:32] == '0 || g5[40:32] == '1) begin sm_d <= g5[32:8];  sc_d <= 2'd1; end
        else                                         begin sm_d <= g5[40:16]; sc_d <= 2'd0; end
        if (rst) vb <= '0;
    end
    assign step_we = vb[6];

    // --- results wait in four registers; a pass starts only when a place is left for its result ---
    typedef struct packed {
        logic [CW-1:0] chan;
        logic [15:0]   err, echo;
        logic          held;
    } res_t;
    res_t [3:0] res;
    logic [1:0] rw, rr;
    logic [2:0] cnt;
    wire  signed [18:0] eo2 = (er2 + 19'sd4) >>> 3;
    always_ff @(posedge clk) begin
        if (vb[2]) begin
            res[rw] <= {cb[2], eo2[15:0], yo2, held2};
            rw <= rw + 1'b1;
        end
        if (pop) rr <= rr + 1'b1;
        cnt <= cnt + 3'(vb[2]) - 3'(pop);
        if (rst) begin rw <= '0; rr <= '0; cnt <= '0; end
    end
    assign out_valid = (cnt != '0);
    assign {out_chan, out_err, out_echo, out_held} = res[rr];
endmodule
