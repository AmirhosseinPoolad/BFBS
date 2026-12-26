// Windowed streaming FFT / inverse FFT of N = 2^LOGN = 1024 points, radix-2^2 single-path delay feedback (SDF) pipeline.
//
//   X[k] = sum(n = 0..N-1) w[n] x[n] exp(-+ 2 pi j n k / N)       (- forward, + inverse; no factor 1/N in either direction)
//
// CH complex channels go through side by side, one sample of each per clock, and share control, twiddle factors and window.
//
//   samples -> window -> [BF I, BF II, twiddle multiplier] x 4 -> BF I, BF II -> reorder buffer (two frames) -> spectrum
//
// Each butterfly keeps half of its block in a feedback delay of D = N/2, N/4, ... 1 beats. BF II also multiplies by -j (+j), so a
// real multiplication is needed only after every second butterfly.
//
// Interface
//   Input   s_valid/s_ready, samples in natural order, N beats per frame, frames counted from reset on. With the first beat of a
//           frame come s_inv (1: inverse), s_win and s_tag; they are ignored in the other beats. s_ready is low while rst is high.
//           s_win: 0 no window (w = 1), 1 Hann, 2 Hamming (0.54, 0.46), 3 Blackman (0.42, 0.5, 0.08), all in the periodic form,
//           w[n] = w[N-n], w[N/2] = 1.
//   Output  m_valid/m_ready, bins in natural order, m_last with bin N-1, m_tag is the tag of the frame. Outputs hold while stalled.
//   Reset   synchronous; frames inside are dropped, the next sample taken is sample 0 of a frame.
//
// Formats: input DW bits, integer. Output OW = DW + LOGN + 2 bits with one fraction bit (value = m / 2): the word grows with the
// sums, so nothing is scaled and no input can overflow it. Window results and products are rounded (half up) to one fraction bit;
// twiddle factors have 16 fraction bits, window values 17. The largest distance from the exact transform
// in 240 channel frames of 1024 points was 493 units of the last place for full-scale input (bins up to 2^26 units) and 41 units for
// input of a few units.
//
// Flow: one beat per clock, frames without a gap. The pipeline moves in every clock in which a sample is taken. Between frames it
// also moves without samples, so finished frames always come out; a source that pauses inside a frame stops everything in front of
// the reorder buffer until it goes on. The pipeline also stops when a frame arrives at the buffer and both halves hold frames that
// have not been read. Latency from the first sample to the first bin: 2N + 5 LOGN clocks (2098 at LOGN = 10).
//
// Memories: feedback delays of 16 and more beats, window and twiddle ROMs, reorder buffer. Shorter delays are registers.
// Parameters: LOGN even, 4..10; CH from 1. The sample width DW = 16 is fixed.

package sdf_pkg;
    // cosine (c = 1) or sine of 2 pi k / m with 30 fraction bits, 0 <= k <= m/2, m a multiple of 8: Taylor series up to pi/4
    function automatic longint trig(input int k, input int m, input bit c);
        longint x, t, s;
        int     r;
        bit     cs, neg;
        r   = k;
        cs  = c;
        neg = 0;
        if (4*r > m) begin                                               // second quadrant: pi - x
            r   = m/2 - r;
            neg = c;
        end
        if (8*r > m) begin                                               // pi/2 - x
            r  = m/4 - r;
            cs = !c;
        end
        x = (64'sd6746518852 * r) / m;                                   // 2 pi
        t = cs ? 64'sd1073741824 : x;
        s = t;
        for (int i = cs ? 1 : 2; i < 14; i += 2) begin
            t = -((t * x) >>> 30);
            t = ((t * x) >>> 30) / (i * (i + 1));
            s = s + t;
        end
        trig = neg ? -s : s;
    endfunction

    // window values with 17 fraction bits, 0 <= k < n/2. Kinds: 1 Hann, 2 Hamming, 3 Blackman
    function automatic logic [17:0] window(input int kind, input int k, input int n);
        longint one, c1, c2, v;
        one = 64'sd1073741824;
        c1  = trig(k, n, 1);
        c2  = 4*k > n ? trig(n - 2*k, n, 1) : trig(2*k, n, 1);
        case (kind)
            1:       v = 50 * one - 50 * c1;
            2:       v = 54 * one - 46 * c1;
            default: v = 42 * one - 50 * c1 + 8 * c2;
        endcase
        window = 18'((v + 409600) / 819200);                             // 100 * 2^13
    endfunction
endpackage

// Beat counter of one unit. in_start marks the first beat of a frame; the other N-1 follow in the next steps.
module sdf_ctl #(parameter int LOGN = 10) (
    input  logic            clk, rst, en,
    input  logic            start, start_inv,
    input  logic [3:0]      start_tag,
    output logic            act,
    output logic [LOGN-1:0] pos,
    output logic            inv,
    output logic [3:0]      tag
);
    logic            run, inv_q;
    logic [LOGN-1:0] cnt;
    logic [3:0]      tag_q;
    assign act = start || run;
    assign pos = start ? '0 : cnt;
    assign inv = start ? start_inv : inv_q;
    assign tag = start ? start_tag : tag_q;
    always_ff @(posedge clk) begin
        if (en) begin
            if (start) run <= 1'b1;
            else if (&cnt) run <= 1'b0;
            cnt   <= pos + 1'b1;
            inv_q <= inv;
            tag_q <= tag;
        end
        if (rst) run <= 1'b0;
    end
endmodule

// Window: coefficient ROM of N/2 values for each kind, one real multiplication per component.
module sdf_window #(parameter int LOGN = 10, parameter int CH = 2, parameter int DW = 16) (
    input  logic                          clk, rst, en,
    input  logic                          start, start_inv,
    input  logic [3:0]                    start_tag,
    input  logic [1:0]                    win,                           // with the first beat
    input  logic [LOGN-1:0]               n,
    input  logic [CH-1:0][1:0][DW-1:0]    d,                             // [channel][1: imaginary, 0: real]
    output logic                          o_start, o_inv,
    output logic [3:0]                    o_tag,
    output logic [CH-1:0][1:0][DW:0]      q
);
    import sdf_pkg::*;
    localparam int N = 1 << LOGN;
    logic [17:0] rom [2*N];
    initial
        for (int k = 0; k < N/2; k++) begin
            rom[k]           = 18'd131072;
            rom[N/2 + k]     = window(1, k, N);
            rom[2*(N/2) + k] = window(2, k, N);
            rom[3*(N/2) + k] = window(3, k, N);
        end

    logic [1:0]                 kind;
    logic [LOGN:0]              a;
    logic                       top0, top1;                              // n = N/2
    logic [17:0]                c1, c2;
    logic [CH-1:0][1:0][DW-1:0] d0, d1, d2;
    logic [3:0]                 st, iv;
    logic [3:0][3:0]            tg;
    wire  [1:0]                 kind_now = start ? win : kind;
    always_ff @(posedge clk) begin
        if (en) begin
            kind <= kind_now;
            a    <= {kind_now, (LOGN-1)'(n[LOGN-1] ? -n : n)};
            top0 <= n == LOGN'(N/2);
            c1   <= rom[a];
            top1 <= top0;
            c2   <= top1 ? 18'd131072 : c1;
            d0   <= d;
            d1   <= d0;
            d2   <= d1;
            {o_start, st} <= {st, start};
            {o_inv, iv}   <= {iv, start_inv};
            {o_tag, tg}   <= {tg, start_tag};
        end
        if (rst) begin
            o_start <= 1'b0; st <= '0;
        end
    end
    for (genvar c = 0; c < CH; c++) begin : g_c
        for (genvar i = 0; i < 2; i++) begin : g_i
            logic signed [DW+18:0] p;
            always_ff @(posedge clk)
                if (en) begin
                    p       <= $signed(d2[c][i]) * $signed({1'b0, c2});
                    q[c][i] <= (DW+1)'((p + 19'sd32768) >>> 16);
                end
        end
    end
endmodule

// Butterfly with a feedback delay of D beats. In the first half of a block of 2D beats the input goes into the delay and the
// differences of the last block come out; in the second half the sum leaves and the difference goes into the delay.
// ROT: the last quarter of every 4D beats is multiplied by -j (inverse: +j) first.
module sdf_bf #(parameter int LOGN = 10, parameter int CH = 2, parameter int D = 512, parameter int WI = 17, parameter bit ROT = 0) (
    input  logic                       clk, rst, en,
    input  logic                       start, start_inv,
    input  logic [3:0]                 start_tag,
    input  logic [CH-1:0][1:0][WI-1:0] d,
    output logic                       o_start, o_inv,
    output logic [3:0]                 o_tag,
    output logic [CH-1:0][1:0][WI:0]   q
);
    localparam int LD = $clog2(D);
    localparam int WO = WI + 1;
    logic            act, inv, sel, st;
    logic [LOGN-1:0] pos;
    logic [3:0]      tag;
    sdf_ctl #(LOGN) u_ctl (.clk, .rst, .en, .start, .start_inv, .start_tag, .act, .pos, .inv, .tag);
    wire rot = ROT && pos[LD] && pos[(LD + 1) % LOGN];

    logic [CH-1:0][1:0][WO-1:0] x, fb, wr;
    always_ff @(posedge clk) begin
        if (en) begin
            sel     <= pos[LD];                                          // between frames nobody reads what comes out
            st      <= act && pos == LOGN'(D);                           // this beat gives the first sum
            o_start <= st;
            o_inv   <= inv;                                              // one beat later still the same frame
            o_tag   <= tag;
        end
        if (rst) begin
            st <= 1'b0; o_start <= 1'b0;
        end
    end

    for (genvar c = 0; c < CH; c++) begin : g_c
        wire signed [WO-1:0] re = WO'($signed(d[c][0]));
        wire signed [WO-1:0] im = WO'($signed(d[c][1]));
        always_ff @(posedge clk)
            if (en) begin
                x[c][0] <= !rot ? re : inv ? -im : im;
                x[c][1] <= !rot ? im : inv ? re : -re;
            end
        for (genvar i = 0; i < 2; i++) begin : g_i
            assign wr[c][i] = sel ? fb[c][i] - x[c][i] : x[c][i];
            always_ff @(posedge clk)
                if (en) q[c][i] <= sel ? fb[c][i] + x[c][i] : fb[c][i];
        end
    end

    if (D >= 16) begin : g_ram
        logic [CH*2*WO-1:0] mem [D];
        logic [LD-1:0]      p;
        always_ff @(posedge clk) begin
            if (en) begin
                mem[p] <= wr;
                fb     <= mem[LD'(p + 1'b1)];                            // written D-1 steps ago, used in the next step
                p      <= p + 1'b1;
            end
            if (rst) p <= '0;
        end
    end else begin : g_reg
        logic [D-1:0][CH*2*WO-1:0] sr;
        always_ff @(posedge clk)
            if (en) sr <= (D*CH*2*WO)'({sr, wr});
        assign fb = sr[D-1];
    end
endmodule

// Multiplication by the twiddle factors between two pairs of butterflies. In a block of M beats, quarter q and place n in it,
// the exponent is 0, 2n, n, 3n for q = 0, 1, 2, 3.
module sdf_twiddle #(parameter int LOGN = 10, parameter int CH = 2, parameter int LM = 10, parameter int WI = 19, parameter int WO = 20) (
    input  logic                       clk, rst, en,
    input  logic                       start, start_inv,
    input  logic [3:0]                 start_tag,
    input  logic [CH-1:0][1:0][WI-1:0] d,
    output logic                       o_start, o_inv,
    output logic [3:0]                 o_tag,
    output logic [CH-1:0][1:0][WO-1:0] q
);
    import sdf_pkg::*;
    localparam int M = 1 << LM;
    logic            act, inv;
    logic [LOGN-1:0] pos;
    logic [3:0]      tag;
    sdf_ctl #(LOGN) u_ctl (.clk, .rst, .en, .start, .start_inv, .start_tag, .act, .pos, .inv, .tag);

    logic [33:0] rom [M/4];                                              // cos, sin of 2 pi k / M in the first quadrant
    initial for (int k = 0; k < M/4; k++) rom[k] = {17'((trig(k, M, 1) + 8192) >>> 14), 17'((trig(k, M, 0) + 8192) >>> 14)};

    wire  [LM-3:0]  n = pos[LM-3:0];
    logic [LM-1:0]  e;
    logic [1:0]     quad;
    logic [16:0]    co, si;
    logic           inv0, inv1;
    wire  [16:0]    mc = quad[0] ? si : co, ms = quad[0] ? co : si;
    logic signed [17:0] wr, wi;
    logic [4:0]      st, iv;
    logic [4:0][3:0] tg;
    logic [CH-1:0][1:0][WI-1:0] d0, d1, d2;
    always_ff @(posedge clk) begin
        if (en) begin
            case (pos[LM-1:LM-2])
                2'd0:    e <= '0;
                2'd1:    e <= LM'({n, 1'b0});
                2'd2:    e <= LM'(n);
                default: e <= LM'({n, 1'b0}) + LM'(n);
            endcase
            inv0     <= inv;
            {co, si} <= rom[e[LM-3:0]];
            quad     <= e[LM-1:LM-2];
            inv1     <= inv0;
            // cos - j sin, inverse cos + j sin
            wr <= quad[1] == quad[0] ? $signed({1'b0, mc}) : -$signed({1'b0, mc});
            wi <= quad[1] != inv1    ? $signed({1'b0, ms}) : -$signed({1'b0, ms});
            d0 <= d;
            d1 <= d0;
            d2 <= d1;
            {o_start, st} <= {st, start};
            {o_inv, iv}   <= {iv, inv};
            {o_tag, tg}   <= {tg, tag};
        end
        if (rst) begin
            o_start <= 1'b0; st <= '0;
        end
    end
    for (genvar c = 0; c < CH; c++) begin : g_c
        logic signed [WI+17:0] prr, pii, pri, pir;
        logic signed [WO+15:0] sr, si2;                              // a rotation keeps the magnitude, WO has room for it
        wire signed [WI-1:0]   re = $signed(d2[c][0]);
        wire signed [WI-1:0]   im = $signed(d2[c][1]);
        always_ff @(posedge clk)
            if (en) begin
                prr <= re * wr;
                pii <= im * wi;
                pri <= re * wi;
                pir <= im * wr;
                sr  <= prr - pii;
                si2 <= pri + pir;
                q[c][0] <= WO'((sr + 18'sd32768) >>> 16);
                q[c][1] <= WO'((si2 + 18'sd32768) >>> 16);
            end
    end
endmodule

// Reorder buffer: frames are written in bit-reversed order into one half and read in natural order from the other.
module sdf_reorder #(parameter int LOGN = 10, parameter int W = 112) (
    input  logic         clk, rst, en,
    input  logic         start,
    input  logic [3:0]   start_tag,
    input  logic [W-1:0] d,
    output logic         block,                                          // a beat for a half that is still full
    output logic         m_valid,
    input  logic         m_ready,
    output logic         m_last,
    output logic [3:0]   m_tag,
    output logic [W-1:0] m_data
);
    logic            act, inv;
    logic [LOGN-1:0] pos, rev;
    logic [3:0]      tag;
    sdf_ctl #(LOGN) u_ctl (.clk, .rst, .en, .start, .start_inv(1'b0), .start_tag, .act, .pos, .inv, .tag);
    for (genvar i = 0; i < LOGN; i++) begin : g_rev
        assign rev[i] = pos[LOGN-1-i];
    end

    logic [W-1:0]    mem [2 << LOGN];
    logic [W-1:0]    rdat;
    logic [1:0]      full;
    logic [1:0][3:0] ftag;
    logic            wh, rh, v1, last1;                                  // halves; word in rdat
    logic [3:0]      tag1;
    logic [LOGN-1:0] ra;
    wire             go1 = !m_valid || m_ready;                          // output register takes a word
    wire             rd  = full[rh] && (!v1 || go1);
    assign block = act && full[wh];
    always_ff @(posedge clk) begin
        if (en && act) mem[{wh, rev}] <= d;
        if (rd) rdat <= mem[{rh, ra}];
        if (go1) m_data <= rdat;
    end
    always_ff @(posedge clk) begin
        if (en && act && (&pos)) begin
            full[wh] <= 1'b1;
            ftag[wh] <= tag;
            wh       <= !wh;
        end
        if (rd) begin
            ra    <= ra + 1'b1;
            last1 <= &ra;
            tag1  <= ftag[rh];
            if (&ra) begin
                full[rh] <= 1'b0;
                rh       <= !rh;
            end
        end
        if (rd)       v1 <= 1'b1;
        else if (go1) v1 <= 1'b0;
        if (go1) begin
            m_valid <= v1;
            m_last  <= last1;
            m_tag   <= tag1;
        end
        if (rst) begin
            full <= '0; wh <= 1'b0; rh <= 1'b0; ra <= '0; v1 <= 1'b0; m_valid <= 1'b0;
        end
    end
endmodule

module fft1024_sdf #(
    parameter int LOGN = 10,
    parameter int CH   = 2,
    localparam int DW  = 16,                                             // the last multiplier has 26 x 18 bit operands
    localparam int OW  = DW + LOGN + 2
) (
    input  logic                       clk,
    input  logic                       rst,                              // synchronous

    input  logic                       s_valid,
    output logic                       s_ready,
    input  logic                       s_inv,                            // first beat of a frame only
    input  logic [1:0]                 s_win,
    input  logic [3:0]                 s_tag,
    input  logic [CH-1:0][1:0][DW-1:0] s_data,                           // [channel][1: imaginary, 0: real]

    output logic                       m_valid,
    input  logic                       m_ready,
    output logic                       m_last,
    output logic [3:0]                 m_tag,
    output logic [CH-1:0][1:0][OW-1:0] m_data
);
    localparam int P = LOGN / 2;                                         // pairs of butterflies

    logic            block, mid;
    logic [LOGN-1:0] n;
    assign mid     = n != 0;
    assign s_ready = !block && !rst;
    wire   take  = s_valid && s_ready;
    wire   en    = !block && (s_valid || !mid);
    wire   first = take && !mid;
    always_ff @(posedge clk)
        if (rst)       n <= '0;
        else if (take) n <= n + 1'b1;

    // input of pair i: DW + 1 bits after the window; two more for each pair, one more once a rotation by any angle took place
    function automatic int wpair(input int i);
        wpair = DW + 1 + 2*i + (i > 0 ? 1 : 0);
    endfunction

    // links in front of each pair and behind the last one, unused upper bits are not there
    for (genvar i = 0; i <= P; i++) begin : g_link
        localparam int W = i == P ? OW : wpair(i);
        logic                      st, iv;
        logic [3:0]                tg;
        logic [CH-1:0][1:0][W-1:0] d;
    end

    sdf_window #(.LOGN(LOGN), .CH(CH), .DW(DW)) u_win (.clk, .rst, .en, .start(first), .start_inv(s_inv), .start_tag(s_tag), .win(s_win), .n, .d(s_data),
        .o_start(g_link[0].st), .o_inv(g_link[0].iv), .o_tag(g_link[0].tg), .q(g_link[0].d));

    for (genvar i = 0; i < P; i++) begin : g_pair
        localparam int W = wpair(i);
        logic                      st1, iv1, st2, iv2;
        logic [3:0]                tg1, tg2;
        logic [CH-1:0][1:0][W:0]   q1;
        logic [CH-1:0][1:0][W+1:0] q2;
        sdf_bf #(.LOGN(LOGN), .CH(CH), .D(1 << (LOGN-1-2*i)), .WI(W), .ROT(0)) u_bf1 (.clk, .rst, .en,
            .start(g_link[i].st), .start_inv(g_link[i].iv), .start_tag(g_link[i].tg), .d(g_link[i].d),
            .o_start(st1), .o_inv(iv1), .o_tag(tg1), .q(q1));
        sdf_bf #(.LOGN(LOGN), .CH(CH), .D(1 << (LOGN-2-2*i)), .WI(W + 1), .ROT(1)) u_bf2 (.clk, .rst, .en,
            .start(st1), .start_inv(iv1), .start_tag(tg1), .d(q1),
            .o_start(st2), .o_inv(iv2), .o_tag(tg2), .q(q2));
        if (i < P - 1) begin : g_tw
            sdf_twiddle #(.LOGN(LOGN), .CH(CH), .LM(LOGN - 2*i), .WI(W + 2), .WO(wpair(i + 1))) u_tw (.clk, .rst, .en,
                .start(st2), .start_inv(iv2), .start_tag(tg2), .d(q2),
                .o_start(g_link[i+1].st), .o_inv(g_link[i+1].iv), .o_tag(g_link[i+1].tg), .q(g_link[i+1].d));
        end else begin : g_last
            assign g_link[P].st = st2;
            assign g_link[P].iv = iv2;
            assign g_link[P].tg = tg2;
            assign g_link[P].d  = q2;
        end
    end

    sdf_reorder #(.LOGN(LOGN), .W(CH*2*OW)) u_out (.clk, .rst, .en, .start(g_link[P].st), .start_tag(g_link[P].tg), .d(g_link[P].d),
        .block, .m_valid, .m_ready, .m_last, .m_tag, .m_data);
endmodule
