// mfcc_frontend: mel-frequency cepstral coefficients of 16 kHz speech, the usual front end of a speech recogniser.
//
// Function, per utterance x[0], x[1], ... (16-bit samples, x[-1] = 0)
//   pre-emphasis  y[n] = x[n] - 0.97 x[n-1], running through the whole utterance
//   framing       frame f = y[160 f .. 160 f + 399] (25 ms every 10 ms), Hamming window 0.54 - 0.46 cos(2 pi n / 399)
//   spectrum      P[k] = |X[k]|^2, k = 0..256, of the 512-point DFT of the frame padded with zeros
//   mel filters   E[j] = sum over k of P[k] * T_j(k), j = 1..26: triangles with their corners at the 28 points that divide
//                 0..8000 Hz evenly in mel(f) = 2595 log10(1 + f / 700), sides linear in mel, peak 1
//   logarithm     m[j] = ln(max(E[j], 1))
//   DCT, lifter   c[i] = sqrt(2 / 26) * (1 + 11 sin(pi i / 22)) * sum over j of m[j] cos(pi i (j - 0.5) / 26), i = 0..12
//   These are the definitions of HTK (MFCC_0 with 26 channels, CEPLIFTER = 22 and USEPOWER = T; without the last one HTK filters
//   |X| instead of |X|^2) except that HTK applies the pre-emphasis to each frame by itself. An utterance of n samples gives 1 + floor((n - 400) / 160) frames, none for n < 400; samples left
//   over at its end are dropped.
//
// Interface
//   in:   in_valid & in_ready take one signed sample; in_last marks the last one of an utterance (at least one sample).
//         After it in_ready stays low until all results of the utterance are out and the end beat is in the output register.
//   out:  out_valid & out_ready. 13 beats per frame, out_idx = i = 0..12, out_data = c[i] signed with 12 fraction bits; after the
//         last frame of the utterance one beat with out_end = 1, out_idx = 0 and out_data = number of its frames (mod 2^24).
//         A beat that is not taken stops the later stages one by one and at last the input; nothing is lost.
//   rst:  synchronous, one clock is enough. The memories are not cleared; nothing of what they hold is used.
//
// Structure and speed: a ring buffer of 1024 samples feeds a frame sequencer (load with window 515 clocks, FFT 1072,
//   split and power 267) and a second one (mel filters and logarithm 266, DCT 377) that runs while the first one handles the
//   next frame. One frame per 1856 clocks, 11.6 clocks per sample: real time needs 186 kHz. The first beat of a frame comes
//   2152 clocks after its last sample if the design is idle.
//   The 512-point real transform is a 256-point complex one of x[2k] + j x[2k+1] (radix 2, decimation in time, one
//   butterfly per clock on two banks) followed by the split into the spectrum of the real sequence.
//
// Number formats (fraction bits): y 26 bits (9), windowed samples 27 bits (10). Each frame has one block exponent rs = 0..15:
//   the first FFT stage scales the samples by 2^(7 - rs) so that the largest one has 18 significant bits (quiet frames
//   with less than 12 bits stay at rs = 0), and 2 rs - 32 is added to the logarithm. So no windowed sample is above c = 2^18, and
//   the frame that has 400 of them of that size bounds all words. FFT words have 27 bits without further scaling: the largest sum of
//   |cos| + |sin| over the pairs that enter a word is 254.8 c < 2^26. |X| reaches 289 c in the bins 1 .. 255, so X is rounded to a
//   multiple of 2 and kept as X / 2 in 27 bits; the power has 51 bits and the filter energies stay below 2^50.7 (sum of all bins).
//   Only the power of the bins 0 and 256, where |X| can be 400 c, may wrap; their weight is zero in all filters.
//   Twiddles 18 bits (16), mel weights 16 bits (16), logarithm to base 2 24 bits (18) from a 256-entry table with linear
//   interpolation; ln 2, the scale and the lifter are part of the DCT table, 25 bits (22); |c| < 930. Products are rounded to
//   nearest (half up), only the products of the power with the mel weights are cut.
//   Largest difference from the formulas above in the signals of the testbench: 0.02 in c[i]; 0.12 for signals below 64 LSB, and
//   0.07 for one with filters more than 70 dB below the strongest one, where the rounding of the twiddles shows.
module mfcc_frontend (
    input  logic               clk,
    input  logic               rst,

    input  logic               in_valid,
    output logic               in_ready,
    input  logic signed [15:0] in_data,
    input  logic               in_last,

    output logic               out_valid,
    input  logic               out_ready,
    output logic               out_end,
    output logic [3:0]         out_idx,
    output logic signed [23:0] out_data
);
    localparam int FLEN = 400, HOP = 160, NCEP = 13, NMEL = 26;

    // ---------------------------------------------------------------- tables
    logic [16:0] win_rom [256];                  // first half of the window
    logic [35:0] tw_rom  [256];                  // cos, sin of 2 pi t / 512
    logic [20:0] mel_rom [512];                  // {segment between two filter centres, position in it}
    logic [28:0] log_rom [256];                  // {log2(1 + i/256), step to the next entry}
    logic [24:0] dct_rom [512];
    initial begin
        `include "mfcc_rom.vh"
    end

    // ---------------------------------------------------------------- sequencers
    typedef enum logic [2:0] {F_IDLE, F_LOAD, F_FFT, F_SPLIT, F_PASS} front_t;
    typedef enum logic [1:0] {B_IDLE, B_MEL, B_DCT} back_t;
    front_t      fst;
    back_t       bst;
    logic [9:0]  fcnt;                           // clock within the state (within the stage for F_FFT)
    logic [2:0]  stage;
    logic [8:0]  bcnt;
    logic        accept, release_hop, pass, end_beat, out_free, dct_done;
    logic        ended;                          // the last sample of the utterance is in
    logic [10:0] avail;                          // samples from the start of the current frame on
    logic [9:0]  base;                           // address of the start of the current frame
    logic [9:0]  wp;
    logic [23:0] frames;
    logic [3:0]  ci;
    logic [8:0]  dct_a;

    assign in_ready    = !ended && !avail[10];
    assign accept      = in_valid && in_ready;
    assign out_free    = !out_valid || out_ready;
    assign release_hop = fst == F_LOAD && fcnt == 10'd514;
    assign pass        = fst == F_PASS && bst == B_IDLE;
    assign end_beat    = fst == F_IDLE && ended && avail < 11'(FLEN) && bst == B_IDLE && !out_valid;
    assign dct_done    = bst == B_DCT && bcnt == 9'd28 && out_free;

    always_ff @(posedge clk)
        if (rst) begin
            fst <= F_IDLE; fcnt <= '0; stage <= '0;
            ended <= 1'b0; avail <= '0; base <= '0; wp <= '0; frames <= '0;
        end else begin
            avail <= avail + 11'(accept) - (release_hop ? 11'(HOP) : 11'd0);
            if (accept) begin wp <= wp + 1'b1; ended <= in_last; end
            fcnt <= fcnt + 1'b1;
            case (fst)
                F_IDLE: begin
                    fcnt <= '0;
                    if (avail >= 11'(FLEN)) fst <= F_LOAD;
                    if (end_beat) begin
                        ended <= 1'b0; avail <= '0; base <= '0; wp <= '0; frames <= '0;
                    end
                end
                F_LOAD: if (release_hop) begin
                    fst <= F_FFT; fcnt <= '0; base <= base + 10'(HOP); frames <= frames + 1'b1;
                end
                F_FFT: if (fcnt == 10'd133) begin        // 128 butterflies and the way back to the memory
                    fcnt <= '0; stage <= stage + 1'b1;
                    if (&stage) fst <= F_SPLIT;
                end
                F_SPLIT: if (fcnt == 10'd266) fst <= F_PASS;     // B_MEL is over long before the next split starts
                F_PASS: if (pass) fst <= F_IDLE;
                default: fst <= F_IDLE;
            endcase
        end

    always_ff @(posedge clk)
        if (rst) begin
            bst <= B_IDLE; bcnt <= '0; ci <= '0; dct_a <= '0;
        end else begin
            bcnt <= bcnt + 1'b1;
            case (bst)
                B_IDLE: begin
                    bcnt <= '0; ci <= '0; dct_a <= '0;
                    if (pass) bst <= B_MEL;
                end
                B_MEL: if (bcnt == 9'd265) begin bst <= B_DCT; bcnt <= '0; end
                default: begin                           // 26 products and 3 clocks of latency per coefficient
                    if (bcnt < 9'(NMEL)) dct_a <= dct_a + 1'b1;
                    if (bcnt == 9'd28) bcnt <= 9'd28;
                    if (dct_done) begin
                        bcnt <= '0; ci <= ci + 1'b1;
                        if (ci == 4'(NCEP - 1)) bst <= B_IDLE;
                    end
                end
            endcase
        end
    // The valid bits of the pipelines below follow the sequencers and are not reset: what they still write after a
    // reset lands in memories that are written again before their next use.

    // ---------------------------------------------------------------- pre-emphasis and ring buffer
    logic signed [25:0] ring [1024];
    logic               a1, a2, a3;
    logic [9:0]         wa1, wa2, wa3;
    logic signed [15:0] x_last, x1, x1p, x2;
    logic signed [31:0] pm2;
    logic signed [25:0] y3, ring_q;
    logic signed [32:0] ysum;
    assign ysum = (33'(x2) <<< 15) - 33'(pm2) + 33'sd32;
    always_ff @(posedge clk) begin
        if (rst || end_beat) x_last <= '0; else if (accept) x_last <= in_data;
        a1 <= accept; wa1 <= wp; x1 <= in_data; x1p <= x_last;
        a2 <= a1; wa2 <= wa1; x2 <= x1; pm2 <= x1p * 16'sd31785;
        a3 <= a2; wa3 <= wa2; y3 <= 26'(ysum >>> 6);
        if (a3) ring[wa3] <= y3;
        ring_q <= ring[base + fcnt];
    end

    // ---------------------------------------------------------------- load: window, zero padding, pairs of samples
    logic [16:0]        win_q;
    logic [8:0]         ln, l1, l2, l3;
    logic               lv1, lv2, lv3;
    logic signed [43:0] lm;
    logic signed [26:0] ly, leven;
    logic [25:0]        peak;                     // bits used by the magnitudes of the frame
    logic [3:0]         rs, rs_nxt;               // block exponent; the next frame is loaded after the logarithms of this one
    assign ln = fcnt[8:0];
    always_ff @(posedge clk) begin
        win_q <= win_rom[ln < 9'(FLEN / 2) ? ln[7:0] : 8'(9'(FLEN - 1) - ln)];
        lv1 <= fst == F_LOAD && !fcnt[9]; l1 <= ln;
        lv2 <= lv1; l2 <= l1; lm <= ring_q * $signed({1'b0, win_q});
        lv3 <= lv2; l3 <= l2; ly <= l2 < 9'(FLEN) ? 27'((lm + 44'sd32768) >>> 16) : '0;
        if (!l3[0]) leven <= ly;
        if (fst == F_IDLE) peak <= '0;
        else if (lv3) peak <= peak | (ly[25:0] ^ {26{ly[26]}});
        if (release_hop) rs <= rs_nxt;
    end
    always_comb begin
        rs_nxt = '0;
        for (int i = 1; i < 16; i++) if (peak[10+i]) rs_nxt = 4'(i);
    end

    // ---------------------------------------------------------------- FFT memory: word a is in bank ^a at a[7:1]
    typedef struct packed {logic signed [26:0] re, im;} cplx_t;
    cplx_t            fmem0 [128], fmem1 [128];
    cplx_t            fq0, fq1;
    cplx_t            wd0, wd1;
    logic             we0, we1;
    logic [6:0]       wa_0, wa_1, ra_0, ra_1;
    always_ff @(posedge clk) begin
        if (we0) fmem0[wa_0] <= wd0;
        if (we1) fmem1[wa_1] <= wd1;
        fq0 <= fmem0[ra_0];
        fq1 <= fmem1[ra_1];
    end

    // read addresses: butterfly (bfa, bfa + 2^stage), or the split words k and -k in turn
    logic [6:0]       bf;
    logic [7:0]       bfa, bfb, low, spa, tw_a;
    logic [6:1]       bv;
    logic [6:1][7:0]  baa, bab;
    logic [8:0]       sj;
    logic [35:0]      tw_q;
    assign bf  = fcnt[6:0];
    assign low = (8'd1 << stage) - 8'd1;                 // bits below the bit in which the two addresses differ
    assign bfa = ({1'b0, bf} & low) | (({1'b0, bf} & ~low) << 1);
    assign bfb = bfa | (8'd1 << stage);
    assign sj  = fcnt[8:0];
    assign spa = sj[0] ? -sj[8:1] : sj[8:1];
    always_comb begin
        ra_0 = ^bfa ? bfb[7:1] : bfa[7:1];
        ra_1 = ^bfa ? bfa[7:1] : bfb[7:1];
        tw_a = 8'(({1'b0, bf} & low) << (3'd7 - stage)) << 1;
        if (fst == F_SPLIT) begin
            ra_0 = spa[7:1]; ra_1 = spa[7:1]; tw_a = sj[8:1];
        end
    end
    always_ff @(posedge clk) begin
        tw_q <= tw_rom[tw_a];
        bv   <= {bv[5:1], fst == F_FFT && fcnt < 10'd128};
        baa  <= {baa[5:1], bfa};
        bab  <= {bab[5:1], bfb};
    end

    // ---------------------------------------------------------------- butterfly: a + w b, a - w b with w = cos - j sin
    // clock 3: block scaling in stage 0, 4: products, 5: w b, 6: results
    function automatic logic signed [26:0] scale(input logic signed [26:0] v, input logic [3:0] s);
        logic signed [33:0] x;
        x = (34'(v) <<< 7) + ((34'sd1 <<< s) >>> 1);
        return 27'(x >>> s);
    endfunction
    cplx_t              ba2, bb2, ba3, bb3, ba4, ba5, bt5, bx6, by6;
    logic signed [17:0] bc2, bs2, bc3, bs3;
    logic signed [44:0] brc, brs, bic, bis;
    logic signed [45:0] btr, bti;
    logic [7:0]         lwa;
    logic               first;
    assign first = stage == '0;                  // a stage ends after its last write, so this holds for all of its words
    assign btr = 46'(brc) + 46'(bis) + 46'sd32768;
    assign bti = 46'(bic) - 46'(brs) + 46'sd32768;
    always_ff @(posedge clk) begin
        ba2 <= ^baa[1] ? fq1 : fq0;
        bb2 <= ^baa[1] ? fq0 : fq1;
        {bc2, bs2} <= tw_q;
        ba3.re <= first ? scale(ba2.re, rs) : ba2.re; ba3.im <= first ? scale(ba2.im, rs) : ba2.im;
        bb3.re <= first ? scale(bb2.re, rs) : bb2.re; bb3.im <= first ? scale(bb2.im, rs) : bb2.im;
        bc3 <= bc2; bs3 <= bs2;
        brc <= bb3.re * bc3; brs <= bb3.re * bs3; bic <= bb3.im * bc3; bis <= bb3.im * bs3;
        ba4 <= ba3; ba5 <= ba4;
        bt5.re <= 27'(btr >>> 16); bt5.im <= 27'(bti >>> 16);
        bx6.re <= ba5.re + bt5.re; bx6.im <= ba5.im + bt5.im;
        by6.re <= ba5.re - bt5.re; by6.im <= ba5.im - bt5.im;
    end
    assign lwa = {l3[1], l3[2], l3[3], l3[4], l3[5], l3[6], l3[7], l3[8]};      // bit-reversed number of the pair
    always_comb begin
        we0 = bv[6]; wa_0 = ^baa[6] ? bab[6][7:1] : baa[6][7:1]; wd0 = ^baa[6] ? by6 : bx6;
        we1 = bv[6]; wa_1 = ^baa[6] ? baa[6][7:1] : bab[6][7:1]; wd1 = ^baa[6] ? bx6 : by6;
        if (lv3) begin
            we0 = l3[0] && !(^lwa); we1 = l3[0] && ^lwa;
            wa_0 = lwa[7:1]; wa_1 = lwa[7:1];
            wd0 = {leven, ly}; wd1 = {leven, ly};
        end
    end

    // ---------------------------------------------------------------- split and power
    // With Z = FFT of the pairs, A = (Z[k] + conj Z[-k]) / 2 and B = -j (Z[k] - conj Z[-k]) / 2:
    //     X[k] = A + W^k B,   X[256-k] = conj(A - W^k B).
    // One pair (k, 256-k) every two clocks; hv[n] marks the n-th clock after A and B are loaded.
    logic               sv1, sp1, sodd1;
    logic [7:0]         hv;
    logic [7:0][7:0]    hk;
    logic [7:0]         sk1;
    cplx_t              zq, za;
    logic signed [26:0] ar, ai, br, bi, ar1, ai1, ar2, ai2, tr1, tr2, ti2, ur, ui;
    logic signed [17:0] sc, ss;
    logic signed [44:0] sm1, sm2;
    logic signed [45:0] ssum;
    logic signed [53:0] ur2, ui2;
    logic [50:0]        pw;
    logic [50:0]        pmem [512];
    logic [50:0]        pq;
    logic               pwe;
    logic [8:0]         pwa;
    assign zq   = sp1 ? fq1 : fq0;
    assign ssum = 46'(sm1) + (hv[1] ? 46'(sm2) : -46'(sm2)) + 46'sd32768;
    assign pwe  = hv[6] || hv[7];
    assign pwa  = hv[6] ? {1'b0, hk[6]} : 9'd256 - {1'b0, hk[7]};
    always_ff @(posedge clk) begin
        sv1 <= fst == F_SPLIT && fcnt < 10'd258;
        sp1 <= ^spa; sodd1 <= sj[0]; sk1 <= sj[8:1];
        if (!sodd1) begin
            za <= zq;
            br <= bi; bi <= br;                          // second pair of products on the same two multipliers
        end else begin
            ar <= 27'((28'(za.re) + 28'(zq.re) + 28'sd1) >>> 1); ai <= 27'((28'(za.im) - 28'(zq.im) + 28'sd1) >>> 1);
            br <= 27'((28'(za.im) + 28'(zq.im) + 28'sd1) >>> 1); bi <= 27'((28'(zq.re) - 28'(za.re) + 28'sd1) >>> 1);
            {sc, ss} <= tw_q;
        end
        hv  <= {hv[6:0], sv1 && sodd1};
        hk  <= {hk[6:0], sk1};
        sm1 <= br * sc;                                  // hv[0]: Re B cos, Im B sin; hv[1]: Im B cos, Re B sin
        sm2 <= bi * ss;
        if (hv[1]) begin tr1 <= 27'(ssum >>> 16); ar1 <= ar; ai1 <= ai; end
        if (hv[2]) begin tr2 <= tr1; ti2 <= 27'(ssum >>> 16); ar2 <= ar1; ai2 <= ai1; end
        ur  <= 27'((hv[3] ? 28'(ar2) + 28'(tr2) + 28'sd1 : 28'(ar2) - 28'(tr2) + 28'sd1) >>> 1);      // X / 2
        ui  <= 27'((hv[3] ? 28'(ai2) + 28'(ti2) + 28'sd1 : 28'(ai2) - 28'(ti2) + 28'sd1) >>> 1);
        ur2 <= ur * ur;
        ui2 <= ui * ui;
        pw  <= 51'(ur2) + 51'(ui2);
        if (pwe) pmem[pwa] <= pw;
        pq  <= pmem[bcnt];
    end

    // ---------------------------------------------------------------- mel filters
    // A bin in segment s (between the centres of filters s and s + 1) at position r adds r P to filter s + 1 and
    // (1 - r) P to filter s. When the segment changes, filter s is complete.
    logic [20:0] mel_q;
    logic        mv1, mv2, mv3, ev;
    logic [4:0]  ms2, ms3, mcur, ei;
    logic [41:0] mph;
    logic [40:0] mpl;
    logic [50:0] mp2, mp3, mr3;
    logic [50:0] rise, rise_prev, fall, en;
    always_ff @(posedge clk) begin
        mel_q <= mel_rom[bcnt];
        mv1 <= bst == B_MEL && bcnt <= 9'd256;
        mv2 <= mv1; ms2 <= mel_q[20:16]; mp2 <= pq;
        // Explicit positive signed operands preserve the complete unsigned products in synthesis.
        mph <= $signed({1'b0, pq[50:25]}) * $signed({1'b0, mel_q[15:0]});
        mpl <= $signed({1'b0, pq[24:0]}) * $signed({1'b0, mel_q[15:0]});
        mv3 <= mv2; ms3 <= ms2; mp3 <= mp2;
        mr3 <= 51'(({mph, 25'd0} + 67'(mpl)) >> 16);
        ev  <= 1'b0;
        if (bst == B_IDLE) begin
            mcur <= '0; rise <= '0; fall <= '0; rise_prev <= '0;
        end else if (mv3) begin
            if (ms3 != mcur) begin
                ev <= mcur != '0; ei <= mcur - 1'b1; en <= rise_prev + fall;
                mcur <= ms3; rise_prev <= rise; rise <= mr3; fall <= mp3 - mr3;
            end else begin
                rise <= rise + mr3; fall <= fall + (mp3 - mr3);
            end
        end
    end

    // ---------------------------------------------------------------- log2 of the filter energies (LSB of en: 2^(2 rs - 32))
    logic [5:1]      gv;
    logic [5:1][4:0] gi;
    logic [50:0]     en1, sh2;
    logic [5:0]      lead, ex1, ex2, ex3;
    logic [6:0]      ex5;
    logic [28:0]     log_q;
    logic [15:0]     fr3;
    logic [26:0]     gm;
    logic [17:0]     gb;
    logic [23:0]     gl, lmem [32], lq;
    always_comb begin
        lead = '0;
        for (int i = 0; i < 51; i++) if (en[i]) lead = 6'(i);
    end
    always_ff @(posedge clk) begin
        gv <= {gv[4:1], ev}; gi <= {gi[4:1], ei};
        en1 <= en; ex1 <= lead;
        sh2 <= en1 << (6'd50 - ex1); ex2 <= ex1;
        log_q <= log_rom[sh2[49:42]]; fr3 <= sh2[41:26]; ex3 <= ex2;
        gm <= $signed({1'b0, log_q[10:0]}) * $signed({1'b0, fr3}); gb <= log_q[28:11]; ex5 <= 7'(ex3) + {2'b00, rs, 1'b0};
        gl <= ex5 < 7'd32 ? '0 : {6'(ex5 - 7'd32), 18'd0} + 24'(gb) + 24'((gm + 27'd32768) >> 16);
        if (gv[5]) lmem[gi[5]] <= gl;
        lq <= lmem[bcnt[4:0]];
    end

    // ---------------------------------------------------------------- DCT and output
    logic signed [24:0] dq;
    logic signed [49:0] dm;
    logic signed [51:0] acc;
    logic               df1, df2;
    always_ff @(posedge clk) begin
        dq  <= dct_rom[dct_a];
        df1 <= bcnt == '0; df2 <= df1;
        dm  <= $signed({1'b0, lq}) * dq;
        if (bcnt <= 9'd27) acc <= df2 ? 52'(dm) : acc + 52'(dm);
        if (rst) out_valid <= 1'b0;
        else if (dct_done || end_beat) out_valid <= 1'b1;
        else if (out_ready) out_valid <= 1'b0;
        if (dct_done || end_beat) begin
            out_end  <= end_beat;
            out_idx  <= end_beat ? 4'd0 : ci;
            out_data <= end_beat ? frames : 24'((acc + 52'sd134217728) >>> 28);
        end
    end
endmodule
