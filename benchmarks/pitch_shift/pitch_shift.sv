// pitch_shift: phase-vocoder pitch shifter for many voices, time-shared, one hop of samples at a time.
//
// Every voice is a stream of 16-bit samples cut into blocks of HOP = N/OSAMP. Each block completes a
// frame of the last N samples of its voice, and the frame goes through
//   ps_frame_in   sample history of all voices, Hann window
//   ps_fft4       forward FFT of N points, radix-4, in place, two buffers of four banks
//   ps_spectrum   bins 0..N/2-1 to magnitude and phase (ps_cordic); the phase advance since the previous
//                 frame gives the frequency within the bin; bin k moves to bin round(k*ratio) and its phase
//                 advance is multiplied by ratio; one phase accumulator per voice and output bin; back to
//                 rectangular form with a sine table
//   ps_fft4       inverse FFT, same engine
//   ps_ola        Hann window again and overlap-add; the HOP samples no later frame reaches leave
// The duration does not change. Formants move with the pitch.
//
// Interface (synchronous, active-high reset)
//   in_valid/in_ready, in_data   samples; exactly HOP consecutive samples of one voice form a block.
//                      in_voice, in_ratio and in_restart are taken with the first sample of a block and
//                      ignored with the others. Voices may follow each other in any order;
//                      in_voice must be below VOICES.
//     in_ratio         output pitch / input pitch, unsigned, 14 fraction bits, limited to 0.5 .. 2.0; applies
//                      to the frame this block completes and may change with every block.
//     in_restart       the voice starts anew: earlier samples count as zero, phases and output history are
//                      forgotten. The first block of a voice after reset always restarts it.
//   out_valid/out_ready, out_data, out_voice, out_last, out_clip
//                      one block of HOP samples per input block, in the same order; out_last marks the last
//                      sample of a block, out_clip a sample limited to the 16-bit range. The outputs hold while
//                      out_valid is high and out_ready low.
// Output block b of a voice (counted from its restart) is the time interval of input block b - (OSAMP-1),
// so the delay is N - HOP samples and the first OSAMP-1 blocks are the fade-in of the first frames. To
// get the end of a voice out, send OSAMP-1 blocks of zeros.
//
// Timing: in_ready is low for max(VOICES, N/4) clocks after reset, and between the last sample of a block and
// the moment its frame starts to load. With F = S*N/4 + 9*(S-1) clocks for one FFT, S = log4(N),
//   full load       two frames every 1.5*N + F + 60 clocks (1456 clocks per frame with the defaults, so 128 voices
//                   at 48 kHz need 140 MHz)
//   single block    the first output sample is valid 1.5*N + 2*F + 87 clocks after the last input sample was taken
// A restart waits until the spectrum unit is empty and then takes N/2 clocks more. A full output buffer (four
// blocks) stops the frames behind it.
//
// Number formats: a windowed sample has 1 fraction bit; the forward FFT does not scale and cannot overflow
// in 16 + log2(N) bits. The inverse FFT has one bit more, because two bins can add up, and divides by 4 in its first two steps only, which leaves
// 2*log4(N) - 4 fraction bits relative to the output sample. Phases are fractions of a turn, 18 bits.
// Twiddle factors have 16 fraction bits. Rounding is to nearest, ties toward plus infinity.
// With ratio = 1.0 the output is the delayed input within a few LSB, apart from content at half the sample
// rate: bin N/2 is not processed.
// At other ratios the level of a steady tone depends on where its bins land: 0.5 to 0.9 of the input level is
// typical, a property of moving bins one by one. What else comes out with a tone moved up an octave has an RMS value,
// relative to the level of the tone, of up to 11% with OSAMP = 4, below 1% with OSAMP = 8 and below 0.1% with
// OSAMP = 16. With OSAMP = 4 the envelope moves by about 40% peak to peak.
//
// Parameters: N = 64, 256 or 1024; OSAMP = 4, 8 or 16 with N/OSAMP >= 4; VOICES >= 2.

package ps_pkg;
    // sine and cosine of x (radians, 30 fraction bits, 0..pi/4) by Taylor series, 30 fraction bits
    function automatic longint tay(input longint x, input bit cosine);
        longint t, s;
        t = cosine ? 64'sd1073741824 : x; s = t;
        for (int i = cosine ? 1 : 2; i < 13; i += 2) begin
            t = -((((t * x) >>> 30) * x) >>> 30) / (i * (i + 1));
            s += t;
        end
        tay = s;
    endfunction
    // sin(2 pi k / m), 30 fraction bits, m a multiple of 8, k >= 0
    function automatic longint tsin(input int k, input int m);
        int o, r;
        longint x, v;
        o = (k % m) / (m / 8); r = k % (m / 8);
        if (o % 2 == 1) r = m / 8 - r;                      // distance to the nearest axis
        x = (64'sd6746518852 * r + m / 2) / m;              // 2 pi
        v = tay(x, (o % 4 == 1) || (o % 4 == 2));
        tsin = (o >= 4) ? -v : v;
    endfunction
    function automatic longint tcos(input int k, input int m);
        tcos = tsin(k + m / 4, m);
    endfunction
endpackage

// Simple dual-port memory, one clock of read latency.
module ps_ram #(parameter int D = 256, W = 54) (
    input  logic                 clk,
    input  logic                 we,
    input  logic [$clog2(D)-1:0] wa,
    input  logic [W-1:0]         wd,
    input  logic [$clog2(D)-1:0] ra,
    output logic [W-1:0]         rd
);
    logic [W-1:0] mem [0:D-1];
    always_ff @(posedge clk) begin
        if (we) mem[wa] <= wd;
        rd <= mem[ra];
    end
endmodule

// Complex times twiddle factor (16 fraction bits), rounded. The caller registers a and w; 3 clocks.
module ps_cmul #(parameter int DW = 27) (
    input  logic                 clk,
    input  logic signed [DW-1:0] ar, ai,
    input  logic signed [17:0]   wr, wi,
    output logic signed [DW-1:0] pr, pi
);
    localparam int PW = DW + 18;
    localparam logic signed [PW:0] HALF = 32768;
    logic signed [PW-1:0] rr, ii, ri, ir;
    logic signed [PW:0]   sr, si;
    wire  signed [PW:0]   tr = sr + HALF, ti = si + HALF;
    always_ff @(posedge clk) begin
        rr <= ar * wr; ii <= ai * wi; ri <= ar * wi; ir <= ai * wr;
        sr <= (PW+1)'(rr) - (PW+1)'(ii);
        si <= (PW+1)'(ri) + (PW+1)'(ir);
        pr <= tr[16 +: DW];
        pi <= ti[16 +: DW];
    end
endmodule

// ---------------------------------------------------------------------------------------------
// Radix-4 FFT, decimation in frequency, in place. Two buffers: one computes while the other is unloaded
// and loaded again. Index i lies in bank (sum of its base-4 digits) mod 4 at address i/4, so the four
// inputs of every butterfly come from four different banks. A caller asks ld_avail / ul_avail, reserves
// the buffer ld_sel / ul_sel with ld_start / ul_start, then transfers in any order and marks the
// end with ld_last / ul_last. With INV the unload leaves zeros behind, so only nonzero bins need loading.
// ---------------------------------------------------------------------------------------------
module ps_fft4 import ps_pkg::*; #(parameter int N = 1024, DW = 27, bit INV = 1'b0) (
    input  logic                 clk, rst,
    output logic                 init_busy,
    output logic                 ld_avail, ld_sel,
    input  logic                 ld_start,
    input  logic                 ld_we, ld_last, ld_buf,
    input  logic [$clog2(N)-1:0] ld_idx,
    input  logic signed [DW-1:0] ld_r, ld_i,
    output logic                 ul_avail, ul_sel,
    input  logic                 ul_start,
    input  logic                 ul_re, ul_last, ul_buf,
    input  logic [$clog2(N)-1:0] ul_idx,        // natural order
    output logic signed [DW-1:0] ul_r, ul_i     // 3 clocks after ul_re
);
    localparam int LN = $clog2(N), S = LN / 2, AW = LN - 2, GAP = 9, LAT = 11;

    function automatic logic [1:0] bank_of(input logic [LN-1:0] i);
        bank_of = '0;
        for (int d = 0; d < S; d++) bank_of += i[2*d +: 2];
    endfunction

    // --- buffer states ---
    typedef enum logic [2:0] {FREE, LOAD, FULL, COMP, DONE, UNLD} st_t;
    st_t [1:0]  st;
    logic       lp, up, cp;                     // next buffer to load, unload, compute
    logic       run, fin;
    logic [2:0] ldl, ldb, ull, ulb;             // end markers, behind the last memory access
    assign ld_avail = (st[lp] == FREE) && !init_busy;
    assign ul_avail = (st[up] == DONE);
    assign ld_sel = lp;
    assign ul_sel = up;
    wire cstart = !run && (st[cp] == FULL);
    always_ff @(posedge clk) begin
        ldl <= {ldl[1:0], ld_last}; ldb <= {ldb[1:0], ld_buf};
        ull <= {ull[1:0], ul_last}; ulb <= {ulb[1:0], ul_buf};
        if (ld_start) begin st[lp] <= LOAD; lp <= !lp; end
        if (ldl[2])   st[ldb[2]] <= FULL;
        if (cstart)   st[cp] <= COMP;
        if (fin)      begin st[cp] <= DONE; cp <= !cp; end
        if (ul_start) begin st[up] <= UNLD; up <= !up; end
        if (ull[2])   st[ulb[2]] <= FREE;
        if (rst) begin
            st <= {FREE, FREE}; lp <= 1'b0; up <= 1'b0; cp <= 1'b0; ldl <= '0; ull <= '0;
        end
    end

    // --- sequencer: S steps of N/4 butterflies, GAP idle clocks between steps ---
    logic [$clog2(S)-1:0] s;
    logic [AW-1:0]        j;
    logic [3:0]           w;
    logic                 iss;                  // a butterfly is issued
    assign fin = run && !iss && (int'(s) == S-1) && (w == 4'(LAT));
    always_ff @(posedge clk) begin
        if (cstart) begin run <= 1'b1; iss <= 1'b1; s <= '0; j <= '0; end
        else if (run && iss) begin
            j <= j + 1'b1; w <= 4'd1;
            if (&j) iss <= 1'b0;
        end else if (run) begin
            w <= w + 1'b1;
            if (int'(s) == S-1) begin if (fin) run <= 1'b0; end
            else if (w == 4'(GAP)) begin iss <= 1'b1; s <= s + 1'b1; end
        end
        if (rst) begin run <= 1'b0; iss <= 1'b0; end
    end

    // --- butterfly index: digit p = S-1-s of the index is the leg, the others come from j ---
    logic [S-1:0][LN-1:0] ix;                   // with leg digit 0, for each step
    logic [S-1:0][AW-1:0] ex, lm;               // twiddle index; address bits that carry the leg
    for (genvar g = 0; g < S; g++) begin : g_ix
        localparam int P = 2 * (S - 1 - g);     // bits below the leg digit
        always_comb begin
            ix[g] = '0; lm[g] = '0;
            for (int b = 0; b < AW; b++) ix[g][b < P ? b : b + 2] = j[b];
            if (P > 0) lm[g][(P > 0 ? P - 2 : 0) +: 2] = 2'b11;
            ex[g] = AW'(j << (2 * g));
        end
    end
    logic [LN-1:0] i1;
    logic [AW-1:0] e1, m1;
    logic          z1;
    logic [LAT-1:1] cv, cz;                     // valid; first two steps
    logic [10:2][1:0]    cb;                    // bank of leg 0
    logic [5:2][AW-1:0]  ce;
    logic [3:0][AW-1:0]  ca2;                   // address for each bank
    logic [10:3][3:0][AW-1:0] ca;
    wire  [1:0] b1 = bank_of(i1);
    always_ff @(posedge clk) begin
        i1 <= ix[s]; e1 <= ex[s]; m1 <= lm[s];
        cv <= {cv[LAT-2:1], run && iss};
        cz <= {cz[LAT-2:1], INV && (int'(s) < 2)};
        cb <= {cb[9:2], b1};
        ce <= {ce[4:2], e1};
        ca <= {ca[9:3], ca2};
        if (rst) cv <= '0;
    end

    // --- memories ---
    logic [LN-1:0] uix;
    always_comb for (int d = 0; d < S; d++) uix[2*d +: 2] = ul_idx[2*(S-1-d) +: 2];
    wire  [1:0]    ub = bank_of(uix), lb = bank_of(ld_idx);
    logic [1:0]    ub1, ub2;
    logic          uf1, uf2, ur1;
    logic [AW-1:0] ua1;
    logic          csel;                        // buffer being computed, constant during a run
    logic [AW:0]   ini;                         // clears the buffers after reset, INV only
    assign init_busy = INV && !ini[AW];
    always_ff @(posedge clk) begin
        ub1 <= ub; ub2 <= ub1; uf1 <= ul_buf; uf2 <= uf1; ur1 <= ul_re; ua1 <= uix[LN-1:2];
        if (cstart) csel <= cp;
        if (!ini[AW]) ini <= ini + 1'b1;
        if (rst) begin ini <= '0; ur1 <= 1'b0; end
    end
    always_ff @(posedge clk)
        for (int k = 0; k < 4; k++) ca2[k] <= i1[LN-1:2] | (m1 & {AW/2{2'(k) - b1}});
    logic [3:0][2*DW-1:0] wbk;                  // results by bank
    logic [7:0][2*DW-1:0] q;                    // {buffer, bank}
    for (genvar b = 0; b < 2; b++) begin : g_buf
        for (genvar k = 0; k < 4; k++) begin : g_bank
            logic            we;
            logic [AW-1:0]   wa, ra;
            logic [2*DW-1:0] wd, rd;
            wire  comp = cv[2] && (csel == 1'(b));
            wire  cw   = cv[10] && (csel == 1'(b));
            wire  lw   = ld_we && (ld_buf == 1'(b)) && (lb == 2'(k));
            wire  zw   = INV && ur1 && (uf1 == 1'(b)) && (ub1 == 2'(k));
            always_ff @(posedge clk) begin
                we <= cw || lw || zw || init_busy;
                wa <= cw ? ca[10][k] : lw ? ld_idx[LN-1:2] : zw ? ua1 : ini[AW-1:0];
                wd <= cw ? wbk[k] : lw ? {ld_i, ld_r} : '0;
            end
            assign ra = comp ? ca2[k] : ua1;
            ps_ram #(.D(N/4), .W(2*DW)) u_ram (.clk, .we, .wa, .wd, .ra, .rd);
        end
    end
    assign q = {g_buf[1].g_bank[3].rd, g_buf[1].g_bank[2].rd, g_buf[1].g_bank[1].rd, g_buf[1].g_bank[0].rd,
                g_buf[0].g_bank[3].rd, g_buf[0].g_bank[2].rd, g_buf[0].g_bank[1].rd, g_buf[0].g_bank[0].rd};
    wire [2*DW-1:0] uq = q[{uf2, ub2}];
    always_ff @(posedge clk) {ul_i, ul_r} <= uq;

    // --- butterfly: legs in stage 4, half sums in 5, results in 6, scaled in 7 ---
    wire  [1:0]           c3 = cb[3], c10 = cb[10];     // bank of leg 0, on reading and on writing
    wire  [2*DW-1:0]      l0 = q[{csel, c3}], l1 = q[{csel, 2'(c3 + 2'd1)}],
                          l2 = q[{csel, 2'(c3 + 2'd2)}], l3 = q[{csel, 2'(c3 + 2'd3)}];
    logic signed [DW-1:0] a0r, a0i, a1r, a1i, a2r, a2i, a3r, a3i;
    logic signed [DW:0]   s0r, s0i, s1r, s1i, d0r, d0i, d1r, d1i;
    logic signed [DW+1:0] y0r, y0i, y1r, y1i, y2r, y2i, y3r, y3i;       // y1, y3 are swapped for INV
    localparam logic signed [DW+1:0] TWO = 2;
    wire  signed [DW+1:0] h0r = y0r + TWO, h0i = y0i + TWO, h1r = y1r + TWO, h1i = y1i + TWO,
                          h2r = y2r + TWO, h2i = y2i + TWO, h3r = y3r + TWO, h3i = y3i + TWO;
    logic signed [DW-1:0] z0r, z0i, z1r, z1i, z2r, z2i, z3r, z3i;
    always_ff @(posedge clk) begin
        {a0i, a0r} <= l0; {a1i, a1r} <= l1; {a2i, a2r} <= l2; {a3i, a3r} <= l3;
        s0r <= a0r + a2r; s0i <= a0i + a2i; d0r <= a0r - a2r; d0i <= a0i - a2i;
        s1r <= a1r + a3r; s1i <= a1i + a3i; d1r <= a1r - a3r; d1i <= a1i - a3i;
        y0r <= s0r + s1r; y0i <= s0i + s1i; y2r <= s0r - s1r; y2i <= s0i - s1i;
        y1r <= d0r + d1i; y1i <= d0i - d1r; y3r <= d0r - d1i; y3i <= d0i + d1r;
        if (cz[6]) begin
            z0r <= h0r[DW+1:2]; z0i <= h0i[DW+1:2]; z1r <= h1r[DW+1:2]; z1i <= h1i[DW+1:2];
            z2r <= h2r[DW+1:2]; z2i <= h2i[DW+1:2]; z3r <= h3r[DW+1:2]; z3i <= h3i[DW+1:2];
        end else begin
            z0r <= y0r[DW-1:0]; z0i <= y0i[DW-1:0]; z1r <= y1r[DW-1:0]; z1i <= y1i[DW-1:0];
            z2r <= y2r[DW-1:0]; z2i <= y2i[DW-1:0]; z3r <= y3r[DW-1:0]; z3i <= y3i[DW-1:0];
        end
    end
    wire  [3:0][2*DW-1:0] zz = INV ? {z1i, z1r, z2i, z2r, z3i, z3r, z0i, z0r} : {z3i, z3r, z2i, z2r, z1i, z1r, z0i, z0r};

    // --- twiddle factors exp(-+2 pi j m e / N) and products, stage 10 ---
    logic [3:0][2*DW-1:0] pz;
    logic [2:0][2*DW-1:0] z0d;
    always_ff @(posedge clk) z0d <= {z0d[1:0], zz[0]};
    assign pz = {g_tw[3].p, g_tw[2].p, g_tw[1].p, z0d[2]};
    for (genvar m = 1; m < 4; m++) begin : g_tw
        logic [35:0] rom [0:N/4-1];
        logic [35:0] t6, t7;
        logic [2*DW-1:0] p;
        initial for (int k = 0; k < N/4; k++)
            rom[k] = {18'(((INV ? tsin(m * k, N) : -tsin(m * k, N)) + 8192) >>> 14), 18'((tcos(m * k, N) + 8192) >>> 14)};
        always_ff @(posedge clk) begin t6 <= rom[ce[5]]; t7 <= t6; end
        ps_cmul #(.DW(DW)) u_mul (.clk, .ar(zz[m][DW-1:0]), .ai(zz[m][2*DW-1:DW]), .wr(t7[17:0]), .wi(t7[35:18]),
                                  .pr(p[DW-1:0]), .pi(p[2*DW-1:DW]));
    end
    logic [3:0][1:0] lg;                        // leg that goes to bank k
    always_comb for (int k = 0; k < 4; k++) lg[k] = 2'(k) - c10;
    always_comb for (int k = 0; k < 4; k++) wbk[k] = pz[lg[k]];
endmodule

// ---------------------------------------------------------------------------------------------
// Input side: sample history (N samples per voice, a ring of OSAMP blocks), per-voice state, window.
// ---------------------------------------------------------------------------------------------
module ps_frame_in import ps_pkg::*; #(parameter int N = 1024, OSAMP = 16, VOICES = 128, DW = 26) (
    input  logic                       clk, rst, hold,
    input  logic                       in_valid,
    output logic                       in_ready,
    input  logic signed [15:0]         in_data,
    input  logic [$clog2(VOICES)-1:0]  in_voice,
    input  logic [15:0]                in_ratio,
    input  logic                       in_restart,
    input  logic                       ld_avail, ld_sel,
    output logic                       ld_start,
    output logic [$clog2(VOICES)-1:0]  f_voice,     // of the frame that starts with ld_start
    output logic [$clog2(OSAMP)-1:0]   f_base,      // its oldest block in the ring
    output logic [15:0]                f_ratio,
    output logic                       f_first,     // first frame of the voice
    output logic                       ld_we, ld_last, ld_buf,
    output logic [$clog2(N)-1:0]       ld_idx,
    output logic signed [DW-1:0]       ld_r
);
    localparam int LN = $clog2(N), LO = $clog2(OSAMP), LH = LN - LO, VW = $clog2(VOICES);
    // --- blocks in ---
    logic            full;                      // a complete block waits for its frame to start
    logic [LH-1:0]   h, h1;
    logic            v1, pend;
    logic [15:0]     d1;
    logic            rs;
    logic [VW:0]     ini;                       // clears the state memory after reset
    logic            clearing;
    logic [2*LO:0]   sq;                        // {seen, age, ring position of the next block}
    logic [LO-1:0]   age, pos, ager, posr;
    wire  take  = in_valid && in_ready;
    wire  st_we = v1 && (h1 == '0);
    assign in_ready = !full && !clearing && !hold;
    assign age = (h1 == '0) ? ((sq[2*LO] && !rs) ? sq[LO +: LO] : '0) : ager;    // earlier blocks, at most OSAMP-1
    // a restart keeps the ring position: the previous frame of the voice may still be read from the other blocks
    assign pos = (h1 == '0) ? (sq[2*LO] ? sq[0 +: LO] : '0) : posr;
    ps_ram #(.D(1 << VW), .W(2*LO+1)) u_state (
        .clk, .we(clearing || st_we), .wa(clearing ? ini[VW-1:0] : f_voice),
        .wd(clearing ? '0 : {1'b1, (&age) ? age : age + 1'b1, pos + 1'b1}), .ra(in_voice), .rd(sq));
    always_ff @(posedge clk) begin
        v1 <= take; d1 <= in_data; h1 <= h;
        if (take) begin
            h <= h + 1'b1;
            if (h == '0) begin
                f_voice <= in_voice; rs <= in_restart;
                f_ratio <= (in_ratio < 16'd8192) ? 16'd8192 : (in_ratio > 16'd32768) ? 16'd32768 : in_ratio;
            end
            if (&h) full <= 1'b1;
        end
        if (v1 && h1 == '0) begin ager <= age; posr <= pos; end
        pend <= (pend || (v1 && (&h1))) && !ld_start;
        if (ld_start) full <= 1'b0;
        if (clearing) begin
            ini <= ini + 1'b1;
            if (int'(ini) == VOICES - 1) clearing <= 1'b0;
        end
        if (rst) begin h <= '0; v1 <= 1'b0; full <= 1'b0; pend <= 1'b0; ini <= '0; clearing <= 1'b1; end
    end
    assign f_base  = posr + 1'b1;
    assign f_first = (ager == '0);

    // --- frame out: N reads, oldest sample first ---
    logic              rd;
    logic [LN-1:0]     n;
    logic [VW-1:0]     rv;
    logic [LO-1:0]     rb, ra;
    logic              rf;
    assign ld_start = pend && ld_avail && !rd;
    wire  [LO-1:0]     blk = n[LN-1 -: LO];
    logic [15:0]       xq;
    logic [16:0]       win [0:N-1];
    initial for (int i = 0; i < N; i++) win[i] = 17'((64'sd1073741824 - tcos(i, N) + 16384) >>> 15);
    logic [16:0]        w1;
    logic signed [17:0] w2;
    logic signed [15:0] x2;
    logic signed [33:0] p3;
    wire  signed [33:0] p3h = p3 + 34'sd16384;
    logic [4:1]         rv4, rl4, rf4;
    logic               live;
    logic [4:1][LN-1:0] n4;
    ps_ram #(.D(N << VW), .W(16)) u_hist (
        .clk, .we(v1), .wa({f_voice, pos, h1}), .wd(d1), .ra({rv, LO'(rb + blk), n[LH-1:0]}), .rd(xq));
    always_ff @(posedge clk) begin
        if (ld_start) begin
            rd <= 1'b1; n <= '0; rv <= f_voice; rb <= f_base; ra <= ager; rf <= ld_sel;
        end else if (rd) begin
            n <= n + 1'b1;
            if (&n) rd <= 1'b0;
        end
        w1 <= win[n]; live <= (blk >= LO'(~ra));                // block numbers below OSAMP-1-age: nothing yet
        x2 <= live ? xq : '0; w2 <= {1'b0, w1};
        p3 <= x2 * w2;
        ld_r <= DW'($signed(p3h[33:15]));
        rv4 <= {rv4[3:1], rd}; rl4 <= {rl4[3:1], rd && (&n)}; rf4 <= {rf4[3:1], rf}; n4 <= {n4[3:1], n};
        if (rst) begin rd <= 1'b0; rv4 <= '0; rl4 <= '0; end
    end
    assign ld_we = rv4[4]; assign ld_last = rl4[4]; assign ld_buf = rf4[4]; assign ld_idx = n4[4];
endmodule

// ---------------------------------------------------------------------------------------------
// Rectangular to polar: 18 vectoring steps after a half-turn into the right half plane. 20 clocks.
// mag = |x + jy| * 1.6467603 / 4, ph in 2^-18 turns.
// ---------------------------------------------------------------------------------------------
module ps_cordic #(parameter int DW = 26) (
    input  logic                 clk,
    input  logic signed [DW-1:0] x, y,
    output logic [DW-3:0]        mag,
    output logic [17:0]          ph
);
    localparam int IT = 18, W = DW + 3;         // two guard bits below, one above for the gain
    // atan(2^-i) in 2^-22 turns
    localparam logic [IT*20-1:0] ATAN = {20'd5, 20'd10, 20'd20, 20'd41, 20'd81, 20'd163, 20'd326, 20'd652,
        20'd1304, 20'd2608, 20'd5215, 20'd10430, 20'd20854, 20'd41667, 20'd83012, 20'd163534,
        20'd309505, 20'd524288};
    for (genvar i = 0; i <= IT; i++) begin : g_it
        logic signed [W-1:0] cx, cy;            // after i steps
        logic [21:0]         cz;
        if (i == 0) begin : g_0
            always_ff @(posedge clk) begin
                cx <= W'({(x[DW-1] ? -(DW+1)'(x) : (DW+1)'(x)), 2'b00});
                cy <= W'({(x[DW-1] ? -(DW+1)'(y) : (DW+1)'(y)), 2'b00});
                cz <= {x[DW-1], 21'd0};
            end
        end else begin : g_n
            localparam logic [21:0] A = 22'(ATAN[20*(i-1) +: 20]);
            wire signed [W-1:0] xi = g_it[i-1].cx, yi = g_it[i-1].cy;
            wire        [21:0]  zi = g_it[i-1].cz;
            wire signed [W-1:0] xs = xi >>> (i - 1), ys = yi >>> (i - 1);
            always_ff @(posedge clk) begin
                cx <= yi[W-1] ? xi - ys : xi + ys;
                cy <= yi[W-1] ? yi + xs : yi - xs;
                cz <= yi[W-1] ? zi - A : zi + A;
            end
        end
    end
    wire [W-1:0] mr = g_it[IT].cx + W'(8);
    wire [21:0]  zr = g_it[IT].cz + 22'd8;
    always_ff @(posedge clk) begin
        mag <= mr[4 +: DW-2];
        ph  <= zr[21:4];
    end
endmodule

// ---------------------------------------------------------------------------------------------
// Spectrum: unloads bins 0..N/2-1 of a frame, one per clock, and loads the shifted bins.
// ---------------------------------------------------------------------------------------------
module ps_spectrum import ps_pkg::*; #(parameter int N = 1024, OSAMP = 16, VOICES = 128, DF = 26, DW = 27) (
    input  logic                       clk, rst,
    input  logic                       ul_avail, ul_sel,
    output logic                       start,           // takes the frame ul_sel, fills the buffer ld_sel
    input  logic [$clog2(VOICES)-1:0]  f_voice,         // of the frame ul_sel
    input  logic [15:0]                f_ratio,
    input  logic                       f_first,
    output logic                       ul_re, ul_last, ul_buf,
    output logic [$clog2(N)-1:0]       ul_idx,
    input  logic signed [DF-1:0]       ul_r, ul_i,
    input  logic                       ld_avail, ld_sel,
    output logic                       ld_we, ld_last, ld_buf,
    output logic [$clog2(N)-1:0]       ld_idx,
    output logic signed [DW-1:0]       ld_r, ld_i
);
    localparam int LN = $clog2(N), KW = LN - 1, LO = $clog2(OSAMP), VW = $clog2(VOICES), MW = DF - 2;
    localparam int FW = KW - LO + 20;           // frequency in turns per hop, signed, 18 fraction bits
    // --- control: a first frame waits for an empty pipeline and clears the phases of its voice ---
    typedef enum logic [1:0] {IDLE, WIPE, GO} ct_t;
    ct_t              ct;
    logic [KW-1:0]    k;
    logic [1:0]       active;                   // frames in the pipeline
    logic [VW-1:0]    fv;
    logic [1:0][VW-1:0] voice;                  // by inverse buffer, which travels with the data
    logic [1:0][15:0]   ratio;
    logic             fb, ib;
    assign start = (ct == IDLE) && ul_avail && ld_avail && (!f_first || active == '0);
    wire   wipe = (ct == WIPE);
    assign ul_re = (ct == GO);
    assign ul_last = (ct == GO) && (&k);
    assign ul_buf = fb;
    assign ul_idx = {1'b0, k};
    always_ff @(posedge clk) begin
        if (start) begin
            ct <= f_first ? WIPE : GO;
            k <= '0; fb <= ul_sel; ib <= ld_sel; fv <= f_voice;
            voice[ld_sel] <= f_voice; ratio[ld_sel] <= f_ratio;
        end else if (ct != IDLE) begin
            k <= k + 1'b1;
            if (&k) ct <= (ct == WIPE) ? GO : IDLE;
        end
        active <= active + 2'(start) - 2'(ld_last);
        if (rst) begin ct <= IDLE; active <= '0; end
    end

    // --- to polar; 23 clocks from ul_re to stage a ---
    localparam int LA = 23;
    logic [LA:1]         va, la, ba;
    logic [LA:1][KW-1:0] ka;
    logic [MW-1:0]       maga;
    logic [17:0]         pha;
    ps_cordic #(.DW(DF)) u_pol (.clk, .x(ul_r), .y(ul_i), .mag(maga), .ph(pha));
    always_ff @(posedge clk) begin
        va <= {va[LA-1:1], ul_re}; la <= {la[LA-1:1], ul_last}; ba <= {ba[LA-1:1], ib}; ka <= {ka[LA-1:1], k};
        if (rst) begin va <= '0; la <= '0; end
    end

    // --- b..g: phase advance, frequency, times ratio ---
    logic [5:0]          vp, lp, bp;            // stage b = 0 .. h = 5
    logic [5:0][KW-1:0]  kp;
    logic [5:0][MW-1:0]  mp;
    logic [17:0]         phb, oldb, dphc, devd;
    logic signed [FW-1:0] fe;
    logic signed [16:0]   re;
    logic [KW-1:0]        kme;
    logic signed [FW+16:0] pfg;
    logic [KW+15:0]        pkg;
    logic [17:0]           advh;
    logic [KW+1:0]         kh;
    wire  [FW-1:0]         turn = FW'(kp[2]) << (18 - LO);     // bin centre, k/OSAMP turns per hop
    wire  [17:0]           cenc = 18'(kp[1]) << (18 - LO);
    wire  signed [FW+16:0] pfr = pfg + (FW+17)'(8192);
    wire  [KW+15:0]        pkr = pkg + (KW+16)'(8192);
    ps_ram #(.D((N/2) << VW), .W(18)) u_last (
        .clk, .we(vp[0] || wipe), .wa(wipe ? {fv, k} : {voice[bp[0]], kp[0]}), .wd(wipe ? 18'd0 : phb),
        .ra({voice[ba[LA]], ka[LA]}), .rd(oldb));
    always_ff @(posedge clk) begin
        vp <= {vp[4:0], va[LA]}; lp <= {lp[4:0], la[LA]}; bp <= {bp[4:0], ba[LA]};
        kp <= {kp[4:0], ka[LA]}; mp <= {mp[4:0], maga};
        phb  <= pha;
        dphc <= phb - oldb;
        devd <= dphc - cenc;                                    // wraps to -1/2 .. 1/2 turn
        fe   <= turn + FW'($signed(devd));
        re   <= {1'b0, ratio[bp[2]]}; kme <= kp[2];
        pfg  <= fe * re;
        pkg  <= kme * re[15:0];
        advh <= pfr[14 +: 18];
        kh   <= pkr[14 +: KW+2];
        if (rst) begin vp <= '0; lp <= '0; end
    end

    // --- merge: at most two neighbours fall on one output bin (ratio >= 1/2) ---
    logic           hv, hb, fl;                 // an item waits; flush after the last bin
    logic [KW-1:0]  hk;
    logic [MW-1:0]  hm;
    logic [17:0]    ha;
    logic           vm, lm, bm;
    logic [KW-1:0]  km;
    logic [MW-1:0]  mm;
    logic [17:0]    am;
    wire  nv   = vp[5] && (kh[KW+1:KW] == '0);  // bins moved beyond N/2 are dropped
    wire  same = nv && hv && (kh[KW-1:0] == hk);
    always_ff @(posedge clk) begin
        fl <= lp[5];
        vm <= hv && (nv || fl); lm <= fl; bm <= hb;
        km <= hk;
        mm <= same ? hm + mp[5] : hm;
        am <= (same && mp[5] > hm) ? advh : ha;
        if (nv && !same) begin hk <= kh[KW-1:0]; hm <= mp[5]; ha <= advh; end
        if (vp[5]) hb <= bp[5];
        hv <= nv ? !same : (hv && !fl);
        if (rst) begin hv <= 1'b0; vm <= 1'b0; fl <= 1'b0; lm <= 1'b0; end
    end

    // --- accumulate the phase ---
    logic [8:0]         vq, lq, bq;             // stage n = 0 ..
    logic [8:0][KW-1:0] kq;
    logic [5:0][MW-1:0] mq;
    logic [17:0]        oldn, an, ps;
    ps_ram #(.D((N/2) << VW), .W(18)) u_sum (
        .clk, .we(vq[1] || wipe), .wa(wipe ? {fv, k} : {voice[bq[1]], kq[1]}), .wd(wipe ? 18'd0 : ps),
        .ra({voice[bm], km}), .rd(oldn));

    // --- to rectangular: table of A sin at (i+1/2)/4096 turns, A = 2^17/1.6467603, and first-order correction ---
    localparam longint AMP = 64'sd79594;
    logic [17:0] tab [0:1023];
    initial for (int i = 0; i < 1024; i++) tab[i] = 18'((AMP * tsin(2*i + 1, 8192) + 64'sd536870912) >>> 30);
    logic signed [17:0] s2, c2, s3, c3, s4, c4, s5, c5, s6, c6;
    logic [1:0]         q2, q3, q4, q5;
    logic signed [5:0]  d2;
    logic signed [13:0] d3;
    logic signed [31:0] cd4, sd4;
    wire  signed [31:0] cdr = cd4 + 32'sd4194304, sdr = sd4 + 32'sd4194304;
    logic signed [MW:0] m6;
    logic signed [MW+18:0] pr7, pi7;
    // bin 0 stands for itself only, every other bin also for its mirror image
    wire  signed [MW+18:0] pr7r = pr7 + ((kq[7] == '0) ? (MW+19)'(32768) : (MW+19)'(16384));
    wire  signed [MW+18:0] pi7r = pi7 + ((kq[7] == '0) ? (MW+19)'(32768) : (MW+19)'(16384));
    always_ff @(posedge clk) begin
        vq <= {vq[7:0], vm}; lq <= {lq[7:0], lm}; bq <= {bq[7:0], bm};
        kq <= {kq[7:0], km}; mq <= {mq[4:0], mm};
        an <= am;
        ps <= oldn + an;                                                // stage 1
        s2 <= tab[ps[15:6]]; c2 <= tab[~ps[15:6]]; q2 <= ps[17:16];
        d2 <= {~ps[5], ps[4:0]};                                        // offset from the table point
        s3 <= s2; c3 <= c2; q3 <= q2;
        d3 <= (14'(d2) <<< 7) + (14'(d2) <<< 6) + (14'(d2) <<< 3) + 14'(d2);    // 201 = 2 pi * 2^5
        s4 <= s3; c4 <= c3; q4 <= q3;
        cd4 <= c3 * d3; sd4 <= s3 * d3;
        s5 <= s4 + 18'(cdr >>> 23); c5 <= c4 - 18'(sdr >>> 23); q5 <= q4;
        case (q5)
        2'd0:    begin c6 <=  c5; s6 <=  s5; end
        2'd1:    begin c6 <= -s5; s6 <=  c5; end
        2'd2:    begin c6 <= -c5; s6 <= -s5; end
        default: begin c6 <=  s5; s6 <= -c5; end
        endcase
        m6  <= {1'b0, mq[5]};
        pr7 <= m6 * c6; pi7 <= m6 * s6;
        ld_r <= (kq[7] == '0) ? DW'(pr7r >>> 16) : DW'(pr7r >>> 15);
        ld_i <= (kq[7] == '0) ? DW'(pi7r >>> 16) : DW'(pi7r >>> 15);
        if (rst) begin vq <= '0; lq <= '0; end
    end
    assign ld_we = vq[8]; assign ld_last = lq[8]; assign ld_buf = bq[8]; assign ld_idx = {1'b0, kq[8]};
endmodule

// ---------------------------------------------------------------------------------------------
// Output side: window, overlap-add (4 fraction bits), output buffer of four blocks.
// ---------------------------------------------------------------------------------------------
module ps_ola import ps_pkg::*; #(parameter int N = 1024, OSAMP = 16, VOICES = 128, DW = 27) (
    input  logic                       clk, rst,
    input  logic                       ul_avail, ul_sel,
    output logic                       ul_start,
    input  logic [$clog2(VOICES)-1:0]  f_voice,         // of the frame ul_sel
    input  logic [$clog2(OSAMP)-1:0]   f_base,
    input  logic                       f_first,
    output logic                       ul_re, ul_last, ul_buf,
    output logic [$clog2(N)-1:0]       ul_idx,
    input  logic signed [DW-1:0]       ul_r,
    output logic                       out_valid,
    input  logic                       out_ready,
    output logic signed [15:0]         out_data,
    output logic [$clog2(VOICES)-1:0]  out_voice,
    output logic                       out_last, out_clip
);
    localparam int LN = $clog2(N), LO = $clog2(OSAMP), LH = LN - LO, VW = $clog2(VOICES);
    localparam int OW = 25;                             // 16 + 5 bits of headroom + 4 fraction bits
    localparam int SH = (LN - 4) + 17 + (LO - 2) - 4;
    logic              run, fb, first;
    logic [LN-1:0]     n;
    logic [VW-1:0]     v;
    logic [LO-1:0]     base;
    logic [LH+2:0]     occ;                             // output buffer places taken or reserved
    logic              fetch;
    assign ul_start = ul_avail && !run && (occ <= (LH+3)'(3 << LH));
    assign ul_re = run; assign ul_last = run && (&n); assign ul_buf = fb; assign ul_idx = n;
    // stages: 3 data from the engine, 4 product, 5 rounded product, 6 sum
    logic [5:1]          rp, fp;
    logic [5:1][LN-1:0]  np;
    logic [5:1][LO-1:0]  bp;
    logic [5:1][VW-1:0]  vp;
    logic [16:0]         win [0:N-1];
    initial for (int i = 0; i < N; i++) win[i] = 17'((64'sd1073741824 - tcos(i, N) + 12288) / 24576);
    logic [16:0]            w2;
    logic signed [17:0]     w3;
    logic signed [DW+17:0]  p4;
    wire  signed [DW+17:0]  p4r = p4 + ((DW+18)'(1) << (SH - 1));
    logic signed [OW-1:0]   x5, sum;
    logic [OW-1:0]          old;
    logic                   we6;
    logic [VW+LN-1:0]       wa6;
    ps_ram #(.D(N << VW), .W(OW)) u_acc (
        .clk, .we(we6), .wa(wa6), .wd(sum), .rd(old),
        .ra({vp[4], LO'(bp[4] + np[4][LN-1 -: LO]), np[4][LH-1:0]}));
    wire  fresh = fp[5] || (&np[5][LN-1 -: LO]);        // nothing there yet
    logic oe6;
    logic [VW-1:0] vo6;
    logic ob6;
    always_ff @(posedge clk) begin
        if (ul_start) begin
            run <= 1'b1; n <= '0; fb <= ul_sel; v <= f_voice; base <= f_base; first <= f_first;
        end else if (run) begin
            n <= n + 1'b1;
            if (&n) run <= 1'b0;
        end
        rp <= {rp[4:1], run}; fp <= {fp[4:1], first}; np <= {np[4:1], n}; bp <= {bp[4:1], base}; vp <= {vp[4:1], v};
        w2 <= win[np[1]]; w3 <= {1'b0, w2};
        p4 <= $signed(ul_r) * w3;
        x5 <= OW'(p4r >>> SH);
        sum <= x5 + (fresh ? '0 : $signed(old));
        we6 <= rp[5] && (np[5][LN-1 -: LO] != '0);
        oe6 <= rp[5] && (np[5][LN-1 -: LO] == '0);
        wa6 <= {vp[5], LO'(bp[5] + np[5][LN-1 -: LO]), np[5][LH-1:0]};
        vo6 <= vp[5]; ob6 <= (np[5][LH-1:0] == '0);
        if (rst) begin run <= 1'b0; rp <= '0; we6 <= 1'b0; oe6 <= 1'b0; end
    end

    // --- round, limit, buffer ---
    wire signed [OW-1:0] sr = (sum + OW'(8)) >>> 4;
    wire                 clip = (sr[OW-1:15] != {OW-15{sr[OW-1]}});
    logic                oe7;
    logic [16:0]         od7;
    logic [LH+1:0]       wp, rq;                        // {block, sample}
    logic [LH+2:0]       cnt;                           // samples that can be read
    logic [3:0][VW-1:0]  bv;                            // voice of each block
    logic [16:0]         obuf [0:(4 << LH)-1];
    assign fetch = (cnt != '0) && (!out_valid || out_ready);
    always_ff @(posedge clk) begin
        oe7 <= oe6; od7 <= {clip, clip ? {sr[OW-1], {15{~sr[OW-1]}}} : sr[15:0]};
        if (oe6 && ob6) bv[wp[LH+1:LH]] <= vo6;
        if (oe7) begin obuf[wp] <= od7; wp <= wp + 1'b1; end
        if (fetch) begin
            {out_clip, out_data} <= obuf[rq];
            out_voice <= bv[rq[LH+1:LH]]; out_last <= &rq[LH-1:0]; rq <= rq + 1'b1;
        end
        if (fetch) out_valid <= 1'b1; else if (out_ready) out_valid <= 1'b0;
        cnt <= cnt + (LH+3)'(oe7) - (LH+3)'(fetch);
        occ <= occ + (ul_start ? (LH+3)'(1 << LH) : '0) - (LH+3)'(fetch);
        if (rst) begin oe7 <= 1'b0; wp <= '0; rq <= '0; cnt <= '0; occ <= '0; out_valid <= 1'b0; end
    end
endmodule

// ---------------------------------------------------------------------------------------------
module pitch_shift #(
    parameter int N      = 1024,
    parameter int OSAMP  = 16,
    parameter int VOICES = 128
) (
    input  logic                       clk,
    input  logic                       rst,
    input  logic                       in_valid,
    output logic                       in_ready,
    input  logic signed [15:0]         in_data,
    input  logic [$clog2(VOICES)-1:0]  in_voice,
    input  logic [15:0]                in_ratio,
    input  logic                       in_restart,
    output logic                       out_valid,
    input  logic                       out_ready,
    output logic signed [15:0]         out_data,
    output logic [$clog2(VOICES)-1:0]  out_voice,
    output logic                       out_last,
    output logic                       out_clip
);
    localparam int LN = $clog2(N), LO = $clog2(OSAMP), VW = $clog2(VOICES), DF = 16 + LN, DW = DF + 1;
    // forward engine
    logic fl_av, fl_sel, fl_st, fl_we, fl_la, fl_bf, fu_av, fu_sel, fu_st, fu_re, fu_la, fu_bf;
    logic [LN-1:0] fl_ix, fu_ix;
    logic signed [DF-1:0] fl_r, fu_r, fu_i;
    // inverse engine
    logic il_av, il_sel, il_we, il_la, il_bf, iu_av, iu_sel, iu_st, iu_re, iu_la, iu_bf, ibusy;
    logic [LN-1:0] il_ix, iu_ix;
    logic signed [DW-1:0] il_r, il_i, iu_r;
    // what belongs to the frame in each buffer
    typedef struct packed {logic [VW-1:0] voice; logic [LO-1:0] base; logic first;} tag_t;
    tag_t             nt;
    tag_t [1:0]       ft, it;
    logic [15:0]      nr;
    logic [1:0][15:0] fr;
    always_ff @(posedge clk) begin
        if (fl_st) begin ft[fl_sel] <= nt; fr[fl_sel] <= nr; end
        if (fu_st) it[il_sel] <= ft[fu_sel];
    end

    ps_frame_in #(.N(N), .OSAMP(OSAMP), .VOICES(VOICES), .DW(DF)) u_in (
        .clk, .rst, .hold(ibusy), .in_valid, .in_ready, .in_data, .in_voice, .in_ratio, .in_restart,
        .ld_avail(fl_av), .ld_sel(fl_sel), .ld_start(fl_st),
        .f_voice(nt.voice), .f_base(nt.base), .f_ratio(nr), .f_first(nt.first),
        .ld_we(fl_we), .ld_last(fl_la), .ld_buf(fl_bf), .ld_idx(fl_ix), .ld_r(fl_r));

    ps_fft4 #(.N(N), .DW(DF), .INV(1'b0)) u_fwd (
        .clk, .rst, .init_busy(), .ld_avail(fl_av), .ld_sel(fl_sel), .ld_start(fl_st),
        .ld_we(fl_we), .ld_last(fl_la), .ld_buf(fl_bf), .ld_idx(fl_ix), .ld_r(fl_r), .ld_i('0),
        .ul_avail(fu_av), .ul_sel(fu_sel), .ul_start(fu_st),
        .ul_re(fu_re), .ul_last(fu_la), .ul_buf(fu_bf), .ul_idx(fu_ix), .ul_r(fu_r), .ul_i(fu_i));

    ps_spectrum #(.N(N), .OSAMP(OSAMP), .VOICES(VOICES), .DF(DF), .DW(DW)) u_spec (
        .clk, .rst, .ul_avail(fu_av), .ul_sel(fu_sel), .start(fu_st),
        .f_voice(ft[fu_sel].voice), .f_ratio(fr[fu_sel]), .f_first(ft[fu_sel].first),
        .ul_re(fu_re), .ul_last(fu_la), .ul_buf(fu_bf), .ul_idx(fu_ix), .ul_r(fu_r), .ul_i(fu_i),
        .ld_avail(il_av), .ld_sel(il_sel),
        .ld_we(il_we), .ld_last(il_la), .ld_buf(il_bf), .ld_idx(il_ix), .ld_r(il_r), .ld_i(il_i));

    ps_fft4 #(.N(N), .DW(DW), .INV(1'b1)) u_inv (
        .clk, .rst, .init_busy(ibusy), .ld_avail(il_av), .ld_sel(il_sel), .ld_start(fu_st),
        .ld_we(il_we), .ld_last(il_la), .ld_buf(il_bf), .ld_idx(il_ix), .ld_r(il_r), .ld_i(il_i),
        .ul_avail(iu_av), .ul_sel(iu_sel), .ul_start(iu_st),
        .ul_re(iu_re), .ul_last(iu_la), .ul_buf(iu_bf), .ul_idx(iu_ix), .ul_r(iu_r), .ul_i());

    ps_ola #(.N(N), .OSAMP(OSAMP), .VOICES(VOICES), .DW(DW)) u_ola (
        .clk, .rst, .ul_avail(iu_av), .ul_sel(iu_sel), .ul_start(iu_st),
        .f_voice(it[iu_sel].voice), .f_base(it[iu_sel].base), .f_first(it[iu_sel].first),
        .ul_re(iu_re), .ul_last(iu_la), .ul_buf(iu_bf), .ul_idx(iu_ix), .ul_r(iu_r),
        .out_valid, .out_ready, .out_data, .out_voice, .out_last, .out_clip);
endmodule
