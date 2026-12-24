// Partitioned FFT convolution reverb: NCH mono sources rendered to one stereo output, every source
// with its own pair of long impulse responses (left and right ear or speaker):
//     outL[n] = sum over c, i of  irL[c][i] * in[c][n-i]        (outR likewise)
// Method: uniformly partitioned overlap-save. Audio is cut into blocks of B = 2^LOGB samples and each
// impulse response into up to P = 2^LOGP partitions of B samples. The spectrum of the last 2B samples of
// every source is stored once per block; the output spectrum is the sum over all partitions of
// (spectrum of p blocks ago) x (spectrum of IR partition p); an inverse FFT gives the next B samples.
// Defaults: 8 sources, B = 64, P = 1024, i.e. impulse responses of up to 65536 samples per path.
//
// Structure
//   - one radix-2, in-place, 2B-point complex FFT (one butterfly per clock) shared by three jobs:
//     two real sources per forward transform, both ears of one IR partition per forward transform,
//     both output channels in the inverse transform;
//   - 4*NCH complex multipliers (source x ear x even/odd partition), one step per clock, each with its own
//     bank of IR spectra; the source spectra are banked by source and even/odd block;
//   - DC and Nyquist bins are both real and share bin 0 (DC in the real part, Nyquist in the imaginary part).
//
// Audio input (s_*): time-multiplexed, valid/ready, one sample per transfer, source 0..NCH-1 within a frame.
//   s_sof marks the sample of source 0. A s_sof in the middle of a frame drops the partial frame and starts a
//   new one; samples arriving where a s_sof is due but absent are dropped. s_flush with a sample
//   makes the block that contains it start from silence: everything before that block is forgotten, for all
//   sources (reverb tail cut). It counts even if the frame of the sample is dropped later as a partial one, but
//   is ignored with a sample that is itself dropped because a s_sof was due. Impulse responses are kept. Reset
//   has the same effect as a flush and also unloads all IRs.
// Audio output (m_*): valid/ready, one stereo sample per input frame, starting with the frame-0 output.
//   m_last marks the last sample of a block. m_mask has a bit per source, set if the source had an impulse
//   response when the block was computed. m_clip: this sample was limited to the 24-bit range. m_ovl: an
//   internal value saturated somewhere in this block (the unclipped output exceeds about 4x full scale, or the
//   half of the inverse transform that overlap-save discards does); the whole block may then be distorted.
// Impulse responses (ir_*): stereo samples in time order, valid/ready. ir_first (with ir_chan) starts a load
//   and mutes the source from the next block on; ir_last ends it. The new response is used from the first
//   block started after ir_done, together with the complete input history. Samples beyond P*B are accepted and
//   ignored, as are samples outside a first..last sequence. A new ir_first abandons an unfinished load, whose
//   source stays muted. Loading runs while audio is processed; other sources are not affected.
//
// Number formats: audio and IR samples Q1.23. Source spectra 2 x 24 bit. IR spectra 2 x 18 bit with a 4-bit
//   block exponent per partition and ear, so late, quiet partitions keep their precision. The sums never
//   overflow. Twiddles are 18 bit, which bounds the accuracy near 100 dB below the signal level. That level is the
//   one of the louder signal where two share a transform (sources 2k and 2k+1, left and right ear). The
//   noise floor of the inverse transform is about 0.2*sqrt(2B) output LSBs rms. The output is not a bit-exact convolution.
// Timing: a block needs (NCH/2+1)*770 cycles for the transforms (B = 64) plus B*ceil(L/2) for the products,
//   L = longest loaded IR in partitions (never more than the blocks since the last flush). With the defaults
//   and full-length IRs that is 36.6k cycles per 64 samples: real time at 192 kHz needs a 110 MHz clock, at
//   48 kHz 28 MHz. While a load is running, up to two IR partitions (about 950 cycles each) are transformed
//   in between. The first sample of a block is output as soon as the block is computed.
// Limits: NCH a power of two >= 2, 2 <= LOGB <= 6, LOGP >= 2.

// Simple dual-port memory, synchronous read, output held while re is low.
module conv_reverb_ram #(
    parameter int AW = 8,
    parameter int DW = 8
) (
    input  logic          clk,
    input  logic          we,
    input  logic [AW-1:0] wa,
    input  logic [DW-1:0] wd,
    input  logic          re,
    input  logic [AW-1:0] ra,
    output logic [DW-1:0] q
);
    logic [DW-1:0] mem [2**AW];
    always_ff @(posedge clk) begin
        if (we) mem[wa] <= wd;
        if (re) q <= mem[ra];
    end
endmodule

// Complex FFT, radix-2 decimation in time, 2^LOGN points, 27-bit components, one butterfly per clock.
// Two memory banks split by address parity, so both butterfly operands are always in different banks.
// Forward: exp(-j..), halved in every stage (result = DFT / N). Inverse: exp(+j..), not scaled; every
// intermediate value is then bounded by the largest output magnitude. Rounding is half to even.
// Load and read ports use natural order and may only be used while the transform is idle.
// rd_addr -> rd_re/rd_im takes 3 clocks.
module conv_reverb_fft #(
    parameter int LOGN = 7
) (
    input  logic                    clk,
    input  logic                    rst,
    input  logic                    ld_we,
    input  logic [LOGN-1:0]         ld_addr,
    input  logic signed [26:0]      ld_re,
    input  logic signed [26:0]      ld_im,
    input  logic                    start,
    input  logic                    inv,          // sampled with start
    output logic                    done,         // one-cycle pulse, results readable
    output logic                    ovf,          // saturation since start
    input  logic [LOGN-1:0]         rd_addr,
    output logic signed [26:0]      rd_re,
    output logic signed [26:0]      rd_im
);
    localparam int SW = $clog2(LOGN);
    localparam int LAT = 7;                       // butterfly issue to memory write

    function automatic logic [LOGN-1:0] bitrev(input logic [LOGN-1:0] a);
        for (int i = 0; i < LOGN; i++) bitrev[i] = a[LOGN-1-i];
    endfunction

    // ---------------- sequencing ----------------
    logic            run, dir, gap;
    logic [SW-1:0]   stage;
    logic [LOGN-2:0] j;
    logic [3:0]      wcnt;
    always_ff @(posedge clk) begin
        done <= 1'b0;
        if (rst) begin
            run <= 1'b0; gap <= 1'b0; stage <= '0; j <= '0; wcnt <= '0; dir <= 1'b0;
        end else if (!run) begin
            stage <= '0; j <= '0; wcnt <= '0; gap <= 1'b0;
            if (start) begin run <= 1'b1; dir <= inv; end
        end else if (!gap) begin
            j <= j + 1'b1;
            if (&j) gap <= 1'b1;
        end else begin                            // let the stage reach the memory
            wcnt <= wcnt + 1'b1;
            if (wcnt == 4'(LAT - 1)) begin
                wcnt <= '0; gap <= 1'b0; stage <= stage + 1'b1;
                if (stage == SW'(LOGN - 1)) begin run <= 1'b0; done <= 1'b1; end
            end
        end
    end

    // ---------------- operand addresses ----------------
    logic [LOGN-2:0] low;
    logic [LOGN-1:0] aa, ab;
    logic [5:0]      ti;
    logic            issue;
    assign issue = run && !gap;
    assign low = (LOGN-1)'((LOGN'(1) << stage) - 1'b1);
    assign aa  = {j & ~low, 1'b0} | LOGN'(j & low);        // j with a zero inserted at bit 'stage'
    assign ab  = aa | (LOGN'(1) << stage);
    assign ti  = 6'({6'b0, 6'(j & low), 6'b0} >> stage);   // angle pi*(j mod 2^stage)/2^stage in 1/64 pi

    logic [LOGN-2:0] ra0, ra1;
    logic [5:0]      ti1;
    logic            sw1, sw2;
    always_ff @(posedge clk) begin
        sw1 <= run ? ^aa : ^rd_addr;                       // bank of operand a / of the addressed point
        if (!run)       begin ra0 <= rd_addr[LOGN-1:1]; ra1 <= rd_addr[LOGN-1:1]; end
        else if (^aa)   begin ra0 <= ab[LOGN-1:1];      ra1 <= aa[LOGN-1:1];      end
        else            begin ra0 <= aa[LOGN-1:1];      ra1 <= ab[LOGN-1:1];      end
        ti1 <= ti;
        sw2 <= sw1;
    end

    // ---------------- memories and twiddle ROM: {-cos, -sin}, table from gen_twiddle.py ----------------
    logic              we0, we1;
    logic [LOGN-2:0]   wa0, wa1;
    logic [53:0]       wd0, wd1, q0, q1;
    logic signed [35:0] tw;
    conv_reverb_ram #(.AW(LOGN-1), .DW(54)) bank0 (.clk, .we(we0), .wa(wa0), .wd(wd0), .re(1'b1), .ra(ra0), .q(q0));
    conv_reverb_ram #(.AW(LOGN-1), .DW(54)) bank1 (.clk, .we(we1), .wa(wa1), .wd(wd1), .re(1'b1), .ra(ra1), .q(q1));
    always_ff @(posedge clk)
        case (ti1)
            6'd00: tw <= {18'h20000, 18'h00000}; 6'd01: tw <= {18'h2009e, 18'h3e6e1};
            6'd02: tw <= {18'h20277, 18'h3cdd1}; 6'd03: tw <= {18'h2058b, 18'h3b4e0};
            6'd04: tw <= {18'h209d7, 18'h39c1d}; 6'd05: tw <= {18'h20f58, 18'h38398};
            6'd06: tw <= {18'h2160c, 18'h36b60}; 6'd07: tw <= {18'h21dee, 18'h35383};
            6'd08: tw <= {18'h226f9, 18'h33c11}; 6'd09: tw <= {18'h23128, 18'h32517};
            6'd10: tw <= {18'h23c75, 18'h30ea5}; 6'd11: tw <= {18'h248d8, 18'h2f8c8};
            6'd12: tw <= {18'h2564a, 18'h2e38c}; 6'd13: tw <= {18'h264c2, 18'h2cf01};
            6'd14: tw <= {18'h27438, 18'h2bb31}; 6'd15: tw <= {18'h284a2, 18'h2a829};
            6'd16: tw <= {18'h295f6, 18'h295f6}; 6'd17: tw <= {18'h2a829, 18'h284a2};
            6'd18: tw <= {18'h2bb31, 18'h27438}; 6'd19: tw <= {18'h2cf01, 18'h264c2};
            6'd20: tw <= {18'h2e38c, 18'h2564a}; 6'd21: tw <= {18'h2f8c8, 18'h248d8};
            6'd22: tw <= {18'h30ea5, 18'h23c75}; 6'd23: tw <= {18'h32517, 18'h23128};
            6'd24: tw <= {18'h33c11, 18'h226f9}; 6'd25: tw <= {18'h35383, 18'h21dee};
            6'd26: tw <= {18'h36b60, 18'h2160c}; 6'd27: tw <= {18'h38398, 18'h20f58};
            6'd28: tw <= {18'h39c1d, 18'h209d7}; 6'd29: tw <= {18'h3b4e0, 18'h2058b};
            6'd30: tw <= {18'h3cdd1, 18'h20277}; 6'd31: tw <= {18'h3e6e1, 18'h2009e};
            6'd32: tw <= {18'h00000, 18'h20000}; 6'd33: tw <= {18'h0191f, 18'h2009e};
            6'd34: tw <= {18'h0322f, 18'h20277}; 6'd35: tw <= {18'h04b20, 18'h2058b};
            6'd36: tw <= {18'h063e3, 18'h209d7}; 6'd37: tw <= {18'h07c68, 18'h20f58};
            6'd38: tw <= {18'h094a0, 18'h2160c}; 6'd39: tw <= {18'h0ac7d, 18'h21dee};
            6'd40: tw <= {18'h0c3ef, 18'h226f9}; 6'd41: tw <= {18'h0dae9, 18'h23128};
            6'd42: tw <= {18'h0f15b, 18'h23c75}; 6'd43: tw <= {18'h10738, 18'h248d8};
            6'd44: tw <= {18'h11c74, 18'h2564a}; 6'd45: tw <= {18'h130ff, 18'h264c2};
            6'd46: tw <= {18'h144cf, 18'h27438}; 6'd47: tw <= {18'h157d7, 18'h284a2};
            6'd48: tw <= {18'h16a0a, 18'h295f6}; 6'd49: tw <= {18'h17b5e, 18'h2a829};
            6'd50: tw <= {18'h18bc8, 18'h2bb31}; 6'd51: tw <= {18'h19b3e, 18'h2cf01};
            6'd52: tw <= {18'h1a9b6, 18'h2e38c}; 6'd53: tw <= {18'h1b728, 18'h2f8c8};
            6'd54: tw <= {18'h1c38b, 18'h30ea5}; 6'd55: tw <= {18'h1ced8, 18'h32517};
            6'd56: tw <= {18'h1d907, 18'h33c11}; 6'd57: tw <= {18'h1e212, 18'h35383};
            6'd58: tw <= {18'h1e9f4, 18'h36b60}; 6'd59: tw <= {18'h1f0a8, 18'h38398};
            6'd60: tw <= {18'h1f629, 18'h39c1d}; 6'd61: tw <= {18'h1fa75, 18'h3b4e0};
            6'd62: tw <= {18'h1fd89, 18'h3cdd1}; 6'd63: tw <= {18'h1ff62, 18'h3e6e1};
        endcase

    // ---------------- butterfly: p = a + W b, m = a - W b ----------------
    logic signed [26:0] ar2, ai2, br2, bi2, ar3, ai3, ar4, ai4;
    logic signed [17:0] nc2, ns2;
    logic signed [44:0] m_rc, m_is, m_ic, m_rs;
    logic signed [45:0] tr4, ti4;                          // -(W b), 42 fraction bits
    logic signed [46:0] pr5, pi5, mr5, mi5;
    logic signed [26:0] pr6, pi6, mr6, mi6;
    assign rd_re = ar2;
    assign rd_im = ai2;

    // half-to-even rounding to 27 bits: drop 18 bits (forward, halving) or 17 bits (inverse), saturate
    function automatic logic [27:0] rnd(input logic signed [46:0] v, input logic half_scale);
        logic signed [29:0] t;
        logic               up;
        up = half_scale ? v[17] & (v[18] | (|v[16:0])) : v[16] & (v[17] | (|v[15:0]));
        t  = half_scale ? {v[46], v[46:18]} : v[46:17];
        t  = t + $signed({1'b0, up});
        if (t[29:26] == 4'h0 || t[29:26] == 4'hf) rnd = {1'b0, t[26:0]};
        else                                       rnd = {1'b1, t[29], {26{~t[29]}}};
    endfunction

    // forward: m_rc + m_is, m_ic - m_rs; inverse (conjugate twiddle): m_rc - m_is, m_ic + m_rs
    // (the extra low bit is the carry-in of the subtraction)
    logic signed [46:0] sum_r, sum_i;
    assign sum_r = $signed({m_rc, 1'b1}) + $signed({m_is ^ {45{dir}}, dir});
    assign sum_i = $signed({m_ic, 1'b1}) + $signed({m_rs ^ {45{!dir}}, !dir});

    logic [3:0] ov6;
    always_ff @(posedge clk) begin
        {ar2, ai2} <= sw2 ? q1 : q0;
        {br2, bi2} <= sw2 ? q0 : q1;
        nc2 <= tw[35:18];
        ns2 <= tw[17:0];
        // products
        m_rc <= br2 * nc2;  m_is <= bi2 * ns2;
        m_ic <= bi2 * nc2;  m_rs <= br2 * ns2;
        ar3 <= ar2;  ai3 <= ai2;
        tr4 <= 46'(sum_r >>> 1);
        ti4 <= 46'(sum_i >>> 1);
        ar4 <= ar3;  ai4 <= ai3;
        pr5 <= $signed({ar4, 17'b0}) - tr4;  pi5 <= $signed({ai4, 17'b0}) - ti4;
        mr5 <= $signed({ar4, 17'b0}) + tr4;  mi5 <= $signed({ai4, 17'b0}) + ti4;
        {ov6[0], pr6} <= rnd(pr5, !dir);  {ov6[1], pi6} <= rnd(pi5, !dir);
        {ov6[2], mr6} <= rnd(mr5, !dir);  {ov6[3], mi6} <= rnd(mi5, !dir);
    end

    // ---------------- write back to the addresses the operands came from ----------------
    logic [5:0][2*LOGN-1:0] wp;                            // {swap, addresses} from read to write
    logic [6:0]             vp;
    always_ff @(posedge clk) begin
        wp <= {wp[4:0], {sw1, ra1, ra0, 1'b0}};
        vp <= rst ? '0 : {vp[5:0], issue};
        if (rst || (start && !run)) ovf <= 1'b0;
        else if (vp[6] && ov6 != '0) ovf <= 1'b1;
    end
    logic [LOGN-1:0] la;
    logic            wsw;
    assign la  = bitrev(ld_addr);
    assign wsw = wp[5][2*LOGN-1];
    assign we0 = vp[6] || (ld_we && !(^la));
    assign we1 = vp[6] || (ld_we &&  (^la));
    assign wa0 = vp[6] ? wp[5][1 +: LOGN-1]    : la[LOGN-1:1];
    assign wa1 = vp[6] ? wp[5][LOGN +: LOGN-1] : la[LOGN-1:1];
    assign wd0 = !vp[6] ? {ld_re, ld_im} : wsw ? {mr6, mi6} : {pr6, pi6};
    assign wd1 = !vp[6] ? {ld_re, ld_im} : wsw ? {pr6, pi6} : {mr6, mi6};
endmodule

// One complex multiplier lane: t = X * H * 2^-e, 36 fraction bits, with the rounding bit kept separate.
// Bin 0 holds two real bins and is multiplied component by component. Latency 4 clocks.
module conv_reverb_cmul (
    input  logic               clk,
    input  logic signed [23:0] xr, xi,       // Q1.23
    input  logic signed [17:0] hr, hi,       // Q1.17
    input  logic [3:0]         e,
    input  logic               en,           // 0: contribute nothing
    input  logic               bin0,
    output logic signed [38:0] tr, ti,
    output logic               rr, ri
);
    logic signed [41:0] p_rr, p_ii, p_ri, p_ir;
    logic signed [42:0] cr, ci, sr, si;
    logic               en1, b1;
    logic [3:0]         e1, e2;
    logic [1:0]         e3;
    always_ff @(posedge clk) begin
        p_rr <= xr * hr;  p_ii <= xi * hi;  p_ri <= xr * hi;  p_ir <= xi * hr;
        en1 <= en;  b1 <= bin0;  e1 <= en ? e : 4'd0;
        cr <= !en1 ? 43'sd0 : p_rr - (b1 ? 42'sd0 : p_ii);
        ci <= !en1 ? 43'sd0 : (b1 ? p_ii : p_ri) + (b1 ? 42'sd0 : p_ir);
        e2 <= e1;
        sr <= cr >>> {e2[3:2], 2'b00};       // bits shifted out here lie below the rounding bit
        si <= ci >>> {e2[3:2], 2'b00};
        e3 <= e2[1:0];
        {tr, rr} <= 40'(sr >>> (3'd3 + e3));
        {ti, ri} <= 40'(si >>> (3'd3 + e3));
    end
endmodule

// Registered adder tree over N = 2^k terms; every adder also takes one rounding bit as carry-in, which
// uses up all but one of the N rounding bits. Latency k clocks.
module conv_reverb_sum #(
    parameter int N = 16
) (
    input  logic                              clk,
    input  logic [N-1:0][38:0]                t,
    input  logic [N-1:0]                      r,
    output logic signed [38+$clog2(N):0]      s,
    output logic                              rs
);
    localparam int K = $clog2(N);
    for (genvar l = 0; l < K; l++) begin : lv
        localparam int M = N >> (l + 1);
        localparam int W = 40 + l;                         // result width of this level
        logic [2*M-1:0][W-2:0] a;
        logic [2*M-1:0]        c;
        logic [M-1:0][W-1:0]   q;
        logic [M-1:0]          cq;
        if (l == 0) begin : g
            assign a = t;
            assign c = r;
        end else begin : g
            assign a = lv[l-1].q;
            assign c = lv[l-1].cq;
        end
        always_ff @(posedge clk) cq <= c[2*M-1:M];
        for (genvar i = 0; i < M; i++) begin : ad
            logic [W:0] z;
            assign z = {a[2*i][W-2], a[2*i], 1'b1} + {a[2*i+1][W-2], a[2*i+1], c[i]};
            always_ff @(posedge clk) q[i] <= z[W:1];
        end
    end
    assign s  = lv[K-1].q[0];
    assign rs = lv[K-1].cq[0];
endmodule

module conv_reverb #(
    parameter int NCH  = 8,                  // sources, a power of two
    parameter int LOGB = 6,                  // log2 block length
    parameter int LOGP = 10                  // log2 partitions per impulse response
) (
    input  logic                    clk,
    input  logic                    rst,
    // audio in
    input  logic                    s_valid,
    output logic                    s_ready,
    input  logic                    s_sof,
    input  logic                    s_flush,
    input  logic [23:0]             s_data,
    // audio out
    output logic                    m_valid,
    input  logic                    m_ready,
    output logic                    m_last,
    output logic [23:0]             m_left,
    output logic [23:0]             m_right,
    output logic                    m_clip,
    output logic                    m_ovl,
    output logic [NCH-1:0]          m_mask,
    // impulse response load
    input  logic                    ir_valid,
    output logic                    ir_ready,
    input  logic                    ir_first,
    input  logic                    ir_last,
    input  logic [$clog2(NCH)-1:0]  ir_chan,
    input  logic [23:0]             ir_left,
    input  logic [23:0]             ir_right,
    output logic                    ir_done        // pulse: response complete and in use from the next block
);
    localparam int CW   = $clog2(NCH);
    localparam int QW   = (NCH > 2) ? CW - 1 : 1;  // source pair index
    localparam int NQ   = NCH / 2;
    localparam int LOGN = LOGB + 1;
    localparam int B    = 1 << LOGB;
    localparam int P    = 1 << LOGP;
    localparam int NT   = 2 * NCH;                 // products per output, component and clock
    localparam int KT   = $clog2(NT);
    // A partition is zero-padded, so |H| <= 1/2 and |X H| <= 1/2 (|X| <= 1, 36 fraction bits). The sum over all
    // sources and partitions is at most NCH*P/2, reached by full-scale DC, and fits without overflow.
    localparam int ACW  = 37 + KT + LOGP - 1;
    localparam int YS   = 36 - (24 + LOGN);        // accumulator LSBs below the inverse FFT input LSB

    // ======================================================================
    // Audio input: ring of four blocks per source, two memories (even, odd sources)
    // ======================================================================
    logic [CW-1:0]   wch;
    logic [LOGB-1:0] wn;
    logic [1:0]      wslot, rslot, pend;           // pend: complete blocks not read yet
    logic            wtag, warm, take, wdone, rel;
    logic [3:0]      fresh;                        // per ring slot: history starts with this block
    logic            in_en;
    logic [CW-1:0]   in_ch;
    logic [LOGB-1:0] in_n;
    assign s_ready = pend != 2'd3;
    assign take    = s_valid && s_ready;
    assign in_en   = take && (s_sof || wch != '0);
    assign in_ch   = s_sof ? '0 : wch;
    assign in_n    = wn;
    assign wdone   = in_en && in_ch == CW'(NCH - 1) && (&wn);
    always_ff @(posedge clk)
        if (rst) begin
            wch <= '0; wn <= '0; wslot <= '0; rslot <= '0; pend <= '0;
            wtag <= 1'b0; warm <= 1'b0; fresh <= '0;
        end else begin
            if (in_en) begin
                wch <= in_ch + 1'b1;               // wraps, NCH is a power of two
                if (in_ch == CW'(NCH - 1)) wn <= wn + 1'b1;
                wtag <= !wdone && (wtag || s_flush);
            end
            if (wdone) begin
                fresh[wslot] <= wtag || s_flush || !warm;
                warm  <= 1'b1;
                wslot <= wslot + 1'b1;
            end
            if (rel) rslot <= rslot + 1'b1;
            pend <= pend + 2'(wdone) - 2'(rel);
        end

    logic [QW-1:0]        in_q, xq;
    logic [LOGN-1:0]      lc;                      // load counter of the transform jobs
    logic [1:0]           rd_slot;
    logic [1:0][23:0]     in_rd;
    if (NCH > 2) begin : gq
        assign in_q = in_ch[CW-1:1];
    end else begin : gq
        assign in_q = '0;
    end
    assign rd_slot = lc[LOGB] ? rslot : rslot - 1'b1;     // previous block, then this block
    for (genvar o = 0; o < 2; o++) begin : inb
        conv_reverb_ram #(.AW(QW + 2 + LOGB), .DW(24)) m (
            .clk, .we(in_en && in_ch[0] == 1'(o)), .wa({in_q, wslot, in_n}), .wd(s_data),
            .re(1'b1), .ra({xq, rd_slot, lc[LOGB-1:0]}), .q(in_rd[o]));
    end

    // ======================================================================
    // Impulse response input: one partition buffer, then a transform request
    // ======================================================================
    typedef enum logic [1:0] {R_IDLE, R_FILL, R_JOB, R_DROP} rstate_t;
    rstate_t              rst_q;
    logic [CW-1:0]        rch;
    logic [LOGP-1:0]      rpart;
    logic [LOGB:0]        rcnt, rcnt_n;            // samples in the buffer
    logic                 rfin;                    // buffer holds the end of the response
    logic                 rtake, rstore, h_finish;
    logic [22:0]          rmag, rmag_n;            // OR of the magnitude bits of the buffer
    logic [NCH-1:0][LOGP:0] len;                   // valid partitions per source, 0 = no response
    logic [47:0]          ir_rd;
    assign ir_ready = rst_q != R_JOB;
    assign rtake    = ir_valid && ir_ready;
    assign rstore   = rtake && (ir_first || rst_q == R_FILL);
    assign rcnt_n   = (ir_first ? '0 : rcnt) + 1'b1;
    assign rmag_n   = (ir_first || rcnt == '0 ? 23'b0 : rmag) | (ir_left[22:0]  ^ {23{ir_left[23]}})
                                                              | (ir_right[22:0] ^ {23{ir_right[23]}});
    conv_reverb_ram #(.AW(LOGB), .DW(48)) irb (
        .clk, .we(rstore), .wa(ir_first ? '0 : rcnt[LOGB-1:0]), .wd({ir_left, ir_right}),
        .re(1'b1), .ra(lc[LOGB-1:0]), .q(ir_rd));
    always_ff @(posedge clk) begin
        ir_done <= 1'b0;
        if (rst) begin
            rst_q <= R_IDLE; rch <= '0; rpart <= '0; rcnt <= '0; rfin <= 1'b0; rmag <= '0; len <= '0;
        end else begin
            if (rstore) begin
                rcnt <= rcnt_n;
                rmag <= rmag_n;
                rfin <= ir_last;
                rst_q <= (ir_last || rcnt_n[LOGB]) ? R_JOB : R_FILL;
                if (ir_first) begin
                    rch <= ir_chan; rpart <= '0; len[ir_chan] <= '0;
                end
            end else if (rtake && rst_q == R_DROP && ir_last) begin
                len[rch] <= (LOGP+1)'(P); ir_done <= 1'b1; rst_q <= R_IDLE;
            end
            if (h_finish) begin
                rcnt <= '0; rpart <= rpart + 1'b1;
                if (rfin) begin
                    len[rch] <= {1'b0, rpart} + 1'b1; ir_done <= 1'b1; rst_q <= R_IDLE;
                end else rst_q <= (&rpart) ? R_DROP : R_FILL;
            end
        end
    end

    // input normalisation of the partition: left shift 0..15
    logic [3:0] rshift;
    always_comb begin
        rshift = 4'd15;
        for (int i = 8; i < 23; i++) if (rmag[i]) rshift = 4'(22 - i);
    end

    // ======================================================================
    // Block sequencer: source transforms, products, inverse transform
    // ======================================================================
    typedef enum logic [1:0] {A_IDLE, A_X, A_MAC, A_V} astate_t;
    astate_t                ast;
    logic [NCH-1:0][LOGP:0] slen, eff;             // snapshot of len; partitions with data behind them
    logic [LOGP:0]          filled, effmax;        // blocks in the history, this one included
    logic [LOGP-1:0]        cur;                   // history slot of this block
    logic                   blk_fresh, blk_ovl, ovl_set, eff_run;
    logic [CW-1:0]          ec;
    logic                   x_finish, v_finish, mac_go, mac_done, v_go;
    logic [1:0]             outcnt;                // blocks in the output buffer
    logic                   owr;
    logic [LOGP:0]          el;
    assign el = slen[ec] < filled ? slen[ec] : filled;
    assign rel  = x_finish && xq == QW'(NQ - 1);
    assign v_go = ast == A_V && outcnt != 2'd2;
    always_ff @(posedge clk) begin
        mac_go <= 1'b0;
        if (rst) begin
            ast <= A_IDLE; slen <= '0; eff <= '0; filled <= '0; effmax <= '0; cur <= '0;
            blk_fresh <= 1'b0; blk_ovl <= 1'b0; ec <= '0; eff_run <= 1'b0; xq <= '0; owr <= 1'b0;
        end else begin
            if (ovl_set) blk_ovl <= 1'b1;
            if (eff_run) begin
                eff[ec] <= el;
                if (el > effmax) effmax <= el;
                ec <= ec + 1'b1;
                if (&ec) eff_run <= 1'b0;
            end
            case (ast)
                A_IDLE: if (pend != '0) begin
                    ast <= A_X;
                    slen <= len;
                    cur <= cur + 1'b1;
                    blk_fresh <= fresh[rslot];
                    if (fresh[rslot]) filled <= (LOGP+1)'(1);
                    else if (!filled[LOGP]) filled <= filled + 1'b1;
                    effmax <= '0; eff_run <= 1'b1; ec <= '0; xq <= '0; blk_ovl <= 1'b0;
                end
                A_X: if (x_finish) begin
                    xq <= xq + 1'b1;
                    if (rel) begin ast <= A_MAC; mac_go <= 1'b1; xq <= '0; end
                end
                A_MAC: if (mac_done) ast <= A_V;
                default: if (v_finish) begin ast <= A_IDLE; owr <= !owr; end
            endcase
        end
    end

    // ======================================================================
    // Transform jobs. X: spectra of one source pair; H: spectra of one IR partition, both ears;
    // V: output block. Steps: load, transform, unload (H reads twice: find the exponent, then store)
    // ======================================================================
    typedef enum logic [1:0] {T_X, T_H, T_V} job_t;
    typedef enum logic [2:0] {J_IDLE, J_LOAD, J_WAIT, J_FFT, J_SCAN, J_READ} jstate_t;
    job_t       job;
    jstate_t    jst, jnext;
    logic [3:0] jw;
    logic       fft_start, fft_done, fft_ovf, h_go, jfinish;
    // A partition may only be written when no block in progress uses the previous response of the source
    assign h_go = rst_q == R_JOB && (slen[rch] == '0 || ast == A_IDLE);
    assign x_finish = jfinish && job == T_X;
    assign h_finish = jfinish && job == T_H;
    assign v_finish = jfinish && job == T_V;
    always_ff @(posedge clk) begin
        fft_start <= 1'b0;
        jfinish   <= 1'b0;
        if (rst) begin
            jst <= J_IDLE; jnext <= J_IDLE; job <= T_X; lc <= '0; jw <= '0;
        end else case (jst)
            J_IDLE: if (!jfinish) begin
                lc <= '0;
                if (ast == A_X)  begin job <= T_X; jst <= J_LOAD; end
                else if (v_go)   begin job <= T_V; jst <= J_LOAD; end
                else if (h_go)   begin job <= T_H; jst <= J_LOAD; end
            end
            J_LOAD: begin
                lc <= lc + 1'b1;
                if (&lc) begin jst <= J_WAIT; jnext <= J_FFT; end
            end
            J_WAIT: begin                          // drain the load / unload pipeline
                jw <= jw + 1'b1;
                if (jw == 4'd9) begin
                    jw <= '0; jst <= jnext;
                    if (jnext == J_FFT)  fft_start <= 1'b1;
                    if (jnext == J_IDLE) jfinish <= 1'b1;
                end
            end
            J_FFT: if (fft_done) begin
                jst <= job == T_H ? J_SCAN : J_READ;
                lc  <= job == T_V ? LOGN'(B) : '0; // only the second half of the output block is valid
            end
            J_SCAN: begin
                lc <= lc + 1'b1;
                if (&lc) begin jst <= J_WAIT; jnext <= J_READ; end
            end
            default: begin
                lc <= lc + 1'b1;
                if (&lc) begin jst <= J_WAIT; jnext <= J_IDLE; end
            end
        endcase
    end

    // ---------------- load ----------------
    logic                l1, l1z;
    logic [LOGN-1:0]     l1a, l1c;
    logic signed [26:0]  f_re, f_im, ld_re, ld_im;
    logic                ld_we;
    logic [LOGN-1:0]     ld_addr;
    logic [107:0]        y_rd;                     // {L.re, L.im, R.re, R.im}
    logic                l_ov;

    function automatic logic [27:0] sat27(input logic signed [27:0] v);
        sat27 = v[27] == v[26] ? {1'b0, v[26:0]} : {1'b1, v[27], {26{~v[27]}}};
    endfunction

    logic signed [26:0] ylr, yli, yrr, yri;
    logic signed [27:0] vre, vim;
    logic [27:0]        vre_s, vim_s;
    logic               v_dc, v_mirror;
    assign v_dc     = l1c[LOGN-1:1] == '0;
    assign v_mirror = l1c[0];
    assign {ylr, yli, yrr, yri} = y_rd;
    always_comb begin                              // L + jR over all bins from the two half spectra
        if (v_dc) begin
            vre = v_mirror ? yli : ylr;
            vim = v_mirror ? yri : yrr;
        end else if (!v_mirror) begin
            vre = ylr - yri;
            vim = yli + yrr;
        end else begin
            vre = ylr + yri;
            vim = yrr - yli;
        end
    end
    assign vre_s = sat27(vre);
    assign vim_s = sat27(vim);
    logic signed [23:0] h_l, h_r;
    assign h_l = $signed(ir_rd[47:24]) <<< rshift;
    assign h_r = $signed(ir_rd[23:0])  <<< rshift;
    always_ff @(posedge clk) begin
        l1  <= jst == J_LOAD && !rst;
        l1c <= lc;
        // V: bin k, then its mirror image N-k (bin 0 is followed by the Nyquist bin)
        l1a <= job != T_V ? lc : !lc[0] ? {1'b0, lc[LOGN-1:1]}
             : lc[LOGN-1:1] == '0 ? LOGN'(B) : -{1'b0, lc[LOGN-1:1]};
        l1z <= job == T_X ? blk_fresh && !lc[LOGB] : lc >= rcnt;     // silence, zero padding
        ld_we   <= l1;
        ld_addr <= l1a;
        l_ov    <= l1 && job == T_V && (vre_s[27] || vim_s[27]);
        case (job)
            T_X:     begin ld_re <= l1z ? '0 : 27'($signed({in_rd[0], 2'b00}));
                           ld_im <= l1z ? '0 : 27'($signed({in_rd[1], 2'b00})); end
            T_H:     begin ld_re <= l1z ? '0 : 27'($signed({h_l, 2'b00}));
                           ld_im <= l1z ? '0 : 27'($signed({h_r, 2'b00})); end
            default: begin ld_re <= vre_s[26:0]; ld_im <= vim_s[26:0]; end
        endcase
    end

    logic signed [26:0] rd_re, rd_im;
    logic [LOGN-1:0]    rd_addr;
    assign rd_addr = job == T_V ? lc : !lc[0] ? {1'b0, lc[LOGN-1:1]}
                   : lc[LOGN-1:1] == '0 ? LOGN'(B) : -{1'b0, lc[LOGN-1:1]};
    conv_reverb_fft #(.LOGN(LOGN)) fft (
        .clk, .rst, .ld_we, .ld_addr, .ld_re, .ld_im, .start(fft_start), .inv(job == T_V),
        .done(fft_done), .ovf(fft_ovf), .rd_addr, .rd_re, .rd_im);

    // ---------------- unload: tags follow the read data ----------------
    logic [5:0]                u_rd, u_scan;       // [i]: i+1 clocks after the address
    logic [5:0][LOGN-1:0]      u_c;
    always_ff @(posedge clk) begin
        u_rd   <= rst ? '0 : {u_rd[4:0],   jst == J_READ};
        u_scan <= rst ? '0 : {u_scan[4:0], jst == J_SCAN};
        u_c    <= {u_c[4:0], lc};
    end

    // Separate the two real signals of a forward transform: Z[k] = F1 + jF2, Z*[N-k] = F1 - jF2.
    // Values have 26 fraction bits, i.e. full scale is 2^26.
    logic signed [26:0]      za_re, za_im;
    logic signed [1:0][27:0] f1, f2;               // [1] real, [0] imaginary
    logic                    f_valid, f_scan;
    logic [LOGB-1:0]         f_k;
    always_ff @(posedge clk) begin
        if (!u_c[2][0]) begin za_re <= rd_re; za_im <= rd_im; end
        if (u_c[2][LOGN-1:1] == '0) begin          // DC and Nyquist
            f1 <= {{za_re, 1'b0}, {rd_re, 1'b0}};
            f2 <= {{za_im, 1'b0}, {rd_im, 1'b0}};
        end else begin
            f1[1] <= za_re + rd_re;  f1[0] <= za_im - rd_im;
            f2[1] <= za_im + rd_im;  f2[0] <= rd_re - za_re;
        end
        f_valid <= u_rd[2]   && u_c[2][0] && job != T_V;
        f_scan  <= u_scan[2] && u_c[2][0];
        f_k     <= u_c[2][LOGN-1:1];
    end

    // IR block exponents: input shift + headroom of the spectrum, at most 15
    logic [25:0] or1, or2;
    logic [3:0]  sh1, sh2;
    function automatic logic [3:0] headroom(input logic [25:0] m, input logic [3:0] used);
        headroom = 4'd15 - used;
        for (int i = 11; i < 26; i++)
            if (m[i] && 4'(25 - i) < 4'd15 - used) headroom = 4'(25 - i);
    endfunction
    always_ff @(posedge clk) begin
        if (jst == J_LOAD) begin or1 <= '0; or2 <= '0; end
        else if (f_scan) begin
            or1 <= or1 | (f1[1][25:0] ^ {26{f1[1][27]}}) | (f1[0][25:0] ^ {26{f1[0][27]}});
            or2 <= or2 | (f2[1][25:0] ^ {26{f2[1][27]}}) | (f2[0][25:0] ^ {26{f2[0][27]}});
        end
        sh1 <= headroom(or1, rshift);
        sh2 <= headroom(or2, rshift);
    end

    // rounding, half to even, with saturation at the positive end
    function automatic logic [23:0] rnd24(input logic signed [27:0] v);
        logic signed [24:0] t;
        t = $signed(v[27:3]) + $signed({1'b0, v[2] & (v[3] | (|v[1:0]))});
        rnd24 = t[24] == t[23] ? t[23:0] : {t[24], {23{~t[24]}}};
    endfunction
    function automatic logic [17:0] rnd18(input logic signed [26:0] v);
        logic signed [18:0] t;
        t = $signed({v[26], v[26:9]}) + $signed({1'b0, v[8] & (v[9] | (|v[7:0]))});
        rnd18 = t[18] == t[17] ? t[17:0] : {t[18], {17{~t[18]}}};
    endfunction

    logic [1:0][26:0] g1, g2;
    logic             g_valid;
    logic [LOGB-1:0]  g_k, sp_k;
    logic             x_we, h_we;
    logic [1:0][47:0] x_wd;                        // [0] even source, [1] odd source
    logic [1:0][35:0] h_wd;                        // [0] left, [1] right
    always_ff @(posedge clk) begin
        for (int i = 0; i < 2; i++) begin
            g1[i] <= 27'($signed(f1[i]) <<< sh1);
            g2[i] <= 27'($signed(f2[i]) <<< sh2);
        end
        g_valid <= f_valid && job == T_H;
        g_k     <= f_k;
        x_we    <= f_valid && job == T_X;
        h_we    <= g_valid;
        x_wd    <= {{rnd24(f2[1]), rnd24(f2[0])}, {rnd24(f1[1]), rnd24(f1[0])}};
        h_wd    <= {{rnd18(g2[1]), rnd18(g2[0])}, {rnd18(g1[1]), rnd18(g1[0])}};
        sp_k    <= job == T_X ? f_k : g_k;
    end

    // ======================================================================
    // Products: for every bin, two partitions per clock (even in lane 0, odd in lane 1)
    // ======================================================================
    logic                       mrun;
    logic [LOGB-1:0]            mk;
    logic [LOGP-2:0]            mi, mlast;
    logic [LOGP-1:0]            ms0, ms1;          // history slots of partitions 2*mi and 2*mi+1
    assign ms1 = ms0 - 1'b1;
    always_ff @(posedge clk)
        if (rst) begin
            mrun <= 1'b0; mk <= '0; mi <= '0; mlast <= '0; ms0 <= '0;
        end else if (!mrun) begin
            mk <= '0; mi <= '0; ms0 <= cur;
            mlast <= effmax == '0 ? '0 : (LOGP-1)'((effmax - 1'b1) >> 1);
            mrun <= mac_go;
        end else begin
            mi <= mi + 1'b1; ms0 <= ms0 - 2'd2;
            if (mi == mlast) begin
                mi <= '0; ms0 <= cur; mk <= mk + 1'b1;
                if (&mk) mrun <= 1'b0;
            end
        end

    // stage 1 address, 2 memory, 3 operand registers, 4..7 multiplier lane, KT adder levels, accumulator
    localparam int DT = 7 + KT;
    logic [DT:1]               t_v, t_first, t_last;
    logic [DT:1][LOGB-1:0]     t_k;
    logic [1:0][LOGP+LOGB-2:0] xra;
    logic [LOGP+LOGB-2:0]      hra;
    logic [1:0][NCH-1:0]       en1, en2, en3;      // [lane][source]
    logic                      odd, b2, b3;
    assign odd = cur[0];                           // partition 0 is in the odd bank
    always_ff @(posedge clk) begin
        t_v     <= rst ? '0 : {t_v[DT-1:1], mrun};
        t_first <= {t_first[DT-1:1], mi == '0};
        t_last  <= {t_last[DT-1:1], mi == mlast};
        t_k     <= {t_k[DT-1:1], mk};
        xra[odd]  <= {ms0[LOGP-1:1], mk};
        xra[!odd] <= {ms1[LOGP-1:1], mk};
        hra       <= {mi, mk};
        for (int c = 0; c < NCH; c++) begin        // partition exists and its block is in the history
            en1[0][c] <= {1'b0, mi, 1'b0} < eff[c];
            en1[1][c] <= {1'b0, mi, 1'b1} < eff[c];
        end
        en2 <= en1;  en3 <= en2;
        b2 <= t_k[1] == '0;
        b3 <= b2;
    end

    logic [1:0][NT-1:0][38:0] pr, pi;              // [ear][term]
    logic [1:0][NT-1:0]       pr_r, pi_r;
    for (genvar c = 0; c < NCH; c++) begin : src
        logic [1:0][47:0] xq_m, xo;
        logic             x_sel;
        logic [47:0]      x_in;
        assign x_sel = x_we && xq == QW'(c / 2);
        assign x_in  = x_wd[c % 2];
        for (genvar b = 0; b < 2; b++) begin : bank
            logic bsel;
            assign bsel = x_sel && cur[0] == 1'(b);
            conv_reverb_ram #(.AW(LOGP - 1 + LOGB), .DW(48)) xmem (
                .clk, .we(bsel), .wa({cur[LOGP-1:1], sp_k}),
                .wd(x_in), .re(1'b1), .ra(xra[b]), .q(xq_m[b]));
            always_ff @(posedge clk) xo[b] <= xq_m[odd ^ 1'(b)];
        end
        for (genvar l = 0; l < 2; l++) begin : lane
            logic wsel;
            assign wsel = h_we && rch == CW'(c) && rpart[0] == 1'(l);
            for (genvar o = 0; o < 2; o++) begin : ear
                logic [35:0] hq, ho;
                logic [3:0]  eq, eo;
                logic [38:0] tr, ti;
                logic        rr, ri;
                logic [35:0] h_in;
                logic [3:0]  e_in;
                assign h_in = h_wd[o];
                assign e_in = rshift + (o == 0 ? sh1 : sh2);
                conv_reverb_ram #(.AW(LOGP - 1 + LOGB), .DW(36)) hmem (
                    .clk, .we(wsel), .wa({rpart[LOGP-1:1], sp_k}), .wd(h_in),
                    .re(1'b1), .ra(hra), .q(hq));
                conv_reverb_ram #(.AW(LOGP - 1), .DW(4)) emem (
                    .clk, .we(wsel && sp_k == '0), .wa(rpart[LOGP-1:1]), .wd(e_in),
                    .re(1'b1), .ra(hra[LOGP+LOGB-2:LOGB]), .q(eq));
                always_ff @(posedge clk) begin ho <= hq; eo <= eq; end
                conv_reverb_cmul mul (
                    .clk, .xr(xo[l][47:24]), .xi(xo[l][23:0]), .hr(ho[35:18]), .hi(ho[17:0]),
                    .e(eo), .en(en3[l][c]), .bin0(b3),
                    .tr(tr), .ti(ti), .rr(rr), .ri(ri));
                assign pr[o][2*c+l]   = tr;
                assign pi[o][2*c+l]   = ti;
                assign pr_r[o][2*c+l] = rr;
                assign pi_r[o][2*c+l] = ri;
            end
        end
    end

    // accumulate over the partitions of a bin; round to the inverse FFT input format
    logic [3:0][26:0] y_wd;                        // {L.re, L.im, R.re, R.im}
    logic [3:0]       y_ov;
    logic             a_last, y_we;
    logic [LOGB-1:0]  a_k, y_k;
    for (genvar o = 0; o < 2; o++) begin : acc
        for (genvar i = 0; i < 2; i++) begin : comp
            logic [NT-1:0][38:0]       t;
            logic [NT-1:0]             r;
            logic signed [38+KT:0]     s;
            logic                      rs;
            logic signed [ACW-1:0]     a;
            logic signed [ACW:0]       z;
            logic signed [ACW-YS:0]    y;
            conv_reverb_sum #(.N(NT)) tree (
                .clk, .t(t), .r(r), .s(s), .rs(rs));
            assign t = i == 1 ? pr[o] : pi[o];
            assign r = i == 1 ? pr_r[o] : pi_r[o];
            assign z = $signed({t_first[DT] ? ACW'(0) : a, 1'b1}) + $signed({ACW'(s), rs});
            assign y = $signed(a[ACW-1:YS]) + $signed({1'b0, a[YS-1] & (a[YS] | (|a[YS-2:0]))});
            always_ff @(posedge clk) begin
                if (t_v[DT]) a <= z[ACW:1];
                y_ov[2*(1-o)+i] <= a_last && y[ACW-YS:26] != {(ACW-YS-25){y[ACW-YS]}};
                y_wd[2*(1-o)+i] <= y[ACW-YS:26] == {(ACW-YS-25){y[ACW-YS]}} ? y[26:0]
                                                                          : {y[ACW-YS], {26{~y[ACW-YS]}}};
            end
        end
    end
    always_ff @(posedge clk) begin
        a_last   <= t_v[DT] && t_last[DT] && !rst;
        a_k      <= t_k[DT];
        y_we     <= a_last && !rst;
        y_k      <= a_k;
        mac_done <= y_we && (&y_k) && !rst;
    end
    conv_reverb_ram #(.AW(LOGB), .DW(108)) ymem (
        .clk, .we(y_we), .wa(y_k), .wd(y_wd), .re(1'b1), .ra(lc[LOGN-1:1]), .q(y_rd));

    // ======================================================================
    // Audio output: two blocks of buffer
    // ======================================================================
    logic             o_we, o_clip, ord, oread, olast, ofree;
    logic [LOGB-1:0]  o_n, orn;
    logic [23:0]      o_l, o_r;
    logic [48:0]      o_q;
    logic [1:0][NCH:0] ometa;                      // {overload, mask}
    logic [NCH-1:0]   smask;
    function automatic logic [24:0] rnd_out(input logic signed [26:0] v);   // drop one bit, clip
        logic signed [26:0] t;
        t = $signed({v[26], v[26:1]}) + $signed({1'b0, v[0] & v[1]});
        rnd_out = t[26:23] == {4{t[26]}} ? {1'b0, t[23:0]} : {1'b1, t[26], {23{~t[26]}}};
    endfunction
    logic c_l, c_r;
    always_ff @(posedge clk) begin
        o_we <= u_rd[2] && job == T_V && !rst;
        o_n  <= u_c[2][LOGB-1:0];
        {c_l, o_l} <= rnd_out(rd_re);
        {c_r, o_r} <= rnd_out(rd_im);
    end
    assign o_clip  = c_l || c_r;
    assign ovl_set = l_ov || (|y_ov) || (jst == J_READ && job == T_V && fft_ovf);
    conv_reverb_ram #(.AW(LOGB + 1), .DW(49)) obuf (
        .clk, .we(o_we), .wa({owr, o_n}), .wd({o_clip, o_l, o_r}),
        .re(oread), .ra({ord, orn}), .q(o_q));
    assign {m_clip, m_left, m_right} = o_q;
    assign oread = outcnt != '0 && (!m_valid || m_ready);
    assign ofree = oread && (&orn);                // last read of a block: its buffer may be refilled
    always_comb for (int c = 0; c < NCH; c++) smask[c] = slen[c] != '0;
    always_ff @(posedge clk)
        if (rst) begin
            m_valid <= 1'b0; m_last <= 1'b0; m_ovl <= 1'b0; m_mask <= '0;
            ord <= 1'b0; orn <= '0; outcnt <= '0; ometa <= '0;
        end else begin
            if (m_ready) m_valid <= 1'b0;
            if (oread) begin
                m_valid <= 1'b1;
                m_last  <= &orn;
                {m_ovl, m_mask} <= ometa[ord];
                orn <= orn + 1'b1;
                if (&orn) ord <= !ord;
            end
            if (v_finish) ometa[owr] <= {blk_ovl, smask};
            outcnt <= outcnt + 2'(v_finish) - 2'(ofree);
        end
endmodule
