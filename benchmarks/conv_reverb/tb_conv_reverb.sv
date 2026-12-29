// Self-checking testbench for conv_reverb. The reference is the definition of the function, a direct
// time-domain convolution in floating point; it contains no transform, no blocks and no fixed-point steps.
// The DUT rounds, so results are compared with a tolerance derived from the signals of each block. With
// N = 2B, energies relative to full scale, in output LSBs:
//   sigma^2 = (KS * 2^23)^2 * sum over sources and partitions p of
//                 (energy of the input window of p) * (gain of IR partition p) / N
//             where each factor is that of the signal itself plus a quarter of that of the signal sharing its
//             transform (sources 2k and 2k+1, left and right): some of the twiddle error of one shows up in
//             the other, which matters when that one is much louder
//           + N/8 * (energy of the impulse responses) + N/24 + 1/8
// The gain is the energy of the partition, right for spectra without a dominant bin; for constant responses it
// is the square of their sum, since a constant input then puts everything in one bin.
// KS = 1.2e-5 covers the 18-bit twiddles and IR spectra, N/8 the 24-bit source spectra (1/12 LSB^2 per bin plus
// the forward transform), N/24 the inverse transform (rounding of the N input bins and of the stages, in half
// LSBs), 1/8 the output rounding.
// Outside directed overload tests, both ears must be within 6 sigma and the RMS of error/sigma below 1.1.
// During overload the bench checks the block flag and, for selected steady-state inputs, clipped polarity.
// Where the last two terms dominate, the mean error is checked as well: truncation instead of rounding in the
// inverse transform shifts it by -1.7 LSB for N = 128, but hardly moves the rms.
// scripts/sim.sh conv_reverb runs a short regression at the default hardware size (ENVS=128).
// For the extended regression run these commands from the benchmark directory, with MASK set to 95
// for envs a,b,c,d,e,g, then to 32 for env f (complete default-size history):
//   iverilog -g2012 -s tb_conv_reverb -Ptb_conv_reverb.ENVS=$MASK -o /tmp/cr.vvp tb_conv_reverb.sv conv_reverb.sv
//   vvp -n /tmp/cr.vvp
// Extended environments:
//   env a: 8 sources, B = 64, 8 partitions: all features, dense responses, random timing
//   env b: 2 sources, B = 8, 1024 partitions: full partition range, history longer than the response
//   env c: default size (8 sources, B = 64, 1024 partitions): full-length load, cycle count of a block
//   env d: 8 sources, B = 8, 8 partitions, and env e: the smallest size (2 sources, B = 4, 4 partitions):
//          random loads at any phase, flushes, frame errors, resets under load; env e sweeps the reset
//          instant clock by clock, also during an overload
//   env f: default size with the complete history in use; 54 min 36 s in the original standalone run
//   env g: 2 sources, B = 4, 64 partitions: resets when the products of a block take longer than the arrival and
//          the transforms of the next one
`timescale 1ns/1ps

module cr_env #(
    parameter int NCH = 8, LOGB = 6, LOGP = 3,
    parameter int SCEN = 0,
    parameter int SEED = 0,
    parameter int MAXF = 8192,          // audio frames
    parameter int MAXT = 1024           // nonzero taps per response
) (input logic clk, output logic finished, output int errors);
    localparam int B = 1 << LOGB, P = 1 << LOGP, CW = $clog2(NCH), NV = 4;
    localparam real FS = 8388608.0;
    localparam real KS = 1.2e-5;

    logic              rst, s_valid, s_ready, s_sof, s_flush, m_valid, m_ready, m_last, m_clip, m_ovl;
    logic [23:0]       s_data, m_left, m_right, ir_left, ir_right;
    logic [NCH-1:0]    m_mask;
    logic              ir_valid, ir_ready, ir_first, ir_last, ir_done;
    logic [CW-1:0]     ir_chan;
    conv_reverb #(.NCH(NCH), .LOGB(LOGB), .LOGP(LOGP)) dut (.*);

    int seed, cyc;
    initial begin seed = 32'h1234 + SCEN + 1000 * SEED; errors = 0; finished = 0; cyc = 0; end
    always @(posedge clk) cyc <= cyc + 1;
    function automatic int rnd(input int n);
        rnd = int'($unsigned($random(seed)) % n);
    endfunction
    function automatic real rreal(input real a);      // uniform in -a..a
        rreal = a * (real'($unsigned($random(seed))) / 2147483648.0 - 1.0);
    endfunction
    function automatic int quant(input real v);
        quant = v >= FS - 1.0 ? 8388607 : v <= -FS ? -8388608 : int'(v);
    endfunction
    function automatic real sx(input logic [23:0] v);
        sx = real'($signed(v));
    endfunction

    // ---------------- model state ----------------
    // audio history; nf complete frames. Block b starts from silence if bfresh[b].
    real xs [NCH*MAXF];
    real ex [NCH*(MAXF/B+1)];                         // energy per source and block, full scale = 1
    bit  bfresh [MAXF/B+1];
    int  tin [MAXF/B+1];                              // cycle in which the block was complete
    int  nf, hstart, eblk;                            // hstart: first frame of the visible history
    // impulse responses: versions of tap lists
    int  tix [NCH*NV*MAXT];
    real tl [NCH*NV*MAXT], tr [NCH*NV*MAXT];
    int  nt [NCH*NV];
    real ehl [NCH*NV*P], ehr [NCH*NV*P];              // energy per partition
    real ghl [NCH*NV*P], ghr [NCH*NV*P];              // squared gain per partition (see the header)
    int  vnew [NCH], t0 [NCH], t1 [NCH];              // newest version, cycles of its ir_first and ir_done
    int  vold [NCH];                                  // version before it, -1: none
    int  use_v [NCH];                                 // version used by the block at the output, -1: none
    // statistics
    int  nout, nblk, n_clip, n_ovl, n_muted, n_switch, n_stall;
    real e2, maxr;
    int  first_out, blk_cycles;

    task fail(input string msg);
        begin
            errors = errors + 1;
            if (errors <= 20) $display("ERROR env %0d cycle %0d out %0d: %s", SCEN, cyc, nout, msg);
        end
    endtask

    task clear_model;
        int i;
        begin
            nf = 0; nout = 0; mid = 0; hstart = 0; eblk = 0;
            for (i = 0; i < NCH; i++) begin
                vnew[i] = -1; vold[i] = -1; use_v[i] = -1; t0[i] = -1; t1[i] = -1;
            end
            for (i = 0; i <= MAXF/B; i++) bfresh[i] = 0;
            for (i = 0; i < NCH*(MAXF/B+1); i++) ex[i] = 0.0;
        end
    endtask

    task do_reset(input int n);                       // n clocks
        begin
            #1 rst = 1; s_valid = 0; s_sof = 0; s_flush = 0; s_data = '0;
            ir_valid = 0; ir_first = 0; ir_last = 0; ir_chan = '0; ir_left = '0; ir_right = '0;
            repeat (n) @(posedge clk);
            clear_model;
            #1 rst = 0;
        end
    endtask

    // ---------------- audio driver ----------------
    int sgap;                                         // percent of idle cycles before a sample
    int sper;                                         // or: sper to 2*sper-1 idle cycles before a sample
    task put(input logic sof, input logic fl, input int d);
        begin
            while (rnd(100) < sgap) @(posedge clk);
            if (sper > 0) repeat (sper + rnd(sper)) @(posedge clk);
            #1 s_valid = 1; s_sof = sof; s_flush = fl; s_data = d[23:0];
            @(posedge clk);
            while (!s_ready) begin n_stall = n_stall + 1; @(posedge clk); end
            #1 s_valid = 0; s_sof = 0; s_flush = 0; s_data = 24'hxxxxxx;
        end
    endtask

    int  xkind;                                       // 0 silence, 1 noise, 2 full-scale square/noise mix, 3 impulses, 4 DC,
                                                      // 5 Nyquist, 6 cosine of period 4, 7 one impulse per block
    real xamp;
    int  fr [NCH];
    task frame(input bit fl);
        int c, fc;
        begin
            fc = fl ? rnd(NCH) : -1;
            for (c = 0; c < NCH; c++) begin
                case (xkind)
                    0:       fr[c] = 0;
                    1:       fr[c] = quant(rreal(xamp * FS));
                    2:       fr[c] = c[0] ? (((nf >> (c + 1)) & 1) != 0 ? 8388607 : -8388608) : quant(rreal(FS));
                    3:       fr[c] = nf % (13 + 2 * c) == c ? quant(xamp * FS) : 0;
                    5:       fr[c] = quant(nf[0] ? -xamp * FS : xamp * FS);
                    6:       fr[c] = quant(xamp * FS * (nf % 2 == 1 ? 0.0 : nf % 4 == 0 ? 1.0 : -1.0));
                    7:       fr[c] = nf % B == 10 ? quant(xamp * FS) : 0;
                    default: fr[c] = quant(xamp * FS);
                endcase
            end
            // the model is updated before the last sample is taken, so it is ready when the output appears
            for (c = 0; c < NCH; c++) begin
                if (c == NCH - 1) begin
                    for (int i = 0; i < NCH; i++) begin
                        xs[i*MAXF + nf] = real'(fr[i]);
                        ex[i*(MAXF/B+1) + nf/B] = ex[i*(MAXF/B+1) + nf/B] + (real'(fr[i])/FS) * (real'(fr[i])/FS);
                    end
                    if (fl) bfresh[nf/B] = 1;
                end
                put(c == 0, c == fc, fr[c]);
            end
            nf = nf + 1;
            mid = 0;
            if (nf % B == 0) tin[nf/B - 1] = cyc;
        end
    endtask
    task frames(input int n);
        for (int i = 0; i < n; i++) frame(0);
    endtask
    bit mid;                                          // the last frame sent was a partial one
    // the first k samples of a frame that is never finished; fl: flush on the last of them
    task partial(input int k, input bit fl);
        begin
            if (fl) bfresh[nf/B] = 1;
            for (int i = 0; i < k; i++) put(i == 0, fl && i == k - 1, 24'h7abcde);
            mid = 1;
        end
    endtask
    // samples where a start of frame is due; must be dropped, their flush too (not after a partial frame,
    // which they would continue)
    task orphans(input int k);
        if (!mid) for (int i = 0; i < k; i++) put(0, 1, 24'h654321);
    endtask

    // ---------------- impulse response driver ----------------
    int  igap, lastc;
    real gl [65536], gr [65536];                      // response being built
    task irput(input logic f, input logic l, input int c, input int a, input int b);
        begin
            while (rnd(100) < igap) @(posedge clk);
            #1 ir_valid = 1; ir_first = f; ir_last = l; ir_chan = f ? CW'(c) : CW'($random(seed));
            ir_left = a[23:0]; ir_right = b[23:0];
            @(posedge clk);
            while (!ir_ready) @(posedge clk);
            #1 ir_valid = 0; ir_first = 0; ir_last = 0; ir_left = 24'hxxxxxx; ir_right = 24'hxxxxxx;
        end
    endtask
    // kinds: 0 dense decaying noise, decay by amp2 over the length; 1 sparse, n taps, first and last used;
    //        2 single tap of amplitude amp at tap 'arg'; 3 dense constant amplitude amp;
    //        4 the same with alternating sign; 5 tap 0 on the left, tap 'arg' on the right
    // 'extra' samples beyond the length are sent and must be ignored. abandon: stop without ir_last.
    task load(input int c, input int kind, input int length, input real amp, input real amp2,
              input int arg, input int extra, input bit abandon);
        int v, k, i, tot;
        real a, q;
        begin
            for (i = 0; i < length; i++) begin gl[i] = 0.0; gr[i] = 0.0; end
            case (kind)
                0: for (i = 0; i < length; i++) begin
                       a = amp * $pow(amp2, real'(i) / real'(length));
                       gl[i] = real'(quant(rreal(a * FS)));
                       gr[i] = real'(quant(rreal(a * FS * 0.3)));       // ears with different levels
                   end
                1: for (k = 0; k < arg; k++) begin
                       i = k == 0 ? 0 : k == 1 ? length - 1 : k == 2 ? length / 2 : rnd(length);
                       gl[i] = real'(quant(rreal(amp * FS)));
                       gr[i] = real'(quant(rreal(amp * FS)));
                   end
                2: begin gl[arg] = real'(quant(amp * FS)); gr[arg] = real'(quant(amp2 * FS)); end
                5: begin gl[0] = real'(quant(amp * FS)); gr[arg] = real'(quant(amp2 * FS)); end
                default: for (i = 0; i < length; i++) begin
                       a = kind == 4 && i % 2 == 1 ? -1.0 : 1.0;
                       gl[i] = real'(quant(a * amp * FS)); gr[i] = real'(quant(a * amp2 * FS));
                   end
            endcase
            v = (vnew[c] + 1) % NV;
            lastc = c;
            if (!abandon) begin
                k = 0;
                for (i = 0; i < P; i++) begin ehl[(c*NV+v)*P+i] = 0.0; ehr[(c*NV+v)*P+i] = 0.0;
                    ghl[(c*NV+v)*P+i] = 0.0; ghr[(c*NV+v)*P+i] = 0.0; end
                for (i = 0; i < length; i++) if (gl[i] != 0.0 || gr[i] != 0.0) begin
                    tix[(c*NV+v)*MAXT+k] = i; tl[(c*NV+v)*MAXT+k] = gl[i]; tr[(c*NV+v)*MAXT+k] = gr[i];
                    ehl[(c*NV+v)*P+i/B] = ehl[(c*NV+v)*P+i/B] + (gl[i]/FS) * (gl[i]/FS);
                    ehr[(c*NV+v)*P+i/B] = ehr[(c*NV+v)*P+i/B] + (gr[i]/FS) * (gr[i]/FS);
                    ghl[(c*NV+v)*P+i/B] = ghl[(c*NV+v)*P+i/B] + $abs(gl[i]/FS);
                    ghr[(c*NV+v)*P+i/B] = ghr[(c*NV+v)*P+i/B] + $abs(gr[i]/FS);
                    k = k + 1;
                end
                for (i = 0; i < P; i++) begin
                    ghl[(c*NV+v)*P+i] = kind == 3 || kind == 4 ? $pow(ghl[(c*NV+v)*P+i], 2.0) : ehl[(c*NV+v)*P+i];
                    ghr[(c*NV+v)*P+i] = kind == 3 || kind == 4 ? $pow(ghr[(c*NV+v)*P+i], 2.0) : ehr[(c*NV+v)*P+i];
                end
                nt[c*NV+v] = k;
            end
            tot = length + extra;
            for (i = 0; i < tot; i++) begin
                irput(i == 0, !abandon && i == tot - 1, c, i < length ? int'(gl[i]) : 8388607,
                      i < length ? int'(gr[i]) : -8388608);
                if (i == 0) begin
                    vold[c] = t1[c] < 0 ? -1 : vnew[c];
                    if (!abandon) vnew[c] = v;
                    t1[c] = -1;
                    t0[c] = cyc;
                end
            end
            if (!abandon) begin
                while (!ir_done) @(posedge clk);
                t1[c] = cyc;
            end
        end
    endtask

    // watchdog: no transfer on any interface for much longer than the longest block
    int still;
    always @(posedge clk) begin
        still <= rst || finished || (s_valid && s_ready) || (m_valid && m_ready) || (ir_valid && ir_ready) ? 0 : still + 1;
        if (still == 200000) begin
            fail("stalled");
            $fatal(1, "FAIL stalled, %0d errors in env %0d", errors, SCEN);
        end
    end

    // ---------------- output side ----------------
    int resumed_beats = 0;
    int mrdy;                                         // percent of cycles with m_ready
    always @(posedge clk) #1 m_ready = !rst && rnd(100) < mrdy;

    // payload must hold while the consumer stalls
    logic                hold;
    logic [NCH+50:0]     hpay;
    wire  [NCH+50:0]     pay = {m_last, m_clip, m_ovl, m_mask, m_left, m_right};
    always @(posedge clk) begin
        if (!rst && hold && (!m_valid || pay !== hpay)) fail("output changed while stalled");
        if (!rst && hold && m_valid && m_ready) resumed_beats++;
        hold <= !rst && m_valid && !m_ready;
        hpay <= pay;
    end

    // which response each source must have used in block b, given the mask reported with it
    task pick_versions(input int b);
        int c;
        begin
            for (c = 0; c < NCH; c++) begin
                if (m_mask[c] === 1'b0) begin
                    if (t1[c] >= 0 && tin[b] > t1[c]) fail("loaded response not used");
                    if (t0[c] < 0 && vnew[c] >= 0) fail("mute without a load");
                    if (t0[c] > tout) fail("muted before the load");
                    if (use_v[c] >= 0) n_muted = n_muted + 1;
                    use_v[c] = -1;
                end else if (m_mask[c] === 1'b1) begin
                    if (t0[c] < 0) begin fail("source without response is active"); use_v[c] = -1; end
                    else if (tin[b] > t0[c]) begin        // block started after the load began
                        if (t1[c] < 0) begin fail("incomplete response used"); use_v[c] = -1; end
                        else begin
                            if (use_v[c] != vnew[c]) n_switch = n_switch + 1;
                            use_v[c] = vnew[c];
                        end
                    end else if (t1[c] < 0 || t1[c] >= tout) use_v[c] = vold[c];
                    else fail("response replaced while a block still used the old one");
                    if (use_v[c] < 0) fail("active without a response");
                end else fail("mask is X");
            end
        end
    endtask

    int  tout;
    real sgl, sgr;
    logic [NCH-1:0] block_mask;
    logic block_ovl;
    bit  quiet;                                 // quiet: the error is mostly that of the inverse transform
    task start_block(input int b);
        int c, p, v;
        real w, nl, nr, hl, hr;
        begin
            tout = cyc;
            if (b * B + B > nf) fail("output before the block was complete");
            if (bfresh[b] || b == 0) hstart = b * B;
            pick_versions(b);
            nl = 0.0; nr = 0.0; hl = 0.0; hr = 0.0;
            for (c = 0; c < NCH; c++) if (use_v[c] >= 0) begin
                v = c * NV + use_v[c];
                for (p = 0; p < P; p++) begin
                    hl = hl + ehl[v*P+p];
                    hr = hr + ehr[v*P+p];
                    if ((b - p) * B >= hstart) begin
                        w = ex[c*(MAXF/B+1)+b-p] + 0.25 * ex[(c^1)*(MAXF/B+1)+b-p];
                        if ((b - p - 1) * B >= hstart)
                            w = w + ex[c*(MAXF/B+1)+b-p-1] + 0.25 * ex[(c^1)*(MAXF/B+1)+b-p-1];
                        nl = nl + w * (ghl[v*P+p] + 0.25 * ghr[v*P+p]);
                        nr = nr + w * (ghr[v*P+p] + 0.25 * ghl[v*P+p]);
                    end
                end
            end
            sgl = $sqrt(KS*KS*FS*FS * nl / (2.0*B) + 2.0*B/8.0 * hl + 2.0*B/24.0 + 0.125);
            sgr = $sqrt(KS*KS*FS*FS * nr / (2.0*B) + 2.0*B/8.0 * hr + 2.0*B/24.0 + 0.125);
            block_mask = m_mask;
            block_ovl = m_ovl;
            if (m_ovl !== 1'b0 && m_ovl !== 1'b1) fail("unknown block overload flag");
            quiet = KS*KS*FS*FS * (nl + nr) / (2.0*B) + 2.0*B/8.0 * (hl + hr) < 2.0*B/24.0;
            if (m_ovl) n_ovl = n_ovl + 1;
        end
    endtask

    real yl, yr;
    task check1(input real y, input logic [23:0] got, input real sg, output bit mayclip, output bit mustclip);
        real e, yc;
        begin
            mayclip  = y > FS - 1.0 - 6.0*sg || y < -FS + 6.0*sg;
            mustclip = y > FS + 6.0*sg || y < -FS - 6.0*sg;
            yc = y > FS - 1.0 ? FS - 1.0 : y < -FS ? -FS : y;
            e = (sx(got) - yc) / sg;
            if (^got === 1'bx) fail("output is X");
            else if (e > 6.0 || e < -6.0) begin
                fail($sformatf("got %0d expected %0.1f (error %0.1f sigma, sigma %0.2f)", $signed(got), y, e, sg));
            end
            if (quiet && y != 0.0) begin eq = eq + sx(got) - y; nq = nq + 1; end
            if (!mayclip) begin e2 = e2 + e*e; nchk = nchk + 1; end
            if ((e > 4.5 || e < -4.5) && e < 6.0 && e > -6.0)
                $display("large env %0d out %0d: y %0.1f error %0.1f sigma %0.2f mask %b", SCEN, nout, y, sx(got) - yc, sg, m_mask);
            if (e > maxr) maxr = e;
            if (-e > maxr) maxr = -e;
        end
    endtask

    int  nchk, nq;
    real eq;                                          // sum of signed errors of quiet blocks, LSBs
    // Overload test: a block whose output exceeds 4 times full scale must be flagged, and from pol_from blocks after
    // a flush on (steady state) the samples beyond that must be limited with the right polarity.
    bit  expect_ovl, need_ovl;
    int  pol_from, n_pol;
    task check_pol(input real y, input logic [23:0] got, input int b);
        if (y > 4.1 * FS || y < -4.1 * FS) begin
            need_ovl = 1;
            if (b - hstart / B >= pol_from) begin
                n_pol = n_pol + 1;
                if (got !== (y > 0.0 ? 24'h7fffff : 24'h800000) || !m_clip) fail("overload with wrong polarity");
            end
        end
    endtask
    always @(posedge clk) if (!rst && m_valid && m_ready) begin : chk
        int c, k, v, n, i;
        bit a0, a1, b0, b1;
        real x;
        n = nout;
        if (n % B == 0) start_block(n / B);
        else begin
            if (m_mask !== block_mask) fail("source mask changed within block");
            if (m_ovl !== block_ovl) fail("overload flag changed within block");
        end
        if (m_clip !== 1'b0 && m_clip !== 1'b1) fail("unknown sample clip flag");
        yl = 0.0; yr = 0.0;
        for (c = 0; c < NCH; c++) if (use_v[c] >= 0) begin
            v = c * NV + use_v[c];
            for (k = 0; k < nt[v]; k++) begin
                i = n - tix[v*MAXT+k];
                if (i >= hstart) begin
                    x = xs[c*MAXF + i];
                    yl = yl + x * tl[v*MAXT+k];
                    yr = yr + x * tr[v*MAXT+k];
                end
            end
        end
        yl = yl / FS; yr = yr / FS;
        if (!expect_ovl) begin
            check1(yl, m_left,  sgl, a0, b0);
            check1(yr, m_right, sgr, a1, b1);
            if (m_clip && !(a0 || a1)) fail("clip flag without clipping");
            if (!m_clip && (b0 || b1)) fail("clip flag missing");
            if (m_ovl) fail("overload flag in range");
        end else begin
            if (n % B == 0) need_ovl = 0;
            check_pol(yl, m_left, n / B);
            check_pol(yr, m_right, n / B);
            if (n % B == B - 1 && need_ovl && !m_ovl) fail("overload flag missing");
        end
        if (m_clip) n_clip = n_clip + 1;
        if (m_last !== (n % B == B - 1)) fail("m_last");
        nout = nout + 1;
        if (n % B == B - 1) nblk = nblk + 1;
    end

    task drain;                                       // all complete blocks must come out, and nothing else
        int t;
        begin
            t = 0;
            while (nout < (nf / B) * B && t < 200000) begin @(posedge clk); t = t + 1; end
            repeat (B == 64 ? 3000 : 600) @(posedge clk);
            if (nout != (nf / B) * B) fail($sformatf("%0d samples out, %0d expected", nout, (nf / B) * B));
        end
    endtask

    task note(input string what);
        begin $display("env %0d cycle %0d: %s, max so far %0.2f sigma", SCEN, cyc, what, maxr); $fflush; end
    endtask

    task report(input string name);
        begin
            $display("%s: %0d cycles, %0d blocks, %0d checks, rms %0.3f max %0.2f sigma, clip %0d ovl %0d muted %0d switched %0d stalls %0d, errors %0d",
                     name, cyc, nblk, nchk, $sqrt(e2 / nchk), maxr, n_clip, n_ovl, n_muted, n_switch, n_stall, errors);
            if ($sqrt(e2 / nchk) > 1.1) fail("rms error too large");
            if (nq > 0) $display("%s: mean error %0.3f LSB over %0d quiet samples", name, eq / nq, nq);
            if (nq > 500 && (eq / nq > 0.5 || eq / nq < -0.5)) fail("biased output");
        end
    endtask

    task covered(input bit ok, input string what);
        if (!ok) fail({"not covered: ", what});
    endtask

    int i0, c0, t;
    int i1;
    bit ld_busy;                                      // load thread active, audio must keep running
    initial begin
        rst = 1; e2 = 0.0; maxr = 0.0; nchk = 0; eq = 0.0; nq = 0; nblk = 0; n_clip = 0; n_ovl = 0; n_muted = 0; n_switch = 0; n_stall = 0;
        expect_ovl = 0; need_ovl = 0; pol_from = 0; n_pol = 0; sgap = 0; sper = 0; igap = 0; mrdy = 100; xkind = 1; xamp = 0.5; hold = 0; m_ready = 0; blk_cycles = 0;
        do_reset(1);
        case (SCEN)
            0: scen_a;
            1: scen_b;
            2: scen_c;
            5: scen_f;
            6: scen_g;
            7: scen_fast;
            default: scen_r;
        endcase
        finished = 1;
    end

    // after an overload: a quiet block sequence must be exact and unflagged again
    task recover;
        begin
            expect_ovl = 0; xkind = 1; xamp = 0.001; frame(1); frames(3*B-1); drain;
        end
    endtask
    task overload(input int kind, input real amp, input int blocks, input int pol);
        int k;
        begin
            expect_ovl = 1; pol_from = pol; k = n_pol;
            xkind = kind; xamp = amp; frame(1); frames(blocks*B-1); drain;
            covered(n_pol > k, "overload polarity");
            recover;
        end
    endtask

    task check_delay;
        begin
            // no response loaded: silence, but the right number of samples
            frames(2*B); drain;
            // one source, single full-scale negative tap: delayed and inverted on the left, half on the right
            load(3, 2, B*2, -1.0, 0.5, 77, 0, 0);
            frames(4*B); drain;
            note("delay done");
        end
    endtask

    task scen_fast;
        int v, far;
        begin
            check_delay;
            mrdy = 45;
            for (int ch = 0; ch < NCH; ch++)
                load(ch, 5, B + ch + 1, (ch+1)/64.0, -(ch+1)/96.0, B+ch, 0, 0);
            frames(3*B);
            frame(1); frames(2*B-1); drain;
            covered(nchk == 2*11*B, "both ears on every in-range sample");
            covered(resumed_beats > 0, "transfer after output stall");
            // Responses of six and seven partitions, one of them loaded again and another load left unfinished while audio runs,
            // orphan samples and partial frames. The input is slower than the processing.
            sgap = 94; igap = 10; xkind = 1; xamp = 0.7;
            load(1, 1, 7*B-3, 0.2, 0.0, 24, 0, 0);
            load(4, 0, 2*B, 0.1, 0.3, 0, 0, 0);
            fork
                begin
                    frames(B + 5); orphans(2); frames(B); partial(5, 1); frames(2*B); partial(3, 0); frames(6*B);
                end
                begin
                    load(1, 1, 6*B+7, 0.2, 0.0, 20, 0, 0);
                    load(6, 0, B, 0.1, 1.0, 0, 0, 1);
                end
            join
            sgap = 0; igap = 0; frames((B - nf % B) % B); drain;
            covered(n_muted > 0, "mute during load");
            v = NV + use_v[1]; far = use_v[1] < 0 ? 0 : tix[v*MAXT + nt[v] - 1];
            covered(far >= 6*B && nout - B - hstart >= far, "last block uses seven partitions of response and history");
            // All eight sources sum to -6 full scale on the left. Check the overload and its recovery.
            for (int ch = 0; ch < NCH; ch++) load(ch, 2, 1, -1.0, 0.0, 0, 0, 0);
            overload(4, 0.75, 3, 1);
            covered(nblk == 28 && nout == 28*B && n_ovl > 0 && n_clip > 0, "overload and recovery blocks");
            report("fast default");
        end
    endtask

    // ------------------------------------------------------------------ env a
    task scen_a;
        begin
            check_delay;
            // dense decaying responses, one source after the other, lengths around the partition size
            load(0, 0, P*B, 0.05, 0.001, 0, 0, 0);
            load(1, 0, B, 0.1, 0.1, 0, 0, 0);
            load(2, 0, B+1, 0.1, 0.1, 0, 0, 0);
            load(4, 0, 1, 0.9, 1.0, 0, 0, 0);
            load(5, 0, 3*B-1, 0.05, 0.01, 0, 0, 0);
            load(6, 1, P*B, 0.4, 0.0, 10, 0, 0);
            load(7, 0, P*B-3, 0.02, 0.0001, 0, 0, 0);
            xkind = 1; xamp = 0.9; frames((P+3)*B);
            xkind = 3; xamp = -1.0; frames(4*B);
            xkind = 0; frames((P+2)*B);               // tails ring out into silence
            drain;
            note("dense done");
            // loads while audio runs, with gaps, output stalls and frame errors; the input is slower than the
            // processing (about 8500 cycles per block), so it is known which response a block must use
            sgap = 94; mrdy = 60; igap = 10; xkind = 1; xamp = 0.7;
            fork
                begin
                    for (i0 = 0; i0 < 18; i0++) begin
                        frames(rnd(B)); orphans(rnd(3));
                        if (i0 % 4 == 1) partial(1 + rnd(NCH - 1), 0);
                        if (i0 % 6 == 5) partial(1 + rnd(NCH - 1), 1);
                        if (i0 % 6 == 2) frame(1);
                        frames(rnd(2*B));
                    end
                    frames(4*B);
                end
                begin
                    load(3, 0, 5*B+7, 0.08, 0.01, 0, 0, 0);
                    load(0, 0, 2*B, 0.1, 1.0, 0, 0, 1);                 // abandoned, then again
                    load(0, 0, 2*B+9, 0.1, 0.2, 0, 0, 0);
                    load(6, 1, P*B, 0.3, 0.0, 12, 2*B+5, 0);            // longer than the store
                    load(6, 1, 4*B, 0.3, 0.0, 12, 0, 0);
                    load(1, 0, 10, 0.3, 0.2, 0, 0, 0);
                    load(4, 0, P*B, 0.05, 0.01, 0, 0, 0);
                end
            join
            sgap = 0; frames((B - nf % B) % B); drain;
            note("running loads done");
            // a loaded response that is quiet needs the block exponent: impulse, then only the tail
            load(2, 0, P*B, 0.0002, 0.05, 0, 0, 0);
            for (i0 = 0; i0 < NCH; i0++) if (i0 != 2) load(i0, 2, 1, 0.0, 0.0, 0, 0, 0);
            frame(1); frames(B-1); xkind = 0; frames(P*B); drain;
            note("quiet tail done");
            // backlog in and out: input as fast as accepted, slow consumer
            xkind = 1; xamp = 0.9; mrdy = 3;
            load(5, 0, 4*B, 0.1, 0.1, 0, 0, 0);
            frames(12*B); mrdy = 100; drain;
            note("backlog done");
            // output clipping within the internal range: DC of 0.5 into a response with sum 5
            load(5, 3, 2*B, 5.0/(2*B), -5.0/(2*B), 0, 0, 0);
            xkind = 4; xamp = 0.5; frames(5*B); drain;
            covered(n_clip > 100, "clipping");
            if (n_ovl != 0) fail("overload without cause");
            note("clipping done");
            // internal overload is flagged, and is over once the input is quiet again
            expect_ovl = 1; c0 = n_ovl; pol_from = 1000;   // level steps: many bins saturate, no defined polarity
            load(5, 3, P*B, 0.99, 0.99, 0, 0, 0);
            xkind = 4; xamp = 0.99; frames(4*B); drain;
            covered(n_ovl > c0, "overload flag");
            recover;
            // The three places that can saturate, one at a time (in steady state).
            for (i0 = 0; i0 < NCH; i0++) load(i0, 2, 1, -1.0, 0.0, 0, 0, 0);
            overload(4, 0.75, 3, 1);                  // accumulator output: DC of -6 is in one bin
            for (i0 = 0; i0 < NCH; i0++) load(i0, 2, 1, -1.0, 0.5, 0, 0, 0);
            overload(7, -1.0, 3, 0);                  // last FFT stages: impulse of 8, small in every bin
            for (i0 = 0; i0 < NCH; i0++) load(i0, 5, 2, 0.875, 0.875, 1, 0, 0);
            overload(6, 1.0 - 1.0/1024, 3, 1);        // L + jR: cosine and sine of 7, 3.5 per channel and bin;
                                                      // period 4 has exact twiddles, so the FFT adds no overflow
            // largest possible sums, DC and Nyquist: accumulators at their bound NCH*P/2
            for (i0 = 0; i0 < NCH; i0++) load(i0, 3, P*B, -1.0, 1.0, 0, 0, 0);
            overload(4, -1.0, P + 3, P);
            for (i0 = 0; i0 < NCH; i0++) load(i0, 4, P*B, -1.0, 1.0, 0, 0, 0);
            overload(5, -1.0, P + 3, P);
            for (i0 = 0; i0 < NCH; i0++) load(i0, 2, 1, 0.0, 0.0, 0, 0, 0);
            note("overload done");
            load(5, 0, 2*B, 0.1, 0.1, 0, 0, 0);       // no overload from here on
            // reset under load: input blocks waiting, a response being loaded, output waiting for a slow consumer
            xamp = 0.8; mrdy = 2;
            fork : busy
                load(1, 0, P*B, 0.1, 0.1, 0, 0, 0);
                frames(20*B);
                begin repeat (12000) @(posedge clk); disable busy; end
            join
            do_reset(1);
            mrdy = 100; frames(2*B); drain;           // all responses gone
            load(1, 0, 5*B, 0.1, 0.1, 0, 0, 0);
            load(6, 0, 2*B, 0.1, 0.1, 0, 0, 0);
            frames(8*B); drain;
            note("reset done");
            // full-scale input
            xkind = 2; frames(8*B); drain;
            covered(nq > 500, "quiet samples");
            covered(n_muted > 0, "mute during load");
            covered(n_switch > 8, "response change");
            covered(n_stall > 1000, "input stall");
            report("env a");
        end
    endtask

    // ------------------------------------------------------------------ env b
    task scen_b;
        begin
            // short responses while the history fills, which keeps the blocks short
            load(0, 0, 3*B, 0.1, 0.1, 0, 0, 0);
            load(1, 0, B/2, 0.2, 0.1, 0, 0, 0);
            xkind = 1; xamp = 0.8;
            frames((P - 7)*B); drain; note("history filled");
            // every partition range, first and last tap; the last partitions gain their first blocks now
            load(0, 1, P*B, 0.2, 0.0, 200, 0, 0);
            frames(16*B); drain; note("history wrapped");
            load(1, 1, P*B - 5, 0.2, 0.0, 200, 0, 0);
            frames(16*B); drain;
            // replace a response in use, at stepped offsets into the long product phase of a block: that block
            // must still be computed with the old response only. The input is slower than the processing.
            sper = 200; ld_busy = 1;
            fork
                while (ld_busy) frames(B);
                begin for (i0 = 0; i0 < 14; i0++) begin
                    @(nf);                            // next block boundary
                    while (nf % B != 0) @(nf);
                    repeat (i0 * 300) @(posedge clk);
                    load(1, 0, 2*B, 0.3, 0.8, 0, 0, 0);
                    while (use_v[1] != vnew[1]) @(posedge clk);
                end ld_busy = 0; end
            join
            sper = 0; drain; note("replacement sweep done");
            covered(n_switch >= 16, "response change");
            frames(2*B);
            frame(1); frames(12*B-1);                 // cut: only 12 blocks of history are left
            drain;
            report("env b");
        end
    endtask

    // ------------------------------------------------------------------ env c
    task scen_c;
        begin
            load(7, 1, 3*B, 0.3, 0.0, 40, 0, 0);
            load(2, 1, P*B, 0.3, 0.0, 300, 0, 0);
            note("full-length response loaded");
            xkind = 1; xamp = 0.8;
            for (i0 = 0; i0 < 24; i0++) begin
                frames(B-1);
                frame(0);
                t = cyc;
                while (nout < i0*B + 1) @(posedge clk);
                blk_cycles = cyc - t;
            end
            drain;
            $display("env c: %0d cycles from the last input sample to the first output sample with %0d partitions", blk_cycles, i0);
            if (blk_cycles > (NCH/2+1)*770 + B*(i0/2) + 100) fail("block takes longer than documented");
            report("env c");
        end
    endtask

    // ------------------------------------------------------------------ env f: default size, complete history
    task scen_f;
        begin
            load(3, 0, 3*B, 0.1, 0.1, 0, 0, 0);       // short response while the history fills
            xkind = 1; xamp = 0.8;
            for (i0 = 0; i0 < P - 6; i0++) begin
                frames(B);
                if (i0 % 64 == 63) note($sformatf("%0d blocks in", i0 + 1));
            end
            load(5, 1, P*B, 0.1, 0.0, 300, 0, 0);     // starts with the history it has, then reaches its end
            t = nout;
            frames(12*B);
            c0 = cyc;
            drain;
            covered(n_switch == 2 && nout - t >= 11*B, "full-length response with full history");
            report("env f");
        end
    endtask

    // One-clock resets under load and audio, three at each of n instants that are 'step' clocks apart. What follows
    // in the first clock after the reset is, in turn: a response of 1 to 3 samples, audio, or audio and a longer
    // response later. Every 8th run has a slow consumer and starts later, so that output is waiting.
    task reset_sweep(input int n, input int step);
        begin
            sper = 0; sgap = 0; igap = 0; xkind = 1; xamp = 0.9;
            for (i1 = 0; i1 < 3 * n; i1++) begin
                do_reset(1);
                mrdy = i1 % 8 == 7 ? 5 : 70;
                load(1, 0, 6, 0.3, 0.3, 0, 0, 0);
                fork : running
                    begin load(0, 0, P*B, 0.3, 0.3, 0, 0, 0); load(1, 0, P*B, 0.3, 0.3, 0, 0, 0); end
                    frames(100*B);
                    begin repeat ((i1 % 8 == 7 ? 100*B : 1) + step * (i1 / 3)) @(posedge clk); disable running; end
                join
                do_reset(1);
                mrdy = 70;
                case (i1 % 3)
                    0: load(rnd(NCH), 2, 1 + rnd(3), 0.9, -0.7, 0, 0, 0);
                    1: frames(3*B);
                    default: begin
                        frames(B + 1);
                        load(rnd(NCH), 0, 1 + rnd(P*B), 0.3, 0.3, 0, 0, 0);
                    end
                endcase
                frames(3*B - nf % B); drain;
            end
        end
    endtask

    // The same during a steady overload, at n consecutive clocks: no response is loaded after the reset, so the
    // blocks that follow at once are silent and must not carry m_ovl.
    task reset_overload(input int n);
        begin
            sper = 0; sgap = 0; igap = 0; mrdy = 100;
            for (i1 = 0; i1 < n; i1++) begin
                do_reset(1);
                expect_ovl = 1; pol_from = 1000; c0 = n_ovl;
                load(0, 3, P*B, 0.99, 0.99, 0, 0, 0);
                load(1, 3, P*B, 0.99, 0.99, 0, 0, 0);
                xkind = 4; xamp = 0.99;
                fork : loud
                    frames(400*B);
                    begin repeat (700 + i1) @(posedge clk); disable loud; end
                join
                covered(n_ovl > c0, "overload before the reset");
                do_reset(1);
                expect_ovl = 0; pol_from = 0;
                xkind = 1; xamp = 0.001; frames(2*B); drain;
            end
        end
    endtask

    // ------------------------------------------------------------------ env g
    // Full-length responses and a full history: the products of a block take B*P/2 clocks. Resets at stepped
    // offsets over more than a block period, then at once audio (silent output expected) or a short response.
    task scen_g;
        begin
            sper = 0; sgap = 0; igap = 0; mrdy = 100; xkind = 1; xamp = 0.9;
            for (i1 = 0; i1 < 48; i1++) begin
                do_reset(1);
                load(0, 0, P*B, 0.03, 0.3, 0, 0, 0);
                load(1, 0, P*B, 0.03, 0.3, 0, 0, 0);
                frames(P*B);
                fork : running
                    frames(100*B);
                    begin repeat (200 + 7 * i1) @(posedge clk); disable running; end
                join
                do_reset(1);
                if (i1 % 4 == 3) load(rnd(NCH), 2, 1 + rnd(3), 0.9, -0.7, 0, 0, 0);
                frames(3*B); drain;
            end
            report("env g");
        end
    endtask

    // ------------------------------------------------------------------ env d, e: random operation
    // Loads start at any phase of a block, on active and inactive sources, while the audio stream has flushes
    // and frame errors. The input leaves time for one block plus two IR transforms per block.
    int rr, k0, nld;
    task scen_r;
        begin
            nld = 0;
            for (rr = 0; rr < 4; rr++) begin
                sper = SCEN == 3 ? 16 : 70; mrdy = 80; igap = rnd(30); ld_busy = 1;
                fork
                    begin
                        repeat (40) begin
                            k0 = rnd(P*B) + 1;
                            case (rnd(6))
                                0:       load(rnd(NCH), 2, k0, rreal(0.9), rreal(0.9), rnd(k0), 0, 0);
                                1:       load(rnd(NCH), 0, rnd(3) == 0 ? P*B : k0, 0.1, 0.01, 0, rnd(5), 1);
                                2:       load(rnd(NCH), 0, k0, 0.0003, 0.02, 0, 0, 0);
                                3:       load(rnd(NCH), 0, P*B, 0.05, 0.1, 0, rnd(3*B), 0);
                                default: load(rnd(NCH), 0, k0, 0.1, 0.1, 0, 0, 0);
                            endcase
                            nld = nld + 1;
                            // samples outside a load, which must be ignored
                            if (t1[lastc] >= 0) repeat (rnd(4)) irput(0, 1'(rnd(2)), 0, 8388607, 8388607);
                            repeat (rnd(4000)) @(posedge clk);
                        end
                        ld_busy = 0;
                    end
                    while (ld_busy) begin
                        if (rnd(3) == 0) begin xkind = rnd(4) == 0 ? 0 : rnd(2) == 0 ? 3 : 1; xamp = 0.05 + real'(rnd(90)) / 100.0; end
                        frames(rnd(2*B));
                        if (rnd(8) == 0) frame(1);
                        if (rnd(4) == 0) partial(1 + rnd(NCH - 1), rnd(4) == 0);
                        if (rnd(4) == 0) orphans(1 + rnd(2));
                    end
                join
                // as fast as possible, slow consumer, no loads
                sper = 0; mrdy = 2 + rnd(20); xkind = 1; xamp = 0.9;
                frames(10*B + rnd(B));
                mrdy = 100; drain;
                // reset at a random point of a running block and load
                fork
                    begin repeat (rnd(200)) @(posedge clk); load(rnd(NCH), 0, P*B, 0.1, 0.1, 0, 0, 1); end
                    frames(2*B + rnd(B));
                join
                repeat (rnd(500)) @(posedge clk);
                if (rr != 3) do_reset(1 + rnd(2));
            end
            if (SCEN == 3) reset_sweep(20, 31);
            if (SCEN == 4) begin reset_sweep(200, 1); reset_overload(260); end
            covered(n_muted > 20, "mute during load");
            covered(n_switch > 40, "response change");
            covered(n_stall > 1000, "input stall");
            report(SCEN == 3 ? "env d" : "env e");
        end
    endtask
endmodule

module tb_conv_reverb;
    logic clk = 0;
    always #5 clk = ~clk;
    parameter int SEED = 0;                           // changes all random stimulus
    parameter int ENVS = 128;                         // bits 0..6 select a..g; bit 7 selects the fast run
    logic [7:0] fin;
    int         err [8], total;
    assign total = err[0] + err[1] + err[2] + err[3] + err[4] + err[5] + err[6] + err[7];
    if (ENVS & 1) begin : a
        cr_env #(.NCH(8), .LOGB(6), .LOGP(3),  .SCEN(0), .SEED(SEED), .MAXF(16384), .MAXT(1024)) e (.clk, .finished(fin[0]), .errors(err[0]));
    end else begin : a
        assign fin[0] = 1;
        assign err[0] = 0;
    end
    if (ENVS & 2) begin : b
        cr_env #(.NCH(2), .LOGB(3), .LOGP(10), .SCEN(1), .SEED(SEED), .MAXF(16384), .MAXT(1024)) e (.clk, .finished(fin[1]), .errors(err[1]));
    end else begin : b
        assign fin[1] = 1;
        assign err[1] = 0;
    end
    if (ENVS & 4) begin : c
        cr_env #(.NCH(8), .LOGB(6), .LOGP(10), .SCEN(2), .SEED(SEED), .MAXF(4096),  .MAXT(1024)) e (.clk, .finished(fin[2]), .errors(err[2]));
    end else begin : c
        assign fin[2] = 1;
        assign err[2] = 0;
    end
    if (ENVS & 8) begin : d
        cr_env #(.NCH(8), .LOGB(3), .LOGP(3),  .SCEN(3), .SEED(SEED), .MAXF(16384), .MAXT(64)) e (.clk, .finished(fin[3]), .errors(err[3]));
    end else begin : d
        assign fin[3] = 1;
        assign err[3] = 0;
    end
    if (ENVS & 16) begin : e
        cr_env #(.NCH(2), .LOGB(2), .LOGP(2),  .SCEN(4), .SEED(SEED), .MAXF(16384), .MAXT(16)) e (.clk, .finished(fin[4]), .errors(err[4]));
    end else begin : e
        assign fin[4] = 1;
        assign err[4] = 0;
    end
    if (ENVS & 32) begin : f                          // full history at default size
        cr_env #(.NCH(8), .LOGB(6), .LOGP(10), .SCEN(5), .SEED(SEED), .MAXF(68000), .MAXT(1024)) e (.clk, .finished(fin[5]), .errors(err[5]));
    end else begin : f
        assign fin[5] = 1;
        assign err[5] = 0;
    end
    if (ENVS & 64) begin : g
        cr_env #(.NCH(2), .LOGB(2), .LOGP(6),  .SCEN(6), .SEED(SEED), .MAXF(16384), .MAXT(256)) e (.clk, .finished(fin[6]), .errors(err[6]));
    end else begin : g
        assign fin[6] = 1;
        assign err[6] = 0;
    end
    if (ENVS & 128) begin : fast
        cr_env #(.NCH(8), .LOGB(6), .LOGP(10), .SCEN(7), .SEED(SEED), .MAXF(2048), .MAXT(128)) e (.clk, .finished(fin[7]), .errors(err[7]));
    end else begin : fast
        assign fin[7] = 1;
        assign err[7] = 0;
    end
    initial begin
        #1;
        wait (&fin);
        if (total != 0) $fatal(1, "FAIL ENVS=%0d errors=%0d", ENVS, total);
        case (ENVS)
            128: $display("PASS fast default-size regression");
            95:  $display("PASS extended regression");
            32:  $display("PASS default-size full history");
            default: $display("partial run ENVS=%0d, %0d errors", ENVS, total);
        endcase
        $finish;
    end
    initial begin
        #400000000;
        $fatal(1, "FAIL timeout (finished fast,g..a = %b)", fin);
    end
endmodule
