// =============================================================================
// fft2d_correlator.v
// 2D 64x64 Complex Radix-4 FFT + Spectral Matched-Filter + 2D IFFT Correlator
//
// Architecture:
//   - 4 parallel 64-point 3-stage pipelined Radix-4 DIF FFT engines
//     (4 rows/cycle in Row-FFT/IFFT, 4 cols/cycle in Col-FFT/IFFT)
//   - 2 ping-pong 256-bank (16 sub-tiles x 16 banks x 16-deep x 32b)
//     block-diagonal conflict-free transpose BRAMs (BufA, BufB)
//   - Shared 2-stage pipelined 16-element read unswizzler & write swizzler
//   - 64-bank x 64-deep x 32b Kernel BRAM + 64-way authentic 4-multiply
//     complex spectral matched-filter multiplier bank (Q1.14)
//   - 64-way pipelined magnitude-squared + 6-stage binary argmax/energy tree
//     2D peak & SNR detector
//   - Runtime-loadable 64-entry Q1.14 twiddle register bank (reset-initialized
//     to exact W_64^m = cos(2*pi*m/64) - j*sin(2*pi*m/64))
//   - Programmable per-stage radix-4 scaling schedules (default unitary
//     >>1 per stage = 1/8 per 1D pass = 1/64 per 2D FFT/IFFT -> exact 1.0
//     roundtrip gain)
//
// Host Interface (152 pins total, 16-bit half-word I/Q bus):
//   host_sel == 2'd0: Image BRAM (BufA), host_addr = {y[5:0], x[5:0], is_im}
//                     Write is_im=0 (re) first, then is_im=1 (im) to commit.
//   host_sel == 2'd1: Kernel BRAM,       host_addr = {v[5:0], u[5:0], is_im}
//                     Write is_im=0 (re) first, then is_im=1 (im) to commit.
//   host_sel == 2'd2: Twiddle table,     host_addr[6:0] = {m[5:0], is_im}
//   host_sel == 2'd3: Scale config,      host_wdata = {4'b0, inv_scale[5:0], fwd_scale[5:0]}
//   host_re  == 1'b1: Read Output Correlation BRAM (BufB) at {y[5:0], x[5:0], is_im}
//                     (4-cycle pipelined latency, indicated by host_rvalid).
//
// Processing flow after `start` pulse:
//   Pass 1: Row 1D FFT  (BufA -> BufB, 4 rows/cycle)
//   Pass 2: Col 1D FFT  (BufB -> BufA, 4 cols/cycle) -> 2D spectrum F(v,u)
//   Pass 3: Spectral MF (BufA * KernelBRAM -> conj(F * H_eff) -> BufB, 64 pts/cycle)
//           where H_eff = conj(H) if cfg_conj_kernel else H
//   Pass 4: Inv Row FFT (BufB -> BufA, 4 rows/cycle)
//   Pass 5: Inv Col FFT + conj (BufA -> BufB, 4 cols/cycle) -> 2D correlation C(y,x)
//   Pass 6: 2D Peak & SNR Scan (BufB -> peak_x, peak_y, peak_mag2, total_energy)
// =============================================================================

`timescale 1ns/1ps

// -----------------------------------------------------------------------------
// Simple Dual-Port Synchronous BRAM (1R1W)
// -----------------------------------------------------------------------------
module sdp_bram #(
    parameter DEPTH  = 16,
    parameter ADDR_W = 4,
    parameter DATA_W = 32
) (
    input  wire              clk,
    input  wire              we,
    input  wire [ADDR_W-1:0] waddr,
    input  wire [DATA_W-1:0] wdata,
    input  wire              re,
    input  wire [ADDR_W-1:0] raddr,
    output reg  [DATA_W-1:0] rdata
);
    reg [DATA_W-1:0] mem [0:DEPTH-1];

    always @(posedge clk) begin
        if (we)
            mem[waddr] <= wdata;
        if (re)
            rdata <= mem[raddr];
    end
endmodule

// -----------------------------------------------------------------------------
// Authentic 4-Multiply Signed 16x16 Complex Multiplier (Q1.14)
// Latency: 3 cycles. Shallow logic depth (<= 2 LUTs/stage).
// Computes round((a * b) / 2^14) with saturation, plus optional output conjugate.
// -----------------------------------------------------------------------------
module cmul_q14 (
    input  wire               clk,
    input  wire               en,
    input  wire               conj_out,
    input  wire signed [15:0] a_r,
    input  wire signed [15:0] a_i,
    input  wire signed [15:0] b_r,
    input  wire signed [15:0] b_i,
    output reg  signed [15:0] y_r,
    output reg  signed [15:0] y_i
);
    // Stage 1: 4 real 16x16 signed multipliers
    reg signed [31:0] p_rr, p_ii, p_ri, p_ir;
    reg               conj_s1;

    // Stage 2: 33-bit signed add/sub, keep bits [32:13] (19-bit quotient + 1 rounding bit)
    wire signed [32:0] sum_r_w = {p_rr[31], p_rr} - {p_ii[31], p_ii};
    wire signed [32:0] sum_i_w = {p_ri[31], p_ri} + {p_ir[31], p_ir};

    reg signed [18:0] hi_r, hi_i;
    reg               rnd_r, rnd_i;
    reg               conj_s2;

    // Stage 3: Half-LSB rounding + 19-to-16 saturation + optional conjugate
    wire signed [18:0] rr_w = hi_r + {18'd0, rnd_r};
    wire signed [18:0] ri_w = hi_i + {18'd0, rnd_i};

    wire ovf_pos_r = (!rr_w[18]) && (|rr_w[17:15]);
    wire ovf_neg_r = ( rr_w[18]) && (~&rr_w[17:15]);
    wire signed [15:0] sat_r = ovf_pos_r ? 16'sd32767 :
                               ovf_neg_r ? -16'sd32768 : rr_w[15:0];

    wire ovf_pos_i = (!ri_w[18]) && (|ri_w[17:15]);
    wire ovf_neg_i = ( ri_w[18]) && (~&ri_w[17:15]);
    wire signed [15:0] sat_i = ovf_pos_i ? 16'sd32767 :
                               ovf_neg_i ? -16'sd32768 : ri_w[15:0];

    wire signed [15:0] neg_i = (sat_i == -16'sd32768) ? 16'sd32767 : -sat_i;

    always @(posedge clk) begin
        if (en) begin
            p_rr    <= a_r * b_r;
            p_ii    <= a_i * b_i;
            p_ri    <= a_r * b_i;
            p_ir    <= a_i * b_r;
            conj_s1 <= conj_out;

            hi_r    <= sum_r_w[32:14];
            rnd_r   <= sum_r_w[13];
            hi_i    <= sum_i_w[32:14];
            rnd_i   <= sum_i_w[13];
            conj_s2 <= conj_s1;

            y_r     <= sat_r;
            y_i     <= conj_s2 ? neg_i : sat_i;
        end
    end
endmodule

// -----------------------------------------------------------------------------
// Single 18-bit Signed Scaling (>>0, >>1, >>2) + Round + Sat16 + Optional Negate
// Combinational helper (<= 3 LUTs) used at Stage B3 of radix4_bfly.
// -----------------------------------------------------------------------------
module scale_sat18 (
    input  wire signed [17:0] din,
    input  wire        [1:0]  sh,
    input  wire               neg_en,
    output wire signed [15:0] dout
);
    // sh == 0: saturate 18-bit directly to 16-bit
    wire ovf0_p = (!din[17]) && (|din[16:15]);
    wire ovf0_n = ( din[17]) && (~&din[16:15]);
    wire signed [15:0] s0 = ovf0_p ? 16'sd32767 :
                            ovf0_n ? -16'sd32768 : din[15:0];

    // sh == 1: round (din + 1) >>> 1, saturate 18-bit to 16-bit
    wire signed [18:0] d1 = {din[17], din} + 19'sd1;
    wire ovf1_p = (!d1[18]) && (|d1[17:16]);
    wire ovf1_n = ( d1[18]) && (~&d1[17:16]);
    wire signed [15:0] s1 = ovf1_p ? 16'sd32767 :
                            ovf1_n ? -16'sd32768 : d1[16:1];

    // sh == 2: round (din + 2) >>> 2, saturate 17-bit to 16-bit (avoids wrap at din=+131070)
    wire signed [18:0] d2 = {din[17], din} + 19'sd2;
    wire ovf2_p = (!d2[18]) && d2[17];
    wire ovf2_n = ( d2[18]) && (!d2[17]);
    wire signed [15:0] s2 = ovf2_p ? 16'sd32767 :
                            ovf2_n ? -16'sd32768 : d2[17:2];

    wire signed [15:0] sel = (sh == 2'd0) ? s0 :
                             (sh == 2'd1) ? s1 : s2;

    wire signed [15:0] neg_sel = (sel == -16'sd32768) ? 16'sd32767 : -sel;
    assign dout = neg_en ? neg_sel : sel;
endmodule

// -----------------------------------------------------------------------------
// Radix-4 DIF Butterfly (3 pipeline stages, <= 3 LUTs/stage)
//   y0 = (a + c) + (b + d)
//   y1 = (a - c) - j*(b - d)
//   y2 = (a + c) - (b + d)
//   y3 = (a - c) + j*(b - d)
// -----------------------------------------------------------------------------
module radix4_bfly (
    input  wire               clk,
    input  wire               en,
    input  wire        [1:0]  sh,
    input  wire               conj_out,
    input  wire signed [15:0] a_r, a_i,
    input  wire signed [15:0] b_r, b_i,
    input  wire signed [15:0] c_r, c_i,
    input  wire signed [15:0] d_r, d_i,
    output reg  signed [15:0] y0_r, y0_i,
    output reg  signed [15:0] y1_r, y1_i,
    output reg  signed [15:0] y2_r, y2_i,
    output reg  signed [15:0] y3_r, y3_i
);
    // Stage B1: 17-bit add/sub
    reg signed [16:0] t0_r, t0_i, t1_r, t1_i, t2_r, t2_i, t3_r, t3_i;
    reg [1:0]         sh_s1;
    reg               conj_s1;

    // Stage B2: 18-bit add/sub (note: -j*t3 = (+t3_i, -t3_r))
    reg signed [17:0] u0_r, u0_i, u1_r, u1_i, u2_r, u2_i, u3_r, u3_i;
    reg [1:0]         sh_s2;
    reg               conj_s2;

    // Stage B3: Scale + Round + Sat16 + optional output conjugate
    wire signed [15:0] w0_r, w0_i, w1_r, w1_i, w2_r, w2_i, w3_r, w3_i;
    scale_sat18 sc0r (.din(u0_r), .sh(sh_s2), .neg_en(1'b0),    .dout(w0_r));
    scale_sat18 sc0i (.din(u0_i), .sh(sh_s2), .neg_en(conj_s2), .dout(w0_i));
    scale_sat18 sc1r (.din(u1_r), .sh(sh_s2), .neg_en(1'b0),    .dout(w1_r));
    scale_sat18 sc1i (.din(u1_i), .sh(sh_s2), .neg_en(conj_s2), .dout(w1_i));
    scale_sat18 sc2r (.din(u2_r), .sh(sh_s2), .neg_en(1'b0),    .dout(w2_r));
    scale_sat18 sc2i (.din(u2_i), .sh(sh_s2), .neg_en(conj_s2), .dout(w2_i));
    scale_sat18 sc3r (.din(u3_r), .sh(sh_s2), .neg_en(1'b0),    .dout(w3_r));
    scale_sat18 sc3i (.din(u3_i), .sh(sh_s2), .neg_en(conj_s2), .dout(w3_i));

    always @(posedge clk) begin
        if (en) begin
            t0_r    <= {a_r[15], a_r} + {c_r[15], c_r};
            t0_i    <= {a_i[15], a_i} + {c_i[15], c_i};
            t1_r    <= {a_r[15], a_r} - {c_r[15], c_r};
            t1_i    <= {a_i[15], a_i} - {c_i[15], c_i};
            t2_r    <= {b_r[15], b_r} + {d_r[15], d_r};
            t2_i    <= {b_i[15], b_i} + {d_i[15], d_i};
            t3_r    <= {b_r[15], b_r} - {d_r[15], d_r};
            t3_i    <= {b_i[15], b_i} - {d_i[15], d_i};
            sh_s1   <= sh;
            conj_s1 <= conj_out;

            u0_r    <= {t0_r[16], t0_r} + {t2_r[16], t2_r};
            u0_i    <= {t0_i[16], t0_i} + {t2_i[16], t2_i};
            u1_r    <= {t1_r[16], t1_r} + {t3_i[16], t3_i};
            u1_i    <= {t1_i[16], t1_i} - {t3_r[16], t3_r};
            u2_r    <= {t0_r[16], t0_r} - {t2_r[16], t2_r};
            u2_i    <= {t0_i[16], t0_i} - {t2_i[16], t2_i};
            u3_r    <= {t1_r[16], t1_r} - {t3_i[16], t3_i};
            u3_i    <= {t1_i[16], t1_i} + {t3_r[16], t3_r};
            sh_s2   <= sh_s1;
            conj_s2 <= conj_s1;

            y0_r <= w0_r; y0_i <= w0_i;
            y1_r <= w1_r; y1_i <= w1_i;
            y2_r <= w2_r; y2_i <= w2_i;
            y3_r <= w3_r; y3_i <= w3_i;
        end
    end
endmodule

// -----------------------------------------------------------------------------
// 3-Cycle Delay Register for Trivial W^0=1 Paths inside fft64_r4
// -----------------------------------------------------------------------------
module delay3_cpx (
    input  wire        clk,
    input  wire        en,
    input  wire [31:0] din,
    output wire [31:0] dout
);
    reg [31:0] d1, d2, d3;
    always @(posedge clk) begin
        if (en) begin
            d1 <= din;
            d2 <= d1;
            d3 <= d2;
        end
    end
    assign dout = d3;
endmodule

// -----------------------------------------------------------------------------
// 64-Point 3-Stage Pipelined Radix-4 DIF FFT Engine
// Throughput: 1 complete 64-point complex FFT per cycle
// Latency:    15 cycles (Stage 0: 6, Stage 1: 6, Stage 2: 3)
// Multipliers: (45 + 36) * 4 = 324 signed 16x16 $mul per instance
// -----------------------------------------------------------------------------
module fft64_r4 (
    input  wire               clk,
    input  wire               en,
    input  wire [5:0]         scale_sched,
    input  wire               conj_out,
    input  wire [64*16-1:0]   tw_re_flat,
    input  wire [64*16-1:0]   tw_im_flat,
    input  wire [64*32-1:0]   x_flat,
    output wire [64*32-1:0]   y_flat
);
    // Delay scale_sched and conj_out to align with Stage 1 (cycle 6) and Stage 2 (cycle 12)
    (* mem2reg *) reg [1:0] sh1_pipe [0:5];
    (* mem2reg *) reg [1:0] sh2_pipe [0:11];
    (* mem2reg *) reg       conj_pipe [0:11];
    integer   k;

    always @(posedge clk) begin
        if (en) begin
            sh1_pipe[0]  <= scale_sched[3:2];
            sh2_pipe[0]  <= scale_sched[5:4];
            conj_pipe[0] <= conj_out;
            for (k = 1; k < 6; k = k + 1)
                sh1_pipe[k] <= sh1_pipe[k-1];
            for (k = 1; k < 12; k = k + 1) begin
                sh2_pipe[k]  <= sh2_pipe[k-1];
                conj_pipe[k] <= conj_pipe[k-1];
            end
        end
    end

    wire [1:0] sh0_eff   = scale_sched[1:0];
    wire [1:0] sh1_eff   = sh1_pipe[5];
    wire [1:0] sh2_eff   = sh2_pipe[11];
    wire       conj_eff  = conj_pipe[11];

    // -------------------------------------------------------------------------
    // Stage 0: 16 butterflies (stride 16, p = 0..15) + 45 nontrivial twiddles
    // -------------------------------------------------------------------------
    wire [64*32-1:0] st0_out_flat;

    genvar p;
    generate
        for (p = 0; p < 16; p = p + 1) begin : gen_st0
            wire signed [15:0] a_r = x_flat[(p     )*32 + 16 +: 16];
            wire signed [15:0] a_i = x_flat[(p     )*32      +: 16];
            wire signed [15:0] b_r = x_flat[(p + 16)*32 + 16 +: 16];
            wire signed [15:0] b_i = x_flat[(p + 16)*32      +: 16];
            wire signed [15:0] c_r = x_flat[(p + 32)*32 + 16 +: 16];
            wire signed [15:0] c_i = x_flat[(p + 32)*32      +: 16];
            wire signed [15:0] d_r = x_flat[(p + 48)*32 + 16 +: 16];
            wire signed [15:0] d_i = x_flat[(p + 48)*32      +: 16];

            wire signed [15:0] y0_r, y0_i, y1_r, y1_i, y2_r, y2_i, y3_r, y3_i;

            radix4_bfly u_bf0 (
                .clk(clk), .en(en), .sh(sh0_eff), .conj_out(1'b0),
                .a_r(a_r), .a_i(a_i), .b_r(b_r), .b_i(b_i),
                .c_r(c_r), .c_i(c_i), .d_r(d_r), .d_i(d_i),
                .y0_r(y0_r), .y0_i(y0_i), .y1_r(y1_r), .y1_i(y1_i),
                .y2_r(y2_r), .y2_i(y2_i), .y3_r(y3_r), .y3_i(y3_i)
            );

            // Output 0 always has twiddle W^0 = 1 -> 3-cycle delay
            delay3_cpx u_d0_0 (
                .clk(clk), .en(en),
                .din({y0_r, y0_i}),
                .dout(st0_out_flat[(p)*32 +: 32])
            );

            if (p == 0) begin : gen_st0_p0
                delay3_cpx u_d0_1 (.clk(clk), .en(en), .din({y1_r, y1_i}), .dout(st0_out_flat[(p + 16)*32 +: 32]));
                delay3_cpx u_d0_2 (.clk(clk), .en(en), .din({y2_r, y2_i}), .dout(st0_out_flat[(p + 32)*32 +: 32]));
                delay3_cpx u_d0_3 (.clk(clk), .en(en), .din({y3_r, y3_i}), .dout(st0_out_flat[(p + 48)*32 +: 32]));
            end else begin : gen_st0_tw
                localparam integer M1 = p;
                localparam integer M2 = 2 * p;
                localparam integer M3 = 3 * p;

                wire signed [15:0] w1_r = tw_re_flat[M1*16 +: 16];
                wire signed [15:0] w1_i = tw_im_flat[M1*16 +: 16];
                wire signed [15:0] w2_r = tw_re_flat[M2*16 +: 16];
                wire signed [15:0] w2_i = tw_im_flat[M2*16 +: 16];
                wire signed [15:0] w3_r = tw_re_flat[M3*16 +: 16];
                wire signed [15:0] w3_i = tw_im_flat[M3*16 +: 16];

                wire signed [15:0] m1_r, m1_i, m2_r, m2_i, m3_r, m3_i;

                cmul_q14 u_cm0_1 (.clk(clk), .en(en), .conj_out(1'b0),
                    .a_r(y1_r), .a_i(y1_i), .b_r(w1_r), .b_i(w1_i), .y_r(m1_r), .y_i(m1_i));
                cmul_q14 u_cm0_2 (.clk(clk), .en(en), .conj_out(1'b0),
                    .a_r(y2_r), .a_i(y2_i), .b_r(w2_r), .b_i(w2_i), .y_r(m2_r), .y_i(m2_i));
                cmul_q14 u_cm0_3 (.clk(clk), .en(en), .conj_out(1'b0),
                    .a_r(y3_r), .a_i(y3_i), .b_r(w3_r), .b_i(w3_i), .y_r(m3_r), .y_i(m3_i));

                assign st0_out_flat[(p + 16)*32 +: 32] = {m1_r, m1_i};
                assign st0_out_flat[(p + 32)*32 +: 32] = {m2_r, m2_i};
                assign st0_out_flat[(p + 48)*32 +: 32] = {m3_r, m3_i};
            end
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Stage 1: 4 sub-FFTs x 4 butterflies (stride 4) + 36 nontrivial twiddles
    // -------------------------------------------------------------------------
    wire [64*32-1:0] st1_out_flat;

    genvar k0, q;
    generate
        for (k0 = 0; k0 < 4; k0 = k0 + 1) begin : gen_st1_k0
            for (q = 0; q < 4; q = q + 1) begin : gen_st1_q
                localparam integer BASE = 16 * k0 + q;

                wire signed [15:0] a_r = st0_out_flat[(BASE     )*32 + 16 +: 16];
                wire signed [15:0] a_i = st0_out_flat[(BASE     )*32      +: 16];
                wire signed [15:0] b_r = st0_out_flat[(BASE +  4)*32 + 16 +: 16];
                wire signed [15:0] b_i = st0_out_flat[(BASE +  4)*32      +: 16];
                wire signed [15:0] c_r = st0_out_flat[(BASE +  8)*32 + 16 +: 16];
                wire signed [15:0] c_i = st0_out_flat[(BASE +  8)*32      +: 16];
                wire signed [15:0] d_r = st0_out_flat[(BASE + 12)*32 + 16 +: 16];
                wire signed [15:0] d_i = st0_out_flat[(BASE + 12)*32      +: 16];

                wire signed [15:0] y0_r, y0_i, y1_r, y1_i, y2_r, y2_i, y3_r, y3_i;

                radix4_bfly u_bf1 (
                    .clk(clk), .en(en), .sh(sh1_eff), .conj_out(1'b0),
                    .a_r(a_r), .a_i(a_i), .b_r(b_r), .b_i(b_i),
                    .c_r(c_r), .c_i(c_i), .d_r(d_r), .d_i(d_i),
                    .y0_r(y0_r), .y0_i(y0_i), .y1_r(y1_r), .y1_i(y1_i),
                    .y2_r(y2_r), .y2_i(y2_i), .y3_r(y3_r), .y3_i(y3_i)
                );

                delay3_cpx u_d1_0 (
                    .clk(clk), .en(en),
                    .din({y0_r, y0_i}),
                    .dout(st1_out_flat[(BASE)*32 +: 32])
                );

                if (q == 0) begin : gen_st1_q0
                    delay3_cpx u_d1_1 (.clk(clk), .en(en), .din({y1_r, y1_i}), .dout(st1_out_flat[(BASE +  4)*32 +: 32]));
                    delay3_cpx u_d1_2 (.clk(clk), .en(en), .din({y2_r, y2_i}), .dout(st1_out_flat[(BASE +  8)*32 +: 32]));
                    delay3_cpx u_d1_3 (.clk(clk), .en(en), .din({y3_r, y3_i}), .dout(st1_out_flat[(BASE + 12)*32 +: 32]));
                end else begin : gen_st1_tw
                    localparam integer M1 =  4 * q;
                    localparam integer M2 =  8 * q;
                    localparam integer M3 = 12 * q;

                    wire signed [15:0] w1_r = tw_re_flat[M1*16 +: 16];
                    wire signed [15:0] w1_i = tw_im_flat[M1*16 +: 16];
                    wire signed [15:0] w2_r = tw_re_flat[M2*16 +: 16];
                    wire signed [15:0] w2_i = tw_im_flat[M2*16 +: 16];
                    wire signed [15:0] w3_r = tw_re_flat[M3*16 +: 16];
                    wire signed [15:0] w3_i = tw_im_flat[M3*16 +: 16];

                    wire signed [15:0] m1_r, m1_i, m2_r, m2_i, m3_r, m3_i;

                    cmul_q14 u_cm1_1 (.clk(clk), .en(en), .conj_out(1'b0),
                        .a_r(y1_r), .a_i(y1_i), .b_r(w1_r), .b_i(w1_i), .y_r(m1_r), .y_i(m1_i));
                    cmul_q14 u_cm1_2 (.clk(clk), .en(en), .conj_out(1'b0),
                        .a_r(y2_r), .a_i(y2_i), .b_r(w2_r), .b_i(w2_i), .y_r(m2_r), .y_i(m2_i));
                    cmul_q14 u_cm1_3 (.clk(clk), .en(en), .conj_out(1'b0),
                        .a_r(y3_r), .a_i(y3_i), .b_r(w3_r), .b_i(w3_i), .y_r(m3_r), .y_i(m3_i));

                    assign st1_out_flat[(BASE +  4)*32 +: 32] = {m1_r, m1_i};
                    assign st1_out_flat[(BASE +  8)*32 +: 32] = {m2_r, m2_i};
                    assign st1_out_flat[(BASE + 12)*32 +: 32] = {m3_r, m3_i};
                end
            end
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Stage 2: 16 butterflies (stride 1, no twiddles) + base-4 digit-reversal
    // -------------------------------------------------------------------------
    wire [64*32-1:0] st2_out_flat;

    genvar g;
    generate
        for (g = 0; g < 16; g = g + 1) begin : gen_st2
            wire signed [15:0] a_r = st1_out_flat[(4*g    )*32 + 16 +: 16];
            wire signed [15:0] a_i = st1_out_flat[(4*g    )*32      +: 16];
            wire signed [15:0] b_r = st1_out_flat[(4*g + 1)*32 + 16 +: 16];
            wire signed [15:0] b_i = st1_out_flat[(4*g + 1)*32      +: 16];
            wire signed [15:0] c_r = st1_out_flat[(4*g + 2)*32 + 16 +: 16];
            wire signed [15:0] c_i = st1_out_flat[(4*g + 2)*32      +: 16];
            wire signed [15:0] d_r = st1_out_flat[(4*g + 3)*32 + 16 +: 16];
            wire signed [15:0] d_i = st1_out_flat[(4*g + 3)*32      +: 16];

            wire signed [15:0] y0_r, y0_i, y1_r, y1_i, y2_r, y2_i, y3_r, y3_i;

            radix4_bfly u_bf2 (
                .clk(clk), .en(en), .sh(sh2_eff), .conj_out(conj_eff),
                .a_r(a_r), .a_i(a_i), .b_r(b_r), .b_i(b_i),
                .c_r(c_r), .c_i(c_i), .d_r(d_r), .d_i(d_i),
                .y0_r(y0_r), .y0_i(y0_i), .y1_r(y1_r), .y1_i(y1_i),
                .y2_r(y2_r), .y2_i(y2_i), .y3_r(y3_r), .y3_i(y3_i)
            );

            assign st2_out_flat[(4*g    )*32 +: 32] = {y0_r, y0_i};
            assign st2_out_flat[(4*g + 1)*32 +: 32] = {y1_r, y1_i};
            assign st2_out_flat[(4*g + 2)*32 +: 32] = {y2_r, y2_i};
            assign st2_out_flat[(4*g + 3)*32 +: 32] = {y3_r, y3_i};
        end
    endgenerate

    // Base-4 digit reversal: y[{k2, k1, k0}] = st2_out[{k0, k1, k2}]
    genvar d2, d1, d0;
    generate
        for (d2 = 0; d2 < 4; d2 = d2 + 1) begin : gen_rev_d2
            for (d1 = 0; d1 < 4; d1 = d1 + 1) begin : gen_rev_d1
                for (d0 = 0; d0 < 4; d0 = d0 + 1) begin : gen_rev_d0
                    localparam integer OUT_IDX = 16 * d2 + 4 * d1 + d0;
                    localparam integer SRC_IDX = 16 * d0 + 4 * d1 + d2;
                    assign y_flat[OUT_IDX*32 +: 32] = st2_out_flat[SRC_IDX*32 +: 32];
                end
            end
        end
    endgenerate
endmodule

// -----------------------------------------------------------------------------
// 16-Element x 32-bit 2-Stage Pipelined RIGHT Barrel Rotator (1 LUT/stage)
// out[k] = in[(k + rot) mod 16]
// -----------------------------------------------------------------------------
module rot16_r2 (
    input  wire              clk,
    input  wire              en,
    input  wire [3:0]        rot,
    input  wire [16*32-1:0]  din,
    output reg  [16*32-1:0]  dout
);
    reg  [16*32-1:0] s1;
    reg  [1:0]       rot_lo_s1;
    wire [16*32-1:0] mux1_flat;
    wire [16*32-1:0] mux2_flat;

    genvar i;
    generate
        for (i = 0; i < 16; i = i + 1) begin : gen_r
            localparam integer S1_0 = (i     ) & 15;
            localparam integer S1_1 = (i +  4) & 15;
            localparam integer S1_2 = (i +  8) & 15;
            localparam integer S1_3 = (i + 12) & 15;

            assign mux1_flat[i*32 +: 32] =
                (rot[3:2] == 2'd0) ? din[S1_0*32 +: 32] :
                (rot[3:2] == 2'd1) ? din[S1_1*32 +: 32] :
                (rot[3:2] == 2'd2) ? din[S1_2*32 +: 32] :
                                     din[S1_3*32 +: 32];

            localparam integer S2_0 = (i    ) & 15;
            localparam integer S2_1 = (i + 1) & 15;
            localparam integer S2_2 = (i + 2) & 15;
            localparam integer S2_3 = (i + 3) & 15;

            assign mux2_flat[i*32 +: 32] =
                (rot_lo_s1 == 2'd0) ? s1[S2_0*32 +: 32] :
                (rot_lo_s1 == 2'd1) ? s1[S2_1*32 +: 32] :
                (rot_lo_s1 == 2'd2) ? s1[S2_2*32 +: 32] :
                                      s1[S2_3*32 +: 32];
        end
    endgenerate

    always @(posedge clk) begin
        if (en) begin
            s1        <= mux1_flat;
            dout      <= mux2_flat;
            rot_lo_s1 <= rot[1:0];
        end
    end
endmodule

// -----------------------------------------------------------------------------
// 16-Element x 32-bit 2-Stage Pipelined LEFT Barrel Rotator (1 LUT/stage)
// out[b] = in[(b - rot) mod 16]
// -----------------------------------------------------------------------------
module rot16_l2 (
    input  wire              clk,
    input  wire              en,
    input  wire [3:0]        rot,
    input  wire [16*32-1:0]  din,
    output reg  [16*32-1:0]  dout
);
    reg  [16*32-1:0] s1;
    reg  [1:0]       rot_lo_s1;
    wire [16*32-1:0] mux1_flat;
    wire [16*32-1:0] mux2_flat;

    genvar i;
    generate
        for (i = 0; i < 16; i = i + 1) begin : gen_l
            localparam integer S1_0 = (i + 16     ) & 15;
            localparam integer S1_1 = (i + 16 -  4) & 15;
            localparam integer S1_2 = (i + 16 -  8) & 15;
            localparam integer S1_3 = (i + 16 - 12) & 15;

            assign mux1_flat[i*32 +: 32] =
                (rot[3:2] == 2'd0) ? din[S1_0*32 +: 32] :
                (rot[3:2] == 2'd1) ? din[S1_1*32 +: 32] :
                (rot[3:2] == 2'd2) ? din[S1_2*32 +: 32] :
                                     din[S1_3*32 +: 32];

            localparam integer S2_0 = (i + 16    ) & 15;
            localparam integer S2_1 = (i + 16 - 1) & 15;
            localparam integer S2_2 = (i + 16 - 2) & 15;
            localparam integer S2_3 = (i + 16 - 3) & 15;

            assign mux2_flat[i*32 +: 32] =
                (rot_lo_s1 == 2'd0) ? s1[S2_0*32 +: 32] :
                (rot_lo_s1 == 2'd1) ? s1[S2_1*32 +: 32] :
                (rot_lo_s1 == 2'd2) ? s1[S2_2*32 +: 32] :
                                      s1[S2_3*32 +: 32];
        end
    endgenerate

    always @(posedge clk) begin
        if (en) begin
            s1        <= mux1_flat;
            dout      <= mux2_flat;
            rot_lo_s1 <= rot[1:0];
        end
    end
endmodule

// -----------------------------------------------------------------------------
// 64-Way Pipelined 2D Peak Magnitude-Squared & Total Surface Energy Detector
// Processes 1 full row (64 complex pixels) per cycle.
// Latency: 9 cycles from row_vld to global peak/energy update (done_pulse).
// Multipliers: 64 * 2 = 128 signed 16x16 $mul.
// -----------------------------------------------------------------------------
module peak_snr_64 (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               en,
    input  wire               row_vld,
    input  wire [5:0]         row_y,
    input  wire [64*32-1:0]   row_flat,
    output reg  [5:0]         peak_x,
    output reg  [5:0]         peak_y,
    output reg  [35:0]        peak_mag2,
    output reg  [47:0]        total_energy,
    output reg                last_row_done
);
    // Stage 1: 64 x 2 signed 16x16 squarers -> 31-bit unsigned (max 2^30)
    (* mem2reg *) reg [30:0] re_sq [0:63];
    (* mem2reg *) reg [30:0] im_sq [0:63];
    wire [64*31-1:0] rsq_flat;
    wire [64*31-1:0] isq_flat;
    reg        vld_s1;
    reg [5:0]  y_s1;

    genvar i;
    generate
        for (i = 0; i < 64; i = i + 1) begin : gen_sq
            wire signed [15:0] rx = row_flat[i*32 + 16 +: 16];
            wire signed [15:0] ix = row_flat[i*32      +: 16];
            wire signed [31:0] rsq_w = rx * rx;
            wire signed [31:0] isq_w = ix * ix;
            assign rsq_flat[i*31 +: 31] = rsq_w[30:0];
            assign isq_flat[i*31 +: 31] = isq_w[30:0];
        end
    endgenerate

    // Stage 2..8 pipeline registers
    (* mem2reg *) reg [31:0] m0   [0:63];
    (* mem2reg *) reg [31:0] max1 [0:31];
    (* mem2reg *) reg [5:0]  idx1 [0:31];
    (* mem2reg *) reg [32:0] sum1 [0:31];
    (* mem2reg *) reg [31:0] max2 [0:15];
    (* mem2reg *) reg [5:0]  idx2 [0:15];
    (* mem2reg *) reg [33:0] sum2 [0:15];
    (* mem2reg *) reg [31:0] max3 [0:7];
    (* mem2reg *) reg [5:0]  idx3 [0:7];
    (* mem2reg *) reg [34:0] sum3 [0:7];
    (* mem2reg *) reg [31:0] max4 [0:3];
    (* mem2reg *) reg [5:0]  idx4 [0:3];
    (* mem2reg *) reg [35:0] sum4 [0:3];
    (* mem2reg *) reg [31:0] max5 [0:1];
    (* mem2reg *) reg [5:0]  idx5 [0:1];
    (* mem2reg *) reg [36:0] sum5 [0:1];
    reg [31:0] row_max;
    reg [5:0]  row_idx;
    reg [37:0] row_sum;
    reg        vld_s2, vld_s3, vld_s4, vld_s5, vld_s6, vld_s7, vld_s8;
    reg [5:0]  y_s2,   y_s3,   y_s4,   y_s5,   y_s6,   y_s7,   y_s8;

    integer j;
    always @(posedge clk) begin
        if (en) begin
            for (j = 0; j < 64; j = j + 1) begin
                re_sq[j] <= rsq_flat[j*31 +: 31];
                im_sq[j] <= isq_flat[j*31 +: 31];
                m0[j]    <= {1'b0, re_sq[j]} + {1'b0, im_sq[j]};
            end
            for (j = 0; j < 32; j = j + 1) begin
                if (m0[2*j] >= m0[2*j+1]) begin
                    max1[j] <= m0[2*j];
                    idx1[j] <= (2*j);
                end else begin
                    max1[j] <= m0[2*j+1];
                    idx1[j] <= (2*j+1);
                end
                sum1[j] <= {1'b0, m0[2*j]} + {1'b0, m0[2*j+1]};
            end
            for (j = 0; j < 16; j = j + 1) begin
                if (max1[2*j] >= max1[2*j+1]) begin
                    max2[j] <= max1[2*j];
                    idx2[j] <= idx1[2*j];
                end else begin
                    max2[j] <= max1[2*j+1];
                    idx2[j] <= idx1[2*j+1];
                end
                sum2[j] <= {1'b0, sum1[2*j]} + {1'b0, sum1[2*j+1]};
            end
            for (j = 0; j < 8; j = j + 1) begin
                if (max2[2*j] >= max2[2*j+1]) begin
                    max3[j] <= max2[2*j];
                    idx3[j] <= idx2[2*j];
                end else begin
                    max3[j] <= max2[2*j+1];
                    idx3[j] <= idx2[2*j+1];
                end
                sum3[j] <= {1'b0, sum2[2*j]} + {1'b0, sum2[2*j+1]};
            end
            for (j = 0; j < 4; j = j + 1) begin
                if (max3[2*j] >= max3[2*j+1]) begin
                    max4[j] <= max3[2*j];
                    idx4[j] <= idx3[2*j];
                end else begin
                    max4[j] <= max3[2*j+1];
                    idx4[j] <= idx3[2*j+1];
                end
                sum4[j] <= {1'b0, sum3[2*j]} + {1'b0, sum3[2*j+1]};
            end
            for (j = 0; j < 2; j = j + 1) begin
                if (max4[2*j] >= max4[2*j+1]) begin
                    max5[j] <= max4[2*j];
                    idx5[j] <= idx4[2*j];
                end else begin
                    max5[j] <= max4[2*j+1];
                    idx5[j] <= idx4[2*j+1];
                end
                sum5[j] <= {1'b0, sum4[2*j]} + {1'b0, sum4[2*j+1]};
            end
            if (max5[0] >= max5[1]) begin
                row_max <= max5[0];
                row_idx <= idx5[0];
            end else begin
                row_max <= max5[1];
                row_idx <= idx5[1];
            end
            row_sum <= {1'b0, sum5[0]} + {1'b0, sum5[1]};
        end
    end

    // Control pipeline + Stage 9 global peak & energy accumulation
    always @(posedge clk) begin
        if (!rst_n) begin
            vld_s1        <= 1'b0;
            vld_s2        <= 1'b0;
            vld_s3        <= 1'b0;
            vld_s4        <= 1'b0;
            vld_s5        <= 1'b0;
            vld_s6        <= 1'b0;
            vld_s7        <= 1'b0;
            vld_s8        <= 1'b0;
            y_s1          <= 6'd0;
            y_s2          <= 6'd0;
            y_s3          <= 6'd0;
            y_s4          <= 6'd0;
            y_s5          <= 6'd0;
            y_s6          <= 6'd0;
            y_s7          <= 6'd0;
            y_s8          <= 6'd0;
            peak_x        <= 6'd0;
            peak_y        <= 6'd0;
            peak_mag2     <= 36'd0;
            total_energy  <= 48'd0;
            last_row_done <= 1'b0;
        end else begin
            last_row_done <= 1'b0;
            if (en) begin
                vld_s1 <= row_vld; y_s1 <= row_y;
                vld_s2 <= vld_s1;  y_s2 <= y_s1;
                vld_s3 <= vld_s2;  y_s3 <= y_s2;
                vld_s4 <= vld_s3;  y_s4 <= y_s3;
                vld_s5 <= vld_s4;  y_s5 <= y_s4;
                vld_s6 <= vld_s5;  y_s6 <= y_s5;
                vld_s7 <= vld_s6;  y_s7 <= y_s6;
                vld_s8 <= vld_s7;  y_s8 <= y_s7;

                if (vld_s8) begin
                    if (y_s8 == 6'd0) begin
                        peak_mag2    <= {4'd0, row_max};
                        peak_x       <= row_idx;
                        peak_y       <= 6'd0;
                        total_energy <= {10'd0, row_sum};
                    end else begin
                        if ({4'd0, row_max} > peak_mag2) begin
                            peak_mag2 <= {4'd0, row_max};
                            peak_x    <= row_idx;
                            peak_y    <= y_s8;
                        end
                        total_energy <= total_energy + {10'd0, row_sum};
                    end
                    if (y_s8 == 6'd63)
                        last_row_done <= 1'b1;
                end
            end
        end
    end
endmodule

// -----------------------------------------------------------------------------
// Top Module: fft2d_correlator (152 I/O pins)
// -----------------------------------------------------------------------------
module fft2d_correlator #(
    parameter N         = 64,
    parameter DATA_W    = 16,
    parameter PAR_LANES = 4
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        start,
    input  wire        cfg_conj_kernel,
    input  wire        host_we,
    input  wire        host_re,
    input  wire [1:0]  host_sel,
    input  wire [12:0] host_addr,
    input  wire [15:0] host_wdata,
    output reg  [15:0] host_rdata,
    output reg         host_rvalid,
    output wire        busy,
    output reg         done,
    output wire [5:0]  peak_x,
    output wire [5:0]  peak_y,
    output wire [35:0] peak_mag2,
    output wire [47:0] total_energy
);
    // -------------------------------------------------------------------------
    // FSM States
    // -------------------------------------------------------------------------
    localparam [2:0]
        ST_IDLE    = 3'd0,
        ST_ROW_FWD = 3'd1,
        ST_COL_FWD = 3'd2,
        ST_SPEC_MF = 3'd3,
        ST_ROW_INV = 3'd4,
        ST_COL_INV = 3'd5,
        ST_PEAK    = 3'd6;

    reg [2:0] state;
    reg [5:0] issue_cnt;
    reg       issue_active;
    reg [4:0] wr_done_cnt;

    assign busy = (state != ST_IDLE);

    wire fft_active  = (state == ST_ROW_FWD) || (state == ST_COL_FWD) ||
                       (state == ST_ROW_INV) || (state == ST_COL_INV);
    wire spec_active = (state == ST_SPEC_MF);
    wire peak_active = (state == ST_PEAK);

    // -------------------------------------------------------------------------
    // Configuration & Runtime-Loadable Q1.14 Twiddle Register Bank
    // -------------------------------------------------------------------------
    reg [5:0]       cfg_fwd_scale;
    reg [5:0]       cfg_inv_scale;
    reg [15:0]      host_re_hold;
    reg [64*16-1:0] tw_re_flat;
    reg [64*16-1:0] tw_im_flat;

    wire host_tw_we = (!busy) && host_we && (host_sel == 2'd2);
    wire [5:0] host_tw_idx = host_addr[6:1];

    integer tw_i;
    always @(posedge clk) begin
        if (!rst_n) begin
            cfg_fwd_scale <= 6'b01_01_01; // unitary 1/8 per 1D FFT -> 1/64 per 2D FFT
            cfg_inv_scale <= 6'b01_01_01; // unitary 1/8 per 1D IFFT -> exact 1.0 roundtrip
            host_re_hold  <= 16'd0;

            // Exact Q1.14 twiddle factors: W_64^m = round(16384 * (cos - j*sin)(2*pi*m/64))
            tw_re_flat[ 0*16 +: 16] <=  16'sd16384; tw_im_flat[ 0*16 +: 16] <=  16'sd0;
            tw_re_flat[ 1*16 +: 16] <=  16'sd16305; tw_im_flat[ 1*16 +: 16] <= -16'sd1606;
            tw_re_flat[ 2*16 +: 16] <=  16'sd16069; tw_im_flat[ 2*16 +: 16] <= -16'sd3196;
            tw_re_flat[ 3*16 +: 16] <=  16'sd15679; tw_im_flat[ 3*16 +: 16] <= -16'sd4756;
            tw_re_flat[ 4*16 +: 16] <=  16'sd15137; tw_im_flat[ 4*16 +: 16] <= -16'sd6270;
            tw_re_flat[ 5*16 +: 16] <=  16'sd14449; tw_im_flat[ 5*16 +: 16] <= -16'sd7723;
            tw_re_flat[ 6*16 +: 16] <=  16'sd13623; tw_im_flat[ 6*16 +: 16] <= -16'sd9102;
            tw_re_flat[ 7*16 +: 16] <=  16'sd12665; tw_im_flat[ 7*16 +: 16] <= -16'sd10394;
            tw_re_flat[ 8*16 +: 16] <=  16'sd11585; tw_im_flat[ 8*16 +: 16] <= -16'sd11585;
            tw_re_flat[ 9*16 +: 16] <=  16'sd10394; tw_im_flat[ 9*16 +: 16] <= -16'sd12665;
            tw_re_flat[10*16 +: 16] <=  16'sd9102;  tw_im_flat[10*16 +: 16] <= -16'sd13623;
            tw_re_flat[11*16 +: 16] <=  16'sd7723;  tw_im_flat[11*16 +: 16] <= -16'sd14449;
            tw_re_flat[12*16 +: 16] <=  16'sd6270;  tw_im_flat[12*16 +: 16] <= -16'sd15137;
            tw_re_flat[13*16 +: 16] <=  16'sd4756;  tw_im_flat[13*16 +: 16] <= -16'sd15679;
            tw_re_flat[14*16 +: 16] <=  16'sd3196;  tw_im_flat[14*16 +: 16] <= -16'sd16069;
            tw_re_flat[15*16 +: 16] <=  16'sd1606;  tw_im_flat[15*16 +: 16] <= -16'sd16305;
            tw_re_flat[16*16 +: 16] <=  16'sd0;     tw_im_flat[16*16 +: 16] <= -16'sd16384;
            tw_re_flat[17*16 +: 16] <= -16'sd1606;  tw_im_flat[17*16 +: 16] <= -16'sd16305;
            tw_re_flat[18*16 +: 16] <= -16'sd3196;  tw_im_flat[18*16 +: 16] <= -16'sd16069;
            tw_re_flat[19*16 +: 16] <= -16'sd4756;  tw_im_flat[19*16 +: 16] <= -16'sd15679;
            tw_re_flat[20*16 +: 16] <= -16'sd6270;  tw_im_flat[20*16 +: 16] <= -16'sd15137;
            tw_re_flat[21*16 +: 16] <= -16'sd7723;  tw_im_flat[21*16 +: 16] <= -16'sd14449;
            tw_re_flat[22*16 +: 16] <= -16'sd9102;  tw_im_flat[22*16 +: 16] <= -16'sd13623;
            tw_re_flat[23*16 +: 16] <= -16'sd10394; tw_im_flat[23*16 +: 16] <= -16'sd12665;
            tw_re_flat[24*16 +: 16] <= -16'sd11585; tw_im_flat[24*16 +: 16] <= -16'sd11585;
            tw_re_flat[25*16 +: 16] <= -16'sd12665; tw_im_flat[25*16 +: 16] <= -16'sd10394;
            tw_re_flat[26*16 +: 16] <= -16'sd13623; tw_im_flat[26*16 +: 16] <= -16'sd9102;
            tw_re_flat[27*16 +: 16] <= -16'sd14449; tw_im_flat[27*16 +: 16] <= -16'sd7723;
            tw_re_flat[28*16 +: 16] <= -16'sd15137; tw_im_flat[28*16 +: 16] <= -16'sd6270;
            tw_re_flat[29*16 +: 16] <= -16'sd15679; tw_im_flat[29*16 +: 16] <= -16'sd4756;
            tw_re_flat[30*16 +: 16] <= -16'sd16069; tw_im_flat[30*16 +: 16] <= -16'sd3196;
            tw_re_flat[31*16 +: 16] <= -16'sd16305; tw_im_flat[31*16 +: 16] <= -16'sd1606;
            tw_re_flat[32*16 +: 16] <= -16'sd16384; tw_im_flat[32*16 +: 16] <=  16'sd0;
            tw_re_flat[33*16 +: 16] <= -16'sd16305; tw_im_flat[33*16 +: 16] <=  16'sd1606;
            tw_re_flat[34*16 +: 16] <= -16'sd16069; tw_im_flat[34*16 +: 16] <=  16'sd3196;
            tw_re_flat[35*16 +: 16] <= -16'sd15679; tw_im_flat[35*16 +: 16] <=  16'sd4756;
            tw_re_flat[36*16 +: 16] <= -16'sd15137; tw_im_flat[36*16 +: 16] <=  16'sd6270;
            tw_re_flat[37*16 +: 16] <= -16'sd14449; tw_im_flat[37*16 +: 16] <=  16'sd7723;
            tw_re_flat[38*16 +: 16] <= -16'sd13623; tw_im_flat[38*16 +: 16] <=  16'sd9102;
            tw_re_flat[39*16 +: 16] <= -16'sd12665; tw_im_flat[39*16 +: 16] <=  16'sd10394;
            tw_re_flat[40*16 +: 16] <= -16'sd11585; tw_im_flat[40*16 +: 16] <=  16'sd11585;
            tw_re_flat[41*16 +: 16] <= -16'sd10394; tw_im_flat[41*16 +: 16] <=  16'sd12665;
            tw_re_flat[42*16 +: 16] <= -16'sd9102;  tw_im_flat[42*16 +: 16] <=  16'sd13623;
            tw_re_flat[43*16 +: 16] <= -16'sd7723;  tw_im_flat[43*16 +: 16] <=  16'sd14449;
            tw_re_flat[44*16 +: 16] <= -16'sd6270;  tw_im_flat[44*16 +: 16] <=  16'sd15137;
            tw_re_flat[45*16 +: 16] <= -16'sd4756;  tw_im_flat[45*16 +: 16] <=  16'sd15679;
            tw_re_flat[46*16 +: 16] <= -16'sd3196;  tw_im_flat[46*16 +: 16] <=  16'sd16069;
            tw_re_flat[47*16 +: 16] <= -16'sd1606;  tw_im_flat[47*16 +: 16] <=  16'sd16305;
            tw_re_flat[48*16 +: 16] <=  16'sd0;     tw_im_flat[48*16 +: 16] <=  16'sd16384;
            tw_re_flat[49*16 +: 16] <=  16'sd1606;  tw_im_flat[49*16 +: 16] <=  16'sd16305;
            tw_re_flat[50*16 +: 16] <=  16'sd3196;  tw_im_flat[50*16 +: 16] <=  16'sd16069;
            tw_re_flat[51*16 +: 16] <=  16'sd4756;  tw_im_flat[51*16 +: 16] <=  16'sd15679;
            tw_re_flat[52*16 +: 16] <=  16'sd6270;  tw_im_flat[52*16 +: 16] <=  16'sd15137;
            tw_re_flat[53*16 +: 16] <=  16'sd7723;  tw_im_flat[53*16 +: 16] <=  16'sd14449;
            tw_re_flat[54*16 +: 16] <=  16'sd9102;  tw_im_flat[54*16 +: 16] <=  16'sd13623;
            tw_re_flat[55*16 +: 16] <=  16'sd10394; tw_im_flat[55*16 +: 16] <=  16'sd12665;
            tw_re_flat[56*16 +: 16] <=  16'sd11585; tw_im_flat[56*16 +: 16] <=  16'sd11585;
            tw_re_flat[57*16 +: 16] <=  16'sd12665; tw_im_flat[57*16 +: 16] <=  16'sd10394;
            tw_re_flat[58*16 +: 16] <=  16'sd13623; tw_im_flat[58*16 +: 16] <=  16'sd9102;
            tw_re_flat[59*16 +: 16] <=  16'sd14449; tw_im_flat[59*16 +: 16] <=  16'sd7723;
            tw_re_flat[60*16 +: 16] <=  16'sd15137; tw_im_flat[60*16 +: 16] <=  16'sd6270;
            tw_re_flat[61*16 +: 16] <=  16'sd15679; tw_im_flat[61*16 +: 16] <=  16'sd4756;
            tw_re_flat[62*16 +: 16] <=  16'sd16069; tw_im_flat[62*16 +: 16] <=  16'sd3196;
            tw_re_flat[63*16 +: 16] <=  16'sd16305; tw_im_flat[63*16 +: 16] <=  16'sd1606;
        end else if (!busy && host_we) begin
            if ((host_sel == 2'd0 || host_sel == 2'd1) && (host_addr[0] == 1'b0))
                host_re_hold <= host_wdata;
            if (host_sel == 2'd3) begin
                cfg_fwd_scale <= host_wdata[5:0];
                cfg_inv_scale <= host_wdata[11:6];
            end
            if (host_tw_we) begin
                for (tw_i = 0; tw_i < 64; tw_i = tw_i + 1) begin
                    if (host_tw_idx == tw_i[5:0]) begin
                        if (host_addr[0] == 1'b0)
                            tw_re_flat[tw_i*16 +: 16] <= host_wdata;
                        else
                            tw_im_flat[tw_i*16 +: 16] <= host_wdata;
                    end
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // Host Decode Wires
    // -------------------------------------------------------------------------
    wire [5:0]  h_y    = host_addr[12:7];
    wire [5:0]  h_x    = host_addr[6:1];
    wire [3:0]  h_by   = h_y[5:2];
    wire [1:0]  h_ly   = h_y[1:0];
    wire [3:0]  h_bx   = h_x[5:2];
    wire [1:0]  h_lx   = h_x[1:0];
    wire [3:0]  h_bank = h_by + h_bx;
    wire [31:0] h_word = {host_re_hold, host_wdata};

    wire host_img_commit  = (!busy) && host_we && (host_sel == 2'd0) && (host_addr[0] == 1'b1);
    wire host_kern_commit = (!busy) && host_we && (host_sel == 2'd1) && (host_addr[0] == 1'b1);
    wire host_out_re      = (!busy) && host_re;

    // -------------------------------------------------------------------------
    // Pass Read Control Signals (Issued by FSM)
    // -------------------------------------------------------------------------
    // Read buffer select: 0 = BufA, 1 = BufB
    wire rd_from_b   = (state == ST_COL_FWD) || (state == ST_ROW_INV) || (state == ST_PEAK);
    wire rd_col_mode = (state == ST_COL_FWD) || (state == ST_COL_INV);
    wire [3:0] rd_grp = (spec_active || peak_active) ? issue_cnt[5:2] : issue_cnt[3:0];
    wire [1:0] rd_sub = issue_cnt[1:0]; // ly for Pass 3 & Pass 6
    wire       rd_req = busy && issue_active;

    // -------------------------------------------------------------------------
    // Write Swizzler Control & Data Inputs (from FFT or Spectral MF)
    // -------------------------------------------------------------------------
    wire               wr_src_vld;
    wire               wr_src_to_b;
    wire               wr_src_col_mode;
    wire [3:0]         wr_src_grp;
    wire [4*64*32-1:0] wr_src_lanes;

    // Write Swizzler Pipeline: Stage W1 -> Stage W2 -> BRAM write
    reg               wr_vld_s1, wr_vld_s2;
    reg               wr_to_b_s1, wr_to_b_s2;
    reg               wr_col_s1, wr_col_s2;
    reg [3:0]         wr_grp_s1, wr_grp_s2;

    always @(posedge clk) begin
        if (!rst_n) begin
            wr_vld_s1  <= 1'b0; wr_vld_s2  <= 1'b0;
            wr_to_b_s1 <= 1'b0; wr_to_b_s2 <= 1'b0;
            wr_col_s1  <= 1'b0; wr_col_s2  <= 1'b0;
            wr_grp_s1  <= 4'd0; wr_grp_s2  <= 4'd0;
        end else if (busy) begin
            wr_vld_s1  <= wr_src_vld;
            wr_to_b_s1 <= wr_src_to_b;
            wr_col_s1  <= wr_src_col_mode;
            wr_grp_s1  <= wr_src_grp;

            wr_vld_s2  <= wr_vld_s1;
            wr_to_b_s2 <= wr_to_b_s1;
            wr_col_s2  <= wr_col_s1;
            wr_grp_s2  <= wr_grp_s1;
        end else begin
            wr_vld_s1  <= 1'b0;
            wr_vld_s2  <= 1'b0;
        end
    end

    // 16 sub-tiles x 16 banks x 32-bit write data from Write Swizzler (2-cycle rot16_l2)
    wire [16*16*32-1:0] swiz_wdata_flat;
    wire wr_rot_en = busy && (wr_src_vld || wr_vld_s1);

    genvar wly, wlx, wk;
    generate
        for (wly = 0; wly < 4; wly = wly + 1) begin : gen_wsw_ly
            for (wlx = 0; wlx < 4; wlx = wlx + 1) begin : gen_wsw_lx
                localparam integer TILE = wly * 4 + wlx;
                wire [16*32-1:0] tile_in;

                for (wk = 0; wk < 16; wk = wk + 1) begin : gen_wsw_k
                    wire [31:0] row_pix = wr_src_lanes[(wly*64 + 4*wk + wlx)*32 +: 32];
                    wire [31:0] col_pix = wr_src_lanes[(wlx*64 + 4*wk + wly)*32 +: 32];
                    assign tile_in[wk*32 +: 32] = wr_src_col_mode ? col_pix : row_pix;
                end

                rot16_l2 u_wrot (
                    .clk(clk),
                    .en(wr_rot_en),
                    .rot(wr_src_grp),
                    .din(tile_in),
                    .dout(swiz_wdata_flat[TILE*16*32 +: 16*32])
                );
            end
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Ping-Pong Transpose BRAMs: BufA & BufB (256 banks each, 16-deep x 32-bit)
    // -------------------------------------------------------------------------
    wire [16*16*32-1:0] bufa_rdata_flat;
    wire [16*16*32-1:0] bufb_rdata_flat;

    genvar bly, blx, bnk;
    generate
        for (bly = 0; bly < 4; bly = bly + 1) begin : gen_mem_ly
            for (blx = 0; blx < 4; blx = blx + 1) begin : gen_mem_lx
                localparam integer TILE = bly * 4 + blx;
                localparam [1:0] LY_IDX = bly;
                localparam [1:0] LX_IDX = blx;
                for (bnk = 0; bnk < 16; bnk = bnk + 1) begin : gen_mem_b
                    localparam [3:0] B_IDX = bnk;

                    // Compute bank addresses (row mode: grp; col mode: (b - grp) mod 16)
                    wire [3:0] pipe_raddr = rd_col_mode ? (B_IDX - rd_grp) : rd_grp;
                    wire [3:0] pipe_waddr = wr_col_s2   ? (B_IDX - wr_grp_s2) : wr_grp_s2;

                    wire host_match = (h_ly == LY_IDX) && (h_lx == LX_IDX) && (h_bank == B_IDX);

                    // BufA ports
                    wire        a_we    = busy ? (wr_vld_s2 && (!wr_to_b_s2)) : (host_img_commit && host_match);
                    wire [3:0]  a_waddr = busy ? pipe_waddr : h_by;
                    wire [31:0] a_wdata = busy ? swiz_wdata_flat[(TILE*16 + bnk)*32 +: 32] : h_word;
                    wire        a_re    = busy && rd_req && (!rd_from_b);
                    wire [3:0]  a_raddr = pipe_raddr;

                    sdp_bram #(.DEPTH(16), .ADDR_W(4), .DATA_W(32)) u_bufa (
                        .clk(clk), .we(a_we), .waddr(a_waddr), .wdata(a_wdata),
                        .re(a_re), .raddr(a_raddr),
                        .rdata(bufa_rdata_flat[(TILE*16 + bnk)*32 +: 32])
                    );

                    // BufB ports
                    wire        b_we    = busy && wr_vld_s2 && wr_to_b_s2;
                    wire [3:0]  b_waddr = pipe_waddr;
                    wire [31:0] b_wdata = swiz_wdata_flat[(TILE*16 + bnk)*32 +: 32];
                    wire        b_re    = busy ? (rd_req && rd_from_b) : host_out_re;
                    wire [3:0]  b_raddr = busy ? pipe_raddr : h_by;

                    sdp_bram #(.DEPTH(16), .ADDR_W(4), .DATA_W(32)) u_bufb (
                        .clk(clk), .we(b_we), .waddr(b_waddr), .wdata(b_wdata),
                        .re(b_re), .raddr(b_raddr),
                        .rdata(bufb_rdata_flat[(TILE*16 + bnk)*32 +: 32])
                    );
                end
            end
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Kernel BRAM (64 banks x 64-deep x 32-bit, row-major read during Pass 3)
    // -------------------------------------------------------------------------
    wire [64*32-1:0] kern_rdata_s1;
    reg  [64*32-1:0] kern_rdata_s2, kern_rdata_s3;

    genvar kx;
    generate
        for (kx = 0; kx < 64; kx = kx + 1) begin : gen_kbram
            localparam [5:0] KX_IDX = kx;
            wire k_we = host_kern_commit && (h_x == KX_IDX);
            wire k_re = spec_active && rd_req;

            sdp_bram #(.DEPTH(64), .ADDR_W(6), .DATA_W(32)) u_kmem (
                .clk(clk), .we(k_we), .waddr(h_y), .wdata(h_word),
                .re(k_re), .raddr(issue_cnt),
                .rdata(kern_rdata_s1[kx*32 +: 32])
            );
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Shared Read Unswizzler (3-cycle total read latency: 1 BRAM + 2 rot16_r2)
    // -------------------------------------------------------------------------
    reg       rd_vld_s1, rd_vld_s2, rd_vld_s3;
    reg       rd_from_b_s1;
    reg       rd_col_s1, rd_col_s2, rd_col_s3;
    reg [3:0] rd_grp_s1, rd_grp_s2, rd_grp_s3;
    reg [1:0] rd_sub_s1, rd_sub_s2, rd_sub_s3;

    always @(posedge clk) begin
        if (!rst_n) begin
            rd_vld_s1 <= 1'b0; rd_vld_s2 <= 1'b0; rd_vld_s3 <= 1'b0;
            rd_from_b_s1 <= 1'b0;
            rd_col_s1 <= 1'b0; rd_col_s2 <= 1'b0; rd_col_s3 <= 1'b0;
            rd_grp_s1 <= 4'd0; rd_grp_s2 <= 4'd0; rd_grp_s3 <= 4'd0;
            rd_sub_s1 <= 2'd0; rd_sub_s2 <= 2'd0; rd_sub_s3 <= 2'd0;
        end else if (busy) begin
            rd_vld_s1    <= rd_req;
            rd_from_b_s1 <= rd_from_b;
            rd_col_s1    <= rd_col_mode;
            rd_grp_s1    <= rd_grp;
            rd_sub_s1    <= rd_sub;

            rd_vld_s2 <= rd_vld_s1;
            rd_col_s2 <= rd_col_s1;
            rd_grp_s2 <= rd_grp_s1;
            rd_sub_s2 <= rd_sub_s1;

            rd_vld_s3 <= rd_vld_s2;
            rd_col_s3 <= rd_col_s2;
            rd_grp_s3 <= rd_grp_s2;
            rd_sub_s3 <= rd_sub_s2;
        end else begin
            rd_vld_s1 <= 1'b0;
            rd_vld_s2 <= 1'b0;
            rd_vld_s3 <= 1'b0;
        end
    end

    always @(posedge clk) begin
        if (spec_active) begin
            kern_rdata_s2 <= kern_rdata_s1;
            kern_rdata_s3 <= kern_rdata_s2;
        end
    end

    wire [16*16*32-1:0] rd_mux_flat = rd_from_b_s1 ? bufb_rdata_flat : bufa_rdata_flat;
    wire [16*16*32-1:0] unswiz_flat;
    wire rd_rot_en = busy && (rd_vld_s1 || rd_vld_s2);

    genvar rly, rlx;
    generate
        for (rly = 0; rly < 4; rly = rly + 1) begin : gen_rsw_ly
            for (rlx = 0; rlx < 4; rlx = rlx + 1) begin : gen_rsw_lx
                localparam integer TILE = rly * 4 + rlx;
                rot16_r2 u_rrot (
                    .clk(clk),
                    .en(rd_rot_en),
                    .rot(rd_grp_s1),
                    .din(rd_mux_flat[TILE*16*32 +: 16*32]),
                    .dout(unswiz_flat[TILE*16*32 +: 16*32])
                );
            end
        end
    endgenerate

    // Assemble 4 parallel 64-element lanes (row mode vs col mode)
    wire [4*64*32-1:0] rd_lanes_flat;
    genvar ln, rk, ll;
    generate
        for (ln = 0; ln < 4; ln = ln + 1) begin : gen_rlane
            for (rk = 0; rk < 16; rk = rk + 1) begin : gen_rk
                for (ll = 0; ll < 4; ll = ll + 1) begin : gen_rll
                    localparam integer ROW_TILE = ln * 4 + ll;
                    localparam integer COL_TILE = ll * 4 + ln;
                    wire [31:0] rpix = unswiz_flat[(ROW_TILE*16 + rk)*32 +: 32];
                    wire [31:0] cpix = unswiz_flat[(COL_TILE*16 + rk)*32 +: 32];
                    assign rd_lanes_flat[(ln*64 + 4*rk + ll)*32 +: 32] = rd_col_s3 ? cpix : rpix;
                end
            end
        end
    endgenerate

    // -------------------------------------------------------------------------
    // 4 Parallel 64-Point 3-Stage Pipelined Radix-4 DIF FFT Engines
    // Latency: 15 cycles. Multipliers: 4 * 324 = 1,296 signed 16x16 $mul.
    // -------------------------------------------------------------------------
    wire [5:0] fft_scale_sel = (state == ST_ROW_INV || state == ST_COL_INV) ?
                               cfg_inv_scale : cfg_fwd_scale;
    wire       fft_conj_in   = (state == ST_COL_INV);
    wire       fft_vld_in    = fft_active && rd_vld_s3;
    wire       fft_to_b_in   = (state == ST_ROW_FWD) || (state == ST_COL_INV);

    wire [4*64*32-1:0] fft_out_flat;

    // 15-stage metadata shift register tracking FFT outputs
    (* mem2reg *) reg       fft_vld_p  [0:14];
    (* mem2reg *) reg       fft_tob_p  [0:14];
    (* mem2reg *) reg       fft_col_p  [0:14];
    (* mem2reg *) reg [3:0] fft_grp_p  [0:14];
    integer   fp;

    always @(posedge clk) begin
        if (!rst_n) begin
            for (fp = 0; fp < 15; fp = fp + 1) begin
                fft_vld_p[fp] <= 1'b0;
                fft_tob_p[fp] <= 1'b0;
                fft_col_p[fp] <= 1'b0;
                fft_grp_p[fp] <= 4'd0;
            end
        end else if (fft_active) begin
            fft_vld_p[0] <= fft_vld_in;
            fft_tob_p[0] <= fft_to_b_in;
            fft_col_p[0] <= rd_col_s3;
            fft_grp_p[0] <= rd_grp_s3;
            for (fp = 1; fp < 15; fp = fp + 1) begin
                fft_vld_p[fp] <= fft_vld_p[fp-1];
                fft_tob_p[fp] <= fft_tob_p[fp-1];
                fft_col_p[fp] <= fft_col_p[fp-1];
                fft_grp_p[fp] <= fft_grp_p[fp-1];
            end
        end else begin
            for (fp = 0; fp < 15; fp = fp + 1)
                fft_vld_p[fp] <= 1'b0;
        end
    end

    genvar fl;
    generate
        for (fl = 0; fl < PAR_LANES; fl = fl + 1) begin : gen_fft_lane
            fft64_r4 u_fft64 (
                .clk(clk),
                .en(fft_active),
                .scale_sched(fft_scale_sel),
                .conj_out(fft_conj_in),
                .tw_re_flat(tw_re_flat),
                .tw_im_flat(tw_im_flat),
                .x_flat(rd_lanes_flat[fl*64*32 +: 64*32]),
                .y_flat(fft_out_flat[fl*64*32 +: 64*32])
            );
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Pass 3: 64-Way Spectral Matched-Filter Complex Multiplier + Conjugate
    // Computes conj(F(v,u) * H_eff(v,u)) where H_eff = conj(H) if cfg_conj_kernel
    // Multipliers: 64 * 4 = 256 signed 16x16 $mul.
    // -------------------------------------------------------------------------
    wire [64*32-1:0] rd_sel_row =
        (rd_sub_s3 == 2'd0) ? rd_lanes_flat[0*64*32 +: 64*32] :
        (rd_sub_s3 == 2'd1) ? rd_lanes_flat[1*64*32 +: 64*32] :
        (rd_sub_s3 == 2'd2) ? rd_lanes_flat[2*64*32 +: 64*32] :
                              rd_lanes_flat[3*64*32 +: 64*32];

    reg [64*32-1:0] spec_f_row, spec_h_row;
    reg             spec_vld_s0;
    reg [3:0]       spec_by_s0;
    reg [1:0]       spec_ly_s0;

    // 3-stage pipeline metadata matching cmul_q14 latency
    reg       spec_vld_s1, spec_vld_s2, spec_vld_s3;
    reg [3:0] spec_by_s1,  spec_by_s2,  spec_by_s3;
    reg [1:0] spec_ly_s1,  spec_ly_s2,  spec_ly_s3;

    genvar sx;
    generate
        for (sx = 0; sx < 64; sx = sx + 1) begin : gen_spec_prep
            wire signed [15:0] h_im_raw = kern_rdata_s3[sx*32 +: 16];
            wire signed [15:0] h_im_neg = (h_im_raw == -16'sd32768) ? 16'sd32767 : -h_im_raw;
            wire signed [15:0] h_im_eff = cfg_conj_kernel ? h_im_neg : h_im_raw;

            always @(posedge clk) begin
                if (spec_active) begin
                    spec_f_row[sx*32 +: 32] <= rd_sel_row[sx*32 +: 32];
                    spec_h_row[sx*32 +: 32] <= {kern_rdata_s3[sx*32 + 16 +: 16], h_im_eff};
                end
            end
        end
    endgenerate

    wire [64*32-1:0] spec_prod_row;

    generate
        for (sx = 0; sx < 64; sx = sx + 1) begin : gen_spec_cmul
            wire signed [15:0] fr = spec_f_row[sx*32 + 16 +: 16];
            wire signed [15:0] fi = spec_f_row[sx*32      +: 16];
            wire signed [15:0] hr = spec_h_row[sx*32 + 16 +: 16];
            wire signed [15:0] hi = spec_h_row[sx*32      +: 16];
            wire signed [15:0] yr, yi;

            // conj_out=1 prepares G* for IFFT via conj(FFT(G*))
            cmul_q14 u_smul (
                .clk(clk), .en(spec_active), .conj_out(1'b1),
                .a_r(fr), .a_i(fi), .b_r(hr), .b_i(hi),
                .y_r(yr), .y_i(yi)
            );
            assign spec_prod_row[sx*32 +: 32] = {yr, yi};
        end
    endgenerate

    // Pack 4 consecutive spectral rows (ly = 0,1,2,3) into 4-lane burst for Write Swizzler
    reg [64*32-1:0] spec_pack0, spec_pack1, spec_pack2;

    always @(posedge clk) begin
        if (!rst_n) begin
            spec_vld_s0 <= 1'b0; spec_vld_s1 <= 1'b0; spec_vld_s2 <= 1'b0; spec_vld_s3 <= 1'b0;
            spec_by_s0  <= 4'd0; spec_by_s1  <= 4'd0; spec_by_s2  <= 4'd0; spec_by_s3  <= 4'd0;
            spec_ly_s0  <= 2'd0; spec_ly_s1  <= 2'd0; spec_ly_s2  <= 2'd0; spec_ly_s3  <= 2'd0;
        end else if (spec_active) begin
            spec_vld_s0 <= rd_vld_s3;
            spec_by_s0  <= rd_grp_s3;
            spec_ly_s0  <= rd_sub_s3;

            spec_vld_s1 <= spec_vld_s0; spec_by_s1 <= spec_by_s0; spec_ly_s1 <= spec_ly_s0;
            spec_vld_s2 <= spec_vld_s1; spec_by_s2 <= spec_by_s1; spec_ly_s2 <= spec_ly_s1;
            spec_vld_s3 <= spec_vld_s2; spec_by_s3 <= spec_by_s2; spec_ly_s3 <= spec_ly_s2;

            if (spec_vld_s3) begin
                if (spec_ly_s3 == 2'd0) spec_pack0 <= spec_prod_row;
                if (spec_ly_s3 == 2'd1) spec_pack1 <= spec_prod_row;
                if (spec_ly_s3 == 2'd2) spec_pack2 <= spec_prod_row;
            end
        end else begin
            spec_vld_s0 <= 1'b0;
            spec_vld_s1 <= 1'b0;
            spec_vld_s2 <= 1'b0;
            spec_vld_s3 <= 1'b0;
        end
    end

    wire spec_wr_vld = spec_active && spec_vld_s3 && (spec_ly_s3 == 2'd3);

    // Mux Write Swizzler input between FFT (Passes 1,2,4,5) and Spectral MF (Pass 3)
    assign wr_src_vld      = spec_active ? spec_wr_vld : fft_vld_p[14];
    assign wr_src_to_b     = spec_active ? 1'b1        : fft_tob_p[14];
    assign wr_src_col_mode = spec_active ? 1'b0        : fft_col_p[14];
    assign wr_src_grp      = spec_active ? spec_by_s3  : fft_grp_p[14];
    assign wr_src_lanes    = spec_active ?
                             {spec_prod_row, spec_pack2, spec_pack1, spec_pack0} :
                             fft_out_flat;

    // -------------------------------------------------------------------------
    // Pass 6: 64-Way 2D Correlation Peak & SNR Detector
    // Multipliers: 64 * 2 = 128 signed 16x16 $mul.
    // -------------------------------------------------------------------------
    reg [64*32-1:0] pk_row_reg;
    reg             pk_vld_reg;
    reg [5:0]       pk_y_reg;

    always @(posedge clk) begin
        if (!rst_n) begin
            pk_vld_reg <= 1'b0;
            pk_y_reg   <= 6'd0;
        end else if (peak_active) begin
            pk_vld_reg <= rd_vld_s3;
            pk_y_reg   <= {rd_grp_s3, rd_sub_s3};
            pk_row_reg <= rd_sel_row;
        end else begin
            pk_vld_reg <= 1'b0;
        end
    end

    wire peak_last_done;
    peak_snr_64 u_peak (
        .clk(clk),
        .rst_n(rst_n),
        .en(peak_active),
        .row_vld(pk_vld_reg),
        .row_y(pk_y_reg),
        .row_flat(pk_row_reg),
        .peak_x(peak_x),
        .peak_y(peak_y),
        .peak_mag2(peak_mag2),
        .total_energy(total_energy),
        .last_row_done(peak_last_done)
    );

    // -------------------------------------------------------------------------
    // Host Readback Pipeline from BufB (4-cycle pipelined, <= 2 LUTs/stage)
    // -------------------------------------------------------------------------
    reg        hr_vld_s1, hr_vld_s2, hr_vld_s3;
    reg [3:0]  hr_bank_s1;
    reg [3:0]  hr_tile_s1, hr_tile_s2;
    reg        hr_im_s1, hr_im_s2, hr_im_s3;

    // Stage H1: 16:1 bank select inside each of the 16 sub-tiles
    reg [16*32-1:0] hr_tile_words;
    genvar ht;
    generate
        for (ht = 0; ht < 16; ht = ht + 1) begin : gen_hr_s1
            wire [31:0] bsel = bufb_rdata_flat[(ht*16 + hr_bank_s1)*32 +: 32];
            always @(posedge clk) begin
                if (hr_vld_s1)
                    hr_tile_words[ht*32 +: 32] <= bsel;
            end
        end
    endgenerate

    // Stage H2: 16:1 sub-tile select
    reg [31:0] hr_pix_word;
    always @(posedge clk) begin
        if (hr_vld_s2)
            hr_pix_word <= hr_tile_words[hr_tile_s2*32 +: 32];
    end

    // Stage H3: half-word (re / im) select
    always @(posedge clk) begin
        if (!rst_n) begin
            hr_vld_s1   <= 1'b0; hr_vld_s2 <= 1'b0; hr_vld_s3 <= 1'b0;
            hr_bank_s1  <= 4'd0;
            hr_tile_s1  <= 4'd0; hr_tile_s2 <= 4'd0;
            hr_im_s1    <= 1'b0; hr_im_s2 <= 1'b0; hr_im_s3 <= 1'b0;
            host_rdata  <= 16'd0;
            host_rvalid <= 1'b0;
        end else begin
            hr_vld_s1   <= host_out_re;
            hr_bank_s1  <= h_bank;
            hr_tile_s1  <= {h_ly, h_lx};
            hr_im_s1    <= host_addr[0];

            hr_vld_s2   <= hr_vld_s1;
            hr_tile_s2  <= hr_tile_s1;
            hr_im_s2    <= hr_im_s1;

            hr_vld_s3   <= hr_vld_s2;
            hr_im_s3    <= hr_im_s2;

            host_rvalid <= hr_vld_s3;
            if (hr_vld_s3)
                host_rdata <= hr_im_s3 ? hr_pix_word[15:0] : hr_pix_word[31:16];
        end
    end

    // -------------------------------------------------------------------------
    // Master 6-Pass FSM Controller
    // -------------------------------------------------------------------------
    always @(posedge clk) begin
        if (!rst_n) begin
            state        <= ST_IDLE;
            issue_cnt    <= 6'd0;
            issue_active <= 1'b0;
            wr_done_cnt  <= 5'd0;
            done         <= 1'b0;
        end else begin
            done <= 1'b0;

            case (state)
                ST_IDLE: begin
                    if (start) begin
                        state        <= ST_ROW_FWD;
                        issue_cnt    <= 6'd0;
                        issue_active <= 1'b1;
                        wr_done_cnt  <= 5'd0;
                    end
                end

                ST_ROW_FWD, ST_COL_FWD, ST_ROW_INV, ST_COL_INV: begin
                    if (issue_active) begin
                        if (issue_cnt == 6'd15)
                            issue_active <= 1'b0;
                        else
                            issue_cnt <= issue_cnt + 6'd1;
                    end
                    if (wr_vld_s2) begin
                        if (wr_done_cnt == 5'd15) begin
                            wr_done_cnt  <= 5'd0;
                            issue_cnt    <= 6'd0;
                            issue_active <= 1'b1;
                            if (state == ST_ROW_FWD)      state <= ST_COL_FWD;
                            else if (state == ST_COL_FWD) state <= ST_SPEC_MF;
                            else if (state == ST_ROW_INV) state <= ST_COL_INV;
                            else                          state <= ST_PEAK;
                        end else begin
                            wr_done_cnt <= wr_done_cnt + 5'd1;
                        end
                    end
                end

                ST_SPEC_MF: begin
                    if (issue_active) begin
                        if (issue_cnt == 6'd63)
                            issue_active <= 1'b0;
                        else
                            issue_cnt <= issue_cnt + 6'd1;
                    end
                    if (wr_vld_s2) begin
                        if (wr_done_cnt == 5'd15) begin
                            wr_done_cnt  <= 5'd0;
                            issue_cnt    <= 6'd0;
                            issue_active <= 1'b1;
                            state        <= ST_ROW_INV;
                        end else begin
                            wr_done_cnt <= wr_done_cnt + 5'd1;
                        end
                    end
                end

                ST_PEAK: begin
                    if (issue_active) begin
                        if (issue_cnt == 6'd63)
                            issue_active <= 1'b0;
                        else
                            issue_cnt <= issue_cnt + 6'd1;
                    end
                    if (peak_last_done) begin
                        state <= ST_IDLE;
                        done  <= 1'b1;
                    end
                end

                default: begin
                    state <= ST_IDLE;
                end
            endcase
        end
    end
endmodule
