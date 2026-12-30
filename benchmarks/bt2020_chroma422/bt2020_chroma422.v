`timescale 1ns/1ps

// ITU-R BT.2020 (UHDTV) 10-bit RGB 4:4:4 to YCbCr 4:2:2 Studio Video
// Color-Space Converter and 7-Tap Symmetric Polyphase Horizontal Chroma Subsampler
//
// Features:
// - Runtime-programmable 3x3 Q1.14 CSC matrix (resets to exact ITU-R BT.2020 NCL
//   studio-swing coefficients: KR=0.2627, KG=0.6780, KB=0.0593; reconfigurable to
//   ITU-R BT.709 or custom color matrices).
// - Selectable full-range [0..1023] or studio/narrow-range [64..940] 10-bit RGB
//   input via cfg_full_range, with programmable full-to-studio range scaler.
// - Selectable legal-range clamping: studio range (Y [64..940], Cb/Cr [64..960])
//   or SDI TRS-protected range ([4..1019]) via cfg_sdi_range.
// - 7-tap horizontal shift-register window with automatic start-of-line and
//   end-of-line edge replication (supports arbitrary line lengths, zero or
//   nonzero horizontal blanking, and mid-line valid bubbles).
// - Dual symmetric 7-tap horizontal anti-aliasing FIR filters for Cb and Cr
//   (resets to Kaiser-windowed beta=2.5, fc=0.22*fs Q1.14 taps with exact unity
//   DC gain and >42 dB stopband attenuation; runtime-programmable).
// - Co-sited 4:2:2 output multiplexing (even pixels emit Y+Cb, odd pixels emit
//   Y+Cr co-sited at the preceding even pixel).
// - Broadcast QC telemetry: saturating 16-bit counters for luma CSC clips,
//   chroma CSC clips, chroma FIR overshoot/undershoot clips, and completed lines.

module bt2020_chroma422 #(
    // Default ITU-R BT.2020 NCL studio-swing 3x3 matrix in signed Q1.14 (scale 16384)
    parameter signed [15:0] DEF_C00 =  16'sd4304,   //  0.262700 * 16384
    parameter signed [15:0] DEF_C01 =  16'sd11108,  //  0.678000 * 16384
    parameter signed [15:0] DEF_C02 =  16'sd972,    //  0.059300 * 16384
    parameter signed [15:0] DEF_C10 = -16'sd2340,   // -0.139630 * (896/876) * 16384
    parameter signed [15:0] DEF_C11 = -16'sd6039,   // -0.360370 * (896/876) * 16384
    parameter signed [15:0] DEF_C12 =  16'sd8379,   //  0.500000 * (896/876) * 16384
    parameter signed [15:0] DEF_C20 =  16'sd8379,   //  0.500000 * (896/876) * 16384
    parameter signed [15:0] DEF_C21 = -16'sd7705,   // -0.459786 * (896/876) * 16384
    parameter signed [15:0] DEF_C22 = -16'sd674,    // -0.040214 * (896/876) * 16384
    // Default 10-bit studio-swing offsets
    parameter        [9:0]  DEF_Y_OFF  = 10'd64,
    parameter        [9:0]  DEF_CB_OFF = 10'd512,
    parameter        [9:0]  DEF_CR_OFF = 10'd512,
    // Default 7-tap symmetric Kaiser (beta=2.5, fc=0.22*fs) chroma FIR in Q1.14
    // Exact unity DC gain: 2*(-437 + 593 + 4504) + 7064 = 16384
    parameter signed [15:0] DEF_FIR_H0 = -16'sd437, // taps -3, +3
    parameter signed [15:0] DEF_FIR_H1 =  16'sd593, // taps -2, +2
    parameter signed [15:0] DEF_FIR_H2 =  16'sd4504,// taps -1, +1
    parameter signed [15:0] DEF_FIR_H3 =  16'sd7064,// center tap 0
    // Default full-to-studio Q2.12 scaler: round(4 * (876/1023) * 4096) = 14030
    parameter        [13:0] DEF_RANGE_SCALE = 14'd14030
) (
    input  wire        clk,
    input  wire        rst_n,

    // Runtime configuration & telemetry register interface
    input  wire        cfg_wr_en,
    input  wire [4:0]  cfg_addr,
    input  wire [15:0] cfg_wdata,
    output reg  [15:0] stat_rdata,

    // Operating mode selects
    input  wire        cfg_full_range, // 1: full-range RGB [0..1023], 0: studio RGB [64..940]
    input  wire        cfg_sdi_range,  // 0: studio [64..940]/[64..960], 1: SDI legal [4..1019]

    // 10-bit 4:4:4 RGB video input stream
    input  wire        in_valid,
    input  wire        in_sof,
    input  wire        in_eol,
    input  wire [9:0]  in_r,
    input  wire [9:0]  in_g,
    input  wire [9:0]  in_b,

    // 10-bit 4:2:2 YCbCr co-sited video output stream
    output reg         out_valid,
    output reg         out_sof,
    output reg         out_eol,
    output reg         out_is_cr,      // 0: out_c is Cb (even pixel), 1: out_c is Cr (odd pixel)
    output reg  [9:0]  out_y,
    output reg  [9:0]  out_c
);

    // -------------------------------------------------------------------------
    // Configuration registers & broadcast QC telemetry counters
    // -------------------------------------------------------------------------
    reg signed [15:0] c00, c01, c02;
    reg signed [15:0] c10, c11, c12;
    reg signed [15:0] c20, c21, c22;
    reg        [9:0]  y_off, cb_off, cr_off;
    reg signed [15:0] fir_h0, fir_h1, fir_h2, fir_h3;
    reg        [13:0] range_scale;

    reg        [15:0] y_clip_cnt;
    reg        [15:0] csc_c_clip_cnt;
    reg        [15:0] fir_c_clip_cnt;
    reg        [15:0] line_cnt;

    wire clear_stats = cfg_wr_en && (cfg_addr == 5'd17) && cfg_wdata[0];

    always @(posedge clk) begin
        if (!rst_n) begin
            c00         <= DEF_C00;
            c01         <= DEF_C01;
            c02         <= DEF_C02;
            c10         <= DEF_C10;
            c11         <= DEF_C11;
            c12         <= DEF_C12;
            c20         <= DEF_C20;
            c21         <= DEF_C21;
            c22         <= DEF_C22;
            y_off       <= DEF_Y_OFF;
            cb_off      <= DEF_CB_OFF;
            cr_off      <= DEF_CR_OFF;
            fir_h0      <= DEF_FIR_H0;
            fir_h1      <= DEF_FIR_H1;
            fir_h2      <= DEF_FIR_H2;
            fir_h3      <= DEF_FIR_H3;
            range_scale <= DEF_RANGE_SCALE;
        end else if (cfg_wr_en) begin
            case (cfg_addr)
                5'd0:  c00         <= $signed(cfg_wdata);
                5'd1:  c01         <= $signed(cfg_wdata);
                5'd2:  c02         <= $signed(cfg_wdata);
                5'd3:  c10         <= $signed(cfg_wdata);
                5'd4:  c11         <= $signed(cfg_wdata);
                5'd5:  c12         <= $signed(cfg_wdata);
                5'd6:  c20         <= $signed(cfg_wdata);
                5'd7:  c21         <= $signed(cfg_wdata);
                5'd8:  c22         <= $signed(cfg_wdata);
                5'd9:  y_off       <= cfg_wdata[9:0];
                5'd10: cb_off      <= cfg_wdata[9:0];
                5'd11: cr_off      <= cfg_wdata[9:0];
                5'd12: fir_h0      <= $signed(cfg_wdata);
                5'd13: fir_h1      <= $signed(cfg_wdata);
                5'd14: fir_h2      <= $signed(cfg_wdata);
                5'd15: fir_h3      <= $signed(cfg_wdata);
                5'd16: range_scale <= cfg_wdata[13:0];
                default: ;
            endcase
        end
    end

    always @(*) begin
        case (cfg_addr[1:0])
            2'd0:    stat_rdata = y_clip_cnt;
            2'd1:    stat_rdata = csc_c_clip_cnt;
            2'd2:    stat_rdata = fir_c_clip_cnt;
            default: stat_rdata = line_cnt;
        endcase
    end

    // -------------------------------------------------------------------------
    // Stage 0 -> Stage 1: Input RGB range normalizer (Q10.2 studio-referenced)
    //   cfg_full_range=1: x_n = round(in_x * range_scale / 4096) in [0..3504]
    //   cfg_full_range=0: x_n = (in_x - 64) << 2                 in [-256..3836]
    // -------------------------------------------------------------------------
    wire [23:0] r_scale_prod = in_r * range_scale;
    wire [23:0] g_scale_prod = in_g * range_scale;
    wire [23:0] b_scale_prod = in_b * range_scale;

    wire [11:0] r_scaled_u = r_scale_prod[23:12] + {11'd0, r_scale_prod[11]};
    wire [11:0] g_scaled_u = g_scale_prod[23:12] + {11'd0, g_scale_prod[11]};
    wire [11:0] b_scaled_u = b_scale_prod[23:12] + {11'd0, b_scale_prod[11]};

    wire signed [10:0] r_sub_s = $signed({1'b0, in_r}) - 11'sd64;
    wire signed [10:0] g_sub_s = $signed({1'b0, in_g}) - 11'sd64;
    wire signed [10:0] b_sub_s = $signed({1'b0, in_b}) - 11'sd64;

    reg               s1_valid, s1_sof, s1_eol;
    reg signed [12:0] s1_r_n, s1_g_n, s1_b_n;

    always @(posedge clk) begin
        if (!rst_n) begin
            s1_valid <= 1'b0;
            s1_sof   <= 1'b0;
            s1_eol   <= 1'b0;
            s1_r_n   <= 13'sd0;
            s1_g_n   <= 13'sd0;
            s1_b_n   <= 13'sd0;
        end else begin
            s1_valid <= in_valid;
            s1_sof   <= in_valid & in_sof;
            s1_eol   <= in_valid & in_eol;
            if (cfg_full_range) begin
                s1_r_n <= $signed({1'b0, r_scaled_u});
                s1_g_n <= $signed({1'b0, g_scaled_u});
                s1_b_n <= $signed({1'b0, b_scaled_u});
            end else begin
                s1_r_n <= $signed({r_sub_s, 2'b00});
                s1_g_n <= $signed({g_sub_s, 2'b00});
                s1_b_n <= $signed({b_sub_s, 2'b00});
            end
        end
    end

    // -------------------------------------------------------------------------
    // Stage 1 -> Stage 2: Programmable 3x3 CSC Matrix Multipliers (9 DSP $mul)
    // -------------------------------------------------------------------------
    reg               s2_valid, s2_sof, s2_eol;
    reg signed [28:0] s2_p00, s2_p01, s2_p02;
    reg signed [28:0] s2_p10, s2_p11, s2_p12;
    reg signed [28:0] s2_p20, s2_p21, s2_p22;

    always @(posedge clk) begin
        if (!rst_n) begin
            s2_valid <= 1'b0;
            s2_sof   <= 1'b0;
            s2_eol   <= 1'b0;
            s2_p00   <= 29'sd0; s2_p01 <= 29'sd0; s2_p02 <= 29'sd0;
            s2_p10   <= 29'sd0; s2_p11 <= 29'sd0; s2_p12 <= 29'sd0;
            s2_p20   <= 29'sd0; s2_p21 <= 29'sd0; s2_p22 <= 29'sd0;
        end else begin
            s2_valid <= s1_valid;
            s2_sof   <= s1_sof;
            s2_eol   <= s1_eol;
            s2_p00   <= s1_r_n * c00;
            s2_p01   <= s1_g_n * c01;
            s2_p02   <= s1_b_n * c02;
            s2_p10   <= s1_r_n * c10;
            s2_p11   <= s1_g_n * c11;
            s2_p12   <= s1_b_n * c12;
            s2_p20   <= s1_r_n * c20;
            s2_p21   <= s1_g_n * c21;
            s2_p22   <= s1_b_n * c22;
        end
    end

    // -------------------------------------------------------------------------
    // Stage 2 -> Stage 3: CSC Row Accumulation, Offset Addition & Rounding
    //   Total fractional bits = 2 (Q10.2) + 14 (Q1.14) = 16 -> round +0.5 = 32768
    // -------------------------------------------------------------------------
    wire signed [30:0] p00_ext   = s2_p00;
    wire signed [30:0] p01_ext   = s2_p01;
    wire signed [30:0] p02_ext   = s2_p02;
    wire signed [30:0] p10_ext   = s2_p10;
    wire signed [30:0] p11_ext   = s2_p11;
    wire signed [30:0] p12_ext   = s2_p12;
    wire signed [30:0] p20_ext   = s2_p20;
    wire signed [30:0] p21_ext   = s2_p21;
    wire signed [30:0] p22_ext   = s2_p22;

    wire signed [30:0] y_off_ext  = $signed({5'b00000, y_off,  16'd32768});
    wire signed [30:0] cb_off_ext = $signed({5'b00000, cb_off, 16'd32768});
    wire signed [30:0] cr_off_ext = $signed({5'b00000, cr_off, 16'd32768});

    wire signed [30:0] y_sum_w  = (p00_ext + p01_ext) + (p02_ext + y_off_ext);
    wire signed [30:0] cb_sum_w = (p10_ext + p11_ext) + (p12_ext + cb_off_ext);
    wire signed [30:0] cr_sum_w = (p20_ext + p21_ext) + (p22_ext + cr_off_ext);

    reg               s3_valid, s3_sof, s3_eol;
    reg signed [14:0] s3_y_raw, s3_cb_raw, s3_cr_raw;

    always @(posedge clk) begin
        if (!rst_n) begin
            s3_valid  <= 1'b0;
            s3_sof    <= 1'b0;
            s3_eol    <= 1'b0;
            s3_y_raw  <= 15'sd0;
            s3_cb_raw <= 15'sd0;
            s3_cr_raw <= 15'sd0;
        end else begin
            s3_valid  <= s2_valid;
            s3_sof    <= s2_sof;
            s3_eol    <= s2_eol;
            s3_y_raw  <= y_sum_w[30:16];
            s3_cb_raw <= cb_sum_w[30:16];
            s3_cr_raw <= cr_sum_w[30:16];
        end
    end

    // -------------------------------------------------------------------------
    // Stage 3 -> Stage 4: Legal-Range Clamping & CSC Clip Telemetry
    // -------------------------------------------------------------------------
    wire signed [14:0] y_min_s = cfg_sdi_range ? 15'sd4    : 15'sd64;
    wire signed [14:0] y_max_s = cfg_sdi_range ? 15'sd1019 : 15'sd940;
    wire signed [14:0] c_min_s = cfg_sdi_range ? 15'sd4    : 15'sd64;
    wire signed [14:0] c_max_s = cfg_sdi_range ? 15'sd1019 : 15'sd960;

    wire y_lo_clip  = (s3_y_raw  < y_min_s);
    wire y_hi_clip  = (s3_y_raw  > y_max_s);
    wire cb_lo_clip = (s3_cb_raw < c_min_s);
    wire cb_hi_clip = (s3_cb_raw > c_max_s);
    wire cr_lo_clip = (s3_cr_raw < c_min_s);
    wire cr_hi_clip = (s3_cr_raw > c_max_s);

    wire [9:0] y_clamped  = y_lo_clip  ? y_min_s[9:0] : (y_hi_clip  ? y_max_s[9:0] : s3_y_raw[9:0]);
    wire [9:0] cb_clamped = cb_lo_clip ? c_min_s[9:0] : (cb_hi_clip ? c_max_s[9:0] : s3_cb_raw[9:0]);
    wire [9:0] cr_clamped = cr_lo_clip ? c_min_s[9:0] : (cr_hi_clip ? c_max_s[9:0] : s3_cr_raw[9:0]);

    wire csc_y_clipped = y_lo_clip | y_hi_clip;
    wire csc_c_clipped = cb_lo_clip | cb_hi_clip | cr_lo_clip | cr_hi_clip;

    reg       s4_valid, s4_sof, s4_eol;
    reg [9:0] s4_y, s4_cb, s4_cr;

    always @(posedge clk) begin
        if (!rst_n) begin
            s4_valid       <= 1'b0;
            s4_sof         <= 1'b0;
            s4_eol         <= 1'b0;
            s4_y           <= 10'd64;
            s4_cb          <= 10'd512;
            s4_cr          <= 10'd512;
            y_clip_cnt     <= 16'd0;
            csc_c_clip_cnt <= 16'd0;
        end else begin
            s4_valid <= s3_valid;
            s4_sof   <= s3_sof;
            s4_eol   <= s3_eol;
            s4_y     <= y_clamped;
            s4_cb    <= cb_clamped;
            s4_cr    <= cr_clamped;

            if (clear_stats) begin
                y_clip_cnt     <= 16'd0;
                csc_c_clip_cnt <= 16'd0;
            end else begin
                if (s3_valid && csc_y_clipped && (y_clip_cnt != 16'hFFFF))
                    y_clip_cnt <= y_clip_cnt + 16'd1;
                if (s3_valid && csc_c_clipped && (csc_c_clip_cnt != 16'hFFFF))
                    csc_c_clip_cnt <= csc_c_clip_cnt + 16'd1;
            end
        end
    end

    // -------------------------------------------------------------------------
    // Stage 4 -> Stage 5: 7-Tap Horizontal Shift Register, Line-Boundary Edge
    // Replication, and Symmetric FIR Pre-Addition
    //   sr[0] = newest pixel, sr[3] = center pixel, sr[6] = oldest pixel
    //   Luma only needs 4 stages (sr_y0..sr_y3) to stay co-sited with sr[3].
    // -------------------------------------------------------------------------
    reg [9:0] sr_y0, sr_y1, sr_y2, sr_y3;
    reg [9:0] sr_cb0, sr_cb1, sr_cb2, sr_cb3, sr_cb4, sr_cb5, sr_cb6;
    reg [9:0] sr_cr0, sr_cr1, sr_cr2, sr_cr3, sr_cr4, sr_cr5, sr_cr6;
    reg [3:0] sr_valid;
    reg [3:0] sr_sof;
    reg [5:0] sr_sol;
    reg [3:0] sr_eol;

    reg       at_eol;
    reg [2:0] flush_cnt;

    wire s4_sol   = at_eol;
    wire do_flush = (~s4_valid) & at_eol & (flush_cnt != 3'd0);
    wire sr_shift = s4_valid | do_flush;

    // Edge-replicated 7-tap window centered at sr[3]
    // Left taps (x-1 -> t4, x-2 -> t5, x-3 -> t6)
    reg [9:0] cb_t4, cb_t5, cb_t6;
    reg [9:0] cr_t4, cr_t5, cr_t6;
    always @(*) begin
        if (sr_sol[3]) begin
            cb_t4 = sr_cb3; cb_t5 = sr_cb3; cb_t6 = sr_cb3;
            cr_t4 = sr_cr3; cr_t5 = sr_cr3; cr_t6 = sr_cr3;
        end else if (sr_sol[4]) begin
            cb_t4 = sr_cb4; cb_t5 = sr_cb4; cb_t6 = sr_cb4;
            cr_t4 = sr_cr4; cr_t5 = sr_cr4; cr_t6 = sr_cr4;
        end else if (sr_sol[5]) begin
            cb_t4 = sr_cb4; cb_t5 = sr_cb5; cb_t6 = sr_cb5;
            cr_t4 = sr_cr4; cr_t5 = sr_cr5; cr_t6 = sr_cr5;
        end else begin
            cb_t4 = sr_cb4; cb_t5 = sr_cb5; cb_t6 = sr_cb6;
            cr_t4 = sr_cr4; cr_t5 = sr_cr5; cr_t6 = sr_cr6;
        end
    end

    // Right taps (x+1 -> t2, x+2 -> t1, x+3 -> t0)
    reg [9:0] cb_t2, cb_t1, cb_t0;
    reg [9:0] cr_t2, cr_t1, cr_t0;
    always @(*) begin
        if (sr_eol[3]) begin
            cb_t2 = sr_cb3; cb_t1 = sr_cb3; cb_t0 = sr_cb3;
            cr_t2 = sr_cr3; cr_t1 = sr_cr3; cr_t0 = sr_cr3;
        end else if (sr_eol[2]) begin
            cb_t2 = sr_cb2; cb_t1 = sr_cb2; cb_t0 = sr_cb2;
            cr_t2 = sr_cr2; cr_t1 = sr_cr2; cr_t0 = sr_cr2;
        end else if (sr_eol[1]) begin
            cb_t2 = sr_cb2; cb_t1 = sr_cb1; cb_t0 = sr_cb1;
            cr_t2 = sr_cr2; cr_t1 = sr_cr1; cr_t0 = sr_cr1;
        end else begin
            cb_t2 = sr_cb2; cb_t1 = sr_cb1; cb_t0 = sr_cb0;
            cr_t2 = sr_cr2; cr_t1 = sr_cr1; cr_t0 = sr_cr0;
        end
    end

    // Symmetric pre-adders for 7-tap linear-phase FIR
    wire [10:0] cb_pre0 = {1'b0, cb_t0} + {1'b0, cb_t6};
    wire [10:0] cb_pre1 = {1'b0, cb_t1} + {1'b0, cb_t5};
    wire [10:0] cb_pre2 = {1'b0, cb_t2} + {1'b0, cb_t4};
    wire [10:0] cr_pre0 = {1'b0, cr_t0} + {1'b0, cr_t6};
    wire [10:0] cr_pre1 = {1'b0, cr_t1} + {1'b0, cr_t5};
    wire [10:0] cr_pre2 = {1'b0, cr_t2} + {1'b0, cr_t4};

    reg        s5_valid, s5_sof, s5_sol, s5_eol;
    reg [9:0]  s5_y;
    reg [10:0] s5_cb_s0, s5_cb_s1, s5_cb_s2;
    reg [9:0]  s5_cb_s3;
    reg [10:0] s5_cr_s0, s5_cr_s1, s5_cr_s2;
    reg [9:0]  s5_cr_s3;

    always @(posedge clk) begin
        if (!rst_n) begin
            sr_y0     <= 10'd64;  sr_y1  <= 10'd64;  sr_y2  <= 10'd64;  sr_y3  <= 10'd64;
            sr_cb0    <= 10'd512; sr_cb1 <= 10'd512; sr_cb2 <= 10'd512; sr_cb3 <= 10'd512;
            sr_cb4    <= 10'd512; sr_cb5 <= 10'd512; sr_cb6 <= 10'd512;
            sr_cr0    <= 10'd512; sr_cr1 <= 10'd512; sr_cr2 <= 10'd512; sr_cr3 <= 10'd512;
            sr_cr4    <= 10'd512; sr_cr5 <= 10'd512; sr_cr6 <= 10'd512;
            sr_valid  <= 4'd0;
            sr_sof    <= 4'd0;
            sr_sol    <= 6'd0;
            sr_eol    <= 4'd0;
            at_eol    <= 1'b1;
            flush_cnt <= 3'd0;

            s5_valid  <= 1'b0;
            s5_sof    <= 1'b0;
            s5_sol    <= 1'b0;
            s5_eol    <= 1'b0;
            s5_y      <= 10'd64;
            s5_cb_s0  <= 11'd0; s5_cb_s1 <= 11'd0; s5_cb_s2 <= 11'd0; s5_cb_s3 <= 10'd0;
            s5_cr_s0  <= 11'd0; s5_cr_s1 <= 11'd0; s5_cr_s2 <= 11'd0; s5_cr_s3 <= 10'd0;
        end else begin
            // Capture center tap into Stage 5 whenever the window advances
            s5_valid <= sr_shift & sr_valid[3];
            s5_sof   <= sr_sof[3];
            s5_sol   <= sr_sol[3];
            s5_eol   <= sr_eol[3];
            s5_y     <= sr_y3;
            s5_cb_s0 <= cb_pre0;
            s5_cb_s1 <= cb_pre1;
            s5_cb_s2 <= cb_pre2;
            s5_cb_s3 <= sr_cb3;
            s5_cr_s0 <= cr_pre0;
            s5_cr_s1 <= cr_pre1;
            s5_cr_s2 <= cr_pre2;
            s5_cr_s3 <= sr_cr3;

            if (s4_valid) begin
                sr_y3    <= sr_y2;   sr_y2  <= sr_y1;  sr_y1  <= sr_y0;  sr_y0  <= s4_y;
                sr_cb6   <= sr_cb5;  sr_cb5 <= sr_cb4; sr_cb4 <= sr_cb3; sr_cb3 <= sr_cb2;
                sr_cb2   <= sr_cb1;  sr_cb1 <= sr_cb0; sr_cb0 <= s4_cb;
                sr_cr6   <= sr_cr5;  sr_cr5 <= sr_cr4; sr_cr4 <= sr_cr3; sr_cr3 <= sr_cr2;
                sr_cr2   <= sr_cr1;  sr_cr1 <= sr_cr0; sr_cr0 <= s4_cr;
                sr_valid <= {sr_valid[2:0], 1'b1};
                sr_sof   <= {sr_sof[2:0],   s4_sof};
                sr_sol   <= {sr_sol[4:0],   s4_sol};
                sr_eol   <= {sr_eol[2:0],   s4_eol};
                at_eol   <= s4_eol;
                if (s4_eol)
                    flush_cnt <= 3'd4;
            end else if (do_flush) begin
                sr_y3     <= sr_y2;   sr_y2  <= sr_y1;  sr_y1  <= sr_y0;  sr_y0  <= 10'd64;
                sr_cb6    <= sr_cb5;  sr_cb5 <= sr_cb4; sr_cb4 <= sr_cb3; sr_cb3 <= sr_cb2;
                sr_cb2    <= sr_cb1;  sr_cb1 <= sr_cb0; sr_cb0 <= 10'd512;
                sr_cr6    <= sr_cr5;  sr_cr5 <= sr_cr4; sr_cr4 <= sr_cr3; sr_cr3 <= sr_cr2;
                sr_cr2    <= sr_cr1;  sr_cr1 <= sr_cr0; sr_cr0 <= 10'd512;
                sr_valid  <= {sr_valid[2:0], 1'b0};
                sr_sof    <= {sr_sof[2:0],   1'b0};
                sr_sol    <= {sr_sol[4:0],   1'b0};
                sr_eol    <= {sr_eol[2:0],   1'b0};
                flush_cnt <= flush_cnt - 3'd1;
            end
        end
    end

    // -------------------------------------------------------------------------
    // Stage 5 -> Stage 6: Dual 7-Tap Symmetric Chroma FIR Multipliers (8 DSP $mul)
    // -------------------------------------------------------------------------
    wire signed [11:0] cb_s0_s = $signed({1'b0,  s5_cb_s0});
    wire signed [11:0] cb_s1_s = $signed({1'b0,  s5_cb_s1});
    wire signed [11:0] cb_s2_s = $signed({1'b0,  s5_cb_s2});
    wire signed [11:0] cb_s3_s = $signed({2'b00, s5_cb_s3});
    wire signed [11:0] cr_s0_s = $signed({1'b0,  s5_cr_s0});
    wire signed [11:0] cr_s1_s = $signed({1'b0,  s5_cr_s1});
    wire signed [11:0] cr_s2_s = $signed({1'b0,  s5_cr_s2});
    wire signed [11:0] cr_s3_s = $signed({2'b00, s5_cr_s3});

    reg               s6_valid, s6_sof, s6_sol, s6_eol;
    reg        [9:0]  s6_y;
    reg signed [27:0] s6_cb_m0, s6_cb_m1, s6_cb_m2, s6_cb_m3;
    reg signed [27:0] s6_cr_m0, s6_cr_m1, s6_cr_m2, s6_cr_m3;

    always @(posedge clk) begin
        if (!rst_n) begin
            s6_valid <= 1'b0;
            s6_sof   <= 1'b0;
            s6_sol   <= 1'b0;
            s6_eol   <= 1'b0;
            s6_y     <= 10'd64;
            s6_cb_m0 <= 28'sd0; s6_cb_m1 <= 28'sd0; s6_cb_m2 <= 28'sd0; s6_cb_m3 <= 28'sd0;
            s6_cr_m0 <= 28'sd0; s6_cr_m1 <= 28'sd0; s6_cr_m2 <= 28'sd0; s6_cr_m3 <= 28'sd0;
        end else begin
            s6_valid <= s5_valid;
            s6_sof   <= s5_sof;
            s6_sol   <= s5_sol;
            s6_eol   <= s5_eol;
            s6_y     <= s5_y;
            s6_cb_m0 <= cb_s0_s * fir_h0;
            s6_cb_m1 <= cb_s1_s * fir_h1;
            s6_cb_m2 <= cb_s2_s * fir_h2;
            s6_cb_m3 <= cb_s3_s * fir_h3;
            s6_cr_m0 <= cr_s0_s * fir_h0;
            s6_cr_m1 <= cr_s1_s * fir_h1;
            s6_cr_m2 <= cr_s2_s * fir_h2;
            s6_cr_m3 <= cr_s3_s * fir_h3;
        end
    end

    // -------------------------------------------------------------------------
    // Stage 6 -> Stage 7: FIR Adder Tree & Q1.14 Rounding (+0.5 = 8192)
    // -------------------------------------------------------------------------
    wire signed [29:0] cb_m0_ext = s6_cb_m0;
    wire signed [29:0] cb_m1_ext = s6_cb_m1;
    wire signed [29:0] cb_m2_ext = s6_cb_m2;
    wire signed [29:0] cb_m3_ext = s6_cb_m3;
    wire signed [29:0] cr_m0_ext = s6_cr_m0;
    wire signed [29:0] cr_m1_ext = s6_cr_m1;
    wire signed [29:0] cr_m2_ext = s6_cr_m2;
    wire signed [29:0] cr_m3_ext = s6_cr_m3;

    wire signed [29:0] cb_fir_sum = (cb_m0_ext + cb_m1_ext) + (cb_m2_ext + cb_m3_ext) + 30'sd8192;
    wire signed [29:0] cr_fir_sum = (cr_m0_ext + cr_m1_ext) + (cr_m2_ext + cr_m3_ext) + 30'sd8192;

    reg               s7_valid, s7_sof, s7_sol, s7_eol;
    reg        [9:0]  s7_y;
    reg signed [15:0] s7_cb_raw, s7_cr_raw;

    always @(posedge clk) begin
        if (!rst_n) begin
            s7_valid  <= 1'b0;
            s7_sof    <= 1'b0;
            s7_sol    <= 1'b0;
            s7_eol    <= 1'b0;
            s7_y      <= 10'd64;
            s7_cb_raw <= 16'sd512;
            s7_cr_raw <= 16'sd512;
        end else begin
            s7_valid  <= s6_valid;
            s7_sof    <= s6_sof;
            s7_sol    <= s6_sol;
            s7_eol    <= s6_eol;
            s7_y      <= s6_y;
            s7_cb_raw <= cb_fir_sum[29:14];
            s7_cr_raw <= cr_fir_sum[29:14];
        end
    end

    // -------------------------------------------------------------------------
    // Stage 7 -> Output: Post-FIR Legal-Range Clamping, Co-Sited 4:2:2 Muxing,
    // and FIR Clip / Scanline Counters
    // -------------------------------------------------------------------------
    wire signed [15:0] c_min16 = cfg_sdi_range ? 16'sd4    : 16'sd64;
    wire signed [15:0] c_max16 = cfg_sdi_range ? 16'sd1019 : 16'sd960;

    wire fir_cb_lo = (s7_cb_raw < c_min16);
    wire fir_cb_hi = (s7_cb_raw > c_max16);
    wire fir_cr_lo = (s7_cr_raw < c_min16);
    wire fir_cr_hi = (s7_cr_raw > c_max16);

    wire [9:0] fir_cb_clamped = fir_cb_lo ? c_min16[9:0] : (fir_cb_hi ? c_max16[9:0] : s7_cb_raw[9:0]);
    wire [9:0] fir_cr_clamped = fir_cr_lo ? c_min16[9:0] : (fir_cr_hi ? c_max16[9:0] : s7_cr_raw[9:0]);

    wire fir_cb_clipped = fir_cb_lo | fir_cb_hi;
    wire fir_cr_clipped = fir_cr_lo | fir_cr_hi;

    reg       next_odd;
    reg [9:0] cr_hold;
    reg       cr_hold_clipped;

    wire cur_odd = s7_sol ? 1'b0 : next_odd;
    wire emit_c_clipped = cur_odd ? cr_hold_clipped : fir_cb_clipped;

    always @(posedge clk) begin
        if (!rst_n) begin
            out_valid       <= 1'b0;
            out_sof         <= 1'b0;
            out_eol         <= 1'b0;
            out_is_cr       <= 1'b0;
            out_y           <= 10'd64;
            out_c           <= 10'd512;
            next_odd        <= 1'b0;
            cr_hold         <= 10'd512;
            cr_hold_clipped <= 1'b0;
            fir_c_clip_cnt  <= 16'd0;
            line_cnt        <= 16'd0;
        end else begin
            out_valid <= s7_valid;
            out_sof   <= s7_valid & s7_sof;
            out_eol   <= s7_valid & s7_eol;

            if (s7_valid) begin
                out_y     <= s7_y;
                out_is_cr <= cur_odd;
                if (!cur_odd) begin
                    out_c           <= fir_cb_clamped;
                    cr_hold         <= fir_cr_clamped;
                    cr_hold_clipped <= fir_cr_clipped;
                end else begin
                    out_c           <= cr_hold;
                end
                next_odd <= ~cur_odd;
            end

            if (clear_stats) begin
                fir_c_clip_cnt <= 16'd0;
                line_cnt       <= 16'd0;
            end else begin
                if (s7_valid && emit_c_clipped && (fir_c_clip_cnt != 16'hFFFF))
                    fir_c_clip_cnt <= fir_c_clip_cnt + 16'd1;
                if (s7_valid && s7_eol && (line_cnt != 16'hFFFF))
                    line_cnt <= line_cnt + 16'd1;
            end
        end
    end

endmodule
