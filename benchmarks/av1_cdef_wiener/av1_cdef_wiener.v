// =============================================================================
// av1_cdef_wiener.v
// AV1 (AOMedia Video 1) In-Loop CDEF (Section 7.15) + 7x7 Separable Symmetric
// Wiener Loop-Restoration Pipeline (Section 7.17.4) for 10-bit Luma Frames
// up to 128x128 (2x2 grid of 64x64 superblocks).
//
// Architecture:
//   - 16-bank column-interleaved synchronous Frame BRAMs (Input, Intermediate,
//     Output; 16 x 1024 x 10-bit each) enabling 12-pixel/cycle 12x12 halo fetch
//     for CDEF (crossing internal 64x64 superblock borders seamlessly),
//     8-pixel/cycle CDEF writeback & host I/O, and 16-pixel/cycle streaming for
//     Wiener restoration.
//   - Per-64x64-superblock CDEF strength table (4 superblocks in 2x2 grid) with
//     runtime frame dimensions (width in 16-pixel units 16..128, height in
//     8-pixel units 8..128).
//   - Stage 1 (av1_cdef_find_dir): Exact AV1 Section 7.15.2/7.15.3 8-direction
//     orientation detector on an 8x8 block (64 pixels in parallel) with exact
//     partial sums, div_table weighting, argmax, directional variance, forced
//     dir=0/var=0 when nominal pri_strength==0, and exact variance-based
//     strength scaling (only zeroed when var==0, preserving 1 <= var <= 63).
//   - Stage 2 (av1_cdef_filter_8x8): Parallel 64-pixel (768-constrain-unit)
//     non-linear AV1 CDEF filter with exact primary tap selection using
//     (pri_strength >> (PIX_W-8)) & 1, constrain function, symmetric rounding,
//     and AV1 CDEF_VERY_LARGE unavailable-pixel skipping outside the true frame
//     boundary (excluded from both weighted sum and min/max clamping bounds).
//   - Stage 3 (av1_wiener_7x7): 16-wide 7x7 separable symmetric Wiener filter
//     across the full frame with true-frame replicate-edge clamping (and full
//     cross-superblock continuity across internal 64x64 borders), 6-row
//     synchronous line buffers with single-chunk forwarding, AV1 10-bit
//     rounding shifts (round_bits_h=3, round_bits_v=11), and 10-bit saturation.
//
// Pure Verilog-2005, portable synchronous BRAMs and DSP multipliers.
// =============================================================================

`timescale 1ns/1ps

// -----------------------------------------------------------------------------
// Simple Dual-Port Synchronous BRAM
// -----------------------------------------------------------------------------
module av1_sdp_ram #(
    parameter WIDTH  = 10,
    parameter DEPTH  = 1024,
    parameter ADDR_W = 10
) (
    input  wire              clk,
    input  wire              wr_en,
    input  wire [ADDR_W-1:0] wr_addr,
    input  wire [WIDTH-1:0]  wr_data,
    input  wire [ADDR_W-1:0] rd_addr,
    output reg  [WIDTH-1:0]  rd_data
);
    reg [WIDTH-1:0] mem [0:DEPTH-1];

    always @(posedge clk) begin
        if (wr_en) begin
            mem[wr_addr] <= wr_data;
        end
        rd_data <= mem[rd_addr];
    end
endmodule

// -----------------------------------------------------------------------------
// Stage 1: Exact AV1 8-Direction Orientation Detector (8x8 block in parallel)
// -----------------------------------------------------------------------------
module av1_cdef_find_dir #(
    parameter PIX_W = 10
) (
    input  wire                    clk,
    input  wire                    rst_n,
    input  wire                    in_valid,
    input  wire [64*PIX_W-1:0]     blk_pix,
    input  wire [5:0]              pri_strength,

    output reg                     out_valid,
    output reg  [2:0]              best_dir,
    output reg  [19:0]             dir_var,
    output reg  [5:0]              eff_pri_strength
);
    localparam COEFF_SHIFT = (PIX_W > 8) ? (PIX_W - 8) : 0;

    // Exact AV1 centering: x = (p >> coeffShift) - 128 (signed 8-bit)
    wire signed [7:0] x [0:7][0:7];
    genvar gr, gc;
    generate
        for (gr = 0; gr < 8; gr = gr + 1) begin : gen_center_r
            for (gc = 0; gc < 8; gc = gc + 1) begin : gen_center_c
                wire [PIX_W-1:0] px = blk_pix[(gr*8 + gc)*PIX_W +: PIX_W];
                // (px[PIX_W-1:COEFF_SHIFT] - 128) in 8-bit two's complement
                assign x[gr][gc] = {~px[PIX_W-1], px[PIX_W-2:COEFF_SHIFT]};
            end
        end
    endgenerate

    // Helper: sign-extend 8-bit to 11-bit
    function signed [10:0] sx8;
        input signed [7:0] v;
        begin
            sx8 = {{3{v[7]}}, v};
        end
    endfunction

    // -------------------------------------------------------------------------
    // Pipeline valid & nominal pri_strength shift chain (9 stages total)
    // -------------------------------------------------------------------------
    reg [8:0] v_pipe;
    reg [5:0] str_pipe [0:8];
    integer si;

    // -------------------------------------------------------------------------
    // Stage 1: Half-line partial sums (up to 4 pixels per half -> 11-bit signed)
    // All 90 directional lines across directions 0..7:
    //   d=0 (45 deg):   15 lines (r+c = k)
    //   d=1 (26.6 deg): 11 lines (r+(c>>1) = k)
    //   d=2 (0 deg):     8 lines (r = k)
    //   d=3 (-26.6 deg):11 lines (3+r-(c>>1) = k)
    //   d=4 (-45 deg):  15 lines (7+r-c = k)
    //   d=5 (-63.4 deg):11 lines (3-(r>>1)+c = k)
    //   d=6 (90 deg):    8 lines (c = k)
    //   d=7 (63.4 deg): 11 lines ((r>>1)+c = k)
    // -------------------------------------------------------------------------
    reg signed [10:0] p0_a [0:14], p0_b [0:14];
    reg signed [10:0] p1_a [0:10], p1_b [0:10];
    reg signed [10:0] p2_a [0:7],  p2_b [0:7];
    reg signed [10:0] p3_a [0:10], p3_b [0:10];
    reg signed [10:0] p4_a [0:14], p4_b [0:14];
    reg signed [10:0] p5_a [0:10], p5_b [0:10];
    reg signed [10:0] p6_a [0:7],  p6_b [0:7];
    reg signed [10:0] p7_a [0:10], p7_b [0:10];

    integer r, c, k;
    reg signed [10:0] acc_a, acc_b;

    always @(posedge clk) begin
        if (!rst_n) begin
            v_pipe <= 9'd0;
            for (si = 0; si < 9; si = si + 1) str_pipe[si] <= 6'd0;
        end else begin
            v_pipe <= {v_pipe[7:0], in_valid};
            str_pipe[0] <= pri_strength;
            for (si = 1; si < 9; si = si + 1) str_pipe[si] <= str_pipe[si-1];
        end

        if (in_valid) begin
            // d = 0: r + c = k (k = 0..14), split by r < 4 vs r >= 4
            for (k = 0; k < 15; k = k + 1) begin
                acc_a = 11'sd0;
                acc_b = 11'sd0;
                for (r = 0; r < 4; r = r + 1) begin
                    c = k - r;
                    if (c >= 0 && c < 8) acc_a = acc_a + sx8(x[r][c]);
                end
                for (r = 4; r < 8; r = r + 1) begin
                    c = k - r;
                    if (c >= 0 && c < 8) acc_b = acc_b + sx8(x[r][c]);
                end
                p0_a[k] <= acc_a;
                p0_b[k] <= acc_b;
            end

            // d = 1: r + (c >> 1) = k (k = 0..10), split by c < 4 vs c >= 4
            for (k = 0; k < 11; k = k + 1) begin
                acc_a = 11'sd0;
                acc_b = 11'sd0;
                for (c = 0; c < 4; c = c + 1) begin
                    r = k - (c >> 1);
                    if (r >= 0 && r < 8) acc_a = acc_a + sx8(x[r][c]);
                end
                for (c = 4; c < 8; c = c + 1) begin
                    r = k - (c >> 1);
                    if (r >= 0 && r < 8) acc_b = acc_b + sx8(x[r][c]);
                end
                p1_a[k] <= acc_a;
                p1_b[k] <= acc_b;
            end

            // d = 2: r = k (k = 0..7)
            for (k = 0; k < 8; k = k + 1) begin
                p2_a[k] <= sx8(x[k][0]) + sx8(x[k][1]) + sx8(x[k][2]) + sx8(x[k][3]);
                p2_b[k] <= sx8(x[k][4]) + sx8(x[k][5]) + sx8(x[k][6]) + sx8(x[k][7]);
            end

            // d = 3: 3 + r - (c >> 1) = k (k = 0..10), split by c < 4 vs c >= 4
            for (k = 0; k < 11; k = k + 1) begin
                acc_a = 11'sd0;
                acc_b = 11'sd0;
                for (c = 0; c < 4; c = c + 1) begin
                    r = k - 3 + (c >> 1);
                    if (r >= 0 && r < 8) acc_a = acc_a + sx8(x[r][c]);
                end
                for (c = 4; c < 8; c = c + 1) begin
                    r = k - 3 + (c >> 1);
                    if (r >= 0 && r < 8) acc_b = acc_b + sx8(x[r][c]);
                end
                p3_a[k] <= acc_a;
                p3_b[k] <= acc_b;
            end

            // d = 4: 7 + r - c = k (k = 0..14), split by r < 4 vs r >= 4
            for (k = 0; k < 15; k = k + 1) begin
                acc_a = 11'sd0;
                acc_b = 11'sd0;
                for (r = 0; r < 4; r = r + 1) begin
                    c = 7 + r - k;
                    if (c >= 0 && c < 8) acc_a = acc_a + sx8(x[r][c]);
                end
                for (r = 4; r < 8; r = r + 1) begin
                    c = 7 + r - k;
                    if (c >= 0 && c < 8) acc_b = acc_b + sx8(x[r][c]);
                end
                p4_a[k] <= acc_a;
                p4_b[k] <= acc_b;
            end

            // d = 5: 3 - (r >> 1) + c = k (k = 0..10), split by r < 4 vs r >= 4
            for (k = 0; k < 11; k = k + 1) begin
                acc_a = 11'sd0;
                acc_b = 11'sd0;
                for (r = 0; r < 4; r = r + 1) begin
                    c = k - 3 + (r >> 1);
                    if (c >= 0 && c < 8) acc_a = acc_a + sx8(x[r][c]);
                end
                for (r = 4; r < 8; r = r + 1) begin
                    c = k - 3 + (r >> 1);
                    if (c >= 0 && c < 8) acc_b = acc_b + sx8(x[r][c]);
                end
                p5_a[k] <= acc_a;
                p5_b[k] <= acc_b;
            end

            // d = 6: c = k (k = 0..7)
            for (k = 0; k < 8; k = k + 1) begin
                p6_a[k] <= sx8(x[0][k]) + sx8(x[1][k]) + sx8(x[2][k]) + sx8(x[3][k]);
                p6_b[k] <= sx8(x[4][k]) + sx8(x[5][k]) + sx8(x[6][k]) + sx8(x[7][k]);
            end

            // d = 7: (r >> 1) + c = k (k = 0..10), split by r < 4 vs r >= 4
            for (k = 0; k < 11; k = k + 1) begin
                acc_a = 11'sd0;
                acc_b = 11'sd0;
                for (r = 0; r < 4; r = r + 1) begin
                    c = k - (r >> 1);
                    if (c >= 0 && c < 8) acc_a = acc_a + sx8(x[r][c]);
                end
                for (r = 4; r < 8; r = r + 1) begin
                    c = k - (r >> 1);
                    if (c >= 0 && c < 8) acc_b = acc_b + sx8(x[r][c]);
                end
                p7_a[k] <= acc_a;
                p7_b[k] <= acc_b;
            end
        end
    end

    // -------------------------------------------------------------------------
    // Stage 2: Complete 12-bit signed partial sums (90 lines)
    // -------------------------------------------------------------------------
    reg signed [11:0] partial0 [0:14];
    reg signed [11:0] partial1 [0:10];
    reg signed [11:0] partial2 [0:7];
    reg signed [11:0] partial3 [0:10];
    reg signed [11:0] partial4 [0:14];
    reg signed [11:0] partial5 [0:10];
    reg signed [11:0] partial6 [0:7];
    reg signed [11:0] partial7 [0:10];

    always @(posedge clk) begin
        if (v_pipe[0]) begin
            for (k = 0; k < 15; k = k + 1) begin
                partial0[k] <= {p0_a[k][10], p0_a[k]} + {p0_b[k][10], p0_b[k]};
                partial4[k] <= {p4_a[k][10], p4_a[k]} + {p4_b[k][10], p4_b[k]};
            end
            for (k = 0; k < 11; k = k + 1) begin
                partial1[k] <= {p1_a[k][10], p1_a[k]} + {p1_b[k][10], p1_b[k]};
                partial3[k] <= {p3_a[k][10], p3_a[k]} + {p3_b[k][10], p3_b[k]};
                partial5[k] <= {p5_a[k][10], p5_a[k]} + {p5_b[k][10], p5_b[k]};
                partial7[k] <= {p7_a[k][10], p7_a[k]} + {p7_b[k][10], p7_b[k]};
            end
            for (k = 0; k < 8; k = k + 1) begin
                partial2[k] <= {p2_a[k][10], p2_a[k]} + {p2_b[k][10], p2_b[k]};
                partial6[k] <= {p6_a[k][10], p6_a[k]} + {p6_b[k][10], p6_b[k]};
            end
        end
    end

    // -------------------------------------------------------------------------
    // Stage 3: 90 Parallel Squarers (12-bit signed x 12-bit signed -> 22-bit unsigned)
    // -------------------------------------------------------------------------
    reg [21:0] sq0 [0:14];
    reg [21:0] sq1 [0:10];
    reg [21:0] sq2 [0:7];
    reg [21:0] sq3 [0:10];
    reg [21:0] sq4 [0:14];
    reg [21:0] sq5 [0:10];
    reg [21:0] sq6 [0:7];
    reg [21:0] sq7 [0:10];

    reg signed [23:0] sq_tmp;
    always @(posedge clk) begin
        if (v_pipe[1]) begin
            for (k = 0; k < 15; k = k + 1) begin
                sq_tmp = partial0[k] * partial0[k];
                sq0[k] <= sq_tmp[21:0];
                sq_tmp = partial4[k] * partial4[k];
                sq4[k] <= sq_tmp[21:0];
            end
            for (k = 0; k < 11; k = k + 1) begin
                sq_tmp = partial1[k] * partial1[k];
                sq1[k] <= sq_tmp[21:0];
                sq_tmp = partial3[k] * partial3[k];
                sq3[k] <= sq_tmp[21:0];
                sq_tmp = partial5[k] * partial5[k];
                sq5[k] <= sq_tmp[21:0];
                sq_tmp = partial7[k] * partial7[k];
                sq7[k] <= sq_tmp[21:0];
            end
            for (k = 0; k < 8; k = k + 1) begin
                sq_tmp = partial2[k] * partial2[k];
                sq2[k] <= sq_tmp[21:0];
                sq_tmp = partial6[k] * partial6[k];
                sq6[k] <= sq_tmp[21:0];
            end
        end
    end

    // -------------------------------------------------------------------------
    // Stage 4: Pair identical-length lines and reduce length-8 groups
    // -------------------------------------------------------------------------
    reg [22:0] d0_pair [0:6], d4_pair [0:6];
    reg [21:0] d0_mid, d4_mid;

    reg [22:0] d1_pair [0:2], d3_pair [0:2], d5_pair [0:2], d7_pair [0:2];
    reg [24:0] d1_mid, d3_mid, d5_mid, d7_mid;

    reg [23:0] d2_s0, d2_s1, d6_s0, d6_s1;

    always @(posedge clk) begin
        if (v_pipe[2]) begin
            for (k = 0; k < 7; k = k + 1) begin
                d0_pair[k] <= {1'b0, sq0[k]} + {1'b0, sq0[14-k]};
                d4_pair[k] <= {1'b0, sq4[k]} + {1'b0, sq4[14-k]};
            end
            d0_mid <= sq0[7];
            d4_mid <= sq4[7];

            for (k = 0; k < 3; k = k + 1) begin
                d1_pair[k] <= {1'b0, sq1[k]} + {1'b0, sq1[10-k]};
                d3_pair[k] <= {1'b0, sq3[k]} + {1'b0, sq3[10-k]};
                d5_pair[k] <= {1'b0, sq5[k]} + {1'b0, sq5[10-k]};
                d7_pair[k] <= {1'b0, sq7[k]} + {1'b0, sq7[10-k]};
            end
            d1_mid <= ({3'd0, sq1[3]} + {3'd0, sq1[4]}) + ({3'd0, sq1[5]} + {3'd0, sq1[6]}) + {3'd0, sq1[7]};
            d3_mid <= ({3'd0, sq3[3]} + {3'd0, sq3[4]}) + ({3'd0, sq3[5]} + {3'd0, sq3[6]}) + {3'd0, sq3[7]};
            d5_mid <= ({3'd0, sq5[3]} + {3'd0, sq5[4]}) + ({3'd0, sq5[5]} + {3'd0, sq5[6]}) + {3'd0, sq5[7]};
            d7_mid <= ({3'd0, sq7[3]} + {3'd0, sq7[4]}) + ({3'd0, sq7[5]} + {3'd0, sq7[6]}) + {3'd0, sq7[7]};

            d2_s0 <= ({2'd0, sq2[0]} + {2'd0, sq2[1]}) + ({2'd0, sq2[2]} + {2'd0, sq2[3]});
            d2_s1 <= ({2'd0, sq2[4]} + {2'd0, sq2[5]}) + ({2'd0, sq2[6]} + {2'd0, sq2[7]});
            d6_s0 <= ({2'd0, sq6[0]} + {2'd0, sq6[1]}) + ({2'd0, sq6[2]} + {2'd0, sq6[3]});
            d6_s1 <= ({2'd0, sq6[4]} + {2'd0, sq6[5]}) + ({2'd0, sq6[6]} + {2'd0, sq6[7]});
        end
    end

    // -------------------------------------------------------------------------
    // Stage 5: Multiply by exact AV1 div_table (840/len: 840,420,280,210,168,140,120,105)
    // -------------------------------------------------------------------------
    reg [31:0] w0 [0:7], w4 [0:7];
    reg [31:0] w1 [0:3], w3 [0:3], w5 [0:3], w7 [0:3];
    reg [31:0] w2, w6;

    always @(posedge clk) begin
        if (v_pipe[3]) begin
            w0[0] <= d0_pair[0] * 32'd840;
            w0[1] <= d0_pair[1] * 32'd420;
            w0[2] <= d0_pair[2] * 32'd280;
            w0[3] <= d0_pair[3] * 32'd210;
            w0[4] <= d0_pair[4] * 32'd168;
            w0[5] <= d0_pair[5] * 32'd140;
            w0[6] <= d0_pair[6] * 32'd120;
            w0[7] <= d0_mid     * 32'd105;

            w4[0] <= d4_pair[0] * 32'd840;
            w4[1] <= d4_pair[1] * 32'd420;
            w4[2] <= d4_pair[2] * 32'd280;
            w4[3] <= d4_pair[3] * 32'd210;
            w4[4] <= d4_pair[4] * 32'd168;
            w4[5] <= d4_pair[5] * 32'd140;
            w4[6] <= d4_pair[6] * 32'd120;
            w4[7] <= d4_mid     * 32'd105;

            w1[0] <= d1_pair[0] * 32'd420;
            w1[1] <= d1_pair[1] * 32'd210;
            w1[2] <= d1_pair[2] * 32'd140;
            w1[3] <= d1_mid     * 32'd105;

            w3[0] <= d3_pair[0] * 32'd420;
            w3[1] <= d3_pair[1] * 32'd210;
            w3[2] <= d3_pair[2] * 32'd140;
            w3[3] <= d3_mid     * 32'd105;

            w5[0] <= d5_pair[0] * 32'd420;
            w5[1] <= d5_pair[1] * 32'd210;
            w5[2] <= d5_pair[2] * 32'd140;
            w5[3] <= d5_mid     * 32'd105;

            w7[0] <= d7_pair[0] * 32'd420;
            w7[1] <= d7_pair[1] * 32'd210;
            w7[2] <= d7_pair[2] * 32'd140;
            w7[3] <= d7_mid     * 32'd105;

            w2 <= ({1'b0, d2_s0} + {1'b0, d2_s1}) * 32'd105;
            w6 <= ({1'b0, d6_s0} + {1'b0, d6_s1}) * 32'd105;
        end
    end

    // -------------------------------------------------------------------------
    // Stage 6: Reduce weighted terms -> Stage 7: Final cost[0..7]
    // -------------------------------------------------------------------------
    reg [31:0] r0_a, r0_b, r4_a, r4_b;
    reg [31:0] r1_a, r1_b, r3_a, r3_b, r5_a, r5_b, r7_a, r7_b;
    reg [31:0] r2_d, r6_d;

    reg [31:0] cost_r [0:7];

    always @(posedge clk) begin
        // Stage 6
        if (v_pipe[4]) begin
            r0_a <= (w0[0] + w0[1]) + (w0[2] + w0[3]);
            r0_b <= (w0[4] + w0[5]) + (w0[6] + w0[7]);
            r4_a <= (w4[0] + w4[1]) + (w4[2] + w4[3]);
            r4_b <= (w4[4] + w4[5]) + (w4[6] + w4[7]);

            r1_a <= w1[0] + w1[1];
            r1_b <= w1[2] + w1[3];
            r3_a <= w3[0] + w3[1];
            r3_b <= w3[2] + w3[3];
            r5_a <= w5[0] + w5[1];
            r5_b <= w5[2] + w5[3];
            r7_a <= w7[0] + w7[1];
            r7_b <= w7[2] + w7[3];

            r2_d <= w2;
            r6_d <= w6;
        end

        // Stage 7
        if (v_pipe[5]) begin
            cost_r[0] <= r0_a + r0_b;
            cost_r[1] <= r1_a + r1_b;
            cost_r[2] <= r2_d;
            cost_r[3] <= r3_a + r3_b;
            cost_r[4] <= r4_a + r4_b;
            cost_r[5] <= r5_a + r5_b;
            cost_r[6] <= r6_d;
            cost_r[7] <= r7_a + r7_b;
        end
    end

    // -------------------------------------------------------------------------
    // Stage 8: 8-way Argmax (strict > so lower index wins ties, matching AV1)
    //          + orthogonal cost lookup and exact AV1 variance shift (>> 10)
    // -------------------------------------------------------------------------
    reg [31:0] m01_c, m23_c, m45_c, m67_c;
    reg [2:0]  m01_d, m23_d, m45_d, m67_d;
    reg [31:0] cost_d1 [0:7];

    reg [31:0] best_c_s9;
    reg [2:0]  best_d_s9;
    reg [31:0] ortho_c_s9;

    // Combinational 4->1 reduction in Stage 9
    wire [31:0] m03_c = (m23_c > m01_c) ? m23_c : m01_c;
    wire [2:0]  m03_d = (m23_c > m01_c) ? m23_d : m01_d;
    wire [31:0] m47_c = (m67_c > m45_c) ? m67_c : m45_c;
    wire [2:0]  m47_d = (m67_c > m45_c) ? m67_d : m45_d;
    wire [31:0] win_c = (m47_c > m03_c) ? m47_c : m03_c;
    wire [2:0]  win_d = (m47_c > m03_c) ? m47_d : m03_d;

    integer di;
    always @(posedge clk) begin
        // Stage 8: 8 -> 4
        if (v_pipe[6]) begin
            m01_c <= (cost_r[1] > cost_r[0]) ? cost_r[1] : cost_r[0];
            m01_d <= (cost_r[1] > cost_r[0]) ? 3'd1      : 3'd0;
            m23_c <= (cost_r[3] > cost_r[2]) ? cost_r[3] : cost_r[2];
            m23_d <= (cost_r[3] > cost_r[2]) ? 3'd3      : 3'd2;
            m45_c <= (cost_r[5] > cost_r[4]) ? cost_r[5] : cost_r[4];
            m45_d <= (cost_r[5] > cost_r[4]) ? 3'd5      : 3'd4;
            m67_c <= (cost_r[7] > cost_r[6]) ? cost_r[7] : cost_r[6];
            m67_d <= (cost_r[7] > cost_r[6]) ? 3'd7      : 3'd6;
            for (di = 0; di < 8; di = di + 1) cost_d1[di] <= cost_r[di];
        end

        // Stage 9: 4 -> 1 + ortho lookup
        if (v_pipe[7]) begin
            best_c_s9  <= win_c;
            best_d_s9  <= win_d;
            ortho_c_s9 <= cost_d1[win_d ^ 3'd4];
        end
    end

    // -------------------------------------------------------------------------
    // Stage 10 (Output): Exact AV1 Section 7.15.3
    //   dir = (priStr == 0) ? 0 : yDir
    //   var = (priStr == 0) ? 0 : ((best_cost - ortho_cost) >> 10)
    //   varStr = (var >> 6) ? Min(FloorLog2(var >> 6), 12) : 0
    //   adjPriStr = (var != 0) ? ((priStr * (4 + varStr) + 8) >> 4) : 0
    // -------------------------------------------------------------------------
    wire        pri_is_zero = (str_pipe[8] == 6'd0);
    wire [31:0] cost_diff   = (best_c_s9 >= ortho_c_s9) ? (best_c_s9 - ortho_c_s9) : 32'd0;
    wire [19:0] var_comb    = cost_diff[29:10];
    wire [13:0] var_shr6    = var_comb[19:6];

    function [3:0] msb14_cap12;
        input [13:0] v;
        begin
            if      (v[13] | v[12]) msb14_cap12 = 4'd12;
            else if (v[11])         msb14_cap12 = 4'd11;
            else if (v[10])         msb14_cap12 = 4'd10;
            else if (v[9])          msb14_cap12 = 4'd9;
            else if (v[8])          msb14_cap12 = 4'd8;
            else if (v[7])          msb14_cap12 = 4'd7;
            else if (v[6])          msb14_cap12 = 4'd6;
            else if (v[5])          msb14_cap12 = 4'd5;
            else if (v[4])          msb14_cap12 = 4'd4;
            else if (v[3])          msb14_cap12 = 4'd3;
            else if (v[2])          msb14_cap12 = 4'd2;
            else if (v[1])          msb14_cap12 = 4'd1;
            else                    msb14_cap12 = 4'd0;
        end
    endfunction

    wire [4:0]  var_scale = {1'b0, msb14_cap12(var_shr6)} + 5'd4; // 4..16
    wire [10:0] str_prod  = str_pipe[8] * var_scale + 11'd8;
    // Per AV1 spec: force 0 ONLY when nominal pri_strength==0 or var==0
    // (when 1 <= var <= 63, var_shr6==0 gives var_scale=4 -> (priStr*4+8)>>4).
    wire [5:0]  adj_str   = (pri_is_zero || (var_comb == 20'd0)) ? 6'd0 : str_prod[9:4];

    always @(posedge clk) begin
        if (!rst_n) begin
            out_valid        <= 1'b0;
            best_dir         <= 3'd0;
            dir_var          <= 20'd0;
            eff_pri_strength <= 6'd0;
        end else begin
            out_valid        <= v_pipe[8];
            best_dir         <= pri_is_zero ? 3'd0  : best_d_s9;
            dir_var          <= pri_is_zero ? 20'd0 : var_comb;
            eff_pri_strength <= adj_str;
        end
    end
endmodule

// -----------------------------------------------------------------------------
// Exact AV1 Non-Linear Constrain Function Unit
// f(d, S, D) = sign(d) * min(|d|, max(0, S - (|d| >> shift)))
// where shift = max(0, D - floor(log2(S))) is precomputed per 8x8 block.
// -----------------------------------------------------------------------------
module av1_cdef_constrain (
    input  wire              diff_sign,
    input  wire [9:0]        abs_d,
    input  wire [5:0]        strength,
    input  wire [3:0]        shift,
    output wire signed [6:0] out_val
);
    wire [9:0] shr_d   = abs_d >> shift;
    wire [9:0] str_ext = {4'd0, strength};
    wire [5:0] rem     = (str_ext > shr_d) ? (strength - shr_d[5:0]) : 6'd0;
    wire [5:0] mag     = (abs_d < {4'd0, rem}) ? abs_d[5:0] : rem;
    wire signed [6:0] pos_mag = {1'b0, mag};
    assign out_val = (strength == 6'd0) ? 7'sd0 : (diff_sign ? -pos_mag : pos_mag);
endmodule

// -----------------------------------------------------------------------------
// Single-Pixel Pipelined AV1 CDEF Filter Engine (instantiated 64x in parallel)
// Processes 1 center pixel + 12 directional neighbors in 5 pipeline stages.
// Unavailable neighbors (nb_valid[i]==0, AV1 CDEF_VERY_LARGE) are skipped:
// they contribute 0 to the weighted sum and are excluded from min/max bounds.
// -----------------------------------------------------------------------------
module av1_cdef_pixel_pe #(
    parameter PIX_W = 10
) (
    input  wire                clk,
    input  wire                rst_n,
    input  wire [4:0]          stage_en,
    input  wire [PIX_W-1:0]    center_pix,
    // 12 tapped neighbors: [0..3] primary (p0p, p0n, p1p, p1n),
    // [4..7] secondary dir+2 (s10p, s10n, s11p, s11n),
    // [8..11] secondary dir+6 (s20p, s20n, s21p, s21n)
    input  wire [12*PIX_W-1:0] nb_pix_flat,
    input  wire [11:0]         nb_valid,
    input  wire [5:0]          pri_str,
    input  wire [3:0]          pri_shift,
    input  wire                pri_odd,
    input  wire [4:0]          sec_str,
    input  wire [3:0]          sec_shift,
    input  wire                cdef_bypass,
    output reg  [PIX_W-1:0]    out_pix
);
    // Unpack 12 neighbor pixels
    wire [PIX_W-1:0] nb_in [0:11];
    genvar gi;
    generate
        for (gi = 0; gi < 12; gi = gi + 1) begin : gen_unp
            assign nb_in[gi] = nb_pix_flat[gi*PIX_W +: PIX_W];
        end
    endgenerate

    // Helper min/max
    function [PIX_W-1:0] min2;
        input [PIX_W-1:0] a, b;
        begin
            min2 = (a < b) ? a : b;
        end
    endfunction
    function [PIX_W-1:0] max2;
        input [PIX_W-1:0] a, b;
        begin
            max2 = (a > b) ? a : b;
        end
    endfunction

    // -------------------------------------------------------------------------
    // Stage 1: Register tapped neighbors, availability flags & center pixel
    // -------------------------------------------------------------------------
    reg [PIX_W-1:0] nb_s1 [0:11];
    reg [11:0]      nb_val_s1;
    reg [PIX_W-1:0] c_s1;
    reg [5:0]       pstr_s1;
    reg [3:0]       pshf_s1;
    reg             podd_s1;
    reg [4:0]       sstr_s1;
    reg [3:0]       sshf_s1;
    reg             byp_s1;

    integer i;
    always @(posedge clk) begin
        if (stage_en[0]) begin
            c_s1      <= center_pix;
            nb_val_s1 <= nb_valid;
            pstr_s1   <= pri_str;
            pshf_s1   <= pri_shift;
            podd_s1   <= pri_odd;
            sstr_s1   <= sec_str;
            sshf_s1   <= sec_shift;
            byp_s1    <= cdef_bypass;
            for (i = 0; i < 12; i = i + 1) nb_s1[i] <= nb_in[i];
        end
    end

    // Replace unavailable neighbors with c_s1 for min/max reduction (exact identity
    // since c_s1 is always included in min/max bounds).
    wire [PIX_W-1:0] nb_mm [0:11];
    generate
        for (gi = 0; gi < 12; gi = gi + 1) begin : gen_mm_val
            assign nb_mm[gi] = nb_val_s1[gi] ? nb_s1[gi] : c_s1;
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Stage 2: Diff sign/abs for all 12 taps (0 if unavailable) + Min/Max L1
    // -------------------------------------------------------------------------
    reg [11:0]      dsign_s2;
    reg [9:0]       absd_s2 [0:11];
    reg [PIX_W-1:0] min4_s2 [0:3];
    reg [PIX_W-1:0] max4_s2 [0:3];
    reg [PIX_W-1:0] c_s2;
    reg [5:0]       pstr_s2;
    reg [3:0]       pshf_s2;
    reg             podd_s2;
    reg [4:0]       sstr_s2;
    reg [3:0]       sshf_s2;
    reg             byp_s2;

    always @(posedge clk) begin
        if (stage_en[1]) begin
            c_s2    <= c_s1;
            pstr_s2 <= pstr_s1;
            pshf_s2 <= pshf_s1;
            podd_s2 <= podd_s1;
            sstr_s2 <= sstr_s1;
            sshf_s2 <= sshf_s1;
            byp_s2  <= byp_s1;

            for (i = 0; i < 12; i = i + 1) begin
                if (!nb_val_s1[i]) begin
                    // Unavailable pixel (AV1 CDEF_VERY_LARGE): constrain -> 0
                    dsign_s2[i] <= 1'b0;
                    absd_s2[i]  <= 10'd0;
                end else if (nb_s1[i] >= c_s1) begin
                    dsign_s2[i] <= 1'b0;
                    absd_s2[i]  <= nb_s1[i] - c_s1;
                end else begin
                    dsign_s2[i] <= 1'b1;
                    absd_s2[i]  <= c_s1 - nb_s1[i];
                end
            end

            min4_s2[0] <= min2(min2(nb_mm[0], nb_mm[1]), min2(nb_mm[2], nb_mm[3]));
            min4_s2[1] <= min2(min2(nb_mm[4], nb_mm[5]), min2(nb_mm[6], nb_mm[7]));
            min4_s2[2] <= min2(min2(nb_mm[8], nb_mm[9]), min2(nb_mm[10], nb_mm[11]));
            min4_s2[3] <= c_s1;

            max4_s2[0] <= max2(max2(nb_mm[0], nb_mm[1]), max2(nb_mm[2], nb_mm[3]));
            max4_s2[1] <= max2(max2(nb_mm[4], nb_mm[5]), max2(nb_mm[6], nb_mm[7]));
            max4_s2[2] <= max2(max2(nb_mm[8], nb_mm[9]), max2(nb_mm[10], nb_mm[11]));
            max4_s2[3] <= c_s1;
        end
    end

    // -------------------------------------------------------------------------
    // Stage 3: 12 Parallel Exact AV1 Constrain Units + Final Min/Max (4 -> 1)
    // -------------------------------------------------------------------------
    wire signed [6:0] c_comb [0:11];
    generate
        for (gi = 0; gi < 4; gi = gi + 1) begin : gen_constrain_pri
            av1_cdef_constrain u_cpri (
                .diff_sign (dsign_s2[gi]),
                .abs_d     (absd_s2[gi]),
                .strength  (pstr_s2),
                .shift     (pshf_s2),
                .out_val   (c_comb[gi])
            );
        end
        for (gi = 4; gi < 12; gi = gi + 1) begin : gen_constrain_sec
            av1_cdef_constrain u_csec (
                .diff_sign (dsign_s2[gi]),
                .abs_d     (absd_s2[gi]),
                .strength  ({1'b0, sstr_s2}),
                .shift     (sshf_s2),
                .out_val   (c_comb[gi])
            );
        end
    endgenerate

    reg signed [6:0] c_s3 [0:11];
    reg [PIX_W-1:0]  min_s3, max_s3, c_pix_s3;
    reg              podd_s3, byp_s3;

    always @(posedge clk) begin
        if (stage_en[2]) begin
            for (i = 0; i < 12; i = i + 1) c_s3[i] <= c_comb[i];
            min_s3   <= min2(min2(min4_s2[0], min4_s2[1]), min2(min4_s2[2], min4_s2[3]));
            max_s3   <= max2(max2(max4_s2[0], max4_s2[1]), max2(max4_s2[2], max4_s2[3]));
            c_pix_s3 <= c_s2;
            podd_s3  <= podd_s2;
            byp_s3   <= byp_s2;
        end
    end

    // -------------------------------------------------------------------------
    // Stage 4: Weighted Primary & Secondary Partial Sums
    //   pri_taps = (pri_odd ? {3,3} : {4,2})
    //   sec_taps = {2, 1}
    // -------------------------------------------------------------------------
    wire signed [7:0]  p0_sum  = {c_s3[0][6], c_s3[0]} + {c_s3[1][6], c_s3[1]};
    wire signed [7:0]  p1_sum  = {c_s3[2][6], c_s3[2]} + {c_s3[3][6], c_s3[3]};
    wire signed [11:0] p0_ext  = {{4{p0_sum[7]}}, p0_sum};
    wire signed [11:0] p1_ext  = {{4{p1_sum[7]}}, p1_sum};
    wire signed [11:0] pw0     = podd_s3 ? ((p0_ext <<< 1) + p0_ext) : (p0_ext <<< 2);
    wire signed [11:0] pw1     = podd_s3 ? ((p1_ext <<< 1) + p1_ext) : (p1_ext <<< 1);

    wire signed [8:0]  s0_sum  = ({{2{c_s3[4][6]}}, c_s3[4]} + {{2{c_s3[5][6]}}, c_s3[5]})
                               + ({{2{c_s3[8][6]}}, c_s3[8]} + {{2{c_s3[9][6]}}, c_s3[9]});
    wire signed [8:0]  s1_sum  = ({{2{c_s3[6][6]}}, c_s3[6]} + {{2{c_s3[7][6]}}, c_s3[7]})
                               + ({{2{c_s3[10][6]}}, c_s3[10]} + {{2{c_s3[11][6]}}, c_s3[11]});
    wire signed [11:0] sw0     = {{2{s0_sum[8]}}, s0_sum, 1'b0}; // * 2
    wire signed [11:0] sw1     = {{3{s1_sum[8]}}, s1_sum};       // * 1

    reg signed [12:0] pri_sum_s4, sec_sum_s4;
    reg [PIX_W-1:0]   min_s4, max_s4, c_pix_s4;
    reg               byp_s4;

    always @(posedge clk) begin
        if (stage_en[3]) begin
            pri_sum_s4 <= {pw0[11], pw0} + {pw1[11], pw1};
            sec_sum_s4 <= {sw0[11], sw0} + {sw1[11], sw1};
            min_s4     <= min_s3;
            max_s4     <= max_s3;
            c_pix_s4   <= c_pix_s3;
            byp_s4     <= byp_s3;
        end
    end

    // -------------------------------------------------------------------------
    // Stage 5: Final Sum + AV1 Symmetric Rounding + Ringing-Suppression Clamp
    // -------------------------------------------------------------------------
    wire signed [12:0] tot_sum = pri_sum_s4 + sec_sum_s4;
    wire signed [12:0] sum_adj = tot_sum + 13'sd8 - (tot_sum[12] ? 13'sd1 : 13'sd0);
    wire signed [12:0] delta   = sum_adj >>> 4;
    wire signed [12:0] raw_pix = $signed({3'b000, c_pix_s4}) + delta;

    wire [PIX_W-1:0] clamped_pix =
        (raw_pix < $signed({3'b000, min_s4})) ? min_s4 :
        (raw_pix > $signed({3'b000, max_s4})) ? max_s4 :
        raw_pix[PIX_W-1:0];

    always @(posedge clk) begin
        if (!rst_n) begin
            out_pix <= {PIX_W{1'b0}};
        end else if (stage_en[4]) begin
            out_pix <= byp_s4 ? c_pix_s4 : clamped_pix;
        end
    end
endmodule

// -----------------------------------------------------------------------------
// Stage 2: Parallel 8x8 Non-Linear CDEF Directional Filter (64 PEs = 768 taps)
// -----------------------------------------------------------------------------
module av1_cdef_filter_8x8 #(
    parameter PIX_W = 10
) (
    input  wire                    clk,
    input  wire                    rst_n,
    input  wire                    in_valid,
    input  wire [144*PIX_W-1:0]    win_12x12,
    input  wire [143:0]            win_valid_12x12,
    input  wire [2:0]              dir,
    input  wire [5:0]              pri_strength,
    input  wire [4:0]              sec_strength,
    input  wire [3:0]              damping,
    input  wire                    cdef_bypass,

    output wire                    out_valid,
    output wire [64*PIX_W-1:0]     out_blk_8x8
);
    localparam COEFF_SHIFT = (PIX_W > 8) ? (PIX_W - 8) : 0;

    // Pipeline valid delay matching 5-stage av1_cdef_pixel_pe
    reg [4:0] v_pipe;
    always @(posedge clk) begin
        if (!rst_n) v_pipe <= 5'd0;
        else        v_pipe <= {v_pipe[3:0], in_valid};
    end
    assign out_valid = v_pipe[4];

    // Precompute AV1 constrain shift = max(0, damping - floor(log2(strength)))
    function [2:0] msb6;
        input [5:0] v;
        begin
            if      (v[5]) msb6 = 3'd5;
            else if (v[4]) msb6 = 3'd4;
            else if (v[3]) msb6 = 3'd3;
            else if (v[2]) msb6 = 3'd2;
            else if (v[1]) msb6 = 3'd1;
            else           msb6 = 3'd0;
        end
    endfunction

    wire [2:0] pri_msb   = msb6(pri_strength);
    wire [2:0] sec_msb   = msb6({1'b0, sec_strength});
    wire [3:0] pri_shift = (damping > {1'b0, pri_msb}) ? (damping - {1'b0, pri_msb}) : 4'd0;
    wire [3:0] sec_shift = (damping > {1'b0, sec_msb}) ? (damping - {1'b0, sec_msb}) : 4'd0;
    // Exact AV1 Section 7.15.3 tap selector: (priStr >> coeffShift) & 1
    // (bit 2 for 10-bit video, bit 0 for 8-bit video).
    wire       pri_odd   = pri_strength[COEFF_SHIFT];

    wire [2:0] dir_s1 = dir + 3'd2; // (dir + 2) & 7
    wire [2:0] dir_s2 = dir + 3'd6; // (dir + 6) & 7

    // Exact AV1 Cdef_Directions[8][2][2]:
    //   dir 0: (-1,+1), (-2,+2)
    //   dir 1: ( 0,+1), (-1,+2)
    //   dir 2: ( 0,+1), ( 0,+2)
    //   dir 3: ( 0,+1), (+1,+2)
    //   dir 4: (+1,+1), (+2,+2)
    //   dir 5: (+1, 0), (+2,+1)
    //   dir 6: (+1, 0), (+2, 0)
    //   dir 7: (+1, 0), (+2,-1)
    genvar r, c;
    generate
        for (r = 0; r < 8; r = r + 1) begin : gen_pe_r
            for (c = 0; c < 8; c = c + 1) begin : gen_pe_c
                localparam CR = r + 2;
                localparam CC = c + 2;

                // Local 5x5 neighborhood pixel wires
                wire [PIX_W-1:0] p_c    = win_12x12[(CR*12     + CC    )*PIX_W +: PIX_W];
                wire [PIX_W-1:0] p_m1p1 = win_12x12[((CR-1)*12 + (CC+1))*PIX_W +: PIX_W];
                wire [PIX_W-1:0] p_p1m1 = win_12x12[((CR+1)*12 + (CC-1))*PIX_W +: PIX_W];
                wire [PIX_W-1:0] p_m2p2 = win_12x12[((CR-2)*12 + (CC+2))*PIX_W +: PIX_W];
                wire [PIX_W-1:0] p_p2m2 = win_12x12[((CR+2)*12 + (CC-2))*PIX_W +: PIX_W];
                wire [PIX_W-1:0] p_0p1  = win_12x12[(CR*12     + (CC+1))*PIX_W +: PIX_W];
                wire [PIX_W-1:0] p_0m1  = win_12x12[(CR*12     + (CC-1))*PIX_W +: PIX_W];
                wire [PIX_W-1:0] p_m1p2 = win_12x12[((CR-1)*12 + (CC+2))*PIX_W +: PIX_W];
                wire [PIX_W-1:0] p_p1m2 = win_12x12[((CR+1)*12 + (CC-2))*PIX_W +: PIX_W];
                wire [PIX_W-1:0] p_0p2  = win_12x12[(CR*12     + (CC+2))*PIX_W +: PIX_W];
                wire [PIX_W-1:0] p_0m2  = win_12x12[(CR*12     + (CC-2))*PIX_W +: PIX_W];
                wire [PIX_W-1:0] p_p1p2 = win_12x12[((CR+1)*12 + (CC+2))*PIX_W +: PIX_W];
                wire [PIX_W-1:0] p_m1m2 = win_12x12[((CR-1)*12 + (CC-2))*PIX_W +: PIX_W];
                wire [PIX_W-1:0] p_p1p1 = win_12x12[((CR+1)*12 + (CC+1))*PIX_W +: PIX_W];
                wire [PIX_W-1:0] p_m1m1 = win_12x12[((CR-1)*12 + (CC-1))*PIX_W +: PIX_W];
                wire [PIX_W-1:0] p_p2p2 = win_12x12[((CR+2)*12 + (CC+2))*PIX_W +: PIX_W];
                wire [PIX_W-1:0] p_m2m2 = win_12x12[((CR-2)*12 + (CC-2))*PIX_W +: PIX_W];
                wire [PIX_W-1:0] p_p10  = win_12x12[((CR+1)*12 + CC    )*PIX_W +: PIX_W];
                wire [PIX_W-1:0] p_m10  = win_12x12[((CR-1)*12 + CC    )*PIX_W +: PIX_W];
                wire [PIX_W-1:0] p_p2p1 = win_12x12[((CR+2)*12 + (CC+1))*PIX_W +: PIX_W];
                wire [PIX_W-1:0] p_m2m1 = win_12x12[((CR-2)*12 + (CC-1))*PIX_W +: PIX_W];
                wire [PIX_W-1:0] p_p20  = win_12x12[((CR+2)*12 + CC    )*PIX_W +: PIX_W];
                wire [PIX_W-1:0] p_m20  = win_12x12[((CR-2)*12 + CC    )*PIX_W +: PIX_W];
                wire [PIX_W-1:0] p_p2m1 = win_12x12[((CR+2)*12 + (CC-1))*PIX_W +: PIX_W];
                wire [PIX_W-1:0] p_m2p1 = win_12x12[((CR-2)*12 + (CC+1))*PIX_W +: PIX_W];

                // Matching 5x5 neighborhood availability wires
                wire v_m1p1 = win_valid_12x12[(CR-1)*12 + (CC+1)];
                wire v_p1m1 = win_valid_12x12[(CR+1)*12 + (CC-1)];
                wire v_m2p2 = win_valid_12x12[(CR-2)*12 + (CC+2)];
                wire v_p2m2 = win_valid_12x12[(CR+2)*12 + (CC-2)];
                wire v_0p1  = win_valid_12x12[CR*12     + (CC+1)];
                wire v_0m1  = win_valid_12x12[CR*12     + (CC-1)];
                wire v_m1p2 = win_valid_12x12[(CR-1)*12 + (CC+2)];
                wire v_p1m2 = win_valid_12x12[(CR+1)*12 + (CC-2)];
                wire v_0p2  = win_valid_12x12[CR*12     + (CC+2)];
                wire v_0m2  = win_valid_12x12[CR*12     + (CC-2)];
                wire v_p1p2 = win_valid_12x12[(CR+1)*12 + (CC+2)];
                wire v_m1m2 = win_valid_12x12[(CR-1)*12 + (CC-2)];
                wire v_p1p1 = win_valid_12x12[(CR+1)*12 + (CC+1)];
                wire v_m1m1 = win_valid_12x12[(CR-1)*12 + (CC-1)];
                wire v_p2p2 = win_valid_12x12[(CR+2)*12 + (CC+2)];
                wire v_m2m2 = win_valid_12x12[(CR-2)*12 + (CC-2)];
                wire v_p10  = win_valid_12x12[(CR+1)*12 + CC    ];
                wire v_m10  = win_valid_12x12[(CR-1)*12 + CC    ];
                wire v_p2p1 = win_valid_12x12[(CR+2)*12 + (CC+1)];
                wire v_m2m1 = win_valid_12x12[(CR-2)*12 + (CC-1)];
                wire v_p20  = win_valid_12x12[(CR+2)*12 + CC    ];
                wire v_m20  = win_valid_12x12[(CR-2)*12 + CC    ];
                wire v_p2m1 = win_valid_12x12[(CR+2)*12 + (CC-1)];
                wire v_m2p1 = win_valid_12x12[(CR-2)*12 + (CC+1)];

                // Select +k0, -k0, +k1, -k1 pixels and validity for pri & sec dirs
                reg [PIX_W-1:0] p0p, p0n, p1p, p1n;
                reg [PIX_W-1:0] s10p, s10n, s11p, s11n;
                reg [PIX_W-1:0] s20p, s20n, s21p, s21n;
                reg             vp0p, vp0n, vp1p, vp1n;
                reg             vs10p, vs10n, vs11p, vs11n;
                reg             vs20p, vs20n, vs21p, vs21n;

                always @(*) begin
                    case (dir)
                        3'd0:    begin p0p = p_m1p1; p0n = p_p1m1; p1p = p_m2p2; p1n = p_p2m2;
                                       vp0p = v_m1p1; vp0n = v_p1m1; vp1p = v_m2p2; vp1n = v_p2m2; end
                        3'd1:    begin p0p = p_0p1;  p0n = p_0m1;  p1p = p_m1p2; p1n = p_p1m2;
                                       vp0p = v_0p1;  vp0n = v_0m1;  vp1p = v_m1p2; vp1n = v_p1m2; end
                        3'd2:    begin p0p = p_0p1;  p0n = p_0m1;  p1p = p_0p2;  p1n = p_0m2;
                                       vp0p = v_0p1;  vp0n = v_0m1;  vp1p = v_0p2;  vp1n = v_0m2;  end
                        3'd3:    begin p0p = p_0p1;  p0n = p_0m1;  p1p = p_p1p2; p1n = p_m1m2;
                                       vp0p = v_0p1;  vp0n = v_0m1;  vp1p = v_p1p2; vp1n = v_m1m2; end
                        3'd4:    begin p0p = p_p1p1; p0n = p_m1m1; p1p = p_p2p2; p1n = p_m2m2;
                                       vp0p = v_p1p1; vp0n = v_m1m1; vp1p = v_p2p2; vp1n = v_m2m2; end
                        3'd5:    begin p0p = p_p10;  p0n = p_m10;  p1p = p_p2p1; p1n = p_m2m1;
                                       vp0p = v_p10;  vp0n = v_m10;  vp1p = v_p2p1; vp1n = v_m2m1; end
                        3'd6:    begin p0p = p_p10;  p0n = p_m10;  p1p = p_p20;  p1n = p_m20;
                                       vp0p = v_p10;  vp0n = v_m10;  vp1p = v_p20;  vp1n = v_m20;  end
                        default: begin p0p = p_p10;  p0n = p_m10;  p1p = p_p2m1; p1n = p_m2p1;
                                       vp0p = v_p10;  vp0n = v_m10;  vp1p = v_p2m1; vp1n = v_m2p1; end
                    endcase

                    case (dir_s1)
                        3'd0:    begin s10p = p_m1p1; s10n = p_p1m1; s11p = p_m2p2; s11n = p_p2m2;
                                       vs10p = v_m1p1; vs10n = v_p1m1; vs11p = v_m2p2; vs11n = v_p2m2; end
                        3'd1:    begin s10p = p_0p1;  s10n = p_0m1;  s11p = p_m1p2; s11n = p_p1m2;
                                       vs10p = v_0p1;  vs10n = v_0m1;  vs11p = v_m1p2; vs11n = v_p1m2; end
                        3'd2:    begin s10p = p_0p1;  s10n = p_0m1;  s11p = p_0p2;  s11n = p_0m2;
                                       vs10p = v_0p1;  vs10n = v_0m1;  vs11p = v_0p2;  vs11n = v_0m2;  end
                        3'd3:    begin s10p = p_0p1;  s10n = p_0m1;  s11p = p_p1p2; s11n = p_m1m2;
                                       vs10p = v_0p1;  vs10n = v_0m1;  vs11p = v_p1p2; vs11n = v_m1m2; end
                        3'd4:    begin s10p = p_p1p1; s10n = p_m1m1; s11p = p_p2p2; s11n = p_m2m2;
                                       vs10p = v_p1p1; vs10n = v_m1m1; vs11p = v_p2p2; vs11n = v_m2m2; end
                        3'd5:    begin s10p = p_p10;  s10n = p_m10;  s11p = p_p2p1; s11n = p_m2m1;
                                       vs10p = v_p10;  vs10n = v_m10;  vs11p = v_p2p1; vs11n = v_m2m1; end
                        3'd6:    begin s10p = p_p10;  s10n = p_m10;  s11p = p_p20;  s11n = p_m20;
                                       vs10p = v_p10;  vs10n = v_m10;  vs11p = v_p20;  vs11n = v_m20;  end
                        default: begin s10p = p_p10;  s10n = p_m10;  s11p = p_p2m1; s11n = p_m2p1;
                                       vs10p = v_p10;  vs10n = v_m10;  vs11p = v_p2m1; vs11n = v_m2p1; end
                    endcase

                    case (dir_s2)
                        3'd0:    begin s20p = p_m1p1; s20n = p_p1m1; s21p = p_m2p2; s21n = p_p2m2;
                                       vs20p = v_m1p1; vs20n = v_p1m1; vs21p = v_m2p2; vs21n = v_p2m2; end
                        3'd1:    begin s20p = p_0p1;  s20n = p_0m1;  s21p = p_m1p2; s21n = p_p1m2;
                                       vs20p = v_0p1;  vs20n = v_0m1;  vs21p = v_m1p2; vs21n = v_p1m2; end
                        3'd2:    begin s20p = p_0p1;  s20n = p_0m1;  s21p = p_0p2;  s21n = p_0m2;
                                       vs20p = v_0p1;  vs20n = v_0m1;  vs21p = v_0p2;  vs21n = v_0m2;  end
                        3'd3:    begin s20p = p_0p1;  s20n = p_0m1;  s21p = p_p1p2; s21n = p_m1m2;
                                       vs20p = v_0p1;  vs20n = v_0m1;  vs21p = v_p1p2; vs21n = v_m1m2; end
                        3'd4:    begin s20p = p_p1p1; s20n = p_m1m1; s21p = p_p2p2; s21n = p_m2m2;
                                       vs20p = v_p1p1; vs20n = v_m1m1; vs21p = v_p2p2; vs21n = v_m2m2; end
                        3'd5:    begin s20p = p_p10;  s20n = p_m10;  s21p = p_p2p1; s21n = p_m2m1;
                                       vs20p = v_p10;  vs20n = v_m10;  vs21p = v_p2p1; vs21n = v_m2m1; end
                        3'd6:    begin s20p = p_p10;  s20n = p_m10;  s21p = p_p20;  s21n = p_m20;
                                       vs20p = v_p10;  vs20n = v_m10;  vs21p = v_p20;  vs21n = v_m20;  end
                        default: begin s20p = p_p10;  s20n = p_m10;  s21p = p_p2m1; s21n = p_m2p1;
                                       vs20p = v_p10;  vs20n = v_m10;  vs21p = v_p2m1; vs21n = v_m2p1; end
                    endcase
                end

                wire [12*PIX_W-1:0] nb_flat = {
                    s21n, s21p, s20n, s20p,
                    s11n, s11p, s10n, s10p,
                    p1n,  p1p,  p0n,  p0p
                };
                wire [11:0] nb_val_flat = {
                    vs21n, vs21p, vs20n, vs20p,
                    vs11n, vs11p, vs10n, vs10p,
                    vp1n,  vp1p,  vp0n,  vp0p
                };

                av1_cdef_pixel_pe #(
                    .PIX_W(PIX_W)
                ) u_pe (
                    .clk         (clk),
                    .rst_n       (rst_n),
                    .stage_en    ({v_pipe[3:0], in_valid}),
                    .center_pix  (p_c),
                    .nb_pix_flat (nb_flat),
                    .nb_valid    (nb_val_flat),
                    .pri_str     (pri_strength),
                    .pri_shift   (pri_shift),
                    .pri_odd     (pri_odd),
                    .sec_str     (sec_strength),
                    .sec_shift   (sec_shift),
                    .cdef_bypass (cdef_bypass),
                    .out_pix     (out_blk_8x8[(r*8 + c)*PIX_W +: PIX_W])
                );
            end
        end
    endgenerate
endmodule

// -----------------------------------------------------------------------------
// Stage 3: 16-Wide 7x7 Separable Symmetric Wiener Loop-Restoration Filter
//   - Streams full frame (up to 128x128) at 16 pixels/cycle
//   - Exact AV1 Section 7.17.4 replicate-edge clamping ONLY at frame boundaries
//     (seamless filtering across internal 64x64 superblock borders)
//   - 6-row synchronous line buffers (8 deep x 256 bits) with single-chunk
//     write-through forwarding for W=16 frames
//   - Exact AV1 10-bit rounding: round_bits_h = 3, round_bits_v = 11
// -----------------------------------------------------------------------------
module av1_wiener_7x7 #(
    parameter PIX_W = 10,
    parameter TAP_W = 10,
    parameter LANES = 16
) (
    input  wire                        clk,
    input  wire                        rst_n,
    input  wire                        start,
    input  wire [2:0]                  cg_max,    // (frame_w / 16) - 1 (0..7)
    input  wire [6:0]                  row_max,   // frame_h - 1 (7..127)
    input  wire                        wiener_bypass,
    input  wire signed [TAP_W-1:0]     h0,
    input  wire signed [TAP_W-1:0]     h1,
    input  wire signed [TAP_W-1:0]     h2,
    input  wire signed [TAP_W-1:0]     v0,
    input  wire signed [TAP_W-1:0]     v1,
    input  wire signed [TAP_W-1:0]     v2,

    // Read interface to Intermediate Frame BRAM (16 pixels/cycle, 1-cycle latency)
    output reg  [9:0]                  rd_addr,   // {row[6:0], col_grp[2:0]}
    input  wire [LANES*PIX_W-1:0]      rd_data,

    // Write interface to Output Frame BRAM (16 pixels/cycle)
    output reg                         wr_en,
    output reg  [9:0]                  wr_addr,   // {row[6:0], col_grp[2:0]}
    output reg  [LANES*PIX_W-1:0]      wr_data,

    output reg                         done
);
    localparam INTER_W = 16;

    // Symmetric center taps: t3 = 128 - 2*(t0 + t1 + t2) (13-bit signed)
    wire signed [12:0] h0_s = {{(13-TAP_W){h0[TAP_W-1]}}, h0};
    wire signed [12:0] h1_s = {{(13-TAP_W){h1[TAP_W-1]}}, h1};
    wire signed [12:0] h2_s = {{(13-TAP_W){h2[TAP_W-1]}}, h2};
    wire signed [12:0] h3_s = 13'sd128 - ((h0_s + h1_s + h2_s) <<< 1);

    wire signed [12:0] v0_s = {{(13-TAP_W){v0[TAP_W-1]}}, v0};
    wire signed [12:0] v1_s = {{(13-TAP_W){v1[TAP_W-1]}}, v1};
    wire signed [12:0] v2_s = {{(13-TAP_W){v2[TAP_W-1]}}, v2};
    wire signed [12:0] v3_s = 13'sd128 - ((v0_s + v1_s + v2_s) <<< 1);

    // -------------------------------------------------------------------------
    // Stream Controller FSM
    // -------------------------------------------------------------------------
    localparam ST_IDLE      = 3'd0;
    localparam ST_BYP       = 3'd1;
    localparam ST_FETCH     = 3'd2;
    localparam ST_WAIT_LAST = 3'd3;
    localparam ST_TAIL      = 3'd4;
    localparam ST_FLUSH     = 3'd5;
    localparam ST_DRAIN     = 3'd6;

    reg [2:0]  state;
    reg [6:0]  f_row;
    reg [2:0]  f_cg;
    reg [1:0]  flush_r;   // 0..2 (rows row_max+1 .. row_max+3)
    reg [2:0]  flush_cg;  // 0..cg_max
    reg [2:0]  drain_cnt;

    wire       at_last_chunk = (f_row == row_max) && (f_cg == cg_max);
    wire [6:0] f_row_next    = (f_cg == cg_max) ? (f_row + 7'd1) : f_row;
    wire [2:0] f_cg_next     = (f_cg == cg_max) ? 3'd0 : (f_cg + 3'd1);

    // 2-stage BRAM read tracking (1 cycle for rd_addr reg, 1 cycle for BRAM rd_data)
    reg        rd_issued;
    reg [6:0]  rd_row_q;
    reg [2:0]  rd_cg_q;
    reg        bram_valid;
    reg [6:0]  bram_row;
    reg [2:0]  bram_cg;

    // Bypass 2-stage BRAM alignment
    reg        byp_d1_valid, byp_d2_valid;
    reg [9:0]  byp_d1_addr,  byp_d2_addr;

    // Horizontal lookahead sliding window
    reg                     cur_valid;
    reg [6:0]               cur_row;
    reg [2:0]               cur_cg;
    reg [LANES*PIX_W-1:0]   cur_chunk;
    reg [3*PIX_W-1:0]       prev_tail; // cols 13, 14, 15 of previous chunk

    wire [PIX_W-1:0]        h_win [0:LANES+5]; // 22 pixels: 3 left + 16 center + 3 right

    // Unpack cur_chunk, prev_tail, and next_head (rd_data[0..2])
    wire [PIX_W-1:0] cur_p  [0:LANES-1];
    wire [PIX_W-1:0] tail_p [0:2];
    wire [PIX_W-1:0] head_p [0:2];

    genvar gl;
    generate
        for (gl = 0; gl < LANES; gl = gl + 1) begin : gen_cur_p
            assign cur_p[gl] = cur_chunk[gl*PIX_W +: PIX_W];
        end
        for (gl = 0; gl < 3; gl = gl + 1) begin : gen_halo_p
            assign tail_p[gl] = prev_tail[gl*PIX_W +: PIX_W];
            assign head_p[gl] = rd_data[gl*PIX_W +: PIX_W];
        end
        // Assemble 22-pixel window with exact frame-edge replicate clamping
        for (gl = 0; gl < 3; gl = gl + 1) begin : gen_win_l
            assign h_win[gl] = (cur_cg == 3'd0) ? cur_p[0] : tail_p[gl];
        end
        for (gl = 0; gl < LANES; gl = gl + 1) begin : gen_win_c
            assign h_win[gl + 3] = cur_p[gl];
        end
        for (gl = 0; gl < 3; gl = gl + 1) begin : gen_win_r
            assign h_win[LANES + 3 + gl] = (cur_cg == cg_max) ? cur_p[LANES-1] : head_p[gl];
        end
    endgenerate

    // Fire H-filter when cur_valid and either next chunk arrived or we are on final tail chunk
    wire fire_h_real  = cur_valid && (bram_valid || (state == ST_TAIL));
    wire fire_h_flush = (state == ST_FLUSH);

    // -------------------------------------------------------------------------
    // Horizontal 7-Tap Filter Pipeline (3 stages: H1 mul, H2 add1, H3 add2+round)
    // -------------------------------------------------------------------------
    reg                     h1_valid, h2_valid, h3_valid;
    reg                     h1_flush, h2_flush, h3_flush;
    reg [7:0]               h1_row,   h2_row,   h3_row;
    reg [2:0]               h1_cg,    h2_cg,    h3_cg;

    reg signed [23:0] h_mul [0:LANES-1][0:6];
    reg signed [24:0] h_s0  [0:LANES-1];
    reg signed [24:0] h_s1  [0:LANES-1];
    reg signed [24:0] h_s2  [0:LANES-1];
    reg signed [24:0] h_s3  [0:LANES-1];
    reg signed [INTER_W-1:0] h_out [0:LANES-1];

    integer li;
    reg signed [25:0] h_acc_tmp;
    reg signed [25:0] h_shr_tmp;

    always @(posedge clk) begin
        if (!rst_n) begin
            h1_valid <= 1'b0; h2_valid <= 1'b0; h3_valid <= 1'b0;
            h1_flush <= 1'b0; h2_flush <= 1'b0; h3_flush <= 1'b0;
            h1_row   <= 8'd0; h2_row   <= 8'd0; h3_row   <= 8'd0;
            h1_cg    <= 3'd0; h2_cg    <= 3'd0; h3_cg    <= 3'd0;
        end else begin
            // Stage H1 control
            h1_valid <= fire_h_real || fire_h_flush;
            h1_flush <= fire_h_flush;
            h1_row   <= fire_h_flush ? ({1'b0, row_max} + 8'd1 + {6'd0, flush_r}) : {1'b0, cur_row};
            h1_cg    <= fire_h_flush ? flush_cg : cur_cg;

            // Stage H2 & H3 control
            h2_valid <= h1_valid; h2_flush <= h1_flush; h2_row <= h1_row; h2_cg <= h1_cg;
            h3_valid <= h2_valid; h3_flush <= h2_flush; h3_row <= h2_row; h3_cg <= h2_cg;
        end

        // Stage H1: 16 x 7 = 112 multipliers
        if (fire_h_real) begin
            for (li = 0; li < LANES; li = li + 1) begin
                h_mul[li][0] <= h0_s * $signed({1'b0, h_win[li + 0]});
                h_mul[li][1] <= h1_s * $signed({1'b0, h_win[li + 1]});
                h_mul[li][2] <= h2_s * $signed({1'b0, h_win[li + 2]});
                h_mul[li][3] <= h3_s * $signed({1'b0, h_win[li + 3]});
                h_mul[li][4] <= h2_s * $signed({1'b0, h_win[li + 4]});
                h_mul[li][5] <= h1_s * $signed({1'b0, h_win[li + 5]});
                h_mul[li][6] <= h0_s * $signed({1'b0, h_win[li + 6]});
            end
        end

        // Stage H2: Pairwise sums
        if (h1_valid && !h1_flush) begin
            for (li = 0; li < LANES; li = li + 1) begin
                h_s0[li] <= {h_mul[li][0][23], h_mul[li][0]} + {h_mul[li][6][23], h_mul[li][6]};
                h_s1[li] <= {h_mul[li][1][23], h_mul[li][1]} + {h_mul[li][5][23], h_mul[li][5]};
                h_s2[li] <= {h_mul[li][2][23], h_mul[li][2]} + {h_mul[li][4][23], h_mul[li][4]};
                h_s3[li] <= {h_mul[li][3][23], h_mul[li][3]};
            end
        end

        // Stage H3: Final sum + AV1 round_bits_h = 3 + 16-bit signed saturation
        if (h2_valid && !h2_flush) begin
            for (li = 0; li < LANES; li = li + 1) begin
                h_acc_tmp = ({h_s0[li][24], h_s0[li]} + {h_s1[li][24], h_s1[li]})
                          + ({h_s2[li][24], h_s2[li]} + {h_s3[li][24], h_s3[li]});
                h_shr_tmp = (h_acc_tmp + 26'sd4) >>> 3;
                if (h_shr_tmp > 26'sd32767)
                    h_out[li] <= 16'sd32767;
                else if (h_shr_tmp < -26'sd32768)
                    h_out[li] <= -16'sd32768;
                else
                    h_out[li] <= h_shr_tmp[INTER_W-1:0];
            end
        end
    end

    // Pack h_out into 256-bit row vector
    wire [LANES*INTER_W-1:0] h_out_flat;
    generate
        for (gl = 0; gl < LANES; gl = gl + 1) begin : gen_hout_pack
            assign h_out_flat[gl*INTER_W +: INTER_W] = h_out[gl];
        end
    endgenerate

    // -------------------------------------------------------------------------
    // 6-Row Synchronous Line Buffers (each 8 deep x 256 bits)
    // Read on h2_cg, written on h3_cg. Includes 1-cycle write-through bypass
    // for same-address read/write (active when frame_w == 16, i.e., cg_max == 0).
    // -------------------------------------------------------------------------
    wire [LANES*INTER_W-1:0] lb_rdata [0:5];
    wire [LANES*INTER_W-1:0] lb_eff   [0:5];
    wire [LANES*INTER_W-1:0] lb_wdata [0:5];
    reg  [LANES*INTER_W-1:0] lb_fwd   [0:5];
    reg                      lb_fwd_sel;

    wire [LANES*INTER_W-1:0] cur_row_vec = h3_flush ? lb_eff[0] : h_out_flat;
    wire                     is_row0     = (h3_row == 8'd0);

    assign lb_wdata[0] = cur_row_vec;
    assign lb_wdata[1] = is_row0 ? cur_row_vec : lb_eff[0];
    assign lb_wdata[2] = is_row0 ? cur_row_vec : lb_eff[1];
    assign lb_wdata[3] = is_row0 ? cur_row_vec : lb_eff[2];
    assign lb_wdata[4] = is_row0 ? cur_row_vec : lb_eff[3];
    assign lb_wdata[5] = is_row0 ? cur_row_vec : lb_eff[4];

    integer fb;
    always @(posedge clk) begin
        if (!rst_n) begin
            lb_fwd_sel <= 1'b0;
        end else begin
            lb_fwd_sel <= h3_valid && (h3_cg == h2_cg);
            if (h3_valid && (h3_cg == h2_cg)) begin
                for (fb = 0; fb < 6; fb = fb + 1) begin
                    lb_fwd[fb] <= lb_wdata[fb];
                end
            end
        end
    end

    genvar gb;
    generate
        for (gb = 0; gb < 6; gb = gb + 1) begin : gen_lb
            av1_sdp_ram #(
                .WIDTH  (LANES*INTER_W),
                .DEPTH  (8),
                .ADDR_W (3)
            ) u_lb (
                .clk     (clk),
                .wr_en   (h3_valid),
                .wr_addr (h3_cg),
                .wr_data (lb_wdata[gb]),
                .rd_addr (h2_cg),
                .rd_data (lb_rdata[gb])
            );
            assign lb_eff[gb] = lb_fwd_sel ? lb_fwd[gb] : lb_rdata[gb];
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Vertical 7-Tap Filter Pipeline (3 stages: V1 mul, V2 add1, V3 add2+round)
    // Active for h3_row = 3..(row_max+3) -> y_out = h3_row - 3 (0..row_max)
    // -------------------------------------------------------------------------
    wire signed [INTER_W-1:0] vr_m3 [0:LANES-1];
    wire signed [INTER_W-1:0] vr_m2 [0:LANES-1];
    wire signed [INTER_W-1:0] vr_m1 [0:LANES-1];
    wire signed [INTER_W-1:0] vr_0  [0:LANES-1];
    wire signed [INTER_W-1:0] vr_p1 [0:LANES-1];
    wire signed [INTER_W-1:0] vr_p2 [0:LANES-1];
    wire signed [INTER_W-1:0] vr_p3 [0:LANES-1];

    generate
        for (gl = 0; gl < LANES; gl = gl + 1) begin : gen_v_unp
            assign vr_m3[gl] = lb_eff[5][gl*INTER_W +: INTER_W];
            assign vr_m2[gl] = lb_eff[4][gl*INTER_W +: INTER_W];
            assign vr_m1[gl] = lb_eff[3][gl*INTER_W +: INTER_W];
            assign vr_0[gl]  = lb_eff[2][gl*INTER_W +: INTER_W];
            assign vr_p1[gl] = lb_eff[1][gl*INTER_W +: INTER_W];
            assign vr_p2[gl] = lb_eff[0][gl*INTER_W +: INTER_W];
            assign vr_p3[gl] = cur_row_vec[gl*INTER_W +: INTER_W];
        end
    endgenerate

    wire       v_in_valid    = h3_valid && (h3_row >= 8'd3);
    wire [7:0] v_in_row_full = h3_row - 8'd3;
    wire [6:0] v_in_row      = v_in_row_full[6:0];

    reg        v1_valid, v2_valid, v3_valid;
    reg [6:0]  v1_row,   v2_row,   v3_row;
    reg [2:0]  v1_cg,    v2_cg,    v3_cg;

    reg signed [28:0] v_mul [0:LANES-1][0:6];
    reg signed [29:0] v_s0  [0:LANES-1];
    reg signed [29:0] v_s1  [0:LANES-1];
    reg signed [29:0] v_s2  [0:LANES-1];
    reg signed [29:0] v_s3  [0:LANES-1];
    reg [LANES*PIX_W-1:0] v_out_flat;

    reg signed [31:0] v_acc_tmp;
    reg signed [31:0] v_shr_tmp;

    always @(posedge clk) begin
        if (!rst_n) begin
            v1_valid <= 1'b0; v2_valid <= 1'b0; v3_valid <= 1'b0;
            v1_row   <= 7'd0; v2_row   <= 7'd0; v3_row   <= 7'd0;
            v1_cg    <= 3'd0; v2_cg    <= 3'd0; v3_cg    <= 3'd0;
        end else begin
            v1_valid <= v_in_valid; v1_row <= v_in_row; v1_cg <= h3_cg;
            v2_valid <= v1_valid;   v2_row <= v1_row;   v2_cg <= v1_cg;
            v3_valid <= v2_valid;   v3_row <= v2_row;   v3_cg <= v2_cg;
        end

        // Stage V1: 16 x 7 = 112 multipliers
        if (v_in_valid) begin
            for (li = 0; li < LANES; li = li + 1) begin
                v_mul[li][0] <= v0_s * vr_m3[li];
                v_mul[li][1] <= v1_s * vr_m2[li];
                v_mul[li][2] <= v2_s * vr_m1[li];
                v_mul[li][3] <= v3_s * vr_0[li];
                v_mul[li][4] <= v2_s * vr_p1[li];
                v_mul[li][5] <= v1_s * vr_p2[li];
                v_mul[li][6] <= v0_s * vr_p3[li];
            end
        end

        // Stage V2: Pairwise sums
        if (v1_valid) begin
            for (li = 0; li < LANES; li = li + 1) begin
                v_s0[li] <= {v_mul[li][0][28], v_mul[li][0]} + {v_mul[li][6][28], v_mul[li][6]};
                v_s1[li] <= {v_mul[li][1][28], v_mul[li][1]} + {v_mul[li][5][28], v_mul[li][5]};
                v_s2[li] <= {v_mul[li][2][28], v_mul[li][2]} + {v_mul[li][4][28], v_mul[li][4]};
                v_s3[li] <= {v_mul[li][3][28], v_mul[li][3]};
            end
        end

        // Stage V3: Final sum + AV1 round_bits_v = 11 + 10-bit clamp [0..1023]
        if (v2_valid) begin
            for (li = 0; li < LANES; li = li + 1) begin
                v_acc_tmp = ({{2{v_s0[li][29]}}, v_s0[li]} + {{2{v_s1[li][29]}}, v_s1[li]})
                          + ({{2{v_s2[li][29]}}, v_s2[li]} + {{2{v_s3[li][29]}}, v_s3[li]});
                v_shr_tmp = (v_acc_tmp + 32'sd1024) >>> 11;
                if (v_shr_tmp < 32'sd0)
                    v_out_flat[li*PIX_W +: PIX_W] <= {PIX_W{1'b0}};
                else if (v_shr_tmp > 32'sd1023)
                    v_out_flat[li*PIX_W +: PIX_W] <= {PIX_W{1'b1}};
                else
                    v_out_flat[li*PIX_W +: PIX_W] <= v_shr_tmp[PIX_W-1:0];
            end
        end
    end

    // -------------------------------------------------------------------------
    // Main Stage 3 FSM & Output Frame BRAM Write Mux
    // -------------------------------------------------------------------------
    always @(posedge clk) begin
        if (!rst_n) begin
            state        <= ST_IDLE;
            f_row        <= 7'd0;
            f_cg         <= 3'd0;
            flush_r      <= 2'd0;
            flush_cg     <= 3'd0;
            drain_cnt    <= 3'd0;
            rd_addr      <= 10'd0;
            rd_issued    <= 1'b0;
            rd_row_q     <= 7'd0;
            rd_cg_q      <= 3'd0;
            bram_valid   <= 1'b0;
            bram_row     <= 7'd0;
            bram_cg      <= 3'd0;
            byp_d1_valid <= 1'b0;
            byp_d1_addr  <= 10'd0;
            byp_d2_valid <= 1'b0;
            byp_d2_addr  <= 10'd0;
            cur_valid    <= 1'b0;
            cur_row      <= 7'd0;
            cur_cg       <= 3'd0;
            cur_chunk    <= {(LANES*PIX_W){1'b0}};
            prev_tail    <= {(3*PIX_W){1'b0}};
            wr_en        <= 1'b0;
            wr_addr      <= 10'd0;
            wr_data      <= {(LANES*PIX_W){1'b0}};
            done         <= 1'b0;
        end else begin
            done         <= 1'b0;
            rd_issued    <= 1'b0;
            bram_valid   <= rd_issued;
            bram_row     <= rd_row_q;
            bram_cg      <= rd_cg_q;

            byp_d1_valid <= 1'b0;
            byp_d2_valid <= byp_d1_valid;
            byp_d2_addr  <= byp_d1_addr;

            // Default output write from vertical filter pipeline
            wr_en   <= v3_valid;
            wr_addr <= {v3_row, v3_cg};
            wr_data <= v_out_flat;

            // Shift lookahead chunk whenever BRAM returns data
            if (bram_valid) begin
                cur_valid <= 1'b1;
                cur_row   <= bram_row;
                cur_cg    <= bram_cg;
                cur_chunk <= rd_data;
                if (cur_valid) begin
                    prev_tail <= cur_chunk[LANES*PIX_W-1 -: 3*PIX_W];
                end
            end else if (state == ST_TAIL) begin
                cur_valid <= 1'b0;
            end

            case (state)
                ST_IDLE: begin
                    cur_valid <= 1'b0;
                    if (start) begin
                        f_row   <= 7'd0;
                        f_cg    <= 3'd0;
                        rd_addr <= 10'd0;
                        if (wiener_bypass) begin
                            byp_d1_valid <= 1'b1;
                            byp_d1_addr  <= 10'd0;
                            state        <= ST_BYP;
                        end else begin
                            rd_issued <= 1'b1;
                            rd_row_q  <= 7'd0;
                            rd_cg_q   <= 3'd0;
                            state     <= ST_FETCH;
                        end
                    end
                end

                ST_BYP: begin
                    wr_en   <= byp_d2_valid;
                    wr_addr <= byp_d2_addr;
                    wr_data <= rd_data;
                    if (!at_last_chunk) begin
                        f_row        <= f_row_next;
                        f_cg         <= f_cg_next;
                        rd_addr      <= {f_row_next, f_cg_next};
                        byp_d1_valid <= 1'b1;
                        byp_d1_addr  <= {f_row_next, f_cg_next};
                    end else if (!byp_d1_valid && !byp_d2_valid && !wr_en) begin
                        done  <= 1'b1;
                        state <= ST_IDLE;
                    end
                end

                ST_FETCH: begin
                    if (!at_last_chunk) begin
                        f_row     <= f_row_next;
                        f_cg      <= f_cg_next;
                        rd_addr   <= {f_row_next, f_cg_next};
                        rd_issued <= 1'b1;
                        rd_row_q  <= f_row_next;
                        rd_cg_q   <= f_cg_next;
                    end else begin
                        // Final chunk read was issued last cycle; wait for its data
                        state <= ST_WAIT_LAST;
                    end
                end

                ST_WAIT_LAST: begin
                    // bram_valid == 1 for (row_max, cg_max) on this cycle
                    state <= ST_TAIL;
                end

                ST_TAIL: begin
                    // Fire the final real chunk (row_max, cg_max), then flush 3 bottom rows
                    flush_r  <= 2'd0;
                    flush_cg <= 3'd0;
                    state    <= ST_FLUSH;
                end

                ST_FLUSH: begin
                    if (flush_r == 2'd2 && flush_cg == cg_max) begin
                        drain_cnt <= 3'd0;
                        state     <= ST_DRAIN;
                    end else if (flush_cg == cg_max) begin
                        flush_cg <= 3'd0;
                        flush_r  <= flush_r + 2'd1;
                    end else begin
                        flush_cg <= flush_cg + 3'd1;
                    end
                end

                ST_DRAIN: begin
                    // Wait for H1->H2->H3->V1->V2->V3 + wr_en + Output BRAM commit
                    if (drain_cnt == 3'd6) begin
                        done  <= 1'b1;
                        state <= ST_IDLE;
                    end else begin
                        drain_cnt <= drain_cnt + 3'd1;
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end
endmodule

// -----------------------------------------------------------------------------
// Top Module: av1_cdef_wiener
//   Supports full frames up to 128x128 (2x2 grid of 64x64 superblocks).
//   Runtime frame dimensions: width = 16 * frame_w_16 (16..128),
//                             height = 8 * frame_h_8  (8..128).
// -----------------------------------------------------------------------------
module av1_cdef_wiener #(
    parameter PIX_W = 10,
    parameter TAP_W = 10
) (
    input  wire                    clk,
    input  wire                    rst_n,

    // Control & runtime frame dimensions (latched on start)
    input  wire                    start,
    input  wire [3:0]              frame_w_16,   // 1..8  -> width  16..128 px
    input  wire [4:0]              frame_h_8,    // 1..16 -> height  8..128 px
    output wire                    busy,
    output reg                     done,

    // Host input frame write port (8 pixels/cycle, up to 128x128)
    input  wire                    in_wr_en,
    input  wire [10:0]             in_wr_addr,   // {row[6:0], col_oct[3:0]}
    input  wire [8*PIX_W-1:0]      in_wr_data,

    // CDEF configuration:
    //   If cdef_use_sb_tbl==1 on start, each 64x64 superblock uses the
    //   (pri, sec) strength previously written via cdef_sb_wr_en/cdef_sb_wr_addr.
    //   If cdef_use_sb_tbl==0 on start, cdef_pri_strength/cdef_sec_strength
    //   are broadcast to all 4 64x64 superblocks.
    input  wire                    cdef_sb_wr_en,
    input  wire [1:0]              cdef_sb_wr_addr, // {sb_y, sb_x}
    input  wire                    cdef_use_sb_tbl,
    input  wire [5:0]              cdef_pri_strength,
    input  wire [4:0]              cdef_sec_strength,
    input  wire [3:0]              cdef_damping,
    input  wire                    cdef_bypass,

    // Wiener 7x7 symmetric filter taps (latched on start)
    input  wire signed [TAP_W-1:0] wiener_h0,
    input  wire signed [TAP_W-1:0] wiener_h1,
    input  wire signed [TAP_W-1:0] wiener_h2,
    input  wire signed [TAP_W-1:0] wiener_v0,
    input  wire signed [TAP_W-1:0] wiener_v1,
    input  wire signed [TAP_W-1:0] wiener_v2,
    input  wire                    wiener_bypass,

    // Host output restored frame read port (8 pixels/cycle, 1-cycle latency)
    input  wire [10:0]             out_rd_addr,  // {row[6:0], col_oct[3:0]}
    output wire [8*PIX_W-1:0]      out_rd_data,

    // Per-8x8-block detected CDEF direction readout (1-cycle synchronous read)
    input  wire [7:0]              dir_rd_addr,  // {by[3:0], bx[3:0]}
    output reg  [2:0]              dir_rd_dir
);
    // -------------------------------------------------------------------------
    // Latched Configuration Registers & Per-64x64-Superblock CDEF Strength Table
    // -------------------------------------------------------------------------
    reg [3:0]              cfg_w16;        // 1..8
    reg [4:0]              cfg_h8;         // 1..16
    (* mem2reg *) reg [5:0] sb_pri_str [0:3];
    (* mem2reg *) reg [4:0] sb_sec_str [0:3];
    reg [3:0]              cfg_damping;
    reg                    cfg_cdef_byp;
    reg                    cfg_wiener_byp;
    reg signed [TAP_W-1:0] cfg_h0, cfg_h1, cfg_h2;
    reg signed [TAP_W-1:0] cfg_v0, cfg_v1, cfg_v2;

    // Clamped start-time dimensions so invalid 0 or >max never stalls the FSM
    wire [3:0] safe_w16 = (frame_w_16 == 4'd0) ? 4'd1 :
                          (frame_w_16 >  4'd8) ? 4'd8 : frame_w_16;
    wire [4:0] safe_h8  = (frame_h_8  == 5'd0) ? 5'd1 :
                          (frame_h_8  >  5'd16)? 5'd16: frame_h_8;

    wire [4:0] cfg_w8_full  = {cfg_w16, 1'b0};        // 2..16 8x8 blocks
    wire [4:0] bx_max_full  = cfg_w8_full - 5'd1;     // 1..15
    wire [4:0] by_max_full  = cfg_h8      - 5'd1;     // 0..15
    wire [3:0] blk_x_max    = bx_max_full[3:0];
    wire [3:0] blk_y_max    = by_max_full[3:0];

    wire [3:0] cg_max_full  = cfg_w16 - 4'd1;         // 0..7
    wire [2:0] wiener_cg_max  = cg_max_full[2:0];
    wire [7:0] row_max_full = {cfg_h8, 3'b000} - 8'd1;// 7..127
    wire [6:0] wiener_row_max = row_max_full[6:0];

    wire signed [8:0] frame_w_s = $signed({1'b0, cfg_w16, 4'b0000}); // 16..128
    wire signed [8:0] frame_h_s = $signed({1'b0, cfg_h8,  3'b000});  // 8..128

    // -------------------------------------------------------------------------
    // Top-Level Controller FSM
    // -------------------------------------------------------------------------
    localparam TOP_IDLE      = 3'd0;
    localparam TOP_LOAD_WIN  = 3'd1;
    localparam TOP_FIND_DIR  = 3'd2;
    localparam TOP_FILTER    = 3'd3;
    localparam TOP_WB_BLK    = 3'd4;
    localparam TOP_WIENER    = 3'd5;

    reg [2:0] top_state;
    reg [3:0] blk_y, blk_x;
    reg [3:0] win_step;      // 0..12 (12 reads + 1 cycle latency)
    reg [2:0] wb_row;        // 0..7

    assign busy = (top_state != TOP_IDLE);

    // Select CDEF strengths for the current 64x64 superblock ({blk_y[3], blk_x[3]})
    wire [1:0] cur_sb_idx  = {blk_y[3], blk_x[3]};
    wire [5:0] cur_pri_str = sb_pri_str[cur_sb_idx];
    wire [4:0] cur_sec_str = sb_sec_str[cur_sb_idx];

    // -------------------------------------------------------------------------
    // 16-Bank Column-Interleaved Input Frame BRAM (16 x 1024 x 10-bit)
    // Bank = col[3:0], Addr = {row[6:0], col[6:4]}
    // -------------------------------------------------------------------------
    wire [PIX_W-1:0] in_bank_rdata [0:15];
    reg  [9:0]       in_bank_raddr [0:15];

    // Exact global Y coordinate & frame-boundary availability for 12x12 fetch
    wire signed [8:0] fetch_gy      = $signed({2'b00, blk_y, 3'b000})
                                    + $signed({5'd0, win_step}) - 9'sd2;
    wire              fetch_y_valid = (fetch_gy >= 9'sd0) && (fetch_gy < frame_h_s);
    wire [6:0]        fetch_cy      = fetch_y_valid ? fetch_gy[6:0] : 7'd0;

    integer b;
    reg [2:0] base_cg;
    reg [2:0] bank_cg;
    always @(*) begin
        base_cg = blk_x[3:1];
        for (b = 0; b < 16; b = b + 1) begin
            if (!blk_x[0]) begin
                bank_cg = (b >= 14) ? (base_cg - 3'd1) : base_cg;
            end else begin
                bank_cg = (b <= 1)  ? (base_cg + 3'd1) : base_cg;
            end
            in_bank_raddr[b] = {fetch_cy, bank_cg};
        end
    end

    genvar gb;
    generate
        for (gb = 0; gb < 16; gb = gb + 1) begin : gen_in_bram
            localparam H_IDX = gb & 7;
            wire bank_we = in_wr_en && ((gb < 8) ? !in_wr_addr[0] : in_wr_addr[0]);
            av1_sdp_ram #(
                .WIDTH  (PIX_W),
                .DEPTH  (1024),
                .ADDR_W (10)
            ) u_in_ram (
                .clk     (clk),
                .wr_en   (bank_we),
                .wr_addr ({in_wr_addr[10:4], in_wr_addr[3:1]}),
                .wr_data (in_wr_data[H_IDX*PIX_W +: PIX_W]),
                .rd_addr (in_bank_raddr[gb]),
                .rd_data (in_bank_rdata[gb])
            );
        end
    endgenerate

    // Assemble 12-pixel window row & per-pixel frame-boundary validity mask
    reg [3:0] blk_x_d1;
    reg       fetch_y_valid_d1;
    wire [12*PIX_W-1:0] fetched_win_row;
    wire [11:0]         fetched_win_valid;

    genvar gw;
    generate
        for (gw = 0; gw < 12; gw = gw + 1) begin : gen_win_mux
            localparam signed [8:0] GW_OFF = gw - 2;
            wire signed [8:0] gx      = $signed({2'b00, blk_x_d1, 3'b000}) + GW_OFF;
            wire              x_valid = (gx >= 9'sd0) && (gx < frame_w_s);
            assign fetched_win_valid[gw]              = fetch_y_valid_d1 && x_valid;
            assign fetched_win_row[gw*PIX_W +: PIX_W] = in_bank_rdata[gx[3:0]];
        end
    endgenerate

    // 12x12 Window Register Buffer (direct constant-index writes via case)
    reg [12*PIX_W-1:0] win_row_sr [0:11];
    reg [11:0]         win_val_sr [0:11];

    wire [144*PIX_W-1:0] win_12x12_flat;
    wire [143:0]         win_valid_12x12_flat;
    wire [64*PIX_W-1:0]  blk_8x8_flat;
    genvar gr, gc;
    generate
        for (gr = 0; gr < 12; gr = gr + 1) begin : gen_pack_win
            assign win_12x12_flat[gr*12*PIX_W +: 12*PIX_W] = win_row_sr[gr];
            assign win_valid_12x12_flat[gr*12 +: 12]       = win_val_sr[gr];
        end
        for (gr = 0; gr < 8; gr = gr + 1) begin : gen_pack_blk_r
            for (gc = 0; gc < 8; gc = gc + 1) begin : gen_pack_blk_c
                assign blk_8x8_flat[(gr*8 + gc)*PIX_W +: PIX_W] =
                    win_row_sr[gr + 2][(gc + 2)*PIX_W +: PIX_W];
            end
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Stage 1: Exact AV1 8-Direction Orientation Detector
    // -------------------------------------------------------------------------
    reg         find_dir_valid_in;
    wire        find_dir_valid_out;
    wire [2:0]  find_dir_best;
    wire [19:0] find_dir_var;
    wire [5:0]  find_dir_eff_pri;

    av1_cdef_find_dir #(
        .PIX_W(PIX_W)
    ) u_find_dir (
        .clk              (clk),
        .rst_n            (rst_n),
        .in_valid         (find_dir_valid_in),
        .blk_pix          (blk_8x8_flat),
        .pri_strength     (cur_pri_str),
        .out_valid        (find_dir_valid_out),
        .best_dir         (find_dir_best),
        .dir_var          (find_dir_var),
        .eff_pri_strength (find_dir_eff_pri)
    );

    // Per-8x8-block Direction Memory (256 x 3-bit synchronous RAM)
    reg [2:0] dir_mem [0:255];
    always @(posedge clk) begin
        if (find_dir_valid_out) begin
            dir_mem[{blk_y, blk_x}] <= find_dir_best;
        end
        dir_rd_dir <= dir_mem[dir_rd_addr];
    end

    // -------------------------------------------------------------------------
    // Stage 2: Parallel 8x8 Non-Linear CDEF Directional Filter (64 PEs)
    // -------------------------------------------------------------------------
    reg        cdef_valid_in;
    reg  [2:0] cdef_dir_reg;
    reg  [5:0] cdef_pri_reg;
    wire       cdef_valid_out;
    wire [64*PIX_W-1:0] cdef_out_blk;

    av1_cdef_filter_8x8 #(
        .PIX_W(PIX_W)
    ) u_cdef_filter (
        .clk             (clk),
        .rst_n           (rst_n),
        .in_valid        (cdef_valid_in),
        .win_12x12       (win_12x12_flat),
        .win_valid_12x12 (win_valid_12x12_flat),
        .dir             (cdef_dir_reg),
        .pri_strength    (cdef_pri_reg),
        .sec_strength    (cur_sec_str),
        .damping         (cfg_damping),
        .cdef_bypass     (cfg_cdef_byp),
        .out_valid       (cdef_valid_out),
        .out_blk_8x8     (cdef_out_blk)
    );

    // 8-Row Writeback Shift Register (constant-index writes)
    reg [8*PIX_W-1:0] wb_sr [0:7];

    // -------------------------------------------------------------------------
    // 16-Bank Intermediate CDEF-to-Wiener Frame BRAM (16 x 1024 x 10-bit)
    // Stage 2 writes 8 pixels/cycle (banks 0..7 if blk_x[0]==0, 8..15 if 1).
    // Stage 3 reads 16 pixels/cycle across all 16 banks simultaneously.
    // -------------------------------------------------------------------------
    wire [9:0]           wiener_rd_addr;
    wire [16*PIX_W-1:0]  inter_rdata_flat;
    wire                 wb_en   = (top_state == TOP_WB_BLK);
    wire [9:0]           wb_addr = {{blk_y, wb_row}, blk_x[3:1]};

    generate
        for (gb = 0; gb < 16; gb = gb + 1) begin : gen_inter_bram
            localparam WB_IDX = gb & 7;
            wire bank_we = wb_en && ((gb < 8) ? !blk_x[0] : blk_x[0]);
            wire [PIX_W-1:0] bank_wd = wb_sr[0][WB_IDX*PIX_W +: PIX_W];
            av1_sdp_ram #(
                .WIDTH  (PIX_W),
                .DEPTH  (1024),
                .ADDR_W (10)
            ) u_inter_ram (
                .clk     (clk),
                .wr_en   (bank_we),
                .wr_addr (wb_addr),
                .wr_data (bank_wd),
                .rd_addr (wiener_rd_addr),
                .rd_data (inter_rdata_flat[gb*PIX_W +: PIX_W])
            );
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Stage 3: 16-Wide 7x7 Separable Symmetric Wiener Loop-Restoration Filter
    // -------------------------------------------------------------------------
    reg                  wiener_start;
    wire                 wiener_wr_en;
    wire [9:0]           wiener_wr_addr;
    wire [16*PIX_W-1:0]  wiener_wr_data;
    wire                 wiener_done;

    av1_wiener_7x7 #(
        .PIX_W(PIX_W),
        .TAP_W(TAP_W),
        .LANES(16)
    ) u_wiener (
        .clk           (clk),
        .rst_n         (rst_n),
        .start         (wiener_start),
        .cg_max        (wiener_cg_max),
        .row_max       (wiener_row_max),
        .wiener_bypass (cfg_wiener_byp),
        .h0            (cfg_h0),
        .h1            (cfg_h1),
        .h2            (cfg_h2),
        .v0            (cfg_v0),
        .v1            (cfg_v1),
        .v2            (cfg_v2),
        .rd_addr       (wiener_rd_addr),
        .rd_data       (inter_rdata_flat),
        .wr_en         (wiener_wr_en),
        .wr_addr       (wiener_wr_addr),
        .wr_data       (wiener_wr_data),
        .done          (wiener_done)
    );

    // -------------------------------------------------------------------------
    // 16-Bank Output Restored Frame BRAM (16 x 1024 x 10-bit)
    // Stage 3 writes 16 pixels/cycle; host reads 8 pixels/cycle (1-cycle latency).
    // -------------------------------------------------------------------------
    wire [PIX_W-1:0] out_bank_rdata [0:15];
    reg              out_rd_hi_d1;

    always @(posedge clk) begin
        out_rd_hi_d1 <= out_rd_addr[0];
    end

    generate
        for (gb = 0; gb < 16; gb = gb + 1) begin : gen_out_bram
            av1_sdp_ram #(
                .WIDTH  (PIX_W),
                .DEPTH  (1024),
                .ADDR_W (10)
            ) u_out_ram (
                .clk     (clk),
                .wr_en   (wiener_wr_en),
                .wr_addr (wiener_wr_addr),
                .wr_data (wiener_wr_data[gb*PIX_W +: PIX_W]),
                .rd_addr ({out_rd_addr[10:4], out_rd_addr[3:1]}),
                .rd_data (out_bank_rdata[gb])
            );
        end
        for (gb = 0; gb < 8; gb = gb + 1) begin : gen_out_mux
            assign out_rd_data[gb*PIX_W +: PIX_W] =
                out_rd_hi_d1 ? out_bank_rdata[gb + 8] : out_bank_rdata[gb];
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Top-Level Control FSM
    // -------------------------------------------------------------------------
    integer ri;
    always @(posedge clk) begin
        if (!rst_n) begin
            top_state         <= TOP_IDLE;
            done              <= 1'b0;
            cfg_w16           <= 4'd4;
            cfg_h8            <= 5'd8;
            blk_y             <= 4'd0;
            blk_x             <= 4'd0;
            blk_x_d1          <= 4'd0;
            fetch_y_valid_d1  <= 1'b0;
            win_step          <= 4'd0;
            wb_row            <= 3'd0;
            find_dir_valid_in <= 1'b0;
            cdef_valid_in     <= 1'b0;
            cdef_dir_reg      <= 3'd0;
            cdef_pri_reg      <= 6'd0;
            wiener_start      <= 1'b0;
            cfg_damping       <= 4'd5;
            cfg_cdef_byp      <= 1'b0;
            cfg_wiener_byp    <= 1'b0;
            cfg_h0            <= {TAP_W{1'b0}};
            cfg_h1            <= {TAP_W{1'b0}};
            cfg_h2            <= {TAP_W{1'b0}};
            cfg_v0            <= {TAP_W{1'b0}};
            cfg_v1            <= {TAP_W{1'b0}};
            cfg_v2            <= {TAP_W{1'b0}};
            for (ri = 0; ri < 4;  ri = ri + 1) begin
                sb_pri_str[ri] <= 6'd0;
                sb_sec_str[ri] <= 5'd0;
            end
            for (ri = 0; ri < 12; ri = ri + 1) begin
                win_row_sr[ri] <= {(12*PIX_W){1'b0}};
                win_val_sr[ri] <= 12'd0;
            end
            for (ri = 0; ri < 8;  ri = ri + 1) wb_sr[ri] <= {(8*PIX_W){1'b0}};
        end else begin
            find_dir_valid_in <= 1'b0;
            cdef_valid_in     <= 1'b0;
            wiener_start      <= 1'b0;
            blk_x_d1          <= blk_x;
            fetch_y_valid_d1  <= fetch_y_valid;

            if (cdef_sb_wr_en) begin
                case (cdef_sb_wr_addr)
                    2'd0: begin sb_pri_str[0] <= cdef_pri_strength; sb_sec_str[0] <= cdef_sec_strength; end
                    2'd1: begin sb_pri_str[1] <= cdef_pri_strength; sb_sec_str[1] <= cdef_sec_strength; end
                    2'd2: begin sb_pri_str[2] <= cdef_pri_strength; sb_sec_str[2] <= cdef_sec_strength; end
                    default: begin sb_pri_str[3] <= cdef_pri_strength; sb_sec_str[3] <= cdef_sec_strength; end
                endcase
            end

            case (top_state)
                TOP_IDLE: begin
                    if (start) begin
                        done           <= 1'b0;
                        cfg_w16        <= safe_w16;
                        cfg_h8         <= safe_h8;
                        if (!cdef_use_sb_tbl) begin
                            for (ri = 0; ri < 4; ri = ri + 1) begin
                                sb_pri_str[ri] <= cdef_pri_strength;
                                sb_sec_str[ri] <= cdef_sec_strength;
                            end
                        end
                        cfg_damping    <= cdef_damping;
                        cfg_cdef_byp   <= cdef_bypass;
                        cfg_wiener_byp <= wiener_bypass;
                        cfg_h0         <= wiener_h0;
                        cfg_h1         <= wiener_h1;
                        cfg_h2         <= wiener_h2;
                        cfg_v0         <= wiener_v0;
                        cfg_v1         <= wiener_v1;
                        cfg_v2         <= wiener_v2;
                        blk_y          <= 4'd0;
                        blk_x          <= 4'd0;
                        win_step       <= 4'd0;
                        top_state      <= TOP_LOAD_WIN;
                    end
                end

                TOP_LOAD_WIN: begin
                    // Direct constant-index write avoids shifting all 12 rows every cycle
                    case (win_step)
                        4'd1:  begin win_row_sr[0]  <= fetched_win_row; win_val_sr[0]  <= fetched_win_valid; end
                        4'd2:  begin win_row_sr[1]  <= fetched_win_row; win_val_sr[1]  <= fetched_win_valid; end
                        4'd3:  begin win_row_sr[2]  <= fetched_win_row; win_val_sr[2]  <= fetched_win_valid; end
                        4'd4:  begin win_row_sr[3]  <= fetched_win_row; win_val_sr[3]  <= fetched_win_valid; end
                        4'd5:  begin win_row_sr[4]  <= fetched_win_row; win_val_sr[4]  <= fetched_win_valid; end
                        4'd6:  begin win_row_sr[5]  <= fetched_win_row; win_val_sr[5]  <= fetched_win_valid; end
                        4'd7:  begin win_row_sr[6]  <= fetched_win_row; win_val_sr[6]  <= fetched_win_valid; end
                        4'd8:  begin win_row_sr[7]  <= fetched_win_row; win_val_sr[7]  <= fetched_win_valid; end
                        4'd9:  begin win_row_sr[8]  <= fetched_win_row; win_val_sr[8]  <= fetched_win_valid; end
                        4'd10: begin win_row_sr[9]  <= fetched_win_row; win_val_sr[9]  <= fetched_win_valid; end
                        4'd11: begin win_row_sr[10] <= fetched_win_row; win_val_sr[10] <= fetched_win_valid; end
                        4'd12: begin win_row_sr[11] <= fetched_win_row; win_val_sr[11] <= fetched_win_valid; end
                        default: ;
                    endcase

                    if (win_step == 4'd12) begin
                        find_dir_valid_in <= 1'b1;
                        top_state         <= TOP_FIND_DIR;
                    end else begin
                        win_step <= win_step + 4'd1;
                    end
                end

                TOP_FIND_DIR: begin
                    if (find_dir_valid_out) begin
                        cdef_dir_reg  <= find_dir_best;
                        cdef_pri_reg  <= find_dir_eff_pri;
                        cdef_valid_in <= 1'b1;
                        top_state     <= TOP_FILTER;
                    end
                end

                TOP_FILTER: begin
                    if (cdef_valid_out) begin
                        for (ri = 0; ri < 8; ri = ri + 1) begin
                            wb_sr[ri] <= cdef_out_blk[ri*8*PIX_W +: 8*PIX_W];
                        end
                        wb_row    <= 3'd0;
                        top_state <= TOP_WB_BLK;
                    end
                end

                TOP_WB_BLK: begin
                    for (ri = 0; ri < 7; ri = ri + 1) begin
                        wb_sr[ri] <= wb_sr[ri + 1];
                    end
                    if (wb_row == 3'd7) begin
                        if (blk_x == blk_x_max && blk_y == blk_y_max) begin
                            wiener_start <= 1'b1;
                            top_state    <= TOP_WIENER;
                        end else begin
                            if (blk_x == blk_x_max) begin
                                blk_x <= 4'd0;
                                blk_y <= blk_y + 4'd1;
                            end else begin
                                blk_x <= blk_x + 4'd1;
                            end
                            win_step  <= 4'd0;
                            top_state <= TOP_LOAD_WIN;
                        end
                    end else begin
                        wb_row <= wb_row + 3'd1;
                    end
                end

                TOP_WIENER: begin
                    if (wiener_done) begin
                        done      <= 1'b1;
                        top_state <= TOP_IDLE;
                    end
                end

                default: top_state <= TOP_IDLE;
            endcase
        end
    end
endmodule
