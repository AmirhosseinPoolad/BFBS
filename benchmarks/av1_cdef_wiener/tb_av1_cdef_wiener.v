// =============================================================================
// tb_av1_cdef_wiener.v
// Self-checking testbench for av1_cdef_wiener with an independent bit-exact
// AV1 specification reference model (Section 7.15.2 CDEF direction, Section
// 7.15.3 CDEF filter with CDEF_VERY_LARGE unavailable-pixel skipping, and
// Section 7.17.4 10-bit separable symmetric 7x7 Wiener filter).
//
// Exercises the FULL default-parameter 128x128 (2x2 superblock) DUT across:
//   1. Targeted AV1 spec unit test (32x16, CDEF-only):
//      - var==0 -> eff_pri=0 vs 1<=var<=63 (var!=0, var>>6==0) -> eff_pri!=0
//      - primary tap selection using (priStr >> 2) & 1 in BOTH polarities
//        (bit2=0,bit0=1 AND bit2=1,bit0=0)
//      - frame-boundary unavailable-pixel skipping verified to differ from
//        edge-replication
//   2. Nominal pri_strength==0 with active sec_strength (32x16, CDEF-only):
//      forces dir=0 on strong dirs 1..7 stripes & applies sec taps along 2 & 6
//   3. All 8 AV1 directional angles phantom + full CDEF + Wiener (32x16)
//   4. Bypass isolation & W=16 Wiener line-buffer forwarding (16x8)
//   5. Max-width 128x8 frame crossing internal 64x64 vertical border x=63|64
//   6. Max-height 16x128 frame crossing internal 64x64 horizontal border y=63|64
//   7. Full 2x2-superblock 80x72 frame crossing BOTH x=63|64 and y=63|64 with
//      4 distinct per-64x64-SB CDEF strengths, ringing, and asymmetric Wiener
// =============================================================================

`timescale 1ns/1ps

module tb_av1_cdef_wiener;

    localparam PIX_W       = 10;
    localparam TAP_W       = 10;
    localparam COEFF_SHIFT = PIX_W - 8; // 2 for 10-bit AV1

    reg                     clk;
    reg                     rst_n;
    reg                     start;
    reg  [3:0]              frame_w_16;
    reg  [4:0]              frame_h_8;
    wire                    busy;
    wire                    done;

    reg                     in_wr_en;
    reg  [10:0]             in_wr_addr;
    reg  [8*PIX_W-1:0]      in_wr_data;

    reg                     cdef_sb_wr_en;
    reg  [1:0]              cdef_sb_wr_addr;
    reg                     cdef_use_sb_tbl;
    reg  [5:0]              cdef_pri_strength;
    reg  [4:0]              cdef_sec_strength;
    reg  [3:0]              cdef_damping;
    reg                     cdef_bypass;

    reg  signed [TAP_W-1:0] wiener_h0, wiener_h1, wiener_h2;
    reg  signed [TAP_W-1:0] wiener_v0, wiener_v1, wiener_v2;
    reg                     wiener_bypass;

    reg  [10:0]             out_rd_addr;
    wire [8*PIX_W-1:0]      out_rd_data;

    reg  [7:0]              dir_rd_addr;
    wire [2:0]              dir_rd_dir;

    av1_cdef_wiener #(
        .PIX_W(PIX_W),
        .TAP_W(TAP_W)
    ) dut (
        .clk               (clk),
        .rst_n             (rst_n),
        .start             (start),
        .frame_w_16        (frame_w_16),
        .frame_h_8         (frame_h_8),
        .busy              (busy),
        .done              (done),
        .in_wr_en          (in_wr_en),
        .in_wr_addr        (in_wr_addr),
        .in_wr_data        (in_wr_data),
        .cdef_sb_wr_en     (cdef_sb_wr_en),
        .cdef_sb_wr_addr   (cdef_sb_wr_addr),
        .cdef_use_sb_tbl   (cdef_use_sb_tbl),
        .cdef_pri_strength (cdef_pri_strength),
        .cdef_sec_strength (cdef_sec_strength),
        .cdef_damping      (cdef_damping),
        .cdef_bypass       (cdef_bypass),
        .wiener_h0         (wiener_h0),
        .wiener_h1         (wiener_h1),
        .wiener_h2         (wiener_h2),
        .wiener_v0         (wiener_v0),
        .wiener_v1         (wiener_v1),
        .wiener_v2         (wiener_v2),
        .wiener_bypass     (wiener_bypass),
        .out_rd_addr       (out_rd_addr),
        .out_rd_data       (out_rd_data),
        .dir_rd_addr       (dir_rd_addr),
        .dir_rd_dir        (dir_rd_dir)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // -------------------------------------------------------------------------
    // Independent AV1 Spec Golden Reference Buffers & Helper Functions
    // -------------------------------------------------------------------------
    integer img_in    [0:127][0:127];
    integer img_cdef  [0:127][0:127];
    integer img_inter [0:127][0:127];
    integer img_gold  [0:127][0:127];
    integer gold_dir  [0:15][0:15];
    integer gold_var  [0:15][0:15];
    integer gold_epri [0:15][0:15];
    integer sb_pri_cfg [0:3];
    integer sb_sec_cfg [0:3];

    function integer clamp_int;
        input integer val, lo, hi;
        begin
            if (val < lo)      clamp_int = lo;
            else if (val > hi) clamp_int = hi;
            else               clamp_int = val;
        end
    endfunction

    function integer floor_log2;
        input integer v;
        integer b;
        begin
            floor_log2 = 0;
            for (b = 0; b < 31; b = b + 1) begin
                if ((v >> b) & 1) floor_log2 = b;
            end
        end
    endfunction

    function integer av1_constrain;
        input integer diff, strength, damping;
        integer shift, ad, rem, mag;
        begin
            if (strength == 0) begin
                av1_constrain = 0;
            end else begin
                shift = damping - floor_log2(strength);
                if (shift < 0) shift = 0;
                ad = (diff < 0) ? -diff : diff;
                rem = strength - (ad >> shift);
                if (rem < 0) rem = 0;
                mag = (ad < rem) ? ad : rem;
                av1_constrain = (diff < 0) ? -mag : mag;
            end
        end
    endfunction

    function integer cdef_dy;
        input integer d, k;
        begin
            case (d)
                0: cdef_dy = (k == 0) ? -1 : -2;
                1: cdef_dy = (k == 0) ?  0 : -1;
                2: cdef_dy = (k == 0) ?  0 :  0;
                3: cdef_dy = (k == 0) ?  0 :  1;
                4: cdef_dy = (k == 0) ?  1 :  2;
                5: cdef_dy = (k == 0) ?  1 :  2;
                6: cdef_dy = (k == 0) ?  1 :  2;
                default: cdef_dy = (k == 0) ? 1 : 2;
            endcase
        end
    endfunction

    function integer cdef_dx;
        input integer d, k;
        begin
            case (d)
                0: cdef_dx = (k == 0) ?  1 :  2;
                1: cdef_dx = (k == 0) ?  1 :  2;
                2: cdef_dx = (k == 0) ?  1 :  2;
                3: cdef_dx = (k == 0) ?  1 :  2;
                4: cdef_dx = (k == 0) ?  1 :  2;
                5: cdef_dx = (k == 0) ?  0 :  1;
                6: cdef_dx = (k == 0) ?  0 :  0;
                default: cdef_dx = (k == 0) ? 0 : -1;
            endcase
        end
    endfunction

    // Independent AV1 Spec Golden Model (Section 7.15.2, 7.15.3, 7.17.4)
    task compute_golden;
        input integer W;
        input integer H;
        input integer damp;
        input integer c_byp;
        input integer h0_i, h1_i, h2_i;
        input integer v0_i, v1_i, v2_i;
        input integer w_byp;

        integer by, bx, r, c, d, k, sb, nom_pri, sec_str;
        integer partial [0:7][0:14];
        integer cost    [0:7];
        integer div_tbl [1:8];
        integer px, x, best_d, best_c, v_val, vs, vi, eff_pri;
        integer tap_sel, p_taps0, p_taps1, s_taps0, s_taps1;
        integer gy, gx, ny, nx, cy, cx, sum, mn, mx, nb, d_s1, d_s2, dy, dx, delta, out_p;
        integer h3_i, v3_i, acc, h_k [0:6], v_k [0:6], t;
        integer blk_h, blk_w;
        begin
            div_tbl[1] = 840; div_tbl[2] = 420; div_tbl[3] = 280; div_tbl[4] = 210;
            div_tbl[5] = 168; div_tbl[6] = 140; div_tbl[7] = 120; div_tbl[8] = 105;

            blk_w = W >> 3;
            blk_h = H >> 3;

            // --- Stage 1 & 2: AV1 CDEF per 8x8 block (Section 7.15.2 & 7.15.3) ---
            for (by = 0; by < blk_h; by = by + 1) begin
                for (bx = 0; bx < blk_w; bx = bx + 1) begin
                    sb      = ((by >> 3) << 1) | (bx >> 3);
                    nom_pri = sb_pri_cfg[sb];
                    sec_str = sb_sec_cfg[sb];

                    if (nom_pri == 0) begin
                        // AV1 Spec 7.15.3: dir = 0 and var = 0 when nominal priStr == 0
                        best_d  = 0;
                        v_val   = 0;
                        eff_pri = 0;
                    end else begin
                        for (d = 0; d < 8; d = d + 1)
                            for (k = 0; k < 15; k = k + 1)
                                partial[d][k] = 0;

                        for (r = 0; r < 8; r = r + 1) begin
                            for (c = 0; c < 8; c = c + 1) begin
                                px = img_in[by*8 + r][bx*8 + c];
                                x  = (px >> COEFF_SHIFT) - 128;
                                partial[0][r + c]             = partial[0][r + c]             + x;
                                partial[1][r + (c >> 1)]      = partial[1][r + (c >> 1)]      + x;
                                partial[2][r]                 = partial[2][r]                 + x;
                                partial[3][3 + r - (c >> 1)]  = partial[3][3 + r - (c >> 1)]  + x;
                                partial[4][7 + r - c]         = partial[4][7 + r - c]         + x;
                                partial[5][3 - (r >> 1) + c]  = partial[5][3 - (r >> 1) + c]  + x;
                                partial[6][c]                 = partial[6][c]                 + x;
                                partial[7][(r >> 1) + c]      = partial[7][(r >> 1) + c]      + x;
                            end
                        end

                        cost[2] = 0; cost[6] = 0;
                        for (k = 0; k < 8; k = k + 1) begin
                            cost[2] = cost[2] + partial[2][k] * partial[2][k] * div_tbl[8];
                            cost[6] = cost[6] + partial[6][k] * partial[6][k] * div_tbl[8];
                        end

                        cost[0] = partial[0][7] * partial[0][7] * div_tbl[8];
                        cost[4] = partial[4][7] * partial[4][7] * div_tbl[8];
                        for (k = 0; k < 7; k = k + 1) begin
                            cost[0] = cost[0] + (partial[0][k]*partial[0][k] + partial[0][14-k]*partial[0][14-k]) * div_tbl[k+1];
                            cost[4] = cost[4] + (partial[4][k]*partial[4][k] + partial[4][14-k]*partial[4][14-k]) * div_tbl[k+1];
                        end

                        for (d = 1; d < 8; d = d + 2) begin
                            cost[d] = 0;
                            for (k = 3; k <= 7; k = k + 1)
                                cost[d] = cost[d] + partial[d][k] * partial[d][k] * div_tbl[8];
                            for (k = 0; k < 3; k = k + 1)
                                cost[d] = cost[d] + (partial[d][k]*partial[d][k] + partial[d][10-k]*partial[d][10-k]) * div_tbl[2*k + 2];
                        end

                        best_d = 0;
                        best_c = cost[0];
                        for (d = 1; d < 8; d = d + 1) begin
                            if (cost[d] > best_c) begin
                                best_c = cost[d];
                                best_d = d;
                            end
                        end
                        v_val = (best_c - cost[best_d ^ 4]) >> 10;

                        // AV1 Spec 7.15.3: zero ONLY when var == 0 (not var >> 6 == 0)
                        if (v_val == 0) begin
                            eff_pri = 0;
                        end else begin
                            vs = v_val >> 6;
                            if (vs == 0) begin
                                vi = 0;
                            end else begin
                                vi = floor_log2(vs);
                                if (vi > 12) vi = 12;
                            end
                            eff_pri = (nom_pri * (4 + vi) + 8) >> 4;
                        end
                    end

                    gold_dir[by][bx]  = best_d;
                    gold_var[by][bx]  = v_val;
                    gold_epri[by][bx] = eff_pri;

                    // AV1 Spec 7.15.3: Cdef_Pri_Taps[(priStr >> coeffShift) & 1]
                    tap_sel = (eff_pri >> COEFF_SHIFT) & 1;
                    p_taps0 = tap_sel ? 3 : 4;
                    p_taps1 = tap_sel ? 3 : 2;
                    s_taps0 = 2;
                    s_taps1 = 1;
                    d_s1    = (best_d + 2) & 7;
                    d_s2    = (best_d + 6) & 7;

                    // Filter all 64 pixels of 8x8 block; skip out-of-frame pixels
                    for (r = 0; r < 8; r = r + 1) begin
                        for (c = 0; c < 8; c = c + 1) begin
                            gy = by*8 + r;
                            gx = bx*8 + c;
                            px = img_in[gy][gx];
                            if (c_byp) begin
                                img_cdef[gy][gx] = px;
                            end else begin
                                sum = 0;
                                mn  = px;
                                mx  = px;
                                for (k = 0; k < 2; k = k + 1) begin
                                    // Primary + and -
                                    dy = cdef_dy(best_d, k); dx = cdef_dx(best_d, k);
                                    ny = gy + dy; nx = gx + dx;
                                    if (ny >= 0 && ny < H && nx >= 0 && nx < W) begin
                                        nb  = img_in[ny][nx];
                                        sum = sum + ((k == 0) ? p_taps0 : p_taps1) * av1_constrain(nb - px, eff_pri, damp);
                                        if (nb < mn) mn = nb; if (nb > mx) mx = nb;
                                    end
                                    ny = gy - dy; nx = gx - dx;
                                    if (ny >= 0 && ny < H && nx >= 0 && nx < W) begin
                                        nb  = img_in[ny][nx];
                                        sum = sum + ((k == 0) ? p_taps0 : p_taps1) * av1_constrain(nb - px, eff_pri, damp);
                                        if (nb < mn) mn = nb; if (nb > mx) mx = nb;
                                    end

                                    // Secondary dir+2
                                    dy = cdef_dy(d_s1, k); dx = cdef_dx(d_s1, k);
                                    ny = gy + dy; nx = gx + dx;
                                    if (ny >= 0 && ny < H && nx >= 0 && nx < W) begin
                                        nb  = img_in[ny][nx];
                                        sum = sum + ((k == 0) ? s_taps0 : s_taps1) * av1_constrain(nb - px, sec_str, damp);
                                        if (nb < mn) mn = nb; if (nb > mx) mx = nb;
                                    end
                                    ny = gy - dy; nx = gx - dx;
                                    if (ny >= 0 && ny < H && nx >= 0 && nx < W) begin
                                        nb  = img_in[ny][nx];
                                        sum = sum + ((k == 0) ? s_taps0 : s_taps1) * av1_constrain(nb - px, sec_str, damp);
                                        if (nb < mn) mn = nb; if (nb > mx) mx = nb;
                                    end

                                    // Secondary dir+6
                                    dy = cdef_dy(d_s2, k); dx = cdef_dx(d_s2, k);
                                    ny = gy + dy; nx = gx + dx;
                                    if (ny >= 0 && ny < H && nx >= 0 && nx < W) begin
                                        nb  = img_in[ny][nx];
                                        sum = sum + ((k == 0) ? s_taps0 : s_taps1) * av1_constrain(nb - px, sec_str, damp);
                                        if (nb < mn) mn = nb; if (nb > mx) mx = nb;
                                    end
                                    ny = gy - dy; nx = gx - dx;
                                    if (ny >= 0 && ny < H && nx >= 0 && nx < W) begin
                                        nb  = img_in[ny][nx];
                                        sum = sum + ((k == 0) ? s_taps0 : s_taps1) * av1_constrain(nb - px, sec_str, damp);
                                        if (nb < mn) mn = nb; if (nb > mx) mx = nb;
                                    end
                                end
                                // Exact AV1 symmetric rounding (sum + 8 - (sum < 0)) >>> 4
                                delta = $signed(sum + 8 - ((sum < 0) ? 1 : 0)) >>> 4;
                                out_p = clamp_int(px + delta, mn, mx);
                                img_cdef[gy][gx] = out_p;
                            end
                        end
                    end
                end
            end

            // --- Stage 3: AV1 7x7 Separable Symmetric Wiener (Section 7.17.4) ---
            if (w_byp) begin
                for (r = 0; r < H; r = r + 1)
                    for (c = 0; c < W; c = c + 1)
                        img_gold[r][c] = img_cdef[r][c];
            end else begin
                h3_i = 128 - 2 * (h0_i + h1_i + h2_i);
                v3_i = 128 - 2 * (v0_i + v1_i + v2_i);
                h_k[0] = h0_i; h_k[1] = h1_i; h_k[2] = h2_i; h_k[3] = h3_i;
                h_k[4] = h2_i; h_k[5] = h1_i; h_k[6] = h0_i;
                v_k[0] = v0_i; v_k[1] = v1_i; v_k[2] = v2_i; v_k[3] = v3_i;
                v_k[4] = v2_i; v_k[5] = v1_i; v_k[6] = v0_i;

                for (r = 0; r < H; r = r + 1) begin
                    for (c = 0; c < W; c = c + 1) begin
                        acc = 0;
                        for (t = 0; t < 7; t = t + 1) begin
                            cx = clamp_int(c + t - 3, 0, W - 1);
                            acc = acc + h_k[t] * img_cdef[r][cx];
                        end
                        img_inter[r][c] = clamp_int($signed(acc + 4) >>> 3, -32768, 32767);
                    end
                end

                for (r = 0; r < H; r = r + 1) begin
                    for (c = 0; c < W; c = c + 1) begin
                        acc = 0;
                        for (t = 0; t < 7; t = t + 1) begin
                            cy = clamp_int(r + t - 3, 0, H - 1);
                            acc = acc + v_k[t] * img_inter[cy][c];
                        end
                        img_gold[r][c] = clamp_int($signed(acc + 1024) >>> 11, 0, 1023);
                    end
                end
            end
        end
    endtask

    // Helper: compute what a single frame-edge CDEF pixel WOULD be under buggy
    // edge-repetition so we can assert Test 1 truly distinguishes skip vs repeat
    function integer cdef_pixel_buggy_repeat;
        input integer gy, gx, W, H, best_d, eff_pri, sec_str, damp;
        integer px, sum, mn, mx, k, dy, dx, nb, d_s1, d_s2, tap_sel, pt0, pt1, delta;
        begin
            px      = img_in[gy][gx];
            tap_sel = (eff_pri >> COEFF_SHIFT) & 1;
            pt0     = tap_sel ? 3 : 4;
            pt1     = tap_sel ? 3 : 2;
            d_s1    = (best_d + 2) & 7;
            d_s2    = (best_d + 6) & 7;
            sum = 0; mn = px; mx = px;
            for (k = 0; k < 2; k = k + 1) begin
                dy = cdef_dy(best_d, k); dx = cdef_dx(best_d, k);
                nb = img_in[clamp_int(gy + dy, 0, H - 1)][clamp_int(gx + dx, 0, W - 1)];
                sum = sum + ((k == 0) ? pt0 : pt1) * av1_constrain(nb - px, eff_pri, damp);
                if (nb < mn) mn = nb; if (nb > mx) mx = nb;
                nb = img_in[clamp_int(gy - dy, 0, H - 1)][clamp_int(gx - dx, 0, W - 1)];
                sum = sum + ((k == 0) ? pt0 : pt1) * av1_constrain(nb - px, eff_pri, damp);
                if (nb < mn) mn = nb; if (nb > mx) mx = nb;

                dy = cdef_dy(d_s1, k); dx = cdef_dx(d_s1, k);
                nb = img_in[clamp_int(gy + dy, 0, H - 1)][clamp_int(gx + dx, 0, W - 1)];
                sum = sum + ((k == 0) ? 2 : 1) * av1_constrain(nb - px, sec_str, damp);
                if (nb < mn) mn = nb; if (nb > mx) mx = nb;
                nb = img_in[clamp_int(gy - dy, 0, H - 1)][clamp_int(gx - dx, 0, W - 1)];
                sum = sum + ((k == 0) ? 2 : 1) * av1_constrain(nb - px, sec_str, damp);
                if (nb < mn) mn = nb; if (nb > mx) mx = nb;

                dy = cdef_dy(d_s2, k); dx = cdef_dx(d_s2, k);
                nb = img_in[clamp_int(gy + dy, 0, H - 1)][clamp_int(gx + dx, 0, W - 1)];
                sum = sum + ((k == 0) ? 2 : 1) * av1_constrain(nb - px, sec_str, damp);
                if (nb < mn) mn = nb; if (nb > mx) mx = nb;
                nb = img_in[clamp_int(gy - dy, 0, H - 1)][clamp_int(gx - dx, 0, W - 1)];
                sum = sum + ((k == 0) ? 2 : 1) * av1_constrain(nb - px, sec_str, damp);
                if (nb < mn) mn = nb; if (nb > mx) mx = nb;
            end
            delta = $signed(sum + 8 - ((sum < 0) ? 1 : 0)) >>> 4;
            cdef_pixel_buggy_repeat = clamp_int(px + delta, mn, mx);
        end
    endfunction

    // -------------------------------------------------------------------------
    // Hardware Driver & Bit-Exact Verifier Task
    // -------------------------------------------------------------------------
    integer total_errors;

    task set_uniform_sb_cfg;
        input integer pri_str;
        input integer sec_str;
        integer s;
        begin
            for (s = 0; s < 4; s = s + 1) begin
                sb_pri_cfg[s] = pri_str;
                sb_sec_cfg[s] = sec_str;
            end
        end
    endtask

    task run_and_verify;
        input [255:0] test_name;
        input integer W;
        input integer H;
        input integer use_sb_tbl;
        input integer damp;
        input integer c_byp;
        input integer h0_i, h1_i, h2_i;
        input integer v0_i, v1_i, v2_i;
        input integer w_byp;
        input integer check_mode; // 0=none, 1=8-angle phantom (by*4+bx), 2=all dirs==0

        integer r, c, oc, l, by, bx, s, errs, dir_errs, diff_from_in, timeout_cnt, exp_d;
        integer blk_w, blk_h, oct_w;
        reg [8*PIX_W-1:0] wr_pack;
        reg [PIX_W-1:0]   rd_pix;
        begin
            blk_w = W >> 3;
            blk_h = H >> 3;
            oct_w = W >> 3;

            compute_golden(W, H, damp, c_byp, h0_i, h1_i, h2_i, v0_i, v1_i, v2_i, w_byp);

            @(negedge clk);
            if (use_sb_tbl) begin
                for (s = 0; s < 4; s = s + 1) begin
                    cdef_sb_wr_en     = 1'b1;
                    cdef_sb_wr_addr   = s[1:0];
                    cdef_pri_strength = sb_pri_cfg[s][5:0];
                    cdef_sec_strength = sb_sec_cfg[s][4:0];
                    @(negedge clk);
                end
                cdef_sb_wr_en = 1'b0;
            end

            // Load W x H frame at 8 pixels/cycle
            for (r = 0; r < H; r = r + 1) begin
                for (oc = 0; oc < oct_w; oc = oc + 1) begin
                    for (l = 0; l < 8; l = l + 1) begin
                        wr_pack[l*PIX_W +: PIX_W] = img_in[r][oc*8 + l][9:0];
                    end
                    in_wr_en   = 1'b1;
                    in_wr_addr = {r[6:0], oc[3:0]};
                    in_wr_data = wr_pack;
                    @(negedge clk);
                end
            end
            in_wr_en = 1'b0;

            // Configure & launch
            frame_w_16        = (W >> 4);
            frame_h_8         = (H >> 3);
            cdef_use_sb_tbl   = use_sb_tbl[0];
            cdef_pri_strength = sb_pri_cfg[0][5:0];
            cdef_sec_strength = sb_sec_cfg[0][4:0];
            cdef_damping      = damp[3:0];
            cdef_bypass       = c_byp[0];
            wiener_h0         = h0_i[TAP_W-1:0];
            wiener_h1         = h1_i[TAP_W-1:0];
            wiener_h2         = h2_i[TAP_W-1:0];
            wiener_v0         = v0_i[TAP_W-1:0];
            wiener_v1         = v1_i[TAP_W-1:0];
            wiener_v2         = v2_i[TAP_W-1:0];
            wiener_bypass     = w_byp[0];
            start             = 1'b1;
            @(negedge clk);
            start             = 1'b0;

            // Wait for completion
            timeout_cnt = 0;
            while (!done && timeout_cnt < 30000) begin
                @(negedge clk);
                timeout_cnt = timeout_cnt + 1;
            end
            if (!done) begin
                $display("FAIL [%0s]: timeout waiting for done!", test_name);
                $finish;
            end

            // Verify all detected 8x8 block directions
            dir_errs = 0;
            for (by = 0; by < blk_h; by = by + 1) begin
                for (bx = 0; bx < blk_w; bx = bx + 1) begin
                    dir_rd_addr = {by[3:0], bx[3:0]};
                    @(posedge clk);
                    #1;
                    if (dir_rd_dir !== gold_dir[by][bx][2:0]) begin
                        if (dir_errs < 8)
                            $display("FAIL [%0s] dir(%0d,%0d): got %0d, expected %0d",
                                     test_name, by, bx, dir_rd_dir, gold_dir[by][bx]);
                        dir_errs = dir_errs + 1;
                    end
                    if (check_mode == 1) begin
                        exp_d = (by * 4 + bx) & 7;
                        if (dir_rd_dir !== exp_d[2:0]) begin
                            if (dir_errs < 8)
                                $display("FAIL [%0s] phantom angle(%0d,%0d): got %0d, expected %0d",
                                         test_name, by, bx, dir_rd_dir, exp_d);
                            dir_errs = dir_errs + 1;
                        end
                    end else if (check_mode == 2) begin
                        if (dir_rd_dir !== 3'd0) begin
                            if (dir_errs < 8)
                                $display("FAIL [%0s] pri==0 dir(%0d,%0d): got %0d, expected 0",
                                         test_name, by, bx, dir_rd_dir);
                            dir_errs = dir_errs + 1;
                        end
                    end
                end
            end

            // Verify all W * H restored output pixels bit-exactly (8 pixels/cycle)
            errs = 0;
            diff_from_in = 0;
            for (r = 0; r < H; r = r + 1) begin
                for (oc = 0; oc < oct_w; oc = oc + 1) begin
                    out_rd_addr = {r[6:0], oc[3:0]};
                    @(posedge clk);
                    #1;
                    for (l = 0; l < 8; l = l + 1) begin
                        c = oc * 8 + l;
                        rd_pix = out_rd_data[l*PIX_W +: PIX_W];
                        if (rd_pix !== img_gold[r][c][9:0]) begin
                            if (errs < 10)
                                $display("FAIL [%0s] pix(%0d,%0d): got %0d, expected %0d (in=%0d, cdef=%0d)",
                                         test_name, r, c, rd_pix, img_gold[r][c], img_in[r][c], img_cdef[r][c]);
                            errs = errs + 1;
                        end
                        if (rd_pix != img_in[r][c][9:0])
                            diff_from_in = diff_from_in + 1;
                    end
                end
            end

            if ((!c_byp || !w_byp) && diff_from_in == 0) begin
                $display("FAIL [%0s]: output identical to input despite active filters!", test_name);
                errs = errs + 1;
            end

            total_errors = total_errors + errs + dir_errs;
            $display("TEST [%0s] (%0dx%0d): cycles=%0d, dir_errs=%0d, pix_errs=%0d, modified=%0d/%0d",
                     test_name, W, H, timeout_cnt, dir_errs, errs, diff_from_in, W*H);
        end
    endtask

    // -------------------------------------------------------------------------
    // Main Test Sequence
    // -------------------------------------------------------------------------
    integer r, c, by, bx, d_pat, ph, rng, base_v, ring_v;
    integer saw_var0, saw_low_var, saw_b2_0_b0_1, saw_b2_1_b0_0, edge_skip_diffs;

    initial begin
        total_errors      = 0;
        rst_n             = 1'b0;
        start             = 1'b0;
        frame_w_16        = 4'd4;
        frame_h_8         = 5'd8;
        in_wr_en          = 1'b0;
        in_wr_addr        = 11'd0;
        in_wr_data        = {(8*PIX_W){1'b0}};
        cdef_sb_wr_en     = 1'b0;
        cdef_sb_wr_addr   = 2'd0;
        cdef_use_sb_tbl   = 1'b0;
        cdef_pri_strength = 6'd0;
        cdef_sec_strength = 5'd0;
        cdef_damping      = 4'd5;
        cdef_bypass       = 1'b0;
        wiener_h0         = 10'sd0;
        wiener_h1         = 10'sd0;
        wiener_h2         = 10'sd0;
        wiener_v0         = 10'sd0;
        wiener_v1         = 10'sd0;
        wiener_v2         = 10'sd0;
        wiener_bypass     = 1'b0;
        out_rd_addr       = 11'd0;
        dir_rd_addr       = 8'd0;

        repeat (5) @(negedge clk);
        rst_n = 1'b1;
        repeat (2) @(negedge clk);

        // =====================================================================
        // TEST 1: Targeted AV1 Spec Unit Test (32x16, CDEF-only, nom_pri=12)
        //   - Block (0,0): var == 0 -> eff_pri = 0
        //   - Block (0,1): var == 52 (1 <= var <= 63, var>>6 == 0)
        //                  -> eff_pri = (12*4+8)>>4 = 3 (bit2=0, bit0=1 -> {4,2})
        //   - Block (0,2): var == 210 (var>>6 == 3, scale=5)
        //                  -> eff_pri = (12*5+8)>>4 = 4 (bit2=1, bit0=0 -> {3,3})
        //   - Block (0,3): var == 840 (var>>6 == 13, scale=7)
        //                  -> eff_pri = (12*7+8)>>4 = 5 (bit2=1, bit0=1 -> {3,3})
        //   - Row 1 blocks (1,0..3): sharp frame-edge transitions distinguishing
        //     CDEF_VERY_LARGE unavailable-pixel skipping from edge-replication.
        // =====================================================================
        for (r = 0; r < 16; r = r + 1)
            for (c = 0; c < 32; c = c + 1)
                img_in[r][c] = 512;

        // Block (0,0): var == 0, non-zero 10-bit LSB ripple
        for (r = 0; r < 8; r = r + 1)
            for (c = 0; c < 8; c = c + 1)
                img_in[r][c] = 512 + (((r + c) & 1) ? 3 : 0);

        // Block (0,1): var = 52 (1 <= var <= 63) -> eff_pri = 3 (bit2=0, bit0=1)
        for (r = 0; r < 8; r = r + 1)
            for (c = 0; c < 8; c = c + 1)
                img_in[r][8 + c] = ((r < 4) ? 516 : 508) + ((c & 1) ? 3 : 0);

        // Block (0,2): var = 210 -> eff_pri = 4 (bit2=1, bit0=0)
        for (r = 0; r < 8; r = r + 1)
            for (c = 0; c < 8; c = c + 1)
                img_in[r][16 + c] = ((r < 4) ? 520 : 504) + ((c & 2) ? 3 : 0);

        // Block (0,3): var = 840 -> eff_pri = 5 (bit2=1, bit0=1)
        for (r = 0; r < 8; r = r + 1)
            for (c = 0; c < 8; c = c + 1)
                img_in[r][24 + c] = ((r < 4) ? 528 : 496) + ((c & 1) ? 3 : 0);

        // Row 1 blocks (1,0..3): steep edge gradients at frame borders (r=15, c=0, c=31)
        for (r = 8; r < 16; r = r + 1) begin
            for (c = 0; c < 32; c = c + 1) begin
                if (r == 15 || c == 0 || c == 31)
                    img_in[r][c] = ((r + c) & 1) ? 540 : 480;
                else
                    img_in[r][c] = 510 + ((r - 8) * 5) - ((c & 7) * 4);
            end
        end

        set_uniform_sb_cfg(12, 4);
        run_and_verify("1_spec_var_taps_edge", 32, 16, 0, 6, 0,  0,0,0, 0,0,0, 1, 0);

        // Self-check that Test 1 actually exercised all 3 targeted CDEF spec rules
        saw_var0      = (gold_var[0][0] == 0 && gold_epri[0][0] == 0);
        saw_low_var   = (gold_var[0][1] > 0 && gold_var[0][1] < 64 && gold_epri[0][1] > 0);
        saw_b2_0_b0_1 = (((gold_epri[0][1] >> 2) & 1) == 0 && (gold_epri[0][1] & 1) == 1);
        saw_b2_1_b0_0 = (((gold_epri[0][2] >> 2) & 1) == 1 && (gold_epri[0][2] & 1) == 0);
        edge_skip_diffs = 0;
        for (c = 0; c < 32; c = c + 1) begin
            if (img_cdef[15][c] != cdef_pixel_buggy_repeat(15, c, 32, 16, gold_dir[1][c>>3], gold_epri[1][c>>3], 4, 6))
                edge_skip_diffs = edge_skip_diffs + 1;
        end
        if (!saw_var0 || !saw_low_var || !saw_b2_0_b0_1 || !saw_b2_1_b0_0 || edge_skip_diffs == 0) begin
            $display("FAIL [1_spec_coverage]: var0=%0d low_var=%0d(var=%0d,epri=%0d) b2_0_b0_1=%0d b2_1_b0_0=%0d(epri=%0d) edge_skip_diffs=%0d",
                     saw_var0, saw_low_var, gold_var[0][1], gold_epri[0][1],
                     saw_b2_0_b0_1, saw_b2_1_b0_0, gold_epri[0][2], edge_skip_diffs);
            total_errors = total_errors + 1;
        end

        // =====================================================================
        // TEST 2: Nominal pri_strength == 0 with active sec_strength == 8
        //   Strong non-zero-angle stripes (dirs 1..7) must force dir = 0 and
        //   apply secondary taps along dirs 2 (H) and 6 (V).
        // =====================================================================
        for (by = 0; by < 2; by = by + 1) begin
            for (bx = 0; bx < 4; bx = bx + 1) begin
                d_pat = ((by * 4 + bx) % 7) + 1;
                for (r = 0; r < 8; r = r + 1) begin
                    for (c = 0; c < 8; c = c + 1) begin
                        case (d_pat)
                            1: ph = r + (c >> 1);
                            2: ph = r;
                            3: ph = 3 + r - (c >> 1);
                            4: ph = 7 + r - c;
                            5: ph = 3 - (r >> 1) + c;
                            6: ph = c;
                            default: ph = (r >> 1) + c;
                        endcase
                        img_in[by*8 + r][bx*8 + c] = ((ph & 2) ? 700 : 320) + ((r * 3 + c) & 7);
                    end
                end
            end
        end
        set_uniform_sb_cfg(0, 8);
        run_and_verify("2_spec_pri0_dir0", 32, 16, 0, 6, 0,  0,0,0, 0,0,0, 1, 2);

        // =====================================================================
        // TEST 3: All 8 AV1 Directional Angles Phantom + Full CDEF + Wiener (32x16)
        // =====================================================================
        for (by = 0; by < 2; by = by + 1) begin
            for (bx = 0; bx < 4; bx = bx + 1) begin
                d_pat = (by * 4 + bx) & 7;
                for (r = 0; r < 8; r = r + 1) begin
                    for (c = 0; c < 8; c = c + 1) begin
                        case (d_pat)
                            0: ph = r + c;
                            1: ph = r + (c >> 1);
                            2: ph = r;
                            3: ph = 3 + r - (c >> 1);
                            4: ph = 7 + r - c;
                            5: ph = 3 - (r >> 1) + c;
                            6: ph = c;
                            default: ph = (r >> 1) + c;
                        endcase
                        img_in[by*8 + r][bx*8 + c] = ((ph & 2) ? 780 : 240) + ((r + c) & 7);
                    end
                end
            end
        end
        set_uniform_sb_cfg(12, 4);
        run_and_verify("3_dir_phantom_8ang", 32, 16, 0, 5, 0,  2, -8, 22,  1, -6, 18, 0, 1);

        // =====================================================================
        // TEST 4: Bypass Isolation & W=16 Wiener Line-Buffer Forwarding (16x8)
        // =====================================================================
        rng = 32'h1357_9BDF;
        for (r = 0; r < 8; r = r + 1) begin
            for (c = 0; c < 16; c = c + 1) begin
                rng = (rng * 1103515245 + 12345) & 32'h7FFF_FFFF;
                if ((r == 0 || r == 7) && (c == 0 || c == 15))
                    img_in[r][c] = ((r + c) == 0) ? 0 : 1023;
                else
                    img_in[r][c] = (rng >> 16) & 1023;
            end
        end
        set_uniform_sb_cfg(16, 4);
        run_and_verify("4a_w16_both_bypass", 16, 8, 0, 5, 1, -4, 12, -16,  5, -18, 38, 1, 0);
        run_and_verify("4b_w16_wiener_only", 16, 8, 0, 5, 1, -4, 12, -16,  5, -18, 38, 0, 0);

        // =====================================================================
        // TEST 5: Max-Width 128x8 Frame Crossing Internal 64x64 Border x=63|64
        // =====================================================================
        rng = 32'h2468_ACE1;
        for (r = 0; r < 8; r = r + 1) begin
            for (c = 0; c < 128; c = c + 1) begin
                rng = (rng * 1103515245 + 12345) & 32'h7FFF_FFFF;
                base_v = (c < 64) ? (200 + (c * 5) + r * 4) : (820 - ((c - 64) * 6) + r * 3);
                ring_v = (((rng >> 17) & 31) - 16);
                img_in[r][c] = clamp_int(base_v + ring_v, 0, 1023);
            end
        end
        sb_pri_cfg[0] = 20; sb_sec_cfg[0] = 4; // SB(0,0): cols 0..63
        sb_pri_cfg[1] = 12; sb_sec_cfg[1] = 8; // SB(0,1): cols 64..127
        sb_pri_cfg[2] = 0;  sb_sec_cfg[2] = 0;
        sb_pri_cfg[3] = 0;  sb_sec_cfg[3] = 0;
        run_and_verify("5_maxw_128x8_sbx", 128, 8, 1, 6, 0, -3, 10, -14,  4, -14, 34, 0, 0);

        // =====================================================================
        // TEST 6: Max-Height 16x128 Frame Crossing Internal 64x64 Border y=63|64
        // =====================================================================
        rng = 32'hFEDC_BA98;
        for (r = 0; r < 128; r = r + 1) begin
            for (c = 0; c < 16; c = c + 1) begin
                rng = (rng * 1103515245 + 12345) & 32'h7FFF_FFFF;
                base_v = (r < 64) ? (180 + (r * 6) + c * 5) : (860 - ((r - 64) * 5) - c * 4);
                ring_v = (((rng >> 17) & 31) - 16);
                img_in[r][c] = clamp_int(base_v + ring_v, 0, 1023);
            end
        end
        sb_pri_cfg[0] = 16; sb_sec_cfg[0] = 8; // SB(0,0): rows 0..63
        sb_pri_cfg[1] = 0;  sb_sec_cfg[1] = 0;
        sb_pri_cfg[2] = 28; sb_sec_cfg[2] = 4; // SB(1,0): rows 64..127
        sb_pri_cfg[3] = 0;  sb_sec_cfg[3] = 0;
        run_and_verify("6_maxh_16x128_sby", 16, 128, 1, 6, 0,  2, -8, 22, -4, 12, -16, 0, 0);

        // =====================================================================
        // TEST 7: Full 2x2-Superblock 80x72 Frame Crossing BOTH x=63|64 & y=63|64
        //   4 distinct per-64x64-SB CDEF configs + ringing + asymmetric Wiener
        // =====================================================================
        rng = 32'hCAFE_BABE;
        for (r = 0; r < 72; r = r + 1) begin
            for (c = 0; c < 80; c = c + 1) begin
                rng = (rng * 1103515245 + 12345) & 32'h7FFF_FFFF;
                if (r < 32 && c < 40)
                    base_v = 120 + (r * 4);
                else if (r >= 32 && r < 68 && c >= 20 && c < 72)
                    base_v = 860 - ((c - 20) * 6) + ((r - 32) * 3);
                else if ((r + c) > 100)
                    base_v = 960;
                else
                    base_v = 60;

                ring_v = (((r & 7) == 0 || (c & 7) == 0) ? 18 : -10)
                       + (((rng >> 17) & 31) - 16);
                img_in[r][c] = clamp_int(base_v + ring_v, 0, 1023);
            end
        end
        sb_pri_cfg[0] = 16; sb_sec_cfg[0] = 4; // SB(0,0)
        sb_pri_cfg[1] = 0;  sb_sec_cfg[1] = 8; // SB(0,1): pri==0 -> dir=0, sec active
        sb_pri_cfg[2] = 24; sb_sec_cfg[2] = 8; // SB(1,0)
        sb_pri_cfg[3] = 12; sb_sec_cfg[3] = 0; // SB(1,1): pri only, sec=0
        run_and_verify("7_2x2sb_80x72_full", 80, 72, 1, 5, 0, -3, 10, -14,  4, -14, 34, 0, 0);

        if (total_errors == 0) begin
            $display("PASS");
        end else begin
            $display("FAIL: total_errors = %0d", total_errors);
        end
        $finish;
    end
endmodule
