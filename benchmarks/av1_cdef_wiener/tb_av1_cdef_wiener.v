// =============================================================================
// tb_av1_cdef_wiener.v
// Self-checking testbench for av1_cdef_wiener with an independent software-style
// bit-exact AV1 (Section 7.15 CDEF + Section 7.17.4 10-bit Wiener) golden model.
// Tests full default 64x64 superblock across:
//   1. Directional Edge Phantom (all 8 AV1 angles across 64 blocks) + CDEF + Wiener
//   2. Bypass Isolation Tests (both bypassed, CDEF-only, Wiener-only)
//   3. Full Random + Ringing-Artifact 64x64 Superblock (active CDEF + asymmetric Wiener)
// =============================================================================

`timescale 1ns/1ps

module tb_av1_cdef_wiener;

    localparam PIX_W = 10;
    localparam TAP_W = 10;

    reg                     clk;
    reg                     rst_n;
    reg                     start;
    wire                    busy;
    wire                    done;

    reg                     in_wr_en;
    reg  [11:0]             in_wr_addr;
    reg  [PIX_W-1:0]        in_wr_data;

    reg  [5:0]              cdef_pri_strength;
    reg  [4:0]              cdef_sec_strength;
    reg  [3:0]              cdef_damping;
    reg                     cdef_bypass;

    reg  signed [TAP_W-1:0] wiener_h0, wiener_h1, wiener_h2;
    reg  signed [TAP_W-1:0] wiener_v0, wiener_v1, wiener_v2;
    reg                     wiener_bypass;

    reg  [11:0]             out_rd_addr;
    wire [PIX_W-1:0]        out_rd_data;

    reg  [5:0]              dir_rd_addr;
    wire [2:0]              dir_rd_dir;

    av1_cdef_wiener #(
        .PIX_W(PIX_W),
        .TAP_W(TAP_W)
    ) dut (
        .clk               (clk),
        .rst_n             (rst_n),
        .start             (start),
        .busy              (busy),
        .done              (done),
        .in_wr_en          (in_wr_en),
        .in_wr_addr        (in_wr_addr),
        .in_wr_data        (in_wr_data),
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
    // Software-Style Golden Reference Buffers & AV1 Spec Functions
    // -------------------------------------------------------------------------
    integer img_in    [0:63][0:63];
    integer img_cdef  [0:63][0:63];
    integer img_inter [0:63][0:63];
    integer img_gold  [0:63][0:63];
    integer gold_dir  [0:7][0:7];
    integer gold_var  [0:7][0:7];

    function integer clamp_int;
        input integer val, lo, hi;
        begin
            if (val < lo)      clamp_int = lo;
            else if (val > hi) clamp_int = hi;
            else               clamp_int = val;
        end
    endfunction

    function integer get_msb;
        input integer v;
        integer b;
        begin
            get_msb = 0;
            for (b = 0; b < 31; b = b + 1) begin
                if ((v >> b) & 1) get_msb = b;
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
                shift = damping - get_msb(strength);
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

    // Independent AV1 Golden Model (Section 7.15 + Section 7.17.4)
    task compute_golden;
        input integer pri_str;
        input integer sec_str;
        input integer damp;
        input integer c_byp;
        input integer h0_i, h1_i, h2_i;
        input integer v0_i, v1_i, v2_i;
        input integer w_byp;

        integer by, bx, r, c, d, k;
        integer partial [0:7][0:14];
        integer cost    [0:7];
        integer div_tbl [1:8];
        integer px, x, best_d, best_c, v_val, vs, vi, eff_pri;
        integer p_taps0, p_taps1, s_taps0, s_taps1;
        integer gy, gx, cy, cx, sum, mn, mx, nb, d_s1, d_s2, dy, dx, delta, out_p;
        integer h3_i, v3_i, acc, h_k [0:6], v_k [0:6], t;
        begin
            div_tbl[1] = 840; div_tbl[2] = 420; div_tbl[3] = 280; div_tbl[4] = 210;
            div_tbl[5] = 168; div_tbl[6] = 140; div_tbl[7] = 120; div_tbl[8] = 105;

            // --- Stage 1 & 2: AV1 CDEF per 8x8 block ---
            for (by = 0; by < 8; by = by + 1) begin
                for (bx = 0; bx < 8; bx = bx + 1) begin
                    // Clear partial sums
                    for (d = 0; d < 8; d = d + 1)
                        for (k = 0; k < 15; k = k + 1)
                            partial[d][k] = 0;

                    // Accumulate partial sums across 8x8 block
                    for (r = 0; r < 8; r = r + 1) begin
                        for (c = 0; c < 8; c = c + 1) begin
                            px = img_in[by*8 + r][bx*8 + c];
                            x = (px >> 2) - 128;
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

                    // Exact AV1 directional costs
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

                    // Argmax (strict > so smallest index wins ties)
                    best_d = 0;
                    best_c = cost[0];
                    for (d = 1; d < 8; d = d + 1) begin
                        if (cost[d] > best_c) begin
                            best_c = cost[d];
                            best_d = d;
                        end
                    end
                    v_val = (best_c - cost[best_d ^ 4]) >> 10;
                    gold_dir[by][bx] = best_d;
                    gold_var[by][bx] = v_val;

                    // AV1 adjust_strength
                    vs = v_val >> 6;
                    if (vs == 0) begin
                        eff_pri = 0;
                    end else begin
                        vi = get_msb(vs);
                        if (vi > 12) vi = 12;
                        eff_pri = (pri_str * (4 + vi) + 8) >> 4;
                    end

                    p_taps0 = (eff_pri & 1) ? 3 : 4;
                    p_taps1 = (eff_pri & 1) ? 3 : 2;
                    s_taps0 = 2;
                    s_taps1 = 1;
                    d_s1 = (best_d + 2) & 7;
                    d_s2 = (best_d + 6) & 7;

                    // Filter all 64 pixels of 8x8 block
                    for (r = 0; r < 8; r = r + 1) begin
                        for (c = 0; c < 8; c = c + 1) begin
                            gy = by*8 + r;
                            gx = bx*8 + c;
                            px = img_in[gy][gx];
                            if (c_byp) begin
                                img_cdef[gy][gx] = px;
                            end else begin
                                sum = 0;
                                mn = px;
                                mx = px;
                                for (k = 0; k < 2; k = k + 1) begin
                                    // Primary + and -
                                    dy = cdef_dy(best_d, k); dx = cdef_dx(best_d, k);
                                    nb = img_in[clamp_int(gy + dy, 0, 63)][clamp_int(gx + dx, 0, 63)];
                                    sum = sum + ((k == 0) ? p_taps0 : p_taps1) * av1_constrain(nb - px, eff_pri, damp);
                                    if (nb < mn) mn = nb; if (nb > mx) mx = nb;

                                    nb = img_in[clamp_int(gy - dy, 0, 63)][clamp_int(gx - dx, 0, 63)];
                                    sum = sum + ((k == 0) ? p_taps0 : p_taps1) * av1_constrain(nb - px, eff_pri, damp);
                                    if (nb < mn) mn = nb; if (nb > mx) mx = nb;

                                    // Secondary dir+2
                                    dy = cdef_dy(d_s1, k); dx = cdef_dx(d_s1, k);
                                    nb = img_in[clamp_int(gy + dy, 0, 63)][clamp_int(gx + dx, 0, 63)];
                                    sum = sum + ((k == 0) ? s_taps0 : s_taps1) * av1_constrain(nb - px, sec_str, damp);
                                    if (nb < mn) mn = nb; if (nb > mx) mx = nb;

                                    nb = img_in[clamp_int(gy - dy, 0, 63)][clamp_int(gx - dx, 0, 63)];
                                    sum = sum + ((k == 0) ? s_taps0 : s_taps1) * av1_constrain(nb - px, sec_str, damp);
                                    if (nb < mn) mn = nb; if (nb > mx) mx = nb;

                                    // Secondary dir+6
                                    dy = cdef_dy(d_s2, k); dx = cdef_dx(d_s2, k);
                                    nb = img_in[clamp_int(gy + dy, 0, 63)][clamp_int(gx + dx, 0, 63)];
                                    sum = sum + ((k == 0) ? s_taps0 : s_taps1) * av1_constrain(nb - px, sec_str, damp);
                                    if (nb < mn) mn = nb; if (nb > mx) mx = nb;

                                    nb = img_in[clamp_int(gy - dy, 0, 63)][clamp_int(gx - dx, 0, 63)];
                                    sum = sum + ((k == 0) ? s_taps0 : s_taps1) * av1_constrain(nb - px, sec_str, damp);
                                    if (nb < mn) mn = nb; if (nb > mx) mx = nb;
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

            // --- Stage 3: AV1 7x7 Separable Symmetric Wiener Filter ---
            if (w_byp) begin
                for (r = 0; r < 64; r = r + 1)
                    for (c = 0; c < 64; c = c + 1)
                        img_gold[r][c] = img_cdef[r][c];
            end else begin
                h3_i = 128 - 2 * (h0_i + h1_i + h2_i);
                v3_i = 128 - 2 * (v0_i + v1_i + v2_i);
                h_k[0] = h0_i; h_k[1] = h1_i; h_k[2] = h2_i; h_k[3] = h3_i;
                h_k[4] = h2_i; h_k[5] = h1_i; h_k[6] = h0_i;
                v_k[0] = v0_i; v_k[1] = v1_i; v_k[2] = v2_i; v_k[3] = v3_i;
                v_k[4] = v2_i; v_k[5] = v1_i; v_k[6] = v0_i;

                // Horizontal pass (round_bits_h = 3, 16-bit signed intermediate)
                for (r = 0; r < 64; r = r + 1) begin
                    for (c = 0; c < 64; c = c + 1) begin
                        acc = 0;
                        for (t = 0; t < 7; t = t + 1) begin
                            cx = clamp_int(c + t - 3, 0, 63);
                            acc = acc + h_k[t] * img_cdef[r][cx];
                        end
                        img_inter[r][c] = clamp_int($signed(acc + 4) >>> 3, -32768, 32767);
                    end
                end

                // Vertical pass (round_bits_v = 11, 10-bit unsigned clamp [0..1023])
                for (r = 0; r < 64; r = r + 1) begin
                    for (c = 0; c < 64; c = c + 1) begin
                        acc = 0;
                        for (t = 0; t < 7; t = t + 1) begin
                            cy = clamp_int(r + t - 3, 0, 63);
                            acc = acc + v_k[t] * img_inter[cy][c];
                        end
                        img_gold[r][c] = clamp_int($signed(acc + 1024) >>> 11, 0, 1023);
                    end
                end
            end
        end
    endtask

    // -------------------------------------------------------------------------
    // Hardware Driver & Bit-Exact Verifier Task
    // -------------------------------------------------------------------------
    integer total_errors;

    task run_and_verify;
        input [255:0] test_name;
        input integer pri_str;
        input integer sec_str;
        input integer damp;
        input integer c_byp;
        input integer h0_i, h1_i, h2_i;
        input integer v0_i, v1_i, v2_i;
        input integer w_byp;
        input integer check_expected_dirs;

        integer r, c, by, bx, errs, dir_errs, diff_from_in, timeout_cnt, exp_d;
        begin
            // Compute independent golden reference
            compute_golden(pri_str, sec_str, damp, c_byp, h0_i, h1_i, h2_i, v0_i, v1_i, v2_i, w_byp);

            // Load 64x64 frame into DUT
            @(negedge clk);
            for (r = 0; r < 64; r = r + 1) begin
                for (c = 0; c < 64; c = c + 1) begin
                    in_wr_en   = 1'b1;
                    in_wr_addr = {r[5:0], c[5:0]};
                    in_wr_data = img_in[r][c][9:0];
                    @(negedge clk);
                end
            end
            in_wr_en = 1'b0;

            // Configure & launch
            cdef_pri_strength = pri_str[5:0];
            cdef_sec_strength = sec_str[4:0];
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
            while (!done && timeout_cnt < 20000) begin
                @(negedge clk);
                timeout_cnt = timeout_cnt + 1;
            end
            if (!done) begin
                $display("FAIL [%0s]: timeout waiting for done!", test_name);
                $finish;
            end

            // Verify all 64 detected directions
            dir_errs = 0;
            for (by = 0; by < 8; by = by + 1) begin
                for (bx = 0; bx < 8; bx = bx + 1) begin
                    dir_rd_addr = {by[2:0], bx[2:0]};
                    @(posedge clk);
                    #1;
                    if (dir_rd_dir !== gold_dir[by][bx][2:0]) begin
                        if (dir_errs < 8)
                            $display("FAIL [%0s] dir(%0d,%0d): got %0d, expected %0d",
                                     test_name, by, bx, dir_rd_dir, gold_dir[by][bx]);
                        dir_errs = dir_errs + 1;
                    end
                    if (check_expected_dirs) begin
                        exp_d = (by + bx) & 7;
                        if (dir_rd_dir !== exp_d[2:0]) begin
                            if (dir_errs < 8)
                                $display("FAIL [%0s] phantom angle(%0d,%0d): got %0d, expected stripe dir %0d",
                                         test_name, by, bx, dir_rd_dir, exp_d);
                            dir_errs = dir_errs + 1;
                        end
                    end
                end
            end

            // Verify all 4,096 restored output pixels bit-exactly
            errs = 0;
            diff_from_in = 0;
            for (r = 0; r < 64; r = r + 1) begin
                for (c = 0; c < 64; c = c + 1) begin
                    out_rd_addr = {r[5:0], c[5:0]};
                    @(posedge clk);
                    #1;
                    if (out_rd_data !== img_gold[r][c][9:0]) begin
                        if (errs < 10)
                            $display("FAIL [%0s] pix(%0d,%0d): got %0d, expected %0d (in=%0d, cdef=%0d)",
                                     test_name, r, c, out_rd_data, img_gold[r][c], img_in[r][c], img_cdef[r][c]);
                        errs = errs + 1;
                    end
                    if (out_rd_data != img_in[r][c][9:0])
                        diff_from_in = diff_from_in + 1;
                end
            end

            if ((!c_byp || !w_byp) && diff_from_in == 0) begin
                $display("FAIL [%0s]: output identical to input despite active filters!", test_name);
                errs = errs + 1;
            end

            total_errors = total_errors + errs + dir_errs;
            $display("TEST [%0s]: cycles=%0d, dir_errs=%0d, pix_errs=%0d, modified_pix=%0d/4096",
                     test_name, timeout_cnt, dir_errs, errs, diff_from_in);
        end
    endtask

    // -------------------------------------------------------------------------
    // Main Test Sequence
    // -------------------------------------------------------------------------
    integer r, c, by, bx, d_pat, ph, rng, base_v, ring_v;

    initial begin
        total_errors      = 0;
        rst_n             = 1'b0;
        start             = 1'b0;
        in_wr_en          = 1'b0;
        in_wr_addr        = 12'd0;
        in_wr_data        = 10'd0;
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
        out_rd_addr       = 12'd0;
        dir_rd_addr       = 6'd0;

        repeat (5) @(negedge clk);
        rst_n = 1'b1;
        repeat (2) @(negedge clk);

        // =====================================================================
        // TEST 1: Directional Edge Phantom (all 8 AV1 angles across 8x8 blocks)
        // =====================================================================
        for (by = 0; by < 8; by = by + 1) begin
            for (bx = 0; bx < 8; bx = bx + 1) begin
                d_pat = (by + bx) & 7;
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
                        // High-contrast 2-pixel-period directional stripes + subtle 10-bit variation
                        img_in[by*8 + r][bx*8 + c] = ((ph & 2) ? 780 : 240) + ((r + c) & 7);
                    end
                end
            end
        end
        run_and_verify("1_dir_phantom_full", 12, 4, 5, 0,  2, -8, 22,  1, -6, 18, 0, 1);

        // =====================================================================
        // TEST 2: Bypass Isolation Tests (Full 0..1023 dynamic range & corners)
        // =====================================================================
        rng = 32'h1357_9BDF;
        for (r = 0; r < 64; r = r + 1) begin
            for (c = 0; c < 64; c = c + 1) begin
                rng = (rng * 1103515245 + 12345) & 32'h7FFF_FFFF;
                if ((r == 0 || r == 63) && (c == 0 || c == 63))
                    img_in[r][c] = ((r + c) == 0) ? 0 : 1023;
                else
                    img_in[r][c] = (rng >> 16) & 1023;
            end
        end
        // 2a: Both bypassed -> bit-exact identity
        run_and_verify("2a_both_bypass",     12, 4, 5, 1, -4, 12, -16,  5, -18, 38, 1, 0);
        // 2b: CDEF-only (odd+even eff_pri_strength exercising {4,2} & {3,3} taps)
        run_and_verify("2b_cdef_only",       15, 6, 6, 0,  0,  0,   0,  0,   0,  0, 1, 0);
        // 2c: Wiener-only (sharpening/asymmetric H & V taps + border clamping)
        run_and_verify("2c_wiener_only",      0, 0, 5, 1, -4, 12, -16,  5, -18, 38, 0, 0);

        // =====================================================================
        // TEST 3: Full Random + Ringing-Artifact 64x64 Superblock
        //         Active CDEF (pri=8, sec=4, damp=5) + Asymmetric H/V Wiener
        // =====================================================================
        rng = 32'hCAFE_BABE;
        for (r = 0; r < 64; r = r + 1) begin
            for (c = 0; c < 64; c = c + 1) begin
                rng = (rng * 1103515245 + 12345) & 32'h7FFF_FFFF;
                // Sharp geometric foreground/background + ringing ripples near edges + noise
                if (r < 24 && c < 32)
                    base_v = 120 + (r * 4);
                else if (r >= 24 && r < 48 && c >= 16 && c < 48)
                    base_v = 860 - ((c - 16) * 6);
                else if ((r + c) > 80)
                    base_v = 990;
                else
                    base_v = 40;

                // Synthetic DCT-like mosquito ringing near 8x8 transform boundaries
                ring_v = (((r & 7) == 0 || (c & 7) == 0) ? 18 : -10)
                       + (((rng >> 17) & 31) - 16);
                img_in[r][c] = clamp_int(base_v + ring_v, 0, 1023);
            end
        end
        run_and_verify("3_ringing_full_pipe", 8, 4, 5, 0, -3, 10, -14,  4, -14, 34, 0, 0);

        if (total_errors == 0) begin
            $display("PASS");
        end else begin
            $display("FAIL: total_errors = %0d", total_errors);
        end
        $finish;
    end
endmodule
