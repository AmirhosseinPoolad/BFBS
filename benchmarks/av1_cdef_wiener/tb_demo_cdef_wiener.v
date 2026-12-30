// =============================================================================
// tb_demo_cdef_wiener.v
// Visualizable demo for av1_cdef_wiener (128x128 10-bit luma, 2x2 superblocks).
// Generates a crisp 128x128 geometric/architectural scene containing strong
// edges at all 8 AV1 CDEF orientations (sunburst rays, concentric rings,
// architectural roof/pillars, diagonal grid), degrades it with realistic
// block-boundary Gibbs ringing + compression noise, runs av1_cdef_wiener in
// two passes (CDEF-only and full CDEF+Wiener), and writes:
//   - av1_clean.bmp, av1_noisy.bmp, av1_cdef.bmp, av1_cdef_wiener.bmp
//   - av1_dir_map.bmp (color-coded 8-direction map + orientation glyphs)
//   - av1_comparison_strip.bmp (5-panel 2x-upscaled comparison strip:
//     Clean | Ringing/Noisy | CDEF Only | CDEF+Wiener | 8-Dir Edge Map)
//
// Usage (from repo root):
//   iverilog -g2005 -o /tmp/demo_av1.vvp \
//     benchmarks/av1_cdef_wiener/tb_demo_cdef_wiener.v \
//     benchmarks/av1_cdef_wiener/av1_cdef_wiener.v
//   mkdir -p demos/av1_cdef_wiener
//   (cd demos/av1_cdef_wiener && vvp -n /tmp/demo_av1.vvp)
// =============================================================================
`timescale 1ns/1ps

module tb_demo_cdef_wiener;
    localparam PIX_W = 10;
    localparam TAP_W = 10;
    localparam W     = 128;
    localparam H     = 128;

    reg                    clk;
    reg                    rst_n;
    reg                    start;
    reg  [3:0]             frame_w_16;
    reg  [4:0]             frame_h_8;
    wire                   busy;
    wire                   done;

    reg                    in_wr_en;
    reg  [10:0]            in_wr_addr;
    reg  [8*PIX_W-1:0]     in_wr_data;

    reg                    cdef_sb_wr_en;
    reg  [1:0]             cdef_sb_wr_addr;
    reg                    cdef_use_sb_tbl;
    reg  [5:0]             cdef_pri_strength;
    reg  [4:0]             cdef_sec_strength;
    reg  [3:0]             cdef_damping;
    reg                    cdef_bypass;

    reg  signed [TAP_W-1:0] wiener_h0, wiener_h1, wiener_h2;
    reg  signed [TAP_W-1:0] wiener_v0, wiener_v1, wiener_v2;
    reg                     wiener_bypass;

    reg  [10:0]            out_rd_addr;
    wire [8*PIX_W-1:0]     out_rd_data;
    reg  [7:0]             dir_rd_addr;
    wire [2:0]             dir_rd_dir;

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

    // 10-bit frames
    integer img_clean  [0:H-1][0:W-1];
    integer img_noisy  [0:H-1][0:W-1];
    integer img_cdef   [0:H-1][0:W-1];
    integer img_wiener [0:H-1][0:W-1];
    integer blk_dir    [0:15][0:15];

    // RGB panels (0=Clean, 1=Noisy, 2=CDEF, 3=CDEF+Wiener, 4=DirMap)
    reg [7:0] pan_r [0:4][0:H-1][0:W-1];
    reg [7:0] pan_g [0:4][0:H-1][0:W-1];
    reg [7:0] pan_b [0:4][0:H-1][0:W-1];

    function integer clamp10;
        input integer v;
        begin
            if (v < 0) clamp10 = 0;
            else if (v > 1023) clamp10 = 1023;
            else clamp10 = v;
        end
    endfunction

    function [7:0] u10_to_u8;
        input integer v;
        integer t;
        begin
            t = (v + 2) >> 2;
            if (t < 0) t = 0;
            if (t > 255) t = 255;
            u10_to_u8 = t[7:0];
        end
    endfunction

    task write_le16;
        input integer fd_h;
        input [15:0] val;
        begin
            $fwrite(fd_h, "%c%c", val[7:0], val[15:8]);
        end
    endtask

    task write_le32;
        input integer fd_h;
        input [31:0] val;
        begin
            $fwrite(fd_h, "%c%c%c%c", val[7:0], val[15:8], val[23:16], val[31:24]);
        end
    endtask

    task write_panel_bmp;
        input [8*64-1:0] fname;
        input integer pid;
        integer fd, y, x;
        begin
            fd = $fopen(fname, "wb");
            $fwrite(fd, "BM");
            write_le32(fd, 32'd54 + W * H * 3);
            write_le16(fd, 16'd0);
            write_le16(fd, 16'd0);
            write_le32(fd, 32'd54);
            write_le32(fd, 32'd40);
            write_le32(fd, W);
            write_le32(fd, H);
            write_le16(fd, 16'd1);
            write_le16(fd, 16'd24);
            write_le32(fd, 32'd0);
            write_le32(fd, W * H * 3);
            write_le32(fd, 32'd2835);
            write_le32(fd, 32'd2835);
            write_le32(fd, 32'd0);
            write_le32(fd, 32'd0);
            for (y = H - 1; y >= 0; y = y - 1) begin
                for (x = 0; x < W; x = x + 1) begin
                    $fwrite(fd, "%c%c%c", pan_b[pid][y][x], pan_g[pid][y][x], pan_r[pid][y][x]);
                end
            end
            $fclose(fd);
        end
    endtask

    // 5-panel 2x-upscaled comparison strip: 5*256 + 6*8 = 1328 x 272
    task write_strip_bmp;
        integer fd, sy, sx, p, bx, px, py;
        integer W_TOT, H_TOT, img_sz;
        reg [7:0] r, g, b;
        begin
            W_TOT  = 5 * 256 + 6 * 8; // 1328
            H_TOT  = 256 + 2 * 8;     // 272
            img_sz = W_TOT * H_TOT * 3;
            fd = $fopen("av1_comparison_strip.bmp", "wb");
            $fwrite(fd, "BM");
            write_le32(fd, 32'd54 + img_sz);
            write_le16(fd, 16'd0);
            write_le16(fd, 16'd0);
            write_le32(fd, 32'd54);
            write_le32(fd, 32'd40);
            write_le32(fd, W_TOT);
            write_le32(fd, H_TOT);
            write_le16(fd, 16'd1);
            write_le16(fd, 16'd24);
            write_le32(fd, 32'd0);
            write_le32(fd, img_sz);
            write_le32(fd, 32'd2835);
            write_le32(fd, 32'd2835);
            write_le32(fd, 32'd0);
            write_le32(fd, 32'd0);
            for (sy = H_TOT - 1; sy >= 0; sy = sy - 1) begin
                for (sx = 0; sx < W_TOT; sx = sx + 1) begin
                    r = 8'd24; g = 8'd28; b = 8'd38;
                    if (sy >= 8 && sy < 264) begin
                        py = (sy - 8) >> 1;
                        for (p = 0; p < 5; p = p + 1) begin
                            bx = 8 + p * (256 + 8);
                            if (sx >= bx && sx < bx + 256) begin
                                px = (sx - bx) >> 1;
                                r  = pan_r[p][py][px];
                                g  = pan_g[p][py][px];
                                b  = pan_b[p][py][px];
                            end
                        end
                    end
                    $fwrite(fd, "%c%c%c", b, g, r);
                end
            end
            $fclose(fd);
        end
    endtask

    task run_av1_pass;
        input integer pass_wiener_byp;
        input integer pri_s, sec_s, damp;
        input integer h0_i, h1_i, h2_i, v0_i, v1_i, v2_i;
        input integer out_panel_id;
        integer r, oc, l, c, by, bx, cyc;
        reg [8*PIX_W-1:0] pack8;
        reg [PIX_W-1:0]   rd_p;
        real mse, diff, psnr;
        begin
            // Load 128x128 noisy frame (8 pixels/cycle)
            for (r = 0; r < H; r = r + 1) begin
                for (oc = 0; oc < 16; oc = oc + 1) begin
                    for (l = 0; l < 8; l = l + 1)
                        pack8[l*PIX_W +: PIX_W] = img_noisy[r][oc*8 + l][9:0];
                    @(negedge clk);
                    in_wr_en   = 1'b1;
                    in_wr_addr = {r[6:0], oc[3:0]};
                    in_wr_data = pack8;
                    @(posedge clk);
                end
            end
            @(negedge clk);
            in_wr_en = 1'b0;

            // Program per-64x64-superblock CDEF strength table (2x2 superblocks)
            for (by = 0; by < 4; by = by + 1) begin
                @(negedge clk);
                cdef_sb_wr_en     = 1'b1;
                cdef_sb_wr_addr   = by[1:0];
                cdef_pri_strength = pri_s[5:0];
                cdef_sec_strength = sec_s[4:0];
                @(posedge clk);
            end
            @(negedge clk);
            cdef_sb_wr_en = 1'b0;

            // Configure and start
            frame_w_16        = 4'd8;   // 128
            frame_h_8         = 5'd16;  // 128
            cdef_use_sb_tbl   = 1'b1;
            cdef_pri_strength = pri_s[5:0];
            cdef_sec_strength = sec_s[4:0];
            cdef_damping      = damp[3:0];
            cdef_bypass       = 1'b0;
            wiener_h0         = h0_i[TAP_W-1:0];
            wiener_h1         = h1_i[TAP_W-1:0];
            wiener_h2         = h2_i[TAP_W-1:0];
            wiener_v0         = v0_i[TAP_W-1:0];
            wiener_v1         = v1_i[TAP_W-1:0];
            wiener_v2         = v2_i[TAP_W-1:0];
            wiener_bypass     = pass_wiener_byp[0];
            start             = 1'b1;
            @(posedge clk);
            @(negedge clk);
            start             = 1'b0;

            cyc = 0;
            while (!done && cyc < 50000) begin
                @(posedge clk);
                cyc = cyc + 1;
            end

            // Read 16x16 per-8x8-block directions
            for (by = 0; by < 16; by = by + 1) begin
                for (bx = 0; bx < 16; bx = bx + 1) begin
                    @(negedge clk);
                    dir_rd_addr = {by[3:0], bx[3:0]};
                    @(posedge clk);
                    #1;
                    blk_dir[by][bx] = dir_rd_dir;
                end
            end

            // Readback 128x128 restored frame
            mse = 0.0;
            for (r = 0; r < H; r = r + 1) begin
                for (oc = 0; oc < 16; oc = oc + 1) begin
                    @(negedge clk);
                    out_rd_addr = {r[6:0], oc[3:0]};
                    @(posedge clk);
                    #1;
                    for (l = 0; l < 8; l = l + 1) begin
                        c    = oc * 8 + l;
                        rd_p = out_rd_data[l*PIX_W +: PIX_W];
                        if (out_panel_id == 2) img_cdef[r][c]   = rd_p;
                        else                   img_wiener[r][c] = rd_p;
                        pan_r[out_panel_id][r][c] = u10_to_u8(rd_p);
                        pan_g[out_panel_id][r][c] = u10_to_u8(rd_p);
                        pan_b[out_panel_id][r][c] = u10_to_u8(rd_p);
                        diff = ($itor(rd_p) - $itor(img_clean[r][c])) / 1023.0;
                        mse  = mse + diff * diff;
                    end
                end
            end
            mse  = mse / (W * H);
            psnr = (mse > 1e-12) ? (-10.0 * $log10(mse)) : 99.9;
            $display("AV1 pass (wiener_byp=%0d): cycles=%0d PSNR=%5.2f dB",
                     pass_wiener_byp, cyc, psnr);
        end
    endtask

    // Build vivid color-coded 8-direction edge map with crisp orientation lines
    task build_dir_map_panel;
        integer by, bx, lr, lc, y, x, d, on_line;
        reg [7:0] cr, cg, cb;
        integer luma_mod;
        integer dir_hist [0:7];
        begin
            for (d = 0; d < 8; d = d + 1) dir_hist[d] = 0;
            for (by = 0; by < 16; by = by + 1) begin
                for (bx = 0; bx < 16; bx = bx + 1) begin
                    d = blk_dir[by][bx];
                    dir_hist[d] = dir_hist[d] + 1;
                    // Distinct HSV-like 8-direction palette (45, 26.6, 0, -26.6, -45, -63.4, 90, 63.4 deg)
                    case (d)
                        0: begin cr = 8'd240; cg = 8'd65;  cb = 8'd65;  end // Red     (45 deg /)
                        1: begin cr = 8'd245; cg = 8'd155; cb = 8'd45;  end // Orange  (26.6 deg)
                        2: begin cr = 8'd245; cg = 8'd225; cb = 8'd55;  end // Yellow  (0 deg -)
                        3: begin cr = 8'd80;  cg = 8'd215; cb = 8'd95;  end // Green   (-26.6 deg)
                        4: begin cr = 8'd45;  cg = 8'd210; cb = 8'd215; end // Cyan    (-45 deg \)
                        5: begin cr = 8'd65;  cg = 8'd135; cb = 8'd245; end // Blue    (-63.4 deg)
                        6: begin cr = 8'd155; cg = 8'd85;  cb = 8'd245; end // Purple  (90 deg |)
                        default: begin cr = 8'd235; cg = 8'd75; cb = 8'd190; end // Magenta (63.4 deg)
                    endcase

                    for (lr = 0; lr < 8; lr = lr + 1) begin
                        for (lc = 0; lc < 8; lc = lc + 1) begin
                            y = by * 8 + lr;
                            x = bx * 8 + lc;
                            // Draw crisp white directional stroke across center of each 8x8 block
                            on_line = 0;
                            case (d)
                                0: on_line = ((lr + lc) == 7);                    // 45 deg (/)
                                1: on_line = ((lr - 3) == -((lc - 3) / 2));       // 26.6 deg
                                2: on_line = (lr == 3 || lr == 4);                // 0 deg (-)
                                3: on_line = ((lr - 3) == ((lc - 3) / 2));        // -26.6 deg
                                4: on_line = (lr == lc);                          // -45 deg (\)
                                5: on_line = ((lc - 3) == ((lr - 3) / 2));        // -63.4 deg
                                6: on_line = (lc == 3 || lc == 4);                // 90 deg (|)
                                7: on_line = ((lc - 3) == -((lr - 3) / 2));       // 63.4 deg
                            endcase
                            if (lr == 0 || lc == 0) begin
                                // Subtle 8x8 grid boundary
                                pan_r[4][y][x] = cr >> 2;
                                pan_g[4][y][x] = cg >> 2;
                                pan_b[4][y][x] = cb >> 2;
                            end else if (on_line && lr >= 1 && lr <= 6 && lc >= 1 && lc <= 6) begin
                                pan_r[4][y][x] = 8'd255;
                                pan_g[4][y][x] = 8'd255;
                                pan_b[4][y][x] = 8'd255;
                            end else begin
                                // Blend color with RTL-restored luma (never ground truth)
                                luma_mod = 45 + (img_wiener[y][x] >> 4); // 45..108%
                                pan_r[4][y][x] = ((cr * luma_mod) / 128 > 255) ? 8'd255 : (cr * luma_mod) / 128;
                                pan_g[4][y][x] = ((cg * luma_mod) / 128 > 255) ? 8'd255 : (cg * luma_mod) / 128;
                                pan_b[4][y][x] = ((cb * luma_mod) / 128 > 255) ? 8'd255 : (cb * luma_mod) / 128;
                            end
                        end
                    end
                end
            end
            $display("CDEF 8-direction histogram: d0=%0d d1=%0d d2=%0d d3=%0d d4=%0d d5=%0d d6=%0d d7=%0d",
                     dir_hist[0], dir_hist[1], dir_hist[2], dir_hist[3],
                     dir_hist[4], dir_hist[5], dir_hist[6], dir_hist[7]);
        end
    endtask

    integer y, x, val, ring, edge_mag, gx, gy, n_val;
    integer rng_s;
    real dx, dy, rad, theta, s_ring, mse_n, diff_n, psnr_n;

    initial begin
        rst_n = 1'b0; start = 1'b0; frame_w_16 = 4'd8; frame_h_8 = 5'd16;
        in_wr_en = 1'b0; in_wr_addr = 11'd0; in_wr_data = {(8*PIX_W){1'b0}};
        cdef_sb_wr_en = 1'b0; cdef_sb_wr_addr = 2'd0; cdef_use_sb_tbl = 1'b0;
        cdef_pri_strength = 6'd0; cdef_sec_strength = 5'd0; cdef_damping = 4'd6;
        cdef_bypass = 1'b0; wiener_bypass = 1'b0;
        wiener_h0 = 10'sd0; wiener_h1 = 10'sd0; wiener_h2 = 10'sd0;
        wiener_v0 = 10'sd0; wiener_v1 = 10'sd0; wiener_v2 = 10'sd0;
        out_rd_addr = 11'd0; dir_rd_addr = 8'd0;

        repeat (5) @(posedge clk);
        @(negedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);

        // 1. Generate a crisp 128x128 architectural/geometric scene with edges at all 8 angles
        //    - Top-left: concentric circular rings (sweeps continuously through all 8 angles!)
        //    - Top-right: 16-spoke sunburst dial (hits all 8 AV1 directions cleanly)
        //    - Bottom-left: architectural temple facade (crisp vertical pillars + pitched roof + horizontal steps)
        //    - Bottom-right: sharp diagonal chevron & rotated diamond on smooth gradient
        for (y = 0; y < H; y = y + 1) begin
            for (x = 0; x < W; x = x + 1) begin
                // Smooth sky/backdrop gradient
                val = 160 + (y * 2);

                if (x < 64 && y < 64) begin
                    // Concentric target rings centered at (32, 32)
                    dx  = x - 31.5;
                    dy  = y - 31.5;
                    rad = $sqrt(dx * dx + dy * dy);
                    if (rad < 29.0) begin
                        if (((($rtoi(rad) / 5) & 1) == 0))
                            val = 860;
                        else
                            val = 140;
                    end else begin
                        val = 210 + y;
                    end
                end else if (x >= 64 && y < 64) begin
                    // Sunburst / Siemens star centered at (96, 32)
                    dx    = x - 95.5;
                    dy    = y - 31.5;
                    rad   = $sqrt(dx * dx + dy * dy);
                    theta = $atan2(dy, dx);
                    if (rad < 28.0 && rad > 4.0) begin
                        if ($sin(8.0 * theta) >= 0.0)
                            val = 880;
                        else
                            val = 120;
                    end else if (rad <= 4.0) begin
                        val = 920;
                    end else begin
                        val = 190 + (x - 64) * 2;
                    end
                end else if (x < 64 && y >= 64) begin
                    // Architectural pavilion: pitched roof (26.6 deg), entablature (0 deg), vertical pillars (90 deg)
                    val = 180 + (y - 64) * 2;
                    // Pitched triangular pediment roof
                    if (y >= 72 && y < 86) begin
                        if ((x >= (32 - (y - 72) * 2)) && (x <= (32 + (y - 72) * 2)))
                            val = 820;
                    end
                    // Horizontal roof beam & base steps
                    if (y >= 86 && y < 91 && x >= 6 && x <= 58) val = 900;
                    if (y >= 116 && y < 122 && x >= 6 && x <= 58) val = 780;
                    // 4 crisp vertical pillars
                    if (y >= 91 && y < 116) begin
                        if ((x >= 10 && x <= 15) || (x >= 23 && x <= 28) ||
                            (x >= 36 && x <= 41) || (x >= 49 && x <= 54))
                            val = 840 - ((x & 3) * 18);
                    end
                end else begin
                    // Bottom-right: bold 45-deg & -45-deg diamond + chevrons
                    dx = x - 95.5;
                    dy = y - 95.5;
                    if ((((dx < 0 ? -dx : dx) + (dy < 0 ? -dy : dy)) < 25.0) &&
                        (((dx < 0 ? -dx : dx) + (dy < 0 ? -dy : dy)) > 14.0))
                        val = 870;
                    else if (((dx < 0 ? -dx : dx) + (dy < 0 ? -dy : dy)) <= 8.0)
                        val = 910;
                    else if ((((x + y) / 8) & 1) == 0 && (x > 68 && y > 68 && x < 124 && y < 124))
                        val = 340;
                    else
                        val = 170;
                end

                img_clean[y][x] = clamp10(val);
                pan_r[0][y][x]  = u10_to_u8(img_clean[y][x]);
                pan_g[0][y][x]  = u10_to_u8(img_clean[y][x]);
                pan_b[0][y][x]  = u10_to_u8(img_clean[y][x]);
            end
        end

        // 2. Synthesize realistic AV1/HEVC DCT compression degradation:
        //    - Mild high-frequency transform quantization softening ([1, 6, 1]/8 separable)
        //    - Gibbs ringing halo near strong edges (oscillating +/-40..60 luma)
        //    - 8x8 transform block DC step + additive quantization noise
        rng_s = 32'h13579BDF;
        mse_n = 0.0;
        for (y = 0; y < H; y = y + 1) begin
            for (x = 0; x < W; x = x + 1) begin : gen_deg
                integer xm1, xp1, ym1, yp1, blur_v;
                xm1 = (x > 0) ? (x - 1) : 0;
                xp1 = (x < W - 1) ? (x + 1) : (W - 1);
                ym1 = (y > 0) ? (y - 1) : 0;
                yp1 = (y < H - 1) ? (y + 1) : (H - 1);
                // Mild separable [1, 6, 1]/8 x [1, 6, 1]/8 low-pass quantization blur
                blur_v = (  img_clean[ym1][xm1] + 6*img_clean[ym1][x] + img_clean[ym1][xp1]
                          + 6*img_clean[y][xm1] + 36*img_clean[y][x]  + 6*img_clean[y][xp1]
                          + img_clean[yp1][xm1] + 6*img_clean[yp1][x] + img_clean[yp1][xp1] + 32) >> 6;

                // Local edge strength via 2-pixel finite difference
                gx = (x >= 2 && x < W - 2) ? (img_clean[y][x+2] - img_clean[y][x-2]) : 0;
                gy = (y >= 2 && y < H - 2) ? (img_clean[y+2][x] - img_clean[y-2][x]) : 0;
                if (gx < 0) gx = -gx;
                if (gy < 0) gy = -gy;
                edge_mag = (gx > gy) ? gx : gy;

                // Gibbs ringing ripple in neighborhood of high-contrast edges
                s_ring = $sin(1.85 * x + 0.35 * y) * $cos(1.75 * y - 0.35 * x);
                ring   = $rtoi((edge_mag > 120 ? 58.0 : 12.0) * s_ring);

                // Deterministic pseudo-Gaussian quantization noise (sum of 2 uniforms)
                rng_s = rng_s * 1103515245 + 12345;
                n_val = ((rng_s >> 16) & 63) - 32;
                rng_s = rng_s * 1103515245 + 12345;
                n_val = (n_val + (((rng_s >> 16) & 63) - 32)) / 2;

                // 8x8 block DC quantization offset (+/-8)
                val = blur_v + ring + n_val + ((((x >> 3) ^ (y >> 3)) & 1) ? 8 : -8);
                img_noisy[y][x] = clamp10(val);

                pan_r[1][y][x] = u10_to_u8(img_noisy[y][x]);
                pan_g[1][y][x] = u10_to_u8(img_noisy[y][x]);
                pan_b[1][y][x] = u10_to_u8(img_noisy[y][x]);

                diff_n = ($itor(img_noisy[y][x]) - $itor(img_clean[y][x])) / 1023.0;
                mse_n  = mse_n + diff_n * diff_n;
            end
        end
        mse_n  = mse_n / (W * H);
        psnr_n = -10.0 * $log10(mse_n);
        $display("Noisy/ringing 128x128 input: PSNR=%5.2f dB", psnr_n);

        // 3. Pass 1: CDEF Only (10-bit pri=48, sec=16, damping=6, wiener_bypass=1)
        run_av1_pass(1, 48, 16, 6,  0, 0, 0,  0, 0, 0,  2);

        // 4. Pass 2: Full CDEF + 7x7 Symmetric Wiener Restoration
        //    AV1 sharpening/de-ringing Wiener kernel [1, -3, -15, 162, -15, -3, 1] / 128
        //    (inverts the transform high-frequency attenuation while preserving CDEF denoising!)
        run_av1_pass(0, 48, 16, 6,  1, -3, -15,  1, -3, -15,  3);

        // 5. Render color-coded 8-direction edge map
        build_dir_map_panel();

        // 6. Write all individual BMPs + 5-panel 2x comparison strip
        write_panel_bmp("av1_clean.bmp",       0);
        write_panel_bmp("av1_noisy.bmp",       1);
        write_panel_bmp("av1_cdef.bmp",        2);
        write_panel_bmp("av1_cdef_wiener.bmp", 3);
        write_panel_bmp("av1_dir_map.bmp",     4);
        write_strip_bmp();

        $display("PASS: Wrote av1_clean..av1_dir_map.bmp and av1_comparison_strip.bmp");
        $finish;
    end
endmodule
