// =============================================================================
// tb_demo_stereo.sv
// Visualizable demo for census_stereo (128x96 rectified stereo pair, D=32).
// Generates a richly textured multi-depth 3D stereo scene:
//   - Textured far background wall (disparity d = 4)
//   - Mid-ground textured archway/platform (disparity d = 11)
//   - Near foreground textured sphere & floating prism (disparity d = 18..26)
//   - Plus a +18% brightness/exposure shift on the right camera to demonstrate
//     the 5x5 Census transform's radiometric invariance!
// Streams the stereo pair pixel-by-pixel through census_stereo.sv and writes:
//   - stereo_left.bmp, stereo_right.bmp, stereo_gt_disp.bmp,
//     stereo_rtl_disp_gray.bmp, stereo_rtl_disp_color.bmp
//   - stereo_strip.bmp (5-panel 2x-upscaled strip:
//     Left View | Right View (+18% gain) | Ground Truth | RTL Disparity (Gray) | RTL Disparity (Color))
//
// Usage (from repo root):
//   iverilog -g2012 -o /tmp/demo_stereo.vvp \
//     benchmarks/census_stereo/tb_demo_stereo.sv \
//     benchmarks/census_stereo/census_stereo.sv
//   mkdir -p demos/census_stereo
//   (cd demos/census_stereo && vvp -n /tmp/demo_stereo.vvp)
// =============================================================================
`timescale 1ns/1ps

module tb_demo_stereo;
    localparam int W = 128;
    localparam int H = 96;
    localparam int D = 32;

    logic       clk = 0, rst = 1, sof = 0;
    logic [7:0] lpix = 0, rpix = 0;
    logic       out_valid;
    logic [4:0] disp, cost;

    always #5 clk = ~clk;

    census_stereo #(.W(W), .D(D)) dut (
        .clk       (clk),
        .rst       (rst),
        .sof       (sof),
        .lpix      (lpix),
        .rpix      (rpix),
        .out_valid (out_valid),
        .disp      (disp),
        .cost      (cost)
    );

    logic [7:0] img_l     [0:H-1][0:W-1];
    logic [7:0] img_r     [0:H-1][0:W-1];
    int         gt_disp   [0:H-1][0:W-1];
    int         rtl_disp  [0:H-1][0:W-1];
    int         rtl_cost  [0:H-1][0:W-1];
    bit         rtl_valid [0:H-1][0:W-1];

    // RGB panels: 0=Left, 1=Right, 2=GT(color), 3=RTL(gray), 4=RTL(color)
    logic [7:0] pan_r [0:4][0:H-1][0:W-1];
    logic [7:0] pan_g [0:4][0:H-1][0:W-1];
    logic [7:0] pan_b [0:4][0:H-1][0:W-1];

    int ox = 4 + D - 1, oy = 4, nout = 0;

    always @(posedge clk) begin
        #1;
        if (out_valid) begin
            int cx, cy;
            cx = ox - 2;
            cy = oy - 2;
            if (cy >= 0 && cy < H && cx >= 0 && cx < W) begin
                rtl_disp[cy][cx]  = disp;
                rtl_cost[cy][cx]  = cost;
                rtl_valid[cy][cx] = 1'b1;
            end
            nout++;
            ox++;
            if (ox == W) begin
                ox = 4 + D - 1;
                oy++;
            end
        end
    end

    // Turbo/Inferno-inspired vibrant colormap for disparity 0..28
    task automatic disp_to_rgb(input int d, input bit valid_px,
                               output logic [7:0] r, output logic [7:0] g, output logic [7:0] b);
        real t, u;
        int ri, gi, bi;
        if (!valid_px) begin
            r = 8'd22; g = 8'd24; b = 8'd30;
        end else begin
            t = $itor(d) / 26.0;
            if (t < 0.0) t = 0.0;
            if (t > 1.0) t = 1.0;
            if (t < 0.25) begin
                u = t / 0.25;
                ri = $rtoi(20.0  + u * 35.0);
                gi = $rtoi(24.0  + u * 110.0);
                bi = $rtoi(95.0  + u * 140.0);
            end else if (t < 0.50) begin
                u = (t - 0.25) / 0.25;
                ri = $rtoi(55.0  + u * 105.0);
                gi = $rtoi(134.0 + u * 96.0);
                bi = $rtoi(235.0 - u * 125.0);
            end else if (t < 0.75) begin
                u = (t - 0.50) / 0.25;
                ri = $rtoi(160.0 + u * 90.0);
                gi = $rtoi(230.0 - u * 90.0);
                bi = $rtoi(110.0 - u * 85.0);
            end else begin
                u = (t - 0.75) / 0.25;
                ri = $rtoi(250.0 + u * 5.0);
                gi = $rtoi(140.0 + u * 105.0);
                bi = $rtoi(25.0  + u * 155.0);
            end
            if (ri < 0) ri = 0; if (ri > 255) ri = 255;
            if (gi < 0) gi = 0; if (gi > 255) gi = 255;
            if (bi < 0) bi = 0; if (bi > 255) bi = 255;
            r = ri[7:0]; g = gi[7:0]; b = bi[7:0];
        end
    endtask

    task automatic write_le16(input int fd_h, input logic [15:0] val);
        $fwrite(fd_h, "%c%c", val[7:0], val[15:8]);
    endtask

    task automatic write_le32(input int fd_h, input logic [31:0] val);
        $fwrite(fd_h, "%c%c%c%c", val[7:0], val[15:8], val[23:16], val[31:24]);
    endtask

    task automatic write_panel_bmp(input string fname, input int pid);
        int fd, y, x;
        fd = $fopen(fname, "wb");
        $fwrite(fd, "BM");
        write_le32(fd, 54 + W * H * 3);
        write_le16(fd, 16'd0);
        write_le16(fd, 16'd0);
        write_le32(fd, 54);
        write_le32(fd, 40);
        write_le32(fd, W);
        write_le32(fd, H);
        write_le16(fd, 16'd1);
        write_le16(fd, 16'd24);
        write_le32(fd, 0);
        write_le32(fd, W * H * 3);
        write_le32(fd, 2835);
        write_le32(fd, 2835);
        write_le32(fd, 0);
        write_le32(fd, 0);
        for (y = H - 1; y >= 0; y--) begin
            for (x = 0; x < W; x++) begin
                $fwrite(fd, "%c%c%c", pan_b[pid][y][x], pan_g[pid][y][x], pan_r[pid][y][x]);
            end
        end
        $fclose(fd);
    endtask

    // 5-panel 2x-upscaled strip: 5*256 + 6*8 = 1328 x 208
    task automatic write_strip_bmp;
        int fd, sy, sx, p, bx, px, py;
        int W_TOT = 5 * (2 * W) + 6 * 8; // 1328
        int H_TOT = 2 * H + 2 * 8;       // 208
        int img_sz = W_TOT * H_TOT * 3;
        logic [7:0] r, g, b;
        fd = $fopen("stereo_strip.bmp", "wb");
        $fwrite(fd, "BM");
        write_le32(fd, 54 + img_sz);
        write_le16(fd, 16'd0);
        write_le16(fd, 16'd0);
        write_le32(fd, 54);
        write_le32(fd, 40);
        write_le32(fd, W_TOT);
        write_le32(fd, H_TOT);
        write_le16(fd, 16'd1);
        write_le16(fd, 16'd24);
        write_le32(fd, 0);
        write_le32(fd, img_sz);
        write_le32(fd, 2835);
        write_le32(fd, 2835);
        write_le32(fd, 0);
        write_le32(fd, 0);
        for (sy = H_TOT - 1; sy >= 0; sy--) begin
            for (sx = 0; sx < W_TOT; sx++) begin
                r = 8'd24; g = 8'd28; b = 8'd38;
                if (sy >= 8 && sy < 8 + 2 * H) begin
                    py = (sy - 8) >> 1;
                    for (p = 0; p < 5; p++) begin
                        bx = 8 + p * (2 * W + 8);
                        if (sx >= bx && sx < bx + 2 * W) begin
                            px = (sx - bx) >> 1;
                            r = pan_r[p][py][px];
                            g = pan_g[p][py][px];
                            b = pan_b[p][py][px];
                        end
                    end
                end
                $fwrite(fd, "%c%c%c", b, g, r);
            end
        end
        $fclose(fd);
    endtask

    initial begin
        int y, x, rng, d, v, best_d, xl, sh, gval;
        real dx, dy, r2;
        logic [7:0] cr, cg, cb;
        logic [7:0] tex_bg  [0:H-1][0:W+63];
        logic [7:0] tex_mid [0:H-1][0:W+63];
        logic [7:0] tex_fg  [0:H-1][0:W+63];
        int obj_id [0:H-1][0:W-1]; // 0=bg, 1=mid-arch, 2=fg-sphere, 3=fg-box
        int valid_cnt, exact_cnt, within1_cnt;

        // 1. Create textured surfaces (mix of organic noise + geometric pattern so
        //    both human eyes and 5x5 Census signatures see crisp structure)
        rng = 32'h98765432;
        for (y = 0; y < H; y++) begin
            for (x = 0; x < W + 64; x++) begin
                rng = rng * 1103515245 + 12345;
                tex_bg[y][x]  = 8'(55 + (((x/8 + y/8) & 1) ? 35 : 0) + ((rng >> 18) & 63));
                rng = rng * 1103515245 + 12345;
                tex_mid[y][x] = 8'(95 + (((x*3 + y) & 16) ? 40 : 0) + ((rng >> 18) & 75));
                rng = rng * 1103515245 + 12345;
                tex_fg[y][x]  = 8'(120 + ((((x ^ y) >> 2) & 1) ? 45 : 0) + ((rng >> 18) & 75));
            end
        end

        // 2. Define 3D multi-depth geometry in Left-camera coordinates (x >= 35 is full-D valid zone)
        //    - Background wall: d = 4
        //    - Mid-ground sloped ramp / arch frame: d = 10..13
        //    - Foreground dome/sphere at (68, 48) radius 20: smooth depth dome d = 16..26!
        //    - Foreground fronto-parallel block at (94..118, 22..72): d = 21
        for (y = 0; y < H; y++) begin
            for (x = 0; x < W; x++) begin
                gt_disp[y][x]   = 4;
                obj_id[y][x]    = 0;
                rtl_disp[y][x]  = 0;
                rtl_valid[y][x] = 1'b0;

                // Mid-ground platform / backdrop slab
                if (x >= 38 && x <= 122 && y >= 10 && y <= 86) begin
                    if (y >= 70 || (x >= 38 && x <= 52)) begin
                        gt_disp[y][x] = 11;
                        obj_id[y][x]  = 1;
                    end
                end

                // Foreground floating box (d = 20)
                if (x >= 96 && x <= 118 && y >= 18 && y <= 62) begin
                    gt_disp[y][x] = 20;
                    obj_id[y][x]  = 3;
                end

                // Foreground 3D stepped Mayan pyramid / wedding-cake tiers at (68, 46):
                // clean fronto-parallel depth tiers d = 16, 20, 24 (zero projection moire!)
                dx = x - 68.0; dy = y - 46.0;
                r2 = dx*dx + dy*dy;
                if (r2 <= 21.0 * 21.0) begin
                    if (r2 <= 8.0 * 8.0)       gt_disp[y][x] = 25;
                    else if (r2 <= 14.5 * 14.5) gt_disp[y][x] = 21;
                    else                        gt_disp[y][x] = 16;
                    obj_id[y][x] = 2;
                end

                // Render Left image with subtle shading + rich texture
                case (obj_id[y][x])
                    0: img_l[y][x] = tex_bg[y][x];
                    1: img_l[y][x] = tex_mid[y][x];
                    2: begin
                        sh = tex_fg[y][x] + (gt_disp[y][x] - 16) * 4 - 12;
                        img_l[y][x] = (sh < 10) ? 8'd10 : (sh > 240 ? 8'd240 : sh[7:0]);
                    end
                    default: img_l[y][x] = tex_fg[y][x];
                endcase
            end
        end

        // 3. Render Right image via Z-buffered forward projection from Left (pixel xl at disp d -> xr = xl - d)
        //    Apply +18% radiometric gain + tiny sensor noise to test Census invariance!
        for (y = 0; y < H; y++) begin
            for (x = 0; x < W; x++) begin
                // Find highest-disparity (closest) left pixel xl = x + d that projects to right pixel x
                best_d = -1;
                xl = x + 4;
                for (d = 0; d < D; d++) begin
                    if (x + d < W && gt_disp[y][x + d] == d) begin
                        if (d > best_d) begin
                            best_d = d;
                            xl = x + d;
                        end
                    end
                end
                if (best_d >= 0) begin
                    v = $rtoi($itor(img_l[y][xl]) * 1.18) + 6;
                end else begin
                    // Disoccluded background seen only by right camera
                    v = $rtoi($itor(tex_bg[y][x + 4]) * 1.18) + 6;
                end
                rng = rng * 1103515245 + 12345;
                v = v + (((rng >> 20) & 3) - 1);
                if (v < 0) v = 0; if (v > 255) v = 255;
                img_r[y][x] = v[7:0];
            end
        end

        // 4. Stream full 128x96 stereo pair through census_stereo RTL
        repeat (4) @(negedge clk);
        rst = 0;
        for (y = 0; y < H; y++) begin
            for (x = 0; x < W; x++) begin
                @(negedge clk);
                sof  = (x == 0 && y == 0);
                lpix = img_l[y][x];
                rpix = img_r[y][x];
            end
        end
        @(negedge clk);
        sof = 0;
        repeat (8) @(negedge clk);

        // 5. Evaluate accuracy & populate 5 visual panels
        valid_cnt = 0; exact_cnt = 0; within1_cnt = 0;
        for (y = 0; y < H; y++) begin
            for (x = 0; x < W; x++) begin
                pan_r[0][y][x] = img_l[y][x]; pan_g[0][y][x] = img_l[y][x]; pan_b[0][y][x] = img_l[y][x];
                pan_r[1][y][x] = img_r[y][x]; pan_g[1][y][x] = img_r[y][x]; pan_b[1][y][x] = img_r[y][x];

                disp_to_rgb(gt_disp[y][x], 1'b1, cr, cg, cb);
                pan_r[2][y][x] = cr; pan_g[2][y][x] = cg; pan_b[2][y][x] = cb;

                if (rtl_valid[y][x]) begin
                    valid_cnt++;
                    if (rtl_disp[y][x] == gt_disp[y][x]) exact_cnt++;
                    if ((rtl_disp[y][x] >= gt_disp[y][x] - 1) && (rtl_disp[y][x] <= gt_disp[y][x] + 1))
                        within1_cnt++;
                    gval = (rtl_disp[y][x] * 255) / 26;
                    if (gval > 255) gval = 255;
                    pan_r[3][y][x] = gval[7:0]; pan_g[3][y][x] = gval[7:0]; pan_b[3][y][x] = gval[7:0];
                end else begin
                    pan_r[3][y][x] = 8'd20; pan_g[3][y][x] = 8'd22; pan_b[3][y][x] = 8'd28;
                end

                disp_to_rgb(rtl_disp[y][x], rtl_valid[y][x], cr, cg, cb);
                pan_r[4][y][x] = cr; pan_g[4][y][x] = cg; pan_b[4][y][x] = cb;
            end
        end

        $display("census_stereo (128x96, D=32, +18%% R-cam gain): nout=%0d exact=%0d/%0d (%4.1f%%) within1=%0d/%0d (%4.1f%%)",
                 nout, exact_cnt, valid_cnt, 100.0 * exact_cnt / valid_cnt,
                 within1_cnt, valid_cnt, 100.0 * within1_cnt / valid_cnt);

        write_panel_bmp("stereo_left.bmp",           0);
        write_panel_bmp("stereo_right.bmp",          1);
        write_panel_bmp("stereo_gt_disp.bmp",        2);
        write_panel_bmp("stereo_rtl_disp_gray.bmp",  3);
        write_panel_bmp("stereo_rtl_disp_color.bmp", 4);
        write_strip_bmp();

        $display("PASS: Wrote stereo_left..stereo_rtl_disp_color.bmp and stereo_strip.bmp");
        $finish;
    end
endmodule
