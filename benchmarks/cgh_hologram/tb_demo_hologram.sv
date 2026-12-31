// =============================================================================
// tb_demo_hologram.sv
// Self-contained RTL computer-generated hologram (CGH) demo for cgh_hologram.
//
// Instantiates the unmodified `cgh_hologram` RTL (COLS=8, ROWS=8, LANES=4,
// POINTS=128) in mode=0 (8-bit phase kinoform) and synthesizes a 3D two-plane
// Fresnel hologram over an IMG_W x IMG_H grid (default 192x192, override with
// -Ptb_demo_hologram.IMG_W=128 -Ptb_demo_hologram.IMG_H=128 if desired):
//   - Plane 1 (near depth z1, rho1 = 0.00095 turns/px^2): 5-point star (40 pts)
//   - Plane 2 (far  depth z2, rho2 = 0.00045 turns/px^2): outer square (36 pts)
// Randomized per-point initial phases f_j spread optical energy evenly across
// the phase modulator for clean, high-contrast Fresnel reconstruction.
//
// Writes to cwd:
//   hologram_kinoform.bmp  -- 24-bit grayscale BMP of the 8-bit phase (0..255)
//   hologram_kinoform.csv  -- metadata header + raw 0..255 phase matrix
//   hologram_points.csv    -- 3D point cloud reference (x,y,rho,plane_id)
//
// Usage (from repo root):
//   iverilog -g2012 -o /tmp/demo_cgh.vvp \
//     benchmarks/cgh_hologram/tb_demo_hologram.sv \
//     benchmarks/cgh_hologram/cgh_hologram.sv
//   mkdir -p demos/cgh_hologram
//   (cd demos/cgh_hologram && vvp -n /tmp/demo_cgh.vvp)
// =============================================================================
`timescale 1ns/1ps

module tb_demo_hologram #(
    parameter int IMG_W = 192,
    parameter int IMG_H = 192
);
    localparam int  COLS   = 8;
    localparam int  ROWS   = 8;
    localparam int  LANES  = 4;
    localparam int  POINTS = 128;
    localparam int  PW     = $clog2(POINTS);
    localparam int  REG    = 1 << (PW + 2);
    localparam int  NBX    = IMG_W / COLS;
    localparam int  NBY    = IMG_H / ROWS;
    localparam int  NPIX   = IMG_W * IMG_H;
    localparam real PI     = 3.14159265358979323846;

    // Fresnel curvature parameters rho = p^2 / (2 * lambda * z) in turns/px^2
    // Hardware unit is 2^-36 turns/px^2 (26-bit unsigned, max ~0.00097656)
    localparam real RHO1_F = 0.00095;
    localparam real RHO2_F = 0.00045;
    localparam int  RHO1_Q = 65283503; // round(0.00095 * 2^36)
    localparam int  RHO2_Q = 30923765; // round(0.00045 * 2^36)

    logic               clk = 1'b0;
    logic               rst = 1'b1;
    logic               cfg_valid = 1'b0;
    logic [PW+2:0]      cfg_addr  = '0;
    logic [31:0]        cfg_data  = 32'd0;
    logic               busy;
    logic               out_valid;
    logic               out_ready = 1'b1;
    logic [8*LANES-1:0] out_data;
    logic               out_last;

    cgh_hologram #(
        .COLS  (COLS),
        .ROWS  (ROWS),
        .LANES (LANES),
        .POINTS(POINTS)
    ) dut (
        .clk       (clk),
        .rst       (rst),
        .cfg_valid (cfg_valid),
        .cfg_addr  (cfg_addr),
        .cfg_data  (cfg_data),
        .busy      (busy),
        .out_valid (out_valid),
        .out_ready (out_ready),
        .out_data  (out_data),
        .out_last  (out_last)
    );

    always #5 clk = ~clk;

    // Point cloud storage
    int  n_pts;
    real pt_x [0:POINTS-1];
    real pt_y [0:POINTS-1];
    real pt_rho [0:POINTS-1];
    int  pt_rho_q [0:POINTS-1];
    int  pt_amp [0:POINTS-1];
    int  pt_phase [0:POINTS-1];
    int  pt_plane [0:POINTS-1];

    // Output 8-bit kinoform phase buffer
    logic [7:0] holo [0:NPIX-1];

    // Deterministic LCG for randomized initial point phases (prevents DC blowout)
    int rng_state = 32'h12345678;
    function automatic int next_phase16();
        begin
            rng_state = rng_state * 32'd1664525 + 32'd1013904223;
            next_phase16 = (rng_state >> 16) & 32'hFFFF;
        end
    endfunction

    task automatic add_point(input real x, input real y, input real rho_f, input int rho_q, input int amp, input int plane_id);
        begin
            pt_x[n_pts]     = x;
            pt_y[n_pts]     = y;
            pt_rho[n_pts]   = rho_f;
            pt_rho_q[n_pts] = rho_q;
            pt_amp[n_pts]   = amp;
            pt_phase[n_pts] = next_phase16();
            pt_plane[n_pts] = plane_id;
            n_pts           = n_pts + 1;
        end
    endtask

    task automatic build_point_cloud;
        real cx, cy, r_out, r_in, ang, x0, y0, x1, y1, t, half_s;
        real vx [0:9], vy [0:9];
        int  k, s;
        begin
            n_pts = 0;
            cx = $itor(IMG_W) * 0.5;
            cy = $itor(IMG_H) * 0.5;

            // Plane 1 (near depth z1, rho1): 5-point star (10 segments x 4 pts = 40 points)
            r_out = $itor(IMG_W) * 0.34;
            r_in  = $itor(IMG_W) * 0.14;
            for (k = 0; k < 10; k = k + 1) begin
                ang   = -0.5 * PI + $itor(k) * (PI / 5.0);
                vx[k] = cx + ((k % 2 == 0) ? r_out : r_in) * $cos(ang);
                vy[k] = cy + ((k % 2 == 0) ? r_out : r_in) * $sin(ang);
            end
            for (k = 0; k < 10; k = k + 1) begin
                x0 = vx[k]; y0 = vy[k];
                x1 = vx[(k + 1) % 10]; y1 = vy[(k + 1) % 10];
                for (s = 0; s < 4; s = s + 1) begin
                    t = $itor(s) / 4.0;
                    add_point(x0 + t * (x1 - x0), y0 + t * (y1 - y0), RHO1_F, RHO1_Q, 52000, 1);
                end
            end

            // Plane 2 (far depth z2, rho2): crisp outer square frame (4 sides x 9 pts = 36 points)
            half_s = $itor(IMG_W) * 0.28;
            for (s = 0; s < 9; s = s + 1) begin
                t = $itor(s) / 9.0;
                // Top edge (left -> right)
                add_point((cx - half_s) + t * (2.0 * half_s), cy - half_s, RHO2_F, RHO2_Q, 52000, 2);
                // Right edge (top -> bottom)
                add_point(cx + half_s, (cy - half_s) + t * (2.0 * half_s), RHO2_F, RHO2_Q, 52000, 2);
                // Bottom edge (right -> left)
                add_point((cx + half_s) - t * (2.0 * half_s), cy + half_s, RHO2_F, RHO2_Q, 52000, 2);
                // Left edge (bottom -> top)
                add_point(cx - half_s, (cy + half_s) - t * (2.0 * half_s), RHO2_F, RHO2_Q, 52000, 2);
            end
        end
    endtask

    task automatic cfg_write(input int addr, input logic [31:0] data);
        begin
            @(negedge clk);
            cfg_valid = 1'b1;
            cfg_addr  = (PW+3)'(addr);
            cfg_data  = data;
            @(posedge clk);
            @(negedge clk);
            cfg_valid = 1'b0;
        end
    endtask

    task automatic write_le16(input int fd_h, input logic [15:0] val);
        $fwrite(fd_h, "%c%c", val[7:0], val[15:8]);
    endtask

    task automatic write_le32(input int fd_h, input logic [31:0] val);
        $fwrite(fd_h, "%c%c%c%c", val[7:0], val[15:8], val[23:16], val[31:24]);
    endtask

    task automatic write_outputs;
        int fd, y, x, j, img_bytes;
        logic [7:0] p;
        begin
            // 1. 24-bit grayscale BMP (hologram_kinoform.bmp)
            img_bytes = IMG_W * IMG_H * 3;
            fd = $fopen("hologram_kinoform.bmp", "wb");
            if (fd == 0) begin $display("FAIL: cannot open hologram_kinoform.bmp"); $finish; end
            $fwrite(fd, "BM");
            write_le32(fd, 32'd54 + 32'(img_bytes));
            write_le16(fd, 16'd0);
            write_le16(fd, 16'd0);
            write_le32(fd, 32'd54);
            write_le32(fd, 32'd40);
            write_le32(fd, 32'(IMG_W));
            write_le32(fd, 32'(IMG_H));
            write_le16(fd, 16'd1);
            write_le16(fd, 16'd24);
            write_le32(fd, 32'd0);
            write_le32(fd, 32'(img_bytes));
            write_le32(fd, 32'd2835);
            write_le32(fd, 32'd2835);
            write_le32(fd, 32'd0);
            write_le32(fd, 32'd0);
            for (y = IMG_H - 1; y >= 0; y = y - 1) begin
                for (x = 0; x < IMG_W; x = x + 1) begin
                    p = holo[y * IMG_W + x];
                    $fwrite(fd, "%c%c%c", p, p, p);
                end
            end
            $fclose(fd);

            // 2. Raw 0..255 phase matrix + metadata header (hologram_kinoform.csv)
            fd = $fopen("hologram_kinoform.csv", "w");
            if (fd == 0) begin $display("FAIL: cannot open hologram_kinoform.csv"); $finish; end
            $fwrite(fd, "# width=%0d,height=%0d,rho1=%.8f,rho2=%.8f,n_points=%0d\n",
                    IMG_W, IMG_H, RHO1_F, RHO2_F, n_pts);
            for (y = 0; y < IMG_H; y = y + 1) begin
                for (x = 0; x < IMG_W; x = x + 1) begin
                    if (x > 0) $fwrite(fd, ",");
                    $fwrite(fd, "%0d", holo[y * IMG_W + x]);
                end
                $fwrite(fd, "\n");
            end
            $fclose(fd);

            // 3. 3D point cloud reference (hologram_points.csv)
            fd = $fopen("hologram_points.csv", "w");
            if (fd == 0) begin $display("FAIL: cannot open hologram_points.csv"); $finish; end
            $fwrite(fd, "x,y,rho,plane_id\n");
            for (j = 0; j < n_pts; j = j + 1) begin
                $fwrite(fd, "%.3f,%.3f,%.8f,%0d\n", pt_x[j], pt_y[j], pt_rho[j], pt_plane[j]);
            end
            $fclose(fd);
        end
    endtask

    int j, xq, yq, setup_cyc, frame_cyc, beat_idx, blk_idx, in_blk, bx, by, r, c, px, py, l;
    int total_beats;

    initial begin
        build_point_cloud();
        total_beats = NPIX / LANES;

        // Release reset (DUT automatically fills its 2048-entry CORDIC sin/cos tables)
        rst = 1'b1;
        repeat (4) @(posedge clk);
        @(negedge clk);
        rst = 1'b0;

        // Upload point cloud & frame registers while CORDIC table initializes
        for (j = 0; j < n_pts; j = j + 1) begin
            xq = $rtoi($floor(pt_x[j] * 16.0 + 0.5));
            yq = $rtoi($floor(pt_y[j] * 16.0 + 0.5));
            cfg_write(4 * j + 0, xq[31:0]);
            cfg_write(4 * j + 1, yq[31:0]);
            cfg_write(4 * j + 2, pt_rho_q[j][31:0]);
            cfg_write(4 * j + 3, {pt_amp[j][15:0], pt_phase[j][15:0]});
        end
        cfg_write(REG + 0, n_pts);
        cfg_write(REG + 1, NBX);
        cfg_write(REG + 2, NBY);
        cfg_write(REG + 3, 32'd0); // mode=0 (8-bit kinoform phase), shift=0

        // Wait for CORDIC table initialization to complete (busy goes low)
        setup_cyc = 0;
        while (busy && setup_cyc < 5000) begin
            @(posedge clk);
            setup_cyc = setup_cyc + 1;
        end
        if (busy) begin
            $display("FAIL: timeout waiting for CORDIC table setup");
            $finish;
        end

        // Launch hologram synthesis
        cfg_write(REG + 4, 32'd0);

        frame_cyc = 0;
        beat_idx  = 0;
        while (beat_idx < total_beats && frame_cyc < 500000) begin
            @(posedge clk);
            frame_cyc = frame_cyc + 1;
            if (out_valid && out_ready) begin
                // Decode raster block + in-block pixel coordinates
                blk_idx = beat_idx / (COLS * ROWS / LANES);
                in_blk  = (beat_idx % (COLS * ROWS / LANES)) * LANES;
                by      = blk_idx / NBX;
                bx      = blk_idx % NBX;
                r       = in_blk / COLS;
                c       = in_blk % COLS;
                for (l = 0; l < LANES; l = l + 1) begin
                    px = bx * COLS + c + l;
                    py = by * ROWS + r;
                    holo[py * IMG_W + px] = out_data[8 * l +: 8];
                end
                if (out_last !== (beat_idx == total_beats - 1)) begin
                    $display("FAIL: out_last mismatch at beat %0d/%0d", beat_idx, total_beats);
                    $finish;
                end
                beat_idx = beat_idx + 1;
            end
        end

        if (beat_idx != total_beats) begin
            $display("FAIL: timeout with %0d/%0d beats", beat_idx, total_beats);
            $finish;
        end

        write_outputs();
        $display("CGH Hologram %0dx%0d (COLS=%0d ROWS=%0d LANES=%0d): %0d pts (Plane1=40 star @ rho=%.5f, Plane2=36 square @ rho=%.5f), setup_wait=%0d cyc, frame=%0d cyc",
                 IMG_W, IMG_H, COLS, ROWS, LANES, n_pts, RHO1_F, RHO2_F, setup_cyc, frame_cyc);
        $display("PASS: CGH two-plane kinoform hologram complete");
        $finish;
    end
endmodule
