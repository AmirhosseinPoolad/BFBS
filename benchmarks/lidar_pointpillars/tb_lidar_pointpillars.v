// =============================================================================
// tb_lidar_pointpillars.v
//
// Independent self-checking testbench for lidar_pointpillars
// (GRID_W=32, GRID_H=32, MAX_PTS=8, DATA_W=16, FRAC_W=10; C_FEAT=8 for fast sim, default 32 in RTL).
//
// Tests:
//   1. Frame 1: Synthetic 3D LiDAR scene with 3 object clusters (2 vehicles +
//      1 pedestrian), over-full pillar (>8 points capped at 8), pillars with
//      counts 1..8 (testing all 1/1..1/8 centroid reciprocals), grid-edge
//      pillars (testing Block 1 & Block 2 zero-padding borders), out-of-ROI
//      clipped points on all 6 faces, and mid-stream pt_valid bubbles.
//   2. Frame 2: Distinct sparse scene run back-to-back without hardware reset
//      to verify complete pillar/pseudo-image clearing with zero leakage.
//
// Compares active_pillars, det_count, best_det_idx, best_score, and every
// emitted 3D bounding box (cell_y, cell_x, score, dx, dy, dz, dw, dl, dh, dyaw)
// bit-for-bit against an independent golden PointPillars reference model.
// =============================================================================

`timescale 1ns/1ps

module tb_lidar_pointpillars;
    localparam GRID_W  = 32;
    localparam GRID_H  = 32;
    localparam N_PIL   = GRID_W * GRID_H;
    localparam MAX_PTS = 8;
    parameter  C_FEAT  = 8; // Full 32x32 grid & 8 pts/pillar; C_FEAT=8 for fast sim (default=32 in RTL)
    localparam C_IN_PN = 9;
    localparam FPN_W   = 16;
    localparam FPN_H   = 16;
    localparam DET_OUT = 8;

    localparam signed [15:0] X_MIN = -16'sd16384;
    localparam signed [15:0] X_MAX =  16'sd16384;
    localparam signed [15:0] Y_MIN = -16'sd16384;
    localparam signed [15:0] Y_MAX =  16'sd16384;
    localparam signed [15:0] Z_MIN = -16'sd3072;
    localparam signed [15:0] Z_MAX =  16'sd1024;

    reg         clk;
    reg         rst_n;
    reg         wt_we;
    reg  [2:0]  wt_layer;
    reg  [14:0] wt_addr;
    reg  [15:0] wt_data;
    reg         start;
    wire        pt_ready;
    reg         pt_valid;
    reg         pt_last;
    reg  [63:0] pt_data;
    wire        done;
    wire [10:0] active_pillars;
    wire [8:0]  det_count;
    wire [15:0] det_rd_data;

    lidar_pointpillars #(
        .C_FEAT(C_FEAT)
    ) dut (
        .clk           (clk),
        .rst_n         (rst_n),
        .wt_we         (wt_we),
        .wt_layer      (wt_layer),
        .wt_addr       (wt_addr),
        .wt_data       (wt_data),
        .start         (start),
        .pt_ready      (pt_ready),
        .pt_valid      (pt_valid),
        .pt_last       (pt_last),
        .pt_data       (pt_data),
        .done          (done),
        .active_pillars(active_pillars),
        .det_count     (det_count),
        .det_rd_data   (det_rd_data)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // =========================================================================
    // Independent Golden Reference Storage
    // =========================================================================
    // Layer weights & biases
    reg signed [15:0] g_pn_w [0:C_FEAT*C_IN_PN-1];
    reg signed [15:0] g_pn_b [0:C_FEAT-1];
    reg signed [15:0] g_b1_w [0:C_FEAT*C_FEAT*9-1];
    reg signed [15:0] g_b1_b [0:C_FEAT-1];
    reg signed [15:0] g_b2_w [0:C_FEAT*C_FEAT*9-1];
    reg signed [15:0] g_b2_b [0:C_FEAT-1];
    reg signed [15:0] g_dh_w [0:DET_OUT*2*C_FEAT-1];
    reg signed [15:0] g_dh_b [0:DET_OUT-1];

    // Input point cloud buffer for current frame
    localparam MAX_FRAME_PTS = 512;
    reg signed [15:0] frm_px   [0:MAX_FRAME_PTS-1];
    reg signed [15:0] frm_py   [0:MAX_FRAME_PTS-1];
    reg signed [15:0] frm_pz   [0:MAX_FRAME_PTS-1];
    reg signed [15:0] frm_pint [0:MAX_FRAME_PTS-1];
    integer           frm_npts;

    // Golden Stage 1 voxelization tables
    integer           g_cnt   [0:N_PIL-1];
    integer           g_sum_x [0:N_PIL-1];
    integer           g_sum_y [0:N_PIL-1];
    integer           g_sum_z [0:N_PIL-1];
    reg signed [15:0] g_pt_x  [0:N_PIL*MAX_PTS-1];
    reg signed [15:0] g_pt_y  [0:N_PIL*MAX_PTS-1];
    reg signed [15:0] g_pt_z  [0:N_PIL*MAX_PTS-1];
    reg signed [15:0] g_pt_r  [0:N_PIL*MAX_PTS-1];
    integer           g_active_pillars;

    // Golden intermediate feature maps
    reg signed [15:0] g_pseudo [0:N_PIL*C_FEAT-1];
    reg signed [15:0] g_f1     [0:FPN_H*FPN_W*C_FEAT-1];
    reg signed [15:0] g_f2     [0:FPN_H*FPN_W*C_FEAT-1];

    // Golden detections
    integer           g_det_count;
    integer           g_best_idx;
    reg signed [15:0] g_best_score;
    reg [7:0]         g_det_cell [0:255];
    reg signed [15:0] g_det_val  [0:255*DET_OUT-1];

    integer errors;
    reg [31:0] prng_state;

    // Deterministic LCG for reproducible non-trivial weights
    function [31:0] next_rand;
        input [31:0] s;
        begin
            next_rand = (s * 32'd1664525) + 32'd1013904223;
        end
    endfunction

    function signed [15:0] relu_sat16;
        input signed [63:0] v;
        begin
            if (v <= 64'sd0)
                relu_sat16 = 16'sd0;
            else if (v > 64'sd32767)
                relu_sat16 = 16'sd32767;
            else
                relu_sat16 = v[15:0];
        end
    endfunction

    function signed [15:0] sat16;
        input signed [63:0] v;
        begin
            if (v > 64'sd32767)
                sat16 = 16'sd32767;
            else if (v < -64'sd32768)
                sat16 = -16'sd32768;
            else
                sat16 = v[15:0];
        end
    endfunction

    function signed [63:0] arith_rshift;
        input signed [63:0] v;
        input integer sh;
        begin
            arith_rshift = v >>> sh;
        end
    endfunction

    // =========================================================================
    // Helper Tasks
    // =========================================================================
    task write_wt;
        input [2:0]  layer;
        input [14:0] addr;
        input [15:0] data;
        begin
            @(negedge clk);
            wt_we    = 1'b1;
            wt_layer = layer;
            wt_addr  = addr;
            wt_data  = data;
            @(posedge clk);
        end
    endtask

    task stop_wt;
        begin
            @(negedge clk);
            wt_we    = 1'b0;
            wt_layer = 3'd0;
            wt_addr  = 15'd0;
            wt_data  = 16'd0;
            @(posedge clk);
            @(posedge clk);
        end
    endtask

    task add_pt;
        input signed [15:0] x;
        input signed [15:0] y;
        input signed [15:0] z;
        input signed [15:0] r;
        begin
            frm_px[frm_npts]   = x;
            frm_py[frm_npts]   = y;
            frm_pz[frm_npts]   = z;
            frm_pint[frm_npts] = r;
            frm_npts = frm_npts + 1;
        end
    endtask

    task read_det_word;
        input  [7:0]  idx;
        input  [3:0]  word;
        output [15:0] val;
        begin
            @(negedge clk);
            wt_we   = 1'b0;
            wt_addr = {3'd0, idx, word};
            @(posedge clk);
            @(posedge clk);
            #1;
            val = det_rd_data;
        end
    endtask

    // =========================================================================
    // Weight Generation & Loading
    // =========================================================================
    task gen_and_load_weights;
        integer co, ci, k, ky, kx, widx;
        reg signed [15:0] wv;
        begin
            prng_state = 32'h13579BDF;

            // Layer 0: PointNet (C_FEAT out x 9 in) + C_FEAT biases
            for (co = 0; co < C_FEAT; co = co + 1) begin
                for (k = 0; k < C_IN_PN; k = k + 1) begin
                    prng_state = next_rand(prng_state);
                    // Signed Q6.10 weights in [-0.06, +0.06], strong positive weight on reflectance
                    wv = $signed({{10{prng_state[23]}}, prng_state[23:18]});
                    if (k == 3)
                        wv = wv + 16'sd512; // emphasize LiDAR reflectance
                    g_pn_w[co * C_IN_PN + k] = wv;
                    write_wt(3'd0, {5'd0, 1'b0, co[4:0], k[3:0]}, wv);
                end
                prng_state = next_rand(prng_state);
                wv = $signed({{10{prng_state[22]}}, prng_state[22:17]}) + 16'sd192;
                g_pn_b[co] = wv;
                write_wt(3'd0, {5'd0, 1'b1, 4'd0, co[4:0]}, wv);
            end

            // Layer 1: Block 1 (C_FEAT out x C_FEAT in x 3 x 3) + C_FEAT biases
            for (co = 0; co < C_FEAT; co = co + 1) begin
                for (ci = 0; ci < C_FEAT; ci = ci + 1) begin
                    for (ky = 0; ky < 3; ky = ky + 1) begin
                        for (kx = 0; kx < 3; kx = kx + 1) begin
                            prng_state = next_rand(prng_state);
                            wv = $signed({{11{prng_state[24]}}, prng_state[24:20]});
                            if (co == ci) begin
                                if ((ky == 1) && (kx == 1))
                                    wv = wv + 16'sd768;
                                else
                                    wv = wv + 16'sd128;
                            end
                            widx = ((co * C_FEAT + ci) * 9) + (ky * 3 + kx);
                            g_b1_w[widx] = wv;
                            write_wt(3'd1, {1'b0, co[4:0], ci[4:0], ky[1:0], kx[1:0]}, wv);
                        end
                    end
                end
                prng_state = next_rand(prng_state);
                // Negative bias suppresses empty regions cleanly to 0
                wv = $signed({{12{prng_state[21]}}, prng_state[21:18]}) - 16'sd48;
                g_b1_b[co] = wv;
                write_wt(3'd1, {1'b1, 9'd0, co[4:0]}, wv);
            end

            // Layer 2: Block 2 (C_FEAT out x C_FEAT in x 3 x 3) + C_FEAT biases
            for (co = 0; co < C_FEAT; co = co + 1) begin
                for (ci = 0; ci < C_FEAT; ci = ci + 1) begin
                    for (ky = 0; ky < 3; ky = ky + 1) begin
                        for (kx = 0; kx < 3; kx = kx + 1) begin
                            prng_state = next_rand(prng_state);
                            wv = $signed({{11{prng_state[24]}}, prng_state[24:20]});
                            if (co == ci) begin
                                if ((ky == 1) && (kx == 1))
                                    wv = wv + 16'sd768;
                                else
                                    wv = wv + 16'sd96;
                            end
                            widx = ((co * C_FEAT + ci) * 9) + (ky * 3 + kx);
                            g_b2_w[widx] = wv;
                            write_wt(3'd2, {1'b0, co[4:0], ci[4:0], ky[1:0], kx[1:0]}, wv);
                        end
                    end
                end
                prng_state = next_rand(prng_state);
                wv = $signed({{12{prng_state[21]}}, prng_state[21:18]}) - 16'sd48;
                g_b2_b[co] = wv;
                write_wt(3'd2, {1'b1, 9'd0, co[4:0]}, wv);
            end

            // Layer 3: Detection Head (8 out x 2*C_FEAT in) + 8 biases
            for (co = 0; co < DET_OUT; co = co + 1) begin
                for (ci = 0; ci < 2*C_FEAT; ci = ci + 1) begin
                    prng_state = next_rand(prng_state);
                    if (co == 0)
                        wv = $signed({{11{prng_state[25]}}, prng_state[25:21]}) + 16'sd128;
                    else
                        wv = $signed({{9{prng_state[25]}}, prng_state[25:19]});
                    g_dh_w[co * (2*C_FEAT) + ci] = wv;
                    write_wt(3'd3, {1'b0, 5'd0, co[2:0], ci[5:0]}, wv);
                end
                prng_state = next_rand(prng_state);
                if (co == 0)
                    wv = -16'sd256; // background objectness prior
                else
                    wv = $signed({{8{prng_state[23]}}, prng_state[23:16]});
                g_dh_b[co] = wv;
                write_wt(3'd3, {1'b1, 11'd0, co[2:0]}, wv);
            end

            stop_wt();
        end
    endtask

    // =========================================================================
    // Independent Golden Software PointPillars Model
    // =========================================================================
    task run_golden_model;
        input signed [15:0] thresh;
        integer i, p, c, ci, co, gx, gy, pidx, oy, ox, ky, kx, iy, ix, slot;
        integer inv_cnt;
        reg signed [15:0] px, py, pz, pr;
        reg signed [15:0] xm, ym, zm, xp, yp;
        reg signed [15:0] feat9 [0:C_IN_PN-1];
        reg signed [15:0] max_v, act_v, fval, wval;
        reg signed [63:0] acc, prod_c;
        reg signed [15:0] det_tmp [0:DET_OUT-1];
        begin
            // 1. Clear voxelizer state & pseudo-image
            g_active_pillars = 0;
            for (i = 0; i < N_PIL; i = i + 1) begin
                g_cnt[i]   = 0;
                g_sum_x[i] = 0;
                g_sum_y[i] = 0;
                g_sum_z[i] = 0;
                for (c = 0; c < C_FEAT; c = c + 1)
                    g_pseudo[i * C_FEAT + c] = 16'sd0;
            end

            // 2. Stage 1: ROI clip + Pillar Voxelization + Centroid Sums
            for (i = 0; i < frm_npts; i = i + 1) begin
                px = frm_px[i];
                py = frm_py[i];
                pz = frm_pz[i];
                pr = frm_pint[i];
                if ((px >= X_MIN) && (px < X_MAX) &&
                    (py >= Y_MIN) && (py < Y_MAX) &&
                    (pz >= Z_MIN) && (pz < Z_MAX)) begin
                    gx   = (px - X_MIN) >>> 10;
                    gy   = (py - Y_MIN) >>> 10;
                    pidx = gy * GRID_W + gx;
                    if (g_cnt[pidx] < MAX_PTS) begin
                        slot = g_cnt[pidx];
                        if (slot == 0)
                            g_active_pillars = g_active_pillars + 1;
                        g_pt_x[pidx * MAX_PTS + slot] = px;
                        g_pt_y[pidx * MAX_PTS + slot] = py;
                        g_pt_z[pidx * MAX_PTS + slot] = pz;
                        g_pt_r[pidx * MAX_PTS + slot] = pr;
                        g_sum_x[pidx] = g_sum_x[pidx] + px;
                        g_sum_y[pidx] = g_sum_y[pidx] + py;
                        g_sum_z[pidx] = g_sum_z[pidx] + pz;
                        g_cnt[pidx]   = slot + 1;
                    end
                end
            end

            // 3. Stage 2: Augmented 9-Feature PointNet + Max-Pool Scatter
            for (gy = 0; gy < GRID_H; gy = gy + 1) begin
                for (gx = 0; gx < GRID_W; gx = gx + 1) begin
                    pidx = gy * GRID_W + gx;
                    if (g_cnt[pidx] > 0) begin
                        case (g_cnt[pidx])
                            1: inv_cnt = 32768;
                            2: inv_cnt = 16384;
                            3: inv_cnt = 10923;
                            4: inv_cnt = 8192;
                            5: inv_cnt = 6554;
                            6: inv_cnt = 5461;
                            7: inv_cnt = 4681;
                            8: inv_cnt = 4096;
                            default: inv_cnt = 0;
                        endcase
                        prod_c = $signed(g_sum_x[pidx]) * $signed(inv_cnt);
                        xm = prod_c[30:15];
                        prod_c = $signed(g_sum_y[pidx]) * $signed(inv_cnt);
                        ym = prod_c[30:15];
                        prod_c = $signed(g_sum_z[pidx]) * $signed(inv_cnt);
                        zm = prod_c[30:15];
                        xp = X_MIN + (gx * 1024) + 512;
                        yp = Y_MIN + (gy * 1024) + 512;

                        for (co = 0; co < C_FEAT; co = co + 1) begin
                            max_v = 16'sd0;
                            for (p = 0; p < g_cnt[pidx]; p = p + 1) begin
                                feat9[0] = g_pt_x[pidx * MAX_PTS + p];
                                feat9[1] = g_pt_y[pidx * MAX_PTS + p];
                                feat9[2] = g_pt_z[pidx * MAX_PTS + p];
                                feat9[3] = g_pt_r[pidx * MAX_PTS + p];
                                feat9[4] = feat9[0] - xm;
                                feat9[5] = feat9[1] - ym;
                                feat9[6] = feat9[2] - zm;
                                feat9[7] = feat9[0] - xp;
                                feat9[8] = feat9[1] - yp;

                                acc = 64'sd0;
                                for (i = 0; i < C_IN_PN; i = i + 1) begin
                                    acc = acc + ($signed(feat9[i]) * $signed(g_pn_w[co * C_IN_PN + i]));
                                end
                                acc = arith_rshift(acc, 10) + $signed(g_pn_b[co]);
                                act_v = relu_sat16(acc);
                                if (act_v > max_v)
                                    max_v = act_v;
                            end
                            g_pseudo[pidx * C_FEAT + co] = max_v;
                        end
                    end
                end
            end

            // 4. Stage 3A: Block 1 (Stride-2 3x3 Conv + ReLU, 32x32x32 -> 16x16x32)
            for (oy = 0; oy < FPN_H; oy = oy + 1) begin
                for (ox = 0; ox < FPN_W; ox = ox + 1) begin
                    for (co = 0; co < C_FEAT; co = co + 1) begin
                        acc = 64'sd0;
                        for (ky = 0; ky < 3; ky = ky + 1) begin
                            iy = 2 * oy + ky - 1;
                            for (kx = 0; kx < 3; kx = kx + 1) begin
                                ix = 2 * ox + kx - 1;
                                if ((iy >= 0) && (iy < GRID_H) && (ix >= 0) && (ix < GRID_W)) begin
                                    for (ci = 0; ci < C_FEAT; ci = ci + 1) begin
                                        fval = g_pseudo[(iy * GRID_W + ix) * C_FEAT + ci];
                                        wval = g_b1_w[((co * C_FEAT + ci) * 9) + (ky * 3 + kx)];
                                        acc  = acc + ($signed(fval) * $signed(wval));
                                    end
                                end
                            end
                        end
                        acc = arith_rshift(acc, 10) + $signed(g_b1_b[co]);
                        g_f1[(oy * FPN_W + ox) * C_FEAT + co] = relu_sat16(acc);
                    end
                end
            end

            // 5. Stage 3B: Block 2 (Stride-1 3x3 Conv + ReLU, 16x16x32 -> 16x16x32)
            for (oy = 0; oy < FPN_H; oy = oy + 1) begin
                for (ox = 0; ox < FPN_W; ox = ox + 1) begin
                    for (co = 0; co < C_FEAT; co = co + 1) begin
                        acc = 64'sd0;
                        for (ky = 0; ky < 3; ky = ky + 1) begin
                            iy = oy + ky - 1;
                            for (kx = 0; kx < 3; kx = kx + 1) begin
                                ix = ox + kx - 1;
                                if ((iy >= 0) && (iy < FPN_H) && (ix >= 0) && (ix < FPN_W)) begin
                                    for (ci = 0; ci < C_FEAT; ci = ci + 1) begin
                                        fval = g_f1[(iy * FPN_W + ix) * C_FEAT + ci];
                                        wval = g_b2_w[((co * C_FEAT + ci) * 9) + (ky * 3 + kx)];
                                        acc  = acc + ($signed(fval) * $signed(wval));
                                    end
                                end
                            end
                        end
                        acc = arith_rshift(acc, 10) + $signed(g_b2_b[co]);
                        g_f2[(oy * FPN_W + ox) * C_FEAT + co] = relu_sat16(acc);
                    end
                end
            end

            // 6. Stage 4: FPN Concat [F1 || F2] -> 1x1 Det Head (64->8) + Threshold
            g_det_count  = 0;
            g_best_idx   = 0;
            g_best_score = -16'sd32768;
            for (oy = 0; oy < FPN_H; oy = oy + 1) begin
                for (ox = 0; ox < FPN_W; ox = ox + 1) begin
                    for (co = 0; co < DET_OUT; co = co + 1) begin
                        acc = 64'sd0;
                        for (ci = 0; ci < C_FEAT; ci = ci + 1) begin
                            fval = g_f1[(oy * FPN_W + ox) * C_FEAT + ci];
                            wval = g_dh_w[co * (2*C_FEAT) + ci];
                            acc  = acc + ($signed(fval) * $signed(wval));
                        end
                        for (ci = 0; ci < C_FEAT; ci = ci + 1) begin
                            fval = g_f2[(oy * FPN_W + ox) * C_FEAT + ci];
                            wval = g_dh_w[co * (2*C_FEAT) + (C_FEAT + ci)];
                            acc  = acc + ($signed(fval) * $signed(wval));
                        end
                        acc = arith_rshift(acc, 10) + $signed(g_dh_b[co]);
                        det_tmp[co] = sat16(acc);
                    end

                    if (det_tmp[0] >= thresh) begin
                        g_det_cell[g_det_count] = {oy[3:0], ox[3:0]};
                        for (co = 0; co < DET_OUT; co = co + 1)
                            g_det_val[g_det_count * DET_OUT + co] = det_tmp[co];
                        if ((g_det_count == 0) || (det_tmp[0] > g_best_score)) begin
                            g_best_score = det_tmp[0];
                            g_best_idx   = g_det_count;
                        end
                        g_det_count = g_det_count + 1;
                    end
                end
            end
        end
    endtask

    // =========================================================================
    // Execute One Frame on DUT and Verify Bit-Exact Match Against Golden
    // =========================================================================
    task run_and_check_frame;
        input integer        frame_id;
        input signed [15:0]  thresh;
        input integer        inject_bubbles;
        integer i, d, w, cyc;
        reg [15:0] rd_val, exp_cell_word;
        reg signed [15:0] exp_val;
        begin
            // Program threshold register (wt_layer == 4)
            write_wt(3'd4, 15'd0, thresh);
            stop_wt();

            // Run independent golden model
            run_golden_model(thresh);

            // Pulse start
            @(negedge clk);
            start = 1'b1;
            @(posedge clk);
            @(negedge clk);
            start = 1'b0;

            // Wait for S_CLEAR to complete (pt_ready asserted)
            cyc = 0;
            while (!pt_ready && cyc < 5000) begin
                @(posedge clk);
                cyc = cyc + 1;
            end
            if (!pt_ready) begin
                $display("FAIL: Frame %0d timed out waiting for pt_ready", frame_id);
                $finish;
            end

            // Stream 3D LiDAR point cloud (with optional bubble cycles)
            for (i = 0; i < frm_npts; i = i + 1) begin
                if (inject_bubbles && ((i == 5) || (i == 17) || (i == 41))) begin
                    @(negedge clk);
                    pt_valid = 1'b0;
                    pt_last  = 1'b0;
                    pt_data  = 64'd0;
                    @(posedge clk);
                end
                @(negedge clk);
                pt_valid = 1'b1;
                pt_last  = (i == (frm_npts - 1));
                pt_data  = {frm_pint[i], frm_pz[i], frm_py[i], frm_px[i]};
                @(posedge clk);
            end
            @(negedge clk);
            pt_valid = 1'b0;
            pt_last  = 1'b0;
            pt_data  = 64'd0;

            // Wait for done
            cyc = 0;
            while (!done && cyc < 50000) begin
                @(posedge clk);
                cyc = cyc + 1;
            end
            if (!done) begin
                $display("FAIL: Frame %0d timed out waiting for done", frame_id);
                $finish;
            end

            $display("Frame %0d completed in %0d cycles: active_pillars=%0d (exp %0d), det_count=%0d (exp %0d)",
                     frame_id, cyc, active_pillars, g_active_pillars, det_count, g_det_count);

            if (active_pillars !== g_active_pillars[10:0]) begin
                $display("FAIL: Frame %0d active_pillars mismatch: got=%0d exp=%0d",
                         frame_id, active_pillars, g_active_pillars);
                errors = errors + 1;
            end

            if (det_count !== g_det_count[8:0]) begin
                $display("FAIL: Frame %0d det_count mismatch: got=%0d exp=%0d",
                         frame_id, det_count, g_det_count);
                errors = errors + 1;
            end

            if (g_det_count == 0 || g_det_count >= 256) begin
                $display("FAIL: Frame %0d degenerate det_count=%0d (threshold must filter selectively)",
                         frame_id, g_det_count);
                errors = errors + 1;
            end

            // Check best_det_idx (word 9) and best_score (word 10)
            read_det_word(8'd0, 4'd9, rd_val);
            if (rd_val !== {8'd0, g_best_idx[7:0]}) begin
                $display("FAIL: Frame %0d best_det_idx mismatch: got=%0d exp=%0d",
                         frame_id, rd_val, g_best_idx);
                errors = errors + 1;
            end
            read_det_word(8'd0, 4'd10, rd_val);
            if ($signed(rd_val) !== g_best_score) begin
                $display("FAIL: Frame %0d best_score mismatch: got=%0d exp=%0d",
                         frame_id, $signed(rd_val), g_best_score);
                errors = errors + 1;
            end

            // Check EVERY emitted 3D detection in the FIFO
            for (d = 0; d < g_det_count; d = d + 1) begin
                exp_cell_word = {4'd0, g_det_cell[d][7:4], 4'd0, g_det_cell[d][3:0]};
                read_det_word(d[7:0], 4'd0, rd_val);
                if (rd_val !== exp_cell_word) begin
                    $display("FAIL: Frame %0d det[%0d] cell mismatch: got=0x%04h exp=0x%04h",
                             frame_id, d, rd_val, exp_cell_word);
                    errors = errors + 1;
                end
                for (w = 0; w < DET_OUT; w = w + 1) begin
                    exp_val = g_det_val[d * DET_OUT + w];
                    read_det_word(d[7:0], w[3:0] + 4'd1, rd_val);
                    if ($signed(rd_val) !== exp_val) begin
                        $display("FAIL: Frame %0d det[%0d] field %0d mismatch: got=%0d exp=%0d",
                                 frame_id, d, w, $signed(rd_val), exp_val);
                        errors = errors + 1;
                    end
                end
            end
        end
    endtask

    // =========================================================================
    // Build Synthetic 3D LiDAR Scenes
    // =========================================================================
    task build_frame1_scene;
        integer k;
        begin
            frm_npts = 0;

            // --- Out-of-ROI clipped points on all 6 ROI boundary faces ---
            add_pt(-16'sd16385,  16'sd0,      -16'sd1024, 16'sd800); // px < X_MIN
            add_pt( 16'sd16384,  16'sd0,      -16'sd1024, 16'sd800); // px == X_MAX
            add_pt( 16'sd0,     -16'sd16385,  -16'sd1024, 16'sd800); // py < Y_MIN
            add_pt( 16'sd0,      16'sd16384,  -16'sd1024, 16'sd800); // py == Y_MAX
            add_pt( 16'sd0,      16'sd0,      -16'sd3073, 16'sd800); // pz < Z_MIN
            add_pt( 16'sd0,      16'sd0,       16'sd1024, 16'sd800); // pz == Z_MAX

            // --- Cluster 1: Vehicle A around (-10..-8m, -8..-6m) ---
            // Over-full pillar (gx=6, gy=8): 12 back-to-back points -> capped at 8!
            for (k = 0; k < 12; k = k + 1) begin
                add_pt(-16'sd10240 + k * 16'sd70,
                       -16'sd8192  + k * 16'sd65,
                       -16'sd1536  + k * 16'sd120,
                        16'sd700   + k * 16'sd25);
            end
            // Pillar (gx=7, gy=8): 7 points (tests 1/7 reciprocal)
            for (k = 0; k < 7; k = k + 1) begin
                add_pt(-16'sd9216 + k * 16'sd110,
                       -16'sd8192 + k * 16'sd90,
                       -16'sd1400 + k * 16'sd130,
                        16'sd750  + k * 16'sd30);
            end
            // Pillar (gx=6, gy=9): 6 points (tests 1/6 reciprocal)
            for (k = 0; k < 6; k = k + 1) begin
                add_pt(-16'sd10200 + k * 16'sd120,
                       -16'sd7100  + k * 16'sd100,
                       -16'sd1200  + k * 16'sd140,
                        16'sd820   + k * 16'sd20);
            end
            // Pillar (gx=7, gy=9): 5 points (tests 1/5 reciprocal)
            for (k = 0; k < 5; k = k + 1) begin
                add_pt(-16'sd9100 + k * 16'sd130,
                       -16'sd7000 + k * 16'sd110,
                       -16'sd1100 + k * 16'sd150,
                        16'sd860  + k * 16'sd15);
            end
            // Pillar (gx=8, gy=8): 4 points (tests 1/4 reciprocal)
            for (k = 0; k < 4; k = k + 1) begin
                add_pt(-16'sd8100 + k * 16'sd150,
                       -16'sd8000 + k * 16'sd140,
                       -16'sd900  + k * 16'sd160,
                        16'sd680  + k * 16'sd35);
            end
            // Pillar (gx=8, gy=9): 3 points (tests 1/3 reciprocal)
            for (k = 0; k < 3; k = k + 1) begin
                add_pt(-16'sd8050 + k * 16'sd200,
                       -16'sd7150 + k * 16'sd180,
                       -16'sd800  + k * 16'sd190,
                        16'sd900  + k * 16'sd20);
            end
            // Pillar (gx=5, gy=8): 2 points (tests 1/2 reciprocal)
            add_pt(-16'sd11100, -16'sd8000, -16'sd1000, 16'sd740);
            add_pt(-16'sd10500, -16'sd7500, -16'sd600,  16'sd880);
            // Pillar (gx=5, gy=9): 1 point (tests 1/1 reciprocal)
            add_pt(-16'sd10800, -16'sd6800, -16'sd700,  16'sd920);

            // --- Cluster 2: Vehicle B around (+6..+8m, +8..+10m) ---
            for (k = 0; k < 6; k = k + 1) begin
                add_pt(16'sd6200 + k * 16'sd120,
                       16'sd8300 + k * 16'sd110,
                      -16'sd1100 + k * 16'sd180,
                       16'sd950  + k * 16'sd10);
            end
            for (k = 0; k < 5; k = k + 1) begin
                add_pt(16'sd7300 + k * 16'sd140,
                       16'sd8400 + k * 16'sd120,
                      -16'sd950  + k * 16'sd160,
                       16'sd900  + k * 16'sd18);
            end
            for (k = 0; k < 4; k = k + 1) begin
                add_pt(16'sd6400 + k * 16'sd160,
                       16'sd9400 + k * 16'sd130,
                      -16'sd800  + k * 16'sd150,
                       16'sd880  + k * 16'sd22);
            end
            for (k = 0; k < 3; k = k + 1) begin
                add_pt(16'sd7500 + k * 16'sd180,
                       16'sd9500 + k * 16'sd140,
                      -16'sd700  + k * 16'sd190,
                       16'sd860  + k * 16'sd25);
            end

            // --- Cluster 3: Pedestrian around (+1.2m, -11.4m) ---
            add_pt(16'sd1200, -16'sd11600, -16'sd1500, 16'sd980);
            add_pt(16'sd1350, -16'sd11450, -16'sd500,  16'sd1000);
            add_pt(16'sd1500, -16'sd11300,  16'sd400,  16'sd960);
            add_pt(16'sd2200, -16'sd11500, -16'sd200,  16'sd920);

            // --- Grid corner/border pillars (tests 3x3 conv zero-padding edges!) ---
            // (gx=0, gy=0): top-left corner (-16.0m, -16.0m)
            add_pt(-16'sd16384, -16'sd16384, -16'sd3072, 16'sd850);
            add_pt(-16'sd15800, -16'sd15700, -16'sd1000, 16'sd910);
            // (gx=31, gy=31): bottom-right corner (+15.x m, +15.x m)
            add_pt( 16'sd15500,  16'sd15600,  16'sd1023, 16'sd890);
            add_pt( 16'sd16383,  16'sd16383, -16'sd500,  16'sd930);
            // (gx=31, gy=0) and (gx=0, gy=31)
            add_pt( 16'sd15900, -16'sd15900, -16'sd400,  16'sd870);
            add_pt(-16'sd15900,  16'sd15900, -16'sd400,  16'sd870);
        end
    endtask

    task build_frame2_scene;
        integer k;
        begin
            frm_npts = 0;

            // Completely distinct location: single compact vehicle near (-2..0m, +2..+4m)
            // None of Frame 1's active pillars are touched!
            for (k = 0; k < 5; k = k + 1) begin
                add_pt(-16'sd1800 + k * 16'sd120,
                        16'sd2200 + k * 16'sd110,
                       -16'sd1000 + k * 16'sd200,
                        16'sd960  + k * 16'sd12);
            end
            for (k = 0; k < 4; k = k + 1) begin
                add_pt(-16'sd800 + k * 16'sd150,
                        16'sd2300 + k * 16'sd130,
                       -16'sd900 + k * 16'sd180,
                        16'sd940 + k * 16'sd15);
            end
            for (k = 0; k < 3; k = k + 1) begin
                add_pt(-16'sd1700 + k * 16'sd180,
                        16'sd3300 + k * 16'sd150,
                       -16'sd700 + k * 16'sd210,
                        16'sd990);
            end
            // Plus one out-of-ROI point
            add_pt(16'sd20000, 16'sd20000, 16'sd0, 16'sd1000);
        end
    endtask

    // =========================================================================
    // Main Test Sequence
    // =========================================================================
    initial begin
        rst_n    = 1'b0;
        wt_we    = 1'b0;
        wt_layer = 3'd0;
        wt_addr  = 15'd0;
        wt_data  = 16'd0;
        start    = 1'b0;
        pt_valid = 1'b0;
        pt_last  = 1'b0;
        pt_data  = 64'd0;
        errors   = 0;

        repeat (5) @(posedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);

        // Load all 4 layers' weights and biases
        gen_and_load_weights();

        // Frame 1: Rich 3-cluster scene with bubbles & all edge cases
        build_frame1_scene();
        run_and_check_frame(1, 16'sd256, 1);

        // Frame 2: Clean state reset check without asserting rst_n
        build_frame2_scene();
        run_and_check_frame(2, 16'sd128, 0);

        if (errors == 0) begin
            $display("PASS");
        end else begin
            $display("FAIL: %0d mismatches detected", errors);
        end
        $finish;
    end
endmodule
