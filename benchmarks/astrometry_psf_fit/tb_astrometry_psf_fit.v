`timescale 1ns/1ps

module tb_astrometry_psf_fit;
    localparam N_TILES   = 4;
    localparam TILE_W    = 2;
    localparam N_PIX     = 8;
    localparam LOG_PIX   = 3;
    localparam W         = 6;
    localparam CUT_DEPTH = 16;
    localparam ADDR_W    = 4;
    localparam SUM_W     = 2 * W + LOG_PIX; // 15

    reg                     clk;
    reg                     rst;

    reg                     cut_shift_en;
    reg  [W-1:0]            cut_pix_data;
    reg                     cut_commit;
    reg  [TILE_W-1:0]       cut_tile;
    reg  [ADDR_W-1:0]       cut_addr;

    reg                     tpl_we;
    reg                     tpl_sel;
    reg  [LOG_PIX-1:0]      tpl_idx;
    reg  [W-1:0]            tpl_data;

    reg                     start;
    reg  [ADDR_W:0]         n_cutouts;
    wire                    busy;
    wire                    done;

    reg  [TILE_W-1:0]       rd_tile;
    reg  [ADDR_W-1:0]       rd_addr;
    wire signed [15:0]      rd_flux_mem;
    wire signed [SUM_W-1:0] rd_best_flux;
    wire signed [SUM_W-1:0] rd_best_grad_x;
    wire [ADDR_W-1:0]       rd_best_id;
    wire signed [13:0]      rd_centroid_dx;

    astrometry_psf_fit #(
        .N_TILES   (N_TILES),
        .TILE_W    (TILE_W),
        .N_PIX     (N_PIX),
        .LOG_PIX   (LOG_PIX),
        .W         (W),
        .CUT_DEPTH (CUT_DEPTH),
        .ADDR_W    (ADDR_W)
    ) dut (
        .clk            (clk),
        .rst            (rst),
        .cut_shift_en   (cut_shift_en),
        .cut_pix_data   (cut_pix_data),
        .cut_commit     (cut_commit),
        .cut_tile       (cut_tile),
        .cut_addr       (cut_addr),
        .tpl_we         (tpl_we),
        .tpl_sel        (tpl_sel),
        .tpl_idx        (tpl_idx),
        .tpl_data       (tpl_data),
        .start          (start),
        .n_cutouts      (n_cutouts),
        .busy           (busy),
        .done           (done),
        .rd_tile        (rd_tile),
        .rd_addr        (rd_addr),
        .rd_flux_mem    (rd_flux_mem),
        .rd_best_flux   (rd_best_flux),
        .rd_best_grad_x (rd_best_grad_x),
        .rd_best_id     (rd_best_id),
        .rd_centroid_dx (rd_centroid_dx)
    );

    // Also instantiate default 18-bit centroid divider directly for exhaustive edge checks
    reg  signed [17:0] div18_flux;
    reg  signed [17:0] div18_grad;
    wire signed [13:0] div18_dx;

    astro_centroid_div #(
        .SUM_W (18)
    ) u_div18 (
        .best_flux   (div18_flux),
        .best_grad_x (div18_grad),
        .centroid_dx (div18_dx)
    );

    // Secondary DUT verifying multi-group readout (N_GRP=2, HI_SZ=4, PAD_TILES=32 > 18)
    // and default SUM_W=18 flux_sum[17:2] photometry truncation
    reg                m_cut_shift_en;
    reg  [5:0]         m_cut_pix_data;
    reg                m_cut_commit;
    reg  [5:0]         m_cut_tile;
    reg  [1:0]         m_cut_addr;
    reg                m_tpl_we;
    reg                m_tpl_sel;
    reg  [5:0]         m_tpl_idx;
    reg  [5:0]         m_tpl_data;
    reg                m_start;
    reg  [2:0]         m_n_cutouts;
    wire               m_busy;
    wire               m_done;
    reg  [5:0]         m_rd_tile;
    reg  [1:0]         m_rd_addr;
    wire signed [15:0] m_rd_flux_mem;
    wire signed [17:0] m_rd_best_flux;
    wire signed [17:0] m_rd_best_grad_x;
    wire [1:0]         m_rd_best_id;
    wire signed [13:0] m_rd_centroid_dx;

    astrometry_psf_fit #(
        .N_TILES   (18),
        .TILE_W    (6),
        .N_PIX     (64),
        .LOG_PIX   (6),
        .W         (6),
        .CUT_DEPTH (4),
        .ADDR_W    (2)
    ) dut_multi (
        .clk            (clk),
        .rst            (rst),
        .cut_shift_en   (m_cut_shift_en),
        .cut_pix_data   (m_cut_pix_data),
        .cut_commit     (m_cut_commit),
        .cut_tile       (m_cut_tile),
        .cut_addr       (m_cut_addr),
        .tpl_we         (m_tpl_we),
        .tpl_sel        (m_tpl_sel),
        .tpl_idx        (m_tpl_idx),
        .tpl_data       (m_tpl_data),
        .start          (m_start),
        .n_cutouts      (m_n_cutouts),
        .busy           (m_busy),
        .done           (m_done),
        .rd_tile        (m_rd_tile),
        .rd_addr        (m_rd_addr),
        .rd_flux_mem    (m_rd_flux_mem),
        .rd_best_flux   (m_rd_best_flux),
        .rd_best_grad_x (m_rd_best_grad_x),
        .rd_best_id     (m_rd_best_id),
        .rd_centroid_dx (m_rd_centroid_dx)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Golden reference storage
    integer ref_cut      [0:N_TILES-1][0:CUT_DEPTH-1][0:N_PIX-1];
    integer ref_psf      [0:N_PIX-1];
    integer ref_dpsf_x   [0:N_PIX-1];
    integer ref_phot     [0:N_TILES-1][0:CUT_DEPTH-1];
    integer ref_best_f   [0:N_TILES-1];
    integer ref_best_gx  [0:N_TILES-1];
    integer ref_best_id  [0:N_TILES-1];
    integer ref_dx       [0:N_TILES-1];

    integer errors;
    integer seed;

    function integer calc_centroid_dx;
        input integer flux_i;
        input integer grad_i;
        integer abs_f, abs_g, den, mag, neg;
        begin
            abs_f = (flux_i < 0) ? -flux_i : flux_i;
            abs_g = (grad_i < 0) ? -grad_i : grad_i;
            den   = (abs_f == 0) ? 1 : abs_f;
            mag   = (abs_g * 256) / den;
            if (mag > 8191)
                mag = 8191;
            neg = (((grad_i < 0) ? 1 : 0) ^ ((flux_i < 0) ? 1 : 0)) && (mag != 0);
            calc_centroid_dx = neg ? -mag : mag;
        end
    endfunction

    function integer rand_s6;
        input integer dummy;
        integer r;
        begin
            r = $random(seed);
            r = r & 63;
            if (r >= 32)
                rand_s6 = r - 64;
            else
                rand_s6 = r;
        end
    endfunction

    task load_template;
        input integer sel; // 0 = PSF, 1 = dPSF_x
        input integer idx;
        input integer val;
        begin
            @(negedge clk);
            tpl_we   = 1'b1;
            tpl_sel  = sel[0];
            tpl_idx  = idx[LOG_PIX-1:0];
            tpl_data = val[W-1:0];
            @(posedge clk);
            @(negedge clk);
            tpl_we   = 1'b0;
            if (sel == 0)
                ref_psf[idx] = val;
            else
                ref_dpsf_x[idx] = val;
        end
    endtask

    task load_cutout;
        input integer t_idx;
        input integer a_idx;
        input integer p0, p1, p2, p3, p4, p5, p6, p7;
        integer px [0:N_PIX-1];
        integer p;
        begin
            px[0] = p0; px[1] = p1; px[2] = p2; px[3] = p3;
            px[4] = p4; px[5] = p5; px[6] = p6; px[7] = p7;
            for (p = 0; p < N_PIX; p = p + 1) begin
                ref_cut[t_idx][a_idx][p] = px[p];
                @(negedge clk);
                cut_shift_en = 1'b1;
                cut_pix_data = px[p][W-1:0];
                @(posedge clk);
            end
            @(negedge clk);
            cut_shift_en = 1'b0;
            cut_commit   = 1'b1;
            cut_tile     = t_idx[TILE_W-1:0];
            cut_addr     = a_idx[ADDR_W-1:0];
            @(posedge clk);
            @(negedge clk);
            cut_commit   = 1'b0;
        end
    endtask

    task run_scan;
        input integer n_cuts;
        integer eff_n, t, a, p, f_sum, gx_sum, wait_cyc;
        begin
            eff_n = (n_cuts > CUT_DEPTH) ? CUT_DEPTH : n_cuts;
            // Compute golden model
            for (t = 0; t < N_TILES; t = t + 1) begin
                if (eff_n == 0) begin
                    ref_best_f[t]  = 0;
                    ref_best_gx[t] = 0;
                    ref_best_id[t] = 0;
                    ref_dx[t]      = 0;
                end else begin
                    for (a = 0; a < eff_n; a = a + 1) begin
                        f_sum  = 0;
                        gx_sum = 0;
                        for (p = 0; p < N_PIX; p = p + 1) begin
                            f_sum  = f_sum  + ref_cut[t][a][p] * ref_psf[p];
                            gx_sum = gx_sum + ref_cut[t][a][p] * ref_dpsf_x[p];
                        end
                        if (SUM_W >= 16)
                            ref_phot[t][a] = f_sum >>> (SUM_W - 16);
                        else
                            ref_phot[t][a] = f_sum;
                        if (a == 0 || f_sum > ref_best_f[t]) begin
                            ref_best_f[t]  = f_sum;
                            ref_best_gx[t] = gx_sum;
                            ref_best_id[t] = a;
                        end
                    end
                    ref_dx[t] = calc_centroid_dx(ref_best_f[t], ref_best_gx[t]);
                end
            end

            // Launch DUT scan
            @(negedge clk);
            n_cutouts = n_cuts[ADDR_W:0];
            start     = 1'b1;
            @(posedge clk);
            @(negedge clk);
            start     = 1'b0;

            if (!busy) begin
                $display("FAIL: busy did not assert after start (n_cuts=%0d)", n_cuts);
                errors = errors + 1;
            end

            wait_cyc = 0;
            while (!done && wait_cyc < 200) begin
                @(posedge clk);
                wait_cyc = wait_cyc + 1;
            end
            @(negedge clk);
            if (!done || busy) begin
                $display("FAIL: scan did not finish cleanly (done=%b busy=%b cyc=%0d)", done, busy, wait_cyc);
                errors = errors + 1;
            end
        end
    endtask

    task check_readout_all;
        input integer check_phot_depth;
        input [8*32-1:0] label;
        integer t, a, idx, n_req;
        integer req_t [0:N_TILES*CUT_DEPTH-1];
        integer req_a [0:N_TILES*CUT_DEPTH-1];
        integer check_idx, ct, ca;
        begin
            // Back-to-back pipelined readout across all tiles and checked addresses
            n_req = 0;
            for (t = 0; t < N_TILES; t = t + 1) begin
                if (check_phot_depth == 0) begin
                    req_t[n_req] = t;
                    req_a[n_req] = 0;
                    n_req = n_req + 1;
                end else begin
                    for (a = 0; a < check_phot_depth; a = a + 1) begin
                        req_t[n_req] = t;
                        req_a[n_req] = a;
                        n_req = n_req + 1;
                    end
                end
            end

            for (idx = 0; idx < n_req + 3; idx = idx + 1) begin
                @(negedge clk);
                if (idx < n_req) begin
                    rd_tile = req_t[idx][TILE_W-1:0];
                    rd_addr = req_a[idx][ADDR_W-1:0];
                end else begin
                    rd_tile = {TILE_W{1'b0}};
                    rd_addr = {ADDR_W{1'b0}};
                end
                @(posedge clk);
                #1;
                if (idx >= 3) begin
                    // Cycle 0->1 (idx=0 posedge): phot_mem sync read + rd_tile_d1
                    // Cycle 1->2 (idx=1 posedge): grp_*_r
                    // Cycle 2->3 (idx=2 posedge): sel_*_r
                    // Cycle 3->4 (idx=3 posedge): rd_* outputs valid!
                    check_idx = idx - 3;
                    ct = req_t[check_idx];
                    ca = req_a[check_idx];

                    if (check_phot_depth > 0) begin
                        if ($signed(rd_flux_mem) !== ref_phot[ct][ca]) begin
                            $display("FAIL [%0s] tile=%0d addr=%0d rd_flux_mem=%0d exp=%0d",
                                     label, ct, ca, $signed(rd_flux_mem), ref_phot[ct][ca]);
                            errors = errors + 1;
                        end
                    end
                    if ($signed(rd_best_flux) !== ref_best_f[ct]) begin
                        $display("FAIL [%0s] tile=%0d rd_best_flux=%0d exp=%0d",
                                 label, ct, $signed(rd_best_flux), ref_best_f[ct]);
                        errors = errors + 1;
                    end
                    if ($signed(rd_best_grad_x) !== ref_best_gx[ct]) begin
                        $display("FAIL [%0s] tile=%0d rd_best_grad_x=%0d exp=%0d",
                                 label, ct, $signed(rd_best_grad_x), ref_best_gx[ct]);
                        errors = errors + 1;
                    end
                    if (rd_best_id !== ref_best_id[ct][ADDR_W-1:0]) begin
                        $display("FAIL [%0s] tile=%0d rd_best_id=%0d exp=%0d",
                                 label, ct, rd_best_id, ref_best_id[ct]);
                        errors = errors + 1;
                    end
                    if ($signed(rd_centroid_dx) !== ref_dx[ct]) begin
                        $display("FAIL [%0s] tile=%0d rd_centroid_dx=%0d exp=%0d (f=%0d gx=%0d)",
                                 label, ct, $signed(rd_centroid_dx), ref_dx[ct],
                                 ref_best_f[ct], ref_best_gx[ct]);
                        errors = errors + 1;
                    end
                end
            end
        end
    endtask

    task check_div18;
        input integer f_val;
        input integer g_val;
        integer exp_dx;
        begin
            div18_flux = f_val[17:0];
            div18_grad = g_val[17:0];
            #1;
            exp_dx = calc_centroid_dx(f_val, g_val);
            if ($signed(div18_dx) !== exp_dx) begin
                $display("FAIL [div18] flux=%0d grad=%0d got=%0d exp=%0d",
                         f_val, g_val, $signed(div18_dx), exp_dx);
                errors = errors + 1;
            end
        end
    endtask

    integer t, a, p, trial, nc;
    integer rp [0:N_PIX-1];
    integer rf, rg;

    initial begin
        errors       = 0;
        seed         = 32'h1357_9BDF;
        rst          = 1'b1;
        cut_shift_en = 1'b0;
        cut_pix_data = {W{1'b0}};
        cut_commit   = 1'b0;
        cut_tile     = {TILE_W{1'b0}};
        cut_addr     = {ADDR_W{1'b0}};
        tpl_we       = 1'b0;
        tpl_sel      = 1'b0;
        tpl_idx      = {LOG_PIX{1'b0}};
        tpl_data     = {W{1'b0}};
        start        = 1'b0;
        n_cutouts    = {(ADDR_W+1){1'b0}};
        rd_tile      = {TILE_W{1'b0}};
        rd_addr      = {ADDR_W{1'b0}};
        div18_flux     = 18'sd0;
        div18_grad     = 18'sd0;
        m_cut_shift_en = 1'b0;
        m_cut_pix_data = 6'd0;
        m_cut_commit   = 1'b0;
        m_cut_tile     = 6'd0;
        m_cut_addr     = 2'd0;
        m_tpl_we       = 1'b0;
        m_tpl_sel      = 1'b0;
        m_tpl_idx      = 6'd0;
        m_tpl_data     = 6'd0;
        m_start        = 1'b0;
        m_n_cutouts    = 3'd0;
        m_rd_tile      = 6'd0;
        m_rd_addr      = 2'd0;

        repeat (4) @(posedge clk);
        @(negedge clk);
        rst = 1'b0;
        @(posedge clk);

        // =====================================================================
        // Test 1: Full scan (n_cutouts = 16) with symmetric PSF & antisymmetric dPSF/dx
        // =====================================================================
        // PSF template: Moffat/Gaussian-like profile
        load_template(0, 0,  2);
        load_template(0, 1,  8);
        load_template(0, 2, 20);
        load_template(0, 3, 31);
        load_template(0, 4, 31);
        load_template(0, 5, 20);
        load_template(0, 6,  8);
        load_template(0, 7,  2);

        // dPSF/dx template: antisymmetric gradient
        load_template(1, 0, -4);
        load_template(1, 1, -12);
        load_template(1, 2, -22);
        load_template(1, 3, -10);
        load_template(1, 4,  10);
        load_template(1, 5,  22);
        load_template(1, 6,  12);
        load_template(1, 7,   4);

        for (t = 0; t < N_TILES; t = t + 1) begin
            for (a = 0; a < CUT_DEPTH; a = a + 1) begin
                // Vary brightness and centroid shift across cutouts
                load_cutout(t, a,
                    (a == (t * 3 + 2)) ? (t - 2) : 0,
                    (a == (t * 3 + 2)) ? (5 + t) : (a - 8),
                    (a == (t * 3 + 2)) ? (16 - t * 2) : (a - 6),
                    (a == (t * 3 + 2)) ? 28 : 10,
                    (a == (t * 3 + 2)) ? (26 + t) : 10,
                    (a == (t * 3 + 2)) ? (12 + t * 3) : (6 - a),
                    (a == (t * 3 + 2)) ? (4 + t * 2) : (4 - a),
                    (a == (t * 3 + 2)) ? t : 0
                );
            end
        end

        run_scan(CUT_DEPTH);
        check_readout_all(CUT_DEPTH, "full_scan");

        // =====================================================================
        // Test 2: Partial scans (n_cutouts = 5 and n_cutouts = 1)
        // Verify brightest cutout beyond n_cutouts is ignored and phot_mem[5..15] untouched
        // =====================================================================
        load_cutout(0, 10, 31, 31, 31, 31, 31, 31, 31, 31);
        load_cutout(1, 12, 31, 31, 31, 31, 31, 31, 31, 31);
        run_scan(5);
        check_readout_all(CUT_DEPTH, "partial_5");

        run_scan(1);
        check_readout_all(CUT_DEPTH, "partial_1");

        // =====================================================================
        // Test 3: Empty scan (n_cutouts = 0)
        // =====================================================================
        run_scan(0);
        check_readout_all(0, "empty_0");

        // =====================================================================
        // Test 4: Tie-breaking (lowest ID wins, preserves lowest-ID grad_x)
        // =====================================================================
        // Simple template: PSF = [1, 1, 0, 0, 0, 0, 0, 0], dPSF_x = [0, 0, 1, 0, 0, 0, 0, 0]
        for (p = 0; p < N_PIX; p = p + 1) begin
            load_template(0, p, (p < 2) ? 10 : 0);
            load_template(1, p, (p == 2) ? 10 : 0);
        end

        for (t = 0; t < N_TILES; t = t + 1) begin
            for (a = 0; a < CUT_DEPTH; a = a + 1) begin
                load_cutout(t, a, 1, 1, a - 8, 0, 0, 0, 0, 0);
            end
        end
        // Tile 0: tie at addrs 3, 7, 12 with distinct grad_x -> must pick addr 3
        load_cutout(0,  3, 20, 20,  5, 0, 0, 0, 0, 0);
        load_cutout(0,  7, 20, 20, -9, 0, 0, 0, 0, 0);
        load_cutout(0, 12, 20, 20, 15, 0, 0, 0, 0, 0);
        // Tile 1: tie at addrs 0 and 15 -> must pick addr 0
        load_cutout(1,  0, 15, 15, -6, 0, 0, 0, 0, 0);
        load_cutout(1, 15, 15, 15, 12, 0, 0, 0, 0, 0);
        // Tile 2: all 16 identical flux -> must pick addr 0
        // Tile 3: tie between addrs 5 and 9 -> must pick addr 5
        load_cutout(3,  5, 25, 25,  7, 0, 0, 0, 0, 0);
        load_cutout(3,  9, 25, 25, -7, 0, 0, 0, 0, 0);

        run_scan(CUT_DEPTH);
        check_readout_all(CUT_DEPTH, "tie_break");

        // =====================================================================
        // Test 5: All-negative fluxes & all 4 sign combinations + zero-flux saturation
        // =====================================================================
        for (t = 0; t < N_TILES; t = t + 1) begin
            for (a = 0; a < CUT_DEPTH; a = a + 1) begin
                // All negative fluxes (around -400..-600)
                load_cutout(t, a, -25, -25, a - 7, 0, 0, 0, 0, 0);
            end
        end
        // Tile 0: least negative flux (-200) with negative grad (-100) -> +dx
        load_cutout(0, 6, -10, -10, -10, 0, 0, 0, 0, 0);
        // Tile 1: least negative flux (-200) with positive grad (+100) -> -dx
        load_cutout(1, 9, -10, -10,  10, 0, 0, 0, 0, 0);
        // Tile 2: all-negative tie at addrs 4 and 11 -> must pick addr 4
        load_cutout(2,  4, -15, -15,  -8, 0, 0, 0, 0, 0);
        load_cutout(2, 11, -15, -15,  +8, 0, 0, 0, 0, 0);
        // Tile 3: zero flux (best = 0) with large negative grad -> saturate -8191
        load_cutout(3, 14, 0, 0, -20, 0, 0, 0, 0, 0);

        run_scan(CUT_DEPTH);
        check_readout_all(CUT_DEPTH, "all_neg_and_zero_sat");

        // =====================================================================
        // Test 6: Zero-flux small/large/zero grad & extreme signed -32/+31 corners
        // =====================================================================
        for (p = 0; p < N_PIX; p = p + 1) begin
            load_template(0, p, (p < 4) ? -32 : 0);
            load_template(1, p, (p >= 4) ? 1 : 0);
        end
        for (t = 0; t < N_TILES; t = t + 1) begin
            for (a = 0; a < CUT_DEPTH; a = a + 1) begin
                load_cutout(t, a, 10, 10, 10, 10, 0, 0, 0, 0); // negative flux -1280
            end
        end
        // Tile 0: exact zero flux, zero grad -> dx = 0
        load_cutout(0, 2, 0, 0, 0, 0, 0, 0, 0, 0);
        // Tile 1: exact zero flux, small positive grad (+5) -> +1280 (no saturation)
        load_cutout(1, 3, 0, 0, 0, 0, 5, 0, 0, 0);
        // Tile 2: exact zero flux, large positive grad (+60) -> +8191 (saturated)
        load_cutout(2, 4, 0, 0, 0, 0, 30, 30, 0, 0);
        // Tile 3: extreme signed -32 * -32 = +1024 per pixel (+4096 total)
        load_cutout(3, 5, -32, -32, -32, -32, -32, -32, -32, -32);

        run_scan(CUT_DEPTH);
        check_readout_all(CUT_DEPTH, "corners_zero_sat");

        // Also test full all-8-pixel extreme (-32 * -32 * 8 = +8192 and -32 * +31 * 8 = -7936)
        for (p = 0; p < N_PIX; p = p + 1) begin
            load_template(0, p, -32);
            load_template(1, p, -32);
        end
        for (t = 0; t < N_TILES; t = t + 1) begin
            for (a = 0; a < 4; a = a + 1) begin
                if (t == 0)
                    load_cutout(t, a, -32, -32, -32, -32, -32, -32, -32, -32);
                else if (t == 1)
                    load_cutout(t, a,  31,  31,  31,  31,  31,  31,  31,  31);
                else if (t == 2)
                    load_cutout(t, a, -32,  31, -32,  31, -32,  31, -32,  31);
                else
                    load_cutout(t, a,   0,   0,   0,   0,   0,   0,   0,   0);
            end
        end
        run_scan(4);
        check_readout_all(4, "extreme_s6");

        // =====================================================================
        // Test 7: Exhaustive corner & random verification of default 18-bit divider
        // =====================================================================
        check_div18(      0,       0);
        check_div18(      0,       1);
        check_div18(      0,      -1);
        check_div18(      0,      31);
        check_div18(      0,     -31);
        check_div18(      0,      32);
        check_div18(      0,     -32);
        check_div18(      0,  131071);
        check_div18(      0, -131072);
        check_div18(      1,      31);
        check_div18(      1,      32);
        check_div18(     -1,      32);
        check_div18(     -1,     -32);
        check_div18(    256,    8191);
        check_div18(    256,    8192);
        check_div18(   -256,    8191);
        check_div18(   -256,    8192);
        check_div18(-131072,  131071);
        check_div18(-131072, -131072);
        check_div18( 131071, -131072);
        check_div18(  65536,   65536);
        check_div18(  65536,  -63488);
        check_div18(   1000,       1);
        check_div18(   1000,      -1);
        check_div18(  -1000,      -4);

        for (trial = 0; trial < 200; trial = trial + 1) begin
            rf = $random(seed);
            rg = $random(seed);
            // Sign-extend 18-bit
            rf = ((rf & 18'h3FFFF) >= 131072) ? ((rf & 18'h3FFFF) - 262144) : (rf & 18'h3FFFF);
            rg = ((rg & 18'h3FFFF) >= 131072) ? ((rg & 18'h3FFFF) - 262144) : (rg & 18'h3FFFF);
            check_div18(rf, rg);
        end

        // =====================================================================
        // Test 8: 15 randomized full trials against golden reference
        // =====================================================================
        for (trial = 0; trial < 15; trial = trial + 1) begin
            for (p = 0; p < N_PIX; p = p + 1) begin
                load_template(0, p, rand_s6(0));
                load_template(1, p, rand_s6(0));
            end

            for (t = 0; t < N_TILES; t = t + 1) begin
                for (a = 0; a < CUT_DEPTH; a = a + 1) begin
                    for (p = 0; p < N_PIX; p = p + 1)
                        rp[p] = rand_s6(0);
                    load_cutout(t, a, rp[0], rp[1], rp[2], rp[3], rp[4], rp[5], rp[6], rp[7]);
                end
            end

            nc = ($random(seed) & 15) + 1; // 1..16
            run_scan(nc);
            check_readout_all(nc, "random_trial");
        end

        // =====================================================================
        // Test 9: Multi-group readout (N_GRP=2, HI_SZ=4, PAD_TILES=32 > 18) &
        //         default SUM_W=18 flux_sum[17:2] photometry truncation
        // =====================================================================
        for (p = 0; p < 64; p = p + 1) begin
            @(negedge clk);
            m_tpl_we   = 1'b1;
            m_tpl_sel  = 1'b0;
            m_tpl_idx  = p[5:0];
            m_tpl_data = 6'sd10; // PSF = +10 everywhere
            @(posedge clk);
            @(negedge clk);
            m_tpl_sel  = 1'b1;
            m_tpl_data = (p < 32) ? -6'sd5 : 6'sd5; // antisymmetric dPSF_x
            @(posedge clk);
        end
        @(negedge clk);
        m_tpl_we = 1'b0;

        // Load tile 0 (group 0) and tile 17 (group 1) with distinct cutouts
        // Tile 0, addr 0..3: addr 2 brightest (all +20 -> flux = 64*20*10 = 12800, grad = 0)
        // Tile 17, addr 0..3: addr 1 brightest (first 32 pix = +10, last 32 = +25 ->
        //   flux = 32*100 + 32*250 = 11200, grad = 32*(-50) + 32*(125) = +2400)
        //   addr 0 negative flux (-6400 -> flux_q = -6400 >>> 2 = -1600)
        for (a = 0; a < 4; a = a + 1) begin
            // Tile 0
            for (p = 0; p < 64; p = p + 1) begin
                @(negedge clk);
                m_cut_shift_en = 1'b1;
                m_cut_pix_data = (a == 2) ? 6'sd20 : 6'sd3;
                @(posedge clk);
            end
            @(negedge clk);
            m_cut_shift_en = 1'b0;
            m_cut_commit   = 1'b1;
            m_cut_tile     = 6'd0;
            m_cut_addr     = a[1:0];
            @(posedge clk);
            @(negedge clk);
            m_cut_commit   = 1'b0;

            // Tile 17
            for (p = 0; p < 64; p = p + 1) begin
                @(negedge clk);
                m_cut_shift_en = 1'b1;
                if (a == 0)
                    m_cut_pix_data = -6'sd10;
                else if (a == 1)
                    m_cut_pix_data = (p < 32) ? 6'sd10 : 6'sd25;
                else
                    m_cut_pix_data = 6'sd1;
                @(posedge clk);
            end
            @(negedge clk);
            m_cut_shift_en = 1'b0;
            m_cut_commit   = 1'b1;
            m_cut_tile     = 6'd17;
            m_cut_addr     = a[1:0];
            @(posedge clk);
            @(negedge clk);
            m_cut_commit   = 1'b0;
        end

        @(negedge clk);
        m_n_cutouts = 3'd4;
        m_start     = 1'b1;
        @(posedge clk);
        @(negedge clk);
        m_start     = 1'b0;
        while (!m_done) @(posedge clk);

        // Check tile 0, addr 2 (group 0)
        @(negedge clk); m_rd_tile = 6'd0;  m_rd_addr = 2'd2;
        repeat (4) @(posedge clk); #1;
        if ($signed(m_rd_flux_mem) !== 3200 || $signed(m_rd_best_flux) !== 12800 ||
            $signed(m_rd_best_grad_x) !== 0 || m_rd_best_id !== 2'd2 ||
            $signed(m_rd_centroid_dx) !== 0) begin
            $display("FAIL [multi_grp tile 0] mem=%0d f=%0d gx=%0d id=%0d dx=%0d",
                     $signed(m_rd_flux_mem), $signed(m_rd_best_flux),
                     $signed(m_rd_best_grad_x), m_rd_best_id, $signed(m_rd_centroid_dx));
            errors = errors + 1;
        end

        // Check tile 17, addr 0 (group 1, negative flux_q = -6400 >>> 2 = -1600,
        // peak at addr 1: flux = 11200, grad = 2400, dx = floor(2400*256/11200) = 54)
        @(negedge clk); m_rd_tile = 6'd17; m_rd_addr = 2'd0;
        repeat (4) @(posedge clk); #1;
        if ($signed(m_rd_flux_mem) !== -1600 || $signed(m_rd_best_flux) !== 11200 ||
            $signed(m_rd_best_grad_x) !== 2400 || m_rd_best_id !== 2'd1 ||
            $signed(m_rd_centroid_dx) !== 54) begin
            $display("FAIL [multi_grp tile 17] mem=%0d f=%0d gx=%0d id=%0d dx=%0d",
                     $signed(m_rd_flux_mem), $signed(m_rd_best_flux),
                     $signed(m_rd_best_grad_x), m_rd_best_id, $signed(m_rd_centroid_dx));
            errors = errors + 1;
        end

        // Check out-of-range padded tile (tile 20 in group 1, tile 40 in padded group 2) -> all 0
        @(negedge clk); m_rd_tile = 6'd20; m_rd_addr = 2'd0;
        repeat (4) @(posedge clk); #1;
        if (m_rd_flux_mem !== 16'sd0 || m_rd_best_flux !== 18'sd0 || m_rd_centroid_dx !== 14'sd0) begin
            $display("FAIL [multi_grp pad tile 20] got non-zero");
            errors = errors + 1;
        end
        @(negedge clk); m_rd_tile = 6'd40; m_rd_addr = 2'd0;
        repeat (4) @(posedge clk); #1;
        if (m_rd_flux_mem !== 16'sd0 || m_rd_best_flux !== 18'sd0 || m_rd_centroid_dx !== 14'sd0) begin
            $display("FAIL [multi_grp pad group tile 40] got non-zero");
            errors = errors + 1;
        end

        if (errors == 0) begin
            $display("PASS");
        end else begin
            $display("FAIL: %0d errors", errors);
        end
        $finish;
    end
endmodule
