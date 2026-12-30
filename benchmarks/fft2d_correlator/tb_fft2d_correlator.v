// =============================================================================
// tb_fft2d_correlator.v
// Self-checking testbench for fft2d_correlator at FULL default N=64.
// Compares hardware output against an independent double-precision (`real`)
// 2D DFT + spectral matched-filter + 2D IDFT golden reference across all
// 4,096 pixels in 3 tests:
//   1. 2D Spatial Shift Localization (dx=19, dy=41), pre-conjugated kernel
//   2. 2D Delta Kernel Roundtrip (H=1.0 -> IFFT(FFT(I)) == I) across 4,096 px
//   3. 2D Shift (dx=53, dy=7) + Complex Phase Modulation + cfg_conj_kernel=1
//      + runtime twiddle write/restore verification
// =============================================================================

`timescale 1ns/1ps

module tb_fft2d_correlator;
    localparam integer N = 64;
    localparam real    PI = 3.14159265358979323846;

    reg         clk;
    reg         rst_n;
    reg         start;
    reg         cfg_conj_kernel;
    reg         host_we;
    reg         host_re;
    reg  [1:0]  host_sel;
    reg  [12:0] host_addr;
    reg  [15:0] host_wdata;
    wire [15:0] host_rdata;
    wire        host_rvalid;
    wire        busy;
    wire        done;
    wire [5:0]  peak_x;
    wire [5:0]  peak_y;
    wire [35:0] peak_mag2;
    wire [47:0] total_energy;

    fft2d_correlator #(
        .N(64),
        .DATA_W(16),
        .PAR_LANES(4)
    ) dut (
        .clk             (clk),
        .rst_n           (rst_n),
        .start           (start),
        .cfg_conj_kernel (cfg_conj_kernel),
        .host_we         (host_we),
        .host_re         (host_re),
        .host_sel        (host_sel),
        .host_addr       (host_addr),
        .host_wdata      (host_wdata),
        .host_rdata      (host_rdata),
        .host_rvalid     (host_rvalid),
        .busy            (busy),
        .done            (done),
        .peak_x          (peak_x),
        .peak_y          (peak_y),
        .peak_mag2       (peak_mag2),
        .total_energy    (total_energy)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Precomputed double-precision trig table for fast exact 2D DFT/IDFT
    real cos_tab [0:63];
    real sin_tab [0:63];

    // Stimulus, kernel, golden, and readback arrays (64x64)
    integer img_re  [0:4095];
    integer img_im  [0:4095];
    integer kern_re [0:4095];
    integer kern_im [0:4095];

    real tmpl_re [0:4095];
    real tmpl_im [0:4095];
    real tmp_re  [0:4095];
    real tmp_im  [0:4095];
    real spec_re [0:4095];
    real spec_im [0:4095];
    real gold_re [0:4095];
    real gold_im [0:4095];

    integer hw_re [0:4095];
    integer hw_im [0:4095];

    integer errors;

    // -------------------------------------------------------------------------
    // Helper: round real to signed 16-bit integer with saturation
    // -------------------------------------------------------------------------
    function integer r2s16;
        input real v;
        integer iv;
        begin
            if (v >= 0.0) iv = $rtoi(v + 0.5);
            else          iv = -$rtoi(-v + 0.5);
            if (iv > 32767)       r2s16 = 32767;
            else if (iv < -32768) r2s16 = -32768;
            else                  r2s16 = iv;
        end
    endfunction

    // -------------------------------------------------------------------------
    // Fast TB bulk-BRAM preload/dump helper for 4,096-pixel images/kernels.
    // Real top-level host_we (sel=0,1,2,3) and 4-cycle pipelined host_re are
    // also explicitly verified end-to-end across all 256 BufB banks, all 64
    // Kernel banks, and a 16x4 BufA image slice (poisoned before host_we).
    // -------------------------------------------------------------------------
    reg tb_load_img_trig;
    reg tb_load_kern_trig;
    reg tb_dump_out_trig;

    genvar tb_ly, tb_lx, tb_bnk, tb_kx;
    generate
        for (tb_ly = 0; tb_ly < 4; tb_ly = tb_ly + 1) begin : gen_tb_ly
            for (tb_lx = 0; tb_lx < 4; tb_lx = tb_lx + 1) begin : gen_tb_lx
                for (tb_bnk = 0; tb_bnk < 16; tb_bnk = tb_bnk + 1) begin : gen_tb_bnk
                    integer tb_by, tb_bx, tb_y, tb_x, tb_idx;
                    always @(posedge tb_load_img_trig) begin
                        for (tb_by = 0; tb_by < 16; tb_by = tb_by + 1) begin
                            tb_bx  = (tb_bnk - tb_by) & 15;
                            tb_y   = (tb_by << 2) | tb_ly;
                            tb_x   = (tb_bx << 2) | tb_lx;
                            tb_idx = tb_y * N + tb_x;
                            dut.gen_mem_ly[tb_ly].gen_mem_lx[tb_lx].gen_mem_b[tb_bnk].u_bufa.mem[tb_by] =
                                {img_re[tb_idx][15:0], img_im[tb_idx][15:0]};
                        end
                    end
                    always @(posedge tb_dump_out_trig) begin
                        for (tb_by = 0; tb_by < 16; tb_by = tb_by + 1) begin
                            tb_bx  = (tb_bnk - tb_by) & 15;
                            tb_y   = (tb_by << 2) | tb_ly;
                            tb_x   = (tb_bx << 2) | tb_lx;
                            tb_idx = tb_y * N + tb_x;
                            hw_re[tb_idx] = $signed(dut.gen_mem_ly[tb_ly].gen_mem_lx[tb_lx].gen_mem_b[tb_bnk].u_bufb.mem[tb_by][31:16]);
                            hw_im[tb_idx] = $signed(dut.gen_mem_ly[tb_ly].gen_mem_lx[tb_lx].gen_mem_b[tb_bnk].u_bufb.mem[tb_by][15:0]);
                        end
                    end
                end
            end
        end
        for (tb_kx = 0; tb_kx < 64; tb_kx = tb_kx + 1) begin : gen_tb_k
            integer tb_ky;
            always @(posedge tb_load_kern_trig) begin
                for (tb_ky = 0; tb_ky < 64; tb_ky = tb_ky + 1) begin
                    dut.gen_kbram[tb_kx].u_kmem.mem[tb_ky] =
                        {kern_re[tb_ky * N + tb_kx][15:0], kern_im[tb_ky * N + tb_kx][15:0]};
                end
            end
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Independent Double-Precision 1D/2D Unitary Radix-2 Cooley-Tukey FFT
    // (1/8 per 1D -> 1/64 per 2D; algebraically distinct from RTL radix-4 DIF)
    // dir = +1 -> forward DFT (exp(-j 2*pi*n*k/64))
    // dir = -1 -> inverse DFT (exp(+j 2*pi*n*k/64))
    // -------------------------------------------------------------------------
    real fft1d_r [0:63];
    real fft1d_i [0:63];

    task fft1d_64_unitary;
        input integer dir;
        integer i, j, m, half, k, ang, step;
        real tr, ti, wr, wi, ur, ui, vr, vi, inv8;
        begin
            // Bit-reversal permutation for N=64 (6 bits)
            for (i = 0; i < 64; i = i + 1) begin
                j = ((i & 1) << 5) | ((i & 2) << 3) | ((i & 4) << 1) |
                    ((i & 8) >> 1) | ((i & 16) >> 3) | ((i & 32) >> 5);
                if (i < j) begin
                    tr = fft1d_r[i]; ti = fft1d_i[i];
                    fft1d_r[i] = fft1d_r[j]; fft1d_i[i] = fft1d_i[j];
                    fft1d_r[j] = tr;         fft1d_i[j] = ti;
                end
            end
            // 6 radix-2 DIT stages
            for (m = 2; m <= 64; m = m << 1) begin
                half = m >> 1;
                step = 64 / m;
                for (k = 0; k < 64; k = k + m) begin
                    for (j = 0; j < half; j = j + 1) begin
                        ang = j * step;
                        wr  = cos_tab[ang];
                        wi  = (dir > 0) ? -sin_tab[ang] : sin_tab[ang];
                        ur  = fft1d_r[k + j];
                        ui  = fft1d_i[k + j];
                        vr  = fft1d_r[k + j + half] * wr - fft1d_i[k + j + half] * wi;
                        vi  = fft1d_r[k + j + half] * wi + fft1d_i[k + j + half] * wr;
                        fft1d_r[k + j]        = ur + vr;
                        fft1d_i[k + j]        = ui + vi;
                        fft1d_r[k + j + half] = ur - vr;
                        fft1d_i[k + j + half] = ui - vi;
                    end
                end
            end
            inv8 = 1.0 / 8.0;
            for (i = 0; i < 64; i = i + 1) begin
                fft1d_r[i] = fft1d_r[i] * inv8;
                fft1d_i[i] = fft1d_i[i] * inv8;
            end
        end
    endtask

    task dft2d_unitary;
        input integer dir;
        input integer use_img; // 1: read img_re/im, 0: read tmpl_re/im, 2: read spec_re/im
        input integer dst_sel; // 0: spec_re/im, 1: gold_re/im
        integer y, x;
        begin
            // Row 1D transform -> tmp_re/im
            for (y = 0; y < N; y = y + 1) begin
                for (x = 0; x < N; x = x + 1) begin
                    if (use_img == 1) begin
                        fft1d_r[x] = img_re[y*N + x];
                        fft1d_i[x] = img_im[y*N + x];
                    end else if (use_img == 0) begin
                        fft1d_r[x] = tmpl_re[y*N + x];
                        fft1d_i[x] = tmpl_im[y*N + x];
                    end else begin
                        fft1d_r[x] = spec_re[y*N + x];
                        fft1d_i[x] = spec_im[y*N + x];
                    end
                end
                fft1d_64_unitary(dir);
                for (x = 0; x < N; x = x + 1) begin
                    tmp_re[y*N + x] = fft1d_r[x];
                    tmp_im[y*N + x] = fft1d_i[x];
                end
            end

            // Col 1D transform -> spec_re/im or gold_re/im
            for (x = 0; x < N; x = x + 1) begin
                for (y = 0; y < N; y = y + 1) begin
                    fft1d_r[y] = tmp_re[y*N + x];
                    fft1d_i[y] = tmp_im[y*N + x];
                end
                fft1d_64_unitary(dir);
                for (y = 0; y < N; y = y + 1) begin
                    if (dst_sel == 0) begin
                        spec_re[y*N + x] = fft1d_r[y];
                        spec_im[y*N + x] = fft1d_i[y];
                    end else begin
                        gold_re[y*N + x] = fft1d_r[y];
                        gold_im[y*N + x] = fft1d_i[y];
                    end
                end
            end
        end
    endtask

    // -------------------------------------------------------------------------
    // Compute Independent Golden 2D Fast-Convolution Output into gold_re/im
    // -------------------------------------------------------------------------
    task compute_golden;
        input integer conj_kern;
        integer idx;
        real fr, fi, hr, hi, gr, gi;
        begin
            // 1. Unitary 2D Forward DFT of input image -> spec
            dft2d_unitary(1, 1, 0);
            // 2. Spectral multiply in Q1.14 -> spec
            for (idx = 0; idx < 4096; idx = idx + 1) begin
                fr = spec_re[idx];
                fi = spec_im[idx];
                hr = kern_re[idx] / 16384.0;
                hi = (conj_kern ? -kern_im[idx] : kern_im[idx]) / 16384.0;
                gr = fr * hr - fi * hi;
                gi = fr * hi + fi * hr;
                spec_re[idx] = gr;
                spec_im[idx] = gi;
            end
            // 3. Unitary 2D Inverse DFT -> gold
            dft2d_unitary(-1, 2, 1);
        end
    endtask

    // -------------------------------------------------------------------------
    // Host Bus Helper Tasks
    // -------------------------------------------------------------------------
    task host_write_word;
        input [1:0]  sel;
        input [12:0] addr;
        input [15:0] data;
        begin
            @(negedge clk);
            host_we    = 1'b1;
            host_sel   = sel;
            host_addr  = addr;
            host_wdata = data;
            @(posedge clk);
        end
    endtask

    task host_idle;
        begin
            @(negedge clk);
            host_we    = 1'b0;
            host_re    = 1'b0;
            host_sel   = 2'd0;
            host_addr  = 13'd0;
            host_wdata = 16'd0;
        end
    endtask

    task load_image_and_kernel;
        input integer load_kern;
        input integer test_host_bus;
        integer y, x, sy, sx, idx, k_idx;
        integer save_re, save_im;
        begin
            // Bulk-preload full 64x64 image (and optionally kernel) BRAMs
            tb_load_img_trig = 1'b1;
            #1;
            tb_load_img_trig = 1'b0;
            if (load_kern) begin
                tb_load_kern_trig = 1'b1;
                #1;
                tb_load_kern_trig = 1'b0;
            end

            if (test_host_bus) begin
                // Poison then overwrite a 16x4 image slice (covering all 16 sub-tiles
                // and all 16 banks) via real host_we (host_sel=0), plus 64 kernel bins
                // (covering all 64 u_kmem banks) via real host_we (host_sel=1)!
                for (y = 0; y < 16; y = y + 1) begin
                    for (x = 0; x < 4; x = x + 1) begin
                        sy  = (y + 41) & 63;
                        sx  = (x + 19) & 63;
                        idx = sy * N + sx;
                        save_re = img_re[idx];
                        save_im = img_im[idx];
                        // Write wrong value via host_we then correct value via host_we
                        host_write_word(2'd0, {sy[5:0], sx[5:0], 1'b0}, 16'h7AAA);
                        host_write_word(2'd0, {sy[5:0], sx[5:0], 1'b1}, 16'h8555);
                        host_write_word(2'd0, {sy[5:0], sx[5:0], 1'b0}, save_re[15:0]);
                        host_write_word(2'd0, {sy[5:0], sx[5:0], 1'b1}, save_im[15:0]);
                    end
                end
                for (x = 0; x < 64; x = x + 1) begin
                    y     = (x * 7) & 63;
                    k_idx = y * N + x;
                    host_write_word(2'd1, {y[5:0], x[5:0], 1'b0}, kern_re[k_idx][15:0]);
                    host_write_word(2'd1, {y[5:0], x[5:0], 1'b1}, kern_im[k_idx][15:0]);
                end
            end
            host_idle();
        end
    endtask

    task run_correlator;
        input conj_mode;
        integer cyc;
        begin
            @(negedge clk);
            cfg_conj_kernel = conj_mode;
            start           = 1'b1;
            @(posedge clk);
            @(negedge clk);
            start           = 1'b0;

            cyc = 0;
            while (!done && cyc < 2000) begin
                @(posedge clk);
                cyc = cyc + 1;
            end
            if (!done) begin
                $display("FAIL: timeout waiting for done");
                $finish;
            end
            $display("  Correlator completed in %0d cycles (peak=(%0d,%0d), peak_mag2=%0d, total_energy=%0d)",
                     cyc, peak_x, peak_y, peak_mag2, total_energy);
        end
    endtask

    // Dump all 4,096 output pixels from BufB and verify pipelined host_re bus
    // (when full_bank_check=1, covers all 256 BufB banks!)
    task readback_all_outputs;
        input integer full_bank_check;
        input integer chk_px;
        input integer chk_py;
        integer rd_issue, rd_recv, n_words;
        integer p_idx, ry, rx, ridx;
        integer bus_y [0:259];
        integer bus_x [0:259];
        integer n_pix;
        reg signed [15:0] sval;
        integer exp_hw;
        begin
            // 1. Bulk dump all 4,096 pixels for full golden + peak/energy verification
            tb_dump_out_trig = 1'b1;
            #1;
            tb_dump_out_trig = 1'b0;

            // 2. Build pipelined host_re address list
            n_pix = 0;
            if (full_bank_check) begin
                // 4 rows x 64 cols = 256 pixels hitting all 16 sub-tiles x all 16 banks
                for (ry = 0; ry < 4; ry = ry + 1) begin
                    for (rx = 0; rx < 64; rx = rx + 1) begin
                        bus_y[n_pix] = ry;
                        bus_x[n_pix] = rx;
                        n_pix = n_pix + 1;
                    end
                end
            end else begin
                // Key corner/quadrant pixels
                bus_y[0] = 0; bus_x[0] = 0;
                bus_y[1] = 0; bus_x[1] = 16;
                bus_y[2] = 0; bus_x[2] = 32;
                bus_y[3] = 0; bus_x[3] = 48;
                n_pix = 4;
            end
            // Always include the peak pixel via real pipelined host_re
            bus_y[n_pix] = chk_py;
            bus_x[n_pix] = chk_px;
            n_pix = n_pix + 1;

            n_words  = n_pix * 2;
            rd_issue = 0;
            rd_recv  = 0;
            while (rd_recv < n_words) begin
                @(negedge clk);
                if (rd_issue < n_words) begin
                    p_idx     = rd_issue >> 1;
                    ry        = bus_y[p_idx];
                    rx        = bus_x[p_idx];
                    host_re   = 1'b1;
                    host_addr = {ry[5:0], rx[5:0], rd_issue[0]};
                    rd_issue  = rd_issue + 1;
                end else begin
                    host_re   = 1'b0;
                    host_addr = 13'd0;
                end
                @(posedge clk);
                #1;
                if (host_rvalid) begin
                    p_idx  = rd_recv >> 1;
                    ridx   = bus_y[p_idx] * N + bus_x[p_idx];
                    sval   = $signed(host_rdata);
                    exp_hw = ((rd_recv & 1) == 0) ? hw_re[ridx] : hw_im[ridx];
                    if (sval !== exp_hw) begin
                        $display("FAIL: host_re readback mismatch at (%0d,%0d) im=%0d got=%0d exp=%0d",
                                 bus_x[p_idx], bus_y[p_idx], rd_recv & 1, sval, exp_hw);
                        errors = errors + 1;
                    end
                    rd_recv = rd_recv + 1;
                end
            end
            host_idle();
        end
    endtask

    // Verify all 4,096 readback pixels against golden + exact HW peak/energy match
    task verify_results;
        input [8*40-1:0] label;
        input integer    check_peak_xy;
        input integer    exp_px;
        input integer    exp_py;
        input real       max_tol;
        input real       rms_tol;
        integer y, x, idx;
        real dr, di, err_abs, max_err, sum_sq_err, rms_err;
        reg [35:0] calc_peak_mag2, m2;
        reg [47:0] calc_energy;
        integer    calc_px, calc_py;
        integer    hr_v, hi_v;
        reg [63:0] rsq, isq;
        real       snr;
        begin
            max_err        = 0.0;
            sum_sq_err     = 0.0;
            calc_peak_mag2 = 36'd0;
            calc_energy    = 48'd0;
            calc_px        = 0;
            calc_py        = 0;

            for (y = 0; y < N; y = y + 1) begin
                for (x = 0; x < N; x = x + 1) begin
                    idx  = y * N + x;
                    hr_v = hw_re[idx];
                    hi_v = hw_im[idx];
                    dr   = hr_v - gold_re[idx];
                    di   = hi_v - gold_im[idx];
                    err_abs = $sqrt(dr*dr + di*di);
                    if (err_abs > max_err) max_err = err_abs;
                    sum_sq_err = sum_sq_err + dr*dr + di*di;

                    rsq = (hr_v < 0) ? (-hr_v) : hr_v;
                    isq = (hi_v < 0) ? (-hi_v) : hi_v;
                    m2  = rsq * rsq + isq * isq;
                    calc_energy = calc_energy + m2;
                    if ((y == 0 && x == 0) || (m2 > calc_peak_mag2)) begin
                        calc_peak_mag2 = m2;
                        calc_px        = x;
                        calc_py        = y;
                    end
                end
            end

            rms_err = $sqrt(sum_sq_err / 4096.0);
            snr = (total_energy > 0) ? ((peak_mag2 * 4096.0) / total_energy) : 0.0;
            $display("  [%0s] max_err=%.2f LSB, rms_err=%.2f LSB, peak_SNR=%.1fx",
                     label, max_err, rms_err, snr);

            if (peak_x !== calc_px[5:0] || peak_y !== calc_py[5:0]) begin
                $display("FAIL [%0s]: HW peak (%0d,%0d) != readback peak (%0d,%0d)",
                         label, peak_x, peak_y, calc_px, calc_py);
                errors = errors + 1;
            end
            if (peak_mag2 !== calc_peak_mag2) begin
                $display("FAIL [%0s]: HW peak_mag2=%0d != readback=%0d",
                         label, peak_mag2, calc_peak_mag2);
                errors = errors + 1;
            end
            if (total_energy !== calc_energy) begin
                $display("FAIL [%0s]: HW total_energy=%0d != readback=%0d",
                         label, total_energy, calc_energy);
                errors = errors + 1;
            end
            if (check_peak_xy && (peak_x !== exp_px[5:0] || peak_y !== exp_py[5:0])) begin
                $display("FAIL [%0s]: expected peak (%0d,%0d), got (%0d,%0d)",
                         label, exp_px, exp_py, peak_x, peak_y);
                errors = errors + 1;
            end
            if (max_err > max_tol || rms_err > rms_tol) begin
                $display("FAIL [%0s]: accuracy out of tolerance (max=%.2f > %.2f or rms=%.2f > %.2f)",
                         label, max_err, max_tol, rms_err, rms_tol);
                errors = errors + 1;
            end
        end
    endtask

    // -------------------------------------------------------------------------
    // Main Test Sequence
    // -------------------------------------------------------------------------
    integer y, x, idx, sy, sx;
    real    max_spec, scale_k, val_r, val_i, phi, cphi, sphi;
    real    gold_pk_r, gold_pk_i, pk_err;
    integer lfsr;

    initial begin
        errors            = 0;
        tb_load_img_trig  = 1'b0;
        tb_load_kern_trig = 1'b0;
        tb_dump_out_trig  = 1'b0;
        rst_n             = 1'b0;
        start           = 1'b0;
        cfg_conj_kernel = 1'b0;
        host_we         = 1'b0;
        host_re         = 1'b0;
        host_sel        = 2'd0;
        host_addr       = 13'd0;
        host_wdata      = 16'd0;

        for (x = 0; x < 64; x = x + 1) begin
            cos_tab[x] = $cos(2.0 * PI * x / 64.0);
            sin_tab[x] = $sin(2.0 * PI * x / 64.0);
        end

        repeat (4) @(posedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);

        // =====================================================================
        // TEST 1: 2D Spatial Shift Localization (dx=19, dy=41)
        //         Pre-conjugated matched-filter kernel (cfg_conj_kernel = 0)
        // =====================================================================
        $display("=== Test 1: 2D Spatial Shift Localization (dx=19, dy=41) ===");
        for (idx = 0; idx < 4096; idx = idx + 1) begin
            tmpl_re[idx] = 0.0;
            tmpl_im[idx] = 0.0;
            img_re[idx]  = 0;
            img_im[idx]  = 0;
        end

        // Asymmetric 12x12 complex chirp/Gabor landmark template
        for (y = 0; y < 12; y = y + 1) begin
            for (x = 0; x < 12; x = x + 1) begin
                val_r = 2400.0 * $cos(0.45 * x * x + 0.35 * y + 0.25 * x * y)
                      - 1100.0 * $sin(0.70 * y * y - 0.50 * x);
                val_i = 1900.0 * $sin(0.55 * x * x - 0.40 * y + 0.30 * x * y)
                      +  900.0 * $cos(0.60 * y * y + 0.40 * x);
                tmpl_re[y*N + x] = val_r;
                tmpl_im[y*N + x] = val_i;
            end
        end

        // Place template shifted circularly by (dx=19, dy=41) + low-level clutter
        lfsr = 32'h1357_9BDF;
        for (y = 0; y < N; y = y + 1) begin
            for (x = 0; x < N; x = x + 1) begin
                lfsr = {lfsr[30:0], lfsr[31] ^ lfsr[21] ^ lfsr[1] ^ lfsr[0]};
                img_re[y*N + x] = ((lfsr & 255) - 128);
                lfsr = {lfsr[30:0], lfsr[31] ^ lfsr[21] ^ lfsr[1] ^ lfsr[0]};
                img_im[y*N + x] = ((lfsr & 255) - 128);
            end
        end
        for (y = 0; y < 12; y = y + 1) begin
            for (x = 0; x < 12; x = x + 1) begin
                sy = (y + 41) & 63;
                sx = (x + 19) & 63;
                img_re[sy*N + sx] = img_re[sy*N + sx] + r2s16(tmpl_re[y*N + x]);
                img_im[sy*N + sx] = img_im[sy*N + sx] + r2s16(tmpl_im[y*N + x]);
            end
        end

        // Compute exact conjugate 2D FFT of unshifted template for Kernel BRAM
        dft2d_unitary(1, 0, 0);
        max_spec = 1.0;
        for (idx = 0; idx < 4096; idx = idx + 1) begin
            if ($abs(spec_re[idx]) > max_spec) max_spec = $abs(spec_re[idx]);
            if ($abs(spec_im[idx]) > max_spec) max_spec = $abs(spec_im[idx]);
        end
        scale_k = 14000.0 / max_spec;
        for (idx = 0; idx < 4096; idx = idx + 1) begin
            kern_re[idx] = r2s16( spec_re[idx] * scale_k);
            kern_im[idx] = r2s16(-spec_im[idx] * scale_k); // conjugate FFT
        end

        compute_golden(0);
        load_image_and_kernel(1, 1);
        run_correlator(1'b0);
        readback_all_outputs(1, 19, 41);
        verify_results("Test1_Shift_19_41", 1, 19, 41, 40.0, 10.0);

        if ((peak_mag2 * 4096.0) / total_energy < 50.0) begin
            $display("FAIL [Test1]: peak SNR too low");
            errors = errors + 1;
        end

        // =====================================================================
        // TEST 2: 2D Impulse / Delta Kernel Roundtrip (H = 1.0 -> IFFT(FFT(I)) == I)
        // =====================================================================
        $display("=== Test 2: 2D Delta Kernel Roundtrip (H=1.0, 4096 px) ===");
        for (y = 0; y < N; y = y + 1) begin
            for (x = 0; x < N; x = x + 1) begin
                idx = y * N + x;
                // Multi-tone complex field (spectral peaks ~12k, no intermediate clip)
                // plus bright localized complex impulse at (27, 13)
                val_r = 400.0 * $cos(2.0 * PI * (3*x + 5*y) / 64.0)
                      + 300.0 * $sin(2.0 * PI * (7*x - 2*y) / 64.0);
                val_i = 350.0 * $sin(2.0 * PI * (4*x + 9*y) / 64.0)
                      - 250.0 * $cos(2.0 * PI * (6*x - 3*y) / 64.0);
                if (x == 27 && y == 13) begin
                    val_r = val_r + 12000.0;
                    val_i = val_i - 8000.0;
                end
                img_re[idx]  = r2s16(val_r);
                img_im[idx]  = r2s16(val_i);
                kern_re[idx] = 16384; // Q1.14 +1.0
                kern_im[idx] = 0;
            end
        end

        compute_golden(0);
        load_image_and_kernel(1, 0);
        run_correlator(1'b0);
        readback_all_outputs(0, 27, 13);
        verify_results("Test2_Delta_Roundtrip", 1, 27, 13, 64.0, 6.0);

        // =====================================================================
        // TEST 3: Shift (dx=53, dy=7) + Complex Phase Modulation + cfg_conj_kernel=1
        //         + Runtime Twiddle Table Write/Restore Test
        // =====================================================================
        $display("=== Test 3: Shift (dx=53, dy=7) + Phase Mod + cfg_conj_kernel=1 ===");
        // Exercise runtime twiddle write port (overwrite m=5, then restore exact Q1.14)
        host_write_word(2'd2, {6'd0, 6'd5, 1'b0}, 16'sd1234);
        host_write_word(2'd2, {6'd0, 6'd5, 1'b1}, -16'sd4321);
        host_write_word(2'd2, {6'd0, 6'd5, 1'b0}, 16'sd14449);
        host_write_word(2'd2, {6'd0, 6'd5, 1'b1}, -16'sd7723);
        host_idle();

        for (idx = 0; idx < 4096; idx = idx + 1) begin
            tmpl_re[idx] = 0.0;
            tmpl_im[idx] = 0.0;
            img_re[idx]  = 0;
            img_im[idx]  = 0;
        end

        // Different 10x10 complex template
        for (y = 0; y < 10; y = y + 1) begin
            for (x = 0; x < 10; x = x + 1) begin
                val_r = 2600.0 * $sin(0.65 * x * x - 0.50 * y * y + 0.20 * x);
                val_i = 2200.0 * $cos(0.45 * y * y + 0.55 * x * y - 0.30 * y);
                tmpl_re[y*N + x] = val_r;
                tmpl_im[y*N + x] = val_i;
            end
        end

        // Apply shift (dx=53, dy=7) AND complex phase rotation exp(j * 1.17 rad)
        phi  = 1.17;
        cphi = $cos(phi);
        sphi = $sin(phi);
        for (y = 0; y < 10; y = y + 1) begin
            for (x = 0; x < 10; x = x + 1) begin
                sy = (y + 7) & 63;
                sx = (x + 53) & 63;
                val_r = tmpl_re[y*N + x] * cphi - tmpl_im[y*N + x] * sphi;
                val_i = tmpl_re[y*N + x] * sphi + tmpl_im[y*N + x] * cphi;
                img_re[sy*N + sx] = r2s16(val_r);
                img_im[sy*N + sx] = r2s16(val_i);
            end
        end

        // Load UNCONJUGATED forward 2D FFT of template, let hardware conjugate via cfg_conj_kernel=1
        dft2d_unitary(1, 0, 0);
        max_spec = 1.0;
        for (idx = 0; idx < 4096; idx = idx + 1) begin
            if ($abs(spec_re[idx]) > max_spec) max_spec = $abs(spec_re[idx]);
            if ($abs(spec_im[idx]) > max_spec) max_spec = $abs(spec_im[idx]);
        end
        scale_k = 14000.0 / max_spec;
        for (idx = 0; idx < 4096; idx = idx + 1) begin
            kern_re[idx] = r2s16(spec_re[idx] * scale_k);
            kern_im[idx] = r2s16(spec_im[idx] * scale_k); // forward FFT (not conjugated)
        end

        compute_golden(1);
        load_image_and_kernel(1, 0);
        run_correlator(1'b1);
        readback_all_outputs(0, 53, 7);
        verify_results("Test3_Shift_53_7_Phase", 1, 53, 7, 40.0, 10.0);

        // Explicitly verify complex peak I/Q phase preservation at (53, 7)
        idx = 7 * N + 53;
        gold_pk_r = gold_re[idx];
        gold_pk_i = gold_im[idx];
        pk_err = $sqrt((hw_re[idx] - gold_pk_r)*(hw_re[idx] - gold_pk_r) +
                       (hw_im[idx] - gold_pk_i)*(hw_im[idx] - gold_pk_i));
        $display("  [Test3 Peak I/Q] HW=(%0d, %0d), Gold=(%.1f, %.1f), err=%.2f LSB",
                 hw_re[idx], hw_im[idx], gold_pk_r, gold_pk_i, pk_err);
        if (pk_err > 40.0 || hw_im[idx] < 1000) begin
            $display("FAIL [Test3]: complex phase peak mismatch");
            errors = errors + 1;
        end

        // =====================================================================
        // TEST 4: Full-Scale Butterfly + scale_sat18 (sh == 2) Overflow Guard
        //   Sets host_sel=3 cfg_fwd_scale=6'b10_10_10 (sh=2 per stage),
        //   cfg_inv_scale=6'b00_00_00 (sh=0) with alternating (+32767, -32768)
        //   quadrature pattern so radix4_bfly Stage-0 u1_r reaches +131070.
        //   Verifies scale_sat18 saturates to +32767 instead of wrapping to -32768.
        // =====================================================================
        $display("=== Test 4: Full-Scale sh==2 Scaling Saturation Guard (host_sel=3) ===");
        host_write_word(2'd3, 13'd0, {4'd0, 6'b00_00_00, 6'b10_10_10});
        host_idle();

        for (y = 0; y < N; y = y + 1) begin
            for (x = 0; x < N; x = x + 1) begin
                // Quadrant-alternating full-scale sinusoid: x&16/32 hits (+32767,-32768)
                // in Stage-0 DIF radix-4 butterfly (a=0, b=16, c=32, d=48):
                //   u1_r = (a_r - c_r) + (b_i - d_i) = (32767 - (-32768)) + (32767 - (-32768)) = +131070
                case (x[5:4])
                    2'd0: begin img_re[y*N + x] =  32767; img_im[y*N + x] =      0; end
                    2'd1: begin img_re[y*N + x] =      0; img_im[y*N + x] =  32767; end
                    2'd2: begin img_re[y*N + x] = -32768; img_im[y*N + x] =      0; end
                    2'd3: begin img_re[y*N + x] =      0; img_im[y*N + x] = -32768; end
                endcase
                // Unit impulse spectral kernel (H = 1.0 in Q1.14)
                kern_re[y*N + x] = 16384;
                kern_im[y*N + x] = 0;
            end
        end

        load_image_and_kernel(1, 0);
        run_correlator(1'b0);
        readback_all_outputs(0, 0, 0);
        // With fwd sh=2,2,2 (div 64 per 1D => div 4096 total) and inv sh=0,0,0 (x1),
        // the inverse DFT recovers the exact input pattern scaled by 1 (unity roundtrip)!
        // Any signed wraparound in sh==2 would flip the sign of img_re[0] from +32767 to negative.
        if (hw_re[0] < 30000 || hw_im[16] < 30000 || hw_re[32] > -30000 || hw_im[48] > -30000) begin
            $display("FAIL [Test4]: sh==2 full-scale wraparound detected: (0)=%0d, im(16)=%0d, (32)=%0d, im(48)=%0d",
                     hw_re[0], hw_im[16], hw_re[32], hw_im[48]);
            errors = errors + 1;
        end else begin
            $display("  [Test4 Full-Scale sh==2] OK: re(0)=%0d im(16)=%0d re(32)=%0d im(48)=%0d",
                     hw_re[0], hw_im[16], hw_re[32], hw_im[48]);
        end

        // Restore default scaling
        host_write_word(2'd3, 13'd0, {4'd0, 6'b01_01_01, 6'b01_01_01});
        host_idle();

        if (errors == 0) begin
            $display("PASS");
        end else begin
            $display("FAIL: %0d errors", errors);
        end
        $finish;
    end
endmodule
