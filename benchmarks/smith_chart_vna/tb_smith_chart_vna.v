`timescale 1ns/1ps

module tb_smith_chart_vna;
    reg               clk;
    reg               rst;
    reg               in_valid;
    reg  signed [9:0] a_i;
    reg  signed [9:0] a_q;
    reg  signed [9:0] b_i;
    reg  signed [9:0] b_q;

    wire              out_valid;
    wire signed [9:0] gamma_r;
    wire signed [9:0] gamma_i;
    wire signed [11:0] z_r;
    wire signed [11:0] z_x;
    wire        [11:0] vswr;
    wire              open_short_flag;
    wire              zero_inc_flag;

    smith_chart_vna dut (
        .clk             (clk),
        .rst             (rst),
        .in_valid        (in_valid),
        .a_i             (a_i),
        .a_q             (a_q),
        .b_i             (b_i),
        .b_q             (b_q),
        .out_valid       (out_valid),
        .gamma_r         (gamma_r),
        .gamma_i         (gamma_i),
        .z_r             (z_r),
        .z_x             (z_x),
        .vswr            (vswr),
        .open_short_flag (open_short_flag),
        .zero_inc_flag   (zero_inc_flag)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    integer err_cnt;
    integer test_cnt;

    // Independent integer golden model using 64-bit integer arithmetic
    task golden_model;
        input  signed [9:0]  in_ai, in_aq, in_bi, in_bq;
        output signed [9:0]  exp_gr, exp_gi;
        output signed [11:0] exp_zr, exp_zx;
        output        [11:0] exp_vswr;
        output               exp_os, exp_zi;
        reg signed [63:0] ai, aq, bi, bq;
        reg [63:0]        den_a, norm_d, inv_a;
        reg signed [63:0] num_gr, num_gi, gr_prod, gi_prod, gr_pre, gi_pre, gr_r, gi_r;
        reg signed [63:0] pr, mr, num_zr, num_zx, zr_prod, zx_prod, zr_pre, zx_pre, zr_r, zx_r;
        reg [63:0]        den_z, norm_z, inv_z, g2, g_mag, vnum, vden, vq;
        integer           sh_a, sh_z, k;
        begin
            ai = in_ai; aq = in_aq; bi = in_bi; bq = in_bq;
            den_a = ai * ai + aq * aq;
            if (den_a == 64'd0) begin
                exp_zi   = 1'b1;
                exp_os   = 1'b0;
                exp_gr   = 10'sd0;
                exp_gi   = 10'sd0;
                exp_zr   = 12'sd0;
                exp_zx   = 12'sd0;
                exp_vswr = 12'd4095;
            end else begin
                exp_zi = 1'b0;
                sh_a = 0;
                for (k = 0; k < 20; k = k + 1)
                    if (den_a[k]) sh_a = k;
                norm_d = den_a << (19 - sh_a);
                inv_a  = (64'd1 << 34) / norm_d;

                num_gr  = bi * ai + bq * aq;
                num_gi  = bq * ai - bi * aq;
                gr_prod = num_gr * $signed(inv_a);
                gi_prod = num_gi * $signed(inv_a);
                gr_pre  = gr_prod >>> (6 + sh_a);
                gi_pre  = gi_prod >>> (6 + sh_a);
                gr_r    = (gr_pre + 64'sd1) >>> 1;
                gi_r    = (gi_pre + 64'sd1) >>> 1;

                if (gr_r > 64'sd511)       exp_gr = 10'sd511;
                else if (gr_r < -64'sd512) exp_gr = 10'sh200;
                else                       exp_gr = gr_r[9:0];

                if (gi_r > 64'sd511)       exp_gi = 10'sd511;
                else if (gi_r < -64'sd512) exp_gi = 10'sh200;
                else                       exp_gi = gi_r[9:0];

                // Stage 2: Smith chart Z
                pr    = 64'sd256 + exp_gr;
                mr    = 64'sd256 - exp_gr;
                den_z = mr * mr + exp_gi * exp_gi;
                if (den_z < 64'd4) begin
                    exp_os = 1'b1;
                    exp_zr = 12'sd2047;
                    exp_zx = 12'sd0;
                end else begin
                    exp_os = 1'b0;
                    sh_z = 0;
                    for (k = 0; k < 20; k = k + 1)
                        if (den_z[k]) sh_z = k;
                    norm_z  = den_z << (19 - sh_z);
                    inv_z   = (64'd1 << 34) / norm_z;
                    num_zr  = pr * mr - exp_gi * exp_gi;
                    num_zx  = pr * exp_gi + mr * exp_gi;
                    zr_prod = num_zr * $signed(inv_z);
                    zx_prod = num_zx * $signed(inv_z);
                    zr_pre  = zr_prod >>> (8 + sh_z);
                    zx_pre  = zx_prod >>> (8 + sh_z);
                    zr_r    = (zr_pre + 64'sd1) >>> 1;
                    zx_r    = (zx_pre + 64'sd1) >>> 1;

                    if (zr_r > 64'sd2047)       exp_zr = 12'sd2047;
                    else if (zr_r < -64'sd2048) exp_zr = 12'sh800;
                    else                        exp_zr = zr_r[11:0];

                    if (zx_r > 64'sd2047)       exp_zx = 12'sd2047;
                    else if (zx_r < -64'sd2048) exp_zx = 12'sh800;
                    else                        exp_zx = zx_r[11:0];
                end

                // Stage 3: |Gamma| and VSWR
                g2 = exp_gr * exp_gr + exp_gi * exp_gi;
                g_mag = 64'd0;
                for (k = 9; k >= 0; k = k - 1) begin
                    if ((g_mag | (64'd1 << k)) * (g_mag | (64'd1 << k)) <= g2)
                        g_mag = g_mag | (64'd1 << k);
                end
                if (g_mag >= 64'd256) begin
                    exp_vswr = 12'd4095;
                end else begin
                    vden = 64'd256 - g_mag;
                    vnum = ((64'd256 + g_mag) << 6) + (vden >> 1);
                    vq   = vnum / vden;
                    if (vq > 64'd4095) exp_vswr = 12'd4095;
                    else               exp_vswr = vq[11:0];
                end
            end
        end
    endtask

    // Floating-point complex reference check (sanity check against true RF math)
    task check_real_math;
        input signed [9:0]  in_ai, in_aq, in_bi, in_bq;
        input signed [9:0]  got_gr, got_gi;
        input signed [11:0] got_zr, got_zx;
        input        [11:0] got_vswr;
        input               got_os, got_zi;
        real rai, raq, rbi, rbq, rden_a, rgr, rgi;
        real rden_z, rzr, rzx, rgmag, rvswr;
        real dut_gr, dut_gi, dut_zr, dut_zx, dut_vswr;
        real err_g, err_z, err_v, z_tol, v_tol;
        begin
            rai = in_ai / 256.0;
            raq = in_aq / 256.0;
            rbi = in_bi / 256.0;
            rbq = in_bq / 256.0;
            rden_a = rai*rai + raq*raq;
            if (rden_a > 0.0) begin
                rgr = (rbi*rai + rbq*raq) / rden_a;
                rgi = (rbq*rai - rbi*raq) / rden_a;
                dut_gr = got_gr / 256.0;
                dut_gi = got_gi / 256.0;
                // Only check non-saturated Gamma, Z, and VSWR against float
                if (rgr > -1.95 && rgr < 1.95 && rgi > -1.95 && rgi < 1.95) begin
                    err_g = (rgr - dut_gr);
                    if (err_g < 0.0) err_g = -err_g;
                    if (err_g > 0.01) begin
                        $display("FAIL float Gamma_r mismatch: a=(%0d,%0d) b=(%0d,%0d) ref=%f dut=%f",
                                 in_ai, in_aq, in_bi, in_bq, rgr, dut_gr);
                        err_cnt = err_cnt + 1;
                    end
                    err_g = (rgi - dut_gi);
                    if (err_g < 0.0) err_g = -err_g;
                    if (err_g > 0.01) begin
                        $display("FAIL float Gamma_i mismatch: a=(%0d,%0d) b=(%0d,%0d) ref=%f dut=%f",
                                 in_ai, in_aq, in_bi, in_bq, rgi, dut_gi);
                        err_cnt = err_cnt + 1;
                    end

                    // Check Z when away from open-circuit singularity and saturation
                    rden_z = (1.0 - rgr)*(1.0 - rgr) + rgi*rgi;
                    if (!got_os && rden_z > 0.05) begin
                        rzr = (1.0 - rgr*rgr - rgi*rgi) / rden_z;
                        rzx = (2.0 * rgi) / rden_z;
                        dut_zr = got_zr / 64.0;
                        dut_zx = got_zx / 64.0;
                        if (rzr > -30.0 && rzr < 30.0 && rzx > -30.0 && rzx < 30.0) begin
                            // Sensitivity of Z to 0.5 LSB Gamma quantization is ~2/rden_z * (1/512)
                            z_tol = 0.05 + 0.02 / rden_z;
                            err_z = rzr - dut_zr; if (err_z < 0.0) err_z = -err_z;
                            if (err_z > z_tol) begin
                                $display("FAIL float Z_r mismatch: ref=%f dut=%f tol=%f", rzr, dut_zr, z_tol);
                                err_cnt = err_cnt + 1;
                            end
                            err_z = rzx - dut_zx; if (err_z < 0.0) err_z = -err_z;
                            if (err_z > z_tol) begin
                                $display("FAIL float Z_x mismatch: ref=%f dut=%f tol=%f", rzx, dut_zx, z_tol);
                                err_cnt = err_cnt + 1;
                            end
                        end
                    end

                    // Check VSWR when strictly inside unit circle
                    rgmag = $sqrt(rgr*rgr + rgi*rgi);
                    if (rgmag < 0.92) begin
                        rvswr = (1.0 + rgmag) / (1.0 - rgmag);
                        dut_vswr = got_vswr / 64.0;
                        v_tol = 0.06 + 0.02 / ((1.0 - rgmag)*(1.0 - rgmag));
                        err_v = rvswr - dut_vswr; if (err_v < 0.0) err_v = -err_v;
                        if (err_v > v_tol) begin
                            $display("FAIL float VSWR mismatch: |G|=%f ref=%f dut=%f tol=%f",
                                     rgmag, rvswr, dut_vswr, v_tol);
                            err_cnt = err_cnt + 1;
                        end
                    end
                end
            end
        end
    endtask

    task run_vector;
        input signed [9:0] in_ai, in_aq, in_bi, in_bq;
        input [255:0]      label;
        reg signed [9:0]   exp_gr, exp_gi;
        reg signed [11:0]  exp_zr, exp_zx;
        reg        [11:0]  exp_vswr;
        reg                exp_os, exp_zi;
        begin
            test_cnt = test_cnt + 1;
            golden_model(in_ai, in_aq, in_bi, in_bq,
                         exp_gr, exp_gi, exp_zr, exp_zx, exp_vswr, exp_os, exp_zi);

            @(negedge clk);
            in_valid = 1'b1;
            a_i      = in_ai;
            a_q      = in_aq;
            b_i      = in_bi;
            b_q      = in_bq;

            @(negedge clk);
            in_valid = 1'b0;

            @(posedge clk);
            #1;
            if (!out_valid) begin
                $display("FAIL [%0s]: out_valid not asserted", label);
                err_cnt = err_cnt + 1;
            end
            if (gamma_r !== exp_gr || gamma_i !== exp_gi ||
                z_r !== exp_zr || z_x !== exp_zx ||
                vswr !== exp_vswr ||
                open_short_flag !== exp_os || zero_inc_flag !== exp_zi) begin
                $display("FAIL [%0s]: a=(%0d,%0d) b=(%0d,%0d)", label, in_ai, in_aq, in_bi, in_bq);
                $display("  GOT: G=(%0d,%0d) Z=(%0d,%0d) VSWR=%0d os=%b zi=%b",
                         gamma_r, gamma_i, z_r, z_x, vswr, open_short_flag, zero_inc_flag);
                $display("  EXP: G=(%0d,%0d) Z=(%0d,%0d) VSWR=%0d os=%b zi=%b",
                         exp_gr, exp_gi, exp_zr, exp_zx, exp_vswr, exp_os, exp_zi);
                err_cnt = err_cnt + 1;
            end
            check_real_math(in_ai, in_aq, in_bi, in_bq,
                            gamma_r, gamma_i, z_r, z_x, vswr, open_short_flag, zero_inc_flag);
        end
    endtask

    // Specific named assertion helper
    task check_named_expect;
        input signed [9:0]  in_ai, in_aq, in_bi, in_bq;
        input signed [9:0]  want_gr, want_gi;
        input signed [11:0] want_zr, want_zx;
        input        [11:0] want_vswr;
        input               want_os, want_zi;
        input [255:0]       label;
        begin
            run_vector(in_ai, in_aq, in_bi, in_bq, label);
            if (gamma_r !== want_gr || gamma_i !== want_gi ||
                z_r !== want_zr || z_x !== want_zx ||
                vswr !== want_vswr ||
                open_short_flag !== want_os || zero_inc_flag !== want_zi) begin
                $display("FAIL physical check [%0s]: GOT G=(%0d,%0d) Z=(%0d,%0d) VSWR=%0d os=%b zi=%b, WANT G=(%0d,%0d) Z=(%0d,%0d) VSWR=%0d os=%b zi=%b",
                         label, gamma_r, gamma_i, z_r, z_x, vswr, open_short_flag, zero_inc_flag,
                         want_gr, want_gi, want_zr, want_zx, want_vswr, want_os, want_zi);
                err_cnt = err_cnt + 1;
            end
        end
    endtask

    reg [31:0] lfsr;
    function [31:0] next_rng;
        input [31:0] s;
        begin
            next_rng = s * 32'd1664525 + 32'd1013904223;
        end
    endfunction

    integer idx;
    reg signed [9:0] r_ai, r_aq, r_bi, r_bq;
    reg signed [9:0] p_ai [0:3], p_aq [0:3], p_bi [0:3], p_bq [0:3];
    reg signed [9:0] eg_r, eg_i;
    reg signed [11:0] ez_r, ez_x;
    reg [11:0] ev;
    reg eos, ezi;

    initial begin
        err_cnt  = 0;
        test_cnt = 0;
        rst      = 1'b1;
        in_valid = 1'b0;
        a_i      = 10'sd0;
        a_q      = 10'sd0;
        b_i      = 10'sd0;
        b_q      = 10'sd0;

        repeat (3) @(posedge clk);
        @(negedge clk);
        rst = 1'b0;

        // 1. Matched 50-ohm load: b = 0 -> Gamma = 0, Z = 1 + j0, VSWR = 1.0
        check_named_expect(10'sd256,  10'sd0,    10'sd0,    10'sd0,
                           10'sd0,    10'sd0,    12'sd64,   12'sd0,  12'd64,   1'b0, 1'b0, "matched_0deg");
        check_named_expect(10'sd180, -10'sd180,  10'sd0,    10'sd0,
                           10'sd0,    10'sd0,    12'sd64,   12'sd0,  12'd64,   1'b0, 1'b0, "matched_neg45deg");

        // 2. Short circuit: b = -a -> Gamma = -1, Z = 0, VSWR = 4095
        check_named_expect(10'sd256,  10'sd0,   -10'sd256,  10'sd0,
                          -10'sd256,  10'sd0,    12'sd0,    12'sd0,  12'd4095, 1'b0, 1'b0, "short_0deg");
        check_named_expect(10'sd128,  10'sd128, -10'sd128, -10'sd128,
                          -10'sd256,  10'sd0,    12'sd0,    12'sd0,  12'd4095, 1'b0, 1'b0, "short_45deg");

        // 3. Open circuit: b = +a -> Gamma = +1, open_short_flag = 1, VSWR = 4095
        check_named_expect(10'sd256,  10'sd0,    10'sd256,  10'sd0,
                           10'sd256,  10'sd0,    12'sd2047, 12'sd0,  12'd4095, 1'b1, 1'b0, "open_0deg");
        check_named_expect(-10'sd100, 10'sd200, -10'sd100,  10'sd200,
                           10'sd256,  10'sd0,    12'sd2047, 12'sd0,  12'd4095, 1'b1, 1'b0, "open_rot");

        // 4. Purely resistive mismatch: Z = 2.0 (Gamma = +1/3) and Z = 0.5 (Gamma = -1/3)
        check_named_expect(10'sd300,  10'sd0,    10'sd100,  10'sd0,
                           10'sd85,   10'sd0,    12'sd128,  12'sd0,  12'd128,  1'b0, 1'b0, "res_z2");
        check_named_expect(10'sd300,  10'sd0,   -10'sd100,  10'sd0,
                          -10'sd85,   10'sd0,    12'sd32,   12'sd0,  12'd128,  1'b0, 1'b0, "res_z0p5");

        // 5. Purely reactive loads: Gamma = +j -> Z = +j; Gamma = -j -> Z = -j
        check_named_expect(10'sd256,  10'sd0,    10'sd0,    10'sd256,
                           10'sd0,    10'sd256,  12'sd0,    12'sd64, 12'd4095, 1'b0, 1'b0, "ind_pos_j");
        check_named_expect(10'sd256,  10'sd0,    10'sd0,   -10'sd256,
                           10'sd0,   -10'sd256,  12'sd0,   -12'sd64, 12'd4095, 1'b0, 1'b0, "cap_neg_j");
        check_named_expect(10'sd128,  10'sd128, -10'sd128,  10'sd128,
                           10'sd0,    10'sd256,  12'sd0,    12'sd64, 12'd4095, 1'b0, 1'b0, "ind_pos_j_rot");

        // 6. Zero incident wave
        check_named_expect(10'sd0,    10'sd0,    10'sd123, -10'sd45,
                           10'sd0,    10'sd0,    12'sd0,    12'sd0,  12'd4095, 1'b0, 1'b1, "zero_inc");

        // 7. Extreme full-scale corner cases (-512, +511)
        run_vector(10'sh200, 10'sh200, 10'sh200, 10'sh200, "fullscale_neg_open");
        run_vector(10'sh200, 10'sd0,   10'sd256, -10'sd128, "fullscale_a_neg512");
        run_vector(10'sd1,   10'sd0,   10'sd0,   10'sd0,    "min_den_a_1");
        run_vector(10'sd511, 10'sd511, 10'sd100, -10'sd200, "max_pos_a");

        // 8. Back-to-back 1-sample/cycle streaming test (4 samples)
        p_ai[0] = 10'sd256; p_aq[0] =  10'sd0;   p_bi[0] =  10'sd64;  p_bq[0] =  10'sd64;
        p_ai[1] = 10'sd200; p_aq[1] =  10'sd150; p_bi[1] = -10'sd80;  p_bq[1] =  10'sd50;
        p_ai[2] = 10'sd300; p_aq[2] = -10'sd100; p_bi[2] =  10'sd120; p_bq[2] = -10'sd90;
        p_ai[3] = 10'sd180; p_aq[3] =  10'sd220; p_bi[3] =  10'sd30;  p_bq[3] = -10'sd140;

        for (idx = 0; idx < 6; idx = idx + 1) begin
            @(negedge clk);
            if (idx < 4) begin
                in_valid = 1'b1;
                a_i = p_ai[idx]; a_q = p_aq[idx];
                b_i = p_bi[idx]; b_q = p_bq[idx];
            end else begin
                in_valid = 1'b0;
            end
            @(posedge clk);
            #1;
            if (idx >= 1 && idx <= 4) begin
                // After posedge idx:
                // idx=0 drives sample 0 (latched into input regs at posedge 0)
                // idx=1 latches sample 0 into output regs at posedge 1!
                test_cnt = test_cnt + 1;
                golden_model(p_ai[idx-1], p_aq[idx-1], p_bi[idx-1], p_bq[idx-1],
                             eg_r, eg_i, ez_r, ez_x, ev, eos, ezi);
                if (!out_valid || gamma_r !== eg_r || gamma_i !== eg_i ||
                    z_r !== ez_r || z_x !== ez_x || vswr !== ev ||
                    open_short_flag !== eos || zero_inc_flag !== ezi) begin
                    $display("FAIL [stream_%0d]: got G=(%0d,%0d) Z=(%0d,%0d) VSWR=%0d exp G=(%0d,%0d) Z=(%0d,%0d) VSWR=%0d",
                             idx-1, gamma_r, gamma_i, z_r, z_x, vswr, eg_r, eg_i, ez_r, ez_x, ev);
                    err_cnt = err_cnt + 1;
                end
            end
        end

        // 9. 30 random RF phasor pairs (bit-exact vs integer golden + float complex check)
        lfsr = 32'h51A7_C0DE;
        for (idx = 0; idx < 30; idx = idx + 1) begin
            lfsr = next_rng(lfsr);
            r_ai = $signed(lfsr[31:22]);
            lfsr = next_rng(lfsr);
            r_aq = $signed(lfsr[31:22]);
            // Scale b somewhat smaller on half the trials to exercise passive loads well
            lfsr = next_rng(lfsr);
            if (idx < 20)
                r_bi = $signed({lfsr[31], lfsr[31:23]});
            else
                r_bi = $signed(lfsr[31:22]);
            lfsr = next_rng(lfsr);
            if (idx < 20)
                r_bq = $signed({lfsr[31], lfsr[31:23]});
            else
                r_bq = $signed(lfsr[31:22]);

            run_vector(r_ai, r_aq, r_bi, r_bq, "random");
        end

        if (err_cnt == 0) begin
            $display("PASS (%0d vectors verified bit-exact and vs complex floating-point reference)", test_cnt);
        end else begin
            $display("FAIL (%0d errors across %0d vectors)", err_cnt, test_cnt);
        end
        $finish;
    end
endmodule
