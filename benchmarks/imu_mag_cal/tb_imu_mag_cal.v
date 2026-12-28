`timescale 1ns/1ps

module tb_imu_mag_cal;
    reg               clk;
    reg               rst;
    reg               cfg_we;
    reg  [5:0]        cfg_addr;
    reg  [7:0]        cfg_data;
    reg               sample_we;
    reg  [2:0]        sample_addr;
    reg  [7:0]        sample_data;
    reg               eval_en;
    reg               rd_sensor;

    wire              out_valid;
    wire signed [9:0] cal_x;
    wire signed [9:0] cal_y;
    wire signed [9:0] cal_z;
    wire [15:0]       mag_norm2;
    wire              anomaly_flag;

    imu_mag_cal dut (
        .clk          (clk),
        .rst          (rst),
        .cfg_we       (cfg_we),
        .cfg_addr     (cfg_addr),
        .cfg_data     (cfg_data),
        .sample_we    (sample_we),
        .sample_addr  (sample_addr),
        .sample_data  (sample_data),
        .eval_en      (eval_en),
        .rd_sensor    (rd_sensor),
        .out_valid    (out_valid),
        .cal_x        (cal_x),
        .cal_y        (cal_y),
        .cal_z        (cal_z),
        .mag_norm2    (mag_norm2),
        .anomaly_flag (anomaly_flag)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Shadow state for golden reference
    integer g_sm [0:8];
    integer g_sa [0:8];
    integer g_bm0 [0:2], g_bm1 [0:2], g_bm2 [0:2];
    integer g_ba0 [0:2], g_ba1 [0:2], g_ba2 [0:2];
    integer g_raw_m [0:2], g_raw_a [0:2];
    integer g_dt;

    integer errors;
    integer trials;
    reg [31:0] prng;

    // Exact arithmetic right shift (floor division by 2^s) for 32-bit signed integer
    function integer asr;
        input integer val;
        input integer shift;
        integer div;
        begin
            div = (1 << shift);
            if (val >= 0)
                asr = val / div;
            else
                asr = -(((-val) + div - 1) / div);
        end
    endfunction

    function integer sat8;
        input integer val;
        begin
            if (val > 127)       sat8 = 127;
            else if (val < -128) sat8 = -128;
            else                 sat8 = val;
        end
    endfunction

    function integer sat10;
        input integer val;
        begin
            if (val > 511)       sat10 = 511;
            else if (val < -512) sat10 = -512;
            else                 sat10 = val;
        end
    endfunction

    function integer rand_s8;
        input integer dummy;
        reg [7:0] b;
        begin
            prng = prng * 32'd1664525 + 32'd1013904223;
            b = prng[23:16];
            if (b[7])
                rand_s8 = b - 256;
            else
                rand_s8 = b;
        end
    endfunction

    task do_reset;
        integer i;
        begin
            rst         = 1'b1;
            cfg_we      = 1'b0;
            cfg_addr    = 6'd0;
            cfg_data    = 8'd0;
            sample_we   = 1'b0;
            sample_addr = 3'd0;
            sample_data = 8'd0;
            eval_en     = 1'b0;
            rd_sensor   = 1'b0;
            @(posedge clk);
            @(posedge clk);
            #1;
            rst = 1'b0;

            for (i = 0; i < 9; i = i + 1) begin
                g_sm[i] = (i == 0 || i == 4 || i == 8) ? 64 : 0;
                g_sa[i] = (i == 0 || i == 4 || i == 8) ? 64 : 0;
            end
            for (i = 0; i < 3; i = i + 1) begin
                g_bm0[i] = 0; g_bm1[i] = 0; g_bm2[i] = 0;
                g_ba0[i] = 0; g_ba1[i] = 0; g_ba2[i] = 0;
                g_raw_m[i] = 0; g_raw_a[i] = 0;
            end
            g_dt = 0;
        end
    endtask

    task write_cfg;
        input [5:0]   addr;
        input integer val;
        begin
            cfg_we   = 1'b1;
            cfg_addr = addr;
            cfg_data = val[7:0];
            @(posedge clk);
            #1;
            cfg_we   = 1'b0;

            if (addr < 9)       g_sm[addr]       = val;
            else if (addr < 18) g_sa[addr - 9]   = val;
            else if (addr < 21) g_bm0[addr - 18] = val;
            else if (addr < 24) g_bm1[addr - 21] = val;
            else if (addr < 27) g_bm2[addr - 24] = val;
            else if (addr < 30) g_ba0[addr - 27] = val;
            else if (addr < 33) g_ba1[addr - 30] = val;
            else if (addr < 36) g_ba2[addr - 33] = val;
        end
    endtask

    task load_sample;
        input integer mx, my, mz;
        input integer ax, ay, az;
        input integer dt;
        begin
            sample_we = 1'b1;
            sample_addr = 3'd0; sample_data = mx[7:0]; @(posedge clk); #1;
            sample_addr = 3'd1; sample_data = my[7:0]; @(posedge clk); #1;
            sample_addr = 3'd2; sample_data = mz[7:0]; @(posedge clk); #1;
            sample_addr = 3'd3; sample_data = ax[7:0]; @(posedge clk); #1;
            sample_addr = 3'd4; sample_data = ay[7:0]; @(posedge clk); #1;
            sample_addr = 3'd5; sample_data = az[7:0]; @(posedge clk); #1;
            sample_addr = 3'd6; sample_data = dt[7:0]; @(posedge clk); #1;
            sample_we = 1'b0;

            g_raw_m[0] = mx; g_raw_m[1] = my; g_raw_m[2] = mz;
            g_raw_a[0] = ax; g_raw_a[1] = ay; g_raw_a[2] = az;
            g_dt       = dt;
        end
    endtask

    task eval_and_check;
        input [8*32-1:0] label;
        integer dt2, i;
        integer drift_m [0:2], drift_a [0:2];
        integer ub_m [0:2], ub_a [0:2];
        integer exp_cm [0:2], exp_ca [0:2];
        integer exp_norm2;
        reg     exp_anom;
        integer got_mx, got_my, got_mz;
        integer got_ax, got_ay, got_az;
        begin
            eval_en = 1'b1;
            @(posedge clk);
            #1;
            eval_en = 1'b0;

            if (out_valid !== 1'b1) begin
                $display("FAIL [%0s]: out_valid=%b expected 1", label, out_valid);
                errors = errors + 1;
            end

            // Golden computation
            dt2 = asr(g_dt * g_dt, 6);
            if (dt2 > 127) dt2 = 127;

            for (i = 0; i < 3; i = i + 1) begin
                drift_m[i] = g_bm0[i] + asr(g_bm1[i] * g_dt + g_bm2[i] * dt2 + 32, 6);
                ub_m[i]    = sat8(g_raw_m[i] - drift_m[i]);

                drift_a[i] = g_ba0[i] + asr(g_ba1[i] * g_dt + g_ba2[i] * dt2 + 32, 6);
                ub_a[i]    = sat8(g_raw_a[i] - drift_a[i]);
            end

            for (i = 0; i < 3; i = i + 1) begin
                exp_cm[i] = sat10(asr(
                    g_sm[i*3 + 0] * ub_m[0] +
                    g_sm[i*3 + 1] * ub_m[1] +
                    g_sm[i*3 + 2] * ub_m[2] + 32, 6));
                exp_ca[i] = sat10(asr(
                    g_sa[i*3 + 0] * ub_a[0] +
                    g_sa[i*3 + 1] * ub_a[1] +
                    g_sa[i*3 + 2] * ub_a[2] + 32, 6));
            end

            exp_norm2 = (exp_cm[0] * exp_cm[0] + exp_cm[1] * exp_cm[1] + exp_cm[2] * exp_cm[2]) / 16;
            exp_anom  = (exp_norm2 > 4096) || (exp_norm2 < 256);

            // Read magnetometer outputs
            rd_sensor = 1'b0;
            #1;
            got_mx = cal_x;
            got_my = cal_y;
            got_mz = cal_z;

            // Read accelerometer outputs
            rd_sensor = 1'b1;
            #1;
            got_ax = cal_x;
            got_ay = cal_y;
            got_az = cal_z;

            if (got_mx !== exp_cm[0] || got_my !== exp_cm[1] || got_mz !== exp_cm[2] ||
                got_ax !== exp_ca[0] || got_ay !== exp_ca[1] || got_az !== exp_ca[2] ||
                mag_norm2 !== exp_norm2[15:0] || anomaly_flag !== exp_anom) begin
                $display("FAIL [%0s]:", label);
                $display("  mag  got=(%0d,%0d,%0d) exp=(%0d,%0d,%0d)",
                         got_mx, got_my, got_mz, exp_cm[0], exp_cm[1], exp_cm[2]);
                $display("  acc  got=(%0d,%0d,%0d) exp=(%0d,%0d,%0d)",
                         got_ax, got_ay, got_az, exp_ca[0], exp_ca[1], exp_ca[2]);
                $display("  norm2 got=%0d exp=%0d  anom got=%b exp=%b",
                         mag_norm2, exp_norm2, anomaly_flag, exp_anom);
                errors = errors + 1;
            end
            trials = trials + 1;
        end
    endtask

    integer t, k;
    integer dummy;

    initial begin
        errors = 0;
        trials = 0;
        prng   = 32'h1357_9BDF;

        // 1. Identity calibration at dT = 0 (power-on reset defaults)
        do_reset();
        load_sample(64, 0, 0,  0, 0, 64,  0);
        eval_and_check("ident_unit_dt0");
        if (anomaly_flag !== 1'b0 || mag_norm2 !== 16'd256) begin
            $display("FAIL [ident_unit_dt0]: expected norm2=256 anom=0");
            errors = errors + 1;
        end

        load_sample(-40, 50, -30,  100, -80, 25,  0);
        eval_and_check("ident_mixed_dt0");

        // 2. Quadratic thermal drift cancellation (dT = 0, +64, -64, -128)
        do_reset();
        // Set b0, b1, b2 for mag and accel
        write_cfg(6'd18,  10); write_cfg(6'd19, -12); write_cfg(6'd20,   5); // bm0
        write_cfg(6'd21,  16); write_cfg(6'd22, -20); write_cfg(6'd23,   8); // bm1
        write_cfg(6'd24,   6); write_cfg(6'd25,  -4); write_cfg(6'd26,  12); // bm2
        write_cfg(6'd27,  -8); write_cfg(6'd28,  14); write_cfg(6'd29,  -6); // ba0
        write_cfg(6'd30, -10); write_cfg(6'd31,  18); write_cfg(6'd32, -16); // ba1
        write_cfg(6'd33,   8); write_cfg(6'd34,  -6); write_cfg(6'd35,  10); // ba2

        // At dT = +64 (1.0): dt2 = 64 (1.0), exact drift = b0 + b1 + b2
        // mag drifts: (32, -36, 25), acc drifts: (-10, 26, -12) -> exact zero cancellation
        load_sample(32, -36, 25,  -10, 26, -12,  64);
        eval_and_check("thermal_cancel_pos");
        rd_sensor = 1'b0; #1;
        if (cal_x !== 10'sd0 || cal_y !== 10'sd0 || cal_z !== 10'sd0) begin
            $display("FAIL [thermal_cancel_pos]: expected exact zero cancellation");
            errors = errors + 1;
        end

        // At dT = -64 (-1.0): dt2 = +64 (+1.0), drift = b0 - b1 + b2
        // mag drifts: (0, 4, 9), acc drifts: (10, -10, 20)
        load_sample(64, 4, 9,  10, -10, 84,  -64);
        eval_and_check("thermal_cancel_neg");

        // At dT = -128 (-2.0): dt2 saturates to +127
        load_sample(90, -50, 70,  -40, 80, -30,  -128);
        eval_and_check("thermal_dt2_sat");

        // 3. 3x3 soft-iron / cross-axis rotation and scaling
        do_reset();
        // Sm: 90-deg Z rotation with 1.5x (96) X/Y scale and 0.75x (48) Z scale + cross terms
        write_cfg(6'd0,   0); write_cfg(6'd1, -96); write_cfg(6'd2,   8);
        write_cfg(6'd3,  96); write_cfg(6'd4,   0); write_cfg(6'd5,  -8);
        write_cfg(6'd6,   4); write_cfg(6'd7,  -4); write_cfg(6'd8,  48);
        // Sa: anisotropic scale + misalignment skew
        write_cfg(6'd9,  70); write_cfg(6'd10, 12); write_cfg(6'd11, -6);
        write_cfg(6'd12,-10); write_cfg(6'd13, 60); write_cfg(6'd14,  8);
        write_cfg(6'd15,  5); write_cfg(6'd16, -9); write_cfg(6'd17, 68);
        write_cfg(6'd18,  4); write_cfg(6'd21, -8); write_cfg(6'd24,  4);
        load_sample(50, -30, 40,  10, -20, 64,  32);
        eval_and_check("rot_soft_iron");

        // 4. Magnetic field anomaly threshold exact boundaries (255/256 and 4096/4097)
        do_reset();
        // Lower boundary: 63^2 + 11^2 = 4090 -> 4090>>4 = 255 -> anomaly=1
        load_sample(63, 11, 0,  0, 0, 64,  0);
        eval_and_check("anom_low_255");
        if (mag_norm2 !== 16'd255 || anomaly_flag !== 1'b1) begin
            $display("FAIL [anom_low_255]: got norm2=%0d anom=%b", mag_norm2, anomaly_flag);
            errors = errors + 1;
        end

        // Lower boundary: 64^2 = 4096 -> 4096>>4 = 256 -> anomaly=0
        load_sample(64, 0, 0,  0, 0, 64,  0);
        eval_and_check("anom_low_256");
        if (mag_norm2 !== 16'd256 || anomaly_flag !== 1'b0) begin
            $display("FAIL [anom_low_256]: got norm2=%0d anom=%b", mag_norm2, anomaly_flag);
            errors = errors + 1;
        end

        // Upper boundary: cal_mx = 256 -> 256^2>>4 = 4096 -> anomaly=0
        // Sm row 0 = [127, 127, 0], ub = [64, 65, 0] -> (127*129 + 32)>>>6 = 256
        // Sm row 1 = [0, 0, 64] so cal_my = ub_mz
        write_cfg(6'd0, 127); write_cfg(6'd1, 127); write_cfg(6'd2,  0);
        write_cfg(6'd3,   0); write_cfg(6'd4,   0); write_cfg(6'd5, 64);
        write_cfg(6'd6,   0); write_cfg(6'd7,   0); write_cfg(6'd8,  0);

        load_sample(64, 65, 0,  0, 0, 64,  0);
        eval_and_check("anom_high_4096");
        if (mag_norm2 !== 16'd4096 || anomaly_flag !== 1'b0) begin
            $display("FAIL [anom_high_4096]: got norm2=%0d anom=%b", mag_norm2, anomaly_flag);
            errors = errors + 1;
        end

        // Upper boundary + 1: cal_m = (256, 4, 0) -> (65536 + 16)>>4 = 4097 -> anomaly=1
        load_sample(64, 65, 4,  0, 0, 64,  0);
        eval_and_check("anom_high_4097");
        if (mag_norm2 !== 16'd4097 || anomaly_flag !== 1'b1) begin
            $display("FAIL [anom_high_4097]: got norm2=%0d anom=%b", mag_norm2, anomaly_flag);
            errors = errors + 1;
        end

        // 5. Saturation corners (sat8 positive/negative, sat10 positive/negative, max norm2)
        do_reset();
        // Force large negative drift -> unbiased saturates to +127, Sm all -128 -> sat10 to -512
        for (k = 0; k < 18; k = k + 1) write_cfg(k[5:0], -128);
        for (k = 18; k < 36; k = k + 1) write_cfg(k[5:0], -128);
        load_sample(127, 127, 127,  127, 127, 127,  127);
        eval_and_check("sat_neg_max_norm2");
        if (mag_norm2 !== 16'd49152 || anomaly_flag !== 1'b1) begin
            $display("FAIL [sat_neg_max_norm2]: got norm2=%0d anom=%b", mag_norm2, anomaly_flag);
            errors = errors + 1;
        end

        // Force large positive drift -> unbiased saturates to -128, Sm all -128 -> sat10 to +511
        for (k = 18; k < 36; k = k + 1) write_cfg(k[5:0], 127);
        load_sample(-128, -128, -128,  -128, -128, -128,  127);
        eval_and_check("sat_pos_all");

        // 6. 40 random sensor/calibration trials
        for (t = 0; t < 40; t = t + 1) begin
            for (k = 0; k < 36; k = k + 1) begin
                write_cfg(k[5:0], rand_s8(dummy));
            end
            load_sample(
                rand_s8(dummy), rand_s8(dummy), rand_s8(dummy),
                rand_s8(dummy), rand_s8(dummy), rand_s8(dummy),
                rand_s8(dummy)
            );
            eval_and_check("random_trial");
        end

        if (errors == 0)
            $display("PASS (%0d evaluations)", trials);
        else
            $display("FAIL (%0d errors across %0d evaluations)", errors, trials);

        $finish;
    end
endmodule
