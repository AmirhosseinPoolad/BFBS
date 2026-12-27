`timescale 1ns/1ps

module tb_satellite_ephem;
    reg               clk;
    reg               rst;
    reg               cfg_we;
    reg  [2:0]        cfg_sel;
    reg  [9:0]        cfg_data;
    reg               in_valid;
    reg  signed [9:0] mean_anom;

    wire               out_valid;
    wire signed [9:0]  ecc_anom;
    wire signed [11:0] rad_out;
    wire signed [11:0] x_orb;
    wire signed [11:0] y_orb;
    wire signed [9:0]  kepler_res;

    satellite_ephem dut (
        .clk        (clk),
        .rst        (rst),
        .cfg_we     (cfg_we),
        .cfg_sel    (cfg_sel),
        .cfg_data   (cfg_data),
        .in_valid   (in_valid),
        .mean_anom  (mean_anom),
        .out_valid  (out_valid),
        .ecc_anom   (ecc_anom),
        .rad_out    (rad_out),
        .x_orb      (x_orb),
        .y_orb      (y_orb),
        .kepler_res (kepler_res)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // -------------------------------------------------------------------------
    // Bit-exact integer golden model (independent arithmetic implementation)
    // -------------------------------------------------------------------------
    function integer ashr;
        input integer v;
        input integer sh;
        integer d;
        begin
            d = 1 << sh;
            if (v >= 0)
                ashr = v / d;
            else
                ashr = -(((-v) + d - 1) / d);
        end
    endfunction

    function integer clip;
        input integer v;
        input integer lo;
        input integer hi;
        begin
            if (v < lo) clip = lo;
            else if (v > hi) clip = hi;
            else clip = v;
        end
    endfunction

    task golden_sincos;
        input  integer x;
        output integer sx;
        output integer cx;
        integer x2, x3, x4, x5;
        integer x3_div6, x5_div120, x4_div24, x2_div2;
        begin
            x2        = ashr(x * x, 8);
            x3        = ashr(x2 * x, 8);
            x4        = ashr(x2 * x2, 8);
            x5        = ashr(x3 * x2, 8);
            x3_div6   = ashr(x3 * 683, 12);
            x5_div120 = ashr(x5 * 273, 15);
            x4_div24  = ashr(x4 * 683, 14);
            x2_div2   = ashr(x2, 1);
            sx        = clip(x - x3_div6 + x5_div120, -256, 256);
            cx        = clip(256 - x2_div2 + x4_div24, -256, 256);
        end
    endtask

    task golden_ephem;
        input  integer m_in;
        input  integer ecc_in;
        input  integer a_in;
        input  integer omega_in;
        input  integer cus_in;
        input  integer cuc_in;
        input  integer crs_in;
        input  integer crc_in;
        output integer g_e2;
        output integer g_r;
        output integer g_x;
        output integer g_y;
        output integer g_res;
        integer e0, s0, c0, f0, df0, f0_abs, df0_s, q0, e1;
        integer s1, c1, f1, df1, f1_abs, df1_s, q1, e2;
        integer s2, c2, es2, ec2, phi, sp, cp, sin2p, cos2p;
        integer du, dr, r0, u, su, cu;
        begin
            // Iteration 1
            e0 = m_in;
            golden_sincos(e0, s0, c0);
            f0     = e0 - ashr(ecc_in * s0, 8) - m_in;
            df0    = 256 - ashr(ecc_in * c0, 8);
            f0_abs = (f0 < 0) ? -f0 : f0;
            if (f0_abs > 1023) f0_abs = 1023;
            df0_s  = (df0 < 16) ? 16 : df0;
            q0     = (f0_abs * 256) / df0_s;
            if (q0 > 4095) q0 = 4095;
            e1     = clip((f0 < 0) ? (e0 + q0) : (e0 - q0), -512, 511);

            // Iteration 2
            golden_sincos(e1, s1, c1);
            f1     = e1 - ashr(ecc_in * s1, 8) - m_in;
            df1    = 256 - ashr(ecc_in * c1, 8);
            f1_abs = (f1 < 0) ? -f1 : f1;
            if (f1_abs > 1023) f1_abs = 1023;
            df1_s  = (df1 < 16) ? 16 : df1;
            q1     = (f1_abs * 256) / df1_s;
            if (q1 > 4095) q1 = 4095;
            e2     = clip((f1 < 0) ? (e1 + q1) : (e1 - q1), -512, 511);

            // Residual, perturbations & orbital plane
            golden_sincos(e2, s2, c2);
            es2   = ashr(ecc_in * s2, 8);
            ec2   = ashr(ecc_in * c2, 8);
            g_res = clip(e2 - es2 - m_in, -512, 511);

            phi   = clip(e2 + omega_in, -512, 511);
            golden_sincos(phi, sp, cp);
            sin2p = clip(ashr(sp * cp, 7), -256, 256);
            cos2p = clip(ashr(cp * cp - sp * sp, 8), -256, 256);

            du    = ashr(cus_in * sin2p + cuc_in * cos2p, 8);
            dr    = ashr(crs_in * sin2p + crc_in * cos2p, 8);

            r0    = ashr(a_in * (256 - ec2), 8);
            g_r   = clip(r0 + dr, -2048, 2047);

            u     = clip(phi + du, -512, 511);
            golden_sincos(u, su, cu);
            g_x   = clip(ashr(g_r * cu, 8), -2048, 2047);
            g_y   = clip(ashr(g_r * su, 8), -2048, 2047);
            g_e2  = e2;
        end
    endtask

    // Real-valued floating-point sin/cos & Kepler solver (independent physics check)
    function real real_sin;
        input real a;
        real a2, term, sum;
        integer k;
        begin
            a2   = a * a;
            term = a;
            sum  = a;
            for (k = 1; k <= 8; k = k + 1) begin
                term = -term * a2 / ((2.0 * k) * (2.0 * k + 1.0));
                sum  = sum + term;
            end
            real_sin = sum;
        end
    endfunction

    function real real_cos;
        input real a;
        real a2, term, sum;
        integer k;
        begin
            a2   = a * a;
            term = 1.0;
            sum  = 1.0;
            for (k = 1; k <= 8; k = k + 1) begin
                term = -term * a2 / ((2.0 * k - 1.0) * (2.0 * k));
                sum  = sum + term;
            end
            real_cos = sum;
        end
    endfunction

    function real real_abs;
        input real v;
        begin
            real_abs = (v < 0.0) ? -v : v;
        end
    endfunction

    function real solve_kepler_real;
        input real m_rad;
        input real ecc_val;
        real e_cur, f_val, df_val;
        integer it;
        begin
            e_cur = m_rad;
            for (it = 0; it < 12; it = it + 1) begin
                f_val  = e_cur - ecc_val * real_sin(e_cur) - m_rad;
                df_val = 1.0 - ecc_val * real_cos(e_cur);
                e_cur  = e_cur - f_val / df_val;
            end
            solve_kepler_real = e_cur;
        end
    endfunction

    // Configuration helper
    task write_cfg;
        input [2:0] sel;
        input [9:0] data;
        begin
            @(negedge clk);
            cfg_we   = 1'b1;
            cfg_sel  = sel;
            cfg_data = data;
            @(posedge clk);
            @(negedge clk);
            cfg_we   = 1'b0;
        end
    endtask

    task load_ephem;
        input integer ecc_v;
        input integer a_v;
        input integer omega_v;
        input integer cus_v;
        input integer cuc_v;
        input integer crs_v;
        input integer crc_v;
        begin
            write_cfg(3'd0, ecc_v[9:0]);
            write_cfg(3'd1, a_v[9:0]);
            write_cfg(3'd2, omega_v[9:0]);
            write_cfg(3'd3, cus_v[9:0]);
            write_cfg(3'd4, cuc_v[9:0]);
            write_cfg(3'd5, crs_v[9:0]);
            write_cfg(3'd6, crc_v[9:0]);
        end
    endtask

    integer errors;
    integer tests;

    task run_case;
        input integer m_v;
        input integer ecc_v;
        input integer a_v;
        input integer omega_v;
        input integer cus_v;
        input integer cuc_v;
        input integer crs_v;
        input integer crc_v;
        input integer check_real;
        integer g_e2, g_r, g_x, g_y, g_res;
        real m_rad, ecc_real, e_true, e_hw, res_real, err_e;
        begin
            load_ephem(ecc_v, a_v, omega_v, cus_v, cuc_v, crs_v, crc_v);
            @(negedge clk);
            in_valid  = 1'b1;
            mean_anom = m_v[9:0];
            @(posedge clk); // Cycle 1: captured in input reg
            @(negedge clk);
            in_valid  = 1'b0;
            @(posedge clk); // Cycle 2: captured in output reg
            #1;

            golden_ephem(m_v, ecc_v, a_v, omega_v, cus_v, cuc_v, crs_v, crc_v,
                         g_e2, g_r, g_x, g_y, g_res);

            tests = tests + 1;
            if (out_valid !== 1'b1 ||
                $signed(ecc_anom)   !== g_e2 ||
                $signed(rad_out)    !== g_r  ||
                $signed(x_orb)      !== g_x  ||
                $signed(y_orb)      !== g_y  ||
                $signed(kepler_res) !== g_res) begin
                $display("FAIL test %0d: M=%0d e=%0d a=%0d om=%0d", tests, m_v, ecc_v, a_v, omega_v);
                $display("  DUT: valid=%b E=%0d r=%0d x=%0d y=%0d res=%0d",
                         out_valid, $signed(ecc_anom), $signed(rad_out),
                         $signed(x_orb), $signed(y_orb), $signed(kepler_res));
                $display("  REF: valid=1 E=%0d r=%0d x=%0d y=%0d res=%0d",
                         g_e2, g_r, g_x, g_y, g_res);
                errors = errors + 1;
            end

            if (check_real) begin
                m_rad    = m_v / 256.0;
                ecc_real = ecc_v / 256.0;
                e_true   = solve_kepler_real(m_rad, ecc_real);
                e_hw     = $signed(ecc_anom) / 256.0;
                res_real = real_abs(e_hw - ecc_real * real_sin(e_hw) - m_rad);
                err_e    = real_abs(e_hw - e_true);
                if (res_real > 0.04 || err_e > 0.05) begin
                    $display("FAIL physics test %0d: M=%0f e=%0f E_hw=%0f E_true=%0f res=%0f err=%0f",
                             tests, m_rad, ecc_real, e_hw, e_true, res_real, err_e);
                    errors = errors + 1;
                end
            end
        end
    endtask

    // Deterministic LCG PRNG
    reg [31:0] rng;
    function integer rand_range;
        input integer lo;
        input integer hi;
        integer span;
        begin
            rng = rng * 32'd1664525 + 32'd1013904223;
            span = hi - lo + 1;
            rand_range = lo + ((rng >> 8) % span);
        end
    endfunction

    integer k;
    integer r_m, r_e, r_a, r_om, r_cus, r_cuc, r_crs, r_crc;
    integer g_e2_a, g_r_a, g_x_a, g_y_a, g_res_a;
    integer g_e2_b, g_r_b, g_x_b, g_y_b, g_res_b;

    initial begin
        errors    = 0;
        tests     = 0;
        rng       = 32'h1357_9BDF;
        rst       = 1'b1;
        cfg_we    = 1'b0;
        cfg_sel   = 3'd0;
        cfg_data  = 10'd0;
        in_valid  = 1'b0;
        mean_anom = 10'sd0;

        repeat (3) @(posedge clk);
        @(negedge clk);
        rst = 1'b0;

        // -----------------------------------------------------------------
        // 1. Circular orbits (e = 0): E == M and kepler_res == 0
        // -----------------------------------------------------------------
        run_case(   0,   0, 256,   0,   0,   0,   0,   0, 1);
        if ($signed(ecc_anom) !== 0 || $signed(kepler_res) !== 0) begin
            $display("FAIL circular M=0"); errors = errors + 1;
        end
        run_case( 200,   0, 384,   0,   0,   0,   0,   0, 1);
        if ($signed(ecc_anom) !== 200 || $signed(kepler_res) !== 0) begin
            $display("FAIL circular M=200"); errors = errors + 1;
        end
        run_case(-256,   0, 512,  64,   0,   0,   0,   0, 1);
        if ($signed(ecc_anom) !== -256 || $signed(kepler_res) !== 0) begin
            $display("FAIL circular M=-256"); errors = errors + 1;
        end

        // -----------------------------------------------------------------
        // 2. Eccentric orbits (e = 0.25 -> 64, e = 0.50 -> 128)
        // -----------------------------------------------------------------
        run_case( 128,  64, 384,   0,   0,   0,   0,   0, 1);
        run_case(-192,  64, 384,   0,   0,   0,   0,   0, 1);
        run_case( 256,  64, 512,   0,   0,   0,   0,   0, 1);
        run_case( 128, 128, 384,   0,   0,   0,   0,   0, 1);
        run_case( 256, 128, 512,   0,   0,   0,   0,   0, 1);
        run_case(-220, 128, 400,   0,   0,   0,   0,   0, 1);

        // -----------------------------------------------------------------
        // 3. Harmonic perturbations (Cus, Cuc, Crs, Crc, omega)
        // -----------------------------------------------------------------
        run_case( 160,  64, 384,  80,  32, -24,  48, -40, 1);
        run_case(-140,  96, 448, -96, -40,  36, -52,  60, 1);
        run_case( 200, 144, 512,  48,  45,  28,  64,  32, 1);
        run_case(  64, 176, 320, -64, -30, -30,  40, -20, 1);

        // -----------------------------------------------------------------
        // 4. Back-to-back streaming check (1 sample/cycle throughput)
        // -----------------------------------------------------------------
        load_ephem(96, 400, 32, 20, -16, 24, 12);
        golden_ephem( 100, 96, 400, 32, 20, -16, 24, 12,
                      g_e2_a, g_r_a, g_x_a, g_y_a, g_res_a);
        golden_ephem(-150, 96, 400, 32, 20, -16, 24, 12,
                      g_e2_b, g_r_b, g_x_b, g_y_b, g_res_b);
        @(negedge clk);
        in_valid  = 1'b1;
        mean_anom = 10'sd100;
        @(posedge clk);
        @(negedge clk);
        mean_anom = -10'sd150;
        @(posedge clk); #1;
        tests = tests + 1;
        if (out_valid !== 1'b1 || $signed(ecc_anom) !== g_e2_a ||
            $signed(rad_out) !== g_r_a || $signed(x_orb) !== g_x_a ||
            $signed(y_orb) !== g_y_a || $signed(kepler_res) !== g_res_a) begin
            $display("FAIL back-to-back sample A"); errors = errors + 1;
        end
        @(negedge clk);
        in_valid = 1'b0;
        @(posedge clk); #1;
        tests = tests + 1;
        if (out_valid !== 1'b1 || $signed(ecc_anom) !== g_e2_b ||
            $signed(rad_out) !== g_r_b || $signed(x_orb) !== g_x_b ||
            $signed(y_orb) !== g_y_b || $signed(kepler_res) !== g_res_b) begin
            $display("FAIL back-to-back sample B"); errors = errors + 1;
        end

        // -----------------------------------------------------------------
        // 5. 30 random orbital parameter sets (bit-exact + physics check)
        // -----------------------------------------------------------------
        for (k = 0; k < 30; k = k + 1) begin
            r_e   = rand_range(0, 192);
            // Keep M such that converged E stays comfortably inside [-1.85, +1.85]
            r_m   = rand_range(-240, 240);
            r_a   = rand_range(256, 768);
            r_om  = rand_range(-96, 96);
            r_cus = rand_range(-48, 48);
            r_cuc = rand_range(-48, 48);
            r_crs = rand_range(-64, 64);
            r_crc = rand_range(-64, 64);
            run_case(r_m, r_e, r_a, r_om, r_cus, r_cuc, r_crs, r_crc, 1);
        end

        if (errors == 0) begin
            $display("PASS (%0d vectors verified bit-exact + floating-point Kepler check)", tests);
        end else begin
            $display("FAIL (%0d errors out of %0d vectors)", errors, tests);
        end
        $finish;
    end
endmodule
