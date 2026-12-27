module tb_baro_alt_calc;

    reg                clk;
    reg                rst;
    reg                cfg_we;
    reg         [3:0]  cfg_addr;
    reg         [15:0] cfg_data;
    reg                in_valid;
    reg         [9:0]  p_pitot_a;
    reg         [9:0]  p_pitot_b;
    reg  signed [7:0]  oat_k;

    wire               out_valid;
    wire signed [13:0] alt_out;
    wire signed [11:0] vspeed_out;
    wire        [9:0]  rho_out;
    wire               pitot_fault;

    baro_alt_calc dut (
        .clk         (clk),
        .rst         (rst),
        .cfg_we      (cfg_we),
        .cfg_addr    (cfg_addr),
        .cfg_data    (cfg_data),
        .in_valid    (in_valid),
        .p_pitot_a   (p_pitot_a),
        .p_pitot_b   (p_pitot_b),
        .oat_k       (oat_k),
        .out_valid   (out_valid),
        .alt_out     (alt_out),
        .vspeed_out  (vspeed_out),
        .rho_out     (rho_out),
        .pitot_fault (pitot_fault)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // -------------------------------------------------------------------------
    // Golden reference model state (mirrors config & air-data registers)
    // -------------------------------------------------------------------------
    integer g_qnh_p0;
    integer g_t0_scale;
    integer g_gain_a;
    integer g_gain_b;
    integer g_c0, g_c1, g_c2, g_c3;
    integer g_vs_alpha, g_vs_beta;
    integer g_pitot_thresh;
    integer g_d0, g_d1, g_d2, g_d3;
    integer g_tas_gain;

    integer g_alt_prev;
    integer g_vs_prev;
    integer g_rho_prev;
    integer g_fault_prev;

    // 1-cycle pipeline delay in golden model matching input register stage
    reg     g_pipe_valid;
    integer g_pipe_pa;
    integer g_pipe_pb;
    integer g_pipe_oat;

    integer exp_alt;
    integer exp_vs;
    integer exp_rho;
    integer exp_fault;
    reg     exp_valid;

    integer errors;
    integer checks;
    integer seed;

    // Floor division by 2^shift for signed integers (matches two's-complement arithmetic shift right)
    function integer asr_floor;
        input integer val;
        input integer sh;
        integer div;
        begin
            div = 1 << sh;
            if (val >= 0)
                asr_floor = val / div;
            else
                asr_floor = -((-val + div - 1) / div);
        end
    endfunction

    // Integer square root floor(sqrt(x)) for non-negative x
    function integer isqrt_ref;
        input integer x;
        integer lo, hi, mid;
        begin
            if (x <= 0) begin
                isqrt_ref = 0;
            end else begin
                lo = 0;
                hi = 1024;
                while (lo < hi) begin
                    mid = (lo + hi + 1) / 2;
                    if (mid * mid <= x)
                        lo = mid;
                    else
                        hi = mid - 1;
                end
                isqrt_ref = lo;
            end
        end
    endfunction

    function integer clamp_int;
        input integer x;
        input integer lo;
        input integer hi;
        begin
            if (x < lo)      clamp_int = lo;
            else if (x > hi) clamp_int = hi;
            else             clamp_int = x;
        end
    endfunction

    task golden_reset;
        begin
            g_qnh_p0       = 1013;
            g_t0_scale     = 128;
            g_gain_a       = 128;
            g_gain_b       = 128;
            g_c0           = 0;
            g_c1           = 66;
            g_c2           = 31;
            g_c3           = 13;
            g_vs_alpha     = 16;
            g_vs_beta      = 48;
            g_pitot_thresh = 20;
            g_d0           = 256;
            g_d1           = -104;
            g_d2           = 116;
            g_d3           = -48;
            g_tas_gain     = 32;

            g_alt_prev     = 0;
            g_vs_prev      = 0;
            g_rho_prev     = 0;
            g_fault_prev   = 0;

            g_pipe_valid   = 1'b0;
            g_pipe_pa      = 0;
            g_pipe_pb      = 0;
            g_pipe_oat     = 0;

            exp_valid      = 1'b0;
            exp_alt        = 0;
            exp_vs         = 0;
            exp_rho        = 0;
            exp_fault      = 0;
        end
    endtask

    task golden_compute;
        input integer pa_in;
        input integer pb_in;
        input integer oat_in;
        integer pa_c, pb_c, p_avg, dp, denom;
        integer ratio, s1, w2, v;
        integer p3, t2, p2, t1, p1, alt_isa;
        integer alt_t0, alt_oat, alt_nxt;
        integer alt_delta, vs_sum, vs_nxt;
        integer r3, rt2, r2, rt1, r1, rho_isa;
        integer rho_oat, tas_t, rho_nxt;
        begin
            pa_c = (pa_in * g_gain_a) / 128;
            if (pa_c > 1023) pa_c = 1023;
            pb_c = (pb_in * g_gain_b) / 128;
            if (pb_c > 1023) pb_c = 1023;

            p_avg = (pa_c + pb_c) / 2;
            dp    = (pa_c >= pb_c) ? (pa_c - pb_c) : (pb_c - pa_c);
            exp_fault = (dp > g_pitot_thresh) ? 1 : 0;

            denom = (g_qnh_p0 == 0) ? 1 : g_qnh_p0;
            if (p_avg >= 4 * denom)
                ratio = 16383;
            else
                ratio = (p_avg * 4096) / denom;

            s1 = isqrt_ref(ratio * 64);
            w2 = isqrt_ref(s1 * 128);
            v  = clamp_int(256 - w2, -128, 127);

            p3      = asr_floor(g_c3 * v, 8);
            t2      = g_c2 + p3;
            p2      = asr_floor(t2 * v, 8);
            t1      = (g_c1 * 4) + p2;
            p1      = asr_floor(t1 * v, 1);
            alt_isa = clamp_int(p1 + g_c0, -8192, 8191);

            alt_t0  = asr_floor(alt_isa * g_t0_scale, 7);
            alt_oat = asr_floor(alt_isa * oat_in, 8);
            alt_nxt = clamp_int(alt_t0 + alt_oat, -8192, 8191);

            alt_delta = clamp_int(alt_nxt - g_alt_prev, -2048, 2047);
            vs_sum    = (alt_delta * g_vs_alpha) + (g_vs_prev * g_vs_beta);
            vs_nxt    = clamp_int(asr_floor(vs_sum, 6), -2048, 2047);

            r3      = asr_floor(g_d3 * v, 8);
            rt2     = g_d2 + r3;
            r2      = asr_floor(rt2 * v, 8);
            rt1     = g_d1 + r2;
            r1      = asr_floor(rt1 * v, 5);
            rho_isa = clamp_int(g_d0 + r1, 0, 1023);

            rho_oat = asr_floor(rho_isa * oat_in, 8);
            tas_t   = (dp * g_tas_gain) / 256;
            rho_nxt = clamp_int(rho_isa - rho_oat + tas_t, 0, 1023);

            exp_alt = alt_nxt;
            exp_vs  = vs_nxt;
            exp_rho = rho_nxt;
        end
    endtask

    function integer sext8;
        input [7:0] b;
        begin
            sext8 = b[7] ? (b - 256) : b;
        end
    endfunction

    function integer sext12;
        input [11:0] b;
        begin
            sext12 = b[11] ? (b - 4096) : b;
        end
    endfunction

    // Advance one clock cycle with given stimulus and verify DUT outputs
    task step_cycle;
        input               t_cfg_we;
        input        [3:0]  t_cfg_addr;
        input        [15:0] t_cfg_data;
        input               t_in_valid;
        input        [9:0]  t_pa;
        input        [9:0]  t_pb;
        input signed [7:0]  t_oat;
        begin
            @(negedge clk);
            cfg_we    = t_cfg_we;
            cfg_addr  = t_cfg_addr;
            cfg_data  = t_cfg_data;
            in_valid  = t_in_valid;
            p_pitot_a = t_pa;
            p_pitot_b = t_pb;
            oat_k     = t_oat;

            // Compute expected output for the sample currently in the input register
            if (g_pipe_valid) begin
                golden_compute(g_pipe_pa, g_pipe_pb, g_pipe_oat);
                exp_valid = 1'b1;
            end else begin
                exp_valid = 1'b0;
                exp_alt   = g_alt_prev;
                exp_vs    = g_vs_prev;
                exp_rho   = g_rho_prev;
                exp_fault = g_fault_prev;
            end

            @(posedge clk);
            #1;

            // Update golden state for next cycle
            if (exp_valid) begin
                g_alt_prev   = exp_alt;
                g_vs_prev    = exp_vs;
                g_rho_prev   = exp_rho;
                g_fault_prev = exp_fault;
            end

            if (t_cfg_we) begin
                case (t_cfg_addr)
                    4'h0: g_qnh_p0       = t_cfg_data[9:0];
                    4'h1: g_t0_scale     = t_cfg_data[7:0];
                    4'h2: g_gain_a       = t_cfg_data[7:0];
                    4'h3: g_gain_b       = t_cfg_data[7:0];
                    4'h4: g_c0           = sext12(t_cfg_data[11:0]);
                    4'h5: g_c1           = sext8(t_cfg_data[7:0]);
                    4'h6: g_c2           = sext8(t_cfg_data[7:0]);
                    4'h7: g_c3           = sext8(t_cfg_data[7:0]);
                    4'h8: g_vs_alpha     = t_cfg_data[5:0];
                    4'h9: g_vs_beta      = t_cfg_data[5:0];
                    4'hA: g_pitot_thresh = t_cfg_data[7:0];
                    4'hB: g_d0           = t_cfg_data[9:0];
                    4'hC: g_d1           = sext8(t_cfg_data[7:0]);
                    4'hD: g_d2           = sext8(t_cfg_data[7:0]);
                    4'hE: g_d3           = sext8(t_cfg_data[7:0]);
                    4'hF: g_tas_gain     = t_cfg_data[7:0];
                    default: ;
                endcase
            end

            g_pipe_valid = t_in_valid;
            g_pipe_pa    = t_pa;
            g_pipe_pb    = t_pb;
            g_pipe_oat   = t_oat;

            checks = checks + 1;
            if ((out_valid !== exp_valid) ||
                ($signed(alt_out) !== exp_alt) ||
                ($signed(vspeed_out) !== exp_vs) ||
                (rho_out !== exp_rho[9:0]) ||
                (pitot_fault !== exp_fault[0])) begin
                $display("FAIL cycle %0d: got valid=%b alt=%0d vs=%0d rho=%0d fault=%b | exp valid=%b alt=%0d vs=%0d rho=%0d fault=%b",
                         checks, out_valid, $signed(alt_out), $signed(vspeed_out), rho_out, pitot_fault,
                         exp_valid, exp_alt, exp_vs, exp_rho, exp_fault[0]);
                errors = errors + 1;
            end
        end
    endtask

    task apply_reset;
        begin
            @(negedge clk);
            rst       = 1'b1;
            cfg_we    = 1'b0;
            cfg_addr  = 4'd0;
            cfg_data  = 16'd0;
            in_valid  = 1'b0;
            p_pitot_a = 10'd0;
            p_pitot_b = 10'd0;
            oat_k     = 8'sd0;
            @(posedge clk);
            #1;
            golden_reset();
            @(negedge clk);
            rst = 1'b0;
        end
    endtask

    integer i;
    integer prev_alt_chk;
    reg [9:0]  r_pa, r_pb;
    reg signed [7:0] r_oat;
    reg        r_we;
    reg [3:0]  r_addr;
    reg [15:0] r_data;
    reg        r_val;

    initial begin
        errors = 0;
        checks = 0;
        seed   = 32'h1357_9BDF;

        // ---------------------------------------------------------------------
        // Test 1: Reset & Standard Sea-Level ISA (P = QNH = 1013 -> alt=0, rho=256)
        // ---------------------------------------------------------------------
        apply_reset();
        step_cycle(1'b0, 4'h0, 16'd0, 1'b1, 10'd1013, 10'd1013, 8'sd0);
        step_cycle(1'b0, 4'h0, 16'd0, 1'b0, 10'd0,    10'd0,    8'sd0);
        if (out_valid !== 1'b1 || alt_out !== 14'sd0 || vspeed_out !== 12'sd0 ||
            rho_out !== 10'd256 || pitot_fault !== 1'b0) begin
            $display("FAIL sea-level: alt=%0d vs=%0d rho=%0d fault=%b",
                     $signed(alt_out), $signed(vspeed_out), rho_out, pitot_fault);
            errors = errors + 1;
        end

        // ---------------------------------------------------------------------
        // Test 2: Back-to-back Climb & Descent Tracking (ISA flight profile)
        // ---------------------------------------------------------------------
        prev_alt_chk = 0;
        // Climb: 1013 -> 900 -> 760 -> 620 -> 507 -> 400 hPa
        step_cycle(1'b0, 4'h0, 16'd0, 1'b1, 10'd900, 10'd900, 8'sd0);
        step_cycle(1'b0, 4'h0, 16'd0, 1'b1, 10'd760, 10'd760, 8'sd0);
        if ($signed(alt_out) <= prev_alt_chk || $signed(vspeed_out) <= 0) begin
            $display("FAIL climb step 1: alt=%0d vs=%0d", $signed(alt_out), $signed(vspeed_out));
            errors = errors + 1;
        end
        prev_alt_chk = $signed(alt_out);

        step_cycle(1'b0, 4'h0, 16'd0, 1'b1, 10'd620, 10'd620, 8'sd0);
        if ($signed(alt_out) <= prev_alt_chk || $signed(vspeed_out) <= 0) begin
            $display("FAIL climb step 2: alt=%0d vs=%0d", $signed(alt_out), $signed(vspeed_out));
            errors = errors + 1;
        end
        prev_alt_chk = $signed(alt_out);

        step_cycle(1'b0, 4'h0, 16'd0, 1'b1, 10'd507, 10'd507, 8'sd0);
        if ($signed(alt_out) <= prev_alt_chk || $signed(vspeed_out) <= 0) begin
            $display("FAIL climb step 3: alt=%0d vs=%0d", $signed(alt_out), $signed(vspeed_out));
            errors = errors + 1;
        end
        prev_alt_chk = $signed(alt_out);

        step_cycle(1'b0, 4'h0, 16'd0, 1'b1, 10'd400, 10'd400, 8'sd0);
        if ($signed(alt_out) <= prev_alt_chk || $signed(vspeed_out) <= 0) begin
            $display("FAIL climb step 4: alt=%0d vs=%0d", $signed(alt_out), $signed(vspeed_out));
            errors = errors + 1;
        end
        prev_alt_chk = $signed(alt_out);

        // Descent back toward sea level: 550 -> 750 -> 920 -> 1013 hPa
        step_cycle(1'b0, 4'h0, 16'd0, 1'b1, 10'd550,  10'd550,  8'sd0);
        step_cycle(1'b0, 4'h0, 16'd0, 1'b1, 10'd750,  10'd750,  8'sd0);
        step_cycle(1'b0, 4'h0, 16'd0, 1'b1, 10'd920,  10'd920,  8'sd0);
        step_cycle(1'b0, 4'h0, 16'd0, 1'b1, 10'd1013, 10'd1013, 8'sd0);
        step_cycle(1'b0, 4'h0, 16'd0, 1'b0, 10'd0,    10'd0,    8'sd0);
        if ($signed(vspeed_out) >= 0) begin
            $display("FAIL descent vertical speed should be negative: vs=%0d", $signed(vspeed_out));
            errors = errors + 1;
        end

        // Bubble cycle: out_valid should drop to 0 and outputs hold
        step_cycle(1'b0, 4'h0, 16'd0, 1'b0, 10'd500, 10'd500, 8'sd20);
        if (out_valid !== 1'b0) begin
            $display("FAIL bubble cycle: expected out_valid=0");
            errors = errors + 1;
        end

        // ---------------------------------------------------------------------
        // Test 3: Dual-Pitot Fault Detection (threshold boundary & symmetry)
        // ---------------------------------------------------------------------
        // Default pitot_thresh = 20: dp=20 -> no fault, dp=21 -> fault (both polarities)
        step_cycle(1'b0, 4'h0, 16'd0, 1'b1, 10'd800, 10'd780, 8'sd0);
        step_cycle(1'b0, 4'h0, 16'd0, 1'b1, 10'd800, 10'd779, 8'sd0);
        if (pitot_fault !== 1'b0) begin
            $display("FAIL pitot fault at dp==thresh: expected 0");
            errors = errors + 1;
        end
        step_cycle(1'b0, 4'h0, 16'd0, 1'b1, 10'd779, 10'd800, 8'sd0);
        if (pitot_fault !== 1'b1) begin
            $display("FAIL pitot fault at pa>pb dp==thresh+1: expected 1");
            errors = errors + 1;
        end
        step_cycle(1'b0, 4'h0, 16'd0, 1'b0, 10'd0, 10'd0, 8'sd0);
        if (pitot_fault !== 1'b1) begin
            $display("FAIL pitot fault at pb>pa dp==thresh+1: expected 1");
            errors = errors + 1;
        end

        // ---------------------------------------------------------------------
        // Test 4: Zero-QNH Protection & Saturation Corners
        // ---------------------------------------------------------------------
        // Write qnh_p0 = 0 (protected to denom=1), check no X/overflow
        step_cycle(1'b1, 4'h0, 16'd0,    1'b1, 10'd500,  10'd500,  8'sd0);
        // Zero pressure (max positive altitude saturation +8191)
        step_cycle(1'b1, 4'h0, 16'd1013, 1'b1, 10'd0,    10'd0,    8'sd0);
        // High pressure with low QNH (divider overflow -> ratio_q12=16383)
        step_cycle(1'b1, 4'h0, 16'd100,  1'b1, 10'd1023, 10'd1023, -8'sd128);
        // Max calibration gain saturation (pa_cal & pb_cal saturate at 1023)
        step_cycle(1'b1, 4'h2, 16'd255,  1'b1, 10'd1000, 10'd900,  8'sd127);
        step_cycle(1'b1, 4'h3, 16'd255,  1'b1, 10'd1000, 10'd1000, 8'sd127);
        // Extreme t0_scale & OAT saturation on altitude & density
        step_cycle(1'b1, 4'h1, 16'd255,  1'b1, 10'd200,  10'd200,  8'sd127);
        step_cycle(1'b1, 4'hF, 16'd255,  1'b1, 10'd1023, 10'd0,    -8'sd128);
        // Extreme VS saturation (alpha=63, beta=63, huge altitude swings)
        step_cycle(1'b1, 4'h8, 16'd63,   1'b1, 10'd0,    10'd0,    8'sd0);
        step_cycle(1'b1, 4'h9, 16'd63,   1'b1, 10'd1023, 10'd1023, -8'sd128);
        step_cycle(1'b0, 4'h0, 16'd0,    1'b1, 10'd0,    10'd0,    8'sd127);
        step_cycle(1'b0, 4'h0, 16'd0,    1'b0, 10'd0,    10'd0,    8'sd0);

        // ---------------------------------------------------------------------
        // Test 5: Program all 16 config registers explicitly & run 48 random vectors
        // ---------------------------------------------------------------------
        apply_reset();
        // Exercise every config address 4'h0..4'hF
        step_cycle(1'b1, 4'h0, 16'd1010,  1'b0, 10'd0, 10'd0, 8'sd0);
        step_cycle(1'b1, 4'h1, 16'd132,   1'b0, 10'd0, 10'd0, 8'sd0);
        step_cycle(1'b1, 4'h2, 16'd126,   1'b0, 10'd0, 10'd0, 8'sd0);
        step_cycle(1'b1, 4'h3, 16'd130,   1'b0, 10'd0, 10'd0, 8'sd0);
        step_cycle(1'b1, 4'h4, 16'hFFE0,  1'b0, 10'd0, 10'd0, 8'sd0); // c0 = -32
        step_cycle(1'b1, 4'h5, 16'd68,    1'b0, 10'd0, 10'd0, 8'sd0);
        step_cycle(1'b1, 4'h6, 16'd30,    1'b0, 10'd0, 10'd0, 8'sd0);
        step_cycle(1'b1, 4'h7, 16'd14,    1'b0, 10'd0, 10'd0, 8'sd0);
        step_cycle(1'b1, 4'h8, 16'd20,    1'b0, 10'd0, 10'd0, 8'sd0);
        step_cycle(1'b1, 4'h9, 16'd44,    1'b0, 10'd0, 10'd0, 8'sd0);
        step_cycle(1'b1, 4'hA, 16'd25,    1'b0, 10'd0, 10'd0, 8'sd0);
        step_cycle(1'b1, 4'hB, 16'd260,   1'b0, 10'd0, 10'd0, 8'sd0);
        step_cycle(1'b1, 4'hC, 16'h009A,  1'b0, 10'd0, 10'd0, 8'sd0); // d1 = -102
        step_cycle(1'b1, 4'hD, 16'd112,   1'b0, 10'd0, 10'd0, 8'sd0);
        step_cycle(1'b1, 4'hE, 16'h00D2,  1'b0, 10'd0, 10'd0, 8'sd0); // d3 = -46
        step_cycle(1'b1, 4'hF, 16'd40,    1'b0, 10'd0, 10'd0, 8'sd0);

        for (i = 0; i < 48; i = i + 1) begin
            r_pa   = $random(seed);
            r_pb   = $random(seed);
            r_oat  = $random(seed);
            r_val  = (i % 7 == 0) ? 1'b0 : 1'b1; // mix streaming and occasional bubbles
            r_we   = (i % 5 == 0) ? 1'b1 : 1'b0;
            r_addr = i[3:0];
            r_data = $random(seed);
            if (r_we && r_addr == 4'h0 && (i % 15 == 0))
                r_data = 16'd0; // exercise zero-QNH randomly too
            step_cycle(r_we, r_addr, r_data, r_val, r_pa, r_pb, r_oat);
        end
        // Flush final pipeline sample
        step_cycle(1'b0, 4'h0, 16'd0, 1'b0, 10'd0, 10'd0, 8'sd0);

        if (errors == 0)
            $display("PASS (%0d cycles checked)", checks);
        else
            $display("FAIL (%0d errors across %0d cycles)", errors, checks);
        $finish;
    end

endmodule
