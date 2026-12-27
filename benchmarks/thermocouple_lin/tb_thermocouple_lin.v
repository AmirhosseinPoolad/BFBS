module tb_thermocouple_lin;
    localparam N_CH   = 8;
    localparam CH_W   = 3;
    localparam N_SEG  = 8;
    localparam SEG_W  = 3;
    localparam W      = 6;
    localparam C0_W   = 8;
    localparam CJ_W   = 8;
    localparam TEMP_W = 9;
    localparam ADC_W  = SEG_W + W;

    reg                        clk;
    reg                        rst;
    reg                        adc_we;
    reg  [CH_W-1:0]            adc_ch;
    reg  [ADC_W-1:0]           adc_mv;
    reg                        coef_we;
    reg  [SEG_W-1:0]           coef_seg;
    reg  signed [C0_W-1:0]     coef_c0;
    reg  signed [W-1:0]        coef_c1;
    reg  signed [W-1:0]        coef_c2;
    reg  signed [W-1:0]        coef_c3;
    reg                        ctrl_we;
    reg  signed [CJ_W-1:0]     cj_temp;
    reg  signed [TEMP_W-1:0]   alarm_hi;
    reg  signed [TEMP_W-1:0]   alarm_lo;
    reg                        sample_strobe;
    reg  [CH_W-1:0]            rd_ch;

    wire signed [TEMP_W-1:0]   rd_temp;
    wire                       rd_hi_alm;
    wire                       rd_lo_alm;
    wire                       any_hi_alm;
    wire                       any_lo_alm;
    wire                       out_valid;

    thermocouple_lin #(
        .N_CH   (N_CH),
        .CH_W   (CH_W),
        .N_SEG  (N_SEG),
        .SEG_W  (SEG_W),
        .W      (W),
        .C0_W   (C0_W),
        .CJ_W   (CJ_W),
        .TEMP_W (TEMP_W)
    ) dut (
        .clk           (clk),
        .rst           (rst),
        .adc_we        (adc_we),
        .adc_ch        (adc_ch),
        .adc_mv        (adc_mv),
        .coef_we       (coef_we),
        .coef_seg      (coef_seg),
        .coef_c0       (coef_c0),
        .coef_c1       (coef_c1),
        .coef_c2       (coef_c2),
        .coef_c3       (coef_c3),
        .ctrl_we       (ctrl_we),
        .cj_temp       (cj_temp),
        .alarm_hi      (alarm_hi),
        .alarm_lo      (alarm_lo),
        .sample_strobe (sample_strobe),
        .rd_ch         (rd_ch),
        .rd_temp       (rd_temp),
        .rd_hi_alm     (rd_hi_alm),
        .rd_lo_alm     (rd_lo_alm),
        .any_hi_alm    (any_hi_alm),
        .any_lo_alm    (any_lo_alm),
        .out_valid     (out_valid)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Golden model shadow state
    integer m_adc [0:N_CH-1];
    integer m_c0  [0:N_SEG-1];
    integer m_c1  [0:N_SEG-1];
    integer m_c2  [0:N_SEG-1];
    integer m_c3  [0:N_SEG-1];
    integer m_cj;
    integer m_hi;
    integer m_lo;

    integer exp_temp [0:N_CH-1];
    integer exp_hi   [0:N_CH-1];
    integer exp_lo   [0:N_CH-1];
    integer exp_any_hi;
    integer exp_any_lo;

    integer err_cnt;
    integer seed;

    // Exact floor division by 2^W = 64 for signed integers (matches arithmetic >>> 6)
    function integer floor_div64;
        input integer val;
        begin
            if (val >= 0) begin
                floor_div64 = val / 64;
            end else begin
                floor_div64 = -(((-val) + 63) / 64);
            end
        end
    endfunction

    function integer sat6;
        input integer val;
        begin
            if (val > 31)       sat6 = 31;
            else if (val < -32) sat6 = -32;
            else                sat6 = val;
        end
    endfunction

    function integer sat9;
        input integer val;
        begin
            if (val > 255)       sat9 = 255;
            else if (val < -256) sat9 = -256;
            else                 sat9 = val;
        end
    endfunction

    task compute_golden;
        integer c, seg, dx;
        integer p3, s2, p2, s1, p1, t;
        begin
            exp_any_hi = 0;
            exp_any_lo = 0;
            for (c = 0; c < N_CH; c = c + 1) begin
                seg = (m_adc[c] >> W) & ((1 << SEG_W) - 1);
                dx  = m_adc[c] & ((1 << W) - 1);
                p3  = floor_div64(m_c3[seg] * dx);
                s2  = sat6(m_c2[seg] + p3);
                p2  = floor_div64(s2 * dx);
                s1  = sat6(m_c1[seg] + p2);
                p1  = floor_div64(s1 * dx);
                t   = sat9(m_c0[seg] + p1 + m_cj);
                exp_temp[c] = t;
                exp_hi[c]   = (t > m_hi) ? 1 : 0;
                exp_lo[c]   = (t < m_lo) ? 1 : 0;
                if (exp_hi[c] != 0) exp_any_hi = 1;
                if (exp_lo[c] != 0) exp_any_lo = 1;
            end
        end
    endtask

    task apply_reset;
        integer i;
        begin
            rst           = 1'b1;
            adc_we        = 1'b0;
            adc_ch        = {CH_W{1'b0}};
            adc_mv        = {ADC_W{1'b0}};
            coef_we       = 1'b0;
            coef_seg      = {SEG_W{1'b0}};
            coef_c0       = {C0_W{1'b0}};
            coef_c1       = {W{1'b0}};
            coef_c2       = {W{1'b0}};
            coef_c3       = {W{1'b0}};
            ctrl_we       = 1'b0;
            cj_temp       = {CJ_W{1'b0}};
            alarm_hi      = {TEMP_W{1'b0}};
            alarm_lo      = {TEMP_W{1'b0}};
            sample_strobe = 1'b0;
            rd_ch         = {CH_W{1'b0}};
            repeat (2) @(posedge clk);
            #1;
            rst = 1'b0;
            for (i = 0; i < N_CH; i = i + 1) begin
                m_adc[i]    = 0;
                exp_temp[i] = 0;
                exp_hi[i]   = 0;
                exp_lo[i]   = 0;
            end
            for (i = 0; i < N_SEG; i = i + 1) begin
                m_c0[i] = 0;
                m_c1[i] = 0;
                m_c2[i] = 0;
                m_c3[i] = 0;
            end
            m_cj       = 0;
            m_hi       = 255;
            m_lo       = -256;
            exp_any_hi = 0;
            exp_any_lo = 0;
        end
    endtask

    task write_coef;
        input integer seg;
        input integer c0;
        input integer c1;
        input integer c2;
        input integer c3;
        begin
            @(negedge clk);
            coef_we  = 1'b1;
            coef_seg = seg[SEG_W-1:0];
            coef_c0  = c0[C0_W-1:0];
            coef_c1  = c1[W-1:0];
            coef_c2  = c2[W-1:0];
            coef_c3  = c3[W-1:0];
            @(posedge clk);
            #1;
            coef_we  = 1'b0;
            m_c0[seg] = c0;
            m_c1[seg] = c1;
            m_c2[seg] = c2;
            m_c3[seg] = c3;
        end
    endtask

    task write_adc;
        input integer ch;
        input integer mv;
        begin
            @(negedge clk);
            adc_we = 1'b1;
            adc_ch = ch[CH_W-1:0];
            adc_mv = mv[ADC_W-1:0];
            @(posedge clk);
            #1;
            adc_we    = 1'b0;
            m_adc[ch] = mv;
        end
    endtask

    task write_ctrl;
        input integer cj;
        input integer hi;
        input integer lo;
        begin
            @(negedge clk);
            ctrl_we  = 1'b1;
            cj_temp  = cj[CJ_W-1:0];
            alarm_hi = hi[TEMP_W-1:0];
            alarm_lo = lo[TEMP_W-1:0];
            @(posedge clk);
            #1;
            ctrl_we = 1'b0;
            m_cj    = cj;
            m_hi    = hi;
            m_lo    = lo;
        end
    endtask

    task strobe_and_verify;
        input integer tag;
        integer c;
        begin
            compute_golden;
            @(negedge clk);
            sample_strobe = 1'b1;
            @(posedge clk);
            #1;
            sample_strobe = 1'b0;

            if (out_valid !== 1'b1) begin
                $display("FAIL [tag %0d]: out_valid=%b expected 1", tag, out_valid);
                err_cnt = err_cnt + 1;
            end
            if (any_hi_alm !== exp_any_hi[0]) begin
                $display("FAIL [tag %0d]: any_hi_alm=%b expected %b", tag, any_hi_alm, exp_any_hi[0]);
                err_cnt = err_cnt + 1;
            end
            if (any_lo_alm !== exp_any_lo[0]) begin
                $display("FAIL [tag %0d]: any_lo_alm=%b expected %b", tag, any_lo_alm, exp_any_lo[0]);
                err_cnt = err_cnt + 1;
            end

            // Read back all N_CH channels via 1-cycle registered readout mux
            for (c = 0; c < N_CH; c = c + 1) begin
                @(negedge clk);
                rd_ch = c[CH_W-1:0];
                @(posedge clk);
                #1;
                if (out_valid !== 1'b0) begin
                    $display("FAIL [tag %0d ch %0d]: out_valid=%b expected 0 on idle cycle",
                             tag, c, out_valid);
                    err_cnt = err_cnt + 1;
                end
                if ($signed(rd_temp) !== exp_temp[c]) begin
                    $display("FAIL [tag %0d ch %0d]: rd_temp=%0d expected %0d (adc=%0d seg=%0d dx=%0d)",
                             tag, c, $signed(rd_temp), exp_temp[c], m_adc[c], m_adc[c] >> W, m_adc[c] & 63);
                    err_cnt = err_cnt + 1;
                end
                if (rd_hi_alm !== exp_hi[c][0]) begin
                    $display("FAIL [tag %0d ch %0d]: rd_hi_alm=%b expected %b (temp=%0d hi=%0d)",
                             tag, c, rd_hi_alm, exp_hi[c][0], $signed(rd_temp), m_hi);
                    err_cnt = err_cnt + 1;
                end
                if (rd_lo_alm !== exp_lo[c][0]) begin
                    $display("FAIL [tag %0d ch %0d]: rd_lo_alm=%b expected %b (temp=%0d lo=%0d)",
                             tag, c, rd_lo_alm, exp_lo[c][0], $signed(rd_temp), m_lo);
                    err_cnt = err_cnt + 1;
                end
            end
        end
    endtask

    // Helper for deterministic signed random in [lo_val, hi_val]
    function integer rand_range;
        input integer lo_val;
        input integer hi_val;
        integer span;
        integer r;
        begin
            span = hi_val - lo_val + 1;
            r = $random(seed);
            if (r < 0) r = -r;
            rand_range = lo_val + (r % span);
        end
    endfunction

    integer t_idx;
    integer s_idx;
    integer c_idx;
    integer frame;
    integer stream_exp_temp [0:3][0:N_CH-1];
    integer stream_exp_hi   [0:3][0:N_CH-1];
    integer stream_exp_lo   [0:3][0:N_CH-1];
    integer stream_any_hi   [0:3];
    integer stream_any_lo   [0:3];
    integer rc0, rc1, rc2, rc3, rmv, rcj, rhi, rlo;

    initial begin
        err_cnt = 0;
        seed    = 32'h1759_0C0D;

        // -----------------------------------------------------------------
        // Test 1: Reset state verification across all outputs and channels
        // -----------------------------------------------------------------
        apply_reset;
        if (out_valid !== 1'b0 || any_hi_alm !== 1'b0 || any_lo_alm !== 1'b0 ||
            rd_temp !== 0 || rd_hi_alm !== 1'b0 || rd_lo_alm !== 1'b0) begin
            $display("FAIL [reset]: unexpected non-zero reset state");
            err_cnt = err_cnt + 1;
        end
        for (c_idx = 0; c_idx < N_CH; c_idx = c_idx + 1) begin
            @(negedge clk);
            rd_ch = c_idx[CH_W-1:0];
            @(posedge clk);
            #1;
            if (rd_temp !== 0 || rd_hi_alm !== 1'b0 || rd_lo_alm !== 1'b0) begin
                $display("FAIL [reset ch %0d]: temp=%0d hi=%b lo=%b",
                         c_idx, $signed(rd_temp), rd_hi_alm, rd_lo_alm);
                err_cnt = err_cnt + 1;
            end
        end

        // -----------------------------------------------------------------
        // Test 2: Multi-segment ITS-90 piecewise cubic curve (Type-K style)
        // -----------------------------------------------------------------
        write_coef(0, -100,  22,  -4,   2);
        write_coef(1,  -70,  25,  -2,   1);
        write_coef(2,  -35,  28,   0,  -1);
        write_coef(3,    0,  30,   2,  -2);
        write_coef(4,   32,  29,   3,  -3);
        write_coef(5,   64,  26,  -3,   4);
        write_coef(6,   96,  20,  -5,   5);
        write_coef(7,  120,  16,  -8,   6);

        write_ctrl(0, 140, -110);
        write_adc(0, (0 << 6) |  0);
        write_adc(1, (1 << 6) | 17);
        write_adc(2, (2 << 6) | 31);
        write_adc(3, (3 << 6) | 32);
        write_adc(4, (4 << 6) | 48);
        write_adc(5, (5 << 6) | 63);
        write_adc(6, (6 << 6) |  1);
        write_adc(7, (7 << 6) | 62);
        strobe_and_verify(20);

        // Verify exact knot values (dx=0) and upper segment edges (dx=63)
        for (c_idx = 0; c_idx < N_CH; c_idx = c_idx + 1) begin
            write_adc(c_idx, (c_idx << 6) | ((c_idx & 1) ? 63 : 0));
        end
        strobe_and_verify(21);

        // -----------------------------------------------------------------
        // Test 3: Positive and negative cold-junction compensation
        // -----------------------------------------------------------------
        write_ctrl(25, 160, -100);
        strobe_and_verify(30);

        write_ctrl(-40, 100, -130);
        strobe_and_verify(31);

        write_ctrl(127, 240, -10);
        strobe_and_verify(32);

        write_ctrl(-128, 10, -240);
        strobe_and_verify(33);

        // -----------------------------------------------------------------
        // Test 4: Output clamping at +255/-256 & internal s2/s1 saturation
        // -----------------------------------------------------------------
        // Seg 0: max positive overflow (+127 + 30 + 127 = +284 -> +255)
        // Seg 1: exact +255 boundary (+127 + 1 + 127 = +255)
        // Seg 2: exact +256 boundary (+127 + 2 + 127 = +256 -> +255)
        // Seg 3: positive s2 & s1 saturation (c3=31, c2=31, c1=31, dx=63)
        // Seg 4: min negative overflow (-128 + (-32) + (-128) = -288 -> -256)
        // Seg 5: exact -256 boundary (-128 + 0 + (-128) = -256)
        // Seg 6: exact -257 boundary (-128 + (-1) + (-128) = -257 -> -256)
        // Seg 7: negative s2 & s1 saturation (c3=-32, c2=-32, c1=-32, dx=63)
        write_coef(0,  127,  31,   0,   0);
        write_coef(1,  127,   2,   0,   0);
        write_coef(2,  127,   4,   0,   0);
        write_coef(3,  100,  31,  31,  31);
        write_coef(4, -128, -32,   0,   0);
        write_coef(5, -128,   0,   0,   0);
        write_coef(6, -128,  -2,   0,   0);
        write_coef(7, -100, -32, -32, -32);

        // Positive clamp cases with cj = +127
        write_ctrl(127, 254, -255);
        write_adc(0, (0 << 6) | 63); // +284 -> +255
        write_adc(1, (1 << 6) | 32); // +127 + 1 + 127 = +255
        write_adc(2, (2 << 6) | 32); // +127 + 2 + 127 = +256 -> +255
        write_adc(3, (3 << 6) | 63); // s2/s1 saturate +31 -> +100 + 30 + 127 = +257 -> +255
        write_adc(4, (4 << 6) | 63); // -128 - 32 + 127 = -33
        write_adc(5, (5 << 6) |  0); // -1
        write_adc(6, (6 << 6) | 32); // -2
        write_adc(7, (7 << 6) | 63); // s2/s1 saturate -32 -> -100 - 32 + 127 = -5
        strobe_and_verify(40);

        // Negative clamp cases with cj = -128
        write_ctrl(-128, 254, -255);
        write_adc(0, (0 << 6) | 63); // +127 + 30 - 128 = +29
        write_adc(1, (1 << 6) | 32); // 0
        write_adc(2, (2 << 6) | 32); // +1
        write_adc(3, (3 << 6) | 63); // +2
        write_adc(4, (4 << 6) | 63); // -128 - 32 - 128 = -288 -> -256
        write_adc(5, (5 << 6) |  0); // -128 + 0 - 128 = -256
        write_adc(6, (6 << 6) | 32); // -128 - 1 - 128 = -257 -> -256
        write_adc(7, (7 << 6) | 63); // s2/s1 saturate -32 -> -100 - 32 - 128 = -260 -> -256
        strobe_and_verify(41);

        // -----------------------------------------------------------------
        // Test 5: Exact signed alarm boundary checks (>, <, negatives, full-scale)
        // -----------------------------------------------------------------
        // Simple identity segments: dx=0 gives exact temp = c0 + cj
        write_coef(0, -51, 0, 0, 0);
        write_coef(1, -50, 0, 0, 0);
        write_coef(2, -49, 0, 0, 0);
        write_coef(3, -11, 0, 0, 0);
        write_coef(4, -10, 0, 0, 0);
        write_coef(5,  -9, 0, 0, 0);
        write_coef(6,  50, 0, 0, 0);
        write_coef(7,  51, 0, 0, 0);
        for (c_idx = 0; c_idx < N_CH; c_idx = c_idx + 1) begin
            write_adc(c_idx, (c_idx << 6));
        end

        // Negative thresholds: hi = -10, lo = -50
        // ch0=-51 (lo), ch1=-50 (ok), ch2=-49 (ok), ch3=-11 (ok), ch4=-10 (ok), ch5=-9 (hi), ch6=50 (hi), ch7=51 (hi)
        write_ctrl(0, -10, -50);
        strobe_and_verify(50);

        // Single hi alarm only (ch7=51 > 50, all >= -60)
        write_ctrl(0, 50, -60);
        strobe_and_verify(51);

        // Single lo alarm only (ch0=-51 < -50, all <= 60)
        write_ctrl(0, 60, -50);
        strobe_and_verify(52);

        // All channels in-band (any_hi_alm=0, any_lo_alm=0)
        write_ctrl(0, 51, -51);
        strobe_and_verify(53);

        // Full-scale limits (+255 / -256): never alarm even on clamped extremes
        write_coef(0,  127,  31, 0, 0);
        write_coef(1, -128, -32, 0, 0);
        write_adc(0, (0 << 6) | 63);
        write_adc(1, (1 << 6) | 63);
        write_ctrl(127, 255, -256);
        strobe_and_verify(54);
        write_ctrl(-128, 255, -256);
        strobe_and_verify(55);

        // -----------------------------------------------------------------
        // Test 6: Back-to-back streaming frames (1 frame per cycle)
        // -----------------------------------------------------------------
        write_coef(0, -60,  20,  -4,   3);
        write_coef(1, -20,  15,   5,  -4);
        write_coef(2,  10, -12,   6,   2);
        write_coef(3,  45,  24,  -7,  -5);
        write_coef(4,  80, -18,   8,   6);
        write_coef(5, 110,  10,  -2,  -1);
        write_coef(6, -95, -25,   4,  -3);
        write_coef(7,  25,  30,  -6,   7);
        write_ctrl(12, 90, -70);

        // Initialize frame 0 inputs
        for (c_idx = 0; c_idx < N_CH; c_idx = c_idx + 1) begin
            write_adc(c_idx, ((c_idx & 7) << 6) | ((c_idx * 7 + 5) & 63));
        end

        // Stream 4 consecutive frames on consecutive clock cycles while updating
        // one ADC channel concurrently with sample_strobe and reading out previous frame
        for (frame = 0; frame < 4; frame = frame + 1) begin
            compute_golden;
            stream_any_hi[frame] = exp_any_hi;
            stream_any_lo[frame] = exp_any_lo;
            for (c_idx = 0; c_idx < N_CH; c_idx = c_idx + 1) begin
                stream_exp_temp[frame][c_idx] = exp_temp[c_idx];
                stream_exp_hi[frame][c_idx]   = exp_hi[c_idx];
                stream_exp_lo[frame][c_idx]   = exp_lo[c_idx];
            end

            @(negedge clk);
            sample_strobe = 1'b1;
            // Simultaneously update channel `frame` for the NEXT frame
            adc_we = 1'b1;
            adc_ch = frame[CH_W-1:0];
            adc_mv = ((((frame + 3) & 7) << 6) | ((frame * 13 + 19) & 63));
            // Request registered readout of channel `frame-1` from previous frame
            if (frame > 0) begin
                rd_ch = frame[CH_W-1:0] - 3'd1;
            end else begin
                rd_ch = 3'd0;
            end
            @(posedge clk);
            #1;

            // Update shadow ADC for next frame after posedge
            m_adc[frame] = (((frame + 3) & 7) << 6) | ((frame * 13 + 19) & 63);

            // Check current frame's valid and aggregate alarm flags
            if (out_valid !== 1'b1) begin
                $display("FAIL [stream f%0d]: out_valid=%b expected 1", frame, out_valid);
                err_cnt = err_cnt + 1;
            end
            if (any_hi_alm !== stream_any_hi[frame][0]) begin
                $display("FAIL [stream f%0d]: any_hi_alm=%b expected %b",
                         frame, any_hi_alm, stream_any_hi[frame][0]);
                err_cnt = err_cnt + 1;
            end
            if (any_lo_alm !== stream_any_lo[frame][0]) begin
                $display("FAIL [stream f%0d]: any_lo_alm=%b expected %b",
                         frame, any_lo_alm, stream_any_lo[frame][0]);
                err_cnt = err_cnt + 1;
            end

            // Check registered readout captured from previous frame (frame-1)
            if (frame > 0) begin
                if ($signed(rd_temp) !== stream_exp_temp[frame-1][frame-1] ||
                    rd_hi_alm !== stream_exp_hi[frame-1][frame-1][0] ||
                    rd_lo_alm !== stream_exp_lo[frame-1][frame-1][0]) begin
                    $display("FAIL [stream rd f%0d ch%0d]: got (%0d,%b,%b) exp (%0d,%b,%b)",
                             frame - 1, frame - 1,
                             $signed(rd_temp), rd_hi_alm, rd_lo_alm,
                             stream_exp_temp[frame-1][frame-1],
                             stream_exp_hi[frame-1][frame-1][0],
                             stream_exp_lo[frame-1][frame-1][0]);
                    err_cnt = err_cnt + 1;
                end
            end
        end

        @(negedge clk);
        sample_strobe = 1'b0;
        adc_we        = 1'b0;
        // Verify all 8 channels of final streamed frame (frame 3)
        for (c_idx = 0; c_idx < N_CH; c_idx = c_idx + 1) begin
            @(negedge clk);
            rd_ch = c_idx[CH_W-1:0];
            @(posedge clk);
            #1;
            if ($signed(rd_temp) !== stream_exp_temp[3][c_idx] ||
                rd_hi_alm !== stream_exp_hi[3][c_idx][0] ||
                rd_lo_alm !== stream_exp_lo[3][c_idx][0]) begin
                $display("FAIL [stream final ch%0d]: got (%0d,%b,%b) exp (%0d,%b,%b)",
                         c_idx, $signed(rd_temp), rd_hi_alm, rd_lo_alm,
                         stream_exp_temp[3][c_idx],
                         stream_exp_hi[3][c_idx][0],
                         stream_exp_lo[3][c_idx][0]);
                err_cnt = err_cnt + 1;
            end
        end

        // -----------------------------------------------------------------
        // Test 7: 30 randomized trials against exact golden model
        // -----------------------------------------------------------------
        for (t_idx = 0; t_idx < 30; t_idx = t_idx + 1) begin
            for (s_idx = 0; s_idx < N_SEG; s_idx = s_idx + 1) begin
                rc0 = rand_range(-128, 127);
                rc1 = rand_range(-32, 31);
                rc2 = rand_range(-32, 31);
                rc3 = rand_range(-32, 31);
                write_coef(s_idx, rc0, rc1, rc2, rc3);
            end

            rcj = rand_range(-128, 127);
            rlo = rand_range(-256, 200);
            rhi = rand_range(rlo, 255);
            write_ctrl(rcj, rhi, rlo);

            for (c_idx = 0; c_idx < N_CH; c_idx = c_idx + 1) begin
                rmv = rand_range(0, 511);
                write_adc(c_idx, rmv);
            end

            strobe_and_verify(100 + t_idx);
        end

        if (err_cnt == 0) begin
            $display("PASS");
        end else begin
            $display("FAIL (%0d errors)", err_cnt);
        end
        $finish;
    end
endmodule
