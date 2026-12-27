module tb_audio_mix_matrix;
    localparam integer N_IN   = 32;
    localparam integer IN_W   = 5;
    localparam integer N_BUS  = 16;
    localparam integer BUS_W  = 4;
    localparam integer N_SEND = 16;
    localparam integer SEND_W = 4;
    localparam integer AUD_W  = 8;
    localparam integer GAIN_W = 6;
    localparam integer OUT_W  = 12;

    reg               clk;
    reg               rst;
    reg               in_we;
    reg  [IN_W-1:0]   in_ch_idx;
    reg  [AUD_W-1:0]  in_pcm;
    reg               sample_strobe;
    reg               cfg_we;
    reg  [BUS_W-1:0]  cfg_bus;
    reg  [SEND_W-1:0] cfg_send;
    reg  [IN_W-1:0]   cfg_src;
    reg  [GAIN_W-1:0] cfg_gain;
    reg               cfg_mute;
    reg               peak_clear;
    reg  [BUS_W-1:0]  rd_bus;

    wire [OUT_W-1:0]  rd_bus_out;
    wire [OUT_W-1:0]  rd_bus_peak;
    wire              rd_bus_clip;
    wire              any_clip;
    wire              out_valid;

    audio_mix_matrix #(
        .N_IN   (N_IN),
        .IN_W   (IN_W),
        .N_BUS  (N_BUS),
        .BUS_W  (BUS_W),
        .N_SEND (N_SEND),
        .SEND_W (SEND_W),
        .AUD_W  (AUD_W),
        .GAIN_W (GAIN_W),
        .OUT_W  (OUT_W)
    ) dut (
        .clk           (clk),
        .rst           (rst),
        .in_we         (in_we),
        .in_ch_idx     (in_ch_idx),
        .in_pcm        (in_pcm),
        .sample_strobe (sample_strobe),
        .cfg_we        (cfg_we),
        .cfg_bus       (cfg_bus),
        .cfg_send      (cfg_send),
        .cfg_src       (cfg_src),
        .cfg_gain      (cfg_gain),
        .cfg_mute      (cfg_mute),
        .peak_clear    (peak_clear),
        .rd_bus        (rd_bus),
        .rd_bus_out    (rd_bus_out),
        .rd_bus_peak   (rd_bus_peak),
        .rd_bus_clip   (rd_bus_clip),
        .any_clip      (any_clip),
        .out_valid     (out_valid)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Golden reference model state
    integer g_in_ch   [0:N_IN-1];
    integer g_src     [0:N_BUS-1][0:N_SEND-1];
    integer g_gain    [0:N_BUS-1][0:N_SEND-1];
    integer g_mute    [0:N_BUS-1][0:N_SEND-1];
    integer g_out     [0:N_BUS-1];
    integer g_peak    [0:N_BUS-1];
    integer g_clip    [0:N_BUS-1];
    integer g_any_clip;

    integer err_cnt;
    integer seed;
    integer bi, si, ii, fi;
    integer tmp_s, tmp_g, tmp_m, tmp_v;
    integer exp_out_stream [0:3][0:N_BUS-1];
    integer exp_clip_stream[0:3][0:N_BUS-1];
    integer exp_peak_stream[0:3][0:N_BUS-1];
    integer exp_any_stream [0:3];
    integer got_out, got_peak, got_clip;

    task reset_golden;
        integer b, s, i;
        begin
            for (i = 0; i < N_IN; i = i + 1)
                g_in_ch[i] = 0;
            for (b = 0; b < N_BUS; b = b + 1) begin
                for (s = 0; s < N_SEND; s = s + 1) begin
                    g_src[b][s]  = 0;
                    g_gain[b][s] = 0;
                    g_mute[b][s] = 1;
                end
                g_out[b]  = 0;
                g_peak[b] = 0;
                g_clip[b] = 0;
            end
            g_any_clip = 0;
        end
    endtask

    task eval_golden_frame;
        input integer do_peak_clear;
        integer b, s, sum, sat, clp, absv;
        begin
            g_any_clip = 0;
            for (b = 0; b < N_BUS; b = b + 1) begin
                sum = 0;
                for (s = 0; s < N_SEND; s = s + 1) begin
                    if (g_mute[b][s] == 0)
                        sum = sum + (g_in_ch[g_src[b][s]] * g_gain[b][s]);
                end
                if (sum > 2047) begin
                    sat = 2047;
                    clp = 1;
                end else if (sum < -2048) begin
                    sat = -2048;
                    clp = 1;
                end else begin
                    sat = sum;
                    clp = 0;
                end
                absv = (sat < 0) ? -sat : sat;
                g_out[b]  = sat;
                g_clip[b] = clp;
                if (clp)
                    g_any_clip = 1;
                if (do_peak_clear)
                    g_peak[b] = absv;
                else if (absv > g_peak[b])
                    g_peak[b] = absv;
            end
        end
    endtask

    task apply_reset;
        begin
            rst           = 1'b1;
            in_we         = 1'b0;
            in_ch_idx     = {IN_W{1'b0}};
            in_pcm        = {AUD_W{1'b0}};
            sample_strobe = 1'b0;
            cfg_we        = 1'b0;
            cfg_bus       = {BUS_W{1'b0}};
            cfg_send      = {SEND_W{1'b0}};
            cfg_src       = {IN_W{1'b0}};
            cfg_gain      = {GAIN_W{1'b0}};
            cfg_mute      = 1'b1;
            peak_clear    = 1'b0;
            rd_bus        = {BUS_W{1'b0}};
            reset_golden;
            repeat (3) @(posedge clk);
            @(negedge clk);
            rst = 1'b0;
        end
    endtask

    task write_in;
        input integer ch;
        input integer val; // signed -128..127
        begin
            @(negedge clk);
            in_we     = 1'b1;
            in_ch_idx = ch[IN_W-1:0];
            in_pcm    = val[AUD_W-1:0];
            @(posedge clk);
            @(negedge clk);
            in_we     = 1'b0;
            g_in_ch[ch] = val;
        end
    endtask

    task write_cfg;
        input integer bus;
        input integer send;
        input integer src;
        input integer gain; // signed -32..31
        input integer mute;
        begin
            @(negedge clk);
            cfg_we   = 1'b1;
            cfg_bus  = bus[BUS_W-1:0];
            cfg_send = send[SEND_W-1:0];
            cfg_src  = src[IN_W-1:0];
            cfg_gain = gain[GAIN_W-1:0];
            cfg_mute = mute[0];
            @(posedge clk);
            @(negedge clk);
            cfg_we   = 1'b0;
            g_src[bus][send]  = src;
            g_gain[bus][send] = gain;
            g_mute[bus][send] = mute;
        end
    endtask

    task mute_all_sends;
        integer b, s;
        begin
            for (b = 0; b < N_BUS; b = b + 1)
                for (s = 0; s < N_SEND; s = s + 1)
                    write_cfg(b, s, 0, 0, 1);
        end
    endtask

    task pulse_peak_clear_standalone;
        integer b;
        begin
            @(negedge clk);
            peak_clear = 1'b1;
            @(posedge clk);
            @(negedge clk);
            peak_clear = 1'b0;
            for (b = 0; b < N_BUS; b = b + 1)
                g_peak[b] = 0;
        end
    endtask

    task run_single_frame;
        input integer clr_on_s3;
        begin
            // Cycle 0: assert sample_strobe -> latched into S1 at posedge 1
            @(negedge clk);
            sample_strobe = 1'b1;
            @(posedge clk);
            // Cycle 1: S1->S2 at posedge 2
            @(negedge clk);
            sample_strobe = 1'b0;
            @(posedge clk);
            // Cycle 2: S2->S3 at posedge 3 (valid_s2 is high during cycle 2)
            @(negedge clk);
            peak_clear = clr_on_s3[0];
            @(posedge clk);
            #1;
            if (out_valid !== 1'b1) begin
                $display("FAIL: expected out_valid=1 after 3-stage pipeline, got %b", out_valid);
                err_cnt = err_cnt + 1;
            end
            @(negedge clk);
            peak_clear = 1'b0;
            eval_golden_frame(clr_on_s3);
        end
    endtask

    task verify_all_buses;
        input [8*32-1:0] tag;
        integer b;
        integer s_out;
        begin
            if (any_clip !== g_any_clip[0]) begin
                $display("FAIL [%0s]: any_clip got %b exp %b", tag, any_clip, g_any_clip[0]);
                err_cnt = err_cnt + 1;
            end
            for (b = 0; b < N_BUS; b = b + 1) begin
                @(negedge clk);
                rd_bus = b[BUS_W-1:0];
                @(posedge clk);
                #1;
                s_out = $signed(rd_bus_out);
                if (s_out !== g_out[b] || rd_bus_peak !== g_peak[b][OUT_W-1:0] || rd_bus_clip !== g_clip[b][0]) begin
                    $display("FAIL [%0s] bus %0d: out=%0d(exp %0d) peak=%0d(exp %0d) clip=%b(exp %b)",
                             tag, b, s_out, g_out[b], rd_bus_peak, g_peak[b], rd_bus_clip, g_clip[b][0]);
                    err_cnt = err_cnt + 1;
                end
            end
        end
    endtask

    initial begin
        err_cnt = 0;
        seed    = 32'h1001_CAFE;

        // -----------------------------------------------------------------
        // Test 1: Reset state and muted default behavior
        // -----------------------------------------------------------------
        apply_reset;
        #1;
        if (out_valid !== 1'b0 || any_clip !== 1'b0 || rd_bus_out !== 0 ||
            rd_bus_peak !== 0 || rd_bus_clip !== 1'b0) begin
            $display("FAIL [reset]: non-zero state after reset");
            err_cnt = err_cnt + 1;
        end
        // Load non-zero audio inputs; all sends are muted after reset -> all buses 0
        for (ii = 0; ii < N_IN; ii = ii + 1)
            write_in(ii, (ii * 7) - 100);
        run_single_frame(0);
        verify_all_buses("reset_muted");

        // -----------------------------------------------------------------
        // Test 2: Unicast routing + fader scaling (pos, unity, neg, zero)
        // -----------------------------------------------------------------
        for (ii = 0; ii < N_IN; ii = ii + 1)
            write_in(ii, (ii < 16) ? (ii * 5 - 35) : (ii * 3 - 60));
        for (bi = 0; bi < N_BUS; bi = bi + 1) begin
            // Bus bi uses send (bi) routed from input (bi + 16) with varied signed gains
            tmp_g = (bi * 4) - 32; // -32, -28, ..., +28
            write_cfg(bi, bi, bi + 16, tmp_g, 0);
        end
        run_single_frame(0);
        verify_all_buses("unicast_fader");

        // -----------------------------------------------------------------
        // Test 3: 1-to-16 Multicast broadcast + multi-send summing on one bus
        // -----------------------------------------------------------------
        mute_all_sends;
        pulse_peak_clear_standalone;
        verify_all_buses("peak_clear_standalone");

        // Broadcast input channel 7 (value = -25) to send 0 of all 16 buses
        write_in(7, -25);
        write_in(19, 40);
        for (bi = 0; bi < N_BUS; bi = bi + 1) begin
            write_cfg(bi, 0, 7, bi - 8, 0);  // gains -8..+7
            write_cfg(bi, 5, 19, 3, 0);      // +120 offset on every bus
        end
        run_single_frame(0);
        verify_all_buses("multicast_sum");

        // -----------------------------------------------------------------
        // Test 4: Mute gating toggle (mute send 0 on even buses, verify change)
        // -----------------------------------------------------------------
        for (bi = 0; bi < N_BUS; bi = bi + 2) begin
            write_cfg(bi, 0, 7, bi - 8, 1); // muted
        end
        run_single_frame(0);
        verify_all_buses("mute_even");
        for (bi = 0; bi < N_BUS; bi = bi + 2) begin
            write_cfg(bi, 0, 7, bi - 8, 0); // unmuted
        end
        run_single_frame(0);
        verify_all_buses("unmute_even");

        // -----------------------------------------------------------------
        // Test 5: Exact clip saturation boundaries & negative peak (-2048)
        // -----------------------------------------------------------------
        mute_all_sends;
        pulse_peak_clear_standalone;

        write_in(0, 127);
        write_in(1, 1);
        write_in(2, -128);
        write_in(3, -1);
        write_in(4, 100);
        write_in(5, -100);

        // Bus 0: exact +2047 (127*16 + 1*15 = 2032 + 15 = 2047) -> NO clip
        write_cfg(0, 0, 0, 16, 0);
        write_cfg(0, 1, 1, 15, 0);
        // Bus 1: exact +2048 (127*16 + 1*16 = 2048) -> POS CLIP to +2047
        write_cfg(1, 0, 0, 16, 0);
        write_cfg(1, 1, 1, 16, 0);
        // Bus 2: exact -2048 (-128*16 = -2048) -> NO clip, peak = 2048!
        write_cfg(2, 0, 2, 16, 0);
        // Bus 3: exact -2049 (-128*16 + (-1)*1 = -2049) -> NEG CLIP to -2048, peak = 2048!
        write_cfg(3, 0, 2, 16, 0);
        write_cfg(3, 1, 3, 1, 0);
        // Bus 4: huge positive overflow (16 sends of 127 * 31 = +62992) -> +2047 clip
        for (si = 0; si < N_SEND; si = si + 1)
            write_cfg(4, si, 0, 31, 0);
        // Bus 5: huge negative overflow (16 sends of -128 * 31 = -63488) -> -2048 clip
        for (si = 0; si < N_SEND; si = si + 1)
            write_cfg(5, si, 2, 31, 0);
        // Bus 6: phase-inverted max negative (-128 * -32 = +4096) -> +2047 clip
        write_cfg(6, 0, 2, -32, 0);
        // Bus 7: moderate non-clipping (-100 * 5 = -500) -> peak = 500
        write_cfg(7, 0, 5, 5, 0);

        run_single_frame(0);
        verify_all_buses("clip_boundaries");

        // -----------------------------------------------------------------
        // Test 6: Peak hold across smaller frame + simultaneous peak_clear
        // -----------------------------------------------------------------
        // Lower inputs so bus 7 outputs -100 (peak must stay 500)
        write_in(5, -20);
        run_single_frame(0);
        verify_all_buses("peak_hold");

        // Now run a frame with simultaneous peak_clear on stage 3 completion:
        // bus 7 peak must reset to 100 (the new frame's abs value), not 0 or 500!
        run_single_frame(1);
        verify_all_buses("peak_clear_simul");

        // -----------------------------------------------------------------
        // Test 7: Streaming back-to-back frames (4 consecutive strobes)
        //         plus immediate cfg change after strobe 0 (atomicity check)
        // -----------------------------------------------------------------
        mute_all_sends;
        pulse_peak_clear_standalone;
        write_in(10, 10);
        write_in(11, -30);
        write_in(12, 50);
        write_in(13, -70);

        // Configure buses 0..15 with send 0 reading ch 10, gain 10 (+100)
        for (bi = 0; bi < N_BUS; bi = bi + 1)
            write_cfg(bi, 0, 10, 10, 0);

        // Pre-compute expected outputs for 4 back-to-back frames:
        // Frame 0: ch10=10, gain=10 -> +100
        eval_golden_frame(0);
        exp_any_stream[0] = g_any_clip;
        for (bi = 0; bi < N_BUS; bi = bi + 1) begin
            exp_out_stream[0][bi]  = g_out[bi];
            exp_clip_stream[0][bi] = g_clip[bi];
            exp_peak_stream[0][bi] = g_peak[bi];
        end

        // Launch 4 back-to-back strobes, changing bus 0 gain & ch10 between strobes
        // Cycle 0: strobe Frame 0 (ch10=10, bus0 gain=10)
        @(negedge clk);
        sample_strobe = 1'b1;
        rd_bus        = 4'd0;
        @(posedge clk);

        // Cycle 1: strobe Frame 1; simultaneously update ch10=20 and bus0 gain=-15
        // Note: Frame 1 samples the OLD regs (ch10=10, gain=10) at posedge 2,
        // and the new writes take effect for Frame 2!
        @(negedge clk);
        sample_strobe = 1'b1;
        in_we         = 1'b1;
        in_ch_idx     = 5'd10;
        in_pcm        = 8'sd20;
        cfg_we        = 1'b1;
        cfg_bus       = 4'd0;
        cfg_send      = 4'd0;
        cfg_src       = 5'd10;
        cfg_gain      = -6'sd15;
        cfg_mute      = 1'b0;
        @(posedge clk);
        // Frame 1 golden (still old ch10=10, gain=10)
        eval_golden_frame(0);
        exp_any_stream[1] = g_any_clip;
        for (bi = 0; bi < N_BUS; bi = bi + 1) begin
            exp_out_stream[1][bi]  = g_out[bi];
            exp_clip_stream[1][bi] = g_clip[bi];
            exp_peak_stream[1][bi] = g_peak[bi];
        end
        // Update golden state with writes that just latched at posedge 2
        g_in_ch[10]   = 20;
        g_gain[0][0]  = -15;

        // Cycle 2: strobe Frame 2 (sees ch10=20, bus0 gain=-15 -> bus0 = -300, others = +200)
        // Simultaneously write ch10 = -128 for Frame 3
        @(negedge clk);
        sample_strobe = 1'b1;
        cfg_we        = 1'b0;
        in_we         = 1'b1;
        in_ch_idx     = 5'd10;
        in_pcm        = -8'sd128;
        @(posedge clk);
        // Frame 0 completes at this posedge (3 cycles after cycle 0 strobe)!
        #1;
        if (out_valid !== 1'b1 || any_clip !== exp_any_stream[0][0]) begin
            $display("FAIL [stream f0]: out_valid=%b any_clip=%b(exp %b)",
                     out_valid, any_clip, exp_any_stream[0][0]);
            err_cnt = err_cnt + 1;
        end
        eval_golden_frame(0);
        exp_any_stream[2] = g_any_clip;
        for (bi = 0; bi < N_BUS; bi = bi + 1) begin
            exp_out_stream[2][bi]  = g_out[bi];
            exp_clip_stream[2][bi] = g_clip[bi];
            exp_peak_stream[2][bi] = g_peak[bi];
        end
        g_in_ch[10] = -128;

        // Cycle 3: strobe Frame 3 (sees ch10=-128, bus0 gain=-15 -> +1920, others = -1280)
        // At posedge 4: Frame 1 completes AND rd_bus=0 captures Frame 0's result!
        @(negedge clk);
        sample_strobe = 1'b1;
        in_we         = 1'b0;
        rd_bus        = 4'd0;
        @(posedge clk);
        #1;
        got_out  = $signed(rd_bus_out);
        got_peak = rd_bus_peak;
        got_clip = rd_bus_clip;
        if (out_valid !== 1'b1 || got_out !== exp_out_stream[0][0] ||
            got_peak !== exp_peak_stream[0][0] || got_clip !== exp_clip_stream[0][0]) begin
            $display("FAIL [stream rd f0]: valid=%b out=%0d(exp %0d) peak=%0d(exp %0d) clip=%b(exp %b)",
                     out_valid, got_out, exp_out_stream[0][0], got_peak, exp_peak_stream[0][0],
                     got_clip, exp_clip_stream[0][0]);
            err_cnt = err_cnt + 1;
        end
        eval_golden_frame(0);
        exp_any_stream[3] = g_any_clip;
        for (bi = 0; bi < N_BUS; bi = bi + 1) begin
            exp_out_stream[3][bi]  = g_out[bi];
            exp_clip_stream[3][bi] = g_clip[bi];
            exp_peak_stream[3][bi] = g_peak[bi];
        end

        // Cycle 4: deassert strobe. At posedge 5: Frame 2 completes, rd_bus=0 captures Frame 1!
        @(negedge clk);
        sample_strobe = 1'b0;
        rd_bus        = 4'd0;
        @(posedge clk);
        #1;
        got_out  = $signed(rd_bus_out);
        got_peak = rd_bus_peak;
        got_clip = rd_bus_clip;
        if (out_valid !== 1'b1 || got_out !== exp_out_stream[1][0] ||
            got_peak !== exp_peak_stream[1][0] || got_clip !== exp_clip_stream[1][0]) begin
            $display("FAIL [stream rd f1]: valid=%b out=%0d(exp %0d) peak=%0d(exp %0d) clip=%b(exp %b)",
                     out_valid, got_out, exp_out_stream[1][0], got_peak, exp_peak_stream[1][0],
                     got_clip, exp_clip_stream[1][0]);
            err_cnt = err_cnt + 1;
        end

        // Cycle 5: At posedge 6: Frame 3 completes, rd_bus=0 captures Frame 2!
        @(negedge clk);
        rd_bus = 4'd0;
        @(posedge clk);
        #1;
        got_out  = $signed(rd_bus_out);
        got_peak = rd_bus_peak;
        got_clip = rd_bus_clip;
        if (out_valid !== 1'b1 || got_out !== exp_out_stream[2][0] ||
            got_peak !== exp_peak_stream[2][0] || got_clip !== exp_clip_stream[2][0]) begin
            $display("FAIL [stream rd f2]: valid=%b out=%0d(exp %0d) peak=%0d(exp %0d) clip=%b(exp %b)",
                     out_valid, got_out, exp_out_stream[2][0], got_peak, exp_peak_stream[2][0],
                     got_clip, exp_clip_stream[2][0]);
            err_cnt = err_cnt + 1;
        end

        // Cycle 6: At posedge 7: out_valid drops to 0, rd_bus=0 captures Frame 3!
        @(negedge clk);
        rd_bus = 4'd0;
        @(posedge clk);
        #1;
        got_out  = $signed(rd_bus_out);
        got_peak = rd_bus_peak;
        got_clip = rd_bus_clip;
        if (out_valid !== 1'b0 || got_out !== exp_out_stream[3][0] ||
            got_peak !== exp_peak_stream[3][0] || got_clip !== exp_clip_stream[3][0]) begin
            $display("FAIL [stream rd f3]: valid=%b out=%0d(exp %0d) peak=%0d(exp %0d) clip=%b(exp %b)",
                     out_valid, got_out, exp_out_stream[3][0], got_peak, exp_peak_stream[3][0],
                     got_clip, exp_clip_stream[3][0]);
            err_cnt = err_cnt + 1;
        end
        // Also verify all 16 buses after Frame 3
        verify_all_buses("stream_final");

        // -----------------------------------------------------------------
        // Test 8: 25 random test frames against exact golden model
        // -----------------------------------------------------------------
        for (fi = 0; fi < 25; fi = fi + 1) begin
            // Randomize crosspoint routing/fader/mute for all 16x16 sends on
            // first random frame, and random subset updates on subsequent frames
            if (fi == 0) begin
                for (bi = 0; bi < N_BUS; bi = bi + 1) begin
                    for (si = 0; si < N_SEND; si = si + 1) begin
                        tmp_s = {$random(seed)} % N_IN;
                        tmp_g = ({$random(seed)} % 64) - 32;
                        // ~35% active sends so both linear and clipping mixes occur
                        tmp_m = (({$random(seed)} % 10) < 6) ? 1 : 0;
                        write_cfg(bi, si, tmp_s, tmp_g, tmp_m);
                    end
                end
            end else begin
                // Update 48 random crosspoints per frame
                for (si = 0; si < 48; si = si + 1) begin
                    bi    = {$random(seed)} % N_BUS;
                    tmp_v = {$random(seed)} % N_SEND;
                    tmp_s = {$random(seed)} % N_IN;
                    tmp_g = ({$random(seed)} % 64) - 32;
                    tmp_m = (({$random(seed)} % 10) < 6) ? 1 : 0;
                    write_cfg(bi, tmp_v, tmp_s, tmp_g, tmp_m);
                end
            end

            // Randomize all 32 signed 8-bit PCM input channels
            for (ii = 0; ii < N_IN; ii = ii + 1) begin
                tmp_v = ({$random(seed)} % 256) - 128;
                write_in(ii, tmp_v);
            end

            // Periodically exercise standalone or simultaneous peak_clear
            if (fi == 7 || fi == 18) begin
                pulse_peak_clear_standalone;
            end
            if (fi == 12 || fi == 22) begin
                run_single_frame(1);
            end else begin
                run_single_frame(0);
            end

            verify_all_buses("random_frame");
        end

        if (err_cnt == 0) begin
            $display("PASS: audio_mix_matrix verified (all directed + streaming + 25 random frames)");
        end else begin
            $display("FAIL: audio_mix_matrix had %0d errors", err_cnt);
        end
        $finish;
    end
endmodule
