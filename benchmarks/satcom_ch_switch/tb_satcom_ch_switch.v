module tb_satcom_ch_switch;
    localparam integer N_UP   = 32;
    localparam integer UP_W   = 5;
    localparam integer N_BEAM = 16;
    localparam integer BEAM_W = 4;
    localparam integer N_SUB  = 8;
    localparam integer SUB_W  = 3;
    localparam integer W      = 6;
    localparam integer OUT_W  = 10;
    localparam integer PEAK_W = OUT_W + 1;

    reg               clk;
    reg               rst;
    reg               up_we;
    reg  [UP_W-1:0]   up_idx;
    reg  [W-1:0]      up_i_in;
    reg  [W-1:0]      up_q_in;
    reg               frame_strobe;
    reg               cfg_we;
    reg  [BEAM_W-1:0] cfg_beam;
    reg  [SUB_W-1:0]  cfg_sub;
    reg  [UP_W-1:0]   cfg_src;
    reg  [W-1:0]      cfg_gi;
    reg  [W-1:0]      cfg_gq;
    reg               cfg_en;
    reg               peak_clear;
    reg  [BEAM_W-1:0] rd_beam;

    wire [OUT_W-1:0]  rd_beam_i;
    wire [OUT_W-1:0]  rd_beam_q;
    wire [PEAK_W-1:0] rd_beam_peak;
    wire              rd_beam_clip;
    wire              any_clip;
    wire              out_valid;

    satcom_ch_switch #(
        .N_UP   (N_UP),
        .UP_W   (UP_W),
        .N_BEAM (N_BEAM),
        .BEAM_W (BEAM_W),
        .N_SUB  (N_SUB),
        .SUB_W  (SUB_W),
        .W      (W),
        .OUT_W  (OUT_W)
    ) dut (
        .clk          (clk),
        .rst          (rst),
        .up_we        (up_we),
        .up_idx       (up_idx),
        .up_i_in      (up_i_in),
        .up_q_in      (up_q_in),
        .frame_strobe (frame_strobe),
        .cfg_we       (cfg_we),
        .cfg_beam     (cfg_beam),
        .cfg_sub      (cfg_sub),
        .cfg_src      (cfg_src),
        .cfg_gi       (cfg_gi),
        .cfg_gq       (cfg_gq),
        .cfg_en       (cfg_en),
        .peak_clear   (peak_clear),
        .rd_beam      (rd_beam),
        .rd_beam_i    (rd_beam_i),
        .rd_beam_q    (rd_beam_q),
        .rd_beam_peak (rd_beam_peak),
        .rd_beam_clip (rd_beam_clip),
        .any_clip     (any_clip),
        .out_valid    (out_valid)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Golden reference model state
    integer g_up_i    [0:N_UP-1];
    integer g_up_q    [0:N_UP-1];
    integer g_src     [0:N_BEAM-1][0:N_SUB-1];
    integer g_gi      [0:N_BEAM-1][0:N_SUB-1];
    integer g_gq      [0:N_BEAM-1][0:N_SUB-1];
    integer g_en      [0:N_BEAM-1][0:N_SUB-1];
    integer g_beam_i  [0:N_BEAM-1];
    integer g_beam_q  [0:N_BEAM-1];
    integer g_peak    [0:N_BEAM-1];
    integer g_clip    [0:N_BEAM-1];
    integer g_any_clip;

    integer err_cnt;
    integer seed;
    integer bi, si, ui, fi;
    integer tmp_s, tmp_gi, tmp_gq, tmp_en, tmp_i, tmp_q, tmp_sub;
    integer exp_i_stream    [0:3][0:N_BEAM-1];
    integer exp_q_stream    [0:3][0:N_BEAM-1];
    integer exp_clip_stream [0:3][0:N_BEAM-1];
    integer exp_peak_stream [0:3][0:N_BEAM-1];
    integer exp_any_stream  [0:3];
    integer got_i, got_q, got_peak, got_clip;

    task reset_golden;
        integer b, s, u;
        begin
            for (u = 0; u < N_UP; u = u + 1) begin
                g_up_i[u] = 0;
                g_up_q[u] = 0;
            end
            for (b = 0; b < N_BEAM; b = b + 1) begin
                for (s = 0; s < N_SUB; s = s + 1) begin
                    g_src[b][s] = 0;
                    g_gi[b][s]  = 0;
                    g_gq[b][s]  = 0;
                    g_en[b][s]  = 0;
                end
                g_beam_i[b] = 0;
                g_beam_q[b] = 0;
                g_peak[b]   = 0;
                g_clip[b]   = 0;
            end
            g_any_clip = 0;
        end
    endtask

    task eval_golden_frame;
        input integer do_peak_clear;
        integer b, s, sum_i, sum_q, sat_i, sat_q, clp, absi, absq, env;
        begin
            g_any_clip = 0;
            for (b = 0; b < N_BEAM; b = b + 1) begin
                sum_i = 0;
                sum_q = 0;
                for (s = 0; s < N_SUB; s = s + 1) begin
                    if (g_en[b][s] == 1) begin
                        sum_i = sum_i + (g_up_i[g_src[b][s]] * g_gi[b][s]);
                        sum_q = sum_q + (g_up_q[g_src[b][s]] * g_gq[b][s]);
                    end
                end
                clp = 0;
                if (sum_i > 511) begin
                    sat_i = 511;
                    clp   = 1;
                end else if (sum_i < -512) begin
                    sat_i = -512;
                    clp   = 1;
                end else begin
                    sat_i = sum_i;
                end
                if (sum_q > 511) begin
                    sat_q = 511;
                    clp   = 1;
                end else if (sum_q < -512) begin
                    sat_q = -512;
                    clp   = 1;
                end else begin
                    sat_q = sum_q;
                end
                absi = (sat_i < 0) ? -sat_i : sat_i;
                absq = (sat_q < 0) ? -sat_q : sat_q;
                env  = absi + absq;
                g_beam_i[b] = sat_i;
                g_beam_q[b] = sat_q;
                g_clip[b]   = clp;
                if (clp)
                    g_any_clip = 1;
                if (do_peak_clear)
                    g_peak[b] = env;
                else if (env > g_peak[b])
                    g_peak[b] = env;
            end
        end
    endtask

    task apply_reset;
        begin
            rst          = 1'b1;
            up_we        = 1'b0;
            up_idx       = {UP_W{1'b0}};
            up_i_in      = {W{1'b0}};
            up_q_in      = {W{1'b0}};
            frame_strobe = 1'b0;
            cfg_we       = 1'b0;
            cfg_beam     = {BEAM_W{1'b0}};
            cfg_sub      = {SUB_W{1'b0}};
            cfg_src      = {UP_W{1'b0}};
            cfg_gi       = {W{1'b0}};
            cfg_gq       = {W{1'b0}};
            cfg_en       = 1'b0;
            peak_clear   = 1'b0;
            rd_beam      = {BEAM_W{1'b0}};
            reset_golden;
            repeat (3) @(posedge clk);
            @(negedge clk);
            rst = 1'b0;
        end
    endtask

    task write_up;
        input integer idx;
        input integer val_i; // signed -32..31
        input integer val_q; // signed -32..31
        begin
            @(negedge clk);
            up_we   = 1'b1;
            up_idx  = idx[UP_W-1:0];
            up_i_in = val_i[W-1:0];
            up_q_in = val_q[W-1:0];
            @(posedge clk);
            @(negedge clk);
            up_we = 1'b0;
            g_up_i[idx] = val_i;
            g_up_q[idx] = val_q;
        end
    endtask

    task write_cfg;
        input integer beam;
        input integer sub;
        input integer src;
        input integer gi; // signed -32..31
        input integer gq; // signed -32..31
        input integer en;
        begin
            @(negedge clk);
            cfg_we   = 1'b1;
            cfg_beam = beam[BEAM_W-1:0];
            cfg_sub  = sub[SUB_W-1:0];
            cfg_src  = src[UP_W-1:0];
            cfg_gi   = gi[W-1:0];
            cfg_gq   = gq[W-1:0];
            cfg_en   = en[0];
            @(posedge clk);
            @(negedge clk);
            cfg_we = 1'b0;
            g_src[beam][sub] = src;
            g_gi[beam][sub]  = gi;
            g_gq[beam][sub]  = gq;
            g_en[beam][sub]  = en;
        end
    endtask

    task disable_all_xpts;
        integer b, s;
        begin
            for (b = 0; b < N_BEAM; b = b + 1)
                for (s = 0; s < N_SUB; s = s + 1)
                    write_cfg(b, s, 0, 0, 0, 0);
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
            for (b = 0; b < N_BEAM; b = b + 1)
                g_peak[b] = 0;
        end
    endtask

    task run_single_frame;
        input integer clr_on_s3;
        begin
            // Cycle 0: assert frame_strobe -> latched into S1 at posedge 1
            @(negedge clk);
            frame_strobe = 1'b1;
            @(posedge clk);
            // Cycle 1: S1->S2 at posedge 2
            @(negedge clk);
            frame_strobe = 1'b0;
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

    task verify_all_beams;
        input [8*32-1:0] tag;
        integer b;
        integer si_out, sq_out;
        begin
            if (any_clip !== g_any_clip[0]) begin
                $display("FAIL [%0s]: any_clip got %b exp %b", tag, any_clip, g_any_clip[0]);
                err_cnt = err_cnt + 1;
            end
            for (b = 0; b < N_BEAM; b = b + 1) begin
                @(negedge clk);
                rd_beam = b[BEAM_W-1:0];
                @(posedge clk);
                #1;
                si_out = $signed(rd_beam_i);
                sq_out = $signed(rd_beam_q);
                if (si_out !== g_beam_i[b] || sq_out !== g_beam_q[b] ||
                    rd_beam_peak !== g_peak[b][PEAK_W-1:0] || rd_beam_clip !== g_clip[b][0]) begin
                    $display("FAIL [%0s] beam %0d: I=%0d(exp %0d) Q=%0d(exp %0d) peak=%0d(exp %0d) clip=%b(exp %b)",
                             tag, b, si_out, g_beam_i[b], sq_out, g_beam_q[b],
                             rd_beam_peak, g_peak[b], rd_beam_clip, g_clip[b][0]);
                    err_cnt = err_cnt + 1;
                end
            end
        end
    endtask

    initial begin
        err_cnt = 0;
        seed    = 32'h5A7C_0123;

        // -----------------------------------------------------------------
        // Test 1: Reset state and disabled crosspoint default behavior
        // -----------------------------------------------------------------
        apply_reset;
        #1;
        if (out_valid !== 1'b0 || any_clip !== 1'b0 || rd_beam_i !== 0 ||
            rd_beam_q !== 0 || rd_beam_peak !== 0 || rd_beam_clip !== 1'b0) begin
            $display("FAIL [reset]: non-zero state after reset");
            err_cnt = err_cnt + 1;
        end
        // Load non-zero complex I/Q uplinks; all crosspoints disabled -> all beams 0
        for (ui = 0; ui < N_UP; ui = ui + 1)
            write_up(ui, ((ui * 3) % 63) - 31, 31 - ((ui * 5) % 63));
        run_single_frame(0);
        verify_all_beams("reset_disabled");

        // -----------------------------------------------------------------
        // Test 2: Unicast switching + I/Q equalizer scaling & sign inversion
        // -----------------------------------------------------------------
        for (ui = 0; ui < N_UP; ui = ui + 1)
            write_up(ui, (ui - 16) * 2, 15 - ui);
        // Set exact extreme uplinks on channels 16..31
        write_up(16, -32,  31);
        write_up(17,  31, -32);
        write_up(18,  -1,  -1);
        write_up(19,   0,  16);
        for (bi = 0; bi < N_BEAM; bi = bi + 1) begin
            tmp_gi = (bi * 4) - 32;  // -32, -28, ..., +28
            tmp_gq = 28 - (bi * 4);  // +28, +24, ..., -32
            write_cfg(bi, bi % N_SUB, bi + 16, tmp_gi, tmp_gq, 1);
        end
        run_single_frame(0);
        verify_all_beams("unicast_iq_eq");

        // -----------------------------------------------------------------
        // Test 3: Multicast broadcast (1-to-16) + multi-subchannel combining
        // -----------------------------------------------------------------
        disable_all_xpts;
        pulse_peak_clear_standalone;
        verify_all_beams("peak_clear_standalone");

        write_up(9,  -20,  15);
        write_up(27,  12, -18);
        write_up(3,    7,  -9);
        for (bi = 0; bi < N_BEAM; bi = bi + 1) begin
            write_cfg(bi, 0, 9,  bi - 8, 7 - bi, 1); // broadcast uplink 9 to all 16 beams
            write_cfg(bi, 4, 27, 4,      -5,     1); // second sub-channel combiner term
            if (bi % 2 == 1)
                write_cfg(bi, 7, 3, -6, 8, 1);       // third sub-channel on odd beams
        end
        run_single_frame(0);
        verify_all_beams("multicast_combine");

        // -----------------------------------------------------------------
        // Test 4: Enable gating toggle (disable sub 0 on even beams, then re-enable)
        // -----------------------------------------------------------------
        for (bi = 0; bi < N_BEAM; bi = bi + 2)
            write_cfg(bi, 0, 9, bi - 8, 7 - bi, 0);
        run_single_frame(0);
        verify_all_beams("en_gate_disable");

        for (bi = 0; bi < N_BEAM; bi = bi + 2)
            write_cfg(bi, 0, 9, bi - 8, 7 - bi, 1);
        run_single_frame(0);
        verify_all_beams("en_gate_reenable");

        // -----------------------------------------------------------------
        // Test 5: Exact saturation/clip boundaries & max peak (1024)
        // -----------------------------------------------------------------
        disable_all_xpts;
        pulse_peak_clear_standalone;

        write_up(0,  31,  31);
        write_up(1,  15,  16);
        write_up(2, -32, -32);
        write_up(3,  -1,  -1);
        write_up(4,  10, -10);
        write_up(5,  20, -15);
        write_up(6,  16,  15);

        // Beam 0: I = +511 (31*16 + 15*1), Q = -512 (-32*16) -> NO clip, peak = 1023
        write_cfg(0, 0, 0,  16,   0, 1);
        write_cfg(0, 1, 1,   1,   0, 1);
        write_cfg(0, 2, 2,   0,  16, 1);

        // Beam 1: I = +512 (31*16 + 16*1), Q = 0 -> POS I-only clip (+511, 0), peak = 511
        write_cfg(1, 0, 0,  16,   0, 1);
        write_cfg(1, 1, 6,   1,   0, 1);

        // Beam 2: I = 0, Q = +512 (31*16 + 16*1) -> POS Q-only clip (0, +511), peak = 511
        write_cfg(2, 0, 0,   0,  16, 1);
        write_cfg(2, 1, 1,   0,   1, 1);

        // Beam 3: I = -512, Q = -512 -> NO clip, peak = 512 + 512 = 1024!
        write_cfg(3, 0, 2,  16,  16, 1);

        // Beam 4: I = -513 (-32*16 + -1*1), Q = +10 -> NEG I-only clip (-512, +10), peak = 522
        write_cfg(4, 0, 2,  16,   0, 1);
        write_cfg(4, 1, 3,   1,   0, 1);
        write_cfg(4, 2, 4,   0,  -1, 1);

        // Beam 5: I = -10, Q = -513 -> NEG Q-only clip (-10, -512), peak = 522
        write_cfg(5, 0, 2,   0,  16, 1);
        write_cfg(5, 1, 3,   0,   1, 1);
        write_cfg(5, 2, 4,  -1,   0, 1);

        // Beam 6: Huge positive overflow on both I (+8192) and Q (+7688) -> (+511, +511), peak = 1022
        for (si = 0; si < N_SUB; si = si + 1)
            write_cfg(6, si, 2, -32, -32, 1);

        // Beam 7: Huge negative overflow on both I and Q (8 * -32 * 31 = -7936) -> (-512, -512), peak = 1024
        for (si = 0; si < N_SUB; si = si + 1)
            write_cfg(7, si, 2,  31,  31, 1);

        // Beam 8: Single-subchannel sign-inversion overflow (-32 * -32 = +1024) -> (+511, +511)
        write_cfg(8, 0, 2, -32, -32, 1);

        // Beam 9: Moderate linear (-200, +150) -> peak = 350, no clip
        write_cfg(9, 0, 5, -10, -10, 1);

        run_single_frame(0);
        verify_all_beams("sat_clip_boundaries");

        // -----------------------------------------------------------------
        // Test 6: Peak hold + simultaneous peak_clear + any_clip clearing
        // -----------------------------------------------------------------
        // Drop beam 9 to (-40, +30) -> env = 70 < 350; peak must hold at 350
        write_up(5, 4, -3);
        run_single_frame(0);
        verify_all_beams("peak_hold");

        // Simultaneous peak_clear on stage-3 completion -> beam 9 peak resets to 70
        run_single_frame(1);
        verify_all_beams("peak_clear_simul");

        // Disable all clipping beams so any_clip transitions back to 0
        for (bi = 1; bi <= 8; bi = bi + 1)
            for (si = 0; si < N_SUB; si = si + 1)
                write_cfg(bi, si, 0, 0, 0, 0);
        run_single_frame(0);
        verify_all_beams("any_clip_cleared");

        // -----------------------------------------------------------------
        // Test 7: Back-to-back streaming frames (4 consecutive strobes)
        //         with mid-stream uplink and config updates
        // -----------------------------------------------------------------
        disable_all_xpts;
        pulse_peak_clear_standalone;
        write_up(10, 10, -12);

        for (bi = 0; bi < N_BEAM; bi = bi + 1)
            write_cfg(bi, 0, 10, 8, -5, 1); // I=+80, Q=+60

        // Frame 0 golden
        eval_golden_frame(0);
        exp_any_stream[0] = g_any_clip;
        for (bi = 0; bi < N_BEAM; bi = bi + 1) begin
            exp_i_stream[0][bi]    = g_beam_i[bi];
            exp_q_stream[0][bi]    = g_beam_q[bi];
            exp_clip_stream[0][bi] = g_clip[bi];
            exp_peak_stream[0][bi] = g_peak[bi];
        end

        // Cycle 0: strobe Frame 0
        @(negedge clk);
        frame_strobe = 1'b1;
        rd_beam      = 4'd0;
        @(posedge clk);

        // Cycle 1: strobe Frame 1 (still sees old up[10]=(10,-12), beam0 gains=(8,-5));
        // simultaneously write new up[10]=(-20, 25) and beam0 gains=(-15, 20) for Frame 2
        @(negedge clk);
        frame_strobe = 1'b1;
        up_we        = 1'b1;
        up_idx       = 5'd10;
        up_i_in      = -6'sd20;
        up_q_in      =  6'sd25;
        cfg_we       = 1'b1;
        cfg_beam     = 4'd0;
        cfg_sub      = 3'd0;
        cfg_src      = 5'd10;
        cfg_gi       = -6'sd15;
        cfg_gq       =  6'sd20;
        cfg_en       = 1'b1;
        @(posedge clk);
        eval_golden_frame(0);
        exp_any_stream[1] = g_any_clip;
        for (bi = 0; bi < N_BEAM; bi = bi + 1) begin
            exp_i_stream[1][bi]    = g_beam_i[bi];
            exp_q_stream[1][bi]    = g_beam_q[bi];
            exp_clip_stream[1][bi] = g_clip[bi];
            exp_peak_stream[1][bi] = g_peak[bi];
        end
        g_up_i[10]  = -20;
        g_up_q[10]  =  25;
        g_gi[0][0]  = -15;
        g_gq[0][0]  =  20;

        // Cycle 2: strobe Frame 2 (sees up[10]=(-20,25), beam0=(-15,20) -> (+300, +500));
        // simultaneously write up[10]=(-32, -32) for Frame 3 (beam0 -> (+480, -640 -> clip -512))
        @(negedge clk);
        frame_strobe = 1'b1;
        cfg_we       = 1'b0;
        up_we        = 1'b1;
        up_idx       = 5'd10;
        up_i_in      = -6'sd32;
        up_q_in      = -6'sd32;
        @(posedge clk);
        // Frame 0 completes at this posedge!
        #1;
        if (out_valid !== 1'b1 || any_clip !== exp_any_stream[0][0]) begin
            $display("FAIL [stream f0]: out_valid=%b any_clip=%b(exp %b)",
                     out_valid, any_clip, exp_any_stream[0][0]);
            err_cnt = err_cnt + 1;
        end
        eval_golden_frame(0);
        exp_any_stream[2] = g_any_clip;
        for (bi = 0; bi < N_BEAM; bi = bi + 1) begin
            exp_i_stream[2][bi]    = g_beam_i[bi];
            exp_q_stream[2][bi]    = g_beam_q[bi];
            exp_clip_stream[2][bi] = g_clip[bi];
            exp_peak_stream[2][bi] = g_peak[bi];
        end
        g_up_i[10] = -32;
        g_up_q[10] = -32;

        // Cycle 3: strobe Frame 3; posedge 4 completes Frame 1 & captures Frame 0 readout
        @(negedge clk);
        frame_strobe = 1'b1;
        up_we        = 1'b0;
        rd_beam      = 4'd0;
        @(posedge clk);
        #1;
        got_i    = $signed(rd_beam_i);
        got_q    = $signed(rd_beam_q);
        got_peak = rd_beam_peak;
        got_clip = rd_beam_clip;
        if (out_valid !== 1'b1 || got_i !== exp_i_stream[0][0] || got_q !== exp_q_stream[0][0] ||
            got_peak !== exp_peak_stream[0][0] || got_clip !== exp_clip_stream[0][0]) begin
            $display("FAIL [stream rd f0]: valid=%b I=%0d(%0d) Q=%0d(%0d) peak=%0d(%0d) clip=%b(%b)",
                     out_valid, got_i, exp_i_stream[0][0], got_q, exp_q_stream[0][0],
                     got_peak, exp_peak_stream[0][0], got_clip, exp_clip_stream[0][0]);
            err_cnt = err_cnt + 1;
        end
        eval_golden_frame(0);
        exp_any_stream[3] = g_any_clip;
        for (bi = 0; bi < N_BEAM; bi = bi + 1) begin
            exp_i_stream[3][bi]    = g_beam_i[bi];
            exp_q_stream[3][bi]    = g_beam_q[bi];
            exp_clip_stream[3][bi] = g_clip[bi];
            exp_peak_stream[3][bi] = g_peak[bi];
        end

        // Cycle 4: deassert strobe; posedge 5 completes Frame 2 & captures Frame 1 readout
        @(negedge clk);
        frame_strobe = 1'b0;
        rd_beam      = 4'd0;
        @(posedge clk);
        #1;
        got_i    = $signed(rd_beam_i);
        got_q    = $signed(rd_beam_q);
        got_peak = rd_beam_peak;
        got_clip = rd_beam_clip;
        if (out_valid !== 1'b1 || got_i !== exp_i_stream[1][0] || got_q !== exp_q_stream[1][0] ||
            got_peak !== exp_peak_stream[1][0] || got_clip !== exp_clip_stream[1][0]) begin
            $display("FAIL [stream rd f1]: valid=%b I=%0d(%0d) Q=%0d(%0d) peak=%0d(%0d) clip=%b(%b)",
                     out_valid, got_i, exp_i_stream[1][0], got_q, exp_q_stream[1][0],
                     got_peak, exp_peak_stream[1][0], got_clip, exp_clip_stream[1][0]);
            err_cnt = err_cnt + 1;
        end

        // Cycle 5: posedge 6 completes Frame 3 (clipping!) & captures Frame 2 readout
        @(negedge clk);
        rd_beam = 4'd0;
        @(posedge clk);
        #1;
        got_i    = $signed(rd_beam_i);
        got_q    = $signed(rd_beam_q);
        got_peak = rd_beam_peak;
        got_clip = rd_beam_clip;
        if (out_valid !== 1'b1 || any_clip !== exp_any_stream[3][0] ||
            got_i !== exp_i_stream[2][0] || got_q !== exp_q_stream[2][0] ||
            got_peak !== exp_peak_stream[2][0] || got_clip !== exp_clip_stream[2][0]) begin
            $display("FAIL [stream rd f2]: valid=%b any=%b(%b) I=%0d(%0d) Q=%0d(%0d) peak=%0d(%0d) clip=%b(%b)",
                     out_valid, any_clip, exp_any_stream[3][0], got_i, exp_i_stream[2][0],
                     got_q, exp_q_stream[2][0], got_peak, exp_peak_stream[2][0],
                     got_clip, exp_clip_stream[2][0]);
            err_cnt = err_cnt + 1;
        end

        // Cycle 6: posedge 7 drops out_valid to 0 & captures Frame 3 readout
        @(negedge clk);
        rd_beam = 4'd0;
        @(posedge clk);
        #1;
        got_i    = $signed(rd_beam_i);
        got_q    = $signed(rd_beam_q);
        got_peak = rd_beam_peak;
        got_clip = rd_beam_clip;
        if (out_valid !== 1'b0 || got_i !== exp_i_stream[3][0] || got_q !== exp_q_stream[3][0] ||
            got_peak !== exp_peak_stream[3][0] || got_clip !== exp_clip_stream[3][0]) begin
            $display("FAIL [stream rd f3]: valid=%b I=%0d(%0d) Q=%0d(%0d) peak=%0d(%0d) clip=%b(%b)",
                     out_valid, got_i, exp_i_stream[3][0], got_q, exp_q_stream[3][0],
                     got_peak, exp_peak_stream[3][0], got_clip, exp_clip_stream[3][0]);
            err_cnt = err_cnt + 1;
        end
        verify_all_beams("stream_final");

        // -----------------------------------------------------------------
        // Test 8: 25 random trials against exact golden model
        // -----------------------------------------------------------------
        for (fi = 0; fi < 25; fi = fi + 1) begin
            if (fi == 0) begin
                for (bi = 0; bi < N_BEAM; bi = bi + 1) begin
                    for (si = 0; si < N_SUB; si = si + 1) begin
                        tmp_s  = {$random(seed)} % N_UP;
                        tmp_gi = ({$random(seed)} % 64) - 32;
                        tmp_gq = ({$random(seed)} % 64) - 32;
                        // ~40% enabled sub-channels for both linear and clipping beams
                        tmp_en = (({$random(seed)} % 10) < 4) ? 1 : 0;
                        write_cfg(bi, si, tmp_s, tmp_gi, tmp_gq, tmp_en);
                    end
                end
            end else begin
                for (si = 0; si < 32; si = si + 1) begin
                    bi      = {$random(seed)} % N_BEAM;
                    tmp_sub = {$random(seed)} % N_SUB;
                    tmp_s   = {$random(seed)} % N_UP;
                    tmp_gi  = ({$random(seed)} % 64) - 32;
                    tmp_gq  = ({$random(seed)} % 64) - 32;
                    tmp_en  = (({$random(seed)} % 10) < 4) ? 1 : 0;
                    write_cfg(bi, tmp_sub, tmp_s, tmp_gi, tmp_gq, tmp_en);
                end
            end

            for (ui = 0; ui < N_UP; ui = ui + 1) begin
                tmp_i = ({$random(seed)} % 64) - 32;
                tmp_q = ({$random(seed)} % 64) - 32;
                write_up(ui, tmp_i, tmp_q);
            end

            if (fi == 6 || fi == 17) begin
                pulse_peak_clear_standalone;
            end
            if (fi == 11 || fi == 21) begin
                run_single_frame(1);
            end else begin
                run_single_frame(0);
            end

            verify_all_beams("random_trial");
        end

        if (err_cnt == 0) begin
            $display("PASS: satcom_ch_switch verified (all directed + streaming + 25 random trials)");
        end else begin
            $display("FAIL: satcom_ch_switch had %0d errors", err_cnt);
        end
        $finish;
    end
endmodule
