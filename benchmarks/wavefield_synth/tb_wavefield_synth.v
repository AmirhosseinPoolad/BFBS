`timescale 1ns/1ps

module tb_wavefield_synth;
    localparam N_SPK = 8;
    localparam N_HOA = 16;
    localparam W     = 12;
    localparam SPK_W = 8;
    localparam CH_W  = 4;

    reg                clk;
    reg                rst;
    reg                gain_we;
    reg  [SPK_W-1:0]   gain_spk;
    reg  [CH_W-1:0]    gain_ch;
    reg  signed [W-1:0] gain_data;
    reg                in_valid;
    reg  [CH_W-1:0]    in_ch;
    reg  signed [W-1:0] in_sample;
    reg                in_commit;
    wire               out_valid;
    reg  [SPK_W-1:0]   rd_spk;
    wire signed [15:0] spk_out;
    wire [SPK_W:0]     clip_count;

    wavefield_synth #(
        .N_SPK(N_SPK),
        .N_HOA(N_HOA),
        .W(W),
        .SPK_W(SPK_W),
        .CH_W(CH_W)
    ) dut (
        .clk        (clk),
        .rst        (rst),
        .gain_we    (gain_we),
        .gain_spk   (gain_spk),
        .gain_ch    (gain_ch),
        .gain_data  (gain_data),
        .in_valid   (in_valid),
        .in_ch      (in_ch),
        .in_sample  (in_sample),
        .in_commit  (in_commit),
        .out_valid  (out_valid),
        .rd_spk     (rd_spk),
        .spk_out    (spk_out),
        .clip_count (clip_count)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Golden model storage
    integer gain_mat [0:N_SPK-1][0:N_HOA-1];
    integer hoa_vec  [0:N_HOA-1];
    integer exp_spk  [0:N_SPK-1];
    integer exp_clip_cnt;
    integer errors;
    integer s_idx, c_idx, f_idx;
    reg [31:0] lfsr;

    function signed [W-1:0] next_rand12;
        input [31:0] cur;
        begin
            next_rand12 = $signed(cur[11:0]);
        end
    endfunction

    task step_lfsr;
        begin
            lfsr = {lfsr[30:0], lfsr[31] ^ lfsr[21] ^ lfsr[1] ^ lfsr[0]};
        end
    endtask

    task load_gain;
        input integer s;
        input integer c;
        input signed [W-1:0] val;
        begin
            @(negedge clk);
            gain_we   = 1'b1;
            gain_spk  = s[SPK_W-1:0];
            gain_ch   = c[CH_W-1:0];
            gain_data = val;
            gain_mat[s][c] = val;
            @(posedge clk);
            #1;
            gain_we   = 1'b0;
        end
    endtask

    task compute_golden;
        integer s, c;
        integer acc, shifted;
        begin
            exp_clip_cnt = 0;
            for (s = 0; s < N_SPK; s = s + 1) begin
                acc = 0;
                for (c = 0; c < N_HOA; c = c + 1) begin
                    acc = acc + gain_mat[s][c] * hoa_vec[c];
                end
                // Arithmetic right shift by 7 after adding +64
                acc = acc + 64;
                if (acc >= 0)
                    shifted = acc / 128;
                else
                    shifted = -((-acc + 127) / 128);

                if (shifted > 32767) begin
                    exp_spk[s] = 32767;
                    exp_clip_cnt = exp_clip_cnt + 1;
                end else if (shifted < -32768) begin
                    exp_spk[s] = -32768;
                    exp_clip_cnt = exp_clip_cnt + 1;
                end else begin
                    exp_spk[s] = shifted;
                end
            end
        end
    endtask

    task send_frame_and_check;
        input integer frame_id;
        input integer same_cycle_commit;
        integer c, s, wait_cyc;
        integer got;
        begin
            compute_golden();

            // Stream 16 HOA channels
            for (c = 0; c < N_HOA; c = c + 1) begin
                @(negedge clk);
                in_valid  = 1'b1;
                in_ch     = c[CH_W-1:0];
                in_sample = hoa_vec[c];
                in_commit = (same_cycle_commit && (c == N_HOA - 1)) ? 1'b1 : 1'b0;
                @(posedge clk);
            end

            if (!same_cycle_commit) begin
                @(negedge clk);
                in_valid  = 1'b0;
                in_commit = 1'b1;
                @(posedge clk);
            end

            @(negedge clk);
            in_valid  = 1'b0;
            in_commit = 1'b0;

            // Wait for out_valid
            wait_cyc = 0;
            while (!out_valid && wait_cyc < 30) begin
                @(posedge clk);
                #1;
                wait_cyc = wait_cyc + 1;
            end

            if (!out_valid) begin
                $display("FAIL frame %0d: out_valid timed out", frame_id);
                errors = errors + 1;
            end

            if (clip_count !== exp_clip_cnt) begin
                $display("FAIL frame %0d: clip_count got=%0d exp=%0d",
                         frame_id, clip_count, exp_clip_cnt);
                errors = errors + 1;
            end

            // Read back all N_SPK speakers through 4-cycle pipelined readout mux
            for (s = 0; s < N_SPK + 4; s = s + 1) begin
                @(negedge clk);
                if (s < N_SPK)
                    rd_spk = s[SPK_W-1:0];
                else
                    rd_spk = 8'd0;
                @(posedge clk);
                #1;
                if (s >= 3 && (s - 3) < N_SPK) begin
                    got = $signed(spk_out);
                    if (got !== exp_spk[s - 3]) begin
                        $display("FAIL frame %0d spk %0d: got=%0d exp=%0d",
                                 frame_id, s - 3, got, exp_spk[s - 3]);
                        errors = errors + 1;
                    end
                end
            end
        end
    endtask

    initial begin
        errors    = 0;
        lfsr      = 32'hA5C3_19F7;
        rst       = 1'b1;
        gain_we   = 1'b0;
        gain_spk  = 8'd0;
        gain_ch   = 4'd0;
        gain_data = 12'sd0;
        in_valid  = 1'b0;
        in_ch     = 4'd0;
        in_sample = 12'sd0;
        in_commit = 1'b0;
        rd_spk    = 8'd0;

        for (s_idx = 0; s_idx < N_SPK; s_idx = s_idx + 1)
            for (c_idx = 0; c_idx < N_HOA; c_idx = c_idx + 1)
                gain_mat[s_idx][c_idx] = 0;

        repeat (4) @(posedge clk);
        @(negedge clk);
        rst = 1'b0;
        @(posedge clk);

        // ---------------------------------------------------------------------
        // Test 1: Identity-like + known sign decoding matrix, non-clipping frame
        // ---------------------------------------------------------------------
        for (s_idx = 0; s_idx < N_SPK; s_idx = s_idx + 1) begin
            for (c_idx = 0; c_idx < N_HOA; c_idx = c_idx + 1) begin
                if (c_idx == s_idx)
                    load_gain(s_idx, c_idx, 12'sd1024); // +0.5
                else if (c_idx == s_idx + 8)
                    load_gain(s_idx, c_idx, -12'sd512); // -0.25
                else
                    load_gain(s_idx, c_idx, 12'sd0);
            end
        end

        for (c_idx = 0; c_idx < N_HOA; c_idx = c_idx + 1)
            hoa_vec[c_idx] = (c_idx - 7) * 180;
        send_frame_and_check(1, 0);

        // ---------------------------------------------------------------------
        // Test 2: Exact positive and negative saturation / clipping edge cases
        // ---------------------------------------------------------------------
        // Speaker 0: max positive overflow (-2048 * -2048 * 16)
        // Speaker 1: max negative overflow (-2048 * +2047 * 16)
        // Speaker 2: exact +32767 (no clip): sum = 32767 * 128 = 4194176
        //            Use ch0: 2047 * 2048? (-2048 * -2047 = +4192256 -> +32752,
        //            plus ch1: 120 * 16 = 1920 -> 4194176 -> exact +32767!)
        // Speaker 3: exact +32768 (clips!): add +128 more -> ch2: 16 * 8 = 128
        // Speaker 4: exact -32768 (no clip): ch0: -2048 * 2047 = -4192256,
        //            ch1: -16 * 128 = -2048 -> -4194304 -> exact -32768!
        // Speaker 5: exact -32769 (clips!): add -128 -> ch2: -16 * 8 = -128
        // Speaker 6: small rounding half-up positive (+64 -> +1, +63 -> 0)
        // Speaker 7: small rounding half-up negative (-64 -> 0, -65 -> -1)
        for (s_idx = 0; s_idx < N_SPK; s_idx = s_idx + 1)
            for (c_idx = 0; c_idx < N_HOA; c_idx = c_idx + 1)
                load_gain(s_idx, c_idx, 12'sd0);

        for (c_idx = 0; c_idx < N_HOA; c_idx = c_idx + 1) begin
            load_gain(0, c_idx, -12'sd2048);
            load_gain(1, c_idx,  12'sd2047);
            hoa_vec[c_idx] = -2048;
        end
        // Override specific channels for speakers 2..7
        hoa_vec[0] = -2048;
        hoa_vec[1] = 16;
        hoa_vec[2] = 8;
        hoa_vec[3] = 1;

        load_gain(2, 0, -12'sd2047); // +4192256
        load_gain(2, 1,  12'sd120);  // +1920 => 4194176 / 128 = +32767 (no clip)

        load_gain(3, 0, -12'sd2047); // +4192256
        load_gain(3, 1,  12'sd120);  // +1920
        load_gain(3, 2,  12'sd16);   // +128 => 4194304 / 128 = +32768 (clip!)

        load_gain(4, 0,  12'sd2047); // -4192256
        load_gain(4, 1, -12'sd128);  // -2048 => -4194304 / 128 = -32768 (no clip)

        load_gain(5, 0,  12'sd2047); // -4192256
        load_gain(5, 1, -12'sd128);  // -2048
        load_gain(5, 2, -12'sd16);   // -128 => -4194432 / 128 = -32769 (clip!)

        load_gain(6, 3,  12'sd64);   // +64 -> rounds to +1
        load_gain(7, 3, -12'sd65);   // -65 -> rounds to -1

        // Also test same-cycle in_commit on last channel!
        send_frame_and_check(2, 1);

        // ---------------------------------------------------------------------
        // Test 3: Pseudo-random HOA decoding matrices & 12 random audio frames
        //         (including strong signals exercising partial clipping)
        // ---------------------------------------------------------------------
        for (s_idx = 0; s_idx < N_SPK; s_idx = s_idx + 1) begin
            for (c_idx = 0; c_idx < N_HOA; c_idx = c_idx + 1) begin
                step_lfsr();
                // Scale some speakers larger to trigger clipping, others smaller
                if (s_idx < 4)
                    load_gain(s_idx, c_idx, next_rand12(lfsr));
                else
                    load_gain(s_idx, c_idx, $signed(next_rand12(lfsr)) >>> 2);
            end
        end

        for (f_idx = 0; f_idx < 12; f_idx = f_idx + 1) begin
            for (c_idx = 0; c_idx < N_HOA; c_idx = c_idx + 1) begin
                step_lfsr();
                if (f_idx < 6)
                    hoa_vec[c_idx] = next_rand12(lfsr);
                else
                    hoa_vec[c_idx] = $signed(next_rand12(lfsr)) >>> 1;
            end
            send_frame_and_check(10 + f_idx, f_idx[0]);
        end

        if (errors == 0) begin
            $display("PASS: wavefield_synth verified across 14 frames (N_SPK=%0d, N_HOA=%0d)",
                     N_SPK, N_HOA);
        end else begin
            $display("FAIL: wavefield_synth had %0d errors", errors);
        end
        $finish;
    end

endmodule
