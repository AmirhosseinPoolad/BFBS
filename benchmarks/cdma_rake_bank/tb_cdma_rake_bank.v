`timescale 1ns/1ps

module tb_cdma_rake_bank;
    localparam N_USERS   = 4;
    localparam N_FINGERS = 4;
    localparam SF        = 32;
    localparam CW        = 5;
    localparam WW        = 8;
    localparam USER_W    = 6;
    localparam WIN_LEN   = SF + N_FINGERS;

    reg                  clk;
    reg                  rst;
    reg                  cfg_we;
    reg  [USER_W-1:0]    cfg_user;
    reg  [1:0]           cfg_kind;
    reg  [31:0]          cfg_data;
    reg                  chip_valid;
    reg  signed [CW-1:0] chip_i;
    reg  signed [CW-1:0] chip_q;
    reg                  sym_strobe;
    reg  [USER_W-1:0]    rd_user;

    wire                 out_valid;
    wire signed [15:0]   sym_i_out;
    wire signed [15:0]   sym_q_out;
    wire [1:0]           hard_bits_xor;

    cdma_rake_bank #(
        .N_USERS(N_USERS),
        .N_FINGERS(N_FINGERS),
        .SF(SF),
        .CW(CW),
        .WW(WW),
        .USER_W(USER_W)
    ) dut (
        .clk(clk),
        .rst(rst),
        .cfg_we(cfg_we),
        .cfg_user(cfg_user),
        .cfg_kind(cfg_kind),
        .cfg_data(cfg_data),
        .chip_valid(chip_valid),
        .chip_i(chip_i),
        .chip_q(chip_q),
        .sym_strobe(sym_strobe),
        .rd_user(rd_user),
        .out_valid(out_valid),
        .sym_i_out(sym_i_out),
        .sym_q_out(sym_q_out),
        .hard_bits_xor(hard_bits_xor)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Independent golden model state
    integer ref_win_i [0:WIN_LEN-1];
    integer ref_win_q [0:WIN_LEN-1];
    reg [SF-1:0] ref_pn [0:N_USERS-1];
    integer ref_wi [0:N_USERS-1][0:N_FINGERS-1];
    integer ref_wq [0:N_USERS-1][0:N_FINGERS-1];
    integer exp_sym_i [0:N_USERS-1];
    integer exp_sym_q [0:N_USERS-1];
    reg [1:0] exp_hard_xor;

    integer errors;
    integer seed;

    // Helper: signed 8-bit integer to 8-bit vector
    function [7:0] s8_bits;
        input integer val;
        begin
            s8_bits = val[7:0];
        end
    endfunction

    // Helper: saturate to signed 10-bit (-512..+511)
    function integer sat_s10;
        input integer v;
        begin
            if (v > 511)       sat_s10 = 511;
            else if (v < -512) sat_s10 = -512;
            else               sat_s10 = v;
        end
    endfunction

    // Helper: arithmetic shift right by 3 (floor division by 8)
    function integer asr3;
        input integer v;
        reg signed [31:0] sv;
        begin
            sv = v;
            asr3 = sv >>> 3;
        end
    endfunction

    // Helper: saturate to signed 16-bit (-32768..+32767)
    function integer sat_s16;
        input integer v;
        begin
            if (v > 32767)       sat_s16 = 32767;
            else if (v < -32768) sat_s16 = -32768;
            else                 sat_s16 = v;
        end
    endfunction

    // Independent golden calculation directly using pn[k] ? -chip : chip
    task compute_golden;
        integer u, f, k;
        integer di, dq, ci, cq;
        integer comb_i, comb_q, si, sq;
        reg hi, hq;
        begin
            hi = 1'b0;
            hq = 1'b0;
            for (u = 0; u < N_USERS; u = u + 1) begin
                comb_i = 0;
                comb_q = 0;
                for (f = 0; f < N_FINGERS; f = f + 1) begin
                    di = 0;
                    dq = 0;
                    for (k = 0; k < SF; k = k + 1) begin
                        ci = ref_win_i[f + k];
                        cq = ref_win_q[f + k];
                        if (ref_pn[u][k]) begin
                            di = di - ci;
                            dq = dq - cq;
                        end else begin
                            di = di + ci;
                            dq = dq + cq;
                        end
                    end
                    di = sat_s10(di);
                    dq = sat_s10(dq);
                    comb_i = comb_i + (di * ref_wi[u][f] + dq * ref_wq[u][f]);
                    comb_q = comb_q + (dq * ref_wi[u][f] - di * ref_wq[u][f]);
                end
                si = sat_s16(asr3(comb_i));
                sq = sat_s16(asr3(comb_q));
                exp_sym_i[u] = si;
                exp_sym_q[u] = sq;
                hi = hi ^ (si >= 0 ? 1'b1 : 1'b0);
                hq = hq ^ (sq >= 0 ? 1'b1 : 1'b0);
            end
            exp_hard_xor = {hi, hq};
        end
    endtask

    task do_reset;
        integer j, u, f;
        begin
            rst        = 1'b1;
            cfg_we     = 1'b0;
            cfg_user   = 0;
            cfg_kind   = 2'd0;
            cfg_data   = 32'd0;
            chip_valid = 1'b0;
            chip_i     = 0;
            chip_q     = 0;
            sym_strobe = 1'b0;
            rd_user    = 0;
            for (j = 0; j < WIN_LEN; j = j + 1) begin
                ref_win_i[j] = 0;
                ref_win_q[j] = 0;
            end
            for (u = 0; u < N_USERS; u = u + 1) begin
                ref_pn[u] = 32'd0;
                for (f = 0; f < N_FINGERS; f = f + 1) begin
                    ref_wi[u][f] = 0;
                    ref_wq[u][f] = 0;
                end
            end
            repeat (3) @(posedge clk);
            #1;
            rst = 1'b0;
            @(posedge clk);
            #1;
        end
    endtask

    task cfg_user_pn;
        input integer u;
        input [31:0] code;
        begin
            cfg_we   = 1'b1;
            cfg_user = u[USER_W-1:0];
            cfg_kind = 2'd0;
            cfg_data = code;
            ref_pn[u] = code;
            @(posedge clk);
            #1;
            cfg_we   = 1'b0;
        end
    endtask

    task cfg_user_weights;
        input integer u;
        input integer wi0, wq0, wi1, wq1, wi2, wq2, wi3, wq3;
        begin
            ref_wi[u][0] = wi0; ref_wq[u][0] = wq0;
            ref_wi[u][1] = wi1; ref_wq[u][1] = wq1;
            ref_wi[u][2] = wi2; ref_wq[u][2] = wq2;
            ref_wi[u][3] = wi3; ref_wq[u][3] = wq3;

            cfg_we   = 1'b1;
            cfg_user = u[USER_W-1:0];
            cfg_kind = 2'd1;
            cfg_data = {s8_bits(wq1), s8_bits(wi1), s8_bits(wq0), s8_bits(wi0)};
            @(posedge clk);
            #1;

            cfg_kind = 2'd2;
            cfg_data = {s8_bits(wq3), s8_bits(wi3), s8_bits(wq2), s8_bits(wi2)};
            @(posedge clk);
            #1;
            cfg_we   = 1'b0;
        end
    endtask

    task push_chip;
        input integer ci;
        input integer cq;
        integer j;
        begin
            chip_valid = 1'b1;
            chip_i     = ci[CW-1:0];
            chip_q     = cq[CW-1:0];
            @(posedge clk);
            #1;
            for (j = 0; j < WIN_LEN - 1; j = j + 1) begin
                ref_win_i[j] = ref_win_i[j + 1];
                ref_win_q[j] = ref_win_q[j + 1];
            end
            ref_win_i[WIN_LEN - 1] = ci;
            ref_win_q[WIN_LEN - 1] = cq;
            chip_valid = 1'b0;
        end
    endtask

    // Strobe symbol, wait for pipeline, check all N_USERS + hard_bits_xor
    task strobe_and_check;
        input [127:0] tag;
        integer u;
        begin
            compute_golden();

            // Cycle T: assert sym_strobe
            sym_strobe = 1'b1;
            rd_user    = 0;
            @(posedge clk);
            #1;
            sym_strobe = 1'b0;

            // Cycle T+1: stage1_valid = 1
            @(posedge clk);
            #1;

            // Cycle T+2: stage2_valid = 1, set rd_user = 0
            rd_user = 0;
            @(posedge clk);
            #1;

            // Cycle T+3: out_valid must be 1, sym_out is user 0
            if (out_valid !== 1'b1) begin
                $display("FAIL [%0s]: expected out_valid=1, got %b", tag, out_valid);
                errors = errors + 1;
            end
            if (hard_bits_xor !== exp_hard_xor) begin
                $display("FAIL [%0s]: hard_bits_xor got=%b exp=%b", tag, hard_bits_xor, exp_hard_xor);
                errors = errors + 1;
            end

            for (u = 0; u < N_USERS; u = u + 1) begin
                if ($signed(sym_i_out) !== exp_sym_i[u] || $signed(sym_q_out) !== exp_sym_q[u]) begin
                    $display("FAIL [%0s] user %0d: got=(%0d,%0d) exp=(%0d,%0d)",
                             tag, u, $signed(sym_i_out), $signed(sym_q_out),
                             exp_sym_i[u], exp_sym_q[u]);
                    errors = errors + 1;
                end
                if (u + 1 < N_USERS) begin
                    rd_user = u + 1;
                    @(posedge clk);
                    #1;
                end
            end
        end
    endtask

    // Test variables
    integer k, u, f, t, ci_acc, cq_acc, sgn;
    integer sym_i_tx [0:N_USERS-1];
    integer sym_q_tx [0:N_USERS-1];
    integer ch_i [0:WIN_LEN-1];
    integer ch_q [0:WIN_LEN-1];
    integer hi_path [0:N_FINGERS-1];
    integer hq_path [0:N_FINGERS-1];
    integer ri, rq, rwi0, rwq0, rwi1, rwq1, rwi2, rwq2, rwi3, rwq3;
    reg [31:0] rpn;

    initial begin
        errors = 0;
        seed   = 32'h1357_2468;

        do_reset();

        // -----------------------------------------------------------------
        // Test 1: Orthogonal Walsh-32 codes (zero cross-user interference)
        // -----------------------------------------------------------------
        cfg_user_pn(0, 32'h0000_0000);
        cfg_user_pn(1, 32'h5555_5555);
        cfg_user_pn(2, 32'h3333_3333);
        cfg_user_pn(3, 32'h0F0F_0F0F);

        for (u = 0; u < N_USERS; u = u + 1) begin
            cfg_user_weights(u, 16, 0, 0, 0, 0, 0, 0, 0);
        end

        // 4 distinct QPSK symbols transmitted simultaneously
        sym_i_tx[0] =  2; sym_q_tx[0] =  2;
        sym_i_tx[1] =  2; sym_q_tx[1] = -2;
        sym_i_tx[2] = -2; sym_q_tx[2] =  2;
        sym_i_tx[3] = -2; sym_q_tx[3] = -2;

        for (k = 0; k < SF; k = k + 1) begin
            ci_acc = 0;
            cq_acc = 0;
            for (u = 0; u < N_USERS; u = u + 1) begin
                sgn = ref_pn[u][k] ? -1 : 1;
                ci_acc = ci_acc + sgn * sym_i_tx[u];
                cq_acc = cq_acc + sgn * sym_q_tx[u];
            end
            push_chip(ci_acc, cq_acc);
        end
        // Shift 4 guard chips so symbol chips sit at win[0..31]
        for (k = 0; k < N_FINGERS; k = k + 1) begin
            push_chip(0, 0);
        end
        strobe_and_check("WALSH_ORTHO");

        // Verify analytical zero-interference values: (32 * sym * 16) / 8 = 64 * sym
        for (u = 0; u < N_USERS; u = u + 1) begin
            if (exp_sym_i[u] !== 64 * sym_i_tx[u] || exp_sym_q[u] !== 64 * sym_q_tx[u]) begin
                $display("FAIL [WALSH_ANALYTICAL] user %0d: exp=(%0d,%0d) want=(%0d,%0d)",
                         u, exp_sym_i[u], exp_sym_q[u], 64 * sym_i_tx[u], 64 * sym_q_tx[u]);
                errors = errors + 1;
            end
        end

        // -----------------------------------------------------------------
        // Test 2: Multipath 4-finger channel + phase-rotated QPSK recovery
        // -----------------------------------------------------------------
        // Use maximal-length / pseudo-orthogonal PN codes
        cfg_user_pn(0, 32'hA5C3_96F0);
        cfg_user_pn(1, 32'h3C5A_690F);
        cfg_user_pn(2, 32'h96A5_3CF0);
        cfg_user_pn(3, 32'h5A96_F03C);

        // Multipath channel taps for user 0 (complex phase rotations per finger)
        hi_path[0] =  2; hq_path[0] =  1;
        hi_path[1] = -1; hq_path[1] =  2;
        hi_path[2] =  1; hq_path[2] = -1;
        hi_path[3] = -1; hq_path[3] = -1;

        // Matched MRC weights for user 0 (w_f = 16 * h_f)
        cfg_user_weights(0,
            16*hi_path[0], 16*hq_path[0],
            16*hi_path[1], 16*hq_path[1],
            16*hi_path[2], 16*hq_path[2],
            16*hi_path[3], 16*hq_path[3]);
        // Arbitrary weights for users 1..3
        cfg_user_weights(1,  20, -15,  10,  25, -30,  12,   8, -18);
        cfg_user_weights(2, -40,  30, -20, -10,  15,  25, -12,  14);
        cfg_user_weights(3,  12,  35, -22,  17,  28, -19,  33,  11);

        // Test all 4 QPSK quadrants for user 0 through the 4-path channel
        for (t = 0; t < 4; t = t + 1) begin
            sym_i_tx[0] = (t == 0 || t == 1) ? 1 : -1;
            sym_q_tx[0] = (t == 0 || t == 2) ? 1 : -1;

            for (k = 0; k < WIN_LEN; k = k + 1) begin
                ch_i[k] = 0;
                ch_q[k] = 0;
            end

            // Convolve spread symbol of user 0 with 4 multipath taps d=0..3
            for (f = 0; f < N_FINGERS; f = f + 1) begin
                for (k = 0; k < SF; k = k + 1) begin
                    sgn = ref_pn[0][k] ? -1 : 1;
                    // Complex multiply (sgn * s) * h_f
                    ch_i[k + f] = ch_i[k + f] + sgn * (sym_i_tx[0] * hi_path[f] - sym_q_tx[0] * hq_path[f]);
                    ch_q[k + f] = ch_q[k + f] + sgn * (sym_i_tx[0] * hq_path[f] + sym_q_tx[0] * hi_path[f]);
                end
            end

            for (k = 0; k < WIN_LEN; k = k + 1) begin
                // Clamp to 5-bit signed channel ADC range [-16, +15]
                if (ch_i[k] > 15) ch_i[k] = 15;
                if (ch_i[k] < -16) ch_i[k] = -16;
                if (ch_q[k] > 15) ch_q[k] = 15;
                if (ch_q[k] < -16) ch_q[k] = -16;
                push_chip(ch_i[k], ch_q[k]);
            end

            strobe_and_check("MULTIPATH_QPSK");

            // Check that user 0 hard decision recovers exact transmitted QPSK quadrant!
            if ((exp_sym_i[0] >= 0) !== (sym_i_tx[0] > 0) ||
                (exp_sym_q[0] >= 0) !== (sym_q_tx[0] > 0)) begin
                $display("FAIL [QPSK_SIGN] quad %0d: tx=(%0d,%0d) rx=(%0d,%0d)",
                         t, sym_i_tx[0], sym_q_tx[0], exp_sym_i[0], exp_sym_q[0]);
                errors = errors + 1;
            end
        end

        // -----------------------------------------------------------------
        // Test 3: Extreme saturation corner cases (+512 despread, +-32768 MRC)
        // -----------------------------------------------------------------
        cfg_user_pn(0, 32'hFFFF_FFFF);
        cfg_user_pn(1, 32'h0000_0000);
        cfg_user_pn(2, 32'hFFFF_FFFF);
        cfg_user_pn(3, 32'h0000_0000);

        cfg_user_weights(0,  127,  127,  127,  127,  127,  127,  127,  127); // pos sat
        cfg_user_weights(1,  127,  127,  127,  127,  127,  127,  127,  127); // neg sat
        cfg_user_weights(2, -128, -128, -128, -128, -128, -128, -128, -128); // neg sat
        cfg_user_weights(3, -128, -128, -128, -128, -128, -128, -128, -128); // pos sat

        for (k = 0; k < WIN_LEN; k = k + 1) begin
            push_chip(-16, -16);
        end
        strobe_and_check("SAT_EXTREME");

        // -----------------------------------------------------------------
        // Test 4: Randomized streaming symbols (20 symbols x 4 users)
        // -----------------------------------------------------------------
        for (t = 0; t < 20; t = t + 1) begin
            for (u = 0; u < N_USERS; u = u + 1) begin
                rpn = $random(seed);
                cfg_user_pn(u, rpn);
                rwi0 = ($random(seed) % 128); rwq0 = ($random(seed) % 128);
                rwi1 = ($random(seed) % 128); rwq1 = ($random(seed) % 128);
                rwi2 = ($random(seed) % 128); rwq2 = ($random(seed) % 128);
                rwi3 = ($random(seed) % 128); rwq3 = ($random(seed) % 128);
                cfg_user_weights(u, rwi0, rwq0, rwi1, rwq1, rwi2, rwq2, rwi3, rwq3);
            end

            // Stream SF=32 new random chips (sliding window overlaps previous chips)
            for (k = 0; k < SF; k = k + 1) begin
                ri = ($random(seed) % 16);
                rq = ($random(seed) % 16);
                if (($random(seed) & 1) && ri == -15) ri = -16;
                if (($random(seed) & 1) && rq == -15) rq = -16;
                push_chip(ri, rq);
            end
            strobe_and_check("RAND_STREAM");
        end

        if (errors == 0) begin
            $display("PASS");
        end else begin
            $display("FAIL: %0d errors", errors);
        end
        $finish;
    end
endmodule
