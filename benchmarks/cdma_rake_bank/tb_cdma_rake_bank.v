`timescale 1ns/1ps

module tb_cdma_rake_bank;
    // Test N_USERS=16 (exercises 2 readout groups + upper user decode bits)
    localparam N_USERS   = 16;
    localparam N_FINGERS = 4;
    localparam SF        = 32;
    localparam SF_W      = 5;
    localparam CW        = 5;
    localparam WW        = 8;
    localparam MAX_DELAY = 16;
    localparam DELAY_W   = 4;
    localparam USER_W    = 6;

    reg                  clk;
    reg                  rst;
    reg                  cfg_we;
    reg  [USER_W-1:0]    cfg_user;
    reg  [1:0]           cfg_kind;
    reg  [31:0]          cfg_data;
    reg                  chip_valid;
    reg  signed [CW-1:0] chip_i;
    reg  signed [CW-1:0] chip_q;
    reg                  sym_sync;
    reg  [USER_W-1:0]    rd_user;

    wire                 out_valid;
    wire signed [15:0]   sym_i_out;
    wire signed [15:0]   sym_q_out;
    wire [1:0]           hard_bits_xor;

    cdma_rake_bank #(
        .N_USERS(N_USERS),
        .N_FINGERS(N_FINGERS),
        .SF(SF),
        .SF_W(SF_W),
        .CW(CW),
        .WW(WW),
        .MAX_DELAY(MAX_DELAY),
        .DELAY_W(DELAY_W),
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
        .sym_sync(sym_sync),
        .rd_user(rd_user),
        .out_valid(out_valid),
        .sym_i_out(sym_i_out),
        .sym_q_out(sym_q_out),
        .hard_bits_xor(hard_bits_xor)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Golden model state
    integer ref_del_i [0:MAX_DELAY-1];
    integer ref_del_q [0:MAX_DELAY-1];
    reg [SF-1:0] ref_pn [0:N_USERS-1];
    integer ref_fdel [0:N_USERS-1][0:N_FINGERS-1];
    integer ref_wi   [0:N_USERS-1][0:N_FINGERS-1];
    integer ref_wq   [0:N_USERS-1][0:N_FINGERS-1];
    integer ref_acc_i [0:N_USERS-1][0:N_FINGERS-1];
    integer ref_acc_q [0:N_USERS-1][0:N_FINGERS-1];
    integer exp_sym_i [0:N_USERS-1];
    integer exp_sym_q [0:N_USERS-1];
    reg [1:0] exp_hard_xor;
    integer ref_chip_cnt;

    integer errors;
    integer seed;

    function [7:0] s8_bits;
        input integer val;
        begin
            s8_bits = val[7:0];
        end
    endfunction

    function integer sat_s10;
        input integer v;
        begin
            if (v > 511)       sat_s10 = 511;
            else if (v < -512) sat_s10 = -512;
            else               sat_s10 = v;
        end
    endfunction

    function integer round_asr3;
        input integer v;
        reg signed [31:0] sv;
        begin
            sv = v + 4;
            round_asr3 = sv >>> 3;
        end
    endfunction

    function integer sat_s16;
        input integer v;
        begin
            if (v > 32767)       sat_s16 = 32767;
            else if (v < -32768) sat_s16 = -32768;
            else                 sat_s16 = v;
        end
    endfunction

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
            sym_sync   = 1'b0;
            rd_user    = 0;
            ref_chip_cnt = 0;
            for (j = 0; j < MAX_DELAY; j = j + 1) begin
                ref_del_i[j] = 0;
                ref_del_q[j] = 0;
            end
            for (u = 0; u < N_USERS; u = u + 1) begin
                ref_pn[u] = 32'd0;
                for (f = 0; f < N_FINGERS; f = f + 1) begin
                    ref_fdel[u][f]  = f;
                    ref_wi[u][f]    = 0;
                    ref_wq[u][f]    = 0;
                    ref_acc_i[u][f] = 0;
                    ref_acc_q[u][f] = 0;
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
            @(negedge clk);
            cfg_we   = 1'b1;
            cfg_user = u[USER_W-1:0];
            cfg_kind = 2'd0;
            cfg_data = code;
            ref_pn[u] = code;
            @(posedge clk);
            @(negedge clk);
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

            @(negedge clk);
            cfg_we   = 1'b1;
            cfg_user = u[USER_W-1:0];
            cfg_kind = 2'd1;
            cfg_data = {s8_bits(wq1), s8_bits(wi1), s8_bits(wq0), s8_bits(wi0)};
            @(posedge clk);
            @(negedge clk);
            cfg_kind = 2'd2;
            cfg_data = {s8_bits(wq3), s8_bits(wi3), s8_bits(wq2), s8_bits(wi2)};
            @(posedge clk);
            @(negedge clk);
            cfg_we   = 1'b0;
        end
    endtask

    task cfg_user_delays;
        input integer u;
        input integer d0, d1, d2, d3;
        begin
            ref_fdel[u][0] = d0; ref_fdel[u][1] = d1;
            ref_fdel[u][2] = d2; ref_fdel[u][3] = d3;
            @(negedge clk);
            cfg_we   = 1'b1;
            cfg_user = u[USER_W-1:0];
            cfg_kind = 2'd3;
            cfg_data = {16'd0, d3[3:0], d2[3:0], d1[3:0], d0[3:0]};
            @(posedge clk);
            @(negedge clk);
            cfg_we   = 1'b0;
        end
    endtask

    // Push 1 chip and update golden delay line & integrators
    task push_chip;
        input integer ci;
        input integer cq;
        input integer sync_in;
        integer u, f, d, ti, tq, comb_i, comb_q, si, sq, di, dq;
        reg hi, hq;
        begin
            @(negedge clk);
            chip_valid = 1'b1;
            chip_i     = ci[CW-1:0];
            chip_q     = cq[CW-1:0];
            sym_sync   = sync_in[0];
            @(posedge clk);
            #1;
            chip_valid = 1'b0;
            sym_sync   = 1'b0;

            if (sync_in) begin
                ref_chip_cnt = 0;
                for (u = 0; u < N_USERS; u = u + 1)
                    for (f = 0; f < N_FINGERS; f = f + 1) begin
                        ref_acc_i[u][f] = 0;
                        ref_acc_q[u][f] = 0;
                    end
            end

            // Tap 0 is incoming (ci, cq), tap d>0 is ref_del[d-1]
            hi = 1'b0; hq = 1'b0;
            for (u = 0; u < N_USERS; u = u + 1) begin
                comb_i = 0; comb_q = 0;
                for (f = 0; f < N_FINGERS; f = f + 1) begin
                    d  = ref_fdel[u][f];
                    ti = (d == 0) ? ci : ref_del_i[d - 1];
                    tq = (d == 0) ? cq : ref_del_q[d - 1];
                    if (ref_pn[u][ref_chip_cnt]) begin
                        ref_acc_i[u][f] = ref_acc_i[u][f] - ti;
                        ref_acc_q[u][f] = ref_acc_q[u][f] - tq;
                    end else begin
                        ref_acc_i[u][f] = ref_acc_i[u][f] + ti;
                        ref_acc_q[u][f] = ref_acc_q[u][f] + tq;
                    end
                    if (ref_chip_cnt == SF - 1) begin
                        di = sat_s10(ref_acc_i[u][f]);
                        dq = sat_s10(ref_acc_q[u][f]);
                        comb_i = comb_i + (di * ref_wi[u][f] + dq * ref_wq[u][f]);
                        comb_q = comb_q + (dq * ref_wi[u][f] - di * ref_wq[u][f]);
                        ref_acc_i[u][f] = 0;
                        ref_acc_q[u][f] = 0;
                    end
                end
                if (ref_chip_cnt == SF - 1) begin
                    si = sat_s16(round_asr3(comb_i));
                    sq = sat_s16(round_asr3(comb_q));
                    exp_sym_i[u] = si;
                    exp_sym_q[u] = sq;
                    hi = hi ^ (si >= 0 ? 1'b1 : 1'b0);
                    hq = hq ^ (sq >= 0 ? 1'b1 : 1'b0);
                end
            end
            if (ref_chip_cnt == SF - 1) begin
                exp_hard_xor = {hi, hq};
                ref_chip_cnt = 0;
            end else begin
                ref_chip_cnt = ref_chip_cnt + 1;
            end

            // Shift golden delay line
            for (d = MAX_DELAY - 1; d > 0; d = d - 1) begin
                ref_del_i[d] = ref_del_i[d - 1];
                ref_del_q[d] = ref_del_q[d - 1];
            end
            ref_del_i[0] = ci;
            ref_del_q[0] = cq;
        end
    endtask

    // Wait for 3-cycle post-dump pipeline (MRC -> grp mux -> out regs) and check all 16 users
    task check_symbol;
        input [127:0] tag;
        integer u;
        begin
            // Cycle 1 after dump: stage1_valid -> MRC updates user sym_out
            @(posedge clk); #1;
            // Cycle 2: stage2_valid -> set rd_user=0 for grp mux
            @(negedge clk); rd_user = 0;
            @(posedge clk); #1;
            // Cycle 3: stage3_valid -> output regs capture user 0 & hard_bits_xor
            @(posedge clk); #1;
            if (out_valid !== 1'b1) begin
                $display("FAIL [%0s]: expected out_valid=1, got %b", tag, out_valid);
                errors = errors + 1;
            end
            if (hard_bits_xor !== exp_hard_xor) begin
                $display("FAIL [%0s]: hard_bits_xor got=%b exp=%b", tag, hard_bits_xor, exp_hard_xor);
                errors = errors + 1;
            end

            // Verify all N_USERS via 2-cycle pipelined readout
            for (u = 0; u < N_USERS; u = u + 1) begin
                @(negedge clk);
                rd_user = u[USER_W-1:0];
                @(posedge clk);
                @(posedge clk);
                #1;
                if ($signed(sym_i_out) !== exp_sym_i[u] || $signed(sym_q_out) !== exp_sym_q[u]) begin
                    $display("FAIL [%0s] user %0d: got=(%0d,%0d) exp=(%0d,%0d)",
                             tag, u, $signed(sym_i_out), $signed(sym_q_out),
                             exp_sym_i[u], exp_sym_q[u]);
                    errors = errors + 1;
                end
            end
        end
    endtask

    integer k, u, f, t, ci_acc, cq_acc, sgn;
    integer sym_i_tx [0:3], sym_q_tx [0:3];
    integer ch_i [0:SF+15], ch_q [0:SF+15];
    integer hi_path [0:3], hq_path [0:3], path_del [0:3];
    integer ri, rq;
    reg [31:0] rpn;

    initial begin
        errors = 0;
        seed   = 32'h1357_2468;

        do_reset();

        // -----------------------------------------------------------------
        // Test 1: Orthogonal Walsh-32 codes across users 0..3 (delay 0)
        // -----------------------------------------------------------------
        cfg_user_pn(0, 32'h0000_0000);
        cfg_user_pn(1, 32'h5555_5555);
        cfg_user_pn(2, 32'h3333_3333);
        cfg_user_pn(3, 32'h0F0F_0F0F);
        for (u = 4; u < N_USERS; u = u + 1)
            cfg_user_pn(u, 32'hA55A_3CC3 ^ (u * 32'h0101_0101));

        for (u = 0; u < N_USERS; u = u + 1) begin
            cfg_user_delays(u, 0, 1, 2, 3);
            cfg_user_weights(u, 16, 0, 0, 0, 0, 0, 0, 0);
        end

        sym_i_tx[0] =  2; sym_q_tx[0] =  2;
        sym_i_tx[1] =  2; sym_q_tx[1] = -2;
        sym_i_tx[2] = -2; sym_q_tx[2] =  2;
        sym_i_tx[3] = -2; sym_q_tx[3] = -2;

        for (k = 0; k < SF; k = k + 1) begin
            ci_acc = 0; cq_acc = 0;
            for (u = 0; u < 4; u = u + 1) begin
                sgn = ref_pn[u][k] ? -1 : 1;
                ci_acc = ci_acc + sgn * sym_i_tx[u];
                cq_acc = cq_acc + sgn * sym_q_tx[u];
            end
            push_chip(ci_acc, cq_acc, (k == 0));
        end
        check_symbol("WALSH_ORTHO");

        for (u = 0; u < 4; u = u + 1) begin
            if (exp_sym_i[u] !== 64 * sym_i_tx[u] || exp_sym_q[u] !== 64 * sym_q_tx[u]) begin
                $display("FAIL [WALSH_ANALYTICAL] user %0d: exp=(%0d,%0d) want=(%0d,%0d)",
                         u, exp_sym_i[u], exp_sym_q[u], 64 * sym_i_tx[u], 64 * sym_q_tx[u]);
                errors = errors + 1;
            end
        end

        // -----------------------------------------------------------------
        // Test 2: Non-consecutive programmable multipath delays {0, 3, 7, 12}
        //         with 4-quadrant QPSK recovery on user 11 (group 1!)
        // -----------------------------------------------------------------
        path_del[0] = 0; path_del[1] = 3; path_del[2] = 7; path_del[3] = 12;
        hi_path[0] =  2; hq_path[0] =  1;
        hi_path[1] = -1; hq_path[1] =  2;
        hi_path[2] =  1; hq_path[2] = -1;
        hi_path[3] = -1; hq_path[3] = -1;

        cfg_user_pn(11, 32'hA5C3_96F0);
        // To align arriving multipath echoes at delays {0, 3, 7, 12} when the latest path
        // arrives at lag 12, finger f taps delay_line[12 - path_del[f]] = {12, 9, 5, 0}!
        cfg_user_delays(11, 12, 9, 5, 0);
        cfg_user_weights(11,
            16*hi_path[0], 16*hq_path[0],
            16*hi_path[1], 16*hq_path[1],
            16*hi_path[2], 16*hq_path[2],
            16*hi_path[3], 16*hq_path[3]);

        for (t = 0; t < 4; t = t + 1) begin
            sym_i_tx[0] = (t == 0 || t == 1) ? 1 : -1;
            sym_q_tx[0] = (t == 0 || t == 2) ? 1 : -1;

            for (k = 0; k < SF + 12; k = k + 1) begin
                ch_i[k] = 0; ch_q[k] = 0;
            end
            for (f = 0; f < N_FINGERS; f = f + 1) begin
                for (k = 0; k < SF; k = k + 1) begin
                    sgn = ref_pn[11][k] ? -1 : 1;
                    ch_i[k + path_del[f]] = ch_i[k + path_del[f]] +
                        sgn * (sym_i_tx[0] * hi_path[f] - sym_q_tx[0] * hq_path[f]);
                    ch_q[k + path_del[f]] = ch_q[k + path_del[f]] +
                        sgn * (sym_i_tx[0] * hq_path[f] + sym_q_tx[0] * hi_path[f]);
                end
            end

            // Flush 12 pre-chips (paths 0..2 arriving before latest path 3 starts)
            for (k = 0; k < 12; k = k + 1) begin
                if (ch_i[k] > 15) ch_i[k] = 15; if (ch_i[k] < -16) ch_i[k] = -16;
                if (ch_q[k] > 15) ch_q[k] = 15; if (ch_q[k] < -16) ch_q[k] = -16;
                push_chip(ch_i[k], ch_q[k], 0);
            end
            // Now stream the SF=32 synchronized chips (sym_sync=1 on k=12)
            for (k = 12; k < 12 + SF; k = k + 1) begin
                if (ch_i[k] > 15) ch_i[k] = 15; if (ch_i[k] < -16) ch_i[k] = -16;
                if (ch_q[k] > 15) ch_q[k] = 15; if (ch_q[k] < -16) ch_q[k] = -16;
                push_chip(ch_i[k], ch_q[k], (k == 12));
            end
            check_symbol("MULTIPATH_DELAY_QPSK");

            if ((exp_sym_i[11] >= 0) !== (sym_i_tx[0] > 0) ||
                (exp_sym_q[11] >= 0) !== (sym_q_tx[0] > 0)) begin
                $display("FAIL [QPSK_SIGN] quad %0d: tx=(%0d,%0d) rx=(%0d,%0d)",
                         t, sym_i_tx[0], sym_q_tx[0], exp_sym_i[11], exp_sym_q[11]);
                errors = errors + 1;
            end
        end

        // -----------------------------------------------------------------
        // Test 3: Extreme saturation (+512 despread -> +511, +-32768 MRC)
        // -----------------------------------------------------------------
        for (u = 0; u < N_USERS; u = u + 1) begin
            cfg_user_pn(u, (u & 1) ? 32'h0000_0000 : 32'hFFFF_FFFF);
            cfg_user_delays(u, 0, 4, 8, 15);
            if ((u & 2) == 0)
                cfg_user_weights(u, 127, 127, 127, 127, 127, 127, 127, 127);
            else
                cfg_user_weights(u, -128, -128, -128, -128, -128, -128, -128, -128);
        end
        for (k = 0; k < 16; k = k + 1) push_chip(-16, -16, 0);
        for (k = 0; k < SF; k = k + 1) push_chip(-16, -16, (k == 0));
        check_symbol("SAT_EXTREME");

        // -----------------------------------------------------------------
        // Test 4: 20 randomized streaming symbols across 16 users w/ random delays
        // -----------------------------------------------------------------
        for (t = 0; t < 20; t = t + 1) begin
            for (u = 0; u < N_USERS; u = u + 1) begin
                rpn = $random(seed);
                cfg_user_pn(u, rpn);
                cfg_user_delays(u,
                    ($random(seed) & 15), ($random(seed) & 15),
                    ($random(seed) & 15), ($random(seed) & 15));
                cfg_user_weights(u,
                    ($random(seed) % 128), ($random(seed) % 128),
                    ($random(seed) % 128), ($random(seed) % 128),
                    ($random(seed) % 128), ($random(seed) % 128),
                    ($random(seed) % 128), ($random(seed) % 128));
            end
            for (k = 0; k < SF; k = k + 1) begin
                ri = ($random(seed) % 16);
                rq = ($random(seed) % 16);
                if (($random(seed) & 1) && ri == -15) ri = -16;
                if (($random(seed) & 1) && rq == -15) rq = -16;
                push_chip(ri, rq, (k == 0));
            end
            check_symbol("RAND_STREAM");
        end

        if (errors == 0)
            $display("PASS");
        else
            $display("FAIL: %0d errors", errors);
        $finish;
    end
endmodule
