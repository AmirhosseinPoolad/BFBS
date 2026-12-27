// Self-checking testbench for emg_prosthetic_dec (N_CH=4, CH_W=2 override).

module tb_emg_prosthetic_dec;
    localparam N_CH    = 4;
    localparam CH_W    = 2;
    localparam N_TAP   = 16;
    localparam LOG_TAP = 4;
    localparam N_GRASP = 3;
    localparam W       = 6;
    localparam LATENCY  = 8 + CH_W;   // 10 cycles from frame_tick posedge to out_valid posedge
    localparam SB_DEPTH = LATENCY + 1; // index 0 = cycle T, index LATENCY = cycle T + LATENCY

    reg                   clk;
    reg                   rst;
    reg                   emg_we;
    reg  [CH_W-1:0]       emg_ch;
    reg  signed [W-1:0]   emg_sample;
    reg                   frame_tick;
    reg                   tpl_we;
    reg  [1:0]            tpl_grasp;
    reg  [LOG_TAP-1:0]    tpl_tap;
    reg  signed [W-1:0]   tpl_val;
    reg                   thresh_we;
    reg  [15:0]           thresh_val;
    reg  [CH_W-1:0]       rd_ch;

    wire                  out_valid;
    wire [1:0]            global_grasp;
    wire [15:0]           global_peak_force;
    wire [CH_W:0]         active_cnt;
    wire [15:0]           rd_g0;
    wire [15:0]           rd_g1;
    wire [15:0]           rd_g2;
    wire                  rd_active;

    emg_prosthetic_dec #(
        .N_CH    (N_CH),
        .CH_W    (CH_W),
        .N_TAP   (N_TAP),
        .LOG_TAP (LOG_TAP),
        .N_GRASP (N_GRASP),
        .W       (W)
    ) dut (
        .clk               (clk),
        .rst               (rst),
        .emg_we            (emg_we),
        .emg_ch            (emg_ch),
        .emg_sample        (emg_sample),
        .frame_tick        (frame_tick),
        .tpl_we            (tpl_we),
        .tpl_grasp         (tpl_grasp),
        .tpl_tap           (tpl_tap),
        .tpl_val           (tpl_val),
        .thresh_we         (thresh_we),
        .thresh_val        (thresh_val),
        .rd_ch             (rd_ch),
        .out_valid         (out_valid),
        .global_grasp      (global_grasp),
        .global_peak_force (global_peak_force),
        .active_cnt        (active_cnt),
        .rd_g0             (rd_g0),
        .rd_g1             (rd_g1),
        .rd_g2             (rd_g2),
        .rd_active         (rd_active)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // -------------------------------------------------------------------------
    // Golden reference model state
    // -------------------------------------------------------------------------
    integer g_stage [0:N_CH-1];
    integer g_sr    [0:N_CH-1][0:N_TAP-1];
    integer g_tpl   [0:N_GRASP-1][0:N_TAP-1];
    integer g_thresh;

    // Pipeline scoreboard (depth SB_DEPTH: index 0 = cycle T, index LATENCY = cycle T+LATENCY)
    reg         sb_valid  [0:SB_DEPTH-1];
    reg  [1:0]  sb_grasp  [0:SB_DEPTH-1];
    reg  [15:0] sb_peak   [0:SB_DEPTH-1];
    reg  [CH_W:0] sb_acnt [0:SB_DEPTH-1];
    reg  [15:0] sb_rd_g0  [0:SB_DEPTH-1];
    reg  [15:0] sb_rd_g1  [0:SB_DEPTH-1];
    reg  [15:0] sb_rd_g2  [0:SB_DEPTH-1];
    reg         sb_rd_act [0:SB_DEPTH-1];

    integer errors;
    integer checks;
    integer rng_seed;

    function integer abs_int;
        input integer x;
        begin
            abs_int = (x < 0) ? -x : x;
        end
    endfunction

    // Deterministic 32-bit LCG -> signed 6-bit [-32, +31]
    function signed [W-1:0] rand_s6;
        input integer unused;
        reg [31:0] nxt;
        begin
            nxt = rng_seed * 1103515245 + 12345;
            rng_seed = nxt;
            rand_s6 = $signed(nxt[21:16]);
        end
    endfunction

    function [15:0] rand_u16;
        input integer unused;
        reg [31:0] nxt;
        begin
            nxt = rng_seed * 1103515245 + 12345;
            rng_seed = nxt;
            rand_u16 = nxt[27:12];
        end
    endfunction

    // Compute exact golden outputs from current g_sr, g_tpl, g_thresh and rd_sel
    task compute_golden;
        input  integer    rd_sel;
        output [1:0]      exp_grasp;
        output [15:0]     exp_peak;
        output [CH_W:0]   exp_acnt;
        output [15:0]     exp_g0;
        output [15:0]     exp_g1;
        output [15:0]     exp_g2;
        output            exp_ract;

        integer c, g, t;
        integer acc, env_val;
        integer env_mat [0:N_CH-1][0:N_GRASP-1];
        integer tot [0:N_GRASP-1];
        integer ch_best, ch_act;
        integer pk, ac;
        begin
            tot[0] = 0; tot[1] = 0; tot[2] = 0;
            pk = 0;
            ac = 0;
            for (c = 0; c < N_CH; c = c + 1) begin
                for (g = 0; g < N_GRASP; g = g + 1) begin
                    acc = 0;
                    for (t = 0; t < N_TAP; t = t + 1) begin
                        acc = acc + (g_sr[c][t] * g_tpl[g][t]);
                    end
                    env_val = abs_int(acc);
                    env_mat[c][g] = env_val;
                    tot[g] = tot[g] + env_val;
                end
                ch_best = env_mat[c][0];
                if (env_mat[c][1] > ch_best) ch_best = env_mat[c][1];
                if (env_mat[c][2] > ch_best) ch_best = env_mat[c][2];
                if (ch_best > pk) pk = ch_best;
                ch_act = (ch_best >= g_thresh) ? 1 : 0;
                ac = ac + ch_act;
                if (c == rd_sel) begin
                    exp_g0   = env_mat[c][0][15:0];
                    exp_g1   = env_mat[c][1][15:0];
                    exp_g2   = env_mat[c][2][15:0];
                    exp_ract = ch_act[0];
                end
            end

            if ((tot[0] >= tot[1]) && (tot[0] >= tot[2]))
                exp_grasp = 2'd0;
            else if (tot[1] >= tot[2])
                exp_grasp = 2'd1;
            else
                exp_grasp = 2'd2;

            exp_peak = pk[15:0];
            exp_acnt = ac[CH_W:0];
        end
    endtask

    // Step one clock cycle, advance golden model & scoreboard, verify outputs
    task step_cycle;
        input check_outputs;
        integer c, t, i;
        reg [1:0]    e_grasp;
        reg [15:0]   e_peak;
        reg [CH_W:0] e_acnt;
        reg [15:0]   e_g0, e_g1, e_g2;
        reg          e_ract;
        reg          cur_v;
        reg [CH_W-1:0] cur_rd;
        begin
            // Snapshot inputs before posedge
            cur_v  = frame_tick;
            cur_rd = rd_ch;

            // Update golden state on posedge (exact RTL semantics)
            @(posedge clk);
            if (rst) begin
                for (c = 0; c < N_CH; c = c + 1) begin
                    g_stage[c] = 0;
                    for (t = 0; t < N_TAP; t = t + 1) g_sr[c][t] = 0;
                end
                for (c = 0; c < N_GRASP; c = c + 1)
                    for (t = 0; t < N_TAP; t = t + 1) g_tpl[c][t] = 0;
                g_thresh = 0;
                for (i = 0; i < SB_DEPTH; i = i + 1) begin
                    sb_valid[i]  = 1'b0;
                    sb_grasp[i]  = 2'd0;
                    sb_peak[i]   = 16'd0;
                    sb_acnt[i]   = {(CH_W+1){1'b0}};
                    sb_rd_g0[i]  = 16'd0;
                    sb_rd_g1[i]  = 16'd0;
                    sb_rd_g2[i]  = 16'd0;
                    sb_rd_act[i] = 1'b0;
                end
            end else begin
                // Shift registers read OLD g_stage[c] when frame_tick=1
                if (frame_tick) begin
                    for (c = 0; c < N_CH; c = c + 1) begin
                        for (t = N_TAP - 1; t > 0; t = t - 1)
                            g_sr[c][t] = g_sr[c][t-1];
                        g_sr[c][0] = g_stage[c];
                    end
                end
                if (emg_we) begin
                    g_stage[emg_ch] = $signed(emg_sample);
                end
                if (tpl_we && (tpl_grasp < N_GRASP)) begin
                    g_tpl[tpl_grasp][tpl_tap] = $signed(tpl_val);
                end
                if (thresh_we) begin
                    g_thresh = thresh_val;
                end

                // Compute golden result for current state & rd_ch
                compute_golden(cur_rd, e_grasp, e_peak, e_acnt, e_g0, e_g1, e_g2, e_ract);

                // Shift scoreboard
                for (i = SB_DEPTH - 1; i > 0; i = i - 1) begin
                    sb_valid[i]  = sb_valid[i-1];
                    sb_grasp[i]  = sb_grasp[i-1];
                    sb_peak[i]   = sb_peak[i-1];
                    sb_acnt[i]   = sb_acnt[i-1];
                    sb_rd_g0[i]  = sb_rd_g0[i-1];
                    sb_rd_g1[i]  = sb_rd_g1[i-1];
                    sb_rd_g2[i]  = sb_rd_g2[i-1];
                    sb_rd_act[i] = sb_rd_act[i-1];
                end
                sb_valid[0]  = cur_v;
                sb_grasp[0]  = e_grasp;
                sb_peak[0]   = e_peak;
                sb_acnt[0]   = e_acnt;
                sb_rd_g0[0]  = e_g0;
                sb_rd_g1[0]  = e_g1;
                sb_rd_g2[0]  = e_g2;
                sb_rd_act[0] = e_ract;
            end

            // Wait for NBA updates to settle, then check outputs
            #1;
            if (check_outputs && !rst) begin
                if (out_valid !== sb_valid[LATENCY]) begin
                    $display("FAIL @%0t: out_valid=%b expected=%b",
                             $time, out_valid, sb_valid[LATENCY]);
                    errors = errors + 1;
                end
                if (sb_valid[LATENCY]) begin
                    checks = checks + 1;
                    if (global_grasp !== sb_grasp[LATENCY] ||
                        global_peak_force !== sb_peak[LATENCY] ||
                        active_cnt !== sb_acnt[LATENCY] ||
                        rd_g0 !== sb_rd_g0[LATENCY] ||
                        rd_g1 !== sb_rd_g1[LATENCY] ||
                        rd_g2 !== sb_rd_g2[LATENCY] ||
                        rd_active !== sb_rd_act[LATENCY]) begin
                        $display("FAIL @%0t: got grasp=%0d peak=%0d acnt=%0d rd=(%0d,%0d,%0d,act=%b) | exp grasp=%0d peak=%0d acnt=%0d rd=(%0d,%0d,%0d,act=%b)",
                                 $time,
                                 global_grasp, global_peak_force, active_cnt,
                                 rd_g0, rd_g1, rd_g2, rd_active,
                                 sb_grasp[LATENCY], sb_peak[LATENCY], sb_acnt[LATENCY],
                                 sb_rd_g0[LATENCY], sb_rd_g1[LATENCY], sb_rd_g2[LATENCY],
                                 sb_rd_act[LATENCY]);
                        errors = errors + 1;
                    end
                end
            end
        end
    endtask

    task clear_inputs;
        begin
            emg_we     = 1'b0;
            emg_ch     = {CH_W{1'b0}};
            emg_sample = {W{1'b0}};
            frame_tick = 1'b0;
            tpl_we     = 1'b0;
            tpl_grasp  = 2'd0;
            tpl_tap    = {LOG_TAP{1'b0}};
            tpl_val    = {W{1'b0}};
            thresh_we  = 1'b0;
            thresh_val = 16'd0;
        end
    endtask

    task do_reset;
        integer i;
        begin
            clear_inputs();
            rd_ch = {CH_W{1'b0}};
            rst   = 1'b1;
            for (i = 0; i < 4; i = i + 1) step_cycle(1'b0);
            if (out_valid !== 1'b0 || global_grasp !== 2'd0 ||
                global_peak_force !== 16'd0 || active_cnt !== 0 ||
                rd_g0 !== 16'd0 || rd_g1 !== 16'd0 || rd_g2 !== 16'd0 ||
                rd_active !== 1'b0) begin
                $display("FAIL: non-zero outputs during reset");
                errors = errors + 1;
            end
            rst   = 1'b0;
            step_cycle(1'b0);
            if (out_valid !== 1'b0) begin
                $display("FAIL: out_valid asserted immediately after reset");
                errors = errors + 1;
            end
        end
    endtask

    task write_tpl;
        input [1:0]          grasp_i;
        input [LOG_TAP-1:0]  tap_i;
        input signed [W-1:0] val_i;
        begin
            clear_inputs();
            tpl_we    = 1'b1;
            tpl_grasp = grasp_i;
            tpl_tap   = tap_i;
            tpl_val   = val_i;
            step_cycle(1'b0);
            clear_inputs();
        end
    endtask

    task write_thresh;
        input [15:0] val_i;
        begin
            clear_inputs();
            thresh_we  = 1'b1;
            thresh_val = val_i;
            step_cycle(1'b0);
            clear_inputs();
        end
    endtask

    task write_emg;
        input [CH_W-1:0]     ch_i;
        input signed [W-1:0] val_i;
        begin
            clear_inputs();
            emg_we     = 1'b1;
            emg_ch     = ch_i;
            emg_sample = val_i;
            step_cycle(1'b0);
            clear_inputs();
        end
    endtask

    // Pulse frame_tick with rd_ch, wait LATENCY cycles, and check all channels
    task tick_and_verify_all_ch;
        integer c, i;
        reg [1:0]    e_grasp;
        reg [15:0]   e_peak;
        reg [CH_W:0] e_acnt;
        reg [15:0]   e_g0, e_g1, e_g2;
        reg          e_ract;
        begin
            clear_inputs();
            rd_ch      = 0;
            frame_tick = 1'b1;
            step_cycle(1'b1);
            frame_tick = 1'b0;

            // Sweep rd_ch = 1, 2, 3 on subsequent cycles while pipeline drains
            for (i = 1; i <= LATENCY; i = i + 1) begin
                if (i < N_CH) rd_ch = i[CH_W-1:0];
                step_cycle(1'b1);
            end

            // Verify remaining rd_ch sweeps (cycles LATENCY+1 .. LATENCY+N_CH-1)
            for (c = 1; c < N_CH; c = c + 1) begin
                step_cycle(1'b1);
                compute_golden(c, e_grasp, e_peak, e_acnt, e_g0, e_g1, e_g2, e_ract);
                checks = checks + 1;
                if (rd_g0 !== e_g0 || rd_g1 !== e_g1 || rd_g2 !== e_g2 || rd_active !== e_ract) begin
                    $display("FAIL @%0t: stationary rd_ch=%0d got (%0d,%0d,%0d,act=%b) exp (%0d,%0d,%0d,act=%b)",
                             $time, c, rd_g0, rd_g1, rd_g2, rd_active, e_g0, e_g1, e_g2, e_ract);
                    errors = errors + 1;
                end
            end
        end
    endtask

    integer trial, t_idx, c_idx, g_idx;
    integer cyc;
    reg [15:0] test_thresh [0:4];

    initial begin
        errors   = 0;
        checks   = 0;
        rng_seed = 32'h1357_2468;

        // =====================================================================
        // Test 1: Shift-register tap ordering & impulse response
        // =====================================================================
        do_reset();
        for (t_idx = 0; t_idx < N_TAP; t_idx = t_idx + 1) begin
            write_tpl(2'd0, t_idx[LOG_TAP-1:0], t_idx + 1);              // 1..16
            write_tpl(2'd1, t_idx[LOG_TAP-1:0], 16 - t_idx);             // 16..1
            write_tpl(2'd2, t_idx[LOG_TAP-1:0], (t_idx % 2 == 0) ? 5 : -5);
        end
        // Out-of-range grasp=3 write must be safely ignored
        write_tpl(2'd3, 4'd0, 6'sd15);
        write_thresh(16'd50);

        // Load impulse: ch0=+10, ch1=-10, ch2=+1, ch3=0
        write_emg(2'd0,  6'sd10);
        write_emg(2'd1, -6'sd10);
        write_emg(2'd2,  6'sd1);
        write_emg(2'd3,  6'sd0);
        tick_and_verify_all_ch();

        // Shift 16 zero frames so impulse walks taps 1..15 and exits at 16
        write_emg(2'd0, 6'sd0);
        write_emg(2'd1, 6'sd0);
        write_emg(2'd2, 6'sd0);
        write_emg(2'd3, 6'sd0);
        for (t_idx = 0; t_idx < N_TAP; t_idx = t_idx + 1) begin
            tick_and_verify_all_ch();
        end

        // =====================================================================
        // Test 2: Extremal positive/negative matched filtering & rectification
        // =====================================================================
        do_reset();
        for (t_idx = 0; t_idx < N_TAP; t_idx = t_idx + 1) begin
            write_tpl(2'd0, t_idx[LOG_TAP-1:0],  6'sd31); // with -32 -> -15872 -> |15872|
            write_tpl(2'd1, t_idx[LOG_TAP-1:0], -6'sd32); // with -32 -> +16384 -> |16384|
            write_tpl(2'd2, t_idx[LOG_TAP-1:0], (t_idx < 8) ? 6'sd20 : -6'sd20);
        end
        write_thresh(16'd15872);

        write_emg(2'd0, -6'sd32);
        write_emg(2'd1,  6'sd31);
        write_emg(2'd2, -6'sd15);
        write_emg(2'd3,  6'sd0);
        for (t_idx = 0; t_idx < N_TAP; t_idx = t_idx + 1) begin
            clear_inputs();
            frame_tick = 1'b1;
            step_cycle(1'b0);
        end
        // Drain & verify exact max rectified scores
        tick_and_verify_all_ch();

        // =====================================================================
        // Test 3: Threshold boundary & active_cnt flags (0, 1, 2, 3, 4)
        // =====================================================================
        do_reset();
        for (t_idx = 0; t_idx < N_TAP; t_idx = t_idx + 1) begin
            write_tpl(2'd0, t_idx[LOG_TAP-1:0], 6'sd1);
            write_tpl(2'd1, t_idx[LOG_TAP-1:0], 6'sd0);
            write_tpl(2'd2, t_idx[LOG_TAP-1:0], 6'sd0);
        end
        // Fill 16 taps: ch0 -> |16*10|=160, ch1 -> |-16*20|=320, ch2 -> |16*5|=80, ch3 -> |16*30|=480
        write_emg(2'd0,  6'sd10);
        write_emg(2'd1, -6'sd20);
        write_emg(2'd2,  6'sd5);
        write_emg(2'd3, -6'sd30);
        for (t_idx = 0; t_idx < N_TAP; t_idx = t_idx + 1) begin
            clear_inputs();
            frame_tick = 1'b1;
            step_cycle(1'b0);
        end
        test_thresh[0] = 16'd80;   // all 4 active
        test_thresh[1] = 16'd81;   // 3 active
        test_thresh[2] = 16'd161;  // 2 active
        test_thresh[3] = 16'd480;  // 1 active (exact ==)
        test_thresh[4] = 16'd481;  // 0 active
        for (t_idx = 0; t_idx < 5; t_idx = t_idx + 1) begin
            write_thresh(test_thresh[t_idx]);
            // Flush pipeline after thresh change before checking
            for (cyc = 0; cyc < LATENCY; cyc = cyc + 1) step_cycle(1'b0);
            tick_and_verify_all_ch();
        end

        // =====================================================================
        // Test 4: Global grasp winner tie-breaking (0 < 1 < 2) & peak vs total
        // =====================================================================
        do_reset();
        write_thresh(16'd10);
        // 4a: 3-way tie (all templates = 1 on tap 0) -> grasp 0
        write_tpl(2'd0, 4'd0,  6'sd10);
        write_tpl(2'd1, 4'd0, -6'sd10);
        write_tpl(2'd2, 4'd0,  6'sd10);
        write_emg(2'd0, 6'sd5);
        write_emg(2'd1, 6'sd0);
        write_emg(2'd2, 6'sd0);
        write_emg(2'd3, 6'sd0);
        tick_and_verify_all_ch();

        // 4b: 2-way tie g1 == g2 > g0 -> grasp 1
        do_reset();
        write_tpl(2'd0, 4'd0, 6'sd4);
        write_tpl(2'd1, 4'd0, 6'sd9);
        write_tpl(2'd2, 4'd0, -6'sd9);
        write_emg(2'd0, 6'sd7);
        tick_and_verify_all_ch();

        // 4c: 2-way tie g0 == g2 > g1 -> grasp 0
        do_reset();
        write_tpl(2'd0, 4'd0, 6'sd11);
        write_tpl(2'd1, 4'd0, 6'sd3);
        write_tpl(2'd2, 4'd0, 6'sd11);
        write_emg(2'd2, -6'sd8);
        tick_and_verify_all_ch();

        // 4d: Clear winner g2 > g1, g0 -> grasp 2
        do_reset();
        write_tpl(2'd0, 4'd0, 6'sd2);
        write_tpl(2'd1, 4'd0, 6'sd5);
        write_tpl(2'd2, 4'd0, -6'sd12);
        write_emg(2'd3, 6'sd6);
        tick_and_verify_all_ch();

        // 4e: Peak electrode favors g2 (tap 0 vs tap 1), global total favors g1
        //     ch0 has impulse at tap 0 -> g2=30*20=600 (peak!), g1=0
        //     ch1,ch2,ch3 have impulse at tap 1 -> each g1=25*10=250 (total=750 > 600!)
        do_reset();
        write_tpl(2'd0, 4'd0, 6'sd1);
        write_tpl(2'd1, 4'd1, 6'sd25);
        write_tpl(2'd2, 4'd0, 6'sd30);
        write_emg(2'd0, 6'sd0);
        write_emg(2'd1, 6'sd10);
        write_emg(2'd2, 6'sd10);
        write_emg(2'd3, 6'sd10);
        clear_inputs(); frame_tick = 1'b1; step_cycle(1'b0); // shifts into tap 0
        write_emg(2'd0, 6'sd20);
        write_emg(2'd1, 6'sd0);
        write_emg(2'd2, 6'sd0);
        write_emg(2'd3, 6'sd0);
        for (cyc = 0; cyc < LATENCY; cyc = cyc + 1) step_cycle(1'b0);
        tick_and_verify_all_ch(); // ch1..3 now at tap 1 (g1=750), ch0 at tap 0 (g2=600)

        // =====================================================================
        // Test 5: Back-to-back streaming ticks (frame_tick=1 for 20 cycles)
        // =====================================================================
        do_reset();
        for (g_idx = 0; g_idx < N_GRASP; g_idx = g_idx + 1)
            for (t_idx = 0; t_idx < N_TAP; t_idx = t_idx + 1)
                write_tpl(g_idx[1:0], t_idx[LOG_TAP-1:0], rand_s6(0));
        write_thresh(16'd400);
        for (cyc = 0; cyc < LATENCY; cyc = cyc + 1) step_cycle(1'b0);

        for (cyc = 0; cyc < 20; cyc = cyc + 1) begin
            clear_inputs();
            frame_tick = 1'b1;
            emg_we     = 1'b1;
            emg_ch     = cyc[CH_W-1:0];
            emg_sample = rand_s6(0);
            rd_ch      = (cyc + 1) & ((1 << CH_W) - 1);
            step_cycle(1'b1);
        end
        // Drain streaming pipeline
        clear_inputs();
        for (cyc = 0; cyc < LATENCY + 2; cyc = cyc + 1) begin
            step_cycle(1'b1);
        end

        // =====================================================================
        // Test 6: 15 randomized full-frame trials against golden model
        // =====================================================================
        for (trial = 0; trial < 15; trial = trial + 1) begin
            do_reset();
            for (g_idx = 0; g_idx < N_GRASP; g_idx = g_idx + 1)
                for (t_idx = 0; t_idx < N_TAP; t_idx = t_idx + 1)
                    write_tpl(g_idx[1:0], t_idx[LOG_TAP-1:0], rand_s6(0));
            write_thresh(rand_u16(0) & 16'h1FFF);

            // Stream 16 full frames (load all 4 channels then tick)
            for (t_idx = 0; t_idx < N_TAP; t_idx = t_idx + 1) begin
                for (c_idx = 0; c_idx < N_CH; c_idx = c_idx + 1) begin
                    write_emg(c_idx[CH_W-1:0], rand_s6(0));
                end
                if (t_idx < N_TAP - 1) begin
                    clear_inputs();
                    frame_tick = 1'b1;
                    step_cycle(1'b0);
                end else begin
                    // Drain stale pipeline before checking final frame
                    for (cyc = 0; cyc < LATENCY; cyc = cyc + 1) step_cycle(1'b0);
                    tick_and_verify_all_ch();
                end
            end
        end

        if (errors == 0) begin
            $display("PASS (%0d checks verified)", checks);
        end else begin
            $display("FAIL (%0d errors out of %0d checks)", errors, checks);
        end
        $finish;
    end
endmodule
