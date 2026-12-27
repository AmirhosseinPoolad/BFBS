module tb_mri_coil_combine;
    localparam N_COIL  = 16;
    localparam COIL_W  = 4;
    localparam N_VCOIL = 16;
    localparam VCOIL_W = 4;
    localparam N_TAP   = 8;
    localparam TAP_W   = 3;
    localparam W       = 6;
    localparam OUT_W   = 10;
    localparam PEAK_W  = OUT_W + 1;
    localparam MAX_OUT = (1 << (OUT_W - 1)) - 1;  // +511
    localparam MIN_OUT = -(1 << (OUT_W - 1));     // -512
    localparam N_XP    = N_VCOIL * N_TAP;         // 128

    reg                    clk;
    reg                    rst;
    reg                    rx_we;
    reg  [COIL_W-1:0]      rx_coil;
    reg  signed [W-1:0]    rx_i_in;
    reg  signed [W-1:0]    rx_q_in;
    reg                    cfg_we;
    reg  [VCOIL_W-1:0]     cfg_vcoil;
    reg  [TAP_W-1:0]       cfg_tap;
    reg  [COIL_W-1:0]      cfg_src;
    reg  signed [W-1:0]    cfg_si;
    reg  signed [W-1:0]    cfg_sq;
    reg                    cfg_en;
    reg                    voxel_strobe;
    reg                    peak_clear;
    reg  [VCOIL_W-1:0]     rd_vcoil;

    wire signed [OUT_W-1:0] rd_vc_i;
    wire signed [OUT_W-1:0] rd_vc_q;
    wire [PEAK_W-1:0]       rd_vc_peak;
    wire                    rd_vc_clip;
    wire                    any_clip;
    wire                    out_valid;

    mri_coil_combine #(
        .N_COIL  (N_COIL),
        .COIL_W  (COIL_W),
        .N_VCOIL (N_VCOIL),
        .VCOIL_W (VCOIL_W),
        .N_TAP   (N_TAP),
        .TAP_W   (TAP_W),
        .W       (W),
        .OUT_W   (OUT_W)
    ) dut (
        .clk          (clk),
        .rst          (rst),
        .rx_we        (rx_we),
        .rx_coil      (rx_coil),
        .rx_i_in      (rx_i_in),
        .rx_q_in      (rx_q_in),
        .cfg_we       (cfg_we),
        .cfg_vcoil    (cfg_vcoil),
        .cfg_tap      (cfg_tap),
        .cfg_src      (cfg_src),
        .cfg_si       (cfg_si),
        .cfg_sq       (cfg_sq),
        .cfg_en       (cfg_en),
        .voxel_strobe (voxel_strobe),
        .peak_clear   (peak_clear),
        .rd_vcoil     (rd_vcoil),
        .rd_vc_i      (rd_vc_i),
        .rd_vc_q      (rd_vc_q),
        .rd_vc_peak   (rd_vc_peak),
        .rd_vc_clip   (rd_vc_clip),
        .any_clip     (any_clip),
        .out_valid    (out_valid)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // -------------------------------------------------------------------------
    // Cycle-accurate integer golden model
    // -------------------------------------------------------------------------
    integer g_rx_i [0:N_COIL-1];
    integer g_rx_q [0:N_COIL-1];

    integer g_src  [0:N_XP-1];
    integer g_si   [0:N_XP-1];
    integer g_sq   [0:N_XP-1];
    integer g_en   [0:N_XP-1];

    integer g_s1_i  [0:N_XP-1];
    integer g_s1_q  [0:N_XP-1];
    integer g_s1_si [0:N_XP-1];
    integer g_s1_sq [0:N_XP-1];
    reg     g_v_s1;

    integer g_s2_sum_i [0:N_VCOIL-1];
    integer g_s2_sum_q [0:N_VCOIL-1];
    reg     g_v_s2;

    integer g_vc_i    [0:N_VCOIL-1];
    integer g_vc_q    [0:N_VCOIL-1];
    integer g_vc_peak [0:N_VCOIL-1];
    reg     g_vc_clip [0:N_VCOIL-1];
    reg     g_any_clip;
    reg     g_out_valid;

    integer g_rd_i;
    integer g_rd_q;
    integer g_rd_peak;
    reg     g_rd_clip;

    // Next-state temporaries for NBA-faithful golden step
    integer n_rx_i [0:N_COIL-1];
    integer n_rx_q [0:N_COIL-1];
    integer n_src  [0:N_XP-1];
    integer n_si   [0:N_XP-1];
    integer n_sq   [0:N_XP-1];
    integer n_en   [0:N_XP-1];
    integer n_s1_i  [0:N_XP-1];
    integer n_s1_q  [0:N_XP-1];
    integer n_s1_si [0:N_XP-1];
    integer n_s1_sq [0:N_XP-1];
    reg     n_v_s1;
    integer n_s2_sum_i [0:N_VCOIL-1];
    integer n_s2_sum_q [0:N_VCOIL-1];
    reg     n_v_s2;
    integer n_vc_i    [0:N_VCOIL-1];
    integer n_vc_q    [0:N_VCOIL-1];
    integer n_vc_peak [0:N_VCOIL-1];
    reg     n_vc_clip [0:N_VCOIL-1];
    reg     n_any_clip;
    reg     n_out_valid;
    integer n_rd_i;
    integer n_rd_q;
    integer n_rd_peak;
    reg     n_rd_clip;

    integer cycle_cnt;
    integer err_cnt;
    reg [31:0] prng_state;

    function [31:0] next_rand;
        input [31:0] s;
        begin
            next_rand = (s * 32'd1664525) + 32'd1013904223;
        end
    endfunction

    function integer rand_s6;
        input [31:0] r;
        integer val;
        begin
            val = r[29:24];
            if (val >= 32)
                rand_s6 = val - 64;
            else
                rand_s6 = val;
        end
    endfunction

    task golden_step_and_check;
        integer ii, vv, tt, idx;
        integer si_acc, sq_acc;
        integer sat_i, sat_q;
        integer abs_i, abs_q, env;
        reg     clip_v;
        reg     any_c;
        begin
            // Compute next state from pre-posedge state & inputs
            if (rst) begin
                for (ii = 0; ii < N_COIL; ii = ii + 1) begin
                    n_rx_i[ii] = 0;
                    n_rx_q[ii] = 0;
                end
                for (idx = 0; idx < N_XP; idx = idx + 1) begin
                    n_src[idx]   = 0;
                    n_si[idx]    = 0;
                    n_sq[idx]    = 0;
                    n_en[idx]    = 0;
                    n_s1_i[idx]  = 0;
                    n_s1_q[idx]  = 0;
                    n_s1_si[idx] = g_si[idx];
                    n_s1_sq[idx] = g_sq[idx];
                end
                n_v_s1      = 1'b0;
                n_v_s2      = 1'b0;
                n_out_valid = 1'b0;
                for (vv = 0; vv < N_VCOIL; vv = vv + 1) begin
                    n_s2_sum_i[vv] = 0;
                    n_s2_sum_q[vv] = 0;
                    n_vc_i[vv]     = 0;
                    n_vc_q[vv]     = 0;
                    n_vc_peak[vv]  = 0;
                    n_vc_clip[vv]  = 1'b0;
                end
                n_any_clip = 1'b0;
                n_rd_i     = 0;
                n_rd_q     = 0;
                n_rd_peak  = 0;
                n_rd_clip  = 1'b0;
            end else begin
                // Readout captures pre-posedge vc_*
                n_rd_i    = g_vc_i[rd_vcoil];
                n_rd_q    = g_vc_q[rd_vcoil];
                n_rd_peak = g_vc_peak[rd_vcoil];
                n_rd_clip = g_vc_clip[rd_vcoil];

                // Stage 3 commit
                any_c = 1'b0;
                for (vv = 0; vv < N_VCOIL; vv = vv + 1) begin
                    sat_i  = g_s2_sum_i[vv];
                    sat_q  = g_s2_sum_q[vv];
                    clip_v = 1'b0;
                    if (sat_i > MAX_OUT) begin
                        sat_i  = MAX_OUT;
                        clip_v = 1'b1;
                    end else if (sat_i < MIN_OUT) begin
                        sat_i  = MIN_OUT;
                        clip_v = 1'b1;
                    end
                    if (sat_q > MAX_OUT) begin
                        sat_q  = MAX_OUT;
                        clip_v = 1'b1;
                    end else if (sat_q < MIN_OUT) begin
                        sat_q  = MIN_OUT;
                        clip_v = 1'b1;
                    end
                    if (clip_v)
                        any_c = 1'b1;

                    abs_i = (sat_i < 0) ? -sat_i : sat_i;
                    abs_q = (sat_q < 0) ? -sat_q : sat_q;
                    env   = abs_i + abs_q;

                    if (g_v_s2) begin
                        n_vc_i[vv]    = sat_i;
                        n_vc_q[vv]    = sat_q;
                        n_vc_clip[vv] = clip_v;
                    end else begin
                        n_vc_i[vv]    = g_vc_i[vv];
                        n_vc_q[vv]    = g_vc_q[vv];
                        n_vc_clip[vv] = g_vc_clip[vv];
                    end

                    if (peak_clear) begin
                        n_vc_peak[vv] = g_v_s2 ? env : 0;
                    end else if (g_v_s2 && (env > g_vc_peak[vv])) begin
                        n_vc_peak[vv] = env;
                    end else begin
                        n_vc_peak[vv] = g_vc_peak[vv];
                    end
                end
                n_any_clip  = g_v_s2 ? any_c : g_any_clip;
                n_out_valid = g_v_s2;

                // Stage 2: multiply + accumulate
                for (vv = 0; vv < N_VCOIL; vv = vv + 1) begin
                    si_acc = 0;
                    sq_acc = 0;
                    for (tt = 0; tt < N_TAP; tt = tt + 1) begin
                        idx = vv * N_TAP + tt;
                        si_acc = si_acc + (g_s1_i[idx] * g_s1_si[idx]);
                        sq_acc = sq_acc + (g_s1_q[idx] * g_s1_sq[idx]);
                    end
                    n_s2_sum_i[vv] = si_acc;
                    n_s2_sum_q[vv] = sq_acc;
                end
                n_v_s2 = g_v_s1;

                // Stage 1: mux + enable gating + weight capture
                for (idx = 0; idx < N_XP; idx = idx + 1) begin
                    n_s1_i[idx]  = g_en[idx] ? g_rx_i[g_src[idx]] : 0;
                    n_s1_q[idx]  = g_en[idx] ? g_rx_q[g_src[idx]] : 0;
                    n_s1_si[idx] = g_si[idx];
                    n_s1_sq[idx] = g_sq[idx];
                end
                n_v_s1 = voxel_strobe;

                // RX and Config register updates
                for (ii = 0; ii < N_COIL; ii = ii + 1) begin
                    n_rx_i[ii] = g_rx_i[ii];
                    n_rx_q[ii] = g_rx_q[ii];
                end
                if (rx_we) begin
                    n_rx_i[rx_coil] = rx_i_in;
                    n_rx_q[rx_coil] = rx_q_in;
                end

                for (idx = 0; idx < N_XP; idx = idx + 1) begin
                    n_src[idx] = g_src[idx];
                    n_si[idx]  = g_si[idx];
                    n_sq[idx]  = g_sq[idx];
                    n_en[idx]  = g_en[idx];
                end
                if (cfg_we) begin
                    idx = cfg_vcoil * N_TAP + cfg_tap;
                    n_src[idx] = cfg_src;
                    n_si[idx]  = cfg_si;
                    n_sq[idx]  = cfg_sq;
                    n_en[idx]  = cfg_en;
                end
            end

            // Advance clock edge
            @(posedge clk);
            #1;
            cycle_cnt = cycle_cnt + 1;

            // Commit golden state
            for (ii = 0; ii < N_COIL; ii = ii + 1) begin
                g_rx_i[ii] = n_rx_i[ii];
                g_rx_q[ii] = n_rx_q[ii];
            end
            for (idx = 0; idx < N_XP; idx = idx + 1) begin
                g_src[idx]   = n_src[idx];
                g_si[idx]    = n_si[idx];
                g_sq[idx]    = n_sq[idx];
                g_en[idx]    = n_en[idx];
                g_s1_i[idx]  = n_s1_i[idx];
                g_s1_q[idx]  = n_s1_q[idx];
                g_s1_si[idx] = n_s1_si[idx];
                g_s1_sq[idx] = n_s1_sq[idx];
            end
            g_v_s1      = n_v_s1;
            g_v_s2      = n_v_s2;
            g_out_valid = n_out_valid;
            for (vv = 0; vv < N_VCOIL; vv = vv + 1) begin
                g_s2_sum_i[vv] = n_s2_sum_i[vv];
                g_s2_sum_q[vv] = n_s2_sum_q[vv];
                g_vc_i[vv]     = n_vc_i[vv];
                g_vc_q[vv]     = n_vc_q[vv];
                g_vc_peak[vv]  = n_vc_peak[vv];
                g_vc_clip[vv]  = n_vc_clip[vv];
            end
            g_any_clip = n_any_clip;
            g_rd_i     = n_rd_i;
            g_rd_q     = n_rd_q;
            g_rd_peak  = n_rd_peak;
            g_rd_clip  = n_rd_clip;

            // Strict cycle-by-cycle check against DUT outputs (using !== to catch X/Z)
            if (out_valid !== g_out_valid) begin
                $display("FAIL cycle=%0d: out_valid got=%b exp=%b", cycle_cnt, out_valid, g_out_valid);
                err_cnt = err_cnt + 1;
            end
            if (any_clip !== g_any_clip) begin
                $display("FAIL cycle=%0d: any_clip got=%b exp=%b", cycle_cnt, any_clip, g_any_clip);
                err_cnt = err_cnt + 1;
            end
            if (rd_vc_i !== g_rd_i[OUT_W-1:0]) begin
                $display("FAIL cycle=%0d: rd_vc_i got=%0d exp=%0d", cycle_cnt, rd_vc_i, g_rd_i);
                err_cnt = err_cnt + 1;
            end
            if (rd_vc_q !== g_rd_q[OUT_W-1:0]) begin
                $display("FAIL cycle=%0d: rd_vc_q got=%0d exp=%0d", cycle_cnt, rd_vc_q, g_rd_q);
                err_cnt = err_cnt + 1;
            end
            if (rd_vc_peak !== g_rd_peak[PEAK_W-1:0]) begin
                $display("FAIL cycle=%0d: rd_vc_peak got=%0d exp=%0d", cycle_cnt, rd_vc_peak, g_rd_peak);
                err_cnt = err_cnt + 1;
            end
            if (rd_vc_clip !== g_rd_clip) begin
                $display("FAIL cycle=%0d: rd_vc_clip got=%b exp=%b", cycle_cnt, rd_vc_clip, g_rd_clip);
                err_cnt = err_cnt + 1;
            end
            if (err_cnt > 10) begin
                $display("FAIL: too many errors (%0d), aborting.", err_cnt);
                $finish;
            end
        end
    endtask

    task clear_inputs;
        begin
            rx_we        = 1'b0;
            rx_coil      = {COIL_W{1'b0}};
            rx_i_in      = {W{1'b0}};
            rx_q_in      = {W{1'b0}};
            cfg_we       = 1'b0;
            cfg_vcoil    = {VCOIL_W{1'b0}};
            cfg_tap      = {TAP_W{1'b0}};
            cfg_src      = {COIL_W{1'b0}};
            cfg_si       = {W{1'b0}};
            cfg_sq       = {W{1'b0}};
            cfg_en       = 1'b0;
            voxel_strobe = 1'b0;
            peak_clear   = 1'b0;
        end
    endtask

    task do_reset;
        begin
            clear_inputs;
            rd_vcoil = {VCOIL_W{1'b0}};
            rst      = 1'b1;
            golden_step_and_check;
            golden_step_and_check;
            rst      = 1'b0;
            golden_step_and_check;
        end
    endtask

    task write_rx;
        input [COIL_W-1:0]   c;
        input signed [W-1:0] qi;
        input signed [W-1:0] qq;
        begin
            clear_inputs;
            rx_we   = 1'b1;
            rx_coil = c;
            rx_i_in = qi;
            rx_q_in = qq;
            golden_step_and_check;
            rx_we   = 1'b0;
        end
    endtask

    task write_cfg;
        input [VCOIL_W-1:0]  vc;
        input [TAP_W-1:0]    tp;
        input [COIL_W-1:0]   src;
        input signed [W-1:0] si;
        input signed [W-1:0] sq;
        input                en;
        begin
            clear_inputs;
            cfg_we    = 1'b1;
            cfg_vcoil = vc;
            cfg_tap   = tp;
            cfg_src   = src;
            cfg_si    = si;
            cfg_sq    = sq;
            cfg_en    = en;
            golden_step_and_check;
            cfg_we    = 1'b0;
        end
    endtask

    task fire_voxel_and_wait;
        begin
            clear_inputs;
            voxel_strobe = 1'b1;
            golden_step_and_check; // Stage 1 captured (v_s1=1)
            voxel_strobe = 1'b0;
            golden_step_and_check; // Stage 2 captured (v_s2=1)
            golden_step_and_check; // Stage 3 committed (out_valid=1)
            if (out_valid !== 1'b1) begin
                $display("FAIL cycle=%0d: expected out_valid=1 exactly 3 cycles after voxel_strobe", cycle_cnt);
                err_cnt = err_cnt + 1;
            end
        end
    endtask

    task read_and_check_all_vcoils;
        integer vv;
        begin
            clear_inputs;
            for (vv = 0; vv < N_VCOIL; vv = vv + 1) begin
                rd_vcoil = vv[VCOIL_W-1:0];
                golden_step_and_check;
            end
        end
    endtask

    task expect_vcoil;
        input [VCOIL_W-1:0] vc;
        input integer       exp_i;
        input integer       exp_q;
        input integer       exp_peak;
        input               exp_clip;
        begin
            clear_inputs;
            rd_vcoil = vc;
            golden_step_and_check;
            if (rd_vc_i !== exp_i[OUT_W-1:0] ||
                rd_vc_q !== exp_q[OUT_W-1:0] ||
                rd_vc_peak !== exp_peak[PEAK_W-1:0] ||
                rd_vc_clip !== exp_clip) begin
                $display("FAIL directed vc=%0d: got=(%0d,%0d,peak=%0d,clip=%b) exp=(%0d,%0d,peak=%0d,clip=%b)",
                         vc, rd_vc_i, rd_vc_q, rd_vc_peak, rd_vc_clip,
                         exp_i, exp_q, exp_peak, exp_clip);
                err_cnt = err_cnt + 1;
            end
        end
    endtask

    // -------------------------------------------------------------------------
    // Main verification suite
    // -------------------------------------------------------------------------
    integer i, v, t, trial;
    integer s_val, si_val, sq_val, en_val;
    integer src_idx;

    initial begin
        cycle_cnt  = 0;
        err_cnt    = 0;
        prng_state = 32'h1357_9BDF;

        // Initialize golden arrays to 0 before first reset
        for (i = 0; i < N_COIL; i = i + 1) begin
            g_rx_i[i] = 0;
            g_rx_q[i] = 0;
        end
        for (i = 0; i < N_XP; i = i + 1) begin
            g_src[i]   = 0;
            g_si[i]    = 0;
            g_sq[i]    = 0;
            g_en[i]    = 0;
            g_s1_i[i]  = 0;
            g_s1_q[i]  = 0;
            g_s1_si[i] = 0;
            g_s1_sq[i] = 0;
        end
        for (v = 0; v < N_VCOIL; v = v + 1) begin
            g_s2_sum_i[v] = 0;
            g_s2_sum_q[v] = 0;
            g_vc_i[v]     = 0;
            g_vc_q[v]     = 0;
            g_vc_peak[v]  = 0;
            g_vc_clip[v]  = 1'b0;
        end
        g_v_s1      = 1'b0;
        g_v_s2      = 1'b0;
        g_out_valid = 1'b0;
        g_any_clip  = 1'b0;
        g_rd_i      = 0;
        g_rd_q      = 0;
        g_rd_peak   = 0;
        g_rd_clip   = 1'b0;

        // ---------------------------------------------------------------------
        // Test 1: Reset state & disabled-tap voxel strobe
        // ---------------------------------------------------------------------
        do_reset;
        read_and_check_all_vcoils;
        fire_voxel_and_wait;
        if (any_clip !== 1'b0) begin
            $display("FAIL Test 1: any_clip expected 0 after reset");
            err_cnt = err_cnt + 1;
        end
        read_and_check_all_vcoils;

        // ---------------------------------------------------------------------
        // Test 2: Unicast permutation routing (all 16 coils -> 16 vcoils)
        // ---------------------------------------------------------------------
        for (i = 0; i < N_COIL; i = i + 1) begin
            write_rx(i[COIL_W-1:0], (i - 8), (15 - 2 * i));
        end
        for (v = 0; v < N_VCOIL; v = v + 1) begin
            src_idx = (v * 5 + 3) % N_COIL;
            write_cfg(v[VCOIL_W-1:0], 3'd0, src_idx[COIL_W-1:0], 6'sd1, 6'sd1, 1'b1);
        end
        fire_voxel_and_wait;
        for (v = 0; v < N_VCOIL; v = v + 1) begin
            src_idx = (v * 5 + 3) % N_COIL;
            si_val  = src_idx - 8;
            sq_val  = 15 - 2 * src_idx;
            expect_vcoil(v[VCOIL_W-1:0], si_val, sq_val,
                         ((si_val < 0 ? -si_val : si_val) + (sq_val < 0 ? -sq_val : sq_val)),
                         1'b0);
        end

        // ---------------------------------------------------------------------
        // Test 3: Multicast broadcast (coil 7 -> all 128 crosspoints)
        // ---------------------------------------------------------------------
        do_reset;
        write_rx(4'd7, 6'sd5, -6'sd4);
        for (v = 0; v < N_VCOIL; v = v + 1) begin
            for (t = 0; t < N_TAP; t = t + 1) begin
                // Distinct weights per (v, t)
                si_val = (v + 1) - t;          // in [-6, 16]
                sq_val = (t - 4) * 2 + (v % 3); // in [-8, 8]
                write_cfg(v[VCOIL_W-1:0], t[TAP_W-1:0], 4'd7, si_val[W-1:0], sq_val[W-1:0], 1'b1);
            end
        end
        fire_voxel_and_wait;
        read_and_check_all_vcoils;

        // ---------------------------------------------------------------------
        // Test 4: Sensitivity scaling, phase inversion, and enable gating
        // ---------------------------------------------------------------------
        do_reset;
        write_rx(4'd0,  6'sd10, -6'sd7);
        write_rx(4'd1, -6'sd32, -6'sd32); // extreme negative for disabled-tap test
        // vc 0: tap 0 enabled (+3, -4) -> (30, 28); tap 1 disabled with (-32)*(-32)=+1024
        write_cfg(4'd0, 3'd0, 4'd0,  6'sd3, -6'sd4, 1'b1);
        write_cfg(4'd0, 3'd1, 4'd1, -6'sd32, -6'sd32, 1'b0);
        // vc 1: phase inversion (-1, +1) and (+1, -1) on coil 0
        write_cfg(4'd1, 3'd0, 4'd0, -6'sd5,  6'sd6, 1'b1); // (-50, -42)
        // vc 2: all 8 taps disabled despite max coil & max sensitivity
        for (t = 0; t < N_TAP; t = t + 1) begin
            write_cfg(4'd2, t[TAP_W-1:0], 4'd1, -6'sd32, -6'sd32, 1'b0);
        end
        // vc 3: alternating odd taps enabled, even taps disabled
        for (t = 0; t < N_TAP; t = t + 1) begin
            write_cfg(4'd3, t[TAP_W-1:0], 4'd0, 6'sd2, -6'sd3, t[0]);
        end
        fire_voxel_and_wait;
        expect_vcoil(4'd0,  30,  28,  58, 1'b0);
        expect_vcoil(4'd1, -50, -42,  92, 1'b0);
        expect_vcoil(4'd2,   0,   0,   0, 1'b0);
        expect_vcoil(4'd3,  80,  84, 164, 1'b0); // 4 taps * (20, 21)

        // ---------------------------------------------------------------------
        // Test 5: Exact signed saturation & clip boundaries (+511/+512/-512/-513)
        // ---------------------------------------------------------------------
        do_reset;
        write_rx(4'd0,  6'sd31, -6'sd32); // I=+31, Q=-32
        write_rx(4'd1,  6'sd15, -6'sd1);  // I=+15, Q=-1
        write_rx(4'd2, -6'sd32,  6'sd31); // I=-32, Q=+31

        // vc 0: exact +511 on I (31*16 + 15*1 = 511), exact -512 on Q (-32*16 = -512) -> NO clip!
        write_cfg(4'd0, 3'd0, 4'd0, 6'sd16, 6'sd16, 1'b1);
        write_cfg(4'd0, 3'd1, 4'd1, 6'sd1,  6'sd0,  1'b1);

        // vc 1: exact +512 on I (-32*-16 = +512) -> CLIP to +511; Q = 0
        write_cfg(4'd1, 3'd0, 4'd2, -6'sd16, 6'sd0, 1'b1);

        // vc 2: exact -513 on Q (-32*16 + -1*1 = -513) -> CLIP to -512; I = 0
        write_cfg(4'd2, 3'd0, 4'd0, 6'sd0, 6'sd16, 1'b1);
        write_cfg(4'd2, 3'd1, 4'd1, 6'sd0, 6'sd1,  1'b1);

        // vc 3: maximum extreme sums across all 8 taps: I = +8192 -> +511, Q = -7936 -> -512
        for (t = 0; t < N_TAP; t = t + 1) begin
            write_cfg(4'd3, t[TAP_W-1:0], 4'd2, -6'sd32, -6'sd32, 1'b1);
        end

        // vc 4: both I=-512 and Q=-512 (no clip) -> max L1 envelope = 1024!
        write_cfg(4'd4, 3'd0, 4'd2, 6'sd16, 6'sd0,  1'b1); // I = -512
        write_cfg(4'd4, 3'd1, 4'd0, 6'sd0,  6'sd16, 1'b1); // Q = -512

        fire_voxel_and_wait;
        if (any_clip !== 1'b1) begin
            $display("FAIL Test 5: expected any_clip=1");
            err_cnt = err_cnt + 1;
        end
        expect_vcoil(4'd0,  511, -512, 1023, 1'b0);
        expect_vcoil(4'd1,  511,    0,  511, 1'b1);
        expect_vcoil(4'd2,    0, -512,  512, 1'b1);
        expect_vcoil(4'd3,  511, -512, 1023, 1'b1);
        expect_vcoil(4'd4, -512, -512, 1024, 1'b0);
        expect_vcoil(4'd5,    0,    0,    0, 1'b0);

        // Verify any_clip clears on next non-clipping voxel while peak holds!
        write_rx(4'd0, 6'sd1, 6'sd1);
        write_rx(4'd1, 6'sd0, 6'sd0);
        write_rx(4'd2, 6'sd1, 6'sd1);
        fire_voxel_and_wait;
        if (any_clip !== 1'b0) begin
            $display("FAIL Test 5b: expected any_clip=0 on non-clipping voxel");
            err_cnt = err_cnt + 1;
        end
        // vc 4 now outputs (16, 16), env=32, but peak must still hold 1024!
        expect_vcoil(4'd4, 16, 16, 1024, 1'b0);

        // ---------------------------------------------------------------------
        // Test 6: Envelope peak tracking, standalone peak_clear, simultaneous peak_clear
        // ---------------------------------------------------------------------
        // Standalone peak_clear while idle (v_s2 == 0): clears peaks to 0, preserves vc_i/q
        clear_inputs;
        peak_clear = 1'b1;
        golden_step_and_check;
        peak_clear = 1'b0;
        expect_vcoil(4'd4, 16, 16, 0, 1'b0);

        // Increasing then decreasing envelopes on vc 4: 32 -> 160 -> 64 (peak stays 160)
        write_rx(4'd2, 6'sd5, 6'sd0);
        write_rx(4'd0, 6'sd0, 6'sd5);
        fire_voxel_and_wait; // vc 4 = (80, 80), env = 160
        expect_vcoil(4'd4, 80, 80, 160, 1'b0);

        write_rx(4'd2, 6'sd2, 6'sd0);
        write_rx(4'd0, 6'sd0, 6'sd2);
        fire_voxel_and_wait; // vc 4 = (32, 32), env = 64 < 160 -> peak stays 160
        expect_vcoil(4'd4, 32, 32, 160, 1'b0);

        // Simultaneous peak_clear on exact Stage 3 commit cycle (v_s2 == 1):
        // Launch voxel with vc 4 = (16, 32) -> env = 48 < 160; peak_clear resets peak to 48!
        write_rx(4'd2, 6'sd1, 6'sd0);
        write_rx(4'd0, 6'sd0, 6'sd2);
        clear_inputs;
        voxel_strobe = 1'b1;
        golden_step_and_check; // Stage 1 captured (v_s1=1)
        voxel_strobe = 1'b0;
        golden_step_and_check; // Stage 2 captured (v_s2=1)
        peak_clear   = 1'b1;   // Asserted simultaneously with v_s2 == 1!
        golden_step_and_check; // Stage 3 commits with peak_clear=1
        peak_clear   = 1'b0;
        expect_vcoil(4'd4, 16, 32, 48, 1'b0);

        // ---------------------------------------------------------------------
        // Test 7: Back-to-back streaming (1 voxel/cycle) with concurrent rx/cfg writes
        // ---------------------------------------------------------------------
        do_reset;
        for (v = 0; v < N_VCOIL; v = v + 1) begin
            for (t = 0; t < N_TAP; t = t + 1) begin
                src_idx = (v + t) % N_COIL;
                si_val  = (t - 3) * 2;
                sq_val  = (4 - t) * 2;
                write_cfg(v[VCOIL_W-1:0], t[TAP_W-1:0], src_idx[COIL_W-1:0], si_val[W-1:0], sq_val[W-1:0], 1'b1);
            end
        end
        for (i = 0; i < N_COIL; i = i + 1) begin
            write_rx(i[COIL_W-1:0], (i - 7), (7 - i));
        end

        // Stream 10 back-to-back voxels while modifying rx and cfg every cycle!
        for (i = 0; i < 10; i = i + 1) begin
            clear_inputs;
            voxel_strobe = 1'b1;
            rx_we        = 1'b1;
            rx_coil      = i[COIL_W-1:0];
            rx_i_in      = ((i * 5) % 31) - 15;
            rx_q_in      = 15 - ((i * 7) % 31);
            cfg_we       = 1'b1;
            cfg_vcoil    = (i * 3) % N_VCOIL;
            cfg_tap      = i[TAP_W-1:0];
            cfg_src      = (i + 4) % N_COIL;
            cfg_si       = ((i * 3) % 15) - 7;
            cfg_sq       = 7 - ((i * 5) % 15);
            cfg_en       = 1'b1;
            rd_vcoil     = i[VCOIL_W-1:0];
            peak_clear   = (i == 6); // mid-stream simultaneous peak_clear!
            golden_step_and_check;
        end
        // Drain pipeline and verify all 16 virtual coils
        clear_inputs;
        golden_step_and_check;
        golden_step_and_check;
        golden_step_and_check;
        read_and_check_all_vcoils;

        // ---------------------------------------------------------------------
        // Test 8: 25 randomized trials against exact golden model
        // ---------------------------------------------------------------------
        for (trial = 0; trial < 25; trial = trial + 1) begin
            // Randomize all 16 receive coils
            for (i = 0; i < N_COIL; i = i + 1) begin
                prng_state = next_rand(prng_state);
                si_val     = rand_s6(prng_state);
                prng_state = next_rand(prng_state);
                sq_val     = rand_s6(prng_state);
                write_rx(i[COIL_W-1:0], si_val[W-1:0], sq_val[W-1:0]);
            end

            // Randomize a substantial set of crosspoints each trial (all 128 on trial 0, 32 thereafter)
            if (trial == 0) begin
                for (v = 0; v < N_VCOIL; v = v + 1) begin
                    for (t = 0; t < N_TAP; t = t + 1) begin
                        prng_state = next_rand(prng_state);
                        s_val      = prng_state[31:28];
                        si_val     = rand_s6(prng_state);
                        prng_state = next_rand(prng_state);
                        sq_val     = rand_s6(prng_state);
                        en_val     = (prng_state[15:13] != 3'd0); // ~87.5% enabled
                        write_cfg(v[VCOIL_W-1:0], t[TAP_W-1:0], s_val[COIL_W-1:0],
                                  si_val[W-1:0], sq_val[W-1:0], en_val[0]);
                    end
                end
            end else begin
                for (i = 0; i < 32; i = i + 1) begin
                    prng_state = next_rand(prng_state);
                    v          = prng_state[31:28];
                    t          = prng_state[27:25];
                    s_val      = prng_state[24:21];
                    en_val     = (prng_state[20:18] != 3'd0);
                    prng_state = next_rand(prng_state);
                    si_val     = rand_s6(prng_state);
                    prng_state = next_rand(prng_state);
                    sq_val     = rand_s6(prng_state);
                    write_cfg(v[VCOIL_W-1:0], t[TAP_W-1:0], s_val[COIL_W-1:0],
                              si_val[W-1:0], sq_val[W-1:0], en_val[0]);
                end
            end

            // Occasional standalone peak_clear before firing
            if (trial % 7 == 3) begin
                clear_inputs;
                peak_clear = 1'b1;
                golden_step_and_check;
                peak_clear = 1'b0;
            end

            // Fire voxel (with occasional simultaneous peak_clear on Stage 3 commit)
            clear_inputs;
            voxel_strobe = 1'b1;
            golden_step_and_check;
            voxel_strobe = 1'b0;
            golden_step_and_check;
            if (trial % 5 == 4)
                peak_clear = 1'b1;
            golden_step_and_check;
            peak_clear = 1'b0;

            // Read back and verify all 16 virtual coils
            read_and_check_all_vcoils;
        end

        if (err_cnt == 0) begin
            $display("PASS (%0d cycles checked, 0 errors)", cycle_cnt);
        end else begin
            $display("FAIL (%0d errors across %0d cycles)", err_cnt, cycle_cnt);
        end
        $finish;
    end
endmodule
