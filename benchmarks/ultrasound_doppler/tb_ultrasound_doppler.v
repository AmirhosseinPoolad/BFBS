`timescale 1ns/1ps

module tb_ultrasound_doppler;

    localparam N_GATES   = 4;
    localparam GATE_W    = 2;
    localparam N_ENS     = 16;
    localparam LOG_ENS   = 4;
    localparam W         = 8;
    localparam N_LAG     = 4;
    localparam N_MTI     = N_LAG + 1;
    localparam PIPE_STG  = 8;
    localparam TOTAL_LAT = PIPE_STG + GATE_W;

    reg                clk;
    reg                rst;
    reg                iq_we;
    reg                iq_shift;
    reg  [GATE_W-1:0]  iq_gate;
    reg  signed [W-1:0] iq_i;
    reg  signed [W-1:0] iq_q;
    reg                pulse_tick;
    reg                cfg_we;
    reg  [LOG_ENS-1:0] cfg_idx;
    reg  signed [W-1:0] cfg_coeff;
    reg                thresh_we;
    reg  [19:0]        thresh_val;
    reg  [GATE_W-1:0]  rd_gate;
    reg  [1:0]         rd_word;

    wire               out_valid;
    wire signed [19:0] rd_data;
    wire               rd_flow_detect;
    wire               rd_flow_dir;
    wire               any_flow;
    wire [GATE_W:0]    flow_gate_cnt;

    ultrasound_doppler #(
        .N_GATES (N_GATES),
        .GATE_W  (GATE_W),
        .N_ENS   (N_ENS),
        .LOG_ENS (LOG_ENS),
        .W       (W)
    ) dut (
        .clk            (clk),
        .rst            (rst),
        .iq_we          (iq_we),
        .iq_shift       (iq_shift),
        .iq_gate        (iq_gate),
        .iq_i           (iq_i),
        .iq_q           (iq_q),
        .pulse_tick     (pulse_tick),
        .cfg_we         (cfg_we),
        .cfg_idx        (cfg_idx),
        .cfg_coeff      (cfg_coeff),
        .thresh_we      (thresh_we),
        .thresh_val     (thresh_val),
        .rd_gate        (rd_gate),
        .rd_word        (rd_word),
        .out_valid      (out_valid),
        .rd_data        (rd_data),
        .rd_flow_detect (rd_flow_detect),
        .rd_flow_dir    (rd_flow_dir),
        .any_flow       (any_flow),
        .flow_gate_cnt  (flow_gate_cnt)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // -------------------------------------------------------------------------
    // Golden reference model state
    // -------------------------------------------------------------------------
    integer g_stg_i [0:N_GATES-1];
    integer g_stg_q [0:N_GATES-1];
    integer g_ens_i [0:N_GATES*N_ENS-1];
    integer g_ens_q [0:N_GATES*N_ENS-1];
    integer g_wf_c  [0:N_ENS-1];
    integer g_thresh;

    integer exp_wf_i   [0:N_GATES-1];
    integer exp_wf_q   [0:N_GATES-1];
    integer exp_r1_re  [0:N_GATES-1];
    integer exp_r1_im  [0:N_GATES-1];
    integer exp_pwr    [0:N_GATES-1];
    integer exp_det    [0:N_GATES-1];
    integer exp_dir    [0:N_GATES-1];
    integer exp_cnt;
    integer exp_any;

    integer errors;
    integer seed;

    task model_reset;
        integer gi, ti;
        begin
            g_thresh = 0;
            for (ti = 0; ti < N_ENS; ti = ti + 1) begin
                g_wf_c[ti] = 0;
            end
            for (gi = 0; gi < N_GATES; gi = gi + 1) begin
                g_stg_i[gi] = 0;
                g_stg_q[gi] = 0;
                for (ti = 0; ti < N_ENS; ti = ti + 1) begin
                    g_ens_i[gi*N_ENS + ti] = 0;
                    g_ens_q[gi*N_ENS + ti] = 0;
                end
            end
        end
    endtask

    task model_compute;
        integer gi, ti, mi, pi;
        integer sum_i, sum_q, abs_i, abs_q;
        integer diff_i, diff_q;
        integer di [0:N_MTI-1];
        integer dq [0:N_MTI-1];
        integer re_acc, im_acc;
        begin
            exp_cnt = 0;
            for (gi = 0; gi < N_GATES; gi = gi + 1) begin
                sum_i = 0;
                sum_q = 0;
                for (ti = 0; ti < N_ENS; ti = ti + 1) begin
                    sum_i = sum_i + g_ens_i[gi*N_ENS + ti] * g_wf_c[ti];
                    sum_q = sum_q + g_ens_q[gi*N_ENS + ti] * g_wf_c[ti];
                end
                exp_wf_i[gi] = sum_i;
                exp_wf_q[gi] = sum_q;

                abs_i = (sum_i < 0) ? -sum_i : sum_i;
                abs_q = (sum_q < 0) ? -sum_q : sum_q;
                exp_pwr[gi] = abs_i + abs_q;
                exp_det[gi] = (exp_pwr[gi] >= g_thresh) ? 1 : 0;
                exp_cnt = exp_cnt + exp_det[gi];

                for (mi = 0; mi < N_MTI; mi = mi + 1) begin
                    diff_i = g_ens_i[gi*N_ENS + mi] - g_ens_i[gi*N_ENS + mi + 1];
                    diff_q = g_ens_q[gi*N_ENS + mi] - g_ens_q[gi*N_ENS + mi + 1];
                    // Floor arithmetic shift right by 1 (matches diff[8:1])
                    if (diff_i < 0)
                        di[mi] = -((-diff_i + 1) / 2);
                    else
                        di[mi] = diff_i / 2;
                    if (diff_q < 0)
                        dq[mi] = -((-diff_q + 1) / 2);
                    else
                        dq[mi] = diff_q / 2;
                end

                re_acc = 0;
                im_acc = 0;
                for (pi = 0; pi < N_LAG; pi = pi + 1) begin
                    re_acc = re_acc + (di[pi] * di[pi+1]) + (dq[pi] * dq[pi+1]);
                    im_acc = im_acc + (dq[pi] * di[pi+1]) - (di[pi] * dq[pi+1]);
                end
                exp_r1_re[gi] = re_acc;
                exp_r1_im[gi] = im_acc;
                exp_dir[gi]   = (im_acc > 0) ? 1 : 0;
            end
            exp_any = (exp_cnt > 0) ? 1 : 0;
        end
    endtask

    // -------------------------------------------------------------------------
    // Bus driver tasks
    // -------------------------------------------------------------------------
    task step_idle;
        input integer ncyc;
        integer c;
        begin
            for (c = 0; c < ncyc; c = c + 1) begin
                @(negedge clk);
                iq_we      = 1'b0;
                iq_shift   = 1'b0;
                pulse_tick = 1'b0;
                cfg_we     = 1'b0;
                thresh_we  = 1'b0;
                @(posedge clk);
                #1;
            end
        end
    endtask

    task do_reset;
        begin
            @(negedge clk);
            rst        = 1'b1;
            iq_we      = 1'b0;
            iq_shift   = 1'b0;
            iq_gate    = {GATE_W{1'b0}};
            iq_i       = 8'sd0;
            iq_q       = 8'sd0;
            pulse_tick = 1'b0;
            cfg_we     = 1'b0;
            cfg_idx    = {LOG_ENS{1'b0}};
            cfg_coeff  = 8'sd0;
            thresh_we  = 1'b0;
            thresh_val = 20'd0;
            rd_gate    = {GATE_W{1'b0}};
            rd_word    = 2'd0;
            @(posedge clk);
            @(posedge clk);
            @(negedge clk);
            rst = 1'b0;
            @(posedge clk);
            #1;
            model_reset();
        end
    endtask

    task write_coeff;
        input integer idx;
        input integer val;
        begin
            @(negedge clk);
            cfg_we    = 1'b1;
            cfg_idx   = idx[LOG_ENS-1:0];
            cfg_coeff = val[W-1:0];
            @(posedge clk);
            #1;
            cfg_we = 1'b0;
            g_wf_c[idx] = val;
        end
    endtask

    task write_thresh;
        input integer val;
        begin
            @(negedge clk);
            thresh_we  = 1'b1;
            thresh_val = val[19:0];
            @(posedge clk);
            #1;
            thresh_we = 1'b0;
            g_thresh = val;
        end
    endtask

    task load_staging;
        input integer gate;
        input integer vi;
        input integer vq;
        begin
            @(negedge clk);
            iq_we      = 1'b1;
            iq_shift   = 1'b0;
            iq_gate    = gate[GATE_W-1:0];
            iq_i       = vi[W-1:0];
            iq_q       = vq[W-1:0];
            pulse_tick = 1'b0;
            @(posedge clk);
            #1;
            iq_we = 1'b0;
            g_stg_i[gate] = vi;
            g_stg_q[gate] = vq;
        end
    endtask

    task fire_pulse_tick;
        integer gi, ti;
        begin
            @(negedge clk);
            iq_we      = 1'b0;
            iq_shift   = 1'b0;
            pulse_tick = 1'b1;
            @(posedge clk);
            #1;
            pulse_tick = 1'b0;
            for (gi = 0; gi < N_GATES; gi = gi + 1) begin
                for (ti = N_ENS - 1; ti > 0; ti = ti - 1) begin
                    g_ens_i[gi*N_ENS + ti] = g_ens_i[gi*N_ENS + ti - 1];
                    g_ens_q[gi*N_ENS + ti] = g_ens_q[gi*N_ENS + ti - 1];
                end
                g_ens_i[gi*N_ENS + 0] = g_stg_i[gi];
                g_ens_q[gi*N_ENS + 0] = g_stg_q[gi];
            end
        end
    endtask

    task shift_single_gate;
        input integer gate;
        input integer vi;
        input integer vq;
        integer ti;
        begin
            @(negedge clk);
            iq_we      = 1'b1;
            iq_shift   = 1'b1;
            iq_gate    = gate[GATE_W-1:0];
            iq_i       = vi[W-1:0];
            iq_q       = vq[W-1:0];
            pulse_tick = 1'b0;
            @(posedge clk);
            #1;
            iq_we    = 1'b0;
            iq_shift = 1'b0;
            for (ti = N_ENS - 1; ti > 0; ti = ti - 1) begin
                g_ens_i[gate*N_ENS + ti] = g_ens_i[gate*N_ENS + ti - 1];
                g_ens_q[gate*N_ENS + ti] = g_ens_q[gate*N_ENS + ti - 1];
            end
            g_ens_i[gate*N_ENS + 0] = vi;
            g_ens_q[gate*N_ENS + 0] = vq;
        end
    endtask

    task read_gate_word;
        input  integer gate;
        input  integer word;
        output integer data_out;
        output integer det_out;
        output integer dir_out;
        integer c;
        begin
            @(negedge clk);
            rd_gate = gate[GATE_W-1:0];
            rd_word = word[1:0];
            for (c = 0; c < GATE_W; c = c + 1) begin
                @(posedge clk);
                #1;
            end
            data_out = $signed(rd_data);
            det_out  = rd_flow_detect;
            dir_out  = rd_flow_dir;
        end
    endtask

    task check_all_gates;
        input [255:0] label;
        integer gi, wi;
        integer got_data, got_det, got_dir;
        integer exp_val;
        begin
            model_compute();

            if (any_flow !== exp_any[0]) begin
                $display("FAIL [%0s]: any_flow got=%0b exp=%0d", label, any_flow, exp_any);
                errors = errors + 1;
            end
            if (flow_gate_cnt !== exp_cnt[GATE_W:0]) begin
                $display("FAIL [%0s]: flow_gate_cnt got=%0d exp=%0d", label, flow_gate_cnt, exp_cnt);
                errors = errors + 1;
            end

            for (gi = 0; gi < N_GATES; gi = gi + 1) begin
                for (wi = 0; wi < 4; wi = wi + 1) begin
                    read_gate_word(gi, wi, got_data, got_det, got_dir);
                    case (wi)
                        0: exp_val = exp_wf_i[gi];
                        1: exp_val = exp_wf_q[gi];
                        2: exp_val = exp_r1_re[gi];
                        default: exp_val = exp_r1_im[gi];
                    endcase
                    if (got_data !== exp_val) begin
                        $display("FAIL [%0s] gate=%0d word=%0d: data got=%0d exp=%0d",
                                 label, gi, wi, got_data, exp_val);
                        errors = errors + 1;
                    end
                    if (got_det !== exp_det[gi]) begin
                        $display("FAIL [%0s] gate=%0d word=%0d: flow_detect got=%0d exp=%0d (pwr=%0d thresh=%0d)",
                                 label, gi, wi, got_det, exp_det[gi], exp_pwr[gi], g_thresh);
                        errors = errors + 1;
                    end
                    if (got_dir !== exp_dir[gi]) begin
                        $display("FAIL [%0s] gate=%0d word=%0d: flow_dir got=%0d exp=%0d (r1_im=%0d)",
                                 label, gi, wi, got_dir, exp_dir[gi], exp_r1_im[gi]);
                        errors = errors + 1;
                    end
                end
            end
        end
    endtask

    function integer rand_s8;
        input integer dummy;
        integer r;
        begin
            r = $random(seed);
            rand_s8 = (r & 255) - 128;
        end
    endfunction

    // -------------------------------------------------------------------------
    // Main test sequence
    // -------------------------------------------------------------------------
    integer i, g, p, trial;
    integer s_i, s_q, c_val, th_val;
    integer ph_i, ph_q;
    integer val_seen;

    initial begin
        errors = 0;
        seed   = 32'h1357_2468;

        // ---------------------------------------------------------------------
        // Test 1: Reset & pipeline flush
        // ---------------------------------------------------------------------
        do_reset();
        if (out_valid !== 1'b0) begin
            $display("FAIL [reset]: out_valid=%b expected 0", out_valid);
            errors = errors + 1;
        end
        step_idle(TOTAL_LAT + 2);
        write_thresh(1);
        step_idle(GATE_W + 2);
        check_all_gates("post_reset_zero");

        // ---------------------------------------------------------------------
        // Test 2: Exact out_valid latency + shift-register tap ordering +
        //         wall-filter linear impulse response
        // ---------------------------------------------------------------------
        // Set unique ramp coefficients wf_c[k] = (k + 1) * 5
        for (i = 0; i < N_ENS; i = i + 1) begin
            write_coeff(i, (i + 1) * 5);
        end
        write_thresh(50);

        // Push 16 distinct pulses via staging + pulse_tick; check exact out_valid
        // latency on the last pulse_tick.
        for (p = 0; p < N_ENS; p = p + 1) begin
            for (g = 0; g < N_GATES; g = g + 1) begin
                s_i = ((p * 7 + g * 13) % 120) - 60;
                s_q = ((p * 11 - g * 9 + 120) % 120) - 60;
                load_staging(g, s_i, s_q);
            end
            if (p == N_ENS - 1) begin
                // Wait for pipeline to drain before measuring exact out_valid latency
                step_idle(TOTAL_LAT + 2);
                rd_gate = 2'd2;
                rd_word = 2'd0;
                fire_pulse_tick();
                val_seen = 0;
                for (i = 1; i <= TOTAL_LAT + 1; i = i + 1) begin
                    @(negedge clk);
                    @(posedge clk);
                    #1;
                    if (i == TOTAL_LAT) begin
                        if (out_valid !== 1'b1) begin
                            $display("FAIL [latency]: out_valid not high at exact cycle %0d", TOTAL_LAT);
                            errors = errors + 1;
                        end else begin
                            val_seen = 1;
                        end
                    end else if (out_valid !== 1'b0) begin
                        $display("FAIL [latency]: unexpected out_valid=1 at cycle %0d", i);
                        errors = errors + 1;
                    end
                end
                if (!val_seen) begin
                    $display("FAIL [latency]: never observed out_valid");
                    errors = errors + 1;
                end
            end else begin
                fire_pulse_tick();
            end
        end
        step_idle(TOTAL_LAT + 2);
        check_all_gates("linear_ramp_wf");

        // ---------------------------------------------------------------------
        // Test 3: Stationary clutter rejection & positive/negative Doppler flow
        // ---------------------------------------------------------------------
        // Program zero-sum high-pass clutter wall filter: alternating +16, -16
        for (i = 0; i < N_ENS; i = i + 1) begin
            write_coeff(i, (i[0] == 1'b0) ? 16 : -16);
        end
        write_thresh(500);

        // Push 16 pulses across the 4 gates:
        //   Gate 0: Stationary tissue clutter (80, -50) -> rejected (wf=0, r1=0)
        //   Gate 1: Positive Doppler (+pi/2) + DC clutter (20, -15) -> r1_im > 0, dir=1
        //   Gate 2: Negative Doppler (-pi/2) + DC clutter (-25, 10) -> r1_im < 0, dir=0
        //   Gate 3: Positive Doppler (+pi/4, 8-step circle) -> r1_re > 0, r1_im > 0, dir=1
        for (p = 0; p < N_ENS; p = p + 1) begin
            // Gate 0: stationary clutter
            load_staging(0, 80, -50);

            // Gate 1: +pi/2 quadrature rotation + stationary clutter
            case (p & 3)
                0: begin ph_i =  80; ph_q =   0; end
                1: begin ph_i =   0; ph_q =  80; end
                2: begin ph_i = -80; ph_q =   0; end
                default: begin ph_i = 0; ph_q = -80; end
            endcase
            load_staging(1, ph_i + 20, ph_q - 15);

            // Gate 2: -pi/2 quadrature rotation + stationary clutter
            case (p & 3)
                0: begin ph_i =  80; ph_q =   0; end
                1: begin ph_i =   0; ph_q = -80; end
                2: begin ph_i = -80; ph_q =   0; end
                default: begin ph_i = 0; ph_q =  80; end
            endcase
            load_staging(2, ph_i - 25, ph_q + 10);

            // Gate 3: +pi/4 rotation (amplitude ~64)
            case (p & 7)
                0: begin ph_i =  64; ph_q =   0; end
                1: begin ph_i =  45; ph_q =  45; end
                2: begin ph_i =   0; ph_q =  64; end
                3: begin ph_i = -45; ph_q =  45; end
                4: begin ph_i = -64; ph_q =   0; end
                5: begin ph_i = -45; ph_q = -45; end
                6: begin ph_i =   0; ph_q = -64; end
                default: begin ph_i = 45; ph_q = -45; end
            endcase
            load_staging(3, ph_i, ph_q);

            fire_pulse_tick();
        end
        step_idle(TOTAL_LAT + 2);
        check_all_gates("doppler_physics");

        // Explicit physics assertions on top of golden-model match
        if (exp_wf_i[0] !== 0 || exp_wf_q[0] !== 0 || exp_r1_re[0] !== 0 || exp_r1_im[0] !== 0) begin
            $display("FAIL [physics]: gate 0 stationary clutter not cancelled!");
            errors = errors + 1;
        end
        if (exp_r1_im[1] <= 0 || exp_dir[1] !== 1) begin
            $display("FAIL [physics]: gate 1 positive Doppler expected r1_im > 0, got %0d", exp_r1_im[1]);
            errors = errors + 1;
        end
        if (exp_r1_im[2] >= 0 || exp_dir[2] !== 0) begin
            $display("FAIL [physics]: gate 2 negative Doppler expected r1_im < 0, got %0d", exp_r1_im[2]);
            errors = errors + 1;
        end
        if (exp_r1_re[3] <= 0 || exp_r1_im[3] <= 0 || exp_dir[3] !== 1) begin
            $display("FAIL [physics]: gate 3 +pi/4 expected r1_re>0 & r1_im>0, got (%0d, %0d)",
                     exp_r1_re[3], exp_r1_im[3]);
            errors = errors + 1;
        end

        // ---------------------------------------------------------------------
        // Test 4: Threshold boundary sweep (exact >= check, any_flow, flow_gate_cnt)
        // ---------------------------------------------------------------------
        // Test exact boundary on gate 1's power, gate 1's power + 1, 0, and max+1
        write_thresh(0);
        step_idle(TOTAL_LAT + 2);
        check_all_gates("thresh_zero");

        write_thresh(exp_pwr[1]);
        step_idle(TOTAL_LAT + 2);
        check_all_gates("thresh_exact_eq");

        write_thresh(exp_pwr[1] + 1);
        step_idle(TOTAL_LAT + 2);
        check_all_gates("thresh_plus_one");

        write_thresh(20'hFFFFF);
        step_idle(TOTAL_LAT + 2);
        check_all_gates("thresh_max_none");

        // ---------------------------------------------------------------------
        // Test 5: Single-gate direct shift mode (iq_we & iq_shift) + extreme corners
        // ---------------------------------------------------------------------
        for (i = 0; i < N_ENS; i = i + 1) begin
            write_coeff(i, (i[0] == 1'b0) ? -128 : 127);
        end
        write_thresh(10000);
        for (p = 0; p < 6; p = p + 1) begin
            shift_single_gate(0, (p[0] == 1'b0) ? -128 : 127, (p[0] == 1'b0) ? 127 : -128);
            shift_single_gate(3, -128, -128);
        end
        step_idle(TOTAL_LAT + 2);
        check_all_gates("single_gate_extremes");

        // ---------------------------------------------------------------------
        // Test 5b: Back-to-back pipelined streaming readout of all 16 (gate,word)
        // ---------------------------------------------------------------------
        begin : blk_stream_rd
            integer req_idx, resp_idx;
            integer rg_i, rw_i, exp_v;
            model_compute();
            for (req_idx = 0; req_idx < (N_GATES * 4 + GATE_W); req_idx = req_idx + 1) begin
                @(negedge clk);
                if (req_idx < N_GATES * 4) begin
                    rd_gate = req_idx[GATE_W+1:2];
                    rd_word = req_idx[1:0];
                end else begin
                    rd_gate = {GATE_W{1'b0}};
                    rd_word = 2'd0;
                end
                @(posedge clk);
                #1;
                resp_idx = req_idx - GATE_W + 1;
                if (resp_idx >= 0 && resp_idx < N_GATES * 4) begin
                    rg_i = resp_idx >> 2;
                    rw_i = resp_idx & 3;
                    case (rw_i)
                        0: exp_v = exp_wf_i[rg_i];
                        1: exp_v = exp_wf_q[rg_i];
                        2: exp_v = exp_r1_re[rg_i];
                        default: exp_v = exp_r1_im[rg_i];
                    endcase
                    if ($signed(rd_data) !== exp_v ||
                        rd_flow_detect !== exp_det[rg_i][0] ||
                        rd_flow_dir !== exp_dir[rg_i][0]) begin
                        $display("FAIL [stream_rd] gate=%0d word=%0d: got=(%0d,%b,%b) exp=(%0d,%0d,%0d)",
                                 rg_i, rw_i, $signed(rd_data), rd_flow_detect, rd_flow_dir,
                                 exp_v, exp_det[rg_i], exp_dir[rg_i]);
                        errors = errors + 1;
                    end
                end
            end
        end

        // ---------------------------------------------------------------------
        // Test 6: 15 randomized trials against exact golden model
        // ---------------------------------------------------------------------
        for (trial = 0; trial < 15; trial = trial + 1) begin
            for (i = 0; i < N_ENS; i = i + 1) begin
                c_val = rand_s8(0);
                write_coeff(i, c_val);
            end

            // Mix bulk pulse_tick updates and single-gate iq_shift updates
            for (p = 0; p < 8; p = p + 1) begin
                if ((trial + p) & 1) begin
                    for (g = 0; g < N_GATES; g = g + 1) begin
                        s_i = rand_s8(0);
                        s_q = rand_s8(0);
                        load_staging(g, s_i, s_q);
                    end
                    fire_pulse_tick();
                end else begin
                    g   = ($random(seed) & 32'h7fffffff) % N_GATES;
                    s_i = rand_s8(0);
                    s_q = rand_s8(0);
                    shift_single_gate(g, s_i, s_q);
                end
            end

            // Pick a threshold near one of the gates' powers to exercise mixed flow_detect
            model_compute();
            th_val = exp_pwr[trial % N_GATES] + ((trial % 3) - 1);
            if (th_val < 0) th_val = 0;
            write_thresh(th_val);

            step_idle(TOTAL_LAT + 2);
            check_all_gates("random_trial");
        end

        if (errors == 0) begin
            $display("PASS");
        end else begin
            $display("FAIL: %0d errors", errors);
        end
        $finish;
    end

endmodule
