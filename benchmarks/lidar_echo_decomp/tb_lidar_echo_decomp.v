`timescale 1ns/1ps

module tb_lidar_echo_decomp;
    // =========================================================================
    // Primary DUT parameters (full 16-template, 8-bin, 8x6 datapath)
    // =========================================================================
    localparam N_BEAMS  = 4;
    localparam BEAM_W   = 2;
    localparam N_TPL    = 16;
    localparam TPL_W    = 4;
    localparam N_BINS   = 8;
    localparam BIN_W    = 3;
    localparam WF_W     = 8;
    localparam W        = 6;
    localparam WF_DEPTH = 16;
    localparam ADDR_W   = 4;
    localparam SCORE_W  = WF_W + W + BIN_W; // 17

    // =========================================================================
    // Secondary DUT parameters (multi-group non-power-of-2 beams, TPL_W < 4)
    // =========================================================================
    localparam B2_BEAMS = 10;
    localparam B2_BEAMW = 4;
    localparam B2_TPL   = 8;
    localparam B2_TPLW  = 3;
    localparam B2_BINS  = 4;
    localparam B2_BINW  = 2;
    localparam B2_DEPTH = 8;
    localparam B2_ADDRW = 3;
    localparam B2_SCRW  = WF_W + W + B2_BINW; // 16

    reg clk;
    initial clk = 1'b0;
    always #5 clk = ~clk;

    // -------------------------------------------------------------------------
    // Primary DUT signals
    // -------------------------------------------------------------------------
    reg                       rst;
    reg                       wf_shift_en;
    reg  [WF_W-1:0]           wf_bin_data;
    reg                       wf_commit;
    reg  [BEAM_W-1:0]         wf_beam;
    reg  [ADDR_W-1:0]         wf_addr;
    reg                       tpl_we;
    reg  [TPL_W-1:0]          tpl_idx;
    reg  [BIN_W-1:0]          tpl_bin;
    reg  [W-1:0]              tpl_val;
    reg                       start;
    reg  [ADDR_W:0]           n_pulses;
    wire                      busy;
    wire                      done;
    reg  [BEAM_W-1:0]         rd_beam;
    reg  [ADDR_W-1:0]         rd_addr;
    wire [15:0]               rd_out_word;
    wire signed [SCORE_W-1:0] rd_best_score;
    wire [ADDR_W-1:0]         rd_best_pulse;
    wire [TPL_W-1:0]          rd_best_echo1;
    wire [TPL_W-1:0]          rd_best_echo2;

    lidar_echo_decomp #(
        .N_BEAMS  (N_BEAMS),
        .BEAM_W   (BEAM_W),
        .N_TPL    (N_TPL),
        .TPL_W    (TPL_W),
        .N_BINS   (N_BINS),
        .BIN_W    (BIN_W),
        .WF_W     (WF_W),
        .W        (W),
        .WF_DEPTH (WF_DEPTH),
        .ADDR_W   (ADDR_W)
    ) dut (
        .clk           (clk),
        .rst           (rst),
        .wf_shift_en   (wf_shift_en),
        .wf_bin_data   (wf_bin_data),
        .wf_commit     (wf_commit),
        .wf_beam       (wf_beam),
        .wf_addr       (wf_addr),
        .tpl_we        (tpl_we),
        .tpl_idx       (tpl_idx),
        .tpl_bin       (tpl_bin),
        .tpl_val       (tpl_val),
        .start         (start),
        .n_pulses      (n_pulses),
        .busy          (busy),
        .done          (done),
        .rd_beam       (rd_beam),
        .rd_addr       (rd_addr),
        .rd_out_word   (rd_out_word),
        .rd_best_score (rd_best_score),
        .rd_best_pulse (rd_best_pulse),
        .rd_best_echo1 (rd_best_echo1),
        .rd_best_echo2 (rd_best_echo2)
    );

    // -------------------------------------------------------------------------
    // Secondary DUT signals
    // -------------------------------------------------------------------------
    reg                       rst2;
    reg                       wf2_shift_en;
    reg  [WF_W-1:0]           wf2_bin_data;
    reg                       wf2_commit;
    reg  [B2_BEAMW-1:0]       wf2_beam;
    reg  [B2_ADDRW-1:0]       wf2_addr;
    reg                       tpl2_we;
    reg  [B2_TPLW-1:0]        tpl2_idx;
    reg  [B2_BINW-1:0]        tpl2_bin;
    reg  [W-1:0]              tpl2_val;
    reg                       start2;
    reg  [B2_ADDRW:0]         n_pulses2;
    wire                      busy2;
    wire                      done2;
    reg  [B2_BEAMW-1:0]       rd2_beam;
    reg  [B2_ADDRW-1:0]       rd2_addr;
    wire [15:0]               rd2_out_word;
    wire signed [B2_SCRW-1:0] rd2_best_score;
    wire [B2_ADDRW-1:0]       rd2_best_pulse;
    wire [B2_TPLW-1:0]        rd2_best_echo1;
    wire [B2_TPLW-1:0]        rd2_best_echo2;

    lidar_echo_decomp #(
        .N_BEAMS  (B2_BEAMS),
        .BEAM_W   (B2_BEAMW),
        .N_TPL    (B2_TPL),
        .TPL_W    (B2_TPLW),
        .N_BINS   (B2_BINS),
        .BIN_W    (B2_BINW),
        .WF_W     (WF_W),
        .W        (W),
        .WF_DEPTH (B2_DEPTH),
        .ADDR_W   (B2_ADDRW)
    ) dut2 (
        .clk           (clk),
        .rst           (rst2),
        .wf_shift_en   (wf2_shift_en),
        .wf_bin_data   (wf2_bin_data),
        .wf_commit     (wf2_commit),
        .wf_beam       (wf2_beam),
        .wf_addr       (wf2_addr),
        .tpl_we        (tpl2_we),
        .tpl_idx       (tpl2_idx),
        .tpl_bin       (tpl2_bin),
        .tpl_val       (tpl2_val),
        .start         (start2),
        .n_pulses      (n_pulses2),
        .busy          (busy2),
        .done          (done2),
        .rd_beam       (rd2_beam),
        .rd_addr       (rd2_addr),
        .rd_out_word   (rd2_out_word),
        .rd_best_score (rd2_best_score),
        .rd_best_pulse (rd2_best_pulse),
        .rd_best_echo1 (rd2_best_echo1),
        .rd_best_echo2 (rd2_best_echo2)
    );

    // =========================================================================
    // Golden model storage (Primary DUT)
    // =========================================================================
    integer g_tpl [0:N_TPL-1][0:N_BINS-1];
    integer g_wf  [0:N_BEAMS-1][0:WF_DEPTH-1][0:N_BINS-1];
    reg [15:0] g_out_mem [0:N_BEAMS-1][0:WF_DEPTH-1];
    integer g_best_score [0:N_BEAMS-1];
    integer g_best_pulse [0:N_BEAMS-1];
    integer g_best_echo1 [0:N_BEAMS-1];
    integer g_best_echo2 [0:N_BEAMS-1];

    // Golden model storage (Secondary DUT)
    integer g2_tpl [0:B2_TPL-1][0:B2_BINS-1];
    integer g2_wf  [0:B2_BEAMS-1][0:B2_DEPTH-1][0:B2_BINS-1];
    reg [15:0] g2_out_mem [0:B2_BEAMS-1][0:B2_DEPTH-1];
    integer g2_best_score [0:B2_BEAMS-1];
    integer g2_best_pulse [0:B2_BEAMS-1];
    integer g2_best_echo1 [0:B2_BEAMS-1];
    integer g2_best_echo2 [0:B2_BEAMS-1];

    integer errors;
    integer seed;

    // =========================================================================
    // Helper functions and tasks (Primary DUT)
    // =========================================================================
    function integer rand_signed;
        input integer min_v;
        input integer max_v;
        integer span, r;
        begin
            span = max_v - min_v + 1;
            r = $random(seed);
            if (r < 0) r = -r;
            rand_signed = min_v + (r % span);
        end
    endfunction

    task load_tpl;
        input integer t_idx;
        input integer b_idx;
        input integer val;
        begin
            g_tpl[t_idx][b_idx] = val;
            @(negedge clk);
            tpl_we  = 1'b1;
            tpl_idx = t_idx[TPL_W-1:0];
            tpl_bin = b_idx[BIN_W-1:0];
            tpl_val = val[W-1:0];
            @(posedge clk);
            #1;
            @(negedge clk);
            tpl_we = 1'b0;
        end
    endtask

    task load_waveform;
        input integer bm;
        input integer addr;
        integer b;
        begin
            for (b = 0; b < N_BINS; b = b + 1) begin
                @(negedge clk);
                wf_shift_en = 1'b1;
                wf_bin_data = g_wf[bm][addr][b][WF_W-1:0];
                @(posedge clk);
                #1;
            end
            @(negedge clk);
            wf_shift_en = 1'b0;
            wf_commit   = 1'b1;
            wf_beam     = bm[BEAM_W-1:0];
            wf_addr     = addr[ADDR_W-1:0];
            @(posedge clk);
            #1;
            @(negedge clk);
            wf_commit = 1'b0;
        end
    endtask

    task compute_golden;
        input integer n_req;
        integer n_eff, bm, p, t, b, acc;
        integer e1_s, e1_id, e2_s, e2_id;
        reg signed [SCORE_W-1:0] e1_bits;
        begin
            n_eff = (n_req > WF_DEPTH) ? WF_DEPTH : n_req;
            for (bm = 0; bm < N_BEAMS; bm = bm + 1) begin
                g_best_score[bm] = 0;
                g_best_pulse[bm] = 0;
                g_best_echo1[bm] = 0;
                g_best_echo2[bm] = 0;

                for (p = 0; p < n_eff; p = p + 1) begin
                    e1_id = 0;
                    e1_s  = 0;
                    for (t = 0; t < N_TPL; t = t + 1) begin
                        acc = 0;
                        for (b = 0; b < N_BINS; b = b + 1)
                            acc = acc + g_wf[bm][p][b] * g_tpl[t][b];
                        if (t == 0 || acc > e1_s) begin
                            e1_s  = acc;
                            e1_id = t;
                        end
                    end

                    e2_id = -1;
                    e2_s  = 0;
                    for (t = 0; t < N_TPL; t = t + 1) begin
                        if (t != e1_id) begin
                            acc = 0;
                            for (b = 0; b < N_BINS; b = b + 1)
                                acc = acc + g_wf[bm][p][b] * g_tpl[t][b];
                            if (e2_id == -1 || acc > e2_s) begin
                                e2_s  = acc;
                                e2_id = t;
                            end
                        end
                    end

                    e1_bits = e1_s[SCORE_W-1:0];
                    g_out_mem[bm][p] = {e1_id[3:0], e2_id[3:0], e1_bits[SCORE_W-1 : SCORE_W-8]};

                    if (p == 0 || e1_s > g_best_score[bm]) begin
                        g_best_score[bm] = e1_s;
                        g_best_pulse[bm] = p;
                        g_best_echo1[bm] = e1_id;
                        g_best_echo2[bm] = e2_id;
                    end
                end
            end
        end
    endtask

    task run_scan;
        input integer n_req;
        input integer test_busy_ignore;
        integer cyc;
        begin
            @(negedge clk);
            start    = 1'b1;
            n_pulses = n_req[ADDR_W:0];
            @(posedge clk);
            #1;
            if (!busy || done) begin
                $display("FAIL: expected busy=1, done=0 right after start (got busy=%b done=%b)", busy, done);
                errors = errors + 1;
            end
            @(negedge clk);
            start = 1'b0;

            cyc = 0;
            while (busy && cyc < 500) begin
                if (test_busy_ignore && cyc == 1) begin
                    @(negedge clk);
                    start    = 1'b1;
                    n_pulses = 5'd1;
                    @(posedge clk);
                    #1;
                    @(negedge clk);
                    start = 1'b0;
                end else begin
                    @(posedge clk);
                    #1;
                end
                cyc = cyc + 1;
            end

            if (busy || !done) begin
                $display("FAIL: scan did not finish cleanly (busy=%b done=%b cyc=%0d)", busy, done, cyc);
                errors = errors + 1;
            end
        end
    endtask

    // Back-to-back pipelined 3-cycle aligned readout verification
    task verify_all_outputs;
        input integer check_pulses;
        integer total_q, q, bm, p, bm_chk, p_chk;
        integer q_bm [0:N_BEAMS*WF_DEPTH-1];
        integer q_p  [0:N_BEAMS*WF_DEPTH-1];
        begin
            total_q = 0;
            for (bm = 0; bm < N_BEAMS; bm = bm + 1) begin
                for (p = 0; p < check_pulses; p = p + 1) begin
                    q_bm[total_q] = bm;
                    q_p[total_q]  = p;
                    total_q       = total_q + 1;
                end
            end

            for (q = 0; q < total_q + 2; q = q + 1) begin
                @(negedge clk);
                if (q < total_q) begin
                    rd_beam = q_bm[q][BEAM_W-1:0];
                    rd_addr = q_p[q][ADDR_W-1:0];
                end
                @(posedge clk);
                #1;
                if (q >= 2) begin
                    bm_chk = q_bm[q - 2];
                    p_chk  = q_p[q - 2];
                    if (rd_out_word !== g_out_mem[bm_chk][p_chk]) begin
                        $display("FAIL: beam=%0d pulse=%0d out_word got=0x%04h exp=0x%04h",
                                 bm_chk, p_chk, rd_out_word, g_out_mem[bm_chk][p_chk]);
                        errors = errors + 1;
                    end
                    if ($signed(rd_best_score) !== g_best_score[bm_chk]) begin
                        $display("FAIL: beam=%0d best_score got=%0d exp=%0d",
                                 bm_chk, $signed(rd_best_score), g_best_score[bm_chk]);
                        errors = errors + 1;
                    end
                    if (rd_best_pulse !== g_best_pulse[bm_chk][ADDR_W-1:0]) begin
                        $display("FAIL: beam=%0d best_pulse got=%0d exp=%0d",
                                 bm_chk, rd_best_pulse, g_best_pulse[bm_chk]);
                        errors = errors + 1;
                    end
                    if (rd_best_echo1 !== g_best_echo1[bm_chk][TPL_W-1:0]) begin
                        $display("FAIL: beam=%0d best_echo1 got=%0d exp=%0d",
                                 bm_chk, rd_best_echo1, g_best_echo1[bm_chk]);
                        errors = errors + 1;
                    end
                    if (rd_best_echo2 !== g_best_echo2[bm_chk][TPL_W-1:0]) begin
                        $display("FAIL: beam=%0d best_echo2 got=%0d exp=%0d",
                                 bm_chk, rd_best_echo2, g_best_echo2[bm_chk]);
                        errors = errors + 1;
                    end
                end
            end
        end
    endtask

    // =========================================================================
    // Helper tasks (Secondary DUT: multi-group readout + TPL_W < 4)
    // =========================================================================
    task load_tpl2;
        input integer t_idx;
        input integer b_idx;
        input integer val;
        begin
            g2_tpl[t_idx][b_idx] = val;
            @(negedge clk);
            tpl2_we  = 1'b1;
            tpl2_idx = t_idx[B2_TPLW-1:0];
            tpl2_bin = b_idx[B2_BINW-1:0];
            tpl2_val = val[W-1:0];
            @(posedge clk);
            #1;
            @(negedge clk);
            tpl2_we = 1'b0;
        end
    endtask

    task load_waveform2;
        input integer bm;
        input integer addr;
        integer b;
        begin
            for (b = 0; b < B2_BINS; b = b + 1) begin
                @(negedge clk);
                wf2_shift_en = 1'b1;
                wf2_bin_data = g2_wf[bm][addr][b][WF_W-1:0];
                @(posedge clk);
                #1;
            end
            @(negedge clk);
            wf2_shift_en = 1'b0;
            wf2_commit   = 1'b1;
            wf2_beam     = bm[B2_BEAMW-1:0];
            wf2_addr     = addr[B2_ADDRW-1:0];
            @(posedge clk);
            #1;
            @(negedge clk);
            wf2_commit = 1'b0;
        end
    endtask

    task run_and_verify_dut2;
        integer bm, p, t, b, acc, e1_s, e1_id, e2_s, e2_id, cyc;
        integer total_q, q, bm_chk, p_chk;
        integer q_bm [0:B2_BEAMS*B2_DEPTH-1];
        integer q_p  [0:B2_BEAMS*B2_DEPTH-1];
        reg signed [B2_SCRW-1:0] e1_bits;
        reg [3:0] e1_4, e2_4;
        begin
            for (t = 0; t < B2_TPL; t = t + 1)
                for (b = 0; b < B2_BINS; b = b + 1)
                    load_tpl2(t, b, rand_signed(-32, 31));

            for (bm = 0; bm < B2_BEAMS; bm = bm + 1)
                for (p = 0; p < B2_DEPTH; p = p + 1) begin
                    for (b = 0; b < B2_BINS; b = b + 1)
                        g2_wf[bm][p][b] = rand_signed(-128, 127);
                    load_waveform2(bm, p);
                end

            // Compute golden
            for (bm = 0; bm < B2_BEAMS; bm = bm + 1) begin
                g2_best_score[bm] = 0;
                g2_best_pulse[bm] = 0;
                g2_best_echo1[bm] = 0;
                g2_best_echo2[bm] = 0;
                for (p = 0; p < B2_DEPTH; p = p + 1) begin
                    e1_id = 0;
                    e1_s  = 0;
                    for (t = 0; t < B2_TPL; t = t + 1) begin
                        acc = 0;
                        for (b = 0; b < B2_BINS; b = b + 1)
                            acc = acc + g2_wf[bm][p][b] * g2_tpl[t][b];
                        if (t == 0 || acc > e1_s) begin
                            e1_s  = acc;
                            e1_id = t;
                        end
                    end
                    e2_id = -1;
                    e2_s  = 0;
                    for (t = 0; t < B2_TPL; t = t + 1) begin
                        if (t != e1_id) begin
                            acc = 0;
                            for (b = 0; b < B2_BINS; b = b + 1)
                                acc = acc + g2_wf[bm][p][b] * g2_tpl[t][b];
                            if (e2_id == -1 || acc > e2_s) begin
                                e2_s  = acc;
                                e2_id = t;
                            end
                        end
                    end
                    e1_bits = e1_s[B2_SCRW-1:0];
                    e1_4    = {1'b0, e1_id[B2_TPLW-1:0]};
                    e2_4    = {1'b0, e2_id[B2_TPLW-1:0]};
                    g2_out_mem[bm][p] = {e1_4, e2_4, e1_bits[B2_SCRW-1 : B2_SCRW-8]};
                    if (p == 0 || e1_s > g2_best_score[bm]) begin
                        g2_best_score[bm] = e1_s;
                        g2_best_pulse[bm] = p;
                        g2_best_echo1[bm] = e1_id;
                        g2_best_echo2[bm] = e2_id;
                    end
                end
            end

            // Run scan on dut2
            @(negedge clk);
            start2    = 1'b1;
            n_pulses2 = B2_DEPTH[B2_ADDRW:0];
            @(posedge clk);
            #1;
            @(negedge clk);
            start2 = 1'b0;
            cyc = 0;
            while (busy2 && cyc < 200) begin
                @(posedge clk);
                #1;
                cyc = cyc + 1;
            end
            if (busy2 || !done2) begin
                $display("FAIL: dut2 scan did not complete cleanly");
                errors = errors + 1;
            end

            // Pipelined readout check across all 10 beams (group 0: 0..7, group 1: 8..9)
            total_q = 0;
            for (bm = 0; bm < B2_BEAMS; bm = bm + 1)
                for (p = 0; p < B2_DEPTH; p = p + 1) begin
                    q_bm[total_q] = bm;
                    q_p[total_q]  = p;
                    total_q       = total_q + 1;
                end

            for (q = 0; q < total_q + 2; q = q + 1) begin
                @(negedge clk);
                if (q < total_q) begin
                    rd2_beam = q_bm[q][B2_BEAMW-1:0];
                    rd2_addr = q_p[q][B2_ADDRW-1:0];
                end
                @(posedge clk);
                #1;
                if (q >= 2) begin
                    bm_chk = q_bm[q - 2];
                    p_chk  = q_p[q - 2];
                    if (rd2_out_word !== g2_out_mem[bm_chk][p_chk]) begin
                        $display("FAIL[dut2]: beam=%0d pulse=%0d out_word got=0x%04h exp=0x%04h",
                                 bm_chk, p_chk, rd2_out_word, g2_out_mem[bm_chk][p_chk]);
                        errors = errors + 1;
                    end
                    if ($signed(rd2_best_score) !== g2_best_score[bm_chk]) begin
                        $display("FAIL[dut2]: beam=%0d best_score got=%0d exp=%0d",
                                 bm_chk, $signed(rd2_best_score), g2_best_score[bm_chk]);
                        errors = errors + 1;
                    end
                    if (rd2_best_pulse !== g2_best_pulse[bm_chk][B2_ADDRW-1:0]) begin
                        $display("FAIL[dut2]: beam=%0d best_pulse got=%0d exp=%0d",
                                 bm_chk, rd2_best_pulse, g2_best_pulse[bm_chk]);
                        errors = errors + 1;
                    end
                    if (rd2_best_echo1 !== g2_best_echo1[bm_chk][B2_TPLW-1:0]) begin
                        $display("FAIL[dut2]: beam=%0d best_echo1 got=%0d exp=%0d",
                                 bm_chk, rd2_best_echo1, g2_best_echo1[bm_chk]);
                        errors = errors + 1;
                    end
                    if (rd2_best_echo2 !== g2_best_echo2[bm_chk][B2_TPLW-1:0]) begin
                        $display("FAIL[dut2]: beam=%0d best_echo2 got=%0d exp=%0d",
                                 bm_chk, rd2_best_echo2, g2_best_echo2[bm_chk]);
                        errors = errors + 1;
                    end
                end
            end
        end
    endtask

    // =========================================================================
    // Main test sequence
    // =========================================================================
    integer bm, p, t, b, trial, n_rand;
    integer center, dist_c, v;

    initial begin
        errors      = 0;
        seed        = 32'h1A2B_3C4D;

        rst         = 1'b1;
        wf_shift_en = 1'b0;
        wf_bin_data = {WF_W{1'b0}};
        wf_commit   = 1'b0;
        wf_beam     = {BEAM_W{1'b0}};
        wf_addr     = {ADDR_W{1'b0}};
        tpl_we      = 1'b0;
        tpl_idx     = {TPL_W{1'b0}};
        tpl_bin     = {BIN_W{1'b0}};
        tpl_val     = {W{1'b0}};
        start       = 1'b0;
        n_pulses    = {(ADDR_W+1){1'b0}};
        rd_beam     = {BEAM_W{1'b0}};
        rd_addr     = {ADDR_W{1'b0}};

        rst2         = 1'b1;
        wf2_shift_en = 1'b0;
        wf2_bin_data = {WF_W{1'b0}};
        wf2_commit   = 1'b0;
        wf2_beam     = {B2_BEAMW{1'b0}};
        wf2_addr     = {B2_ADDRW{1'b0}};
        tpl2_we      = 1'b0;
        tpl2_idx     = {B2_TPLW{1'b0}};
        tpl2_bin     = {B2_BINW{1'b0}};
        tpl2_val     = {W{1'b0}};
        start2       = 1'b0;
        n_pulses2    = {(B2_ADDRW+1){1'b0}};
        rd2_beam     = {B2_BEAMW{1'b0}};
        rd2_addr     = {B2_ADDRW{1'b0}};

        repeat (4) @(posedge clk);
        @(negedge clk);
        rst  = 1'b0;
        rst2 = 1'b0;
        @(posedge clk);

        // ---------------------------------------------------------------------
        // Test 1: Realistic Gaussian canopy/ground echo templates & waveforms
        // ---------------------------------------------------------------------
        for (t = 0; t < N_TPL; t = t + 1) begin
            center = t % N_BINS;
            for (b = 0; b < N_BINS; b = b + 1) begin
                dist_c = (b >= center) ? (b - center) : (center - b);
                if (t < 8) begin
                    // Narrow ground-return Gaussian (zero-mean background subtracted)
                    if (dist_c == 0)      v = 28;
                    else if (dist_c == 1) v = 12;
                    else if (dist_c == 2) v = -2;
                    else                  v = -6;
                end else begin
                    // Broad canopy-return Gaussian
                    if (dist_c == 0)      v = 20;
                    else if (dist_c == 1) v = 16;
                    else if (dist_c == 2) v = 8;
                    else                  v = -8;
                end
                load_tpl(t, b, v);
            end
        end

        for (bm = 0; bm < N_BEAMS; bm = bm + 1) begin
            for (p = 0; p < WF_DEPTH; p = p + 1) begin
                for (b = 0; b < N_BINS; b = b + 1) begin
                    if (p == 0) begin
                        g_wf[bm][p][b] = 0;
                    end else begin
                        // Dual-echo superposition (primary peak + secondary peak)
                        v = ((b == ((p + bm) % N_BINS)) ? 90 : 0)
                          + ((b == ((p + bm + 3) % N_BINS)) ? 55 : 0)
                          - 15;
                        g_wf[bm][p][b] = v;
                    end
                end
                load_waveform(bm, p);
            end
        end

        compute_golden(WF_DEPTH);
        run_scan(WF_DEPTH, 0);
        verify_all_outputs(WF_DEPTH);

        // ---------------------------------------------------------------------
        // Test 2: Template & pulse tie-breaking (lowest-ID wins ties on both)
        // ---------------------------------------------------------------------
        // Make templates {3, 7, 11, 15} identical high, {2, 5, 14} identical mid,
        // others lower -> verify echo1_id = 3, echo2_id = 7; also test unique top
        // at template 9 with second-place tie at {2, 5, 14} -> echo1=9, echo2=2.
        for (t = 0; t < N_TPL; t = t + 1) begin
            for (b = 0; b < N_BINS; b = b + 1) begin
                if (t == 3 || t == 7 || t == 11 || t == 15)
                    v = (b == 0) ? 20 : 10;
                else if (t == 2 || t == 5 || t == 14)
                    v = (b == 0) ? 15 : 8;
                else if (t == 9)
                    v = (b == 7) ? 31 : 2;
                else
                    v = -10;
                load_tpl(t, b, v);
            end
        end

        for (bm = 0; bm < N_BEAMS; bm = bm + 1) begin
            for (p = 0; p < WF_DEPTH; p = p + 1) begin
                for (b = 0; b < N_BINS; b = b + 1) begin
                    if (p == 2 || p == 5 || p == 10) begin
                        // Exact same waveform on pulses 2, 5, 10 -> pulse tie-breaking (best_pulse = 2)
                        g_wf[bm][p][b] = (b == 0) ? 100 : 20;
                    end else if (p == 3) begin
                        // Triggers unique top at template 9, tied second place at {3,7,11,15}
                        g_wf[bm][p][b] = (b == 7) ? 120 : 1;
                    end else begin
                        g_wf[bm][p][b] = 5;
                    end
                end
                load_waveform(bm, p);
            end
        end

        compute_golden(WF_DEPTH);
        run_scan(WF_DEPTH, 0);
        verify_all_outputs(WF_DEPTH);

        // ---------------------------------------------------------------------
        // Test 3: All-negative scores & extreme signed boundaries
        // ---------------------------------------------------------------------
        for (t = 0; t < N_TPL; t = t + 1) begin
            for (b = 0; b < N_BINS; b = b + 1) begin
                if (t == 0)       v = 31;
                else if (t == 1)  v = 30;
                else if (t == 15) v = 29;
                else if (t == 12) v = -32;
                else              v = 31;
                load_tpl(t, b, v);
            end
        end

        for (bm = 0; bm < N_BEAMS; bm = bm + 1) begin
            for (p = 0; p < WF_DEPTH; p = p + 1) begin
                for (b = 0; b < N_BINS; b = b + 1) begin
                    if (bm == 0) begin
                        // All templates yield negative scores except t=12 (make t=12 positive on p=4 only)
                        // Wait: for bm=1 make EVERY template strictly negative!
                        g_wf[bm][p][b] = (p == 4) ? -128 : -100;
                    end else if (bm == 1) begin
                        // Positive waveforms with all-negative templates? Let's test in next sub-pass!
                        g_wf[bm][p][b] = -128; // -128 * -32 * 8 = +32768 (max positive 17-bit)
                    end else begin
                        g_wf[bm][p][b] = -10 - p;
                    end
                end
                load_waveform(bm, p);
            end
        end

        compute_golden(WF_DEPTH);
        run_scan(WF_DEPTH, 0);
        verify_all_outputs(WF_DEPTH);

        // Strictly all-negative across ALL 16 templates and ALL pulses (no positive scores anywhere)
        for (t = 0; t < N_TPL; t = t + 1)
            for (b = 0; b < N_BINS; b = b + 1)
                load_tpl(t, b, (t == 6 || t == 13) ? -2 : ((t == 4) ? -1 : -31));

        for (bm = 0; bm < N_BEAMS; bm = bm + 1)
            for (p = 0; p < WF_DEPTH; p = p + 1) begin
                for (b = 0; b < N_BINS; b = b + 1)
                    g_wf[bm][p][b] = (p == 9) ? 10 : ((p == 11) ? 10 : 120);
                load_waveform(bm, p);
            end

        compute_golden(WF_DEPTH);
        run_scan(WF_DEPTH, 0);
        verify_all_outputs(WF_DEPTH);

        // ---------------------------------------------------------------------
        // Test 4: Scan edge cases (n=0, n=1, partial n=7, overflow clamp + busy ignore)
        // ---------------------------------------------------------------------
        // n_pulses = 0: clears best_* to 0, leaves previous out_mem intact
        compute_golden(0);
        run_scan(0, 0);
        verify_all_outputs(WF_DEPTH);

        // n_pulses = 1
        for (bm = 0; bm < N_BEAMS; bm = bm + 1) begin
            for (b = 0; b < N_BINS; b = b + 1)
                g_wf[bm][0][b] = rand_signed(-128, 127);
            load_waveform(bm, 0);
        end
        compute_golden(1);
        run_scan(1, 0);
        verify_all_outputs(WF_DEPTH);

        // Partial scan n_pulses = 7 (pulses 7..15 in out_mem remain from prior scan)
        for (bm = 0; bm < N_BEAMS; bm = bm + 1)
            for (p = 0; p < 7; p = p + 1) begin
                for (b = 0; b < N_BINS; b = b + 1)
                    g_wf[bm][p][b] = rand_signed(-128, 127);
                load_waveform(bm, p);
            end
        compute_golden(7);
        run_scan(7, 0);
        verify_all_outputs(WF_DEPTH);

        // Overflow clamp: n_pulses = WF_DEPTH + 5, plus spurious start pulse while busy
        compute_golden(WF_DEPTH + 5);
        run_scan(WF_DEPTH + 5, 1);
        verify_all_outputs(WF_DEPTH);

        // ---------------------------------------------------------------------
        // Test 5: 15 randomized trials against exact golden model
        // ---------------------------------------------------------------------
        for (trial = 0; trial < 15; trial = trial + 1) begin
            for (t = 0; t < N_TPL; t = t + 1)
                for (b = 0; b < N_BINS; b = b + 1)
                    load_tpl(t, b, rand_signed(-32, 31));

            for (bm = 0; bm < N_BEAMS; bm = bm + 1)
                for (p = 0; p < WF_DEPTH; p = p + 1) begin
                    for (b = 0; b < N_BINS; b = b + 1)
                        g_wf[bm][p][b] = rand_signed(-128, 127);
                    load_waveform(bm, p);
                end

            n_rand = rand_signed(1, WF_DEPTH);
            compute_golden(n_rand);
            run_scan(n_rand, 0);
            verify_all_outputs(WF_DEPTH);
        end

        // ---------------------------------------------------------------------
        // Test 6: Secondary DUT (multi-group non-power-of-2 readout + TPL_W < 4)
        // ---------------------------------------------------------------------
        run_and_verify_dut2();

        if (errors == 0) begin
            $display("PASS");
        end else begin
            $display("FAIL: %0d errors", errors);
        end
        $finish;
    end
endmodule
