`timescale 1ns/1ps

module tb_eeg_ica_unmix;
    localparam N_SRC    = 4;
    localparam N_ELEC   = 8;
    localparam LOG_ELEC = 3;
    localparam W        = 8;
    localparam PIPE_LAT = LOG_ELEC + 7; // cycles from frame_commit to out_valid

    reg               clk;
    reg               rst;
    reg               w_we;
    reg  [5:0]        w_src;
    reg  [6:0]        w_elec;
    reg  signed [7:0] w_data;
    reg               thresh_we;
    reg  [15:0]       thresh_val;
    reg               elec_we;
    reg  [6:0]        elec_idx;
    reg  signed [7:0] elec_data;
    reg               frame_commit;
    wire              out_valid;
    reg  [5:0]        rd_src;
    wire signed [15:0] comp_out;
    wire              artifact_any;
    wire [5:0]        artifact_cnt;

    eeg_ica_unmix #(
        .N_SRC    (N_SRC),
        .N_ELEC   (N_ELEC),
        .LOG_ELEC (LOG_ELEC),
        .W        (W)
    ) dut (
        .clk          (clk),
        .rst          (rst),
        .w_we         (w_we),
        .w_src        (w_src),
        .w_elec       (w_elec),
        .w_data       (w_data),
        .thresh_we    (thresh_we),
        .thresh_val   (thresh_val),
        .elec_we      (elec_we),
        .elec_idx     (elec_idx),
        .elec_data    (elec_data),
        .frame_commit (frame_commit),
        .out_valid    (out_valid),
        .rd_src       (rd_src),
        .comp_out     (comp_out),
        .artifact_any (artifact_any),
        .artifact_cnt (artifact_cnt)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Golden model state
    integer g_w [0:N_SRC-1][0:N_ELEC-1];
    integer g_x [0:N_ELEC-1];
    integer g_thresh;
    integer g_comp [0:N_SRC-1];
    integer g_art_cnt;
    integer g_art_any;
    integer errors;
    integer seed;

    task tick;
        begin
            @(posedge clk);
            #1;
        end
    endtask

    task write_weight(input integer s, input integer e, input integer val);
        begin
            w_we   = 1'b1;
            w_src  = s[5:0];
            w_elec = e[6:0];
            w_data = val[7:0];
            g_w[s][e] = val;
            tick;
            w_we   = 1'b0;
        end
    endtask

    task write_elec(input integer e, input integer val);
        begin
            elec_we   = 1'b1;
            elec_idx  = e[6:0];
            elec_data = val[7:0];
            g_x[e]    = val;
            tick;
            elec_we   = 1'b0;
        end
    endtask

    task set_thresh(input integer tval);
        begin
            thresh_we  = 1'b1;
            thresh_val = tval[15:0];
            g_thresh   = tval;
            tick;
            thresh_we  = 1'b0;
        end
    endtask

    task compute_golden;
        integer s, e, acc, shr, absv;
        begin
            g_art_cnt = 0;
            for (s = 0; s < N_SRC; s = s + 1) begin
                acc = 0;
                for (e = 0; e < N_ELEC; e = e + 1)
                    acc = acc + g_w[s][e] * g_x[e];
                shr = (acc + 64) >>> 7;
                if (shr > 32767)
                    shr = 32767;
                else if (shr < -32768)
                    shr = -32768;
                g_comp[s] = shr;
                absv = (shr < 0) ? -shr : shr;
                if (absv > g_thresh)
                    g_art_cnt = g_art_cnt + 1;
            end
            g_art_any = (g_art_cnt > 0) ? 1 : 0;
        end
    endtask

    task commit_and_check(input [127:0] tag);
        integer s, k, got;
        begin
            compute_golden;
            rd_src       = 6'd0;
            frame_commit = 1'b1;
            tick;
            frame_commit = 1'b0;

            // Wait remaining PIPE_LAT - 1 cycles for out_valid
            for (k = 1; k < PIPE_LAT; k = k + 1) begin
                if (out_valid !== 1'b0) begin
                    $display("FAIL [%0s]: early out_valid at cycle %0d", tag, k);
                    errors = errors + 1;
                end
                tick;
            end

            if (out_valid !== 1'b1) begin
                $display("FAIL [%0s]: missing out_valid at cycle %0d", tag, PIPE_LAT);
                errors = errors + 1;
            end

            if (artifact_cnt !== g_art_cnt[5:0]) begin
                $display("FAIL [%0s]: artifact_cnt got=%0d exp=%0d", tag, artifact_cnt, g_art_cnt);
                errors = errors + 1;
            end
            if (artifact_any !== g_art_any[0]) begin
                $display("FAIL [%0s]: artifact_any got=%0d exp=%0d", tag, artifact_any, g_art_any);
                errors = errors + 1;
            end

            // Check rd_src=0 already aligned on out_valid cycle
            got = $signed(comp_out);
            if (got !== g_comp[0]) begin
                $display("FAIL [%0s]: comp[0] aligned got=%0d exp=%0d", tag, got, g_comp[0]);
                errors = errors + 1;
            end

            // Sweep all N_SRC components through the 4-cycle readout mux
            for (s = 0; s < N_SRC; s = s + 1) begin
                rd_src = s[5:0];
                repeat (4) tick;
                got = $signed(comp_out);
                if (got !== g_comp[s]) begin
                    $display("FAIL [%0s]: comp[%0d] got=%0d exp=%0d", tag, s, got, g_comp[s]);
                    errors = errors + 1;
                end
            end
        end
    endtask

    integer s, e, f, rval;
    integer s0_amp, s1_amp, s2_amp, s3_amp;
    integer h0 [0:7], h1 [0:7], h2 [0:7], h3 [0:7];

    initial begin
        errors       = 0;
        seed         = 32'h1357_2468;
        rst          = 1'b1;
        w_we         = 1'b0;
        w_src        = 6'd0;
        w_elec       = 7'd0;
        w_data       = 8'sd0;
        thresh_we    = 1'b0;
        thresh_val   = 16'd0;
        elec_we      = 1'b0;
        elec_idx     = 7'd0;
        elec_data    = 8'sd0;
        frame_commit = 1'b0;
        rd_src       = 6'd0;
        g_thresh     = 0;

        for (s = 0; s < N_SRC; s = s + 1)
            for (e = 0; e < N_ELEC; e = e + 1)
                g_w[s][e] = 0;
        for (e = 0; e < N_ELEC; e = e + 1)
            g_x[e] = 0;

        repeat (3) tick;
        if (out_valid !== 1'b0 || artifact_any !== 1'b0 || artifact_cnt !== 6'd0 || comp_out !== 16'sd0) begin
            $display("FAIL [reset]: outputs not cleared after reset");
            errors = errors + 1;
        end
        rst = 1'b0;
        tick;

        // ------------------------------------------------------------
        // Test 1: Orthogonal Walsh-Hadamard ICA demixing weights
        // 4 orthogonal rows scaled by 16 (sum_e h_i[e]*h_j[e] = 8*delta_ij)
        // With W[k][e] = 16 * h_k[e], s[k] = (sum (16*h_k) * (sum a_j*h_j) + 64) >>> 7 = a_k!
        // ------------------------------------------------------------
        h0[0]= 1; h0[1]= 1; h0[2]= 1; h0[3]= 1; h0[4]= 1; h0[5]= 1; h0[6]= 1; h0[7]= 1;
        h1[0]= 1; h1[1]=-1; h1[2]= 1; h1[3]=-1; h1[4]= 1; h1[5]=-1; h1[6]= 1; h1[7]=-1;
        h2[0]= 1; h2[1]= 1; h2[2]=-1; h2[3]=-1; h2[4]= 1; h2[5]= 1; h2[6]=-1; h2[7]=-1;
        h3[0]= 1; h3[1]=-1; h3[2]=-1; h3[3]= 1; h3[4]= 1; h3[5]=-1; h3[6]=-1; h3[7]= 1;

        for (e = 0; e < N_ELEC; e = e + 1) begin
            write_weight(0, e, 16 * h0[e]);
            write_weight(1, e, 16 * h1[e]);
            write_weight(2, e, 16 * h2[e]);
            write_weight(3, e, 16 * h3[e]);
        end

        // Mix 4 independent neural sources: a = (30, -25, 10, -40)
        s0_amp = 30; s1_amp = -25; s2_amp = 10; s3_amp = -40;
        for (e = 0; e < N_ELEC; e = e + 1)
            write_elec(e, s0_amp*h0[e] + s1_amp*h1[e] + s2_amp*h2[e] + s3_amp*h3[e]);

        // Threshold = 25 -> |30|>25 (hit), |-25|==25 (not hit), |10|<=25, |-40|>25 (hit) => cnt=2
        set_thresh(25);
        commit_and_check("ortho_demix");
        if (g_comp[0] !== 30 || g_comp[1] !== -25 || g_comp[2] !== 10 || g_comp[3] !== -40) begin
            $display("FAIL [ortho_demix]: expected exact source recovery (30,-25,10,-40)");
            errors = errors + 1;
        end
        if (g_art_cnt !== 2) begin
            $display("FAIL [ortho_demix]: expected exactly 2 artifacts at thresh=25");
            errors = errors + 1;
        end

        // Threshold sweep on same weights/electrodes: cnt=0, 1, 3, 4
        set_thresh(40);
        commit_and_check("thresh_0hit");
        set_thresh(39);
        commit_and_check("thresh_1hit");
        set_thresh(24);
        commit_and_check("thresh_3hit");
        set_thresh(9);
        commit_and_check("thresh_4hit");

        // ------------------------------------------------------------
        // Test 2: Extreme signed multiplication corners (-128 * -128, -128 * +127, +127 * +127)
        // ------------------------------------------------------------
        for (e = 0; e < N_ELEC; e = e + 1) begin
            write_weight(0, e, -128);
            write_weight(1, e,  127);
            write_weight(2, e, (e[0] ? -128 : 127));
            write_weight(3, e, (e == 0 ? 64 : 0)); // rounding boundary check
            write_elec(e, -128);
        end
        set_thresh(1000);
        commit_and_check("corner_neg128");

        for (e = 0; e < N_ELEC; e = e + 1)
            write_elec(e, 127);
        set_thresh(1000);
        commit_and_check("corner_pos127");

        // Rounding half-way boundaries (+63->0, +64->1, -64->0, -65->-1)
        for (s = 0; s < N_SRC; s = s + 1)
            for (e = 0; e < N_ELEC; e = e + 1)
                write_weight(s, e, 0);
        for (e = 0; e < N_ELEC; e = e + 1)
            write_elec(e, 0);
        write_elec(0, 1);
        write_weight(0, 0,  63); // +63 -> 0
        write_weight(1, 0,  64); // +64 -> +1
        write_weight(2, 0, -64); // -64 -> 0
        write_weight(3, 0, -65); // -65 -> -1
        set_thresh(0);
        commit_and_check("round_bounds");

        // ------------------------------------------------------------
        // Test 3: 20 random EEG frames (random weights, samples, thresholds)
        // ------------------------------------------------------------
        for (f = 0; f < 20; f = f + 1) begin
            for (s = 0; s < N_SRC; s = s + 1) begin
                for (e = 0; e < N_ELEC; e = e + 1) begin
                    rval = ($random(seed) % 256);
                    if (rval > 127)  rval = rval - 256;
                    if (rval < -128) rval = rval + 256;
                    write_weight(s, e, rval);
                end
            end
            for (e = 0; e < N_ELEC; e = e + 1) begin
                rval = ($random(seed) % 256);
                if (rval > 127)  rval = rval - 256;
                if (rval < -128) rval = rval + 256;
                write_elec(e, rval);
            end
            rval = $random(seed);
            if (rval < 0) rval = -rval;
            set_thresh(rval % 512);
            commit_and_check("rand_frame");
        end

        if (errors == 0)
            $display("PASS");
        else
            $display("FAIL: %0d errors", errors);
        $finish;
    end
endmodule
