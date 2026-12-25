`timescale 1ns/1ps

module tb_mass_spec_match;
    localparam N_ENG     = 4;
    localparam ENG_W     = 9;
    localparam N_BINS    = 8;
    localparam LOG_BINS  = 3;
    localparam W         = 8;
    localparam LIB_DEPTH = 16;
    localparam ADDR_W    = 4;
    localparam SCORE_W   = 2 * W + LOG_BINS;

    reg                  clk;
    reg                  rst;
    reg                  lib_shift_en;
    reg  [W-1:0]         lib_bin_data;
    reg                  lib_commit;
    reg  [ENG_W-1:0]     lib_eng;
    reg  [ADDR_W-1:0]    lib_addr;
    reg                  q_we;
    reg  [LOG_BINS-1:0]  q_bin;
    reg  [W-1:0]         q_data;
    reg                  start;
    reg  [ADDR_W:0]      n_spec;
    wire                 busy;
    wire                 done;
    reg  [ENG_W-1:0]     rd_eng;
    wire [SCORE_W-1:0]   rd_best_score;
    wire [ADDR_W-1:0]    rd_best_id;

    mass_spec_match #(
        .N_ENG     (N_ENG),
        .ENG_W     (ENG_W),
        .N_BINS    (N_BINS),
        .LOG_BINS  (LOG_BINS),
        .W         (W),
        .LIB_DEPTH (LIB_DEPTH),
        .ADDR_W    (ADDR_W)
    ) dut (
        .clk           (clk),
        .rst           (rst),
        .lib_shift_en  (lib_shift_en),
        .lib_bin_data  (lib_bin_data),
        .lib_commit    (lib_commit),
        .lib_eng       (lib_eng),
        .lib_addr      (lib_addr),
        .q_we          (q_we),
        .q_bin         (q_bin),
        .q_data        (q_data),
        .start         (start),
        .n_spec        (n_spec),
        .busy          (busy),
        .done          (done),
        .rd_eng        (rd_eng),
        .rd_best_score (rd_best_score),
        .rd_best_id    (rd_best_id)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Golden spectral library and query
    reg [W-1:0] ref_lib [0:N_ENG-1][0:LIB_DEPTH-1][0:N_BINS-1];
    reg [W-1:0] query_v [0:N_BINS-1];

    integer errors;
    integer seed;
    integer e, s, b;

    task load_spectrum;
        input integer eng_idx;
        input integer spec_idx;
        integer bi;
        begin
            // Shift bins 0 .. N_BINS-1 into staging register
            for (bi = 0; bi < N_BINS; bi = bi + 1) begin
                @(negedge clk);
                lib_shift_en = 1'b1;
                lib_bin_data = ref_lib[eng_idx][spec_idx][bi];
                lib_commit   = 1'b0;
            end
            @(negedge clk);
            lib_shift_en = 1'b0;
            lib_commit   = 1'b1;
            lib_eng      = eng_idx[ENG_W-1:0];
            lib_addr     = spec_idx[ADDR_W-1:0];
            @(negedge clk);
            lib_commit   = 1'b0;
        end
    endtask

    task load_query;
        integer bi;
        begin
            for (bi = 0; bi < N_BINS; bi = bi + 1) begin
                @(negedge clk);
                q_we   = 1'b1;
                q_bin  = bi[LOG_BINS-1:0];
                q_data = query_v[bi];
            end
            @(negedge clk);
            q_we = 1'b0;
        end
    endtask

    task run_and_check;
        input integer count;
        input integer test_id;
        integer ei, si, bi;
        integer acc, exp_score, exp_id;
        integer timeout;
        begin
            // Launch search
            @(negedge clk);
            n_spec = count[ADDR_W:0];
            start  = 1'b1;
            @(negedge clk);
            start  = 1'b0;

            // Wait for done pulse
            timeout = 0;
            while (!done) begin
                @(posedge clk);
                #1;
                timeout = timeout + 1;
                if (timeout > 200) begin
                    $display("FAIL test %0d: timeout waiting for done", test_id);
                    $finish;
                end
            end

            if (busy !== 1'b0) begin
                $display("FAIL test %0d: busy still high when done pulsed", test_id);
                errors = errors + 1;
            end

            // Verify all engines via 2-cycle pipelined readout
            for (ei = 0; ei < N_ENG; ei = ei + 1) begin
                exp_score = 0;
                exp_id    = 0;
                for (si = 0; si < count; si = si + 1) begin
                    acc = 0;
                    for (bi = 0; bi < N_BINS; bi = bi + 1) begin
                        acc = acc + (query_v[bi] * ref_lib[ei][si][bi]);
                    end
                    if (acc > exp_score) begin
                        exp_score = acc;
                        exp_id    = si;
                    end
                end

                @(negedge clk);
                rd_eng = ei[ENG_W-1:0];
                // 2-stage readout latency: capture after 2 rising edges
                @(posedge clk);
                @(posedge clk);
                #1;

                if (rd_best_score !== exp_score[SCORE_W-1:0] ||
                    rd_best_id    !== exp_id[ADDR_W-1:0]) begin
                    $display("FAIL test %0d eng %0d: got score=%0d id=%0d, expected score=%0d id=%0d",
                             test_id, ei, rd_best_score, rd_best_id, exp_score, exp_id);
                    errors = errors + 1;
                end
            end
        end
    endtask

    initial begin
        errors       = 0;
        seed         = 32'h5A17_C0DE;
        rst          = 1'b1;
        lib_shift_en = 1'b0;
        lib_bin_data = {W{1'b0}};
        lib_commit   = 1'b0;
        lib_eng      = {ENG_W{1'b0}};
        lib_addr     = {ADDR_W{1'b0}};
        q_we         = 1'b0;
        q_bin        = {LOG_BINS{1'b0}};
        q_data       = {W{1'b0}};
        start        = 1'b0;
        n_spec       = {(ADDR_W+1){1'b0}};
        rd_eng       = {ENG_W{1'b0}};

        repeat (3) @(posedge clk);
        @(negedge clk);
        rst = 1'b0;

        // Populate distinct random reference spectra into all 4 engines
        for (e = 0; e < N_ENG; e = e + 1) begin
            for (s = 0; s < LIB_DEPTH; s = s + 1) begin
                for (b = 0; b < N_BINS; b = b + 1) begin
                    ref_lib[e][s][b] = $random(seed) & 8'hFF;
                end
            end
        end

        // Craft exact-match peak spectrum in eng 0 slot 11 and eng 2 slot 5,
        // and duplicate ties in eng 1 (slots 4 and 12 identical) and eng 3 (slots 2 and 9 identical)
        for (b = 0; b < N_BINS; b = b + 1) begin
            ref_lib[0][11][b] = 8'd200 + b[7:0] * 8'd5;
            ref_lib[2][ 5][b] = 8'd255;
            ref_lib[1][ 4][b] = 8'd240;
            ref_lib[1][12][b] = 8'd240;
            ref_lib[3][ 2][b] = 8'd180;
            ref_lib[3][ 9][b] = 8'd180;
        end
        // Ensure no other slot in eng 1 / eng 3 beats the crafted tie
        for (s = 0; s < LIB_DEPTH; s = s + 1) begin
            if (s != 4 && s != 12) begin
                for (b = 0; b < N_BINS; b = b + 1)
                    ref_lib[1][s][b] = ref_lib[1][s][b] & 8'h7F;
            end
            if (s != 2 && s != 9) begin
                for (b = 0; b < N_BINS; b = b + 1)
                    ref_lib[3][s][b] = ref_lib[3][s][b] & 8'h7F;
            end
        end

        // Load all libraries into BRAMs
        for (e = 0; e < N_ENG; e = e + 1) begin
            for (s = 0; s < LIB_DEPTH; s = s + 1) begin
                load_spectrum(e, s);
            end
        end

        // Query 1: Exact match against eng 0 slot 11 (tests max-range dot product & ties in eng 1/3)
        for (b = 0; b < N_BINS; b = b + 1)
            query_v[b] = ref_lib[0][11][b];
        load_query();
        run_and_check(LIB_DEPTH, 1);

        // Query 2: All-zero query (tests zero scores and tie-breaking -> score=0, id=0 on all engines)
        for (b = 0; b < N_BINS; b = b + 1)
            query_v[b] = 8'd0;
        load_query();
        run_and_check(LIB_DEPTH, 2);

        // Query 3: Random query with explicit ties (and partial scan count = 13)
        for (b = 0; b < N_BINS; b = b + 1)
            query_v[b] = 8'd128 + (b[7:0] * 8'd11);
        load_query();
        run_and_check(13, 3);

        // Query 4: Max-intensity query (all 255) over full depth (checks no overflow in SCORE_W)
        for (b = 0; b < N_BINS; b = b + 1)
            query_v[b] = 8'd255;
        load_query();
        run_and_check(LIB_DEPTH, 4);

        if (errors == 0)
            $display("PASS");
        else
            $display("FAIL (%0d errors)", errors);

        $finish;
    end
endmodule
