`timescale 1ns/1ps

module tb_cryo_em_proj;
    localparam N_ANG     = 4;
    localparam ENG_W     = 2;
    localparam N_PIX     = 8;
    localparam LOG_PIX   = 3;
    localparam W         = 8;
    localparam LIB_DEPTH = 16;
    localparam ADDR_W    = 4;
    localparam CORR_W    = 2 * W + LOG_PIX;

    reg                        clk;
    reg                        rst;
    reg                        proj_shift_en;
    reg  [W-1:0]               proj_pix_data;
    reg                        proj_commit;
    reg  [ENG_W-1:0]           proj_eng;
    reg  [ADDR_W-1:0]          proj_addr;
    reg                        part_we;
    reg  [LOG_PIX-1:0]         part_pix;
    reg  [W-1:0]               part_data;
    reg                        start;
    reg  [ADDR_W:0]            n_proj;
    wire                       busy;
    wire                       done;
    reg  [ENG_W-1:0]           rd_eng;
    wire signed [CORR_W-1:0]   rd_best_corr;
    wire [ADDR_W-1:0]          rd_best_id;

    cryo_em_proj #(
        .N_ANG     (N_ANG),
        .N_PIX     (N_PIX),
        .LOG_PIX   (LOG_PIX),
        .W         (W),
        .LIB_DEPTH (LIB_DEPTH),
        .ADDR_W    (ADDR_W)
    ) dut (
        .clk           (clk),
        .rst           (rst),
        .proj_shift_en (proj_shift_en),
        .proj_pix_data (proj_pix_data),
        .proj_commit   (proj_commit),
        .proj_eng      (proj_eng),
        .proj_addr     (proj_addr),
        .part_we       (part_we),
        .part_pix      (part_pix),
        .part_data     (part_data),
        .start         (start),
        .n_proj        (n_proj),
        .busy          (busy),
        .done          (done),
        .rd_eng        (rd_eng),
        .rd_best_corr  (rd_best_corr),
        .rd_best_id    (rd_best_id)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Golden reference storage: signed 8-bit pixels
    reg signed [W-1:0] ref_lib [0:N_ANG-1][0:LIB_DEPTH-1][0:N_PIX-1];
    reg signed [W-1:0] ref_part [0:N_PIX-1];

    integer errors;
    integer seed;

    task load_projection;
        input integer eng;
        input integer addr;
        integer p;
        begin
            for (p = 0; p < N_PIX; p = p + 1) begin
                @(negedge clk);
                proj_shift_en = 1'b1;
                proj_pix_data = ref_lib[eng][addr][p];
            end
            @(negedge clk);
            proj_shift_en = 1'b0;
            proj_commit   = 1'b1;
            proj_eng      = eng[ENG_W-1:0];
            proj_addr     = addr[ADDR_W-1:0];
            @(negedge clk);
            proj_commit   = 1'b0;
        end
    endtask

    task load_particle;
        integer p;
        begin
            for (p = 0; p < N_PIX; p = p + 1) begin
                @(negedge clk);
                part_we   = 1'b1;
                part_pix  = p[LOG_PIX-1:0];
                part_data = ref_part[p];
            end
            @(negedge clk);
            part_we = 1'b0;
        end
    endtask

    task run_scan_and_check;
        input integer count;
        input [8*32-1:0] label;
        integer e, a, p;
        integer dot, best_c, best_i;
        integer guard;
        begin
            @(negedge clk);
            n_proj = count[ADDR_W:0];
            start  = 1'b1;
            @(negedge clk);
            start  = 1'b0;

            guard = 0;
            while (!done && guard < 1000) begin
                @(posedge clk);
                #1;
                guard = guard + 1;
            end
            if (!done) begin
                $display("FAIL [%0s]: timeout waiting for done", label);
                errors = errors + 1;
            end
            if (busy !== 1'b0) begin
                $display("FAIL [%0s]: busy still high when done asserted", label);
                errors = errors + 1;
            end

            for (e = 0; e < N_ANG; e = e + 1) begin
                if (count == 0) begin
                    best_c = -(1 << (CORR_W - 1));
                    best_i = 0;
                end else begin
                    best_c = 0;
                    best_i = 0;
                    for (a = 0; a < count; a = a + 1) begin
                        dot = 0;
                        for (p = 0; p < N_PIX; p = p + 1) begin
                            dot = dot + ($signed(ref_part[p]) * $signed(ref_lib[e][a][p]));
                        end
                        if (a == 0 || dot > best_c) begin
                            best_c = dot;
                            best_i = a;
                        end
                    end
                end

                // Drive rd_eng and wait 2 clock cycles for 2-stage pipelined readout
                @(negedge clk);
                rd_eng = e[ENG_W-1:0];
                @(posedge clk);
                @(posedge clk);
                #1;

                if ($signed(rd_best_corr) !== best_c || rd_best_id !== best_i[ADDR_W-1:0]) begin
                    $display("FAIL [%0s] eng=%0d: got corr=%0d id=%0d, expected corr=%0d id=%0d",
                             label, e, $signed(rd_best_corr), rd_best_id, best_c, best_i);
                    errors = errors + 1;
                end
            end
        end
    endtask

    integer e, a, p, trial;
    integer rval;

    initial begin
        errors        = 0;
        seed          = 32'h13579BDF;
        rst           = 1'b1;
        proj_shift_en = 1'b0;
        proj_pix_data = 8'd0;
        proj_commit   = 1'b0;
        proj_eng      = 0;
        proj_addr     = 0;
        part_we       = 1'b0;
        part_pix      = 0;
        part_data     = 8'd0;
        start         = 1'b0;
        n_proj        = 0;
        rd_eng        = 0;

        repeat (3) @(posedge clk);
        @(negedge clk);
        rst = 1'b0;

        // -----------------------------------------------------------------
        // Test 1: Directed cases across all 4 engines:
        //   Engine 0: exact match at addr 7 (all +100 * +100 = 80000)
        //   Engine 1: all-negative anti-correlated scores (best is least negative at addr 11)
        //   Engine 2: tie-breaking (addrs 3, 9, 14 have identical max score -> must pick 3)
        //   Engine 3: extreme signed corners (-128 * -128 = +16384 per pixel -> +131072 at addr 15)
        // -----------------------------------------------------------------
        for (p = 0; p < N_PIX; p = p + 1)
            ref_part[p] = 8'sd100;

        // Engine 0: positive & mixed, exact match at addr 7
        for (a = 0; a < LIB_DEPTH; a = a + 1) begin
            for (p = 0; p < N_PIX; p = p + 1) begin
                if (a == 7)
                    ref_lib[0][a][p] = 8'sd100;
                else
                    ref_lib[0][a][p] = ((a * 7 + p * 3) % 90) - 40;
            end
        end

        // Engine 1: strictly negative projections -> all correlations negative!
        // Best should be addr 11 with -1 per pixel (-800 total)
        for (a = 0; a < LIB_DEPTH; a = a + 1) begin
            for (p = 0; p < N_PIX; p = p + 1) begin
                if (a == 11)
                    ref_lib[1][a][p] = -8'sd1;
                else
                    ref_lib[1][a][p] = -8'sd10 - ((a + p) % 50);
            end
        end

        // Engine 2: ties at addrs 3, 9, 14 -> must select lowest ID = 3
        for (a = 0; a < LIB_DEPTH; a = a + 1) begin
            for (p = 0; p < N_PIX; p = p + 1) begin
                if (a == 3 || a == 9 || a == 14)
                    ref_lib[2][a][p] = 8'sd50;
                else
                    ref_lib[2][a][p] = 8'sd10;
            end
        end

        // Engine 3: max negative * positive = -12800/pix vs positive peak at addr 15
        for (a = 0; a < LIB_DEPTH; a = a + 1) begin
            for (p = 0; p < N_PIX; p = p + 1) begin
                if (a == 15)
                    ref_lib[3][a][p] = 8'sd127;
                else
                    ref_lib[3][a][p] = -8'sd128;
            end
        end

        for (e = 0; e < N_ANG; e = e + 1)
            for (a = 0; a < LIB_DEPTH; a = a + 1)
                load_projection(e, a);

        load_particle();
        run_scan_and_check(LIB_DEPTH, "directed_full");

        // -----------------------------------------------------------------
        // Test 2: Extreme -128 * -128 corner (+131072) and all -128 * +127 (-130048)
        // -----------------------------------------------------------------
        for (p = 0; p < N_PIX; p = p + 1)
            ref_part[p] = -8'sd128;

        for (p = 0; p < N_PIX; p = p + 1) begin
            ref_lib[0][0][p] = 8'sd127;   // -130048
            ref_lib[0][1][p] = -8'sd128;  // +131072 (max possible 8-pix signed dot)
            ref_lib[1][0][p] = 8'sd127;   // all negative test on partial scan n_proj=2
            ref_lib[1][1][p] = 8'sd127;   // tie at -130048 -> must pick id 0
        end
        load_projection(0, 0);
        load_projection(0, 1);
        load_projection(1, 0);
        load_projection(1, 1);
        load_particle();
        run_scan_and_check(2, "extreme_signed_2");

        // -----------------------------------------------------------------
        // Test 3: Single projection scan (n_proj = 1) and empty scan (n_proj = 0)
        // -----------------------------------------------------------------
        run_scan_and_check(1, "single_proj");
        run_scan_and_check(0, "empty_proj");

        // -----------------------------------------------------------------
        // Test 4: Randomized trials across full library and partial scans
        // -----------------------------------------------------------------
        for (trial = 0; trial < 8; trial = trial + 1) begin
            for (e = 0; e < N_ANG; e = e + 1) begin
                for (a = 0; a < LIB_DEPTH; a = a + 1) begin
                    for (p = 0; p < N_PIX; p = p + 1) begin
                        rval = $random(seed);
                        ref_lib[e][a][p] = rval[7:0];
                    end
                    load_projection(e, a);
                end
            end
            for (p = 0; p < N_PIX; p = p + 1) begin
                rval = $random(seed);
                ref_part[p] = rval[7:0];
            end
            load_particle();
            run_scan_and_check((trial % 2 == 0) ? LIB_DEPTH : (5 + trial), "random_trial");
        end

        if (errors == 0)
            $display("PASS");
        else
            $display("FAIL: %0d errors", errors);

        $finish;
    end
endmodule
