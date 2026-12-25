`timescale 1ns/1ps

module tb_xrd_crystal_index;
    localparam N_BANK    = 4;
    localparam BANK_W    = 2;
    localparam N_BINS    = 8;
    localparam LOG_BINS  = 3;
    localparam W         = 8;
    localparam LIB_DEPTH = 16;
    localparam ADDR_W    = 4;
    localparam DOT_W     = 2*W + LOG_BINS; // 19

    reg                 clk;
    reg                 rst;
    reg  [W-1:0]        din;
    reg                 lib_shift_en;
    reg                 lib_commit;
    reg  [ADDR_W-1:0]   lib_addr;
    reg                 q_we;
    reg  [LOG_BINS-1:0] q_bin;
    reg                 norm_shift_en;
    reg  [1:0]          noise_gate;
    reg  [BANK_W-1:0]   bank_sel;
    reg                 start;
    reg  [ADDR_W:0]     n_phases;
    wire                busy;
    wire                done;
    wire [DOT_W-1:0]    rd_best_dot;
    wire [ADDR_W-1:0]   rd_best_id;
    wire [15:0]         rd_rfactor;

    xrd_crystal_index #(
        .N_BANK    (N_BANK),
        .N_BINS    (N_BINS),
        .LOG_BINS  (LOG_BINS),
        .W         (W),
        .LIB_DEPTH (LIB_DEPTH),
        .ADDR_W    (ADDR_W)
    ) dut (
        .clk           (clk),
        .rst           (rst),
        .din           (din),
        .lib_shift_en  (lib_shift_en),
        .lib_commit    (lib_commit),
        .lib_addr      (lib_addr),
        .q_we          (q_we),
        .q_bin         (q_bin),
        .norm_shift_en (norm_shift_en),
        .noise_gate    (noise_gate),
        .bank_sel      (bank_sel),
        .start         (start),
        .n_phases      (n_phases),
        .busy          (busy),
        .done          (done),
        .rd_best_dot   (rd_best_dot),
        .rd_best_id    (rd_best_id),
        .rd_rfactor    (rd_rfactor)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Golden shadow memory & query
    reg [W-1:0] golden_lib [0:N_BANK-1][0:LIB_DEPTH-1][0:N_BINS-1];
    reg [W-1:0] golden_q   [0:N_BINS-1];
    reg [DOT_W-1:0] golden_ref_norm;
    integer errors;
    integer seed;

    // Exact integer square root for 64-bit unsigned input
    function [31:0] ref_isqrt;
        input [63:0] val;
        reg [63:0] rem;
        reg [63:0] rem_sh;
        reg [63:0] trial;
        reg [31:0] root;
        integer i;
        begin
            rem  = 64'd0;
            root = 32'd0;
            for (i = 0; i < 32; i = i + 1) begin
                rem_sh = (rem << 2) | ((val >> (62 - 2*i)) & 64'd3);
                trial  = ({32'd0, root} << 2) | 64'd1;
                if (rem_sh >= trial) begin
                    rem  = rem_sh - trial;
                    root = (root << 1) | 32'd1;
                end else begin
                    rem  = rem_sh;
                    root = (root << 1);
                end
            end
            ref_isqrt = root;
        end
    endfunction

    function [15:0] ref_rfactor;
        input [DOT_W-1:0] best_dot;
        input [DOT_W-1:0] norm_q;
        input [DOT_W-1:0] ref_norm;
        reg [63:0] prod;
        reg [31:0] denom;
        reg [63:0] num;
        reg [63:0] qv;
        begin
            prod  = {45'd0, norm_q} * {45'd0, ref_norm};
            denom = ref_isqrt(prod);
            if (denom == 32'd0) begin
                ref_rfactor = 16'd0;
            end else if ({13'd0, best_dot} >= denom) begin
                ref_rfactor = 16'hFFFF;
            end else begin
                num = ({45'd0, best_dot} << 16);
                qv  = num / {32'd0, denom};
                ref_rfactor = qv[15:0];
            end
        end
    endfunction

    function [W-1:0] apply_gate;
        input [W-1:0] v;
        input [1:0]   g;
        begin
            case (g)
                2'd0: apply_gate = v;
                2'd1: apply_gate = (v < 8'd4)  ? 8'd0 : v;
                2'd2: apply_gate = (v < 8'd8)  ? 8'd0 : v;
                2'd3: apply_gate = (v < 8'd16) ? 8'd0 : v;
            endcase
        end
    endfunction

    task reset_dut;
        integer b, p, i;
        begin
            rst           = 1'b1;
            din           = 8'd0;
            lib_shift_en  = 1'b0;
            lib_commit    = 1'b0;
            lib_addr      = {ADDR_W{1'b0}};
            q_we          = 1'b0;
            q_bin         = {LOG_BINS{1'b0}};
            norm_shift_en = 1'b0;
            noise_gate    = 2'd0;
            bank_sel      = {BANK_W{1'b0}};
            start         = 1'b0;
            n_phases      = {(ADDR_W+1){1'b0}};
            golden_ref_norm = ({{(DOT_W-1){1'b0}}, 1'b1} << 16);
            for (i = 0; i < N_BINS; i = i + 1)
                golden_q[i] = 8'd0;
            for (b = 0; b < N_BANK; b = b + 1)
                for (p = 0; p < LIB_DEPTH; p = p + 1)
                    for (i = 0; i < N_BINS; i = i + 1)
                        golden_lib[b][p][i] = 8'd0;
            repeat (3) @(posedge clk);
            @(negedge clk);
            rst = 1'b0;
            @(posedge clk);
        end
    endtask

    task load_pattern;
        input [BANK_W-1:0] bk;
        input [ADDR_W-1:0] addr;
        input [N_BINS*W-1:0] pat;
        integer i;
        begin
            for (i = 0; i < N_BINS; i = i + 1) begin
                golden_lib[bk][addr][i] = pat[i*W +: W];
                @(negedge clk);
                din          = pat[i*W +: W];
                lib_shift_en = 1'b1;
                @(posedge clk);
            end
            @(negedge clk);
            lib_shift_en = 1'b0;
            bank_sel     = bk;
            lib_addr     = addr;
            lib_commit   = 1'b1;
            @(posedge clk);
            @(negedge clk);
            lib_commit   = 1'b0;
        end
    endtask

    task load_query_bin;
        input [LOG_BINS-1:0] idx;
        input [W-1:0]        val;
        begin
            golden_q[idx] = val;
            @(negedge clk);
            q_bin = idx;
            din   = val;
            q_we  = 1'b1;
            @(posedge clk);
            @(negedge clk);
            q_we  = 1'b0;
        end
    endtask

    task load_ref_norm;
        input [DOT_W-1:0] val;
        begin
            golden_ref_norm = val;
            // Shift 3 bytes MSB-first for 19-bit DOT_W
            @(negedge clk);
            din           = {{(24-DOT_W){1'b0}}, val[DOT_W-1:16]};
            norm_shift_en = 1'b1;
            @(posedge clk);
            @(negedge clk);
            din           = val[15:8];
            @(posedge clk);
            @(negedge clk);
            din           = val[7:0];
            @(posedge clk);
            @(negedge clk);
            norm_shift_en = 1'b0;
        end
    endtask

    task run_scan_and_check;
        input [ADDR_W:0] num_p;
        input [1:0]      ng;
        input [127:0]    tag;
        integer bk, p, i, timeout_cnt;
        reg [DOT_W-1:0] exp_norm_q;
        reg [DOT_W-1:0] exp_best_dot;
        reg [ADDR_W-1:0] exp_best_id;
        reg [DOT_W-1:0] dot_acc;
        reg [15:0]      exp_rf;
        reg [W-1:0]     gv;
        integer eff_p;
        begin
            @(negedge clk);
            noise_gate = ng;
            n_phases   = num_p;
            bank_sel   = {BANK_W{1'b0}};
            start      = 1'b1;
            @(posedge clk);
            @(negedge clk);
            start      = 1'b0;

            timeout_cnt = 0;
            while (!done && timeout_cnt < 500) begin
                @(posedge clk);
                timeout_cnt = timeout_cnt + 1;
            end
            if (!done) begin
                $display("FAIL [%0s]: timeout waiting for done", tag);
                errors = errors + 1;
            end

            // Compute expected norm_q
            exp_norm_q = {DOT_W{1'b0}};
            for (i = 0; i < N_BINS; i = i + 1)
                exp_norm_q = exp_norm_q + golden_q[i] * golden_q[i];

            eff_p = (num_p > LIB_DEPTH) ? LIB_DEPTH : num_p;

            for (bk = 0; bk < N_BANK; bk = bk + 1) begin
                // Golden best phase for bank bk
                exp_best_dot = {DOT_W{1'b0}};
                exp_best_id  = {ADDR_W{1'b0}};
                for (p = 0; p < eff_p; p = p + 1) begin
                    dot_acc = {DOT_W{1'b0}};
                    for (i = 0; i < N_BINS; i = i + 1) begin
                        gv = apply_gate(golden_lib[bk][p][i], ng);
                        dot_acc = dot_acc + gv * golden_q[i];
                    end
                    if (dot_acc > exp_best_dot) begin
                        exp_best_dot = dot_acc;
                        exp_best_id  = p[ADDR_W-1:0];
                    end
                end
                exp_rf = ref_rfactor(exp_best_dot, exp_norm_q, golden_ref_norm);

                @(negedge clk);
                bank_sel = bk[BANK_W-1:0];
                // Wait 3-cycle readout latency (stage1 -> stage2 -> rfactor_out)
                repeat (3) @(posedge clk);
                #1;
                if (rd_best_dot !== exp_best_dot || rd_best_id !== exp_best_id || rd_rfactor !== exp_rf) begin
                    $display("FAIL [%0s] bank=%0d: got dot=%0d id=%0d rf=%0d, exp dot=%0d id=%0d rf=%0d (norm_q=%0d ref_norm=%0d)",
                             tag, bk, rd_best_dot, rd_best_id, rd_rfactor,
                             exp_best_dot, exp_best_id, exp_rf, exp_norm_q, golden_ref_norm);
                    errors = errors + 1;
                end
            end
        end
    endtask

    integer t, bk, p, i;
    reg [N_BINS*W-1:0] tmp_pat;
    reg [DOT_W-1:0]    q_norm_exact;
    reg [W-1:0]        q_tmp [0:N_BINS-1];

    initial begin
        errors = 0;
        seed   = 32'h1357_9BDF;
        reset_dut();

        // ---------------------------------------------------------------------
        // Test 1: Exact crystal-phase match (R-factor == 65535) & scaled patterns
        // ---------------------------------------------------------------------
        q_norm_exact = 0;
        for (i = 0; i < N_BINS; i = i + 1) begin
            q_tmp[i] = 8'd20 + i * 8'd20; // 20,40,60,80,100,120,140,160
            load_query_bin(i[LOG_BINS-1:0], q_tmp[i]);
            q_norm_exact = q_norm_exact + q_tmp[i] * q_tmp[i];
        end
        load_ref_norm(q_norm_exact);

        // Bank 0: phase 5 is exact match -> R-factor must be 65535
        // Bank 1: phase 3 is 0.5x scaled -> R-factor must be 32768
        // Bank 2: tie between phase 2 and phase 9 -> phase 2 must win
        // Bank 3: all zeros -> dot=0, id=0, R-factor=0
        for (bk = 0; bk < N_BANK; bk = bk + 1) begin
            for (p = 0; p < LIB_DEPTH; p = p + 1) begin
                tmp_pat = 0;
                if (bk == 0 && p == 5) begin
                    for (i = 0; i < N_BINS; i = i + 1)
                        tmp_pat[i*W +: W] = q_tmp[i];
                end else if (bk == 1 && p == 3) begin
                    for (i = 0; i < N_BINS; i = i + 1)
                        tmp_pat[i*W +: W] = q_tmp[i] >> 1;
                end else if (bk == 2 && (p == 2 || p == 9)) begin
                    for (i = 0; i < N_BINS; i = i + 1)
                        tmp_pat[i*W +: W] = q_tmp[i] >> 2;
                end else if (bk == 0 && p == 1) begin
                    for (i = 0; i < N_BINS; i = i + 1)
                        tmp_pat[i*W +: W] = 8'd5;
                end
                load_pattern(bk[BANK_W-1:0], p[ADDR_W-1:0], tmp_pat);
            end
        end

        run_scan_and_check(LIB_DEPTH[ADDR_W:0], 2'd0, "exact_scaled_tie");

        // Verify explicit expectations for Test 1
        @(negedge clk); bank_sel = 2'd0; repeat (3) @(posedge clk); #1;
        if (rd_best_id !== 4'd5 || rd_rfactor !== 16'd65535) begin
            $display("FAIL [exact_check]: got id=%0d rf=%0d", rd_best_id, rd_rfactor);
            errors = errors + 1;
        end
        @(negedge clk); bank_sel = 2'd1; repeat (3) @(posedge clk); #1;
        if (rd_best_id !== 4'd3 || rd_rfactor !== 16'd32768) begin
            $display("FAIL [half_scale_check]: got id=%0d rf=%0d", rd_best_id, rd_rfactor);
            errors = errors + 1;
        end
        @(negedge clk); bank_sel = 2'd2; repeat (3) @(posedge clk); #1;
        if (rd_best_id !== 4'd2) begin
            $display("FAIL [tie_check]: got id=%0d expected 2", rd_best_id);
            errors = errors + 1;
        end

        // ---------------------------------------------------------------------
        // Test 2: Zero query -> rd_rfactor == 0 (division-by-zero safe)
        // ---------------------------------------------------------------------
        for (i = 0; i < N_BINS; i = i + 1)
            load_query_bin(i[LOG_BINS-1:0], 8'd0);
        run_scan_and_check(LIB_DEPTH[ADDR_W:0], 2'd0, "zero_query");

        // ---------------------------------------------------------------------
        // Test 3: Overwrite query bins & test dark-count noise gate levels 1..3
        // ---------------------------------------------------------------------
        for (i = 0; i < N_BINS; i = i + 1)
            load_query_bin(i[LOG_BINS-1:0], 8'd100 + i * 8'd11);
        // Overwrite bin 3 twice to exercise differential norm_q subtraction
        load_query_bin(3'd3, 8'd255);
        load_query_bin(3'd3, 8'd17);
        load_ref_norm(19'd123456);
        run_scan_and_check(LIB_DEPTH[ADDR_W:0], 2'd1, "gate_1");
        run_scan_and_check(LIB_DEPTH[ADDR_W:0], 2'd2, "gate_2");
        run_scan_and_check(LIB_DEPTH[ADDR_W:0], 2'd3, "gate_3");

        // ---------------------------------------------------------------------
        // Test 4: Zero ref_norm -> rd_rfactor == 0
        // ---------------------------------------------------------------------
        load_ref_norm(19'd0);
        run_scan_and_check(5'd8, 2'd0, "zero_ref_norm");

        // ---------------------------------------------------------------------
        // Test 5: 10 randomized libraries, queries, ref_norms, noise gates, n_phases
        // ---------------------------------------------------------------------
        for (t = 0; t < 10; t = t + 1) begin
            for (bk = 0; bk < N_BANK; bk = bk + 1) begin
                for (p = 0; p < LIB_DEPTH; p = p + 1) begin
                    for (i = 0; i < N_BINS; i = i + 1)
                        tmp_pat[i*W +: W] = $random(seed) & 8'hFF;
                    load_pattern(bk[BANK_W-1:0], p[ADDR_W-1:0], tmp_pat);
                end
            end
            for (i = 0; i < N_BINS; i = i + 1)
                load_query_bin(i[LOG_BINS-1:0], $random(seed) & 8'hFF);
            // Random ref_norm spanning small to large values (including saturation cases)
            load_ref_norm(($random(seed) & 19'h7FFFF));
            run_scan_and_check((($random(seed) & 4'hF) + 5'd1), t[1:0], "rand_trial");
        end

        if (errors == 0) begin
            $display("PASS");
        end else begin
            $display("FAIL: %0d errors", errors);
        end
        $finish;
    end
endmodule
