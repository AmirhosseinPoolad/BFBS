`timescale 1ns/1ps

module tb_parafac_tensor;

    localparam NI    = 4;
    localparam NJ    = 3;
    localparam NK    = 4;
    localparam R     = 8;
    localparam W     = 6;
    localparam OUT_W = 16;

    reg                 clk;
    reg                 rst;
    reg                 fac_we;
    reg  [1:0]          fac_mode;
    reg  [1:0]          fac_idx;
    reg  [2:0]          fac_rank;
    reg  [W-1:0]        fac_data;
    reg                 eval_en;
    wire                out_valid;
    reg  [1:0]          rd_i;
    reg  [1:0]          rd_j;
    reg  [1:0]          rd_k;
    wire [OUT_W-1:0]    rd_val;
    wire [OUT_W-1:0]    frobenius_xor;

    parafac_tensor #(
        .NI(NI), .NJ(NJ), .NK(NK), .R(R), .W(W), .OUT_W(OUT_W)
    ) dut (
        .clk(clk),
        .rst(rst),
        .fac_we(fac_we),
        .fac_mode(fac_mode),
        .fac_idx(fac_idx),
        .fac_rank(fac_rank),
        .fac_data(fac_data),
        .eval_en(eval_en),
        .out_valid(out_valid),
        .rd_i(rd_i),
        .rd_j(rd_j),
        .rd_k(rd_k),
        .rd_val(rd_val),
        .frobenius_xor(frobenius_xor)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Golden reference factor tables (signed 6-bit integers stored in integer arrays)
    integer ref_A [0:NI-1][0:R-1];
    integer ref_B [0:NJ-1][0:R-1];
    integer ref_C [0:NK-1][0:R-1];
    integer ref_T [0:NI-1][0:NJ-1][0:NK-1];
    reg [OUT_W-1:0] ref_xor;

    integer err_cnt;
    integer trial;
    reg [31:0] rng;

    // Deterministic xorshift32 PRNG returning signed 6-bit value in [-32, 31]
    function integer next_rand_s6;
        input [31:0] s_in;
        reg [31:0] s;
        reg signed [5:0] v;
        begin
            s = s_in ^ (s_in << 13);
            s = s ^ (s >> 17);
            s = s ^ (s << 5);
            rng = s;
            v = s[5:0];
            next_rand_s6 = v;
        end
    endfunction

    // Exact arithmetic right shift by 5 (floor division by 32)
    function integer ashr5;
        input integer x;
        begin
            if (x >= 0)
                ashr5 = x / 32;
            else
                ashr5 = -((-x + 31) / 32);
        end
    endfunction

    task load_factor;
        input [1:0] mode;
        input [1:0] idx;
        input [2:0] rnk;
        input integer val;
        begin
            @(negedge clk);
            fac_we   = 1'b1;
            fac_mode = mode;
            fac_idx  = idx;
            fac_rank = rnk;
            fac_data = val[W-1:0];
            @(posedge clk);
            #1;
            fac_we   = 1'b0;
        end
    endtask

    task load_all_factors;
        integer i, j, k, r;
        begin
            for (i = 0; i < NI; i = i + 1)
                for (r = 0; r < R; r = r + 1)
                    load_factor(2'd0, i[1:0], r[2:0], ref_A[i][r]);
            for (j = 0; j < NJ; j = j + 1)
                for (r = 0; r < R; r = r + 1)
                    load_factor(2'd1, j[1:0], r[2:0], ref_B[j][r]);
            for (k = 0; k < NK; k = k + 1)
                for (r = 0; r < R; r = r + 1)
                    load_factor(2'd2, k[1:0], r[2:0], ref_C[k][r]);
        end
    endtask

    task compute_golden;
        integer i, j, k, r;
        integer ab_s, acc;
        reg [OUT_W-1:0] acc_u;
        begin
            ref_xor = {OUT_W{1'b0}};
            for (i = 0; i < NI; i = i + 1) begin
                for (j = 0; j < NJ; j = j + 1) begin
                    for (k = 0; k < NK; k = k + 1) begin
                        acc = 0;
                        for (r = 0; r < R; r = r + 1) begin
                            ab_s = ashr5(ref_A[i][r] * ref_B[j][r]);
                            acc  = acc + ab_s * ref_C[k][r];
                        end
                        ref_T[i][j][k] = acc;
                        acc_u = acc[OUT_W-1:0];
                        ref_xor = ref_xor ^ acc_u;
                    end
                end
            end
        end
    endtask

    task pulse_eval_and_wait;
        begin
            @(negedge clk);
            eval_en = 1'b1;
            @(posedge clk);
            #1;
            eval_en = 1'b0;
            // Stage 1 completes on cycle 1, Stage 2 (out_valid) completes on cycle 2
            @(posedge clk);
            #1;
            if (out_valid !== 1'b1) begin
                $display("FAIL: expected out_valid=1 two cycles after eval_en, got %b", out_valid);
                err_cnt = err_cnt + 1;
            end
        end
    endtask

    task check_all_voxels;
        input [127:0] tag;
        integer i, j, k;
        reg signed [OUT_W-1:0] got_s;
        begin
            if (frobenius_xor !== ref_xor) begin
                $display("FAIL [%0s]: frobenius_xor mismatch got=%h exp=%h", tag, frobenius_xor, ref_xor);
                err_cnt = err_cnt + 1;
            end
            for (i = 0; i < NI; i = i + 1) begin
                for (j = 0; j < NJ; j = j + 1) begin
                    for (k = 0; k < NK; k = k + 1) begin
                        rd_i = i[1:0];
                        rd_j = j[1:0];
                        rd_k = k[1:0];
                        #1;
                        got_s = $signed(rd_val);
                        if (got_s !== ref_T[i][j][k]) begin
                            $display("FAIL [%0s]: T[%0d,%0d,%0d] got=%0d exp=%0d",
                                     tag, i, j, k, got_s, ref_T[i][j][k]);
                            err_cnt = err_cnt + 1;
                        end
                    end
                end
            end
            // Out-of-bounds rd_j = 3 must return 0
            rd_i = 2'd0;
            rd_j = 2'd3;
            rd_k = 2'd0;
            #1;
            if (rd_val !== {OUT_W{1'b0}}) begin
                $display("FAIL [%0s]: out-of-bounds rd_j=3 returned %h instead of 0", tag, rd_val);
                err_cnt = err_cnt + 1;
            end
        end
    endtask

    task clear_ref;
        integer i, j, k, r;
        begin
            for (i = 0; i < NI; i = i + 1)
                for (r = 0; r < R; r = r + 1) ref_A[i][r] = 0;
            for (j = 0; j < NJ; j = j + 1)
                for (r = 0; r < R; r = r + 1) ref_B[j][r] = 0;
            for (k = 0; k < NK; k = k + 1)
                for (r = 0; r < R; r = r + 1) ref_C[k][r] = 0;
        end
    endtask

    integer i, j, k, r;

    initial begin
        err_cnt  = 0;
        rng      = 32'hCAFE_BABE;
        rst      = 1'b1;
        fac_we   = 1'b0;
        fac_mode = 2'd0;
        fac_idx  = 2'd0;
        fac_rank = 3'd0;
        fac_data = {W{1'b0}};
        eval_en  = 1'b0;
        rd_i     = 2'd0;
        rd_j     = 2'd0;
        rd_k     = 2'd0;

        repeat (3) @(posedge clk);
        #1;
        if (out_valid !== 1'b0 || frobenius_xor !== 16'h0000) begin
            $display("FAIL [reset]: out_valid=%b frobenius_xor=%h", out_valid, frobenius_xor);
            err_cnt = err_cnt + 1;
        end
        @(negedge clk);
        rst = 1'b0;

        // ---------------------------------------------------------------------
        // Test 1: Rank-1 pure outer product (only r = 0 nonzero)
        // ---------------------------------------------------------------------
        clear_ref();
        ref_A[0][0] =  16; ref_A[1][0] = -24; ref_A[2][0] =  31; ref_A[3][0] = -32;
        ref_B[0][0] =  20; ref_B[1][0] = -16; ref_B[2][0] =  31;
        ref_C[0][0] =   7; ref_C[1][0] = -13; ref_C[2][0] =  25; ref_C[3][0] = -32;
        load_all_factors();
        compute_golden();
        pulse_eval_and_wait();
        check_all_voxels("rank1_outer");

        // Verify T_reg holds values after out_valid drops
        @(posedge clk);
        #1;
        if (out_valid !== 1'b0) begin
            $display("FAIL [hold]: expected out_valid=0 on idle cycle");
            err_cnt = err_cnt + 1;
        end
        check_all_voxels("rank1_hold");

        // ---------------------------------------------------------------------
        // Test 2: Rank-8 orthogonal / Hadamard-signed factors
        // ---------------------------------------------------------------------
        clear_ref();
        for (i = 0; i < NI; i = i + 1)
            for (r = 0; r < R; r = r + 1)
                ref_A[i][r] = (((i + r) & 1) ? -1 : 1) * (4 * (i + 1) + r);
        for (j = 0; j < NJ; j = j + 1)
            for (r = 0; r < R; r = r + 1)
                ref_B[j][r] = ((((j * 3 + r) >> 1) & 1) ? -1 : 1) * (5 * (j + 1) + (r * 2));
        for (k = 0; k < NK; k = k + 1)
            for (r = 0; r < R; r = r + 1)
                ref_C[k][r] = (((k ^ r) & 1) ? -1 : 1) * (3 * (k + 1) + 2 * r);
        load_all_factors();
        compute_golden();
        pulse_eval_and_wait();
        check_all_voxels("rank8_orth");

        // ---------------------------------------------------------------------
        // Test 3a: All negative extreme corners (-32) -> AB=+32, prod=-1024, T=-8192
        // ---------------------------------------------------------------------
        for (i = 0; i < NI; i = i + 1)
            for (r = 0; r < R; r = r + 1) ref_A[i][r] = -32;
        for (j = 0; j < NJ; j = j + 1)
            for (r = 0; r < R; r = r + 1) ref_B[j][r] = -32;
        for (k = 0; k < NK; k = k + 1)
            for (r = 0; r < R; r = r + 1) ref_C[k][r] = -32;
        load_all_factors();
        compute_golden();
        pulse_eval_and_wait();
        check_all_voxels("neg32_all");

        // ---------------------------------------------------------------------
        // Test 3b: Mixed negative/positive extremes (-32, +31, -32) -> T=+7936
        // ---------------------------------------------------------------------
        for (i = 0; i < NI; i = i + 1)
            for (r = 0; r < R; r = r + 1) ref_A[i][r] = -32;
        for (j = 0; j < NJ; j = j + 1)
            for (r = 0; r < R; r = r + 1) ref_B[j][r] = 31;
        for (k = 0; k < NK; k = k + 1)
            for (r = 0; r < R; r = r + 1) ref_C[k][r] = -32;
        load_all_factors();
        compute_golden();
        pulse_eval_and_wait();
        check_all_voxels("neg32_pos31");

        // ---------------------------------------------------------------------
        // Test 4: Pipeline isolation (overwrite C[0,0] immediately after eval_en)
        // ---------------------------------------------------------------------
        @(negedge clk);
        eval_en = 1'b1;
        @(posedge clk);
        #1;
        // Stage 1 just latched AB_reg and C_d1; now immediately modify C[0,0]
        @(negedge clk);
        eval_en  = 1'b0;
        fac_we   = 1'b1;
        fac_mode = 2'd2;
        fac_idx  = 2'd0;
        fac_rank = 3'd0;
        fac_data = 6'd0;
        @(posedge clk);
        #1;
        fac_we = 1'b0;
        if (out_valid !== 1'b1) begin
            $display("FAIL [pipe_iso]: out_valid=%b", out_valid);
            err_cnt = err_cnt + 1;
        end
        // Output must still match pre-overwrite ref_T
        check_all_voxels("pipe_iso");

        // ---------------------------------------------------------------------
        // Test 5: 20 randomized factor sets (all 48 voxels + frobenius_xor)
        // ---------------------------------------------------------------------
        for (trial = 0; trial < 20; trial = trial + 1) begin
            for (i = 0; i < NI; i = i + 1)
                for (r = 0; r < R; r = r + 1)
                    ref_A[i][r] = next_rand_s6(rng);
            for (j = 0; j < NJ; j = j + 1)
                for (r = 0; r < R; r = r + 1)
                    ref_B[j][r] = next_rand_s6(rng);
            for (k = 0; k < NK; k = k + 1)
                for (r = 0; r < R; r = r + 1)
                    ref_C[k][r] = next_rand_s6(rng);

            load_all_factors();
            compute_golden();
            pulse_eval_and_wait();
            check_all_voxels("rand_trial");
        end

        if (err_cnt == 0) begin
            $display("PASS");
        end else begin
            $display("FAIL: %0d errors", err_cnt);
        end
        $finish;
    end

endmodule
