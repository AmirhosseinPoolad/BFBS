`timescale 1ns/1ps

module tb_parafac_tensor;

    localparam NI    = 4;
    localparam NJ    = 4;
    localparam NK    = 4;
    localparam R     = 8;
    localparam W     = 12;
    localparam OUT_W = 32;
    localparam IDX_W = 2;
    localparam RNK_W = 3;

    reg                   clk;
    reg                   rst;
    reg                   fac_we;
    reg  [1:0]            fac_mode;
    reg  [IDX_W-1:0]      fac_idx;
    reg  [RNK_W-1:0]      fac_rank;
    reg  [W-1:0]          fac_data;
    reg                   eval_en;
    reg                   acc_mode;
    wire                  out_valid;
    reg  [IDX_W-1:0]      rd_i;
    reg  [IDX_W-1:0]      rd_j;
    reg  [IDX_W-1:0]      rd_k;
    wire [OUT_W-1:0]      rd_val;

    parafac_tensor #(
        .NI(NI), .NJ(NJ), .NK(NK), .R(R), .W(W), .OUT_W(OUT_W),
        .IDX_W(IDX_W), .RNK_W(RNK_W)
    ) dut (
        .clk(clk),
        .rst(rst),
        .fac_we(fac_we),
        .fac_mode(fac_mode),
        .fac_idx(fac_idx),
        .fac_rank(fac_rank),
        .fac_data(fac_data),
        .eval_en(eval_en),
        .acc_mode(acc_mode),
        .out_valid(out_valid),
        .rd_i(rd_i),
        .rd_j(rd_j),
        .rd_k(rd_k),
        .rd_val(rd_val)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    integer ref_A [0:NI-1][0:R-1];
    integer ref_B [0:NJ-1][0:R-1];
    integer ref_C [0:NK-1][0:R-1];
    reg signed [63:0] ref_T [0:NI-1][0:NJ-1][0:NK-1];

    integer err_cnt;
    integer trial;
    reg [31:0] rng;

    function integer next_rand_s12;
        input [31:0] s_in;
        reg [31:0] s;
        reg signed [11:0] v;
        begin
            s = s_in ^ (s_in << 13);
            s = s ^ (s >> 17);
            s = s ^ (s << 5);
            rng = s;
            v = s[11:0];
            next_rand_s12 = v;
        end
    endfunction

    // Exact rounded arithmetic right shift by W-1 (11)
    function integer round_ashr11;
        input integer x;
        integer xr;
        begin
            xr = x + 1024;
            if (xr >= 0)
                round_ashr11 = xr / 2048;
            else
                round_ashr11 = -((-xr + 2047) / 2048);
        end
    endfunction

    task load_factor;
        input [1:0]       mode;
        input [IDX_W-1:0] idx;
        input [RNK_W-1:0] rnk;
        input integer     val;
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
                    load_factor(2'd0, i[IDX_W-1:0], r[RNK_W-1:0], ref_A[i][r]);
            for (j = 0; j < NJ; j = j + 1)
                for (r = 0; r < R; r = r + 1)
                    load_factor(2'd1, j[IDX_W-1:0], r[RNK_W-1:0], ref_B[j][r]);
            for (k = 0; k < NK; k = k + 1)
                for (r = 0; r < R; r = r + 1)
                    load_factor(2'd2, k[IDX_W-1:0], r[RNK_W-1:0], ref_C[k][r]);
        end
    endtask

    task compute_golden;
        input integer accum;
        integer i, j, k, r;
        reg signed [63:0] ab_s, c_s, acc;
        begin
            for (i = 0; i < NI; i = i + 1) begin
                for (j = 0; j < NJ; j = j + 1) begin
                    for (k = 0; k < NK; k = k + 1) begin
                        acc = accum ? ref_T[i][j][k] : 64'sd0;
                        for (r = 0; r < R; r = r + 1) begin
                            ab_s = round_ashr11(ref_A[i][r] * ref_B[j][r]);
                            c_s  = ref_C[k][r];
                            acc  = acc + ab_s * c_s;
                        end
                        ref_T[i][j][k] = acc;
                    end
                end
            end
        end
    endtask

    task pulse_eval_and_wait;
        input integer accum;
        begin
            @(negedge clk);
            eval_en  = 1'b1;
            acc_mode = accum[0];
            @(posedge clk);
            #1;
            eval_en  = 1'b0;
            acc_mode = 1'b0;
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
        reg signed [63:0] got_s;
        begin
            for (i = 0; i < NI; i = i + 1) begin
                for (j = 0; j < NJ; j = j + 1) begin
                    for (k = 0; k < NK; k = k + 1) begin
                        @(negedge clk);
                        rd_i = i[IDX_W-1:0];
                        rd_j = j[IDX_W-1:0];
                        rd_k = k[IDX_W-1:0];
                        @(posedge clk);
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
        fac_idx  = 0;
        fac_rank = 0;
        fac_data = 0;
        eval_en  = 1'b0;
        acc_mode = 1'b0;
        rd_i     = 0;
        rd_j     = 0;
        rd_k     = 0;

        repeat (3) @(posedge clk);
        #1;
        if (out_valid !== 1'b0 || rd_val !== 0) begin
            $display("FAIL [reset]: out_valid=%b rd_val=%h", out_valid, rd_val);
            err_cnt = err_cnt + 1;
        end
        @(negedge clk);
        rst = 1'b0;

        // Test 1: Rank-1 outer product
        clear_ref();
        ref_A[0][0] =  1024; ref_A[1][0] = -1536; ref_A[2][0] =  2047; ref_A[3][0] = -2048;
        ref_B[0][0] =  1280; ref_B[1][0] = -1024; ref_B[2][0] =  2047; ref_B[3][0] = -512;
        ref_C[0][0] =   450; ref_C[1][0] =  -830; ref_C[2][0] =  1600; ref_C[3][0] = -2048;
        load_all_factors();
        compute_golden(0);
        pulse_eval_and_wait(0);
        check_all_voxels("rank1_outer");

        // Test 2: Rank-8 orthogonal + blocked Rank-16 accumulation (acc_mode=1)
        clear_ref();
        for (i = 0; i < NI; i = i + 1)
            for (r = 0; r < R; r = r + 1)
                ref_A[i][r] = (((i + r) & 1) ? -1 : 1) * (200 * (i + 1) + 40 * r);
        for (j = 0; j < NJ; j = j + 1)
            for (r = 0; r < R; r = r + 1)
                ref_B[j][r] = ((((j * 3 + r) >> 1) & 1) ? -1 : 1) * (180 * (j + 1) + 50 * r);
        for (k = 0; k < NK; k = k + 1)
            for (r = 0; r < R; r = r + 1)
                ref_C[k][r] = (((k ^ r) & 1) ? -1 : 1) * (150 * (k + 1) + 60 * r);
        load_all_factors();
        compute_golden(0);
        pulse_eval_and_wait(0);
        check_all_voxels("rank8_blk0");

        // Second rank-8 block accumulated on top (rank-16 total)
        for (i = 0; i < NI; i = i + 1)
            for (r = 0; r < R; r = r + 1) ref_A[i][r] = next_rand_s12(rng);
        for (j = 0; j < NJ; j = j + 1)
            for (r = 0; r < R; r = r + 1) ref_B[j][r] = next_rand_s12(rng);
        for (k = 0; k < NK; k = k + 1)
            for (r = 0; r < R; r = r + 1) ref_C[k][r] = next_rand_s12(rng);
        load_all_factors();
        compute_golden(1);
        pulse_eval_and_wait(1);
        check_all_voxels("rank16_accum");

        // Test 3: Extreme signed corners (-2048, +2047)
        for (i = 0; i < NI; i = i + 1)
            for (r = 0; r < R; r = r + 1) ref_A[i][r] = -2048;
        for (j = 0; j < NJ; j = j + 1)
            for (r = 0; r < R; r = r + 1) ref_B[j][r] = -2048;
        for (k = 0; k < NK; k = k + 1)
            for (r = 0; r < R; r = r + 1) ref_C[k][r] = -2048;
        load_all_factors();
        compute_golden(0);
        pulse_eval_and_wait(0);
        check_all_voxels("neg2048_all");

        // Test 4: Pipeline C-snapshot isolation
        @(negedge clk);
        eval_en  = 1'b1;
        acc_mode = 1'b0;
        @(posedge clk);
        #1;
        @(negedge clk);
        eval_en  = 1'b0;
        fac_we   = 1'b1;
        fac_mode = 2'd2;
        fac_idx  = 0;
        fac_rank = 0;
        fac_data = 0;
        @(posedge clk);
        #1;
        fac_we = 1'b0;
        if (out_valid !== 1'b1) begin
            $display("FAIL [pipe_iso]: out_valid=%b", out_valid);
            err_cnt = err_cnt + 1;
        end
        check_all_voxels("pipe_iso");

        // Test 5: 20 randomized factor trials (all 64 voxels)
        for (trial = 0; trial < 20; trial = trial + 1) begin
            for (i = 0; i < NI; i = i + 1)
                for (r = 0; r < R; r = r + 1) ref_A[i][r] = next_rand_s12(rng);
            for (j = 0; j < NJ; j = j + 1)
                for (r = 0; r < R; r = r + 1) ref_B[j][r] = next_rand_s12(rng);
            for (k = 0; k < NK; k = k + 1)
                for (r = 0; r < R; r = r + 1) ref_C[k][r] = next_rand_s12(rng);

            load_all_factors();
            compute_golden(0);
            pulse_eval_and_wait(0);
            check_all_voxels("rand_trial");
        end

        if (err_cnt == 0)
            $display("PASS");
        else
            $display("FAIL: %0d errors", err_cnt);
        $finish;
    end

endmodule
