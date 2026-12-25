`timescale 1ns/1ps

module tb_cov_matrix_eng;
    localparam N     = 28;
    localparam W     = 6;
    localparam ACC_W = 16;
    localparam IDX_W = 5;

    reg                     clk;
    reg                     rst;
    reg                     clear;
    reg                     sample_we;
    reg  [IDX_W-1:0]        sample_idx;
    reg  signed [W-1:0]     sample_data;
    reg                     frame_commit;
    reg  [IDX_W-1:0]        rd_i;
    reg  [IDX_W-1:0]        rd_j;
    wire signed [ACC_W-1:0] rd_data;
    wire [ACC_W-1:0]        frame_count;

    cov_matrix_eng #(
        .N(N),
        .W(W),
        .ACC_W(ACC_W),
        .IDX_W(IDX_W)
    ) dut (
        .clk          (clk),
        .rst          (rst),
        .clear        (clear),
        .sample_we    (sample_we),
        .sample_idx   (sample_idx),
        .sample_data  (sample_data),
        .frame_commit (frame_commit),
        .rd_i         (rd_i),
        .rd_j         (rd_j),
        .rd_data      (rd_data),
        .frame_count  (frame_count)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    integer ref_R [0:N-1][0:N-1];
    integer cur_x [0:N-1];
    integer ref_count;
    integer errors;
    integer seed;

    task clear_ref;
        integer a, b;
        begin
            for (a = 0; a < N; a = a + 1)
                for (b = 0; b < N; b = b + 1)
                    ref_R[a][b] = 0;
            ref_count = 0;
        end
    endtask

    task do_reset;
        begin
            rst          = 1'b1;
            clear        = 1'b0;
            sample_we    = 1'b0;
            sample_idx   = 0;
            sample_data  = 0;
            frame_commit = 1'b0;
            rd_i         = 0;
            rd_j         = 0;
            repeat (2) @(posedge clk);
            @(negedge clk);
            rst = 1'b0;
            clear_ref();
        end
    endtask

    task do_clear;
        begin
            @(negedge clk);
            clear = 1'b1;
            @(posedge clk);
            @(negedge clk);
            clear = 1'b0;
            clear_ref();
        end
    endtask

    // Load cur_x[0..N-1] and commit one frame; if overlap==1, skip idle cycle after commit
    task push_frame;
        input integer wait_acc;
        integer k, a, b;
        begin
            for (k = 0; k < N; k = k + 1) begin
                @(negedge clk);
                sample_we   = 1'b1;
                sample_idx  = k[IDX_W-1:0];
                sample_data = cur_x[k];
                @(posedge clk);
            end
            @(negedge clk);
            sample_we    = 1'b0;
            frame_commit = 1'b1;
            @(posedge clk);
            @(negedge clk);
            frame_commit = 1'b0;

            for (a = 0; a < N; a = a + 1)
                for (b = 0; b < N; b = b + 1)
                    ref_R[a][b] = ref_R[a][b] + cur_x[a] * cur_x[b];
            ref_count = ref_count + 1;

            if (wait_acc) begin
                @(posedge clk);
                @(negedge clk);
            end
        end
    endtask

    // Pipelined check of all N*N matrix entries (checks both upper triangle and symmetry R[i][j] == R[j][i])
    task check_matrix;
        input [8*24-1:0] label;
        integer idx, qi, qj, pi, pj;
        integer q_i [0:N*N+3];
        integer q_j [0:N*N+3];
        integer total;
        begin
            if (frame_count !== ref_count[ACC_W-1:0]) begin
                $display("FAIL [%0s]: frame_count=%0d expected=%0d", label, frame_count, ref_count);
                errors = errors + 1;
            end

            total = N * N;
            for (idx = 0; idx < total + 3; idx = idx + 1) begin
                @(negedge clk);
                if (idx < total) begin
                    qi = idx / N;
                    qj = idx % N;
                    rd_i = qi[IDX_W-1:0];
                    rd_j = qj[IDX_W-1:0];
                    q_i[idx] = qi;
                    q_j[idx] = qj;
                end else begin
                    rd_i = 0;
                    rd_j = 0;
                end
                @(posedge clk);
                #1;
                if (idx >= 2 && (idx - 2) < total) begin
                    pi = q_i[idx - 2];
                    pj = q_j[idx - 2];
                    if ($signed(rd_data) !== ref_R[pi][pj]) begin
                        if (errors < 10)
                            $display("FAIL [%0s]: R[%0d][%0d]=%0d expected=%0d",
                                     label, pi, pj, $signed(rd_data), ref_R[pi][pj]);
                        errors = errors + 1;
                    end
                end
            end
        end
    endtask

    // Check single out-of-range query returns 0
    task check_oob;
        begin
            @(negedge clk);
            rd_i = 5'd29;
            rd_j = 5'd3;
            @(posedge clk);
            @(negedge clk);
            rd_i = 5'd0;
            rd_j = 5'd0;
            @(posedge clk);
            @(posedge clk);
            #1;
            if (rd_data !== 0) begin
                $display("FAIL [oob]: expected 0, got %0d", $signed(rd_data));
                errors = errors + 1;
            end
        end
    endtask

    integer f, k, tmp;

    initial begin
        errors = 0;
        seed   = 32'h1357_2468;

        // 1. Reset state check
        do_reset();
        check_matrix("reset");

        // 2. Impulse vectors
        for (k = 0; k < N; k = k + 1) cur_x[k] = 0;
        cur_x[0]  = 15;
        cur_x[27] = -16;
        push_frame(1);
        check_matrix("impulse");

        // 3. Clear check
        do_clear();
        check_matrix("after_clear_1");

        // 4. Orthogonal +/-4 frames across 4 groups (off-group cross-terms cancel to 0)
        for (f = 0; f < 4; f = f + 1) begin
            for (k = 0; k < N; k = k + 1) begin
                case (k % 4)
                    0: cur_x[k] = 4;
                    1: cur_x[k] = (f == 0 || f == 1) ? 4 : -4;
                    2: cur_x[k] = (f == 0 || f == 2) ? 4 : -4;
                    3: cur_x[k] = (f == 0 || f == 3) ? 4 : -4;
                endcase
            end
            push_frame(1);
        end
        check_matrix("orthogonal");

        // 5. Constant & extreme signed values (-32, +31, alternating)
        do_clear();
        for (k = 0; k < N; k = k + 1) cur_x[k] = -32;
        push_frame(1);
        check_matrix("const_min32");

        for (k = 0; k < N; k = k + 1) cur_x[k] = 31;
        push_frame(1);
        check_matrix("const_max31");

        for (k = 0; k < N; k = k + 1) cur_x[k] = (k % 2 == 0) ? -32 : 31;
        push_frame(1);
        check_matrix("alt_extremes");

        // Verify out-of-range read returns 0
        check_oob();

        // 6. Clear and run 20 pseudo-random frames (streaming overlapped load)
        do_clear();
        check_matrix("after_clear_2");

        for (f = 0; f < 20; f = f + 1) begin
            for (k = 0; k < N; k = k + 1) begin
                seed = seed * 32'h19660d + 32'h3c6ef35f;
                tmp = (seed >> 16) & 6'h3f;
                if (tmp >= 32)
                    cur_x[k] = tmp - 64;
                else
                    cur_x[k] = tmp;
            end
            // Overlap next frame's host load with current frame's accumulation except before check
            if (f == 0 || f == 9 || f == 19) begin
                push_frame(1);
                check_matrix("random");
            end else begin
                push_frame(0);
            end
        end

        if (errors == 0) begin
            $display("PASS");
            $finish;
        end else begin
            $display("FAIL (%0d errors)", errors);
            $finish(1);
        end
    end
endmodule
