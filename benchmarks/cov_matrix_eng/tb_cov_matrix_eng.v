`timescale 1ns/1ps

module tb_cov_matrix_eng;
    localparam N     = 24;
    localparam W     = 12;
    localparam ACC_W = 36;
    localparam CNT_W = 16;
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
    wire [CNT_W-1:0]        frame_count;

    cov_matrix_eng #(
        .N(N),
        .W(W),
        .ACC_W(ACC_W),
        .CNT_W(CNT_W),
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

    reg signed [63:0] ref_R [0:N-1][0:N-1];
    integer cur_x [0:N-1];
    integer ref_count;
    integer errors;
    reg [31:0] seed;

    task clear_ref;
        integer a, b;
        begin
            for (a = 0; a < N; a = a + 1)
                for (b = 0; b < N; b = b + 1)
                    ref_R[a][b] = 64'sd0;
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

    task push_frame;
        input integer wait_acc;
        integer k, a, b;
        reg signed [63:0] pa, pb;
        begin
            for (k = 0; k < N; k = k + 1) begin
                @(negedge clk);
                sample_we   = 1'b1;
                sample_idx  = k[IDX_W-1:0];
                sample_data = cur_x[k][W-1:0];
                @(posedge clk);
            end
            @(negedge clk);
            sample_we    = 1'b0;
            frame_commit = 1'b1;
            @(posedge clk);
            @(negedge clk);
            frame_commit = 1'b0;

            for (a = 0; a < N; a = a + 1) begin
                pa = cur_x[a];
                for (b = 0; b < N; b = b + 1) begin
                    pb = cur_x[b];
                    ref_R[a][b] = ref_R[a][b] + pa * pb;
                end
            end
            ref_count = ref_count + 1;

            if (wait_acc) begin
                @(posedge clk);
                @(negedge clk);
            end
        end
    endtask

    task check_matrix;
        input [8*24-1:0] label;
        integer idx, qi, qj, pi, pj;
        integer q_i [0:N*N+3];
        integer q_j [0:N*N+3];
        integer total;
        reg signed [63:0] got_ext;
        begin
            if (frame_count !== ref_count[CNT_W-1:0]) begin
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
                    got_ext = $signed(rd_data);
                    if (got_ext !== ref_R[pi][pj]) begin
                        if (errors < 10)
                            $display("FAIL [%0s]: R[%0d][%0d]=%0d expected=%0d",
                                     label, pi, pj, got_ext, ref_R[pi][pj]);
                        errors = errors + 1;
                    end
                end
            end
        end
    endtask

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
        cur_x[0]   = 1023;
        cur_x[N-1] = -2048;
        push_frame(1);
        check_matrix("impulse");

        // 3. Clear check
        do_clear();
        check_matrix("after_clear_1");

        // 4. Orthogonal frames across 4 groups (off-group cross-terms cancel to 0)
        for (f = 0; f < 4; f = f + 1) begin
            for (k = 0; k < N; k = k + 1) begin
                case (k % 4)
                    0: cur_x[k] = 512;
                    1: cur_x[k] = (f == 0 || f == 1) ? 512 : -512;
                    2: cur_x[k] = (f == 0 || f == 2) ? 512 : -512;
                    3: cur_x[k] = (f == 0 || f == 3) ? 512 : -512;
                endcase
            end
            push_frame(1);
        end
        check_matrix("orthogonal");

        // 5. Long-run worst-case full-scale accumulation (64 frames of -2048 -> 268,435,456; no overflow)
        do_clear();
        for (k = 0; k < N; k = k + 1) cur_x[k] = (k % 2 == 0) ? -2048 : 2047;
        for (f = 0; f < 64; f = f + 1) begin
            push_frame(f == 63 ? 1 : 0);
        end
        check_matrix("64_extreme_frames");

        check_oob();

        // 6. Clear and run 60 pseudo-random frames (streaming overlapped load, T > 2N)
        do_clear();
        check_matrix("after_clear_2");

        for (f = 0; f < 60; f = f + 1) begin
            for (k = 0; k < N; k = k + 1) begin
                seed = seed * 32'h19660d + 32'h3c6ef35f;
                tmp = (seed >> 16) & 12'hfff;
                if (tmp >= 2048)
                    cur_x[k] = tmp - 4096;
                else
                    cur_x[k] = tmp;
            end
            if (f == 0 || f == 29 || f == 59) begin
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
