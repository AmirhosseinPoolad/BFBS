`timescale 1ns/1ps

module tb_mat3x3_inv;

    localparam DIV_STEPS = 24;

    reg         clk;
    reg         rst;
    reg         load_en;
    reg  [3:0]  load_idx;
    reg  [9:0]  load_data;
    reg         eval_en;
    reg  [3:0]  rd_idx;
    wire        out_valid;
    wire        singular;
    wire [30:0] det_out;
    wire [15:0] inv_out;
    wire [17:0] inv_trace;

    mat3x3_inv #(
        .DIV_STEPS(DIV_STEPS)
    ) dut (
        .clk       (clk),
        .rst       (rst),
        .load_en   (load_en),
        .load_idx  (load_idx),
        .load_data (load_data),
        .eval_en   (eval_en),
        .rd_idx    (rd_idx),
        .out_valid (out_valid),
        .singular  (singular),
        .det_out   (det_out),
        .inv_out   (inv_out),
        .inv_trace (inv_trace)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    integer err_cnt;
    integer rng_state;

    integer cur_a [0:8];
    integer got_inv [0:8];

    reg signed [63:0] exp_det;
    integer exp_sing;
    integer exp_inv [0:8];
    integer exp_trace;

    function integer next_rand;
        input integer dummy;
        begin
            rng_state = (rng_state * 1103515245 + 12345) & 32'h7fffffff;
            next_rand = rng_state;
        end
    endfunction

    task compute_golden;
        reg signed [63:0] a00, a01, a02, a10, a11, a12, a20, a21, a22;
        reg signed [63:0] c00, c01, c02, c10, c11, c12, c20, c21, c22;
        reg signed [63:0] adj [0:8];
        reg signed [63:0] det_v;
        integer det_neg, sh, i;
        reg [29:0] abs_d, norm_d;
        reg [30:0] rem;
        reg [31:0] diff;
        reg [DIV_STEPS-1:0] q;
        reg signed [DIV_STEPS:0] recip_s;
        reg signed [63:0] prod, sh_x2, rnd;
        integer rshift_m1;
        begin
            a00 = cur_a[0]; a01 = cur_a[1]; a02 = cur_a[2];
            a10 = cur_a[3]; a11 = cur_a[4]; a12 = cur_a[5];
            a20 = cur_a[6]; a21 = cur_a[7]; a22 = cur_a[8];

            c00 = a11 * a22 - a12 * a21;
            c01 = a12 * a20 - a10 * a22;
            c02 = a10 * a21 - a11 * a20;
            c10 = a02 * a21 - a01 * a22;
            c11 = a00 * a22 - a02 * a20;
            c12 = a01 * a20 - a00 * a21;
            c20 = a01 * a12 - a02 * a11;
            c21 = a02 * a10 - a00 * a12;
            c22 = a00 * a11 - a01 * a10;

            adj[0] = c00; adj[1] = c10; adj[2] = c20;
            adj[3] = c01; adj[4] = c11; adj[5] = c21;
            adj[6] = c02; adj[7] = c12; adj[8] = c22;

            det_v = a00 * c00 + a01 * c01 + a02 * c02;
            exp_det = det_v;
            det_neg = (det_v < 0) ? 1 : 0;
            abs_d   = det_neg ? -det_v : det_v;
            exp_sing = (abs_d < 30'd16) ? 1 : 0;

            sh = 29;
            for (i = 29; i >= 0; i = i - 1) begin
                if (abs_d[i] && (sh == 29))
                    sh = 29 - i;
            end
            norm_d = abs_d << sh;

            rem = 31'h2000_0000;
            q = 0;
            for (i = 0; i < DIV_STEPS; i = i + 1) begin
                diff = {1'b0, rem} - {2'b00, norm_d};
                q[DIV_STEPS - 1 - i] = ~diff[31];
                if (diff[31])
                    rem = {rem[29:0], 1'b0};
                else
                    rem = {diff[29:0], 1'b0};
            end

            recip_s = det_neg ? -$signed({1'b0, q}) : $signed({1'b0, q});
            rshift_m1 = (12 + DIV_STEPS - 1) - sh;

            for (i = 0; i < 9; i = i + 1) begin
                if (exp_sing) begin
                    exp_inv[i] = 0;
                end else begin
                    prod  = adj[i] * recip_s;
                    sh_x2 = prod >>> rshift_m1;
                    rnd   = (sh_x2 + 64'sd1) >>> 1;
                    if (rnd > 32767)
                        exp_inv[i] = 32767;
                    else if (rnd < -32768)
                        exp_inv[i] = -32768;
                    else
                        exp_inv[i] = rnd;
                end
            end

            exp_trace = exp_inv[0] + exp_inv[4] + exp_inv[8];
        end
    endtask

    task run_case;
        input [255:0] label;
        input integer check_prod;
        integer i, r, c, k;
        reg signed [63:0] got_det_s;
        integer got_tr_s, got_e_s;
        integer sat_any;
        real prod_val, target_val, err_val;
        begin
            compute_golden();

            for (i = 0; i < 9; i = i + 1) begin
                @(negedge clk);
                load_en   = 1'b1;
                load_idx  = i[3:0];
                load_data = cur_a[i][9:0];
                eval_en   = 1'b0;
            end
            @(negedge clk);
            load_en = 1'b0;
            eval_en = 1'b1;
            @(posedge clk);
            @(negedge clk);
            eval_en = 1'b0;
            // 3-stage pipeline: 2 more rising edges until output registers latch
            repeat (2) @(posedge clk);
            #1;

            if (out_valid !== 1'b1) begin
                $display("FAIL [%0s]: out_valid=%b expected 1", label, out_valid);
                err_cnt = err_cnt + 1;
            end

            got_det_s = $signed(det_out);
            got_tr_s  = $signed(inv_trace);

            if (got_det_s !== exp_det) begin
                $display("FAIL [%0s]: det=%0d expected=%0d", label, got_det_s, exp_det);
                err_cnt = err_cnt + 1;
            end

            if (singular !== exp_sing[0]) begin
                $display("FAIL [%0s]: singular=%b expected=%0d", label, singular, exp_sing);
                err_cnt = err_cnt + 1;
            end

            sat_any = 0;
            for (i = 0; i < 9; i = i + 1) begin
                rd_idx = i[3:0];
                #1;
                got_e_s = $signed(inv_out);
                got_inv[i] = got_e_s;
                if (got_e_s !== exp_inv[i]) begin
                    $display("FAIL [%0s]: inv[%0d]=%0d expected=%0d", label, i, got_e_s, exp_inv[i]);
                    err_cnt = err_cnt + 1;
                end
                if (got_e_s == 32767 || got_e_s == -32768)
                    sat_any = 1;
            end

            if (got_tr_s !== exp_trace) begin
                $display("FAIL [%0s]: trace=%0d expected=%0d", label, got_tr_s, exp_trace);
                err_cnt = err_cnt + 1;
            end

            if (check_prod && !exp_sing && !sat_any) begin
                for (r = 0; r < 3; r = r + 1) begin
                    for (c = 0; c < 3; c = c + 1) begin
                        prod_val = 0.0;
                        for (k = 0; k < 3; k = k + 1) begin
                            prod_val = prod_val + (cur_a[r*3 + k] * got_inv[k*3 + c]) / 65536.0;
                        end
                        target_val = (r == c) ? 1.0 : 0.0;
                        err_val = prod_val - target_val;
                        if (err_val < 0.0) err_val = -err_val;
                        if (err_val > 0.015) begin
                            $display("FAIL [%0s]: (A*A^-1)[%0d,%0d]=%f expected=%f err=%f",
                                     label, r, c, prod_val, target_val, err_val);
                            err_cnt = err_cnt + 1;
                        end
                    end
                end
            end
        end
    endtask

    integer t, i, attempts;
    reg signed [63:0] c0, c1, c2, det_try;

    initial begin
        err_cnt   = 0;
        rng_state = 32'h13579BDF;
        rst       = 1'b1;
        load_en   = 1'b0;
        load_idx  = 4'd0;
        load_data = 10'd0;
        eval_en   = 1'b0;
        rd_idx    = 4'd0;

        repeat (3) @(posedge clk);
        @(negedge clk);
        rst = 1'b0;

        // 1. Identity matrix: 256 * I -> inv = 256 * I, det = 256^3 = 16,777,216
        cur_a[0]=256; cur_a[1]=0;   cur_a[2]=0;
        cur_a[3]=0;   cur_a[4]=256; cur_a[5]=0;
        cur_a[6]=0;   cur_a[7]=0;   cur_a[8]=256;
        run_case("identity", 1);
        if (exp_det !== 64'sd16777216 || got_inv[0] !== 256 || got_inv[4] !== 256 || got_inv[8] !== 256) begin
            $display("FAIL [identity_sanity]: det=%0d diag=(%0d,%0d,%0d)",
                     exp_det, got_inv[0], got_inv[4], got_inv[8]);
            err_cnt = err_cnt + 1;
        end

        // 2. Diagonal scaling matrices
        cur_a[0]=-512; cur_a[1]=0;   cur_a[2]=0;
        cur_a[3]=0;    cur_a[4]=128; cur_a[5]=0;
        cur_a[6]=0;    cur_a[7]=0;   cur_a[8]=-256;
        run_case("diag_-2_0.5_-1", 1);
        if (got_inv[0] !== -128 || got_inv[4] !== 512 || got_inv[8] !== -256) begin
            $display("FAIL [diag_-2_0.5_-1]: diag=(%0d,%0d,%0d)", got_inv[0], got_inv[4], got_inv[8]);
            err_cnt = err_cnt + 1;
        end

        cur_a[0]=384; cur_a[1]=0;   cur_a[2]=0;
        cur_a[3]=0;   cur_a[4]=128; cur_a[5]=0;
        cur_a[6]=0;   cur_a[7]=0;   cur_a[8]=-256;
        run_case("diag_1.5_0.5_-1", 1);
        if (got_inv[0] !== 171 || got_inv[4] !== 512 || got_inv[8] !== -256) begin
            $display("FAIL [diag_1.5_0.5_-1]: diag=(%0d,%0d,%0d)", got_inv[0], got_inv[4], got_inv[8]);
            err_cnt = err_cnt + 1;
        end

        // 3. Rotation and permutation matrices
        cur_a[0]=0;   cur_a[1]=256; cur_a[2]=0;
        cur_a[3]=0;   cur_a[4]=0;   cur_a[5]=256;
        cur_a[6]=256; cur_a[7]=0;   cur_a[8]=0;
        run_case("perm_det_pos1", 1);

        cur_a[0]=154; cur_a[1]=-205; cur_a[2]=0;
        cur_a[3]=205; cur_a[4]=154;  cur_a[5]=0;
        cur_a[6]=0;   cur_a[7]=0;    cur_a[8]=256;
        run_case("rot_z_53deg", 1);

        // 4. Singular and near-singular matrices
        cur_a[0]=256; cur_a[1]=48;  cur_a[2]=-120;
        cur_a[3]=0;   cur_a[4]=0;   cur_a[5]=0;
        cur_a[6]=60;  cur_a[7]=176; cur_a[8]=320;
        run_case("sing_zero_row", 0);
        if (singular !== 1'b1) begin
            $display("FAIL [sing_zero_row]: expected singular=1");
            err_cnt = err_cnt + 1;
        end

        cur_a[0]=1; cur_a[1]=0; cur_a[2]=0;
        cur_a[3]=0; cur_a[4]=3; cur_a[5]=0;
        cur_a[6]=0; cur_a[7]=0; cur_a[8]=5;
        run_case("near_sing_det15", 0);
        if (singular !== 1'b1) begin
            $display("FAIL [near_sing_det15]: expected singular=1");
            err_cnt = err_cnt + 1;
        end

        // 5. Saturation boundary tests: diag(1/256, -1/256, 16/256) -> det = -16, inv = diag(256, -256, 16)
        cur_a[0]=1; cur_a[1]=0;  cur_a[2]=0;
        cur_a[3]=0; cur_a[4]=-1; cur_a[5]=0;
        cur_a[6]=0; cur_a[7]=0;  cur_a[8]=16;
        run_case("saturation_pos_neg", 0);
        if (got_inv[0] !== 32767 || got_inv[4] !== -32768 || got_inv[8] !== 4096) begin
            $display("FAIL [saturation_pos_neg]: diag=(%0d,%0d,%0d)",
                     got_inv[0], got_inv[4], got_inv[8]);
            err_cnt = err_cnt + 1;
        end

        // 6. 30 random invertible 3x3 matrices (verify A * A^-1 ~= I within 0.015)
        t = 0;
        attempts = 0;
        while (t < 30 && attempts < 2000) begin
            attempts = attempts + 1;
            for (i = 0; i < 9; i = i + 1)
                cur_a[i] = (next_rand(0) % 961) - 480;
            c0 = cur_a[4]*cur_a[8] - cur_a[5]*cur_a[7];
            c1 = cur_a[5]*cur_a[6] - cur_a[3]*cur_a[8];
            c2 = cur_a[3]*cur_a[7] - cur_a[4]*cur_a[6];
            det_try = cur_a[0]*c0 + cur_a[1]*c1 + cur_a[2]*c2;
            if (det_try >= 64'sd4194304 || det_try <= -64'sd4194304) begin
                run_case("rand_invertible", 1);
                t = t + 1;
            end
        end

        if (t < 30) begin
            $display("FAIL: generated only %0d random invertible matrices", t);
            err_cnt = err_cnt + 1;
        end

        if (err_cnt == 0)
            $display("PASS: mat3x3_inv verified (%0d random invertible + 8 directed cases)", t);
        else
            $display("FAIL: %0d errors", err_cnt);
        $finish;
    end

endmodule
