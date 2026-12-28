// tb_protein_contact_map.v
// Self-checking testbench for protein_contact_map.
// Tests N_LANES=8, N_Q=8, RES_DEPTH=16 (exercises multi-group 2-stage readout)
// and verifies:
//   1. Synthetic alpha-helix diagonal self-alignment (diag run == 8, exact contacts).
//   2. Cutoff boundary d^2 == r2_cut vs r2_cut+1 and independent floating-point
//      rational similarity check against 255.0 / (1.0 + d^2 / d0^2).
//   3. Randomized signed 10-bit 3D coordinates across multiple d0_shift & r2_cut.
`timescale 1ns/1ps

module tb_protein_contact_map;
    localparam N_LANES   = 8;
    localparam N_Q       = 8;
    localparam RES_DEPTH = 16;
    localparam LANE_W    = 3;
    localparam Q_W       = 3;
    localparam ADDR_W    = 4;
    localparam ACC_W     = 8 + Q_W + ADDR_W; // 15

    reg               clk;
    reg               rst_n;
    reg  [1:0]        wr_mode;
    reg  [LANE_W-1:0] lane_sel;
    reg  [ADDR_W-1:0] res_addr;
    reg  [29:0]       wr_data;
    reg               start;
    wire              busy;
    wire              done;
    wire [N_Q-1:0]    rd_contact_mask;
    wire [ACC_W-1:0]  rd_tm_score;
    wire [Q_W:0]      rd_max_run;

    protein_contact_map #(
        .N_LANES   (N_LANES),
        .N_Q       (N_Q),
        .RES_DEPTH (RES_DEPTH)
    ) dut (
        .clk             (clk),
        .rst_n           (rst_n),
        .wr_mode         (wr_mode),
        .lane_sel        (lane_sel),
        .res_addr        (res_addr),
        .wr_data         (wr_data),
        .start           (start),
        .busy            (busy),
        .done            (done),
        .rd_contact_mask (rd_contact_mask),
        .rd_tm_score     (rd_tm_score),
        .rd_max_run      (rd_max_run)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    reg signed [9:0] ref_qx [0:N_Q-1];
    reg signed [9:0] ref_qy [0:N_Q-1];
    reg signed [9:0] ref_qz [0:N_Q-1];
    reg signed [9:0] ref_tx [0:N_LANES-1][0:RES_DEPTH-1];
    reg signed [9:0] ref_ty [0:N_LANES-1][0:RES_DEPTH-1];
    reg signed [9:0] ref_tz [0:N_LANES-1][0:RES_DEPTH-1];

    integer err_cnt;

    // Independent floating-point rational weight: 255.0 / (1.0 + d^2 / d0^2), d0^2 = 4 * 2^d0_shift
    function real ideal_tm_weight;
        input [21:0] d2;
        input [3:0]  d0_shift;
        real d0_sq, x;
        begin
            d0_sq = 4.0 * (1 << d0_shift);
            x     = d2 / d0_sq;
            ideal_tm_weight = 255.0 / (1.0 + x);
        end
    endfunction

    task write_query;
        input integer qi;
        input signed [9:0] x, y, z;
        begin
            ref_qx[qi] = x; ref_qy[qi] = y; ref_qz[qi] = z;
            @(negedge clk);
            wr_mode  = 2'b01;
            lane_sel = qi[LANE_W-1:0];
            wr_data  = {x, y, z};
            @(posedge clk);
            @(negedge clk);
            wr_mode  = 2'b00;
        end
    endtask

    task write_target;
        input integer li, ri;
        input signed [9:0] x, y, z;
        begin
            ref_tx[li][ri] = x; ref_ty[li][ri] = y; ref_tz[li][ri] = z;
            @(negedge clk);
            wr_mode  = 2'b10;
            lane_sel = li[LANE_W-1:0];
            res_addr = ri[ADDR_W-1:0];
            wr_data  = {x, y, z};
            @(posedge clk);
            @(negedge clk);
            wr_mode  = 2'b00;
        end
    endtask

    task write_config;
        input [21:0]       r2c;
        input [3:0]        d0s;
        input [ADDR_W-1:0] nrm1;
        begin
            @(negedge clk);
            wr_mode  = 2'b11;
            res_addr = nrm1;
            wr_data  = {4'd0, d0s, r2c};
            @(posedge clk);
            @(negedge clk);
            wr_mode  = 2'b00;
        end
    endtask

    task run_and_check;
        input [21:0]  r2c;
        input [3:0]   d0s;
        input integer n_res;
        input [127:0] label;
        integer li, ri, qi;
        integer dx, dy, dz;
        reg [21:0]    d2;
        reg [N_Q-1:0] exp_mask;
        integer       diag_prev [0:N_Q-1];
        integer       diag_next [0:N_Q-1];
        integer       exp_max_diag;
        real          ideal_sum, diff_sum, tol;
        integer       timeout_cnt;
        begin
            write_config(r2c, d0s, n_res - 1);

            @(negedge clk);
            start = 1'b1;
            @(posedge clk);
            @(negedge clk);
            start = 1'b0;

            timeout_cnt = 0;
            while (!done && timeout_cnt < 500) begin
                @(posedge clk);
                timeout_cnt = timeout_cnt + 1;
            end
            if (!done) begin
                $display("FAIL [%0s]: timeout waiting for done", label);
                err_cnt = err_cnt + 1;
            end

            for (li = 0; li < N_LANES; li = li + 1) begin
                ideal_sum    = 0.0;
                exp_max_diag = 0;
                for (qi = 0; qi < N_Q; qi = qi + 1) diag_prev[qi] = 0;

                for (ri = 0; ri < n_res; ri = ri + 1) begin
                    exp_mask = {N_Q{1'b0}};
                    for (qi = 0; qi < N_Q; qi = qi + 1) begin
                        dx = ref_tx[li][ri] - ref_qx[qi];
                        dy = ref_ty[li][ri] - ref_qy[qi];
                        dz = ref_tz[li][ri] - ref_qz[qi];
                        d2 = dx*dx + dy*dy + dz*dz;
                        if (d2 <= r2c) begin
                            exp_mask[qi]  = 1'b1;
                            diag_next[qi] = (qi == 0) ? 1 : (diag_prev[qi - 1] + 1);
                            if (diag_next[qi] > exp_max_diag)
                                exp_max_diag = diag_next[qi];
                        end else begin
                            diag_next[qi] = 0;
                        end
                        ideal_sum = ideal_sum + ideal_tm_weight(d2, d0s);
                    end
                    for (qi = 0; qi < N_Q; qi = qi + 1) diag_prev[qi] = diag_next[qi];

                    // 3-cycle registered readout latency
                    @(negedge clk);
                    lane_sel = li[LANE_W-1:0];
                    res_addr = ri[ADDR_W-1:0];
                    repeat (3) @(posedge clk);
                    #1;
                    if (rd_contact_mask !== exp_mask) begin
                        $display("FAIL [%0s] lane=%0d res=%0d contact_mask got=%b exp=%b",
                                 label, li, ri, rd_contact_mask, exp_mask);
                        err_cnt = err_cnt + 1;
                    end
                end

                // Check piecewise rational sum against independent float 255/(1+d^2/d0^2)
                // Max per-pair LUT quantization error is ~6% of weight + 2 LSB
                diff_sum = rd_tm_score - ideal_sum;
                if (diff_sum < 0.0) diff_sum = -diff_sum;
                tol = 0.08 * ideal_sum + 2.0 * n_res * N_Q;
                if (diff_sum > tol) begin
                    $display("FAIL [%0s] lane=%0d tm_score got=%0d ideal=%0.1f tol=%0.1f",
                             label, li, rd_tm_score, ideal_sum, tol);
                    err_cnt = err_cnt + 1;
                end

                if (rd_max_run !== exp_max_diag[Q_W:0]) begin
                    $display("FAIL [%0s] lane=%0d max_diag_run got=%0d exp=%0d",
                             label, li, rd_max_run, exp_max_diag);
                    err_cnt = err_cnt + 1;
                end
            end
        end
    endtask

    integer l, r, q, seed, trial;
    reg signed [9:0] rx, ry, rz;

    initial begin
        err_cnt  = 0;
        rst_n    = 1'b0;
        wr_mode  = 2'b00;
        lane_sel = 0;
        res_addr = 0;
        wr_data  = 30'd0;
        start    = 1'b0;

        repeat (4) @(posedge clk);
        @(negedge clk);
        rst_n = 1'b1;
        @(posedge clk);

        // Test 1: Alpha-helix diagonal self-alignment (lane 0 exact copy -> diag_run == 8!)
        for (q = 0; q < N_Q; q = q + 1)
            write_query(q, q * 10'sd20, q * 10'sd10, q * 10'sd15);

        for (l = 0; l < N_LANES; l = l + 1) begin
            for (r = 0; r < RES_DEPTH; r = r + 1) begin
                if (l == 0 && r >= 2 && r < 2 + N_Q)
                    write_target(l, r, ref_qx[r - 2], ref_qy[r - 2], ref_qz[r - 2]);
                else if (l == 5 && r >= 4 && r < 8) // 4-residue diagonal motif on group-1 lane
                    write_target(l, r, ref_qx[r - 4], ref_qy[r - 4], ref_qz[r - 4]);
                else
                    write_target(l, r, 10'sd400, 10'sd400, 10'sd400);
            end
        end
        run_and_check(22'd0, 4'd4, RES_DEPTH, "diag_helix_exact");

        // Explicit check that lane 0 found full 8-residue diagonal and lane 5 found 4-residue diagonal
        @(negedge clk); lane_sel = 3'd0; res_addr = 4'd0; repeat (3) @(posedge clk); #1;
        if (rd_max_run !== 4'd8) begin
            $display("FAIL [diag_lane0] got=%0d exp=8", rd_max_run);
            err_cnt = err_cnt + 1;
        end
        @(negedge clk); lane_sel = 3'd5; res_addr = 4'd0; repeat (3) @(posedge clk); #1;
        if (rd_max_run !== 4'd4) begin
            $display("FAIL [diag_lane5] got=%0d exp=4", rd_max_run);
            err_cnt = err_cnt + 1;
        end

        // Test 2: Cutoff boundaries & max coordinate span (d^2 = 3 * 1023^2 = 3,139,587)
        for (q = 0; q < N_Q; q = q + 1) write_query(q, 10'sd0, 10'sd0, 10'sd0);
        for (l = 0; l < N_LANES; l = l + 1) begin
            for (r = 0; r < RES_DEPTH; r = r + 1) begin
                if (r == 0)      write_target(l, r, 10'sd5, 10'sd0, 10'sd0);     // d2 = 25 (== cut)
                else if (r == 1) write_target(l, r, 10'sd5, 10'sd1, 10'sd0);     // d2 = 26 (> cut)
                else if (r == 2) write_target(l, r, -10'sd512, -10'sd512, -10'sd512);
                else if (r == 3) write_target(l, r,  10'sd511,  10'sd511,  10'sd511);
                else             write_target(l, r, r[9:0], 10'sd0, 10'sd0);
            end
        end
        run_and_check(22'd25, 4'd0, RES_DEPTH, "boundary_25");

        write_query(0, -10'sd512, -10'sd512, -10'sd512);
        run_and_check(22'd3139587, 4'd15, RES_DEPTH, "extreme_d2");

        // Test 3: 5 randomized 3D coordinate trials
        seed = 32'h501d_ca1a;
        for (trial = 0; trial < 5; trial = trial + 1) begin
            for (q = 0; q < N_Q; q = q + 1) begin
                rx = $random(seed); ry = $random(seed); rz = $random(seed);
                write_query(q, rx, ry, rz);
            end
            for (l = 0; l < N_LANES; l = l + 1) begin
                for (r = 0; r < RES_DEPTH; r = r + 1) begin
                    rx = $random(seed); ry = $random(seed); rz = $random(seed);
                    write_target(l, r, rx, ry, rz);
                end
            end
            run_and_check((trial == 0) ? 22'd50000 :
                          (trial == 1) ? 22'd250000 :
                          (trial == 2) ? 22'd800000 :
                          (trial == 3) ? 22'd1500000 : 22'd10000,
                          trial[3:0] * 4'd3,
                          (trial == 4) ? 1 : (6 + trial * 2),
                          "random");
        end

        if (err_cnt == 0)
            $display("PASS");
        else
            $display("FAIL (%0d errors)", err_cnt);
        $finish;
    end
endmodule
