// tb_protein_contact_map.v
// Self-checking testbench for protein_contact_map.
// Tests:
//   1. Synthetic alpha-helix self-alignment (zero-distance self-contacts,
//      full contact runs, maximum TM-score weights).
//   2. Exact cutoff boundary tests (d^2 == r2_cut vs d^2 == r2_cut + 1) and
//      exact piecewise rational TM-score weights across all 8 segments.
//   3. Randomized signed 10-bit 3D coordinates across multiple d0_shift and
//      r2_cut configurations vs exact integer golden reference.
`timescale 1ns/1ps

module tb_protein_contact_map;
    localparam N_LANES   = 4;
    localparam N_Q       = 4;
    localparam RES_DEPTH = 16;
    localparam LANE_W    = 2;
    localparam Q_W       = 2;
    localparam ADDR_W    = 4;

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
    wire [23:0]       rd_tm_score;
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

    // Golden model storage
    reg signed [9:0] ref_qx [0:N_Q-1];
    reg signed [9:0] ref_qy [0:N_Q-1];
    reg signed [9:0] ref_qz [0:N_Q-1];
    reg signed [9:0] ref_tx [0:N_LANES-1][0:RES_DEPTH-1];
    reg signed [9:0] ref_ty [0:N_LANES-1][0:RES_DEPTH-1];
    reg signed [9:0] ref_tz [0:N_LANES-1][0:RES_DEPTH-1];

    integer err_cnt;

    function [7:0] ref_tm_weight;
        input [21:0] d2;
        input [3:0]  d0_shift;
        reg   [21:0] u_s;
        reg   [7:0]  u;
        begin
            u_s = d2 >> d0_shift;
            u   = u_s[7:0];
            if (|u_s[21:9])
                ref_tm_weight = 8'd0;
            else if (|u_s[21:8])
                ref_tm_weight = 8'd2;
            else if (u[7])
                ref_tm_weight = u[6] ? 8'd5 : 8'd7;
            else if (u[6]) begin
                case (u[5:4])
                    2'd0:    ref_tm_weight = 8'd14;
                    2'd1:    ref_tm_weight = 8'd12;
                    2'd2:    ref_tm_weight = 8'd10;
                    default: ref_tm_weight = 8'd9;
                endcase
            end else if (u[5]) begin
                case (u[4:2])
                    3'd0:    ref_tm_weight = 8'd27;
                    3'd1:    ref_tm_weight = 8'd25;
                    3'd2:    ref_tm_weight = 8'd23;
                    3'd3:    ref_tm_weight = 8'd21;
                    3'd4:    ref_tm_weight = 8'd19;
                    3'd5:    ref_tm_weight = 8'd18;
                    3'd6:    ref_tm_weight = 8'd17;
                    default: ref_tm_weight = 8'd16;
                endcase
            end else if (u[4]) begin
                case (u[3:1])
                    3'd0:    ref_tm_weight = 8'd50;
                    3'd1:    ref_tm_weight = 8'd45;
                    3'd2:    ref_tm_weight = 8'd42;
                    3'd3:    ref_tm_weight = 8'd38;
                    3'd4:    ref_tm_weight = 8'd36;
                    3'd5:    ref_tm_weight = 8'd33;
                    3'd6:    ref_tm_weight = 8'd31;
                    default: ref_tm_weight = 8'd29;
                endcase
            end else if (u[3]) begin
                case (u[2:0])
                    3'd0:    ref_tm_weight = 8'd85;
                    3'd1:    ref_tm_weight = 8'd78;
                    3'd2:    ref_tm_weight = 8'd73;
                    3'd3:    ref_tm_weight = 8'd68;
                    3'd4:    ref_tm_weight = 8'd64;
                    3'd5:    ref_tm_weight = 8'd60;
                    3'd6:    ref_tm_weight = 8'd57;
                    default: ref_tm_weight = 8'd54;
                endcase
            end else if (u[2]) begin
                case (u[1:0])
                    2'd0:    ref_tm_weight = 8'd128;
                    2'd1:    ref_tm_weight = 8'd113;
                    2'd2:    ref_tm_weight = 8'd102;
                    default: ref_tm_weight = 8'd93;
                endcase
            end else begin
                case (u[1:0])
                    2'd0:    ref_tm_weight = 8'd255;
                    2'd1:    ref_tm_weight = 8'd204;
                    2'd2:    ref_tm_weight = 8'd170;
                    default: ref_tm_weight = 8'd146;
                endcase
            end
        end
    endfunction

    task write_query;
        input integer qi;
        input signed [9:0] x;
        input signed [9:0] y;
        input signed [9:0] z;
        begin
            ref_qx[qi] = x;
            ref_qy[qi] = y;
            ref_qz[qi] = z;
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
        input integer li;
        input integer ri;
        input signed [9:0] x;
        input signed [9:0] y;
        input signed [9:0] z;
        begin
            ref_tx[li][ri] = x;
            ref_ty[li][ri] = y;
            ref_tz[li][ri] = z;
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
        input [20:0]       r2c;
        input [3:0]        d0s;
        input [ADDR_W-1:0] nrm1;
        begin
            @(negedge clk);
            wr_mode  = 2'b11;
            res_addr = nrm1;
            wr_data  = {5'd0, d0s, r2c};
            @(posedge clk);
            @(negedge clk);
            wr_mode  = 2'b00;
        end
    endtask

    task run_and_check;
        input [20:0]       r2c;
        input [3:0]        d0s;
        input integer      n_res;
        input [127:0]      label;
        integer li, ri, qi;
        integer dx, dy, dz;
        reg [21:0] d2;
        reg [N_Q-1:0] exp_mask;
        reg [23:0]    exp_tm;
        reg [Q_W:0]   exp_max_run;
        integer cur_run, row_best;
        integer timeout_cnt;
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

            // Verify every lane and every scanned residue
            for (li = 0; li < N_LANES; li = li + 1) begin
                exp_tm      = 24'd0;
                exp_max_run = {(Q_W+1){1'b0}};
                for (ri = 0; ri < n_res; ri = ri + 1) begin
                    exp_mask = {N_Q{1'b0}};
                    cur_run  = 0;
                    row_best = 0;
                    for (qi = 0; qi < N_Q; qi = qi + 1) begin
                        dx = ref_tx[li][ri] - ref_qx[qi];
                        dy = ref_ty[li][ri] - ref_qy[qi];
                        dz = ref_tz[li][ri] - ref_qz[qi];
                        d2 = dx*dx + dy*dy + dz*dz;
                        if (d2 <= {1'b0, r2c}) begin
                            exp_mask[qi] = 1'b1;
                            cur_run = cur_run + 1;
                            if (cur_run > row_best)
                                row_best = cur_run;
                        end else begin
                            cur_run = 0;
                        end
                        exp_tm = exp_tm + ref_tm_weight(d2, d0s);
                    end
                    if (row_best > exp_max_run)
                        exp_max_run = row_best[Q_W:0];

                    // Readback (2-cycle registered latency)
                    @(negedge clk);
                    lane_sel = li[LANE_W-1:0];
                    res_addr = ri[ADDR_W-1:0];
                    @(posedge clk);
                    @(posedge clk);
                    #1;
                    if (rd_contact_mask !== exp_mask) begin
                        $display("FAIL [%0s] lane=%0d res=%0d contact_mask got=%b exp=%b",
                                 label, li, ri, rd_contact_mask, exp_mask);
                        err_cnt = err_cnt + 1;
                    end
                end
                if (rd_tm_score !== exp_tm) begin
                    $display("FAIL [%0s] lane=%0d tm_score got=%0d exp=%0d",
                             label, li, rd_tm_score, exp_tm);
                    err_cnt = err_cnt + 1;
                end
                if (rd_max_run !== exp_max_run) begin
                    $display("FAIL [%0s] lane=%0d max_run got=%0d exp=%0d",
                             label, li, rd_max_run, exp_max_run);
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

        // ------------------------------------------------------------------
        // Test 1: Synthetic alpha-helix self-contacts & translated chains
        // C-alpha helix pitch ~1.5 A/res (6 units), radius ~2.3 A (9 units)
        // ------------------------------------------------------------------
        write_query(0,  10'sd9,   10'sd0,   10'sd0);
        write_query(1, -10'sd1,   10'sd9,   10'sd6);
        write_query(2, -10'sd8,  -10'sd3,   10'sd12);
        write_query(3,  10'sd5,  -10'sd8,   10'sd18);

        for (r = 0; r < 8; r = r + 1) begin
            // Lane 0: exact copy of query for r=0..3, then extended helix
            if (r < 4) begin
                write_target(0, r, ref_qx[r], ref_qy[r], ref_qz[r]);
            end else begin
                write_target(0, r, ref_qx[r-4], ref_qy[r-4], ref_qz[r-4] + 10'sd24);
            end
            // Lane 1: identical point (0,0,0) -> tight cluster with full run = 4
            write_target(1, r, 10'sd0, 10'sd0, 10'sd6);
            // Lane 2: far away (+400, +400, +400) -> zero contacts, zero TM weight
            write_target(2, r, 10'sd400, 10'sd400, 10'sd400);
            // Lane 3: negative coordinates (-300, -250, -100)
            write_target(3, r, -10'sd300 + r*10'sd10, -10'sd250, -10'sd100);
        end

        // Check zero-distance self-contacts (r2_cut = 0)
        run_and_check(21'd0, 4'd4, 8, "self_zero");
        // Check 8 A cutoff (r2_cut = 1024)
        run_and_check(21'd1024, 4'd6, 8, "helix_8A");

        // ------------------------------------------------------------------
        // Test 2: Exact cutoff boundaries (d^2 == r2_cut vs r2_cut + 1)
        //         and every TM-score piecewise weight segment (d0_shift = 0)
        // ------------------------------------------------------------------
        write_query(0, 10'sd0, 10'sd0, 10'sd0);
        write_query(1, 10'sd0, 10'sd0, 10'sd0);
        write_query(2, 10'sd0, 10'sd0, 10'sd0);
        write_query(3, 10'sd0, 10'sd0, 10'sd0);

        // Lane 0: sweep d^2 across exact cutoff = 25 (dx=5->25, dx=4,dy=3->25,
        //         dx=5,dy=1->26) and across all 8 TM-score segments (u = d^2 for d0_shift=0)
        write_target(0, 0,  10'sd0,  10'sd0,  10'sd0);  // d2 = 0    (u=0,  w=255)
        write_target(0, 1,  10'sd1,  10'sd0,  10'sd0);  // d2 = 1    (u=1,  w=204)
        write_target(0, 2,  10'sd1,  10'sd1,  10'sd0);  // d2 = 2    (u=2,  w=170)
        write_target(0, 3,  10'sd1,  10'sd1,  10'sd1);  // d2 = 3    (u=3,  w=146)
        write_target(0, 4,  10'sd2,  10'sd0,  10'sd0);  // d2 = 4    (u=4,  w=128)
        write_target(0, 5,  10'sd2,  10'sd2,  10'sd0);  // d2 = 8    (u=8,  w=85)
        write_target(0, 6,  10'sd4,  10'sd0,  10'sd0);  // d2 = 16   (u=16, w=50)
        write_target(0, 7,  10'sd5,  10'sd0,  10'sd0);  // d2 = 25   (== r2_cut!)
        write_target(0, 8,  10'sd5,  10'sd1,  10'sd0);  // d2 = 26   (== r2_cut+1!)
        write_target(0, 9,  10'sd4,  10'sd4,  10'sd0);  // d2 = 32   (u=32, w=27)
        write_target(0, 10, 10'sd8,  10'sd0,  10'sd0);  // d2 = 64   (u=64, w=14)
        write_target(0, 11, 10'sd8,  10'sd8,  10'sd0);  // d2 = 128  (u=128,w=7)
        write_target(0, 12, 10'sd16, 10'sd0,  10'sd0);  // d2 = 256  (u=256,w=2)
        write_target(0, 13, 10'sd16, 10'sd16, 10'sd0);  // d2 = 512  (u=512,w=0)
        write_target(0, 14, -10'sd512, -10'sd512, -10'sd512); // extreme negative
        write_target(0, 15,  10'sd511,  10'sd511,  10'sd511); // extreme positive

        // Populate other lanes with extreme corner cases
        for (l = 1; l < N_LANES; l = l + 1) begin
            for (r = 0; r < RES_DEPTH; r = r + 1) begin
                write_target(l, r, (r % 2) ? 10'sd5 : -10'sd5,
                                   (l % 2) ? 10'sd0 :  10'sd1,
                                   10'sd0);
            end
        end

        run_and_check(21'd25, 4'd0, 16, "boundary_seg");

        // Test extreme max squared distance: q=(-512,-512,-512), t=(511,511,511)
        // d^2 = 3 * 1023^2 = 3,139,587 > 2^21
        write_query(0, -10'sd512, -10'sd512, -10'sd512);
        write_query(1,  10'sd511,  10'sd511,  10'sd511);
        write_query(2, -10'sd512,  10'sd511, -10'sd512);
        write_query(3,  10'sd0,    10'sd0,    10'sd0);
        run_and_check(21'h1fffff, 4'd15, 16, "extreme_d2");

        // ------------------------------------------------------------------
        // Test 3: Randomized signed 10-bit 3D coordinates, multiple configs
        // ------------------------------------------------------------------
        seed = 32'h501d_ca1a;
        for (trial = 0; trial < 5; trial = trial + 1) begin
            for (q = 0; q < N_Q; q = q + 1) begin
                rx = $random(seed);
                ry = $random(seed);
                rz = $random(seed);
                write_query(q, rx, ry, rz);
            end
            for (l = 0; l < N_LANES; l = l + 1) begin
                for (r = 0; r < RES_DEPTH; r = r + 1) begin
                    rx = $random(seed);
                    ry = $random(seed);
                    rz = $random(seed);
                    write_target(l, r, rx, ry, rz);
                end
            end
            run_and_check((trial == 0) ? 21'd50000 :
                          (trial == 1) ? 21'd250000 :
                          (trial == 2) ? 21'd800000 :
                          (trial == 3) ? 21'd1500000 : 21'd10000,
                          trial[3:0] * 4'd3,
                          (trial == 4) ? 1 : (5 + trial * 3),
                          "random");
        end

        if (err_cnt == 0)
            $display("PASS");
        else
            $display("FAIL (%0d errors)", err_cnt);
        $finish;
    end
endmodule
