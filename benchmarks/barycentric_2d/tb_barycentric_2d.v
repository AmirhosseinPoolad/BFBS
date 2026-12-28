`timescale 1ns/1ps

module tb_barycentric_2d;

    localparam N_PTS = 3;

    reg        clk;
    reg        rst;
    reg        tri_we;
    reg  [3:0] tri_sel;
    reg  [7:0] tri_data;
    reg        pt_we;
    reg  [1:0] pt_idx;
    reg  [7:0] pt_x;
    reg  [7:0] pt_y;
    reg        eval_en;
    reg  [1:0] rd_pt;
    reg  [1:0] rd_w_sel;

    wire             out_valid;
    wire [N_PTS-1:0] inside_mask;
    wire             degen_tri;
    wire [16:0]      w_out;
    wire [7:0]       attr_out;

    barycentric_2d #(.N_PTS(N_PTS)) dut (
        .clk        (clk),
        .rst        (rst),
        .tri_we     (tri_we),
        .tri_sel    (tri_sel),
        .tri_data   (tri_data),
        .pt_we      (pt_we),
        .pt_idx     (pt_idx),
        .pt_x       (pt_x),
        .pt_y       (pt_y),
        .eval_en    (eval_en),
        .rd_pt      (rd_pt),
        .rd_w_sel   (rd_w_sel),
        .out_valid  (out_valid),
        .inside_mask(inside_mask),
        .degen_tri  (degen_tri),
        .w_out      (w_out),
        .attr_out   (attr_out)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    integer err_cnt;
    integer check_cnt;

    task load_tri;
        input integer ix0, iy0, ix1, iy1, ix2, iy2;
        input integer ia0, ia1, ia2;
        integer vals [0:8];
        integer i;
        begin
            vals[0] = ix0; vals[1] = iy0;
            vals[2] = ix1; vals[3] = iy1;
            vals[4] = ix2; vals[5] = iy2;
            vals[6] = ia0; vals[7] = ia1; vals[8] = ia2;
            for (i = 0; i < 9; i = i + 1) begin
                @(negedge clk);
                tri_we   = 1'b1;
                tri_sel  = i[3:0];
                tri_data = vals[i][7:0];
            end
            @(negedge clk);
            tri_we = 1'b0;
        end
    endtask

    task load_pt;
        input integer idx;
        input integer ipx, ipy;
        begin
            @(negedge clk);
            pt_we  = 1'b1;
            pt_idx = idx[1:0];
            pt_x   = ipx[7:0];
            pt_y   = ipy[7:0];
            @(negedge clk);
            pt_we  = 1'b0;
        end
    endtask

    task eval_and_check;
        input integer ix0, iy0, ix1, iy1, ix2, iy2;
        input integer ia0, ia1, ia2;
        input integer px0, py0, px1, py1, px2, py2;
        integer pxa [0:2];
        integer pya [0:2];
        integer exp_area2;
        integer exp_degen;
        integer exp_e0, exp_e1, exp_e2;
        integer exp_in;
        integer exp_attr_num, exp_attr;
        integer abs_num, abs_den;
        integer got_w0, got_w1, got_w2, got_area2;
        integer p;
        begin
            load_tri(ix0, iy0, ix1, iy1, ix2, iy2, ia0, ia1, ia2);
            load_pt(0, px0, py0);
            load_pt(1, px1, py1);
            load_pt(2, px2, py2);

            pxa[0] = px0; pya[0] = py0;
            pxa[1] = px1; pya[1] = py1;
            pxa[2] = px2; pya[2] = py2;

            // Trigger evaluation
            @(negedge clk);
            eval_en = 1'b1;
            @(posedge clk);
            #1;
            if (!out_valid) begin
                $display("FAIL: out_valid not asserted after eval_en");
                err_cnt = err_cnt + 1;
            end
            @(negedge clk);
            eval_en = 1'b0;

            exp_area2 = (ix1 - ix0) * (iy2 - iy0) - (ix2 - ix0) * (iy1 - iy0);
            exp_degen = (exp_area2 == 0) ? 1 : 0;

            if (degen_tri !== exp_degen[0]) begin
                $display("FAIL: degen_tri got=%b exp=%b (area2=%0d)", degen_tri, exp_degen[0], exp_area2);
                err_cnt = err_cnt + 1;
            end

            for (p = 0; p < N_PTS; p = p + 1) begin
                exp_e0 = (ix2 - ix1) * (pya[p] - iy1) - (iy2 - iy1) * (pxa[p] - ix1);
                exp_e1 = (ix0 - ix2) * (pya[p] - iy2) - (iy0 - iy2) * (pxa[p] - ix2);
                exp_e2 = (ix1 - ix0) * (pya[p] - iy0) - (iy1 - iy0) * (pxa[p] - ix0);

                if (exp_area2 > 0)
                    exp_in = (exp_e0 >= 0 && exp_e1 >= 0 && exp_e2 >= 0) ? 1 : 0;
                else if (exp_area2 < 0)
                    exp_in = (exp_e0 <= 0 && exp_e1 <= 0 && exp_e2 <= 0) ? 1 : 0;
                else
                    exp_in = 0;

                if (exp_in) begin
                    exp_attr_num = exp_e0 * ia0 + exp_e1 * ia1 + exp_e2 * ia2;
                    abs_num = (exp_area2 < 0) ? -exp_attr_num : exp_attr_num;
                    abs_den = (exp_area2 < 0) ? -exp_area2    : exp_area2;
                    exp_attr = abs_num / abs_den;
                end else begin
                    exp_attr = 0;
                end

                rd_pt = p[1:0];
                rd_w_sel = 2'd0; #1; got_w0    = $signed(w_out);
                rd_w_sel = 2'd1; #1; got_w1    = $signed(w_out);
                rd_w_sel = 2'd2; #1; got_w2    = $signed(w_out);
                rd_w_sel = 2'd3; #1; got_area2 = $signed(w_out);

                if (got_area2 !== exp_area2) begin
                    $display("FAIL p=%0d: area2 got=%0d exp=%0d", p, got_area2, exp_area2);
                    err_cnt = err_cnt + 1;
                end
                if (got_w0 !== exp_e0 || got_w1 !== exp_e1 || got_w2 !== exp_e2) begin
                    $display("FAIL p=%0d: w got=(%0d,%0d,%0d) exp=(%0d,%0d,%0d)",
                             p, got_w0, got_w1, got_w2, exp_e0, exp_e1, exp_e2);
                    err_cnt = err_cnt + 1;
                end
                if ((got_w0 + got_w1 + got_w2) !== got_area2) begin
                    $display("FAIL p=%0d: barycentric sum %0d != area2 %0d",
                             p, got_w0 + got_w1 + got_w2, got_area2);
                    err_cnt = err_cnt + 1;
                end
                if (inside_mask[p] !== exp_in[0]) begin
                    $display("FAIL p=%0d: inside got=%b exp=%b", p, inside_mask[p], exp_in[0]);
                    err_cnt = err_cnt + 1;
                end
                if (attr_out !== exp_attr[7:0]) begin
                    $display("FAIL p=%0d: attr_out got=%0d exp=%0d (in=%0d area2=%0d e=(%0d,%0d,%0d) a=(%0d,%0d,%0d))",
                             p, attr_out, exp_attr, exp_in, exp_area2, exp_e0, exp_e1, exp_e2, ia0, ia1, ia2);
                    err_cnt = err_cnt + 1;
                end
                check_cnt = check_cnt + 1;
            end
        end
    endtask

    // Simple deterministic LCG PRNG for Verilog-2005 portability
    reg [31:0] rng;
    function integer next_coord;
        input integer dummy;
        reg [7:0] b;
        begin
            rng = rng * 32'd1664525 + 32'd1013904223;
            b = rng[23:16];
            next_coord = $signed(b);
        end
    endfunction

    function integer next_attr;
        input integer dummy;
        begin
            rng = rng * 32'd1664525 + 32'd1013904223;
            next_attr = rng[23:16];
        end
    endfunction

    integer t;
    integer rx0, ry0, rx1, ry1, rx2, ry2;
    integer ra0, ra1, ra2;
    integer rpx0, rpy0, rpx1, rpy1, rpx2, rpy2;

    initial begin
        err_cnt   = 0;
        check_cnt = 0;
        rng       = 32'h13579BDF;

        rst      = 1'b1;
        tri_we   = 1'b0;
        tri_sel  = 4'd0;
        tri_data = 8'd0;
        pt_we    = 1'b0;
        pt_idx   = 2'd0;
        pt_x     = 8'd0;
        pt_y     = 8'd0;
        eval_en  = 1'b0;
        rd_pt    = 2'd0;
        rd_w_sel = 2'd0;

        repeat (3) @(posedge clk);
        @(negedge clk);
        rst = 1'b0;

        // 1. CCW triangle: exact vertices V0, V1, V2
        eval_and_check(0, 0,  60, 0,  0, 60,  10, 100, 220,
                       0, 0,  60, 0,  0, 60);

        // 2. CCW triangle: edge midpoints (V0-V1, V1-V2, V2-V0)
        eval_and_check(0, 0,  60, 0,  0, 60,  10, 100, 220,
                       30, 0, 30, 30, 0, 30);

        // 3. CCW triangle: centroid (20,20), interior (10,10), exterior (40,40)
        eval_and_check(0, 0,  60, 0,  0, 60,  10, 100, 220,
                       20, 20, 10, 10, 40, 40);

        // 4. CW triangle (reversed winding): vertices, centroid, exterior
        eval_and_check(0, 0,  0, 60,  60, 0,  10, 220, 100,
                       0, 0,  20, 20, -5, 10);

        // 5. CW triangle: edge midpoints and interior
        eval_and_check(-40, -30,  20, 50,  50, -10,  33, 177, 250,
                       -10, 10,   35, 20,  10, 3);

        // 6. Degenerate collinear triangle (horizontal & diagonal)
        eval_and_check(-50, 10,  0, 10,  50, 10,  40, 80, 120,
                       0, 10,  25, 10,  0, 20);
        eval_and_check(-20, -20,  10, 10,  40, 40,  10, 20, 30,
                       10, 10,  0, 0,  -20, 20);

        // 7. Full-range extreme coordinates (max |area2| = 65025, max |attr_sum| = 16581375)
        // CCW max triangle
        eval_and_check(-128, -128,  127, -128,  -128, 127,  255, 255, 255,
                       -128, -128,  0, 0,  127, 127);
        // CW max triangle
        eval_and_check(-128, -128,  -128, 127,  127, -128,  255, 0, 128,
                       -128, -128,  -128, 127,  -43, -43);

        // 8. 40 random triangles with 3 query points each (mix of interior-biased and random)
        for (t = 0; t < 40; t = t + 1) begin
            rx0 = next_coord(0); ry0 = next_coord(0);
            rx1 = next_coord(0); ry1 = next_coord(0);
            rx2 = next_coord(0); ry2 = next_coord(0);
            ra0 = next_attr(0);  ra1 = next_attr(0);  ra2 = next_attr(0);

            // Point 0: centroid (guaranteed interior when non-degenerate)
            rpx0 = (rx0 + rx1 + rx2) / 3;
            rpy0 = (ry0 + ry1 + ry2) / 3;
            // Point 1: midpoint of V0-V1 (on boundary)
            rpx1 = (rx0 + rx1) / 2;
            rpy1 = (ry0 + ry1) / 2;
            // Point 2: fully random point
            rpx2 = next_coord(0);
            rpy2 = next_coord(0);

            eval_and_check(rx0, ry0, rx1, ry1, rx2, ry2, ra0, ra1, ra2,
                           rpx0, rpy0, rpx1, rpy1, rpx2, rpy2);
        end

        if (err_cnt == 0)
            $display("PASS (%0d point evaluations verified)", check_cnt);
        else
            $display("FAIL (%0d errors out of %0d checks)", err_cnt, check_cnt);

        $finish;
    end

endmodule
