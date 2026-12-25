`timescale 1ns/1ps

module tb_bezier_eval;
    localparam N_CURVES = 24;
    localparam W        = 12;
    localparam CURVE_W  = 5;
    localparam LATENCY  = 9;

    reg                     clk;
    reg                     rst;
    reg                     cp_we;
    reg  [CURVE_W-1:0]      cp_curve;
    reg  [1:0]              cp_idx;
    reg  [1:0]              cp_axis;
    reg  signed [W-1:0]     cp_data;
    reg                     in_valid;
    reg  [W-1:0]            t_in;
    reg  [CURVE_W-1:0]      rd_curve;

    wire                    out_valid;
    wire signed [W-1:0]     out_x;
    wire signed [W-1:0]     out_y;
    wire signed [W-1:0]     out_z;
    wire        [W-1:0]     bbox_xor;

    bezier_eval #(
        .N_CURVES (N_CURVES),
        .W        (W),
        .CURVE_W  (CURVE_W)
    ) dut (
        .clk       (clk),
        .rst       (rst),
        .cp_we     (cp_we),
        .cp_curve  (cp_curve),
        .cp_idx    (cp_idx),
        .cp_axis   (cp_axis),
        .cp_data   (cp_data),
        .in_valid  (in_valid),
        .t_in      (t_in),
        .rd_curve  (rd_curve),
        .out_valid (out_valid),
        .out_x     (out_x),
        .out_y     (out_y),
        .out_z     (out_z),
        .bbox_xor  (bbox_xor)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Golden control-point storage: cp[curve][axis][idx]
    reg signed [W-1:0] cp [0:N_CURVES-1][0:2][0:3];

    // Expected pipeline FIFO
    localparam QDEPTH = 32;
    reg               exp_valid [0:QDEPTH-1];
    reg signed [W-1:0] exp_x    [0:QDEPTH-1];
    reg signed [W-1:0] exp_y    [0:QDEPTH-1];
    reg signed [W-1:0] exp_z    [0:QDEPTH-1];
    reg        [W-1:0] exp_xor  [0:QDEPTH-1];
    reg [W-1:0]        exp_t    [0:QDEPTH-1];
    reg [CURVE_W-1:0]  exp_c    [0:QDEPTH-1];

    integer errors;
    integer checked;
    integer max_fp_err;

    // Exact integer reference matching the hardware Bernstein Q1.12 arithmetic
    function signed [W-1:0] eval_axis_exact;
        input integer c_idx;
        input integer a_idx;
        input [W-1:0] t_val;
        integer u_val, t2, u2, b0, b1, b2, b3;
        integer u2t, ut2;
        integer p0, p1, p2, p3;
        integer acc, res;
        begin
            u_val = (1 << W) - t_val;
            t2    = (t_val * t_val) >> (W - 2);
            u2    = (u_val * u_val) >> (W - 2);
            b0    = ((u2 * u_val) + (1 << (W + 1))) >> (W + 2);
            u2t   = (u2 * t_val) >> W;
            ut2   = (u_val * t2) >> W;
            b1    = (3 * u2t + 2) >> 2;
            b2    = (3 * ut2 + 2) >> 2;
            b3    = ((t2 * t_val) + (1 << (W + 1))) >> (W + 2);

            p0 = cp[c_idx][a_idx][0];
            p1 = cp[c_idx][a_idx][1];
            p2 = cp[c_idx][a_idx][2];
            p3 = cp[c_idx][a_idx][3];

            acc = b0 * p0 + b1 * p1 + b2 * p2 + b3 * p3 + (1 << (W - 1));
            if (acc >= 0)
                res = acc / (1 << W);
            else
                res = -(((-acc) + (1 << W) - 1) / (1 << W));
            eval_axis_exact = res[W-1:0];
        end
    endfunction

    // Floating-point cubic Bezier reference
    function real eval_axis_real;
        input integer c_idx;
        input integer a_idx;
        input [W-1:0] t_val;
        real tf, uf, b0f, b1f, b2f, b3f;
        begin
            tf  = t_val / 4096.0;
            uf  = 1.0 - tf;
            b0f = uf * uf * uf;
            b1f = 3.0 * uf * uf * tf;
            b2f = 3.0 * uf * tf * tf;
            b3f = tf * tf * tf;
            eval_axis_real = b0f * cp[c_idx][a_idx][0] +
                             b1f * cp[c_idx][a_idx][1] +
                             b2f * cp[c_idx][a_idx][2] +
                             b3f * cp[c_idx][a_idx][3];
        end
    endfunction

    task load_cp;
        input integer c_idx;
        input integer a_idx;
        input integer k_idx;
        input signed [W-1:0] val;
        begin
            cp[c_idx][a_idx][k_idx] = val;
            @(negedge clk);
            cp_we    = 1'b1;
            cp_curve = c_idx[CURVE_W-1:0];
            cp_axis  = a_idx[1:0];
            cp_idx   = k_idx[1:0];
            cp_data  = val;
            @(posedge clk);
            #1;
            cp_we    = 1'b0;
        end
    endtask

    // Advance one cycle with query (v, t, c) and check output against LATENCY-delayed expectation
    task step_query;
        input               v;
        input [W-1:0]       t_val;
        input [CURVE_W-1:0] c_sel;
        integer i, ci;
        reg [W-1:0] xr;
        reg signed [W-1:0] ex, ey, ez;
        real rx, ry, rz;
        integer dx, dy, dz;
        begin
            // Compute expected result for this cycle's input
            xr = {W{1'b0}};
            for (ci = 0; ci < N_CURVES; ci = ci + 1) begin
                xr = xr ^ eval_axis_exact(ci, 0, t_val)
                        ^ eval_axis_exact(ci, 1, t_val)
                        ^ eval_axis_exact(ci, 2, t_val);
            end
            if (c_sel < N_CURVES) begin
                ex = eval_axis_exact(c_sel, 0, t_val);
                ey = eval_axis_exact(c_sel, 1, t_val);
                ez = eval_axis_exact(c_sel, 2, t_val);
            end else begin
                ex = {W{1'b0}};
                ey = {W{1'b0}};
                ez = {W{1'b0}};
            end

            // Drive inputs before posedge
            @(negedge clk);
            in_valid = v;
            t_in     = t_val;
            rd_curve = c_sel;

            // Shift expectation pipeline (index LATENCY-1 is the output produced at next posedge)
            for (i = QDEPTH - 1; i > 0; i = i - 1) begin
                exp_valid[i] = exp_valid[i-1];
                exp_x[i]     = exp_x[i-1];
                exp_y[i]     = exp_y[i-1];
                exp_z[i]     = exp_z[i-1];
                exp_xor[i]   = exp_xor[i-1];
                exp_t[i]     = exp_t[i-1];
                exp_c[i]     = exp_c[i-1];
            end
            exp_valid[0] = v;
            exp_x[0]     = ex;
            exp_y[0]     = ey;
            exp_z[0]     = ez;
            exp_xor[0]   = xr;
            exp_t[0]     = t_val;
            exp_c[0]     = c_sel;

            @(posedge clk);
            #1;

            if (out_valid !== exp_valid[LATENCY-1]) begin
                $display("FAIL: out_valid mismatch got=%b exp=%b", out_valid, exp_valid[LATENCY-1]);
                errors = errors + 1;
            end
            if (exp_valid[LATENCY-1]) begin
                checked = checked + 1;
                if (out_x !== exp_x[LATENCY-1] || out_y !== exp_y[LATENCY-1] ||
                    out_z !== exp_z[LATENCY-1] || bbox_xor !== exp_xor[LATENCY-1]) begin
                    $display("FAIL: t=%0d c=%0d got=(%0d,%0d,%0d,xor=%h) exp=(%0d,%0d,%0d,xor=%h)",
                             exp_t[LATENCY-1], exp_c[LATENCY-1],
                             out_x, out_y, out_z, bbox_xor,
                             exp_x[LATENCY-1], exp_y[LATENCY-1], exp_z[LATENCY-1], exp_xor[LATENCY-1]);
                    errors = errors + 1;
                end

                // Check against floating-point cubic Bezier within quantization error (<= 3 LSB)
                if (exp_c[LATENCY-1] < N_CURVES) begin
                    rx = eval_axis_real(exp_c[LATENCY-1], 0, exp_t[LATENCY-1]);
                    ry = eval_axis_real(exp_c[LATENCY-1], 1, exp_t[LATENCY-1]);
                    rz = eval_axis_real(exp_c[LATENCY-1], 2, exp_t[LATENCY-1]);
                    dx = (out_x > rx) ? $rtoi(out_x - rx + 0.5) : $rtoi(rx - out_x + 0.5);
                    dy = (out_y > ry) ? $rtoi(out_y - ry + 0.5) : $rtoi(ry - out_y + 0.5);
                    dz = (out_z > rz) ? $rtoi(out_z - rz + 0.5) : $rtoi(rz - out_z + 0.5);
                    if (dx > max_fp_err) max_fp_err = dx;
                    if (dy > max_fp_err) max_fp_err = dy;
                    if (dz > max_fp_err) max_fp_err = dz;
                    if (dx > 3 || dy > 3 || dz > 3) begin
                        $display("FAIL: FP error > 3 LSB at t=%0d c=%0d got=(%0d,%0d,%0d) real=(%0.2f,%0.2f,%0.2f)",
                                 exp_t[LATENCY-1], exp_c[LATENCY-1], out_x, out_y, out_z, rx, ry, rz);
                        errors = errors + 1;
                    end

                    // Exact endpoint t=0 must equal P0 identically
                    if (exp_t[LATENCY-1] == 12'd0) begin
                        if (out_x !== cp[exp_c[LATENCY-1]][0][0] ||
                            out_y !== cp[exp_c[LATENCY-1]][1][0] ||
                            out_z !== cp[exp_c[LATENCY-1]][2][0]) begin
                            $display("FAIL: t=0 endpoint mismatch for curve %0d", exp_c[LATENCY-1]);
                            errors = errors + 1;
                        end
                    end

                    // Exact midpoint t=0.5 must equal (P0 + 3*P1 + 3*P2 + P3 + 4) >>> 3
                    if (exp_t[LATENCY-1] == 12'd2048) begin
                        if (out_x !== ((cp[exp_c[LATENCY-1]][0][0] + 3*cp[exp_c[LATENCY-1]][0][1] +
                                        3*cp[exp_c[LATENCY-1]][0][2] + cp[exp_c[LATENCY-1]][0][3] + 4) >>> 3)) begin
                            $display("FAIL: t=0.5 midpoint mismatch for curve %0d", exp_c[LATENCY-1]);
                            errors = errors + 1;
                        end
                    end
                end
            end
        end
    endtask

    integer c, a, k, n;
    reg [31:0] rng;
    reg signed [W-1:0] rval;
    reg [W-1:0] rt;
    reg [CURVE_W-1:0] rc;

    initial begin
        errors     = 0;
        checked    = 0;
        max_fp_err = 0;
        rng        = 32'h1234_5678;

        rst      = 1'b1;
        cp_we    = 1'b0;
        cp_curve = 0;
        cp_idx   = 0;
        cp_axis  = 0;
        cp_data  = 0;
        in_valid = 1'b0;
        t_in     = 0;
        rd_curve = 0;

        for (n = 0; n < QDEPTH; n = n + 1) begin
            exp_valid[n] = 1'b0;
            exp_x[n]     = 0;
            exp_y[n]     = 0;
            exp_z[n]     = 0;
            exp_xor[n]   = 0;
            exp_t[n]     = 0;
            exp_c[n]     = 0;
        end

        repeat (4) @(posedge clk);
        @(negedge clk);
        rst = 1'b0;
        @(posedge clk);

        // Load diverse control points across all 24 curves
        // Curve 0: max positive corner (+2047)
        for (a = 0; a < 3; a = a + 1)
            for (k = 0; k < 4; k = k + 1)
                load_cp(0, a, k, 12'sd2047);

        // Curve 1: min negative corner (-2048)
        for (a = 0; a < 3; a = a + 1)
            for (k = 0; k < 4; k = k + 1)
                load_cp(1, a, k, -12'sd2048);

        // Curve 2: linear ramp X: -2048..+2047, Y: +2047..-2048, Z: 0
        load_cp(2, 0, 0, -12'sd2048); load_cp(2, 0, 1, -12'sd683);
        load_cp(2, 0, 2,  12'sd682);  load_cp(2, 0, 3,  12'sd2047);
        load_cp(2, 1, 0,  12'sd2047); load_cp(2, 1, 1,  12'sd682);
        load_cp(2, 1, 2, -12'sd683);  load_cp(2, 1, 3, -12'sd2048);
        load_cp(2, 2, 0,  12'sd0);    load_cp(2, 2, 1,  12'sd0);
        load_cp(2, 2, 2,  12'sd0);    load_cp(2, 2, 3,  12'sd0);

        // Curve 3: alternating S-curve
        for (a = 0; a < 3; a = a + 1) begin
            load_cp(3, a, 0, -12'sd2000);
            load_cp(3, a, 1,  12'sd2000);
            load_cp(3, a, 2, -12'sd2000);
            load_cp(3, a, 3,  12'sd2000);
        end

        // Curves 4..23: deterministic pseudo-random control points
        for (c = 4; c < N_CURVES; c = c + 1) begin
            for (a = 0; a < 3; a = a + 1) begin
                for (k = 0; k < 4; k = k + 1) begin
                    rng  = rng * 32'd1664525 + 32'd1013904223;
                    rval = rng[31:20];
                    load_cp(c, a, k, rval);
                end
            end
        end

        // 1. Test t = 0 (exact P0) across all 24 curves
        for (c = 0; c < N_CURVES; c = c + 1)
            step_query(1'b1, 12'd0, c[CURVE_W-1:0]);

        // 2. Test t = 0.5 (exact midpoint) across all 24 curves
        for (c = 0; c < N_CURVES; c = c + 1)
            step_query(1'b1, 12'd2048, c[CURVE_W-1:0]);

        // 3. Test t = 4095/4096 (near P3) across all 24 curves
        for (c = 0; c < N_CURVES; c = c + 1)
            step_query(1'b1, 12'd4095, c[CURVE_W-1:0]);

        // 4. Test key fractions (t = 1, 1024, 3072, 4094) and random t values
        step_query(1'b1, 12'd1,    5'd2);
        step_query(1'b1, 12'd1024, 5'd3);
        step_query(1'b1, 12'd3072, 5'd12);
        step_query(1'b1, 12'd4094, 5'd23);
        // Idle bubble test
        step_query(1'b0, 12'd512,  5'd0);
        step_query(1'b0, 12'd512,  5'd1);

        // Random (t, curve) streaming queries across all 24 curves
        for (n = 0; n < 120; n = n + 1) begin
            rng = rng * 32'd1664525 + 32'd1013904223;
            rt  = rng[31:20];
            rc  = n % N_CURVES;
            step_query(1'b1, rt, rc);
        end

        // Out-of-range rd_curve test (24..31 should output 0 coordinates, valid bbox_xor)
        for (n = N_CURVES; n < 28; n = n + 1)
            step_query(1'b1, 12'd1500, n[CURVE_W-1:0]);

        // Drain pipeline
        for (n = 0; n < LATENCY + 2; n = n + 1)
            step_query(1'b0, 12'd0, 5'd0);

        // Update one curve's control points and re-verify
        load_cp(7, 0, 0,  12'sd1234);
        load_cp(7, 1, 0, -12'sd987);
        load_cp(7, 2, 0,  12'sd555);
        step_query(1'b1, 12'd0,    5'd7);
        step_query(1'b1, 12'd2048, 5'd7);
        for (n = 0; n < LATENCY + 1; n = n + 1)
            step_query(1'b0, 12'd0, 5'd0);

        if (errors == 0 && checked > 0) begin
            $display("Checked %0d curve evaluations, max_fp_err=%0d LSB", checked, max_fp_err);
            $display("PASS");
        end else begin
            $display("FAIL: errors=%0d checked=%0d", errors, checked);
        end
        $finish;
    end
endmodule
