`timescale 1ns/1ps

module tb_quat_rot_chain;
    localparam W    = 10;
    localparam FRAC = 8;

    reg                clk;
    reg                rst;
    reg                load_en;
    reg  [4:0]         load_idx;
    reg  signed [9:0]  load_data;
    reg                eval_en;
    wire               out_valid;
    wire signed [9:0]  qx_out, qy_out, qz_out, qw_out;
    wire signed [9:0]  vx_out, vy_out, vz_out;

    quat_rot_chain #(.W(W), .FRAC(FRAC)) dut (
        .clk       (clk),
        .rst       (rst),
        .load_en   (load_en),
        .load_idx  (load_idx),
        .load_data (load_data),
        .eval_en   (eval_en),
        .out_valid (out_valid),
        .qx_out    (qx_out),
        .qy_out    (qy_out),
        .qz_out    (qz_out),
        .qw_out    (qw_out),
        .vx_out    (vx_out),
        .vy_out    (vy_out),
        .vz_out    (vz_out)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    integer errors;
    integer seed;
    integer t;

    // Independent integer reference for Q1.8 rounding + saturation
    function integer ref_sat_round;
        input integer sum_val;
        integer rounded, shifted;
        begin
            rounded = sum_val + 128;
            // Arithmetic floor division by 256 (exact match for 2's complement >>> 8)
            if (rounded >= 0)
                shifted = rounded / 256;
            else
                shifted = -((-rounded + 255) / 256);

            if (shifted > 511)
                ref_sat_round = 511;
            else if (shifted < -512)
                ref_sat_round = -512;
            else
                ref_sat_round = shifted;
        end
    endfunction

    function real rabs;
        input real x;
        begin
            rabs = (x < 0.0) ? -x : x;
        end
    endfunction

    function integer quantize_q18;
        input real x;
        integer q;
        begin
            if (x >= 0.0)
                q = $rtoi(x * 256.0 + 0.5);
            else
                q = -$rtoi(-x * 256.0 + 0.5);
            if (q > 511) q = 511;
            if (q < -512) q = -512;
            quantize_q18 = q;
        end
    endfunction

    task load_reg;
        input [4:0]        idx;
        input signed [9:0] val;
        begin
            @(negedge clk);
            load_en   = 1'b1;
            load_idx  = idx;
            load_data = val;
            @(posedge clk);
        end
    endtask

    task run_and_check;
        input integer q0w, q0x, q0y, q0z;
        input integer q1w, q1x, q1y, q1z;
        input integer q2w, q2x, q2y, q2z;
        input integer q3w, q3x, q3y, q3z;
        input integer vx,  vy,  vz;
        input integer check_float;
        input real    float_tol;
        input [127:0] label;

        integer q01w, q01x, q01y, q01z;
        integer q23w, q23x, q23y, q23z;
        integer qtw,  qtx,  qty,  qtz;
        integer qvw,  qvx,  qvy,  qvz;
        integer vrx,  vry,  vrz;

        real rq0w, rq0x, rq0y, rq0z;
        real rq1w, rq1x, rq1y, rq1z;
        real rq2w, rq2x, rq2y, rq2z;
        real rq3w, rq3x, rq3y, rq3z;
        real rvx,  rvy,  rvz;
        real rq01w, rq01x, rq01y, rq01z;
        real rq23w, rq23x, rq23y, rq23z;
        real rqtw,  rqtx,  rqty,  rqtz;
        real rqvw,  rqvx,  rqvy,  rqvz;
        real rvrx,  rvry,  rvrz;
        real err_q, err_v, d;
        begin
            // Load 19 input registers
            load_reg(5'd0,  q0w[9:0]);
            load_reg(5'd1,  q0x[9:0]);
            load_reg(5'd2,  q0y[9:0]);
            load_reg(5'd3,  q0z[9:0]);
            load_reg(5'd4,  q1w[9:0]);
            load_reg(5'd5,  q1x[9:0]);
            load_reg(5'd6,  q1y[9:0]);
            load_reg(5'd7,  q1z[9:0]);
            load_reg(5'd8,  q2w[9:0]);
            load_reg(5'd9,  q2x[9:0]);
            load_reg(5'd10, q2y[9:0]);
            load_reg(5'd11, q2z[9:0]);
            load_reg(5'd12, q3w[9:0]);
            load_reg(5'd13, q3x[9:0]);
            load_reg(5'd14, q3y[9:0]);
            load_reg(5'd15, q3z[9:0]);
            load_reg(5'd16, vx[9:0]);
            load_reg(5'd17, vy[9:0]);
            load_reg(5'd18, vz[9:0]);

            // Evaluate
            @(negedge clk);
            load_en = 1'b0;
            eval_en = 1'b1;
            @(posedge clk);
            #1;

            if (out_valid !== 1'b1) begin
                $display("FAIL [%0s]: expected out_valid=1, got %b", label, out_valid);
                errors = errors + 1;
            end

            // Integer golden reference
            q01w = ref_sat_round(q1w*q0w - q1x*q0x - q1y*q0y - q1z*q0z);
            q01x = ref_sat_round(q1w*q0x + q1x*q0w + q1y*q0z - q1z*q0y);
            q01y = ref_sat_round(q1w*q0y - q1x*q0z + q1y*q0w + q1z*q0x);
            q01z = ref_sat_round(q1w*q0z + q1x*q0y - q1y*q0x + q1z*q0w);

            q23w = ref_sat_round(q3w*q2w - q3x*q2x - q3y*q2y - q3z*q2z);
            q23x = ref_sat_round(q3w*q2x + q3x*q2w + q3y*q2z - q3z*q2y);
            q23y = ref_sat_round(q3w*q2y - q3x*q2z + q3y*q2w + q3z*q2x);
            q23z = ref_sat_round(q3w*q2z + q3x*q2y - q3y*q2x + q3z*q2w);

            qtw  = ref_sat_round(q23w*q01w - q23x*q01x - q23y*q01y - q23z*q01z);
            qtx  = ref_sat_round(q23w*q01x + q23x*q01w + q23y*q01z - q23z*q01y);
            qty  = ref_sat_round(q23w*q01y - q23x*q01z + q23y*q01w + q23z*q01x);
            qtz  = ref_sat_round(q23w*q01z + q23x*q01y - q23y*q01x + q23z*q01w);

            qvw  = ref_sat_round(-qtx*vx - qty*vy - qtz*vz);
            qvx  = ref_sat_round( qtw*vx + qty*vz - qtz*vy);
            qvy  = ref_sat_round( qtw*vy - qtx*vz + qtz*vx);
            qvz  = ref_sat_round( qtw*vz + qtx*vy - qty*vx);

            vrx  = ref_sat_round(qvx*qtw - qvw*qtx - qvy*qtz + qvz*qty);
            vry  = ref_sat_round(qvy*qtw + qvx*qtz - qvw*qty - qvz*qtx);
            vrz  = ref_sat_round(qvz*qtw + qvy*qtx - qvw*qtz - qvx*qty);

            if (qw_out !== qtw[9:0] || qx_out !== qtx[9:0] ||
                qy_out !== qty[9:0] || qz_out !== qtz[9:0] ||
                vx_out !== vrx[9:0] || vy_out !== vry[9:0] || vz_out !== vrz[9:0]) begin
                $display("FAIL [%0s]: bit-exact mismatch", label);
                $display("  q_tot got (%0d,%0d,%0d,%0d) exp (%0d,%0d,%0d,%0d)",
                         qw_out, qx_out, qy_out, qz_out, qtw, qtx, qty, qtz);
                $display("  v_rot got (%0d,%0d,%0d) exp (%0d,%0d,%0d)",
                         vx_out, vy_out, vz_out, vrx, vry, vrz);
                errors = errors + 1;
            end

            // Floating-point reference check
            if (check_float) begin
                rq0w = q0w / 256.0; rq0x = q0x / 256.0; rq0y = q0y / 256.0; rq0z = q0z / 256.0;
                rq1w = q1w / 256.0; rq1x = q1x / 256.0; rq1y = q1y / 256.0; rq1z = q1z / 256.0;
                rq2w = q2w / 256.0; rq2x = q2x / 256.0; rq2y = q2y / 256.0; rq2z = q2z / 256.0;
                rq3w = q3w / 256.0; rq3x = q3x / 256.0; rq3y = q3y / 256.0; rq3z = q3z / 256.0;
                rvx  = vx  / 256.0; rvy  = vy  / 256.0; rvz  = vz  / 256.0;

                rq01w = rq1w*rq0w - rq1x*rq0x - rq1y*rq0y - rq1z*rq0z;
                rq01x = rq1w*rq0x + rq1x*rq0w + rq1y*rq0z - rq1z*rq0y;
                rq01y = rq1w*rq0y - rq1x*rq0z + rq1y*rq0w + rq1z*rq0x;
                rq01z = rq1w*rq0z + rq1x*rq0y - rq1y*rq0x + rq1z*rq0w;

                rq23w = rq3w*rq2w - rq3x*rq2x - rq3y*rq2y - rq3z*rq2z;
                rq23x = rq3w*rq2x + rq3x*rq2w + rq3y*rq2z - rq3z*rq2y;
                rq23y = rq3w*rq2y - rq3x*rq2z + rq3y*rq2w + rq3z*rq2x;
                rq23z = rq3w*rq2z + rq3x*rq2y - rq3y*rq2x + rq3z*rq2w;

                rqtw = rq23w*rq01w - rq23x*rq01x - rq23y*rq01y - rq23z*rq01z;
                rqtx = rq23w*rq01x + rq23x*rq01w + rq23y*rq01z - rq23z*rq01y;
                rqty = rq23w*rq01y - rq23x*rq01z + rq23y*rq01w + rq23z*rq01x;
                rqtz = rq23w*rq01z + rq23x*rq01y - rq23y*rq01x + rq23z*rq01w;

                rqvw = -rqtx*rvx - rqty*rvy - rqtz*rvz;
                rqvx =  rqtw*rvx + rqty*rvz - rqtz*rvy;
                rqvy =  rqtw*rvy - rqtx*rvz + rqtz*rvx;
                rqvz =  rqtw*rvz + rqtx*rvy - rqty*rvx;

                rvrx = rqvx*rqtw - rqvw*rqtx - rqvy*rqtz + rqvz*rqty;
                rvry = rqvy*rqtw + rqvx*rqtz - rqvw*rqty - rqvz*rqtx;
                rvrz = rqvz*rqtw + rqvy*rqtx - rqvw*rqtz - rqvx*rqty;

                err_q = rabs((qw_out / 256.0) - rqtw);
                d = rabs((qx_out / 256.0) - rqtx); if (d > err_q) err_q = d;
                d = rabs((qy_out / 256.0) - rqty); if (d > err_q) err_q = d;
                d = rabs((qz_out / 256.0) - rqtz); if (d > err_q) err_q = d;

                err_v = rabs((vx_out / 256.0) - rvrx);
                d = rabs((vy_out / 256.0) - rvry); if (d > err_v) err_v = d;
                d = rabs((vz_out / 256.0) - rvrz); if (d > err_v) err_v = d;

                if (err_q > float_tol || err_v > float_tol) begin
                    $display("FAIL [%0s]: float tol exceeded (err_q=%f err_v=%f tol=%f)",
                             label, err_q, err_v, float_tol);
                    errors = errors + 1;
                end
            end

            // Deassert eval_en and verify out_valid clears while outputs hold
            @(negedge clk);
            eval_en = 1'b0;
            @(posedge clk);
            #1;
            if (out_valid !== 1'b0) begin
                $display("FAIL [%0s]: expected out_valid=0 when eval_en=0", label);
                errors = errors + 1;
            end
            if (vx_out !== vrx[9:0] || vy_out !== vry[9:0] || vz_out !== vrz[9:0]) begin
                $display("FAIL [%0s]: output registers did not hold when eval_en=0", label);
                errors = errors + 1;
            end
        end
    endtask

    // Helper for generating random unit quaternions in Q1.8
    real rw, rx, ry, rz, norm;
    integer iq0w, iq0x, iq0y, iq0z;
    integer iq1w, iq1x, iq1y, iq1z;
    integer iq2w, iq2x, iq2y, iq2z;
    integer iq3w, iq3x, iq3y, iq3z;
    integer ivx,  ivy,  ivz;

    task rand_unit_quat;
        output integer ow, ox, oy, oz;
        real tw, tx, ty, tz, n;
        begin
            tw = (($random(seed) % 1000) / 1000.0);
            tx = (($random(seed) % 1000) / 1000.0);
            ty = (($random(seed) % 1000) / 1000.0);
            tz = (($random(seed) % 1000) / 1000.0);
            n = $sqrt(tw*tw + tx*tx + ty*ty + tz*tz);
            if (n < 1.0e-6) begin
                ow = 256; ox = 0; oy = 0; oz = 0;
            end else begin
                ow = quantize_q18(tw / n);
                ox = quantize_q18(tx / n);
                oy = quantize_q18(ty / n);
                oz = quantize_q18(tz / n);
            end
        end
    endtask

    initial begin
        errors    = 0;
        seed      = 32'h13579BDF;
        rst       = 1'b1;
        load_en   = 1'b0;
        load_idx  = 5'd0;
        load_data = 10'sd0;
        eval_en   = 1'b0;

        repeat (2) @(posedge clk);
        #1;
        if (out_valid !== 1'b0) begin
            $display("FAIL [reset]: out_valid not 0 during reset");
            errors = errors + 1;
        end
        @(negedge clk);
        rst = 1'b0;

        // 1. Identity quaternions: q_tot = (1,0,0,0), v_rot = v
        run_and_check(
            256, 0, 0, 0,
            256, 0, 0, 0,
            256, 0, 0, 0,
            256, 0, 0, 0,
            128, -192, 64,
            1, 0.001, "identity"
        );
        if (qw_out !== 10'sd256 || qx_out !== 0 || qy_out !== 0 || qz_out !== 0 ||
            vx_out !== 10'sd128 || vy_out !== -10'sd192 || vz_out !== 10'sd64) begin
            $display("FAIL [identity]: unexpected exact value");
            errors = errors + 1;
        end

        // 2. Four 90-deg rotations around Z = 360-deg identity on vector
        // cos(45) = sin(45) = 0.70710678 -> 181 in Q1.8
        run_and_check(
            181, 0, 0, 181,
            181, 0, 0, 181,
            181, 0, 0, 181,
            181, 0, 0, 181,
            256, -128, 64,
            1, 0.03, "4x90deg_Z"
        );

        // 3. Single +90-deg X rotation on (0, 1, 0) -> (0, 0, 1)
        run_and_check(
            181, 181, 0, 0,
            256, 0, 0, 0,
            256, 0, 0, 0,
            256, 0, 0, 0,
            0, 256, 0,
            1, 0.02, "90deg_X"
        );

        // 4. Single +90-deg Y rotation on (0, 0, 1) -> (1, 0, 0)
        run_and_check(
            256, 0, 0, 0,
            181, 0, 181, 0,
            256, 0, 0, 0,
            256, 0, 0, 0,
            0, 0, 256,
            1, 0.02, "90deg_Y"
        );

        // 5. Single +90-deg Z rotation on (1, 0, 0) -> (0, 1, 0)
        run_and_check(
            256, 0, 0, 0,
            256, 0, 0, 0,
            181, 0, 0, 181,
            256, 0, 0, 0,
            256, 0, 0,
            1, 0.02, "90deg_Z"
        );

        // 6. Composed Rx(90) -> Ry(90) -> Rz(90) -> Rx(90) on (0, 1, 0) -> (0, 0, 1)
        run_and_check(
            181, 181, 0, 0,
            181, 0, 181, 0,
            181, 0, 0, 181,
            181, 181, 0, 0,
            0, 256, 0,
            1, 0.03, "XYZ_X_90deg"
        );

        // 7. Saturation stress test (extreme negative and positive inputs)
        run_and_check(
            -512, -512, -512, -512,
            -512,  511, -512,  511,
             511, -512,  511, -512,
             511,  511, -512, -512,
            -512,  511, -512,
            0, 0.0, "saturation"
        );

        // 8. 25 random unit-ish quaternions and vectors in [-1.0, +1.0]
        for (t = 0; t < 25; t = t + 1) begin
            rand_unit_quat(iq0w, iq0x, iq0y, iq0z);
            rand_unit_quat(iq1w, iq1x, iq1y, iq1z);
            rand_unit_quat(iq2w, iq2x, iq2y, iq2z);
            rand_unit_quat(iq3w, iq3x, iq3y, iq3z);
            ivx = ($random(seed) % 257);
            ivy = ($random(seed) % 257);
            ivz = ($random(seed) % 257);

            run_and_check(
                iq0w, iq0x, iq0y, iq0z,
                iq1w, iq1x, iq1y, iq1z,
                iq2w, iq2x, iq2y, iq2z,
                iq3w, iq3x, iq3y, iq3z,
                ivx,  ivy,  ivz,
                1, 0.04, "random_unit"
            );
        end

        if (errors == 0)
            $display("PASS");
        else
            $display("FAIL: %0d errors", errors);
        $finish;
    end
endmodule
