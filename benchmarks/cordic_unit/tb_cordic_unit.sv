// Self-checking TB for cordic_unit: random rotation/vectoring operations, back-to-back with
// random valid gaps. Each result is compared bit-exactly with an integer model of the algorithm
// in the TB, and against real math ($cos/$sin/$atan2/$sqrt) within accuracy bounds:
// rotation of (19898, 0) (= 32767/K) must give 32767*cos/sin(z) within 4 LSB; vectoring must
// give K*|(x,y)| within 4 LSB and atan2 within 2 + 4096/|v| angle LSB (the y residual limits small vectors; |v| >= 256).
`timescale 1ns/1ps
module tb_cordic_unit;
    localparam int ITER = 18, FRAC = 4, W = 22, ZW = 22, NOPS = 20000;
    localparam real PI = 3.14159265358979323846;
    reg clk = 0, rst = 1;
    always #5 clk = ~clk;

    reg               in_valid, in_mode;
    reg signed [15:0] in_x, in_y, in_z;
    wire              out_valid, out_mode;
    wire signed [17:0] out_x, out_y;
    wire signed [15:0] out_z;

    cordic_unit dut(.clk(clk), .rst(rst), .in_valid(in_valid), .in_mode(in_mode), .in_x(in_x),
        .in_y(in_y), .in_z(in_z), .out_valid(out_valid), .out_mode(out_mode), .out_x(out_x),
        .out_y(out_y), .out_z(out_z));

    longint atan_t [0:ITER-1];
    reg               q_mode [0:NOPS-1];
    reg signed [15:0] q_x [0:NOPS-1], q_y [0:NOPS-1], q_z [0:NOPS-1];
    integer seed, nq, nr, errors, i, nacc;
    real kgain;

    // integer model
    task automatic model(input reg mode, input longint x, input longint y, input longint z,
                         output longint ox, output longint oy, output longint oz);
        longint xx, yy, zz, t; integer k; reg fold, pos;
        xx = x <<< FRAC; yy = y <<< FRAC; zz = (z <<< (ZW - 16)) & ((64'd1 << ZW) - 1);
        fold = mode ? (x < 0) : (((zz >> (ZW - 1)) & 1) != ((zz >> (ZW - 2)) & 1));
        if (fold) begin xx = -xx; yy = -yy; zz = (zz + (64'd1 << (ZW - 1))) & ((64'd1 << ZW) - 1); end
        for (k = 0; k < ITER; k = k + 1) begin
            pos = mode ? (yy < 0) : (((zz >> (ZW - 1)) & 1) == 0);
            t = xx;
            if (pos) begin xx = xx - (yy >>> k); yy = yy + (t >>> k); zz = zz - atan_t[k]; end
            else     begin xx = xx + (yy >>> k); yy = yy - (t >>> k); zz = zz + atan_t[k]; end
            zz = zz & ((64'd1 << ZW) - 1);
        end
        ox = (xx + (1 << (FRAC - 1))) >>> FRAC;
        oy = (yy + (1 << (FRAC - 1))) >>> FRAC;
        oz = ((zz + (1 << (ZW - 17))) >> (ZW - 16)) & 16'hffff;
        if (oz >= 32768) oz = oz - 65536;
    endtask

    function real angdiff(input real a, input real b);   // in 16-bit angle units, wrapped
        real d; d = a - b;
        while (d > 32768) d = d - 65536;
        while (d < -32768) d = d + 65536;
        angdiff = d < 0 ? -d : d;
    endfunction

    always @(posedge clk) if (out_valid) begin
        longint ex, ey, ez; real ang, r, rx, ry;
        model(q_mode[nr], q_x[nr], q_y[nr], q_z[nr], ex, ey, ez);
        if (out_mode !== q_mode[nr] || out_x !== 18'(ex) || out_y !== 18'(ey) || out_z !== 16'(ez)) begin
            errors = errors + 1;
            if (errors < 10) $display("FAIL op%0d mode %0d in (%0d,%0d,%0d): got (%0d,%0d,%0d) exp (%0d,%0d,%0d)",
                nr, q_mode[nr], q_x[nr], q_y[nr], q_z[nr], out_x, out_y, out_z, ex, ey, ez);
        end
        if (!q_mode[nr] && q_x[nr] == 19898 && q_y[nr] == 0) begin
            ang = q_z[nr] * 2.0 * PI / 65536.0;
            rx = 32767.0 * $cos(ang); ry = 32767.0 * $sin(ang);
            nacc = nacc + 1;
            if ((out_x - rx) > 4 || (rx - out_x) > 4 || (out_y - ry) > 4 || (ry - out_y) > 4) begin
                errors = errors + 1;
                if (errors < 10) $display("FAIL accuracy rot z=%0d: got (%0d,%0d) exp (%f,%f)", q_z[nr], out_x, out_y, rx, ry);
            end
        end
        if (q_mode[nr]) begin
            r = $sqrt(1.0 * q_x[nr] * q_x[nr] + 1.0 * q_y[nr] * q_y[nr]);
            if (r >= 256) begin
                ang = q_z[nr] + $atan2(1.0 * q_y[nr], 1.0 * q_x[nr]) * 65536.0 / (2.0 * PI);
                nacc = nacc + 1;
                if ((out_x - kgain * r) > 4 || (kgain * r - out_x) > 4 || angdiff(out_z, ang) > 2.0 + 4096.0 / r) begin
                    errors = errors + 1;
                    if (errors < 10) $display("FAIL accuracy vec (%0d,%0d): got mag %0d z %0d exp %f %f",
                        q_x[nr], q_y[nr], out_x, out_z, kgain * r, ang);
                end
            end
        end
        nr = nr + 1;
    end

    initial begin
        atan_t[0] = 524288; atan_t[1] = 309505; atan_t[2] = 163534; atan_t[3] = 83012;
        atan_t[4] = 41667;  atan_t[5] = 20854;  atan_t[6] = 10430;  atan_t[7] = 5215;
        atan_t[8] = 2608;   atan_t[9] = 1304;   atan_t[10] = 652;   atan_t[11] = 326;
        atan_t[12] = 163;   atan_t[13] = 81;    atan_t[14] = 41;    atan_t[15] = 20;
        atan_t[16] = 10;    atan_t[17] = 5;
        kgain = 1.0;
        for (i = 0; i < ITER; i = i + 1) kgain = kgain * $sqrt(1.0 + $pow(2.0, -2.0 * i));
        seed = 7; errors = 0; nq = 0; nr = 0; nacc = 0;
        in_valid = 0; in_mode = 0; in_x = 0; in_y = 0; in_z = 0;
        repeat (3) @(negedge clk); rst = 0;
        while (nq < NOPS) begin
            in_valid = ($random(seed) & 7) != 0;
            in_mode = $random(seed);
            case ($random(seed) & 3)
                0: begin in_x = 19898; in_y = 0; end                  // sin/cos
                1: begin in_x = $random(seed); in_y = $random(seed); end
                2: begin in_x = $random(seed) % 1000; in_y = $random(seed) % 1000; end
                3: begin in_x = ($random(seed) & 1) ? -32768 : 32767; in_y = $random(seed); end
            endcase
            in_z = in_mode && ($random(seed) & 1) ? 0 : $random(seed);
            if (in_valid) begin
                q_mode[nq] = in_mode; q_x[nq] = in_x; q_y[nq] = in_y; q_z[nq] = in_z; nq = nq + 1;
            end
            @(negedge clk);
        end
        in_valid = 0;
        repeat (5) @(negedge clk);
        if (nr != nq) begin errors = errors + 1; $display("FAIL: %0d results for %0d ops", nr, nq); end
        $display("%0d ops, %0d accuracy checks, K = %f", nq, nacc, kgain);
        if (errors == 0) $display("PASS"); else $display("FAIL (%0d errors)", errors);
        $finish;
    end
endmodule
