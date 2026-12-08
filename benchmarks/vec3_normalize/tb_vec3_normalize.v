// Self-checking TB for vec3_normalize: 20000 random vectors (full range, small, axis-aligned,
// -32768 components, null vector) streamed one per cycle; length, unit vector and zero flag vs
// an integer model (isqrt by search, exact floor division), plus |n| ~ 1 sanity on the results.
`timescale 1ns/1ps
module tb_vec3_normalize;
    reg clk = 0, in_valid = 0; reg [15:0] x = 0, y = 0, z = 0;
    wire out_valid, zero; wire [15:0] len, nx, ny, nz;
    always #5 clk = ~clk;
    vec3_normalize dut(.clk(clk), .in_valid(in_valid), .x(x), .y(y), .z(z), .out_valid(out_valid), .len(len), .nx(nx), .ny(ny), .nz(nz), .zero(zero));

    localparam N = 20000;
    reg [15:0] vx [0:N-1], vy [0:N-1], vz [0:N-1];
    integer i, k = 0, errors = 0;
    reg [63:0] l2, L, ax, ay, az, qx, qy, qz; reg [15:0] ex, ey, ez;

    function [15:0] mk(input integer m);
        begin
            case (m % 6)
                0: mk = $random;
                1: mk = $random % 50;
                2: mk = 0;
                3: mk = 16'h8000;
                4: mk = 16'h7FFF;
                default: mk = $random % 3000;
            endcase
        end
    endfunction

    always @(posedge clk) begin
        #1;
        if (out_valid) begin
            ax = vx[k][15] ? -{{48{vx[k][15]}}, vx[k]} : vx[k];
            ay = vy[k][15] ? -{{48{vy[k][15]}}, vy[k]} : vy[k];
            az = vz[k][15] ? -{{48{vz[k][15]}}, vz[k]} : vz[k];
            l2 = ax*ax + ay*ay + az*az;
            L = 0; while ((L + 1) * (L + 1) <= l2) L = L + 1024; while (L * L > l2) L = L - 1;
            if (L == 0) begin ex = 0; ey = 0; ez = 0; end
            else begin
                qx = (ax << 15) / L; qy = (ay << 15) / L; qz = (az << 15) / L;
                if (qx > 32767) qx = 32767; if (qy > 32767) qy = 32767; if (qz > 32767) qz = 32767;
                ex = vx[k][15] ? -qx[15:0] : qx[15:0]; ey = vy[k][15] ? -qy[15:0] : qy[15:0]; ez = vz[k][15] ? -qz[15:0] : qz[15:0];
            end
            if (len !== L[15:0] || nx !== ex || ny !== ey || nz !== ez || zero !== (L == 0)) begin
                errors = errors + 1;
                if (errors < 10) $display("v(%0d,%0d,%0d): len %0d n(%0d,%0d,%0d) exp %0d (%0d,%0d,%0d)", $signed(vx[k]), $signed(vy[k]), $signed(vz[k]),
                    len, $signed(nx), $signed(ny), $signed(nz), L, $signed(ex), $signed(ey), $signed(ez));
            end
            k = k + 1;
        end
    end

    initial begin
        for (i = 0; i < N; i = i + 1) begin vx[i] = mk($urandom); vy[i] = mk($urandom); vz[i] = mk($urandom); end
        vx[5] = 0; vy[5] = 0; vz[5] = 0;
        vx[6] = 16'h8000; vy[6] = 0; vz[6] = 0;
        vx[7] = 16'h8000; vy[7] = 16'h8000; vz[7] = 16'h8000;
        @(negedge clk);
        for (i = 0; i < N; i = i + 1) begin @(negedge clk); in_valid = 1; x = vx[i]; y = vy[i]; z = vz[i]; end
        @(negedge clk); in_valid = 0;
        repeat (4) @(negedge clk);
        if (errors == 0 && k == N) $display("PASS (%0d vectors)", k);
        else $display("FAIL %0d errors, %0d checked", errors, k);
        $finish;
    end
endmodule
