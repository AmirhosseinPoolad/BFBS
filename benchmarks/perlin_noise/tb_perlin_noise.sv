// Self-checking TB: random points against a floating-point implementation of Perlin's reference
// code summed over the four octaves (tolerance 32 LSB of 2^-16: t^3 is
// truncated by up to 2 LSB and scaled by the fade polynomial factor of up to 10 before blending), with a
// random permutation table; also checks zero noise at lattice points.
`timescale 1ns/1ps
module tb_perlin_noise;
    logic clk = 0, rst = 1, we = 0, iv = 0, ov; logic [7:0] wa = 0, wd = 0; logic [23:0] x = 0, y = 0, z = 0; logic signed [18:0] n;
    always #5 clk = ~clk;
    perlin_noise dut(.clk(clk), .rst(rst), .ptab_we(we), .ptab_addr(wa), .ptab_data(wd), .in_valid(iv), .x(x), .y(y), .z(z), .out_valid(ov), .noise(n));
    int p [0:255];
    function automatic real fade(input real t); fade = t*t*t*(t*(t*6-15)+10); endfunction
    function automatic real lerp(input real t, input real a, input real b); lerp = a + t*(b-a); endfunction
    function automatic real grad(input int h, input real x, input real y, input real z);
        real u, v; h = h & 15; u = h < 8 ? x : y; v = h < 4 ? y : (h == 12 || h == 14) ? x : z;
        grad = ((h & 1) ? -u : u) + ((h & 2) ? -v : v);
    endfunction
    function automatic int P(input int i); P = p[i & 255]; endfunction
    function automatic real noise3(input real xx, input real yy, input real zz);
        int X, Y, Z, A, B, AA, AB, BA, BB; real x, y, z, u, v, w;
        X = $rtoi(xx); Y = $rtoi(yy); Z = $rtoi(zz); x = xx - X; y = yy - Y; z = zz - Z;
        u = fade(x); v = fade(y); w = fade(z);
        A = P(X)+Y; AA = P(A)+Z; AB = P(A+1)+Z; B = P(X+1)+Y; BA = P(B)+Z; BB = P(B+1)+Z;
        noise3 = lerp(w, lerp(v, lerp(u, grad(P(AA), x, y, z), grad(P(BA), x-1, y, z)), lerp(u, grad(P(AB), x, y-1, z), grad(P(BB), x-1, y-1, z))),
                         lerp(v, lerp(u, grad(P(AA+1), x, y, z-1), grad(P(BA+1), x-1, y, z-1)), lerp(u, grad(P(AB+1), x, y-1, z-1), grad(P(BB+1), x-1, y-1, z-1))));
    endfunction
    real e [0:4095]; real d, mxd = 0; int wr = 0, rd = 0, errors = 0, j, t; real s;
    always @(posedge clk) if (ov) begin
        d = n - e[rd]; if (d < 0) d = -d; if (d > mxd) mxd = d;
        if (^n === 1'bx || d > 32.0) begin errors++; if (errors < 6) $display("%0d: %0d exp %f", rd, n, e[rd]); end
        rd++;
    end
    initial begin
        for (int i = 0; i < 256; i++) p[i] = i;
        for (int i = 255; i > 0; i--) begin j = ($random & 32'h7fffffff) % (i+1); t = p[i]; p[i] = p[j]; p[j] = t; end
        repeat (20) @(negedge clk);
        for (int i = 0; i < 256; i++) begin we = 1; wa = i; wd = p[i]; @(negedge clk); end
        we = 0; rst = 0; @(negedge clk);
        for (int i = 0; i < 4000; i++) begin
            x = $random; y = $random; z = $random; if (i < 20) begin x[15:0] = 0; y[15:0] = 0; z[15:0] = 0; end
            iv = 1; s = 0;
            for (int o = 0; o < 4; o++) s += noise3(((x << o) & 24'hffffff) / 65536.0, ((y << o) & 24'hffffff) / 65536.0, ((z << o) & 24'hffffff) / 65536.0) / (1 << o);
            if (i < 20) s = 0;
            e[wr] = s * 65536; wr++; @(negedge clk);
            if (i % 11 == 0) begin iv = 0; @(negedge clk); end
        end
        iv = 0; repeat (30) @(negedge clk);
        if (errors == 0 && rd == 4000) $display("PASS (max deviation %f LSB)", mxd); else $display("FAIL %0d errors n=%0d max %f", errors, rd, mxd);
        $finish;
    end
endmodule
