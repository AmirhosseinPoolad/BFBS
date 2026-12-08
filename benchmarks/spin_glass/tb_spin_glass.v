// Self-checking TB for spin_glass: L = 4 (64 sites), 2 replicas, random +-J couplings and
// random initial spins, three temperatures (thresholds 2^32 exp(-4 beta k)) and two runs. A
// bit-exact behavioral model (same xorshift32 generators and seeding, checkerboard Metropolis)
// predicts every spin of every replica after each run; energies and the replica overlap are
// printed from the read-back spins.
`timescale 1ns/1ps
module tb_spin_glass;
    localparam L = 4, LW = 2, R = 2, NS = L*L*L, NP = NS/2;
    reg clk = 0, rst = 1;
    always #5 clk = ~clk;
    reg ld_we = 0, cfg_we = 0, start = 0;
    reg [3*LW-1:0] ld_site = 0, rd_site = 0; reg [R+2:0] ld_data = 0;
    reg [2:0] cfg_sel = 0; reg [31:0] cfg_data = 0;
    wire busy; wire [R-1:0] rd_spin;
    spin_glass #(.L(L), .LW(LW), .R(R)) dut(.clk(clk), .rst(rst), .ld_we(ld_we), .ld_site(ld_site),
        .ld_data(ld_data), .cfg_we(cfg_we), .cfg_sel(cfg_sel), .cfg_data(cfg_data), .start(start),
        .busy(busy), .rd_site(rd_site), .rd_spin(rd_spin));
    reg [0:0] s [0:R*NS-1];
    reg [0:0] sn [0:R*NS-1];
    reg [0:0] jx [0:NS-1], jy [0:NS-1], jz [0:NS-1];
    reg [31:0] rng [0:R*NP-1];
    reg [31:0] thr [4:6];
    reg [31:0] seed, x;
    integer seedv, i, r, t, run, swp, par, nsat, X, Y, Z, errors, U, D, nsw;
    real beta;
    function integer idx(input integer x, input integer y, input integer z);
        idx = ((z + L) % L) * L * L + ((y + L) % L) * L + (x + L) % L;
    endfunction
    function sat(input j, input a, input b); sat = !(j ^ a ^ b); endfunction
    initial begin
        seedv = 21; errors = 0;
        for (i = 0; i < NS; i = i + 1) begin
            jx[i] = $random(seedv); jy[i] = $random(seedv); jz[i] = $random(seedv);
            for (r = 0; r < R; r = r + 1) s[r*NS + i] = $random(seedv);
        end
        repeat (3) @(negedge clk); rst = 0;
        for (i = 0; i < NS; i = i + 1) begin
            ld_we = 1; ld_site = i; ld_data = {s[NS + i], s[i], jz[i], jy[i], jx[i]}; @(negedge clk);
        end
        ld_we = 0;
        for (run = 0; run < 3; run = run + 1) begin
            beta = 0.3 + 0.4 * run; seed = 32'h1234567 * (run + 1); nsw = 5 + 3 * run;
            for (t = 4; t <= 6; t = t + 1) thr[t] = $rtoi(4294967295.0 * $exp(-4.0 * beta * (t - 3)));
            for (t = 0; t < 3; t = t + 1) begin cfg_we = 1; cfg_sel = t; cfg_data = thr[t + 4]; @(negedge clk); end
            cfg_sel = 3; cfg_data = seed; @(negedge clk); cfg_sel = 4; cfg_data = nsw; @(negedge clk); cfg_we = 0;
            start = 1; @(negedge clk); start = 0;
            @(negedge clk); while (busy) @(negedge clk);
            // model
            for (i = 0; i < R*NP; i = i + 1) rng[i] = (seed ^ ((i + 1) * 32'h9E3779B9)) | 1;
            for (swp = 0; swp < nsw; swp = swp + 1)
                for (par = 0; par < 2; par = par + 1) begin
                    for (r = 0; r < R; r = r + 1)
                        for (i = 0; i < NS; i = i + 1) begin
                            X = i % L; Y = (i / L) % L; Z = i / (L*L);
                            sn[r*NS + i] = s[r*NS + i];
                            if ((X + Y + Z) % 2 == par) begin
                                nsat = sat(jx[i], s[r*NS+i], s[r*NS+idx(X+1,Y,Z)]) + sat(jx[idx(X-1,Y,Z)], s[r*NS+i], s[r*NS+idx(X-1,Y,Z)]) +
                                       sat(jy[i], s[r*NS+i], s[r*NS+idx(X,Y+1,Z)]) + sat(jy[idx(X,Y-1,Z)], s[r*NS+i], s[r*NS+idx(X,Y-1,Z)]) +
                                       sat(jz[i], s[r*NS+i], s[r*NS+idx(X,Y,Z+1)]) + sat(jz[idx(X,Y,Z-1)], s[r*NS+i], s[r*NS+idx(X,Y,Z-1)]);
                                if (nsat <= 3 || rng[r*NP + i/2] < thr[nsat]) sn[r*NS + i] = !s[r*NS + i];
                            end
                        end
                    for (i = 0; i < R*NS; i = i + 1) s[i] = sn[i];
                    for (i = 0; i < R*NP; i = i + 1) begin
                        x = rng[i]; x = x ^ (x << 13); x = x ^ (x >> 17); x = x ^ (x << 5); rng[i] = x;
                    end
                end
            // compare, observables
            U = 0; D = 0;
            for (i = 0; i < NS; i = i + 1) begin
                rd_site = i; @(negedge clk);
                if (rd_spin !== {s[NS + i], s[i]}) begin
                    errors = errors + 1; if (errors < 10) $display("FAIL run %0d site %0d: %b exp %b%b", run, i, rd_spin, s[NS+i], s[i]);
                end
                X = i % L; Y = (i / L) % L; Z = i / (L*L);
                U = U + !sat(jx[i], s[i], s[idx(X+1,Y,Z)]) + !sat(jy[i], s[i], s[idx(X,Y+1,Z)]) + !sat(jz[i], s[i], s[idx(X,Y,Z+1)]);
                D = D + (s[i] ^ s[NS + i]);
            end
            $display("run %0d (beta %.1f, %0d sweeps): E/N = %f, q = %f", run, beta, nsw, (2.0*U - 3*NS) / NS, 1.0 - 2.0*D/NS);
        end
        if (errors == 0) $display("PASS (L=%0d, %0d replicas, 3 temperatures, bit-exact spins)", L, R);
        else $display("FAIL: %0d errors", errors);
        $finish;
    end
endmodule
