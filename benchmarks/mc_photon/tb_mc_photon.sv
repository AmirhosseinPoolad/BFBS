// Testbench for mc_photon.
//  1. Every pass of every photon through the loop is recomputed in real arithmetic from the
//     definitions (path length, Snell and Fresnel, Henyey-Greenstein, rotation, roulette) with the
//     physical layer parameters and the random words the design used, and compared.
//  2. The tallies are rebuilt from the observed interactions and compared bin by bin and exactly;
//     launched weight + roulette balance = absorbed + reflected + transmitted holds exactly.
//  3. Reflectance and transmittance are compared with published values, a pure absorber with exp(-d/mfp).
//  4. rd_valid is compared in every clock with the reads that were sent, resets included.
//  5. The tallies hold other values before the first clearing, so that a bin it misses shows.
//
// Three selections:
//   default      every kind of test except the half space, with fewer photons and reset offsets; instance c has the
//                default grid, w the default number of engines, e the runs of eight layers; about 5 minutes
//   -DEXTENDED   the complete regression, about 45 minutes
//   -DFULL_SIZE  the default parameters together, about 2 hours
`timescale 1ns/1ps
module tb_mc_photon;
    wire [4:0]  fin;
    wire [31:0] e0, e1, e2, e3, e4;
`ifdef EXTENDED
    localparam int LONG = 1;
`else
    localparam int LONG = 0;
`endif
`ifdef FULL_SIZE                         // the default parameters with all 100 engines, few photons each
    mc_bench #(.E(100), .NB(7), .PHOT(5), .WRITES(0)) d (.finished(fin[0]), .errs(e0));
    assign fin[4:1] = '1;
    assign e1 = '0;
    assign e2 = '0;
    assign e3 = '0;
    assign e4 = '0;
`else
    mc_bench #(.E(2), .NB(5), .PHYS(1), .LONG(LONG), .WRITES(LONG)) a (.finished(fin[0]), .errs(e0));                // published cases, extremes
    mc_bench #(.E(2), .NB(3), .SWEEP(1), .LONG(LONG), .PHOT(200)) b (.finished(fin[1]), .errs(e1));               // resets, commands
    mc_bench #(.E(LONG != 0 ? 3 : 2), .NB(7), .LONG(LONG), .PHOT(200), .WRITES(LONG)) c (.finished(fin[2]), .errs(e2));                          // default grid
    mc_bench #(.E(1), .NB(4), .LONG(LONG), .PHOT(LONG != 0 ? 200 : 40), .WRITES(LONG)) e (.finished(fin[3]), .errs(e3));                          // a single engine
    mc_bench #(.E(100), .NB(3), .WIDE(1), .WRITES(0)) w (.finished(fin[4]), .errs(e4));    // default number of engines
`endif
    initial begin
        wait (&fin);
        if (e0 + e1 + e2 + e3 + e4 == 0) $display("PASS");
        else                   $display("FAIL: %0d errors", e0 + e1 + e2 + e3 + e4);
        $finish;
    end
    initial begin
        #20_000_000;
        $display("FAIL: timeout %b", fin);
        $finish;
    end
endmodule

module mc_bench #(
    parameter int E = 2,
    parameter int NB = 4,
    parameter int PHYS = 0,
    parameter int SWEEP = 0,
    parameter int WRITES = 1,
    parameter int WIDE = 0,             // one short run only
    parameter int LONG = 1,             // 0: fewer photons and reset offsets
    parameter int PHOT = 200            // photons per engine in the stack, without PHYS
) (
    output logic        finished,
    output logic [31:0] errs
);
    localparam real PI = 3.14159265358979323846;
    localparam real LEN_TOL = 0.0001;
    localparam int L = 28, NR = 1 << NB, NA = NR * NR;

    logic clk = 0;
    initial finished = 0;
    always begin #5 clk = !clk; wait (!finished); end
    int errors = 0;
    assign errs = errors;
    int clock = 0;
    always @(posedge clk) clock <= clock + 1;
    task automatic fail(input string s);
        errors++;
        if (errors <= 30) $display("ERROR E=%0d clock %0d: %s", E, clock, s);
        if (errors == 1000) begin $display("FAIL: giving up"); $finish; end
    endtask

    int          n_late = 0;                        // writes offered in a reset clock while busy
    logic        rst = 1, cfg_we = 0, start = 0, reseed = 0, clear = 0, busy, rd_en = 0, rd_valid;
    logic [7:0]  cfg_addr = 0;
    logic [31:0] cfg_data = 0;
    logic [15:0] rd_addr = 0;
    logic [63:0] rd_data;
    mc_photon #(.E(E), .NB(NB)) dut (.*);

    logic rst_e = 1;                    // reset as the last clock edge saw it; the stimulus changes rst at negedge
    always @(posedge clk) rst_e <= rst;

    // Every read taken is answered E + 2 clock edges later, unless a reset comes in between.
    logic [E+1:0] rd_sent = '0;
    logic         rd_check = 0;
    always @(posedge clk) begin
        rd_sent  <= rst ? '0 : (E+2)'({rd_sent, rd_en && !busy});
        rd_check <= rd_check || rst;
    end
    always @(negedge clk) if (rd_check && rd_valid !== rd_sent[E+1]) fail("rd_valid");

    // ------------------------------------------------------------------ problem
    int  nl;                            // layers
    real zb [0:8], mfp [0:7], alb [0:7], g [0:7], n [0:9];      // n[0] above, n[i+1] layer i
    bit  clr_l [0:7];
    longint w_launch;
    int  photons;

    task automatic cfg(input int f, input int i, input logic [31:0] d);
        cfg_we = 1; cfg_addr = {4'(f), 4'(i)}; cfg_data = d;
        @(negedge clk);
        cfg_we = 0; cfg_data = $urandom;
    endtask
    function automatic logic [31:0] fx(input real x, input int frac);
        fx = 32'($rtoi(x * 2.0 ** frac + (x < 0 ? -0.5 : 0.5)));
    endfunction
    task automatic configure;
        real eta;
        int  e;
        for (int i = 0; i <= nl; i++) cfg(0, i, fx(zb[i], 16));
        for (int i = 0; i < nl; i++) begin
            cfg(1, i, {clr_l[i], 6'd0, 25'(fx(mfp[i], 14))});
            cfg(2, i, fx(alb[i], 24));
            cfg(3, i, fx(1.0 - g[i], 26));
            cfg(4, i, fx(2.0 * g[i], 23));
            cfg(5, i, fx(1.0 - g[i] * g[i], 26));
            cfg(6, i, fx(1.0 + g[i] * g[i], 26));
            if (g[i] == 0.0) cfg(7, i, 32'h80000000);
            else begin
                eta = 0.5 / g[i]; e = 0;
                while (rabs(eta) >= 1.0) begin eta = eta / 2.0; e++; end
                cfg(7, i, {4'd0, 3'(e), 25'(fx(eta, 24))});
            end
            for (int d = 0; d < 2; d++) begin
                eta = n[i+1] / n[d == 0 ? i : i + 2];
                cfg(8, 2*i + d, fx(eta, 22));
                cfg(9, 2*i + d, fx(eta * eta, 21));
            end
        end
        cfg(10, 0, nl - 1);
        cfg(10, 1, photons);
        cfg(10, 2, 32'(w_launch));
    endtask

    // ------------------------------------------------------------------ monitor of the loop
    longint ta [0:NA-1], te [0:2*NR-1], trou;         // tallies rebuilt here
    int     lastbin, lastex;
    int     launched, passes, n_dep, n_hit, n_refl, n_tir, n_cross, n_exit, n_clear, n_die, n_win, n_vert, n_amb, n_far, n_keep, n_sat, n_steep = 0;
    int     n_ly [0:7];
    int     n_side [0:15], n_out [0:15];            // arrivals at and exits through the boundary {layer, down}
    int     n_lz [0:32];                            // new flights by leading zeros of the random number
    real    ex_pos, ex_z, ex_u, ex_s, ex_dw;        // largest deviations seen, as a part of the tolerance
    real    ex_len;                                 // largest deviation of the length of a direction from 1
    event        preload, skip, edge_rn;
    logic [31:0] edge0, edge1;                      // random numbers put in by edge_rn
    logic [51:0] pre_a;
    longint      pre_r, bal = 0;                    // bal: what the start values add to the energy balance
    int          skipped = 0;
    logic [E-1:0] alive, was, seeded;
    logic         was_seeded = 0;                   // the next go follows a seeding
    logic [31:0]  sw [0:12*E-1];
    logic [63:0]  seed = 0;
    task automatic seed_words;
        logic [63:0] v;
        v = seed == 0 ? 64'h9E3779B97F4A7C15 : seed;
        for (int i = 0; i < 12*E; i++) begin
            sw[i] = v[63:32] + v[31:0];
            v = v ^ (v << 13); v = v ^ (v >> 7); v = v ^ (v << 17);
        end
    endtask
    task automatic set_seed(input logic [63:0] v);
        seed = v; cfg(10, 3, v[31:0]); cfg(10, 4, v[63:32]);
    endtask

    function automatic real rabs(input real x); rabs = x < 0 ? -x : x; endfunction
    function automatic real lim(input real x);
        lim = x > 2048.0 ? 2048.0 : x < -2048.0 ? -2048.0 : x;
    endfunction
    // A direction component is at most 1 in size, whatever the rounding errors of the vector before are.
    function automatic real comp(input real x);
        comp = x > 1.0 ? 1.0 : x < -1.0 ? -1.0 : x;
    endfunction
    task automatic dev(inout real worst, input real a, input real b, input real tol, input string what);
        real d;
        d = rabs(a - b);
        if (d / tol > worst) worst = d / tol;
        if (!(d <= tol)) fail($sformatf("%s is %e, expected %e, tolerance %e", what, a, b, tol));
    endtask

    // Error of a direction that contains a root sqrt(1 - c^2), if c has the error ec: ec / root, but
    // not more than the root of ec.
    function automatic real root_tol(input real root, input real ec);
        root_tol = 0.000001 + (root * root > ec ? ec / root : $sqrt(ec));
    endfunction

    for (genvar e = 0; e < E; e++) begin : m
        logic signed [27:0] x [0:L-1], y [0:L-1];
        logic [26:0]        z [0:L-1], w [0:L-1];
        logic signed [24:0] ux [0:L-1], uy [0:L-1], uz [0:L-1];
        logic [24:0]        s [0:L-1];
        logic [2:0]         ly [0:L-1];
        logic [31:0]        r0 [0:L-1], r1 [0:L-1], r2 [0:L-1], r3a [0:L-1], r3b [0:L-1];
        assign alive[e] = dut.g_eng[e].eng.v != 0 || dut.g_eng[e].eng.left != 0;

        logic hit27 = 0, refl27 = 0;
        always @(posedge clk) begin hit27 <= dut.g_eng[e].eng.hit26; refl27 <= dut.g_eng[e].eng.refl26; end

        function automatic int sl(input int k); sl = (clock + L*4 - k) % L; endfunction

        // random generators: each component z is z = ((z & mask) << s) ^ (((z << q) ^ z) >> (k - s)), and
        // the seed words are those of the xorshift64 generator, 12 per engine
        logic [31:0] z1 [0:3], z2 [0:3], z3 [0:3];
        for (genvar k = 0; k < 4; k++) begin : gr
            always @(negedge clk) begin
                if (was_run && !dut.g_eng[e].eng.seed_mine) begin
                    z1[k] = ((z1[k] & ~32'd1) << 12)  ^ (((z1[k] << 13) ^ z1[k]) >> (31 - 12));
                    z2[k] = ((z2[k] & ~32'd7) << 4)   ^ (((z2[k] << 2)  ^ z2[k]) >> (29 - 4));
                    z3[k] = ((z3[k] & ~32'd15) << 17) ^ (((z3[k] << 3)  ^ z3[k]) >> (28 - 17));
                    if (dut.g_eng[e].eng.rn[k] !== (z1[k] ^ z2[k] ^ z3[k])) fail($sformatf("random generator %0d", k));
                end else begin
                    z1[k] = dut.g_eng[e].eng.g_rng[k].rng.s1; z2[k] = dut.g_eng[e].eng.g_rng[k].rng.s2; z3[k] = dut.g_eng[e].eng.g_rng[k].rng.s3;
                end
                if (seeded[e]) begin
                    // the chain is filled from the front: the last word of the twelve is in s1 of generator 0
                    if (z1[k] !== (sw[e*12 + 11 - 3*k] | 32'd16) || z2[k] !== (sw[e*12 + 10 - 3*k] | 32'd16) || z3[k] !== (sw[e*12 + 9 - 3*k] | 32'd16))
                        fail($sformatf("seed of generator %0d", k));
                end
            end
        end
        logic was_run = 0;
        always @(negedge clk) begin was_run <= dut.g_eng[e].eng.running; end
        assign seeded[e] = dut.g_eng[e].eng.go_i && was_seeded;

        always @(negedge clk) if (rst_e) was[e] = 0; else begin
            // values that the next clock edge takes over
            if (dut.g_eng[e].eng.v[0]) begin
                x[sl(0)] = dut.g_eng[e].eng.x0; y[sl(0)] = dut.g_eng[e].eng.y0; z[sl(0)] = dut.g_eng[e].eng.z0;
                ux[sl(0)] = dut.g_eng[e].eng.ux0; uy[sl(0)] = dut.g_eng[e].eng.uy0; uz[sl(0)] = dut.g_eng[e].eng.uz0;
                w[sl(0)] = dut.g_eng[e].eng.w0; s[sl(0)] = dut.g_eng[e].eng.s0; ly[sl(0)] = dut.g_eng[e].eng.ly[0];
            end
            r0[sl(0)]   = dut.g_eng[e].eng.rn[0];
            r1[sl(1)]   = dut.g_eng[e].eng.rn[1];
            r3a[sl(13)] = dut.g_eng[e].eng.rn[3];
            r2[sl(18)]  = dut.g_eng[e].eng.rn[2];
            r3b[sl(21)] = dut.g_eng[e].eng.rn[3];
            if (dut.g_eng[e].eng.launch) begin launched = launched + 1; mine = mine + 1; end
            if (was[e]) check_pass;
            was[e] = dut.g_eng[e].eng.v[26];
        end

        // Long runs without simulating them: the tallies get start values near their limits, and a run of
        // many photons continues with the last 25.
        int mine = 0;                               // launched by this engine in this run
        always @(preload) begin
            for (int i = 0; i < NA; i++)   dut.g_eng[e].eng.tal_a.mem[i] = dut.g_eng[e].eng.tal_a.mem[i] + pre_a;
            for (int i = 0; i < 2*NR; i++) dut.g_eng[e].eng.tal_e.mem[i] = dut.g_eng[e].eng.tal_e.mem[i] + pre_a;
            dut.g_eng[e].eng.rou = dut.g_eng[e].eng.rou + 52'(pre_r);
        end
        always @(skip) begin
            // a launch that is due at the next clock edge is counted already
            if (dut.g_eng[e].eng.left !== 24'(photons - mine + dut.g_eng[e].eng.launch)) fail("photons left");
            skipped = skipped + photons - mine + dut.g_eng[e].eng.launch - 25;
            dut.g_eng[e].eng.left = 24'd25;
        end
        always @(posedge start) mine = 0;
        // Random numbers that hardly ever come by themselves: the third component of generators 0 and 1 is set
        // so that the numbers of this clock become edge0 and edge1. The sequences go on from there.
        always @(edge_rn) begin
            z3[0] = z1[0] ^ z2[0] ^ edge0; dut.g_eng[e].eng.g_rng[0].rng.s3 = z3[0]; r0[sl(0)] = edge0;
            z3[1] = z1[1] ^ z2[1] ^ edge1; dut.g_eng[e].eng.g_rng[1].rng.s3 = z3[1]; r1[sl(1)] = edge1;
        end

        task automatic check_pass;
            int     i, l, b, nxt, ir;
            real    rx, ry, rz, rux, ruy, ruz, rs, sr, fl, p, d, fr, ca1, ca2, sa2, n1, n2, refl, xi, ct, st, psi, c, sn, a1, b1, rho, rr;
            real    vx, vy, vz, tp, tu, q, ec;
            logic   up, hit, tir, rf, ex, die, o_hit;
            longint rho2, wn, dw, xl, yl;
            i = sl(27);
            l = ly[i];
            passes = passes + 1; n_ly[l] = n_ly[l] + 1;
            rx = x[i] / 65536.0; ry = y[i] / 65536.0; rz = z[i] / 65536.0;
            rux = ux[i] / 8388608.0; ruy = uy[i] / 8388608.0; ruz = uz[i] / 8388608.0;
            up = ruz < 0; ca1 = rabs(ruz);
            rho2 = longint'(ux[i]) * ux[i] + longint'(uy[i]) * uy[i];
            // directions are not renormalised: their length may drift, but only by rounding errors
            q = rabs($sqrt(rux*rux + ruy*ruy + ruz*ruz) - 1.0);
            if (q > ex_len) ex_len = q;
            if (q > LEN_TOL) fail($sformatf("length of the direction is off by %e", q));
            // flight
            sr = s[i] / 1048576.0;
            if (s[i] == 0) begin
                sr = -$ln((2.0 * r0[i] + 1.0) / 8589934592.0);
                b = 0;
                while (b < 32 && !r0[i][31 - b]) b = b + 1;
                n_lz[b] = n_lz[b] + 1;
            end else n_keep = n_keep + 1;
            fl = clr_l[l] ? 2048.0 : sr * mfp[l];
            p = fl * ca1;
            d = up ? rz - zb[l] : zb[l+1] - rz;
            hit = p >= d;
            o_hit = hit27;
            if (hit != o_hit) begin
                // rounding may decide only when the flight ends on the boundary
                n_amb = n_amb + 1;
                if (rabs(p - d) > 0.0005 + p * 0.00001) fail($sformatf("boundary decision: way %f, distance %f", p, d));
                hit = o_hit;
            end
            fr = hit ? d / p : 1.0;
            tp = 0.00005 + fl * fr * 0.00001 + fl * 0.0000001;        // lengths, relative, and the fraction fr
            dev(ex_pos, dut.g_eng[e].eng.x27 / 65536.0, lim(rx + fl * fr * rux), tp, "x");
            dev(ex_pos, dut.g_eng[e].eng.y27 / 65536.0, lim(ry + fl * fr * ruy), tp, "y");
            if (rabs(rx + fl * fr * rux) > 2048.0 || rabs(ry + fl * fr * ruy) > 2048.0) n_sat = n_sat + 1;
            dev(ex_z, dut.g_eng[e].eng.z27 / 65536.0, hit ? (up ? zb[l] : zb[l+1]) : up ? rz - p : rz + p, hit ? 0.00001 : tp, "z");
            dev(ex_s, dut.g_eng[e].eng.s27 / 1048576.0, clr_l[l] ? s[i] / 1048576.0 : hit ? sr * (1.0 - fr) : 0.0, 0.00001 + sr * 0.00001 + 0.00001 / mfp[l], "rest of the flight");
            tu = 0.000001;
            ex = 0; die = 0; rf = 0; nxt = l; dw = 0; wn = w[i];
            if (hit) begin
                n_hit = n_hit + 1; n_side[2*l + !up] = n_side[2*l + !up] + 1;
                n1 = n[l+1]; n2 = up ? n[l] : n[l+2];
                sa2 = (n1 / n2) * (n1 / n2) * rho2 / 70368744177664.0;
                tir = sa2 >= 1.0;
                ca2 = tir ? 0.0 : $sqrt(1.0 - sa2);
                refl = tir ? 1.0 : (((n1*ca1 - n2*ca2) / (n1*ca1 + n2*ca2)) ** 2 + ((n1*ca2 - n2*ca1) / (n1*ca2 + n2*ca1)) ** 2) / 2.0;
                xi = (2.0 * r3b[i] + 1.0) / 8589934592.0;
                rf = xi < refl;
                if (rf != refl27) begin
                    n_amb = n_amb + 1;
                    if (rabs(xi - refl) > 4.0 * root_tol(ca2, 0.0000005) && rabs(sa2 - 1.0) > 0.000001) fail($sformatf("reflection decision: random %f, reflectance %f", xi, refl));
                    rf = refl27;
                end
                n_tir = n_tir + tir;
                if (rf) begin
                    n_refl = n_refl + 1;
                    vx = rux; vy = ruy; vz = -ruz;
                end else begin
                    tu = root_tol(ca2, 0.0000005);
                    vx = rux * n1 / n2; vy = ruy * n1 / n2; vz = up ? -ca2 : ca2;
                    ex = up ? l == 0 : l == nl - 1;
                    nxt = up ? l - 1 : l + 1;
                    if (!ex) n_cross = n_cross + 1; else n_out[2*l + !up] = n_out[2*l + !up] + 1;
                end
            end else if (clr_l[l]) begin
                n_clear = n_clear + 1;
                vx = rux; vy = ruy; vz = ruz;
            end else begin
                n_dep = n_dep + 1;
                xi = (2.0 * r1[i][31:8] + 1.0) / 33554432.0;
                if (g[l] == 0.0) ct = 2.0 * xi - 1.0;
                else ct = (1.0 + g[l]*g[l] - ((1.0 - g[l]*g[l]) / (1.0 - g[l] + 2.0*g[l]*xi)) ** 2) / (2.0 * g[l]);
                st = $sqrt(1.0 - ct * ct);
                // error of the cosine: 2e-7 by itself; with g also 1e-7 of 1 + g^2 and the relative
                // error of q = (1 - g^2) / (1 - g + 2 g xi), 2e-7 and what the last bits of its parts make
                ec = 0.0000002;
                if (g[l] != 0.0) begin
                    q = (1.0 - g[l]*g[l]) / (1.0 - g[l] + 2.0*g[l]*xi);
                    ec = ec + (0.0000001 + 2.0 * q * q * (0.0000002 + 0.00000001 * q / (1.0 - g[l]*g[l]) + 0.00000001 / (1.0 - g[l]*g[l])
                               + 0.00000006 * xi * q / (1.0 - g[l]*g[l]))) / rabs(2.0 * g[l]);
                end
                tu = root_tol(st, ec) + ec;
                psi = 2.0 * PI * r2[i][31:6] / 67108864.0;
                rho = $sqrt(1.0 * rho2) / 8388608.0;
                if (rho2 == 0) begin a1 = 1.0; b1 = 0.0; rho = 0.0; n_vert = n_vert + 1; end
                else begin a1 = rux / rho; b1 = ruy / rho; if (rho < 0.005) n_steep = n_steep + 1; end
                c = $cos(psi); sn = $sin(psi);
                vx = st * (a1 * ruz * c - b1 * sn) + rux * ct;
                vy = st * (b1 * ruz * c + a1 * sn) + ruy * ct;
                vz = -st * c * rho + ruz * ct;
                // weight
                dw = dut.g_eng[e].eng.val27;
                dev(ex_dw, dw, w[i] * alb[l], 1.0 + w[i] / 16777216.0, "absorbed weight");
                wn = w[i] - dw;
                if (wn < 8192) begin
                    if (r3a[i][2:0] == 0 && wn != 0) begin trou = trou + 7 * wn; wn = 8 * wn; n_win = n_win + 1; end
                    else begin trou = trou - wn; die = 1; n_die = n_die + 1; end
                end
            end
            if ((^{dut.g_eng[e].eng.x27, dut.g_eng[e].eng.y27, dut.g_eng[e].eng.z27, dut.g_eng[e].eng.w27, dut.g_eng[e].eng.s27,
                   dut.g_eng[e].eng.ux27, dut.g_eng[e].eng.uy27, dut.g_eng[e].eng.uz27, dut.g_eng[e].eng.val27}) === 1'bx) fail("unknown bits in the photon");
            if (dut.g_eng[e].eng.v[27] !== !(ex || die)) fail("photon ended or not");
            if (dut.g_eng[e].eng.dep27 !== (!hit && !clr_l[l])) fail("interaction or not");
            if (dut.g_eng[e].eng.exit27 !== ex) fail("exit or not");
            if (!die && dut.g_eng[e].eng.w27 !== wn[26:0]) fail($sformatf("weight %0d, expected %0d", dut.g_eng[e].eng.w27, wn));
            if (!ex && !die) begin
                if (dut.g_eng[e].eng.ly[27] !== nxt[2:0]) fail("layer");
                dev(ex_u, dut.g_eng[e].eng.ux27 / 8388608.0, comp(vx), tu, "ux");
                dev(ex_u, dut.g_eng[e].eng.uy27 / 8388608.0, comp(vy), tu, "uy");
                dev(ex_u, dut.g_eng[e].eng.uz27 / 8388608.0, comp(vz), tu, "uz");
            end
            if (ex || (!hit && !clr_l[l])) begin
                xl = dut.g_eng[e].eng.x27; yl = dut.g_eng[e].eng.y27;
                rr = $sqrt(1.0 * (xl * xl + yl * yl)) / 65536.0;
                ir = $rtoi(rr);
                if (longint'(ir) * ir * 64'd4294967296 > xl * xl + yl * yl) ir = ir - 1;
                if (longint'(ir + 1) * (ir + 1) * 64'd4294967296 <= xl * xl + yl * yl) ir = ir + 1;
                if (ir > NR - 1) begin ir = NR - 1; n_far = n_far + 1; end
                if (ex) begin
                    n_exit = n_exit + 1;
                    lastex = up ? ir : NR + ir;
                    te[lastex] = te[lastex] + wn;
                end else begin
                    b = dut.g_eng[e].eng.z27 >> 16;
                    lastbin = (b > NR - 1 ? NR - 1 : b) * NR + ir;
                    ta[lastbin] = ta[lastbin] + dw;
                end
            end
        endtask
        initial was[e] = 0;
        initial begin                               // defined contents before the first clearing
            #1;                                     // after any power-up contents of the memories
            for (int i = 0; i < NA; i++)   dut.g_eng[e].eng.tal_a.mem[i] = 52'h5a5a5a5a5a5a5 + 52'(i);
            for (int i = 0; i < 2*NR; i++) dut.g_eng[e].eng.tal_e.mem[i] = 52'h3c3c3c3c3c3c3 + 52'(i);
            dut.g_eng[e].eng.rou = 52'h123456789abcd;
        end
    end

    // busy covers everything that is still under way
    always @(negedge clk) if (!rst_e && alive != 0 && !busy) fail("busy low with photons under way");

    // ------------------------------------------------------------------ operation
    task automatic zero_model;
        for (int i = 0; i < NA; i++) ta[i] = 0;
        for (int i = 0; i < 2*NR; i++) te[i] = 0;
        trou = 0;
    endtask
    task automatic begin_run(input bit rs, input bit cl);
        if (cl) zero_model;
        if (rs) seed_words;
        was_seeded = rs;
        launched = 0; passes = 0; skipped = 0;
        start = 1; reseed = rs; clear = cl;
        @(negedge clk);
        start = 0; reseed = $urandom; clear = $urandom;
        if (!busy) fail("start not taken");
    endtask
    // Commands, configuration writes and reads that come while busy is high must have no effect.
    task automatic end_run(input bit noise);
        int t0;
        t0 = clock;
        while (busy && clock - t0 < 4000000) begin
            if (noise) begin
                cfg_we = 1; cfg_addr = $urandom; cfg_data = $urandom; rd_en = 1; rd_addr = $urandom;
                start = $urandom;
            end
            @(posedge clk); #1;                     // busy may fall now: nothing may be pending then
            cfg_we = 0; rd_en = 0; start = 0;
            @(negedge clk);
            if (rd_valid) fail("read answered while busy");
        end
        if (busy) fail("run does not end");
        if (launched + skipped != photons * E) fail($sformatf("%0d photons launched, expected %0d", launched, photons * E - skipped));
    endtask
    task automatic run(input bit rs, input bit cl);
        begin_run(rs, cl);
        end_run(0);
    endtask

    // Read-out in the clock after busy falls, the bins written last first.
    logic [15:0] rq [0:16700];
    int          rq_w, rq_r;
    longint      total, totr, tott, got;
    task automatic compare(input longint sent);
        int nrd;
        nrd = 0; rq_w = 0; rq_r = 0; total = 0; totr = 0; tott = 0;
        for (int i = -2; i < NA + 2*NR + 1 + E + 20; i++) begin
            rd_en = i < NA + 2*NR + 1;
            rd_addr = i == -2 ? 16'(lastbin) : i == -1 ? (lastex >= NR ? 16'h8000 : 16'h4000) + 16'(lastex % NR)
                    : i < NA ? 16'(i) : i < NA + NR ? 16'h4000 + 16'(i % NR) : i < NA + 2*NR ? 16'h8000 + 16'(i % NR) : 16'hC000 + 16'($urandom % 16384);
            if (rd_en) begin rq[rq_w] = rd_addr; rq_w++; end
            @(negedge clk);
            if (rd_valid) begin
                if ((^rd_data) === 1'bx) fail($sformatf("unknown bits in the answer to %h", rq[rq_r]));
                got = rd_data;
                case (rq[rq_r][15:14])
                    2'd0: begin if (got != ta[rq[rq_r][13:0]]) fail($sformatf("A[%0d][%0d] = %0d, expected %0d", rq[rq_r][13:0] / NR, rq[rq_r][13:0] % NR, got, ta[rq[rq_r][13:0]])); if (rq_r > 1) total += got; end
                    2'd1: begin if (got != te[rq[rq_r][6:0]]) fail($sformatf("Rd[%0d] = %0d, expected %0d", rq[rq_r][6:0], got, te[rq[rq_r][6:0]])); if (rq_r > 1) totr += got; end
                    2'd2: begin if (got != te[NR + rq[rq_r][6:0]]) fail($sformatf("Tt[%0d] = %0d, expected %0d", rq[rq_r][6:0], got, te[NR + rq[rq_r][6:0]])); if (rq_r > 1) tott += got; end
                    default: begin if (got != trou) fail($sformatf("roulette balance %0d, expected %0d", got, trou)); nrd = 1;
                             if (sent * w_launch + bal + got != total + totr + tott) fail("energy balance"); end
                endcase
                rq_r++;
            end
        end
        rd_en = 0;
        if (rq_r != rq_w || !nrd) fail($sformatf("%0d of %0d reads answered", rq_r, rq_w));
    endtask

    task automatic stats(input string name);
        $display("%s: E=%0d, %0d photons, %0d segments, A %f Rd %f Tt %f", name, E, photons * E, passes,
                 total / (1.0 * photons * E) / 67108864.0, totr / (1.0 * photons * E) / 67108864.0, tott / (1.0 * photons * E) / 67108864.0);
        $fflush;
    endtask
    always @(posedge clk) if (clock % 32768 == 32767) begin
        $display("E=%0d clock %0d: %0d interactions, %0d boundaries, %0d errors", E, clock, n_dep, n_hit, errors);
        $fflush;
    end
    task automatic one_layer(input real thick, input real m, input real a, input real gg, input real nn);
        nl = 1; zb[0] = 0.0; zb[1] = thick; mfp[0] = m; alb[0] = a; g[0] = gg; n[0] = 1.0; n[1] = nn; n[2] = 1.0; clr_l[0] = 0;
    endtask

    task automatic near(input string what, input real got_v, input real want, input real tol);
        $display("%s: %f, expected %f, limit %f", what, got_v, want, tol);
        if (rabs(got_v - want) > tol) fail({what, " differs from the expected value"});
    endtask
    // eight layers with everything at the documented ends of the ranges
    task automatic stack;
        nl = 8;
        zb[0] = 0.0; n[0] = 1.0;
        zb[1] = 3.0;          mfp[0] = 1.5;    alb[0] = 0.02; g[0] = 0.9;       n[1] = 1.4;  clr_l[0] = 0;
        zb[2] = 4.0;          mfp[1] = 1.0;    alb[1] = 0.5;  g[1] = 0.0;       n[2] = 1.52; clr_l[1] = 1;     // glass
        zb[3] = 4.00390625;   mfp[2] = 0.015625; alb[2] = 0.01; g[2] = 0.99;    n[3] = 1.0;  clr_l[2] = 0;     // 1/256 thick
        zb[4] = 9.0;          mfp[3] = 2.0;    alb[3] = 0.0;  g[3] = -0.99;     n[4] = 2.5;  clr_l[3] = 0;     // no absorption
        zb[5] = 12.0;         mfp[4] = 0.5;    alb[4] = 0.05; g[4] = 0.015625;  n[5] = 1.0;  clr_l[4] = 0;
        zb[6] = 14.0;         mfp[5] = 88.0;   alb[5] = 0.3;  g[5] = -0.015625; n[6] = 1.33; clr_l[5] = 0;
        zb[7] = 60.0;         mfp[6] = 7.0;    alb[6] = 0.1;  g[6] = 0.6;       n[7] = 1.33; clr_l[6] = 0;     // no step in n
        zb[8] = 2047.0;       mfp[7] = 88.0;   alb[7] = 0.05; g[7] = -0.5;      n[8] = 1.5;  clr_l[7] = 0;
        n[9] = 1.2;
    endtask

    // The first k of eight thin layers, all different, that most photons cross: they reach the last boundary
    // and leave through it. The last layer has a large step in n to the outside.
    task automatic thin(input int k);
        nl = k; zb[0] = 0.0; n[0] = 1.0;
        mfp[0] = 4.0; alb[0] = 0.30; g[0] = 0.8; n[1] = 1.40;
        mfp[1] = 3.0; alb[1] = 0.35; g[1] = 0.7; n[2] = 1.33;
        mfp[2] = 5.0; alb[2] = 0.25; g[2] = 0.85; n[3] = 1.45;
        mfp[3] = 2.5; alb[3] = 0.40; g[3] = 0.6; n[4] = 1.36;
        mfp[4] = 6.0; alb[4] = 0.28; g[4] = 0.9; n[5] = 1.50;
        mfp[5] = 3.5; alb[5] = 0.32; g[5] = 0.75; n[6] = 1.38;
        mfp[6] = 4.5; alb[6] = 0.38; g[6] = 0.5; n[7] = 1.43;
        mfp[7] = 5.5; alb[7] = 0.45; g[7] = 0.65; n[8] = 1.60;
        for (int i = 0; i < 8; i++) begin zb[i+1] = zb[i] + 0.75 + 0.0625 * i; clr_l[i] = 0; end
        n[k] = 2.4; n[k+1] = 1.0;
    endtask

    // Random numbers at the ends of their range: 0..32 leading zeros for the free path; for the polar angle 0, all
    // ones and 0..31 leading zeros or ones.
    task automatic edge_numbers;
        logic [31:0] t;
        int          j;
        one_layer(2000.0, 10.0, 0.3, 0.9, 1.4);
        photons = 100;
        configure;
        begin_run(0, 1);
        for (int k = 0; k < 1200; k++) begin
            j = k % 33;
            t = $urandom;
            edge0 = j == 32 ? 32'd0 : (32'h80000000 | t) >> j;
            t = $urandom;
            j = (k / 33) % 33;
            edge1 = j == 32 ? 32'd0 : (32'h80000000 | t) >> j;
            if (k[0]) edge1 = ~edge1;
            #1;
            if (alive != 0) -> edge_rn;
            @(negedge clk);
        end
        end_run(0);
        compare(photons * E); stats("ends of the random numbers");
        for (int i = 0; i <= 32; i++) if (n_lz[i] < 5) fail($sformatf("coverage of %0d leading zeros", i));
    endtask

    // Configuration writes 0..8 clocks before a reset and in the reset clock are kept; a seed written in
    // the clock of start is for the next run.
    task automatic writes_and_resets;
        int sent;
        one_layer(3.0, 1.0, 0.8, 0.5, 1.4);
        w_launch = 64'd67108864; photons = 3;
        configure;
        run(1, 1); sent = photons * E;
        for (int k = 0; k <= 8; k++) begin
            photons = 4 + k % 3;
            cfg(10, 1, photons);
            repeat (k) @(negedge clk);
            rst = 1; @(negedge clk); rst = 0;
            run(0, 0); sent += photons * E;
            photons = 1 + k % 3;
            rst = 1; cfg(10, 1, photons); rst = 0;
            run(0, 0); sent += photons * E;
        end
        photons = 2;
        cfg_we = 1; cfg_addr = 8'hA1; cfg_data = photons;       // photons per engine, with start
        begin_run(0, 0); cfg_we = 0; end_run(0); sent += photons * E;
        for (int k = 0; k < 2; k++) begin
            cfg_we = 1; cfg_addr = 8'hA3; cfg_data = $urandom;
            begin_run(1, 0); cfg_we = 0;
            seed[31:0] = cfg_data;
            end_run(0); sent += photons * E;
        end
        run(1, 0); sent += photons * E;
        compare(sent);
    endtask

    // The largest photon count, and tallies close to 2^52 and +-2^51.
    task automatic long_run;
        one_layer(3.0, 1.0, 0.3, 0.5, 1.4);
        photons = 100;
        configure;
        run(0, 1);
        sent_long = photons * E;
        for (int k = 0; k < 2; k++) begin
            pre_a = k == 0 ? 52'hffff000000000 : 52'd0;         // 2^36 below the limit
            pre_r = k == 0 ? 64'h7fff000000000 : -64'hfffe000000000;    // 2^36 from the upper, then from the lower limit
            for (int i = 0; i < NA; i++)   ta[i] = ta[i] + E * longint'(pre_a);
            for (int i = 0; i < 2*NR; i++) te[i] = te[i] + E * longint'(pre_a);
            trou = trou + E * pre_r;
            bal  = bal + (NA + 2*NR) * E * longint'(pre_a) - E * pre_r;
            #1 -> preload;
            @(negedge clk);
            photons = k == 0 ? 24'hffffff : 24'h800001;
            cfg(10, 1, photons);
            begin_run(0, 0);
            repeat (400) @(negedge clk);
            #1 -> skip;
            end_run(0);
            sent_long = sent_long + launched;
            compare(sent_long);
        end
        bal = 0;
    endtask
    int sent_long;

    longint keep_a, keep_r;
    int     len, off, go_clock = 0, go_at, n_off = 0;
    always @(posedge clk) if (dut.h_go) go_clock = clock;
    initial begin
        n_dep = 0; n_hit = 0; n_refl = 0; n_tir = 0; n_cross = 0; n_exit = 0; n_clear = 0; n_die = 0; n_win = 0; n_vert = 0; n_amb = 0; n_far = 0; n_keep = 0; n_sat = 0;
        ex_pos = 0; ex_z = 0; ex_u = 0; ex_s = 0; ex_dw = 0; ex_len = 0; lastbin = 0; lastex = 0;
        for (int i = 0; i < 8; i++) n_ly[i] = 0;
        for (int i = 0; i < 16; i++) begin n_side[i] = 0; n_out[i] = 0; end
        for (int i = 0; i <= 32; i++) n_lz[i] = 0;
        @(negedge clk); rst = 0;
        if (PHYS) begin
            set_seed(64'h9abcdef012345678);
            // The limits are about four standard deviations for the number of photons.
            // van de Hulst 1980: slab of 2 mean free paths, albedo 0.9, g = 0.75, no step in n
            one_layer(20.0, 10.0, 0.1, 0.75, 1.0);
            photons = LONG ? 15000 : 2000; w_launch = 64'd67108864;
            configure;
            run(1, 1); compare(photons * E); stats("slab");
            near("slab reflectance", totr / (1.0 * photons * E) / 67108864.0, 0.09739, LONG ? 0.005 : 0.019);
            near("slab transmittance", tott / (1.0 * photons * E) / 67108864.0, 0.66096, LONG ? 0.0075 : 0.03);
            if (LONG) begin
            // Giovanelli 1955: half space, albedo 0.9, isotropic, n = 1.5. The published value is the
            // whole reflectance; the 4% reflected at the entry never enter the design and are added here
            one_layer(2000.0, 4.0, 0.1, 0.0, 1.5);
            photons = 4000; w_launch = 64'd64424509;
            configure;
            run(0, 1); compare(photons * E); stats("half space");
            near("half space reflectance", totr / (1.0 * photons * E) / 67108864.0 + 0.04, 0.2600, 0.015);
            end
        end
        if (WIDE) begin
            one_layer(3.0, 1.0, 0.95, 0.5, 1.4);
            set_seed(64'h0123456789abcdef);
            photons = 1; w_launch = 64'd67108864;
            configure;
            run(1, 1); compare(photons * E); stats("all engines");
        end else if (LONG || !PHYS) begin
        // eight layers (short: in instance e only, one layer in b and c); two runs added up, commands while busy
        if (LONG || E == 1) stack;
        else if (SWEEP) one_layer(3.0, 1.0, 0.3, 0.5, 1.4);
        else one_layer(100.0, 12.0, 0.2, 0.5, 1.4);         // spreads over the 128x128 grid
        set_seed(PHYS ? 64'd1 : SWEEP ? 64'd0 : (E == 1 && !LONG) ? 64'hf258bf2b00000000 : 64'hffffffff00000000);   // short: a seed without photons that stay for very long
        photons = PHYS ? 2000 : PHOT; w_launch = 64'd67108864;
        configure;
        begin_run(1, 1); end_run(1);
        keep_a = trou; keep_r = te[0];
        compare(photons * E); stats("stack");
        if (NB == 7) begin                // bins that only the largest grid has
            int far_z, far_r, far_e;
            far_z = 0; far_r = 0; far_e = 0;
            for (int i = 0; i < NA; i++) if (ta[i] != 0) begin far_z += int'(i / NR >= NR/2); far_r += int'(i % NR >= NR/2); end
            for (int i = 0; i < 2*NR; i++) if (te[i] != 0) far_e += int'(i % NR >= NR/2);
            $display("filled bins in the upper halves: %0d in depth, %0d in radius, %0d of Rd and Tt", far_z, far_r, far_e);
            if (!LONG && (far_z < 20 || far_r < 20 || far_e < 5)) fail("coverage of the grid");
        end
        if (E == 1) begin
            // one to eight layers, so that every boundary is the last one once
            for (int k = 1; k <= 8; k++) begin
                thin(k);
                photons = k == 8 ? 250 : 40;
                configure;
                run(0, 1); compare(photons * E); stats($sformatf("%0d thin layers", k));
            end
            $write("arrivals at, exits through a boundary {layer, down}:");
            for (int i = 0; i < 16; i++) $write(" %0d,%0d", n_side[i], n_out[i]);
            $write("\n");
            for (int i = 0; i < 16; i++) if (n_side[i] < 40 || (i[0] && n_out[i] < 10)) fail("coverage of a boundary");
            if (n_out[15] < 100) fail("coverage of the last boundary");
            edge_numbers;
        end
        end
        // the long cases: all in both instances, or shared between them
        if (LONG ? (PHYS || SWEEP) : SWEEP) begin
        run(0, 0);
        compare(2 * photons * E); stats("stack twice");
        // the same seed gives the same result
        run(1, 1);
        if (trou != keep_a || te[0] != keep_r) fail("seeded run not repeatable");
        compare(photons * E);
        end
        if (LONG ? (PHYS || SWEEP) : PHYS) begin
        // wide clear layer below a strongly refracting one: flights far beyond the grid
        nl = 2; zb[0] = 0.0; zb[1] = 2.0; zb[2] = 2047.0; n[0] = 1.0; n[1] = 1.5; n[2] = 1.0; n[3] = 1.0;
        mfp[0] = 0.5; alb[0] = LONG ? 0.001 : 0.15; g[0] = 0.0; clr_l[0] = 0; mfp[1] = 1.0; alb[1] = 0.0; g[1] = 0.0; clr_l[1] = 1;
        photons = !LONG ? 200 : PHYS ? 1000 : 100;
        configure;
        run(0, 1); compare(photons * E); stats("gap");
        end
        if (LONG ? (PHYS || SWEEP) : SWEEP) begin
        // no photon at all, a single one, a small launch weight
        photons = 0; configure; run(0, 1); compare(0);
        photons = 1; w_launch = 64'd8191; configure; run(0, 1); compare(photons * E);
        w_launch = 64'd0; photons = 3; configure; run(0, 1); compare(photons * E);
        w_launch = 64'd67108864;
        // no scattering at all: the first interaction takes the whole weight
        one_layer(3.0, 1.5, 1.0, 0.0, 1.0);
        photons = (PHYS || !LONG) ? 1500 : 100;
        configure;
        run(0, 1); compare(photons * E); stats("absorber");
        if (PHYS || !LONG) near("absorber transmittance", tott / (1.0 * photons * E) / 67108864.0, $exp(-2.0), 0.025);
        long_run;
        // small angles from the vertical: directions with a tiny horizontal part
        one_layer(3.0, 1.0, 0.3, 0.99, 1.4);
        photons = 600;
        configure;
        run(0, 1); compare(photons * E); stats("forward scattering");
        $display("%0d scatterings close to the vertical", n_steep);
        if (n_steep < 40) fail("coverage of directions close to the vertical");
        end

        if (WRITES) writes_and_resets;
        if (SWEEP) begin : sweep
            // One-clock reset at every offset of a whole run with seeding and clearing, and into the read-out
            // behind it (short: every 17th, all while the start pulse goes through the engines, and all from
            // the last clocks of WAITING through the 16 of DRAIN); a complete run follows at once. A write to the
            // photon count or the seed offered in the reset clock while busy is high must be ignored, and so must
            // a start in the reset clock. Counted per control state: resets that change the next state.
            int n_st [0:5];                 // IDLE (with start), SEEDING, CLEARING, RUN, WAITING, DRAIN
            for (int i = 0; i < 6; i++) n_st[i] = 0;
            one_layer(3.0, 1.0, 0.8, 0.5, 1.4);
            photons = LONG ? 40 : 10;
            configure;
            begin_run(1, 1); off = clock; end_run(0); len = clock - off; go_at = go_clock - off;
            for (int k = 0; k < len + 12; k++) if (LONG || k % 17 == 0 || (k >= go_at - 2 && k <= go_at + E + 3) || k >= len - 18) begin
                n_off++;
                begin_run(1, 1);
                repeat (k) begin rd_en = !busy; rd_addr = $urandom; @(negedge clk); end
                rst = 1; start = busy ? $urandom : k[0];
                if (dut.state == 0 ? start : !(dut.state == 5 && dut.cnt == 15)) n_st[dut.state]++;
                cfg_we = busy; cfg_addr = k[0] ? 8'hA3 : 8'hA1; cfg_data = 32'd7;
                n_late += int'(busy);
                @(negedge clk);
                rst = 0; start = 0; rd_en = 0; cfg_we = 0;
                if (busy || rd_valid) fail("not idle after reset");
                begin_run(k % 3 != 0, 1); end_run(0);
                compare(photons * E);
            end
            $display("resets at %0d offsets, %0d with a write while busy", n_off, n_late);
            if (n_late < (LONG ? 100 : 20)) fail("coverage of writes in a reset clock");
            $display("resets per control state: %0d idle with start, %0d seeding, %0d clearing, %0d run, %0d waiting, %0d drain", n_st[0], n_st[1], n_st[2], n_st[3], n_st[4], n_st[5]);
            if (n_st[0] < 6 || n_st[1] < 2 || n_st[2] < 4 || n_st[3] < 1 || n_st[4] < 2 || n_st[5] < 15) fail("coverage of resets per control state");
        end
        $display("E=%0d deviations as parts of the tolerance: position %f, depth %f, direction %f, rest %f, absorbed %f; length of a direction off by %e", E, ex_pos, ex_z, ex_u, ex_s, ex_dw, ex_len);
        $display("E=%0d: %0d interactions, %0d boundaries, %0d reflected (%0d total), %0d crossed, %0d left, %0d clear, %0d roulette lost, %0d won, %0d vertical, %0d kept, %0d far, %0d at the limit, %0d ambiguous",
                 E, n_dep, n_hit, n_refl, n_tir, n_cross, n_exit, n_clear, n_die, n_win, n_vert, n_keep, n_far, n_sat, n_amb);
        $display("E=%0d: segments per layer %0d %0d %0d %0d %0d %0d %0d %0d", E, n_ly[0], n_ly[1], n_ly[2], n_ly[3], n_ly[4], n_ly[5], n_ly[6], n_ly[7]);
        if (!LONG) begin                    // the short cases are shared between the instances
            if (PHYS && (n_tir < 500 || n_vert < 20 || n_far < 100 || n_sat < 10 || n_clear < 100)) fail("coverage");
            if (SWEEP && (n_tir < 500 || n_win < 50 || n_die < 1000)) fail("coverage");
            if (E == 1) begin
                if (n_cross < 200 || n_tir < 200) fail("coverage");
                for (int i = 0; i < 8; i++) if (n_ly[i] < 20) fail("coverage of a layer");
            end
        end
        if (PHYS) begin
            if (LONG && (n_tir < 1000 || n_win < 100 || n_die < 1000 || n_vert < 20 || n_far < 100 || n_sat < 10 || n_clear < 100)) fail("coverage");
            if (LONG) for (int i = 0; i < 8; i++) if (n_ly[i] < 1000) fail("coverage of a layer");
            if (n_amb * 2000 > n_hit + n_dep) fail("too many decisions within the tolerance");
        end
        finished = 1;
    end
endmodule
