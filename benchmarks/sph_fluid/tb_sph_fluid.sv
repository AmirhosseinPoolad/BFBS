// Self-checking test bench for sph_fluid.
//
// Every step of a run is compared with a direct sum over all pairs in real arithmetic, written from the
// equations in the header of the design and without cell lists. The allowed difference is the rounding
// error of the number formats, propagated through the same sums; the largest part of it that was used is printed.
// Exact checks: order and completeness of the particles after the sort, x against the velocity read back,
// momentum without viscosity, runs of several steps against single steps.
// Physics: density of a regular cubic lattice and decay of a shear wave on it, against the sums over the lattice
// points around a particle.
//
// Three selections:
//   default              small configurations a, b, c, g with shortened loops, p with all pipelines
//                        and particle memories of the default size, q with its grid; about 5 minutes
//   -DEXTENDED           the complete regression: all configurations, every reset offset, decay of the shear wave,
//                        full result buffers; hours
//   -DFULL_SIZE          one step of 6000 particles at the default parameters of the design; more than an hour
`timescale 1ns/1ps

module tb_sph_fluid;
    logic clk = 0;
    always #5 clk = !clk;
    logic [8:0] fin;
    wire  [8:0] ck = {9{clk}} & ~fin;       // the clock of an instance stops when it has finished
    int e0, e1, e2, e3, e4, e5, e6, e7, e8;

`ifdef EXTENDED
    localparam int LONG = 1;
`else
    localparam int LONG = 0;
`endif

`ifdef FULL_SIZE                        // the default parameters
    sph_bench #(.GB(4), .NB(15), .G(32), .P(8), .KIND(9)) f (.clk(ck[0]), .finished(fin[0]), .errs(e0));
    assign fin[8:1] = '1;
    assign e1 = 0;
    assign e2 = 0;
    assign e3 = 0;
    assign e4 = 0;
    assign e5 = 0;
    assign e6 = 0;
    assign e7 = 0;
    assign e8 = 0;
`else
    sph_bench #(.GB(2), .NB(9),  .G(2), .P(4),  .KIND(0), .LONG(LONG)) a (.clk(ck[0]), .finished(fin[0]), .errs(e0));   // directed cases
    sph_bench #(.GB(2), .NB(9),  .G((LONG != 0) ? 4 : 2), .P((LONG != 0) ? 8 : 4), .KIND(1), .LONG(LONG)) b (.clk(ck[1]), .finished(fin[1]), .errs(e1));   // shear wave
    sph_bench #(.GB(3), .NB(10), .G(1), .P(3),  .KIND(2), .LONG(LONG)) c (.clk(ck[2]), .finished(fin[2]), .errs(e2));   // one small group
    sph_bench #(.GB(2), .NB(4),  .G(4), .P(2),  .KIND(5), .LONG(LONG)) g (.clk(ck[5]), .finished(fin[5]), .errs(e5));   // resets
    sph_bench #(.GB(2), .NB(15), .G(32), .P(8), .KIND(7), .LONG(LONG)) p (.clk(ck[7]), .finished(fin[7]), .errs(e7));  // default groups and pipelines
    sph_bench #(.GB(4), .NB(15), .G(1), .P(2), .KIND(8), .LONG(LONG)) q (.clk(ck[8]), .finished(fin[8]), .errs(e8));   // default grid
`ifdef EXTENDED
    sph_bench #(.GB(5), .NB(4),  .G(2), .P(2),  .KIND(4), .LONG(LONG)) e (.clk(ck[4]), .finished(fin[4]), .errs(e4));   // largest grid
    sph_bench #(.GB(3), .NB(11), .G(8), .P(16), .KIND(2), .LONG(LONG)) d (.clk(ck[3]), .finished(fin[3]), .errs(e3));   // many pipelines
    sph_bench #(.GB(3), .NB(10), .G(16), .P(16), .KIND(6), .LONG(LONG)) h (.clk(ck[6]), .finished(fin[6]), .errs(e6));  // full result buffers
`else
    assign fin[3] = 1'b1;
    assign fin[4] = 1'b1;
    assign fin[6] = 1'b1;
    assign e3 = 0;
    assign e4 = 0;
    assign e6 = 0;
`endif
`endif
    initial begin
        wait (&fin);
        if (e0 + e1 + e2 + e3 + e4 + e5 + e6 + e7 + e8 == 0) $display("PASS");
        else                             $display("FAIL: %0d errors", e0 + e1 + e2 + e3 + e4 + e5 + e6 + e7 + e8);
        $finish;
    end
    initial begin
        #1_000_000_000;
        $display("FAIL: timeout, finished %b", fin);
        $finish;
    end
endmodule

module sph_bench #(
    parameter int GB = 2, parameter int NB = 9, parameter int G = 2, parameter int P = 4, parameter int KIND = 0,
    parameter int LONG = 1                          // 0: shortened loops
) (
    input  logic clk,
    output logic finished,
    output int   errs
);
    localparam int N  = 1 << NB;
    localparam int XB = GB + 24;
    localparam int LX = 1 << XB;                    // length of the box in units of x
    localparam real LR = 1 << GB;
    localparam int VM = 536870911;                  // largest velocity
    localparam real U = 1073741824.0;               // 2^30
    localparam int ONE = 16777216;                  // length 1
    localparam real UX = 16777216.0;                // 2^24

    logic            rst = 0, h_we = 0, h_re = 0;
    logic [NB+3:0]   h_addr = 0;
    logic [31:0]     h_wdata = 0;
    logic            h_rvalid, busy;
    logic [31:0]     h_rdata;
    sph_fluid #(.GB(GB), .NB(NB), .G(G), .P(P)) dut (.*);

    int t = 0;
    always @(posedge clk) t++;
    task automatic fail(input string what);
        errs++;
        if (errs <= 20) $display("ERROR %m clock %0d: %s", t, what);
    endtask

    // h_rvalid is h_re two clocks earlier
    logic [1:0] re_d = 0;
    logic       watch = 0;
    always @(posedge clk) begin
        if (watch && h_rvalid !== re_d[1]) fail("h_rvalid");
        re_d <= rst ? 2'd0 : {re_d[0], h_re};
    end

    // ---- host port; everything changes at the falling edge ----
    task automatic wr(input int a, input int d);
        h_we = 1; h_addr = a; h_wdata = d;
        @(negedge clk);
        h_we = 0;
    endtask
    task automatic wreg(input int r, input int d);
        wr((1 << (NB+3)) + r, d);
    endtask
    task automatic rreg(input int r, output int d);
        h_re = 1; h_addr = (1 << (NB+3)) + r;
        @(negedge clk);
        h_re = 0;
        @(negedge clk);
        d = h_rdata;
    endtask

    // ---- state of the particles: before the step, and read back ----
    int  n, steps;
    int  x0 [0:3*N-1], v0 [0:3*N-1], x1 [0:3*N-1], v1 [0:3*N-1];
    int  xs [0:3*N-1], vs [0:3*N-1];                // start of a run, for repeating it
    int  id0 [0:N-1], id1 [0:N-1], ids [0:N-1];
    real kr, b, nu, gr [0:2], er;
    int  gi [0:2], ei;
    logic [2:0] walls;
    logic no_tension;

    task automatic config_regs(input real kr_, input real b_, input real nu_, input int w, input int e_, input int g0, input int g1, input int g2);
        kr = $floor(kr_ * 33554432.0 + 0.5) / 33554432.0;
        b  = $floor(b_ * 33554432.0 + 0.5) / 33554432.0;
        nu = $floor(nu_ * 33554432.0 + 0.5) / 33554432.0;
        gi[0] = g0; gi[1] = g1; gi[2] = g2;
        for (int k = 0; k < 3; k++) gr[k] = gi[k] / U;
        walls = w; no_tension = w >> 3; ei = e_; er = e_ / 256.0;
        wreg(3, $rtoi(kr * 33554432.0)); wreg(4, $rtoi(b * 33554432.0)); wreg(5, $rtoi(nu * 33554432.0));
        for (int k = 0; k < 3; k++) wreg(6 + k, gi[k]);
        wreg(9, (e_ << 8) | w);
    endtask
    task automatic load;
        for (int i = 0; i < n; i++) begin
            for (int k = 0; k < 3; k++) wr(8*i + k, x0[3*i+k]);
            for (int k = 0; k < 3; k++) wr(8*i + 3 + k, v0[3*i+k]);
            id0[i] = i;
        end
        wreg(1, n);
    endtask

    int fields = 0;
    task automatic read_back;                       // one read per clock, starting with the last particle
        int q;
        q = 0;
        for (int i = 0; i < 7*n + 2; i++) begin
            h_re = i < 7*n;
            if (i < 7*n) h_addr = 8 * (n - 1 - i / 7) + i % 7;
            @(negedge clk);
            if (i > 0 && i <= 7*n) begin
                q = n - 1 - (i - 1) / 7;
                case ((i - 1) % 7)
                    0, 1, 2: x1[3*q + (i-1)%7] = h_rdata;
                    3, 4, 5: v1[3*q + (i-1)%7 - 3] = h_rdata;
                    default: id1[q] = h_rdata;
                endcase
                fields++;
            end
        end
    endtask

    int c_steps = 0, c_reset = 0, c_hits = 0, c_limited = 0, c_big = 0, c_rows = 0, c_rhosat = 0, c_satq = 0, c_neg = 0, c_rholow = 0, c_vissat = 0, c_mom = 0, c_busy = 0, c_idle = 0, c_row = 0;
    longint c_pairs = 0;
    task automatic run(input int s);
        int d, lim;
        wreg(2, s);
        wreg(0, 1);
        if (!busy) fail("busy after the start");
        lim = 0;
        while (busy && lim < ((KIND == 5) ? 20_000 : 3_000_000)) begin @(negedge clk); lim++; end
        if (busy) begin fail("does not end"); rst = 1; @(negedge clk); rst = 0; end
        read_back;
        rreg(10, d);
        if (d != s) fail($sformatf("%0d steps done, expected %0d", d, s));
    endtask

    // ---- the density unit alone: 1/rho and q against the rho it was given, 14 clocks earlier ----
    logic [26:0] rho_d [0:13];
    real         u_rho, u_vol, u_q, u_f, u_tv, u_tq, m_vol = 0, m_q = 0;
    int          c_unit = 0, c_full = 0;
    always @(posedge clk) begin
        rho_d[0] <= dut.x4;
        for (int i = 1; i < 14; i++) rho_d[i] <= rho_d[i-1];
        if (dut.den_we) begin
            u_rho = rho_d[13] / UX;
            u_f   = u_rho > 2.25 ? 2.25 : u_rho;
            u_vol = 1.0 / u_rho;
            u_tv  = 1.5e-7 * u_vol + 2.4e-7;
            u_q   = b * (u_f*u_f*u_f*u_f*u_f - u_vol*u_vol);
            u_tq  = b * (2.0*u_vol*u_tv + 1.5e-6 + u_f*2.4e-7 + u_f*u_f*u_f*2.4e-7) + ULP;
            if (u_q > 2.0) u_q = 2.0;
            if (u_q < -2.0) u_q = -2.0;
            if (u_q < 0.0 && no_tension) u_q = 0.0;
            u_vol = absr(dut.den_vol / 4194304.0 - u_vol) / u_tv;
            u_q   = absr($signed(dut.den_q) / UX - u_q) / u_tq;
            if (!(u_vol <= 1.0)) fail($sformatf("1/rho of rho = %f", u_rho));
            if (!(u_q <= 1.0)) fail($sformatf("q of rho = %f", u_rho));
            if (u_vol > m_vol) m_vol = u_vol;
            if (u_q > m_q) m_q = u_q;
            c_unit++;
        end
    end
    // groups that wait because their results are not taken
    logic [G-1:0] row_act;                          // a row of particles passes the pipelines
    for (genvar i = 0; i < G; i++) begin : g_full
        assign row_act[i] = dut.g_group[i].grp.act;
        always @(posedge clk) if (dut.g_group[i].grp.state == 3'd5 && dut.g_group[i].grp.fill >= 5'd14) c_full++;
    end

    // The last merging register is stopped for 1500 clocks at a time, always while it is empty, so that no result is
    // lost or doubled: the buffers of the groups fill and the groups have to wait.
    logic hold_tree = 0;
    if (KIND == 0) begin : g_hold
        always @(negedge clk) if (hold_tree && !dut.g_merge[1].node.o_valid) begin
            force dut.g_merge[1].node.free = 1'b0;
            repeat (1500) @(negedge clk);
            release dut.g_merge[1].node.free;
            repeat (500) @(negedge clk);
        end
    end

    // =============================== reference: one step from x0, v0 to x1, v1 ===============================
    real rho [0:N-1], vol [0:N-1], q [0:N-1], drho [0:N-1], dvol [0:N-1], dq [0:N-1];
    real m_rho = 0, m_v = 0;                        // largest part of the tolerance used
    int  cell_n [0:(1<<(3*GB))-1];
    real last_rho;

    function automatic real absr(input real a);
        absr = a < 0.0 ? -a : a;
    endfunction
    function automatic int cell_of(input int i);
        cell_of = ((x0[3*i+2] >> 24) << (2*GB)) + ((x0[3*i+1] >> 24) << GB) + (x0[3*i] >> 24);
    endfunction
    function automatic real delta(input int i, input int j, input int k);
        delta = (x0[3*i+k] - x0[3*j+k]) / UX;
        if (!walls[k]) begin
            if (delta > LR / 2.0) delta = delta - LR;
            else if (delta < -LR / 2.0) delta = delta + LR;
        end
    endfunction

    localparam real DR = 3.0e-7;                    // error of r: table 1.2e-7, two roundings
    localparam real ULP = 5.97e-8;                  // 2^-24
    task automatic check_step(input logic single);
        real r2, r, w, w3, s, ds, dd [0:2], ap [0:2], av [0:2], tp, tv, a, v, x5, tol, f, vm, rm, xr;
        int  i0, d, hit, vissat, lim, near_lim, xi, vi, sumv, dv;
        longint mom [0:2];
        logic hold;

        // ---- density ----
        rm = 0.0;
        for (int i = 0; i < n; i++) begin
            s = 0.0; ds = 0.0;
            for (int j = 0; j < n; j++) begin
                dd[0] = delta(i, j, 0);
                if (dd[0] < 1.0 && dd[0] > -1.0) begin
                    dd[1] = delta(i, j, 1); dd[2] = delta(i, j, 2);
                    r2 = dd[0]*dd[0] + dd[1]*dd[1] + dd[2]*dd[2];
                    if (r2 < 1.0) begin
                        r = $sqrt(r2); w = 1.0 - r;
                        s += w*w*w*w * (1.0 + 4.0*r);
                        ds += 20.0*r*w*w*w*DR + 4.0*ULP;
                        c_pairs++;
                    end
                end
            end
            if (s > 256.0) begin s = 256.0; c_rhosat++; end
            rho[i] = kr * s;  drho[i] = kr * (ds + 1.0e-6) + ULP;
            if (rho[i] > 8.0) begin rho[i] = 8.0; c_rhosat++; end
            if (rho[i] < 0.25) begin rho[i] = 0.25; c_rholow++; end
            if (rho[i] > rm) begin rm = rho[i]; tol = drho[i]; end
            vol[i] = 1.0 / rho[i];
            dvol[i] = drho[i] * vol[i] * vol[i] + 1.5e-7 * vol[i] + 2.4e-7;
            f  = rho[i] > 2.25 ? 2.25 : rho[i];
            x5 = f*f*f*f*f;
            q[i]  = b * (x5 - vol[i]*vol[i]);
            dq[i] = b * ((rho[i] > 2.25 ? 0.0 : 5.0*f*f*f*f*drho[i]) + 2.0*vol[i]*dvol[i]
                    + 1.0e-6 * 0.5 + 1.0e-6 + f*4.8e-7*0.5 + f*2.0*f*f*1.2e-7) + ULP;
            if (absr(q[i]) > 2.0) c_satq++;
            if (q[i] > 2.0) q[i] = 2.0;
            if (q[i] < -2.0) q[i] = -2.0;
            if (q[i] < 0.0) begin c_neg++; if (no_tension) q[i] = 0.0; end
        end
        if (single) begin
            rreg(11, d);
            last_rho = d / UX;
            if (absr(last_rho - rm) > tol + ULP) fail($sformatf("largest density %f, expected %f", last_rho, rm));
            else if (absr(last_rho - rm) / (tol + ULP) > m_rho) m_rho = absr(last_rho - rm) / (tol + ULP);
        end

        // ---- order: stable by the cell before the step ----
        for (int c = 0; c < (1 << (3*GB)); c++) cell_n[c] = 0;
        for (int i = 0; i < n; i++) cell_n[cell_of(i)]++;
        d = 0;
        for (int c = 0; c < (1 << (3*GB)); c++) begin
            if (cell_n[c] > P) c_big++;
            i0 = cell_n[c]; cell_n[c] = d; d += i0;
        end

        // ---- force and motion ----
        mom[0] = 0; mom[1] = 0; mom[2] = 0;
        lim = 0; near_lim = 0; vissat = 0; vm = 0.0;
        for (int i = 0; i < n; i++) begin
            for (int k = 0; k < 3; k++) begin ap[k] = 0.0; av[k] = 0.0; end
            tp = 0.0; tv = 0.0;
            for (int j = 0; j < n; j++) begin
                dd[0] = delta(i, j, 0);
                if (dd[0] < 1.0 && dd[0] > -1.0) begin
                    dd[1] = delta(i, j, 1); dd[2] = delta(i, j, 2);
                    r2 = dd[0]*dd[0] + dd[1]*dd[1] + dd[2]*dd[2];
                    if (r2 < 1.0) begin
                        r = $sqrt(r2); w = 1.0 - r; w3 = w*w*w;
                        s = q[i] + q[j];
                        f = vol[i] * vol[j];
                        for (int k = 0; k < 3; k++) begin
                            ap[k] += s * w3 * dd[k];
                            av[k] += f * w3 * (v0[3*i+k] - v0[3*j+k]) / U;
                        end
                        ds = 3.0*w*w*DR + 2.0*ULP;                          // error of (1 - r)^3
                        tp += r * (absr(s)*ds + (dq[i] + dq[j])*w3 + ULP) + 1.0e-9;
                        tv += f*ds + (dvol[i]*vol[j] + dvol[j]*vol[i])*w3 + 3.0e-7 + 1.6e-8*f*w3;
                    end
                end
            end
            i0 = cell_n[cell_of(i)];
            cell_n[cell_of(i)]++;
            if (id1[i0] != id0[i]) fail($sformatf("place %0d holds particle %0d, expected %0d", i0, id1[i0], id0[i]));
            for (int k = 0; k < 3; k++) begin
                if (ap[k] > 2.0) ap[k] = 2.0;
                if (ap[k] < -2.0) ap[k] = -2.0;
                if (absr(av[k]) > 32.0) begin
                    av[k] = av[k] > 0.0 ? 32.0 : -32.0;
                    vissat++;
                end
                a = ap[k] - nu * av[k] + gr[k];
                tol = tp + nu * tv + 3.0e-9;
                v = v0[3*i+k] / U + a;
                if (v * U > VM) begin v = VM / U; lim++; end
                else if (v * U < -VM) begin v = -VM / U; lim++; end
                else if ((absr(v) + tol) * U > VM) near_lim++;
                if (absr(v) > vm) vm = absr(v);
                xr = (x0[3*i+k] / UX) + v;
                vi = v1[3*i0+k]; xi = x1[3*i0+k];
                hold = 0;
                if (walls[k] && (xr < tol || xr > LR - tol - 1.2e-7)) begin         // at a wall
                    hit = (xi == 0 && v <= tol) ? 1 : (xi == LX - 1 && v >= -tol) ? 1 : 0;
                    if (hit && (xr < -tol - ULP || xr > LR + tol)) hold = 1;
                    else if (hit && absr(vi / U + er * v) < absr(vi / U - v)) hold = 1; // either side is possible here
                    else if (xr < -tol - ULP || xr > LR + tol) fail($sformatf("particle %0d is beyond a wall", id0[i]));
                end
                if (hold) begin
                    c_hits++;
                    v = -er * v; tol = er * tol + 2.0e-9;
                end else begin                                              // x follows from v exactly
                    d = (vi >= 0) ? (vi + 32) / 64 : -((-vi + 32) / 64);
                    if (xi != ((x0[3*i+k] + d) & (LX - 1))) fail($sformatf("particle %0d axis %0d: x is %0d, expected %0d", id0[i], k, xi, (x0[3*i+k] + d) & (LX - 1)));
                end
                if (absr(vi / U - v) > tol) fail($sformatf("particle %0d axis %0d: v is %e, expected %e, tolerance %e", id0[i], k, vi / U, v, tol));
                else if (absr(vi / U - v) / tol > m_v) m_v = absr(vi / U - v) / tol;
                mom[k] += longint'(vi) - longint'(v0[3*i+k]) - longint'(gi[k]);
            end
        end
        // momentum: exact without viscosity, else within the last rounding of every particle
        if (lim + near_lim == 0 && walls == 0 && vissat == 0) begin
            c_mom++;
            for (int k = 0; k < 3; k++)
                if (nu == 0.0 ? mom[k] != 0 : (mom[k] > n || mom[k] < -n)) fail($sformatf("momentum changed by %0d on axis %0d", mom[k], k));
        end
        if (single) begin
            rreg(13, d);
            if (near_lim == 0 && d != (lim > 0)) fail("flag of a limited velocity");
            rreg(12, d);
            if (absr(d / U - vm) > 1.0e-3 * vm + 1.0e-5) fail($sformatf("largest velocity %f, expected %f", d / U, vm));
        end
        if (lim > 0) c_limited++;
        c_vissat += vissat;
        c_steps++;
    endtask
    task automatic advance;                         // the state read back is the next start
        for (int i = 0; i < 3*n; i++) begin x0[i] = x1[i]; v0[i] = v1[i]; end
        for (int i = 0; i < n; i++) id0[i] = id1[i];
    endtask

    // s single steps, each checked; then the same in one run, bit for bit. After the run the largest density and
    // velocity must be those of the last step alone, and the flag of a limited velocity that of all steps together.
    int diff, s_rho, s_v, s_lim, top_rho, top_v, any_lim, c_flag = 0, c_last = 0;
    task automatic checked_run(input int s, input logic again);
        for (int i = 0; i < 3*n; i++) begin xs[i] = x0[i]; vs[i] = v0[i]; end
        load;
        top_rho = 0; top_v = 0; any_lim = 0;
        repeat (s) begin
            run(1); check_step(1); advance;
            rreg(11, s_rho); rreg(12, s_v); rreg(13, s_lim);
            if (s_rho > top_rho) top_rho = s_rho;
            if (s_v > top_v) top_v = s_v;
            any_lim = any_lim | s_lim;
        end
        if (again) begin
            for (int i = 0; i < n; i++) ids[i] = id0[i];
            for (int i = 0; i < 3*n; i++) begin
                x0[i] = xs[i]; xs[i] = x1[i]; v0[i] = vs[i]; vs[i] = v1[i];
            end
            load;
            run(s);
            diff = 0;
            for (int i = 0; i < 3*n; i++) if (x1[i] != xs[i] || v1[i] != vs[i]) diff++;
            for (int i = 0; i < n; i++) if (id1[i] != ids[i]) diff++;
            if (diff > 0) fail($sformatf("%0d steps in one run differ from single steps in %0d values", s, diff));
            advance;
            rreg(11, diff); if (diff != s_rho) fail($sformatf("largest density after %0d steps: %h, expected %h", s, diff, s_rho));
            rreg(12, diff); if (diff != s_v) fail($sformatf("largest velocity after %0d steps: %h, expected %h", s, diff, s_v));
            rreg(13, diff); if (diff != any_lim) fail($sformatf("flag of a limited velocity after %0d steps", s));
            if (any_lim == 1 && s_lim == 0) c_flag++;
            if (s_rho < top_rho && s_v < top_v) c_last++;
        end
    endtask

    // =============================== stimulus ===============================
    function automatic int rnd_v(input int m);      // -m .. m
        rnd_v = $signed($urandom) % (m + 1);
    endfunction
    task automatic random_box(input int cnt, input int vmax);
        n = cnt;
        for (int i = 0; i < 3*n; i++) begin x0[i] = $urandom & (LX - 1); v0[i] = rnd_v(vmax); end
    endtask
    task automatic few(input int cnt);              // in 2^3 cells across the borders of the box
        random_box(cnt, 30000000);
        for (int i = 0; i < 3*n; i++) x0[i] = ((x0[i] >> (GB - 1)) - ONE) & (LX - 1);
    endtask
    task automatic lattice(input int m, input int jitter);      // m^3 particles
        n = 0;
        for (int c = 0; c < m; c++) for (int bb = 0; bb < m; bb++) for (int a = 0; a < m; a++) begin
            x0[3*n]   = ((2*a + 1) * (LX / 2) / m + rnd_v(jitter)) & (LX - 1);
            x0[3*n+1] = ((2*bb + 1) * (LX / 2) / m + rnd_v(jitter)) & (LX - 1);
            x0[3*n+2] = ((2*c + 1) * (LX / 2) / m + rnd_v(jitter)) & (LX - 1);
            v0[3*n] = 0; v0[3*n+1] = 0; v0[3*n+2] = 0;
            n++;
        end
    endtask
    task automatic place(input int i, input int x, input int y, input int z, input int vx, input int vy, input int vz);
        x0[3*i] = x; x0[3*i+1] = y; x0[3*i+2] = z; v0[3*i] = vx; v0[3*i+1] = vy; v0[3*i+2] = vz;
    endtask
    task automatic need_cov(input string what, input longint cnt, input longint least);
        $display("  %m %s: %0d", what, cnt);
        if (cnt < least) fail($sformatf("coverage of '%s'", what));
    endtask

    localparam real PI = 3.14159265358979;
    function automatic real shell(input real r);    // (1 - r)^4
        shell = (1.0 - r) * (1.0 - r) * (1.0 - r) * (1.0 - r);
    endfunction
    real amp0, amp1, want, k2, mu;
    int  d, len, off, keep [1:9];
    initial begin
        finished = 0; errs = 0;
        repeat (3) @(negedge clk);
        rst = 1; @(negedge clk); rst = 0; @(negedge clk);
        watch = 1;
        if (busy !== 0) fail("busy after reset");

        case (KIND)
        0: begin
            // one particle, alone and against each wall
            config_regs(0.3, 0.05, 0.01, 0, 128, 1000, -2000, 3000);
            n = 1; place(0, 5, LX - 3, LX / 2, -100000, 200000, VM); checked_run(3, 1);
            config_regs(0.3, 0.05, 0.01, 7, 200, 0, 0, 0);
            place(0, 1000, LX - 1000, LX / 2, -VM, VM, 0); checked_run(3, 1);
            place(0, LX - 1, 0, LX - 1, 1, -1, 640); checked_run(2, 0);
            // pairs at chosen distances: 0, the last bit, both sides of 1, exactly 1, across the borders
            for (int i = 0; i < 24; i++) begin
                config_regs(0.6, 0.2, 0.1, 0, 0, 0, 0, 0);
                case (i % 8)
                    0: d = 0;
                    1: d = 1;
                    2: d = ONE - 1;
                    3: d = ONE;
                    4: d = ONE + 1;
                    5: d = ONE / 2;
                    6: d = 3;
                    default: d = 4095;
                endcase
                n = 2;
                place(0, (i * 7919 * 977) & (LX - 1), 77, LX - 5, 1000000, -2000000, 3000000);
                for (int k = 0; k < 3; k++) x0[3+k] = (x0[k] + ((k == i / 8) ? d : 0)) & (LX - 1);
                for (int k = 0; k < 3; k++) v0[3+k] = -v0[k] * 3;
                checked_run(1, 0);
            end
            // random boxes for all combinations of walls (short: 0, 7, 14 and 5)
            for (int i = 0; i < 24; i += (LONG != 0) ? 1 : 7) begin
                config_regs(0.02 + 0.004 * (i % 8), 0.002 * (i % 5), (i % 3) * 0.01, i % 16, (i * 37) % 256,
                            rnd_v(300000), rnd_v(300000), rnd_v(300000));
                random_box(100 + ((LONG != 0) ? 17 : 5) * i, (i % 4 == 3) ? VM : 20000000);
                checked_run((LONG != 0 || i == 0) ? 2 : 1, i % 6 == 0);
            end
            // positions on a grid of 2^17: a quarter of the pressure products lie halfway between two results,
            // and the momentum is conserved exactly only if these are rounded symmetrically
            config_regs(0.1, 0.03, 0.0, 0, 0, 0, 0, 0);
            random_box((LONG != 0) ? 200 : 100, 1000000);
            for (int i = 0; i < 3*n; i++) x0[i] = x0[i] & ~131071;
            checked_run(1, 0);
            // everything in one cell at the corner: pressures at their limit
            config_regs(0.4, 0.9, 0.99, 0, 0, 0, 0, 0);
            random_box(90, VM);
            for (int i = 0; i < 270; i++) x0[i] = LX - 1 - ($urandom & 24'h3FFFFF);
            checked_run((LONG != 0) ? 2 : 1, 0);
            config_regs(0.01, 0.001, 0.001, 0, 0, 0, 0, 0);
            random_box(120, 1000000);
            for (int i = 0; i < 360; i++) x0[i] = x0[i] & (ONE - 1);
            hold_tree = 1;
            checked_run((LONG != 0) ? 2 : 1, LONG != 0);
            hold_tree = 0;
            // thin and fast: sums of the viscosity at their limit
            config_regs(0.001, 0.001, 0.002, 0, 0, 0, 0, 0);
            random_box((LONG != 0) ? 150 : 100, VM);
            for (int i = 0; i < 3*n; i++) x0[i] = 2 * ONE + (x0[i] & (ONE / 4 - 1));
            checked_run(1, 0);
            // all particles, all in one place: the sum of the kernels at its limit
            config_regs(0.02, 0.001, 0.001, 0, 0, 0, 0, 0);
            random_box((LONG != 0) ? N : 260, 1000);
            for (int i = 0; i < 3*n; i++) x0[i] = ONE;
            checked_run(1, 0);
            // starts that must be ignored, registers read back, writes while busy
            wreg(1, 0); wreg(2, 5); wreg(0, 1); if (busy) fail("start with n = 0");
            wreg(1, 3); wreg(2, 0); wreg(0, 1); if (busy) fail("start with steps = 0");
            wreg(2, 5); wreg(0, 2); if (busy) fail("start without bit 0");
            for (int r = 1; r < 9; r++) wreg(r, 32'h00A5_3C10 + 32'h0011_0101 * r);
            wreg(9, 32'h0000_C50F);
            for (int r = 1; r < 9; r++) begin
                rreg(r, d);
                if (d != (r == 1 ? ((32'h00A5_3C10 + 32'h0011_0101) & (2*N - 1)) : 32'h00A5_3C10 + 32'h0011_0101 * r)) fail($sformatf("register %0d is %h", r, d));
            end
            rreg(9, d); if (d != 32'h0000_C50F) fail("register 9");
            config_regs(0.03, 0.01, 0.01, 0, 0, 1000, 0, 0);
            random_box(60, 10000000); load;
            for (int i = 0; i < n; i++) id0[i] = i;
            wreg(2, 1); wreg(0, 1);
            for (int i = 0; busy && i < 100000; i++) begin
                h_we = 1; h_addr = $urandom; h_wdata = $urandom;
                if (dut.state == 0) h_we = 0;
                h_re = i % 3 == 0;
                if (h_re) begin h_we = 0; h_addr = (1 << (NB+3)); end
                @(negedge clk);
                h_we = 0; h_re = 0;
            end
            repeat (3) @(negedge clk);
            read_back; check_step(1);
            // two particles that part: the first step limits a velocity and has the larger density, the second not
            config_regs(0.3, 0.05, 0.01, 7, 128, 60000000, 0, 0);
            n = 2;
            place(0, LX - ONE / 8, LX / 2, LX / 2, VM, 0, 0);
            place(1, LX - ONE / 8 - 3, LX / 2, LX / 2, -VM, 0, 0);
            checked_run(2, 1);
            // the largest difference of two velocities on every axis, with the momentum check
            config_regs(0.3, 0.05, 0.01, 0, 0, 0, 0, 0);
            place(0, 100, LX - 1, LX / 2, VM, -VM, VM);
            place(1, 103, 1, LX / 2, -VM, VM, -VM);
            checked_run(1, 0);
            // the largest accelerations g of both signs
            config_regs(0.3, 0.05, 0.01, 0, 0, VM, -VM, -VM);
            n = 1; place(0, 5, 6, 7, 5 - VM, VM, 100); checked_run(1, 0);
            place(0, 5, 6, 7, -VM, 3, VM - 9); checked_run(1, 0);
            // a velocity limited on one side and one axis only, for every axis and sign
            for (int i = 0; i < 6; i++) begin
                for (int k = 0; k < 3; k++) keep[k+1] = (k != i / 2) ? 0 : (i % 2 == 0) ? 1000 : -1000;
                config_regs(0.3, 0.05, 0.01, 0, 0, keep[1], keep[2], keep[3]);
                place(0, 5, 6, 7, (keep[1] < 0) ? 10 - VM : (keep[1] > 0) ? VM - 10 : 0, (keep[2] < 0) ? 10 - VM : (keep[2] > 0) ? VM - 10 : 0,
                      (keep[3] < 0) ? 10 - VM : (keep[3] > 0) ? VM - 10 : 0);
                checked_run(1, 0);
            end
            // reset while a row of 512 particles passes the pipelines, at 8 places of the row (short: 3); then at once a run of
            // one particle in the same cell, which begins its walk before the old row would have ended
            for (int i = 0; i < 8; i += (LONG != 0) ? 1 : 3) begin
                config_regs(0.02, 0.001, 0.001, 0, 0, 0, 0, 0);
                random_box(N, 1000);
                for (int k = 0; k < 3*N; k++) x0[k] = ONE;
                load; wreg(2, 1); wreg(0, 1);
                while (dut.state != 5) @(negedge clk);          // density pass
                repeat (600 + 70 * i) @(negedge clk);
                if (row_act != 0) c_row++;
                rst = 1; @(negedge clk); rst = 0;
                n = 1; place(0, ONE + 5, ONE + 6, ONE + 7, 1000, 2000, -3000);
                load; run(1); check_step(1);
            end
            need_cov("clocks with a full result buffer", c_full, 100);
            need_cov("resets in a long row", c_row, (LONG != 0) ? 4 : 2);
            need_cov("runs limited only before the last step", c_flag, 1);
            need_cov("runs with the largest values before the last step", c_last, 1);
            need_cov("reflections", c_hits, (LONG != 0) ? 200 : 30);
            need_cov("steps with a limited velocity", c_limited, 5);
            need_cov("densities at the upper limits", c_rhosat, 100);
            need_cov("densities at the lower limit", c_rholow, 100);
            need_cov("pressures at the limit", c_satq, (LONG != 0) ? 100 : 50);
            need_cov("negative pressures", c_neg, 100);
            need_cov("sums of the viscosity at the limit", c_vissat, 50);
            need_cov("steps with a momentum check", c_mom, 20);
        end
        1: begin
            // 8^3 particles in 4^3 cells, spacing 1/2. Their mass is that of a volume of 1/8 with density 1.
            // The neighbours of a particle: 6 at 1/2, 12 at sqrt(1/2), 8 at sqrt(3/4). The amplitude is small, so
            // that the lattice is not deformed. A wave sin(k y) loses the part nu / rho^2 * sum (1 - r)^3 (1 - cos(k dy))
            // in a step, here 0.0431; for a fine lattice and a long wave this tends to mu k^2. There is no pressure,
            // which would add the shear stiffness of the lattice.
            lattice(8, 0);
            mu = 0.02;
            kr = 21.0 / (2.0 * PI) / 8.0;
            config_regs(kr, 0.0, 40.0 * kr * mu, 0, 0, 0, 0, 0);
            for (int i = 0; i < n; i++) v0[3*i] = $rtoi(0.0001 * U * $sin(2.0 * PI * x0[3*i+1] / LX));
            load; run(1); check_step(1); advance;
            $display("  lattice: density %f", last_rho);
            want = kr * (1.0 + 6.0 * shell(0.5) * 3.0 + 12.0 * shell($sqrt(0.5)) * (1.0 + 4.0 * $sqrt(0.5))
                   + 8.0 * shell($sqrt(0.75)) * (1.0 + 4.0 * $sqrt(0.75)));
            if (absr(last_rho - want) > 1.0e-6) fail($sformatf("density of a lattice, expected %f", want));
            k2 = 40.0 * kr * mu / (want * want) * (1.0 - $cos(PI / 4.0)) * (2.0 * 0.125
                 + 8.0 * shell($sqrt(0.5)) / (1.0 - $sqrt(0.5)) + 8.0 * shell($sqrt(0.75)) / (1.0 - $sqrt(0.75)));
            if (LONG != 0) begin
            amp0 = 0.0;
            for (int i = 0; i < n; i++) amp0 += v0[3*i] / U * $sin(2.0 * PI * x0[3*i+1] / LX) * 2.0 / n;
            run(12); 
            advance;
            amp1 = 0.0;
            for (int i = 0; i < n; i++) amp1 += v0[3*i] / U * $sin(2.0 * PI * x0[3*i+1] / LX) * 2.0 / n;
            want = -$ln(1.0 - k2);
            $display("  shear wave: decay rate %f per step, expected %f", $ln(amp0 / amp1) / 12.0, want);
            if (absr($ln(amp0 / amp1) / 12.0 / want - 1.0) > 0.002) fail("decay of a shear wave");
            end
            // a disturbed lattice with pressure
            if (LONG != 0) begin
                lattice(7, ONE / 8);
                config_regs(kr * 1.4, 0.02, 0.05, 0, 0, 0, 0, 0);
                checked_run(4, 1);
                config_regs(kr * 1.4, 0.02, 0.0, 0, 0, 100, 200, -300);
                checked_run(3, 0);
            end
        end
        2: begin
            for (int i = 0; i < ((LONG == 0) ? 2 : (G == 1) ? 6 : 3); i++) begin
                config_regs(0.12, 0.01, 0.02, (i * 5) % 16, 60 * (i % 4), rnd_v(100000), 0, 0);
                random_box((LONG == 0) ? 100 + 50 * i : (G == 1) ? 200 + 100 * i : 700 + 250 * i, 20000000);
                checked_run(1, 0);
            end
            // a block of fluid that falls to the floor of the box
            config_regs(0.12, 0.01, 0.02, 15, 128, 0, 0, -2000000);
            random_box((LONG != 0) ? N / 2 : N / 4, 1000000);
            for (int i = 0; i < n; i++) begin x0[3*i] = x0[3*i] >> 1; x0[3*i+2] = x0[3*i+2] >> 1; end
            if (G > 1) for (int i = 0; i < 3*n; i++) x0[i] = x0[i] & (2 * ONE - 1);     // many full batches
            checked_run((G == 1 && LONG != 0) ? 3 : 1, LONG != 0);
            if (LONG != 0) begin
                random_box(N, 1000000);
                config_regs(0.06, 0.01, 0.02, 0, 0, 0, 0, 0);
                checked_run(1, 0);
            end
        end
        4: begin
            config_regs(0.5, 0.05, 0.05, 0, 0, 0, 0, 0);
            random_box(16, 10000000);
            for (int i = 0; i < 48; i++) x0[i] = (x0[i] & (ONE - 1)) + ((i % 6 < 3) ? LX - ONE : 0);   // cells at both ends
            checked_run(2, 0);
            config_regs(0.5, 0.05, 0.05, 5, 99, 0, 0, 0);
            checked_run(1, 0);
        end
        5: begin
            // One-clock reset at every offset of a step (short: every 59th) and shortly after its end, with a write to kr offered in
            // the reset clock. First a run of one particle that starts as soon as it is loaded, then, after a
            // reset at the same offset, one of 14 particles in 8 cells. The registers are written once only.
            config_regs(0.3, 0.05, 0.02, 0, 0, -100000, 0, 50000);
            for (int m = 0; m < 2; m++) begin
                few(14); load; wreg(2, 1); wreg(0, 1);
                len = 0; while (busy) begin @(negedge clk); len++; end
                $display("  a step of 14 particles takes %0d clocks", len);
                for (off = 0; off <= len + 60; off += (LONG != 0) ? 1 : 59) begin
                    few(14); load; wreg(2, 1); wreg(0, 1);
                    h_re = off[0]; h_addr = $urandom;
                    repeat (off) @(negedge clk);
                    if (busy) c_busy++; else c_idle++;
                    rst = 1; h_we = 1; h_addr = (1 << (NB+3)) + 3; h_wdata = 1;
                    @(negedge clk);
                    rst = 0; h_we = 0; h_re = 0;
                    if (busy || h_rvalid) fail("not idle after a reset");
                    c_reset++;
                    few((m == 0) ? 1 : 14); load; run(1); check_step(1);
                end
            end
            // reset of the idle design: registers and particles stay, also the word written in the clock before
            for (int m = 0; m < 4; m++) begin
                few(14); load;
                v0[41] = rnd_v(30000000);
                wr(8 * 13 + 5, v0[41]);
                repeat (m) @(negedge clk);
                rst = 1; h_we = 1; h_addr = 8 * 13 + 5; h_wdata = 1;
                @(negedge clk);
                rst = 0; h_we = 0;
                run(1); check_step(1);
            end
            // all registers keep their values over a reset, of the idle design and of a run; registers read while busy
            for (int m = 0; m < 2; m++) begin
                config_regs(0.7, 0.55, 0.35, 13, 77, -123456, 234567, -345678);
                load; wreg(2, 9 + m);
                keep[1] = n; keep[2] = 9 + m;
                keep[3] = $rtoi(kr * 33554432.0); keep[4] = $rtoi(b * 33554432.0); keep[5] = $rtoi(nu * 33554432.0);
                keep[6] = -123456; keep[7] = 234567; keep[8] = -345678; keep[9] = (77 << 8) | 13;
                rreg(0, d); if (d != 0) fail("register 0 of the idle design");
                if (m == 1) begin
                    wreg(0, 1);
                    repeat (100) @(negedge clk);
                    rreg(0, d); if (d != 1 || !busy) fail("register 0 in a run");
                    for (int r = 1; r < 10; r++) begin
                        rreg(r, d);
                        if (d != keep[r]) fail($sformatf("register %0d is %h in a run, expected %h", r, d, keep[r]));
                    end
                    if (!busy) fail("the run is over too early");
                end
                rst = 1; @(negedge clk); rst = 0;
                for (int r = 1; r < 10; r++) begin
                    rreg(r, d);
                    if (d != keep[r]) fail($sformatf("register %0d is %h after a reset, expected %h", r, d, keep[r]));
                end
                rreg(0, d); if (d != 0) fail("register 0 after a reset");
            end
            config_regs(0.3, 0.05, 0.02, 0, 0, -100000, 0, 50000);
            // the end of the step counter: a run of 2^32-1 steps, of which only those around 2^31 and the last 3 are run
            few(1); load; wreg(2, -1); wreg(0, 1);
            repeat (20) @(negedge clk);
            dut.done = 32'h7FFF_FFFC;
            for (off = 0; busy && dut.done != 32'h8000_0001 && off < 10 * len; off++) @(negedge clk);
            if (!busy || dut.done != 32'h8000_0001) fail($sformatf("run of 2^32-1 steps stops at %h", dut.done));
            dut.done = 32'hFFFF_FFFC;
            for (off = 0; busy && off < 10 * len; off++) @(negedge clk);
            rreg(10, d);
            if (busy || d != -1 || off < 3 * 200) fail($sformatf("end of a run of 2^32-1 steps: %0d after %0d clocks", d, off));
            need_cov("resets of a running step", c_busy, (LONG != 0) ? 500 : 20);
            need_cov("resets when idle", c_idle, (LONG != 0) ? 10 : 2);
        end
        6: begin
            // 16 particles in every cell with even coordinates: batches with few pairs, so that the groups
            // together deliver results faster than the unit behind the tree takes them
            config_regs(0.12, 0.01, 0.02, 0, 0, 0, 0, 0);
            random_box(1024, 1000000);
            for (int i = 0; i < n; i++) begin
                x0[3*i]   = (x0[3*i]   & (ONE - 1)) + 2 * ONE * (i % 4);
                x0[3*i+1] = (x0[3*i+1] & (ONE - 1)) + 2 * ONE * ((i / 4) % 4);
                x0[3*i+2] = (x0[3*i+2] & (ONE - 1)) + 2 * ONE * ((i / 16) % 4);
            end
            checked_run(2, 0);
            need_cov("clocks with a full result buffer", c_full, 100);
        end
        7: begin
            // two cells on both sides of the border in x, one with 8 and one with 16 particles
            config_regs(0.12, 0.01, 0.02, 0, 0, 0, 0, 0);
            n = 24;
            random_box(n, 30000000);
            for (int i = 0; i < 3*n; i++) x0[i] = (x0[i] & (ONE - 1)) - ((i % 3 == 0 && i < n) ? ONE : 0) & (LX - 1);
            checked_run(1, 0);
        end
        8: begin
            // cells at both ends of every axis, and the rest of the box
            config_regs(0.3, 0.02, 0.02, 4, 128, 0, 0, -200000);
            random_box(100, 20000000);
            for (int i = 0; i < 120; i++) x0[i] = (x0[i] & (ONE - 1)) + ((i % 6 < 3) ? LX - ONE : 0);
            checked_run(1, 0);
        end
        default: begin
            config_regs(0.12, 0.01, 0.02, 4, 128, 0, 0, -200000);
            random_box(6000, 20000000);
            // half of them in a dense block across the periodic border in x, so that all groups are busy
            for (int i = 0; i < 3000; i++) for (int k = 0; k < 3; k++) x0[3*i+k] = (x0[3*i+k] / 3 - ((k == 0) ? ONE : 0)) & (LX - 1);
            checked_run(1, 0);
        end
        endcase

        need_cov("steps", c_steps, 1);
        need_cov("pairs", c_pairs, 10);
        need_cov("densities checked in the unit", c_unit, 10);
        $display("  %m density unit, used of the tolerance: 1/rho %f, q %f", m_vol, m_q);
        need_cov("cells with several batches", c_big, (KIND == 1 || KIND == 4 || KIND == 5 || KIND == 6) ? 0 : 1);
        $display("%m: %0d clocks, %0d errors; used of the tolerance: density %f, velocity %f", t, errs, m_rho, m_v);
        finished = 1;
    end
endmodule
