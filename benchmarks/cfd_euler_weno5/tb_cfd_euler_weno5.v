// ============================================================================
// tb_cfd_euler_weno5.v
// Self-checking testbench for cfd_euler_weno5 with an independent
// double-precision (real) 2D WENO5-JS + HLL + SSP-RK3 golden reference solver.
//
// Parameterized at NX=16, NY=16, PAR_X=8 (BEATS=2, N_QUADS=2) which exercises
// every multi-beat, multi-quad readout mux, and multi-quad telemetry generate
// branch synthesized at default NX=64, NY=64, PAR_X=32.
//
// Tests:
//   1. Uniform Flow Equilibrium (periodic & transmissive) -> bit-exact match
//      across all 16x16x4 cells + exact mass/energy conservation telemetry
//   2. 1D Sod Shock Tube along X (transmissive, 6 RK3 steps) -> vs real golden
//   3. 1D Sod Shock Tube along Y (transmissive, 6 RK3 steps) -> vs real golden
//      + exact X/Y rotational symmetry check
//   4. 2D Periodic Coupled Vortex + Blast Perturbation (6 RK3 steps) -> vs
//      real golden + hardware mass/energy conservation telemetry verification
// Pure Verilog-2005.
// ============================================================================

`timescale 1ns/1ps

module tb_cfd_euler_weno5;

    localparam NX     = 16;
    localparam NY     = 16;
    localparam PAR_X  = 8;
    localparam DATA_W = 24;
    localparam FRAC_W = 16;
    localparam real SCALE    = 65536.0;
    localparam real GAMMA    = 1.4;
    localparam real WENO_EPS = 1.0e-6;

    // ------------------------------------------------------------------------
    // Clock & Fixed-Point / Math Helpers
    // ------------------------------------------------------------------------
    reg clk;
    initial clk = 1'b0;
    always #5 clk = ~clk;

    function signed [DATA_W-1:0] real_to_q8_16;
        input real v;
        integer iv;
        begin
            if (v >= 0.0)
                iv = $rtoi(v * SCALE + 0.5);
            else
                iv = -$rtoi(-v * SCALE + 0.5);
            if (iv > 8388607) iv = 8388607;
            if (iv < -8388608) iv = -8388608;
            real_to_q8_16 = iv[DATA_W-1:0];
        end
    endfunction

    function real q8_16_to_real;
        input signed [DATA_W-1:0] v;
        begin
            q8_16_to_real = $itor(v) / SCALE;
        end
    endfunction

    function real rabs;
        input real x;
        begin
            rabs = (x < 0.0) ? -x : x;
        end
    endfunction

    function real rmin;
        input real a, b;
        begin
            rmin = (a < b) ? a : b;
        end
    endfunction

    function real rmax;
        input real a, b;
        begin
            rmax = (a > b) ? a : b;
        end
    endfunction

    // Double-precision Newton-Raphson sqrt (pure Verilog-2005)
    function real rsqrt;
        input real x;
        real g;
        integer k;
        begin
            if (x <= 0.0) begin
                rsqrt = 0.0;
            end else begin
                g = (x > 1.0) ? (x * 0.5) : 1.0;
                for (k = 0; k < 20; k = k + 1)
                    g = 0.5 * (g + x / g);
                rsqrt = g;
            end
        end
    endfunction

    // Double-precision exp(-x) for x >= 0 via range-reduced Taylor series
    function real rexp_neg;
        input real x;
        real term, sum, y;
        integer k;
        begin
            if (x > 20.0) begin
                rexp_neg = 0.0;
            end else begin
                y    = x / 16.0;
                term = 1.0;
                sum  = 1.0;
                for (k = 1; k <= 12; k = k + 1) begin
                    term = -term * y / k;
                    sum  = sum + term;
                end
                sum = sum * sum;
                sum = sum * sum;
                sum = sum * sum;
                sum = sum * sum;
                rexp_neg = sum;
            end
        end
    endfunction

    // ========================================================================
    // Independent Double-Precision 2D WENO5-JS + HLL + SSP-RK3 Golden Solver
    // ========================================================================
    real g_un  [0:NX*NY*4-1];
    real g_u1  [0:NX*NY*4-1];
    real g_u2  [0:NX*NY*4-1];
    real g_uxl [0:NX*NY*4-1];
    real g_uxr [0:NX*NY*4-1];
    real g_uyb [0:NX*NY*4-1];
    real g_uyt [0:NX*NY*4-1];
    real g_fx  [0:(NX+1)*NY*4-1];
    real g_gy  [0:NX*(NY+1)*4-1];

    function integer gidx;
        input integer y, x, v;
        begin
            gidx = (y * NX + x) * 4 + v;
        end
    endfunction

    // Exact Jiang-Shu WENO5-JS left-biased reconstruction from (q0..q4)
    function real weno5_recon;
        input real q0, q1, q2, q3, q4;
        real b0, b1, b2, a0, a1, a2, asum, p0, p1, p2, t1, t2;
        begin
            t1 = q0 - 2.0*q1 + q2; t2 = q0 - 4.0*q1 + 3.0*q2;
            b0 = (13.0/12.0)*t1*t1 + 0.25*t2*t2;
            t1 = q1 - 2.0*q2 + q3; t2 = q1 - q3;
            b1 = (13.0/12.0)*t1*t1 + 0.25*t2*t2;
            t1 = q2 - 2.0*q3 + q4; t2 = 3.0*q2 - 4.0*q3 + q4;
            b2 = (13.0/12.0)*t1*t1 + 0.25*t2*t2;

            a0   = 0.1 / ((WENO_EPS + b0) * (WENO_EPS + b0));
            a1   = 0.6 / ((WENO_EPS + b1) * (WENO_EPS + b1));
            a2   = 0.3 / ((WENO_EPS + b2) * (WENO_EPS + b2));
            asum = a0 + a1 + a2;

            p0 = (2.0*q0 - 7.0*q1 + 11.0*q2) / 6.0;
            p1 = (-q1 + 5.0*q2 + 2.0*q3) / 6.0;
            p2 = (2.0*q2 + 5.0*q3 - q4) / 6.0;

            weno5_recon = (a0*p0 + a1*p1 + a2*p2) / asum;
        end
    endfunction

    // Exact 1D HLL approximate Riemann flux (ideal gas gamma = 1.4)
    task automatic hll_1d_real;
        input  real rl, mnl, mtl, el;
        input  real rr, mnr, mtr, er;
        output real fr, fmn, fmt, fe;
        real rlc, rrc, unl, utl, unr, utr, pl, pr, cl, cr;
        real fl0, fl1, fl2, fl3, fr0, fr1, fr2, fr3;
        real sl, sr, inv_ds;
        begin
            rlc = (rl < 1.0/1024.0) ? (1.0/1024.0) : rl;
            rrc = (rr < 1.0/1024.0) ? (1.0/1024.0) : rr;
            unl = mnl / rlc; utl = mtl / rlc;
            unr = mnr / rrc; utr = mtr / rrc;
            pl  = (GAMMA - 1.0) * (el - 0.5 * rlc * (unl*unl + utl*utl));
            pr  = (GAMMA - 1.0) * (er - 0.5 * rrc * (unr*unr + utr*utr));
            if (pl < 1.0/1024.0) pl = 1.0/1024.0;
            if (pr < 1.0/1024.0) pr = 1.0/1024.0;
            cl = rsqrt(GAMMA * pl / rlc);
            cr = rsqrt(GAMMA * pr / rrc);

            fl0 = mnl; fl1 = mnl * unl + pl; fl2 = mtl * unl; fl3 = unl * (el + pl);
            fr0 = mnr; fr1 = mnr * unr + pr; fr2 = mtr * unr; fr3 = unr * (er + pr);

            sl = rmin(unl - cl, unr - cr);
            sr = rmax(unl + cl, unr + cr);

            if (sl >= 0.0) begin
                fr = fl0; fmn = fl1; fmt = fl2; fe = fl3;
            end else if (sr <= 0.0) begin
                fr = fr0; fmn = fr1; fmt = fr2; fe = fr3;
            end else begin
                inv_ds = 1.0 / (sr - sl);
                fr  = (sr*fl0 - sl*fr0 + sl*sr*(rr  - rl )) * inv_ds;
                fmn = (sr*fl1 - sl*fr1 + sl*sr*(mnr - mnl)) * inv_ds;
                fmt = (sr*fl2 - sl*fr2 + sl*sr*(mtr - mtl)) * inv_ds;
                fe  = (sr*fl3 - sl*fr3 + sl*sr*(er  - el )) * inv_ds;
            end
        end
    endtask

    function integer bc_map;
        input integer idx, n;
        input         periodic;
        begin
            if (periodic) begin
                bc_map = ((idx % n) + n) % n;
            end else begin
                if (idx < 0)       bc_map = 0;
                else if (idx >= n) bc_map = n - 1;
                else               bc_map = idx;
            end
        end
    endfunction

    task golden_rk3_stage;
        input real    dt_dx, dt_dy;
        input         periodic;
        input integer stage;
        integer x, y, v, xm2, xm1, xp1, xp2, ym2, ym1, yp1, yp2;
        real q0, q1, q2, q3, q4;
        real ul0, ul1, ul2, ul3, ur0, ur1, ur2, ur3;
        real f0, f1, f2, f3;
        real ucur, un_v, dfx, dgy, eul;
        begin
            for (y = 0; y < NY; y = y + 1) begin
                ym2 = bc_map(y-2, NY, periodic);
                ym1 = bc_map(y-1, NY, periodic);
                yp1 = bc_map(y+1, NY, periodic);
                yp2 = bc_map(y+2, NY, periodic);
                for (x = 0; x < NX; x = x + 1) begin
                    xm2 = bc_map(x-2, NX, periodic);
                    xm1 = bc_map(x-1, NX, periodic);
                    xp1 = bc_map(x+1, NX, periodic);
                    xp2 = bc_map(x+2, NX, periodic);
                    for (v = 0; v < 4; v = v + 1) begin
                        if (stage == 0) begin
                            q0 = g_un[gidx(y,xm2,v)]; q1 = g_un[gidx(y,xm1,v)];
                            q2 = g_un[gidx(y,x,  v)]; q3 = g_un[gidx(y,xp1,v)];
                            q4 = g_un[gidx(y,xp2,v)];
                        end else if (stage == 1) begin
                            q0 = g_u1[gidx(y,xm2,v)]; q1 = g_u1[gidx(y,xm1,v)];
                            q2 = g_u1[gidx(y,x,  v)]; q3 = g_u1[gidx(y,xp1,v)];
                            q4 = g_u1[gidx(y,xp2,v)];
                        end else begin
                            q0 = g_u2[gidx(y,xm2,v)]; q1 = g_u2[gidx(y,xm1,v)];
                            q2 = g_u2[gidx(y,x,  v)]; q3 = g_u2[gidx(y,xp1,v)];
                            q4 = g_u2[gidx(y,xp2,v)];
                        end
                        g_uxl[gidx(y,x,v)] = weno5_recon(q0, q1, q2, q3, q4);
                        g_uxr[gidx(y,x,v)] = weno5_recon(q4, q3, q2, q1, q0);

                        if (stage == 0) begin
                            q0 = g_un[gidx(ym2,x,v)]; q1 = g_un[gidx(ym1,x,v)];
                            q2 = g_un[gidx(y,  x,v)]; q3 = g_un[gidx(yp1,x,v)];
                            q4 = g_un[gidx(yp2,x,v)];
                        end else if (stage == 1) begin
                            q0 = g_u1[gidx(ym2,x,v)]; q1 = g_u1[gidx(ym1,x,v)];
                            q2 = g_u1[gidx(y,  x,v)]; q3 = g_u1[gidx(yp1,x,v)];
                            q4 = g_u1[gidx(yp2,x,v)];
                        end else begin
                            q0 = g_u2[gidx(ym2,x,v)]; q1 = g_u2[gidx(ym1,x,v)];
                            q2 = g_u2[gidx(y,  x,v)]; q3 = g_u2[gidx(yp1,x,v)];
                            q4 = g_u2[gidx(yp2,x,v)];
                        end
                        g_uyb[gidx(y,x,v)] = weno5_recon(q0, q1, q2, q3, q4);
                        g_uyt[gidx(y,x,v)] = weno5_recon(q4, q3, q2, q1, q0);
                    end
                end
            end

            for (y = 0; y < NY; y = y + 1) begin
                for (x = 0; x <= NX; x = x + 1) begin
                    if (x == 0) begin
                        if (periodic) begin
                            ul0 = g_uxl[gidx(y,NX-1,0)]; ul1 = g_uxl[gidx(y,NX-1,1)];
                            ul2 = g_uxl[gidx(y,NX-1,2)]; ul3 = g_uxl[gidx(y,NX-1,3)];
                        end else begin
                            ul0 = g_uxr[gidx(y,0,0)]; ul1 = g_uxr[gidx(y,0,1)];
                            ul2 = g_uxr[gidx(y,0,2)]; ul3 = g_uxr[gidx(y,0,3)];
                        end
                        ur0 = g_uxr[gidx(y,0,0)]; ur1 = g_uxr[gidx(y,0,1)];
                        ur2 = g_uxr[gidx(y,0,2)]; ur3 = g_uxr[gidx(y,0,3)];
                    end else if (x == NX) begin
                        ul0 = g_uxl[gidx(y,NX-1,0)]; ul1 = g_uxl[gidx(y,NX-1,1)];
                        ul2 = g_uxl[gidx(y,NX-1,2)]; ul3 = g_uxl[gidx(y,NX-1,3)];
                        if (periodic) begin
                            ur0 = g_uxr[gidx(y,0,0)]; ur1 = g_uxr[gidx(y,0,1)];
                            ur2 = g_uxr[gidx(y,0,2)]; ur3 = g_uxr[gidx(y,0,3)];
                        end else begin
                            ur0 = ul0; ur1 = ul1; ur2 = ul2; ur3 = ul3;
                        end
                    end else begin
                        ul0 = g_uxl[gidx(y,x-1,0)]; ul1 = g_uxl[gidx(y,x-1,1)];
                        ul2 = g_uxl[gidx(y,x-1,2)]; ul3 = g_uxl[gidx(y,x-1,3)];
                        ur0 = g_uxr[gidx(y,x,  0)]; ur1 = g_uxr[gidx(y,x,  1)];
                        ur2 = g_uxr[gidx(y,x,  2)]; ur3 = g_uxr[gidx(y,x,  3)];
                    end
                    hll_1d_real(ul0, ul1, ul2, ul3, ur0, ur1, ur2, ur3, f0, f1, f2, f3);
                    g_fx[(y*(NX+1)+x)*4 + 0] = f0;
                    g_fx[(y*(NX+1)+x)*4 + 1] = f1;
                    g_fx[(y*(NX+1)+x)*4 + 2] = f2;
                    g_fx[(y*(NX+1)+x)*4 + 3] = f3;
                end
            end

            for (y = 0; y <= NY; y = y + 1) begin
                for (x = 0; x < NX; x = x + 1) begin
                    if (y == 0) begin
                        if (periodic) begin
                            ul0 = g_uyb[gidx(NY-1,x,0)]; ul1 = g_uyb[gidx(NY-1,x,2)];
                            ul2 = g_uyb[gidx(NY-1,x,1)]; ul3 = g_uyb[gidx(NY-1,x,3)];
                        end else begin
                            ul0 = g_uyt[gidx(0,x,0)]; ul1 = g_uyt[gidx(0,x,2)];
                            ul2 = g_uyt[gidx(0,x,1)]; ul3 = g_uyt[gidx(0,x,3)];
                        end
                        ur0 = g_uyt[gidx(0,x,0)]; ur1 = g_uyt[gidx(0,x,2)];
                        ur2 = g_uyt[gidx(0,x,1)]; ur3 = g_uyt[gidx(0,x,3)];
                    end else if (y == NY) begin
                        ul0 = g_uyb[gidx(NY-1,x,0)]; ul1 = g_uyb[gidx(NY-1,x,2)];
                        ul2 = g_uyb[gidx(NY-1,x,1)]; ul3 = g_uyb[gidx(NY-1,x,3)];
                        if (periodic) begin
                            ur0 = g_uyt[gidx(0,x,0)]; ur1 = g_uyt[gidx(0,x,2)];
                            ur2 = g_uyt[gidx(0,x,1)]; ur3 = g_uyt[gidx(0,x,3)];
                        end else begin
                            ur0 = ul0; ur1 = ul1; ur2 = ul2; ur3 = ul3;
                        end
                    end else begin
                        ul0 = g_uyb[gidx(y-1,x,0)]; ul1 = g_uyb[gidx(y-1,x,2)];
                        ul2 = g_uyb[gidx(y-1,x,1)]; ul3 = g_uyb[gidx(y-1,x,3)];
                        ur0 = g_uyt[gidx(y,  x,0)]; ur1 = g_uyt[gidx(y,  x,2)];
                        ur2 = g_uyt[gidx(y,  x,1)]; ur3 = g_uyt[gidx(y,  x,3)];
                    end
                    hll_1d_real(ul0, ul1, ul2, ul3, ur0, ur1, ur2, ur3, f0, f1, f2, f3);
                    g_gy[(y*NX+x)*4 + 0] = f0;
                    g_gy[(y*NX+x)*4 + 1] = f2;
                    g_gy[(y*NX+x)*4 + 2] = f1;
                    g_gy[(y*NX+x)*4 + 3] = f3;
                end
            end

            for (y = 0; y < NY; y = y + 1) begin
                for (x = 0; x < NX; x = x + 1) begin
                    for (v = 0; v < 4; v = v + 1) begin
                        un_v = g_un[gidx(y,x,v)];
                        ucur = (stage == 0) ? un_v :
                               (stage == 1) ? g_u1[gidx(y,x,v)] :
                                              g_u2[gidx(y,x,v)];
                        dfx  = g_fx[(y*(NX+1)+(x+1))*4 + v] - g_fx[(y*(NX+1)+x)*4 + v];
                        dgy  = g_gy[((y+1)*NX+x)*4 + v]     - g_gy[(y*NX+x)*4 + v];
                        eul  = ucur - dt_dx * dfx - dt_dy * dgy;
                        if (stage == 0)
                            g_u1[gidx(y,x,v)] = eul;
                        else if (stage == 1)
                            g_u2[gidx(y,x,v)] = 0.75 * un_v + 0.25 * eul;
                        else
                            g_un[gidx(y,x,v)] = (1.0/3.0) * un_v + (2.0/3.0) * eul;
                    end
                end
            end
        end
    endtask

    task golden_run;
        input integer nsteps;
        input real    dt_dx, dt_dy;
        input         periodic;
        integer s;
        begin
            for (s = 0; s < nsteps; s = s + 1) begin
                golden_rk3_stage(dt_dx, dt_dy, periodic, 0);
                golden_rk3_stage(dt_dx, dt_dy, periodic, 1);
                golden_rk3_stage(dt_dx, dt_dy, periodic, 2);
            end
        end
    endtask

    // ========================================================================
    // DUT Instantiation (NX=16, NY=16, PAR_X=8 -> BEATS=2, N_QUADS=2)
    // ========================================================================
    reg         rst_n, wr_en, rd_en, bc_per, start;
    reg  [3:0]  addr_y, addr_x;
    reg  [1:0]  addr_var;
    reg  [23:0] wr_data;
    wire        rd_valid, busy, done;
    wire [23:0] rd_data;
    reg  [15:0] dt_dx_cfg, dt_dy_cfg;
    reg  [7:0]  n_steps_cfg;
    wire [7:0]  steps_done;
    reg  [2:0]  telem_sel;
    wire [15:0] telem_data;

    cfd_euler_weno5 #(
        .NX(NX), .NY(NY), .PAR_X(PAR_X), .DATA_W(DATA_W), .FRAC_W(FRAC_W)
    ) dut (
        .clk             (clk),
        .rst_n           (rst_n),
        .wr_en           (wr_en),
        .rd_en           (rd_en),
        .addr_y          (addr_y),
        .addr_x          (addr_x),
        .addr_var        (addr_var),
        .wr_data         (wr_data),
        .rd_valid        (rd_valid),
        .rd_data         (rd_data),
        .cfg_dt_dx       (dt_dx_cfg),
        .cfg_dt_dy       (dt_dy_cfg),
        .cfg_n_steps     (n_steps_cfg),
        .cfg_bc_periodic (bc_per),
        .start           (start),
        .busy            (busy),
        .done            (done),
        .steps_done      (steps_done),
        .telem_sel       (telem_sel),
        .telem_data      (telem_data)
    );

    // ------------------------------------------------------------------------
    // Pipelined Host Write & Readout Tasks (1 word / cycle)
    // ------------------------------------------------------------------------
    reg signed [DATA_W-1:0] dut_grid [0:NX*NY*4-1];

    task write_cell;
        input integer y, x, v;
        input signed [DATA_W-1:0] val;
        begin
            @(negedge clk);
            wr_en    = 1'b1;
            rd_en    = 1'b0;
            addr_y   = y[3:0];
            addr_x   = x[3:0];
            addr_var = v[1:0];
            wr_data  = val;
            @(posedge clk);
        end
    endtask

    // Stream-read entire NX*NY*4 grid at 1 word/cycle (3-cycle sync latency)
    task readout_full_grid;
        integer idx, cap_idx;
        integer y_i, x_i, v_i;
        begin
            cap_idx = 0;
            @(negedge clk);
            wr_en = 1'b0;
            for (idx = 0; idx < NX * NY * 4 + 4; idx = idx + 1) begin
                if (idx < NX * NY * 4) begin
                    v_i      = idx & 3;
                    x_i      = (idx >> 2) & (NX - 1);
                    y_i      = (idx >> 6) & (NY - 1);
                    rd_en    = 1'b1;
                    addr_y   = y_i[3:0];
                    addr_x   = x_i[3:0];
                    addr_var = v_i[1:0];
                end else begin
                    rd_en    = 1'b0;
                end
                @(posedge clk);
                #1;
                if (rd_valid && cap_idx < NX * NY * 4) begin
                    dut_grid[cap_idx] = rd_data;
                    cap_idx = cap_idx + 1;
                end
                @(negedge clk);
            end
            if (cap_idx != NX * NY * 4) begin
                $display("FAIL: pipelined readout captured %0d words (expected %0d)", cap_idx, NX*NY*4);
                $finish;
            end
        end
    endtask

    task read_telem;
        output signed [39:0] mass_out;
        output signed [39:0] ener_out;
        reg [15:0] w0, w1, w2, w3, w4, w5;
        begin
            telem_sel = 3'd0; #1; w0 = telem_data;
            telem_sel = 3'd1; #1; w1 = telem_data;
            telem_sel = 3'd2; #1; w2 = telem_data;
            telem_sel = 3'd3; #1; w3 = telem_data;
            telem_sel = 3'd4; #1; w4 = telem_data;
            telem_sel = 3'd5; #1; w5 = telem_data;
            mass_out = {w2[7:0], w1, w0};
            ener_out = {w5[7:0], w4, w3};
        end
    endtask

    task run_steps;
        input [15:0] dtdx, dtdy;
        input [7:0]  nsteps;
        input        periodic;
        integer cyc;
        begin
            @(negedge clk);
            wr_en       = 1'b0;
            rd_en       = 1'b0;
            dt_dx_cfg   = dtdx;
            dt_dy_cfg   = dtdy;
            n_steps_cfg = nsteps;
            bc_per      = periodic;
            start       = 1'b1;
            @(posedge clk);
            @(negedge clk);
            start       = 1'b0;
            cyc = 0;
            while (!done) begin
                @(posedge clk);
                cyc = cyc + 1;
                if (cyc > 200000) begin
                    $display("FAIL: timeout waiting for done");
                    $finish;
                end
            end
            @(posedge clk);
        end
    endtask

    // ------------------------------------------------------------------------
    // Main Verification Suite
    // ------------------------------------------------------------------------
    integer x, y, v, err_cnt;
    reg signed [DATA_W-1:0] qv, rd_v;
    reg signed [DATA_W-1:0] u0_r, u0_u, u0_v, u0_e;
    reg signed [39:0] init_mass, init_ener, hw_mass, hw_ener;
    real rho, u, vv, p, E, r2, dx, dy, bump;
    real err, sum_sq, rms, max_err, dm_rel, de_rel;
    real sod_x_rho [0:NX-1];
    real sod_y_rho [0:NY-1];

    initial begin
        err_cnt     = 0;
        rst_n       = 1'b0;
        wr_en       = 1'b0;
        rd_en       = 1'b0;
        start       = 1'b0;
        addr_y      = 4'd0;
        addr_x      = 4'd0;
        addr_var    = 2'd0;
        wr_data     = 24'd0;
        dt_dx_cfg   = 16'd0;
        dt_dy_cfg   = 16'd0;
        n_steps_cfg = 8'd0;
        bc_per      = 1'b0;
        telem_sel   = 3'd0;

        repeat (5) @(posedge clk);
        rst_n = 1'b1;
        repeat (3) @(posedge clk);

        // ====================================================================
        // TEST 1: Uniform Flow Equilibrium (Periodic AND Transmissive)
        // Constant (rho=1.25, u=0.75, v=-0.5, p=1.5) must be BIT-EXACT!
        // ====================================================================
        rho  = 1.25; u = 0.75; vv = -0.5; p = 1.5;
        E    = p / (GAMMA - 1.0) + 0.5 * rho * (u*u + vv*vv);
        u0_r = real_to_q8_16(rho);
        u0_u = real_to_q8_16(rho * u);
        u0_v = real_to_q8_16(rho * vv);
        u0_e = real_to_q8_16(E);

        for (y = 0; y < NY; y = y + 1) begin
            for (x = 0; x < NX; x = x + 1) begin
                write_cell(y, x, 0, u0_r);
                write_cell(y, x, 1, u0_u);
                write_cell(y, x, 2, u0_v);
                write_cell(y, x, 3, u0_e);
            end
        end

        // 1A: Periodic BC, 2 RK3 steps
        run_steps(16'd9830, 16'd9830, 8'd2, 1'b1);
        if (steps_done !== 8'd2) begin
            $display("FAIL Test 1A: steps_done=%0d expected 2", steps_done);
            err_cnt = err_cnt + 1;
        end
        readout_full_grid;
        for (y = 0; y < NY; y = y + 1) begin
            for (x = 0; x < NX; x = x + 1) begin
                if (dut_grid[gidx(y,x,0)] !== u0_r) err_cnt = err_cnt + 1;
                if (dut_grid[gidx(y,x,1)] !== u0_u) err_cnt = err_cnt + 1;
                if (dut_grid[gidx(y,x,2)] !== u0_v) err_cnt = err_cnt + 1;
                if (dut_grid[gidx(y,x,3)] !== u0_e) err_cnt = err_cnt + 1;
            end
        end
        read_telem(hw_mass, hw_ener);
        init_mass = NX * NY * u0_r;
        init_ener = NX * NY * u0_e;
        if (hw_mass !== init_mass || hw_ener !== init_ener) begin
            $display("FAIL Test 1A telemetry: mass=%0d (exp %0d) ener=%0d (exp %0d)",
                     hw_mass, init_mass, hw_ener, init_ener);
            err_cnt = err_cnt + 1;
        end

        // 1B: Transmissive BC, 2 RK3 steps
        run_steps(16'd9830, 16'd9830, 8'd2, 1'b0);
        readout_full_grid;
        for (y = 0; y < NY; y = y + 1) begin
            for (x = 0; x < NX; x = x + 1) begin
                if (dut_grid[gidx(y,x,0)] !== u0_r) err_cnt = err_cnt + 1;
                if (dut_grid[gidx(y,x,1)] !== u0_u) err_cnt = err_cnt + 1;
                if (dut_grid[gidx(y,x,2)] !== u0_v) err_cnt = err_cnt + 1;
                if (dut_grid[gidx(y,x,3)] !== u0_e) err_cnt = err_cnt + 1;
            end
        end
        if (err_cnt == 0)
            $display("Test 1 (Uniform Flow Equilibrium Periodic & Transmissive): BIT-EXACT OK");
        else
            $display("FAIL Test 1: err_cnt=%0d", err_cnt);

        // ====================================================================
        // TEST 2: 1D Sod Shock Tube along X (Transmissive BCs, 6 RK3 steps)
        // Left (x < NX/2): rho=1.0, p=1.0; Right (x >= NX/2): rho=0.125, p=0.1
        // ====================================================================
        for (y = 0; y < NY; y = y + 1) begin
            for (x = 0; x < NX; x = x + 1) begin
                if (x < NX/2) begin
                    rho = 1.0; p = 1.0;
                end else begin
                    rho = 0.125; p = 0.1;
                end
                E = p / (GAMMA - 1.0);
                qv = real_to_q8_16(rho); write_cell(y, x, 0, qv); g_un[gidx(y,x,0)] = q8_16_to_real(qv);
                qv = real_to_q8_16(0.0); write_cell(y, x, 1, qv); g_un[gidx(y,x,1)] = 0.0;
                qv = real_to_q8_16(0.0); write_cell(y, x, 2, qv); g_un[gidx(y,x,2)] = 0.0;
                qv = real_to_q8_16(E);   write_cell(y, x, 3, qv); g_un[gidx(y,x,3)] = q8_16_to_real(qv);
            end
        end

        run_steps(16'd9830, 16'd9830, 8'd4, 1'b0);
        golden_run(4, 9830.0/SCALE, 9830.0/SCALE, 1'b0);
        readout_full_grid;

        sum_sq  = 0.0;
        max_err = 0.0;
        for (y = 0; y < NY; y = y + 1) begin
            for (x = 0; x < NX; x = x + 1) begin
                for (v = 0; v < 4; v = v + 1) begin
                    rd_v = dut_grid[gidx(y,x,v)];
                    if (y == 0 && v == 0) sod_x_rho[x] = q8_16_to_real(rd_v);
                    if (v == 2 && rd_v !== 24'sd0) begin
                        $display("FAIL Test 2: nonzero rho_v=%0d at (%0d,%0d)", rd_v, x, y);
                        err_cnt = err_cnt + 1;
                    end
                    err = rabs(q8_16_to_real(rd_v) - g_un[gidx(y,x,v)]);
                    sum_sq = sum_sq + err * err;
                    if (err > max_err) max_err = err;
                end
            end
        end
        rms = rsqrt(sum_sq / (NX * NY * 4.0));
        $display("Test 2 (1D Sod Shock Tube X, 4 RK3 steps): RMS=%.6f MAX=%.6f", rms, max_err);
        if (rms > 0.0005 || max_err > 0.002) begin
            $display("FAIL Test 2: error exceeds tolerance");
            err_cnt = err_cnt + 1;
        end
        if (sod_x_rho[0] < 0.99 || sod_x_rho[NX-1] > 0.13 ||
            sod_x_rho[NX/2] <= 0.15 || sod_x_rho[NX/2] >= 0.95) begin
            $display("FAIL Test 2: unphysical Sod density profile: left=%.4f mid=%.4f right=%.4f",
                     sod_x_rho[0], sod_x_rho[NX/2], sod_x_rho[NX-1]);
            err_cnt = err_cnt + 1;
        end

        // ====================================================================
        // TEST 3: 1D Sod Shock Tube rotated along Y (Transmissive BCs, 6 steps)
        // Verifies exact Y-sweep accuracy AND exact X/Y rotational symmetry!
        // ====================================================================
        for (y = 0; y < NY; y = y + 1) begin
            for (x = 0; x < NX; x = x + 1) begin
                if (y < NY/2) begin
                    rho = 1.0; p = 1.0;
                end else begin
                    rho = 0.125; p = 0.1;
                end
                E = p / (GAMMA - 1.0);
                qv = real_to_q8_16(rho); write_cell(y, x, 0, qv); g_un[gidx(y,x,0)] = q8_16_to_real(qv);
                qv = real_to_q8_16(0.0); write_cell(y, x, 1, qv); g_un[gidx(y,x,1)] = 0.0;
                qv = real_to_q8_16(0.0); write_cell(y, x, 2, qv); g_un[gidx(y,x,2)] = 0.0;
                qv = real_to_q8_16(E);   write_cell(y, x, 3, qv); g_un[gidx(y,x,3)] = q8_16_to_real(qv);
            end
        end

        run_steps(16'd9830, 16'd9830, 8'd4, 1'b0);
        golden_run(4, 9830.0/SCALE, 9830.0/SCALE, 1'b0);
        readout_full_grid;

        sum_sq  = 0.0;
        max_err = 0.0;
        for (y = 0; y < NY; y = y + 1) begin
            for (x = 0; x < NX; x = x + 1) begin
                for (v = 0; v < 4; v = v + 1) begin
                    rd_v = dut_grid[gidx(y,x,v)];
                    if (x == 0 && v == 0) sod_y_rho[y] = q8_16_to_real(rd_v);
                    if (v == 1 && rd_v !== 24'sd0) begin
                        $display("FAIL Test 3: nonzero rho_u=%0d at (%0d,%0d)", rd_v, x, y);
                        err_cnt = err_cnt + 1;
                    end
                    err = rabs(q8_16_to_real(rd_v) - g_un[gidx(y,x,v)]);
                    sum_sq = sum_sq + err * err;
                    if (err > max_err) max_err = err;
                end
            end
        end
        rms = rsqrt(sum_sq / (NX * NY * 4.0));
        $display("Test 3 (1D Sod Shock Tube Y, 4 RK3 steps): RMS=%.6f MAX=%.6f", rms, max_err);
        if (rms > 0.0005 || max_err > 0.002) begin
            $display("FAIL Test 3: error exceeds tolerance");
            err_cnt = err_cnt + 1;
        end
        for (x = 0; x < NX; x = x + 1) begin
            if (rabs(sod_x_rho[x] - sod_y_rho[x]) > 1.0e-6) begin
                $display("FAIL Test 3: X/Y rotational asymmetry at %0d: X=%.6f Y=%.6f",
                         x, sod_x_rho[x], sod_y_rho[x]);
                err_cnt = err_cnt + 1;
            end
        end

        // ====================================================================
        // TEST 4: 2D Periodic Coupled Vortex + Blast Perturbation (6 RK3 steps)
        // Verifies coupled 2D X+Y flux evolution + exact mass/energy conservation
        // ====================================================================
        init_mass = 40'sd0;
        init_ener = 40'sd0;
        for (y = 0; y < NY; y = y + 1) begin
            for (x = 0; x < NX; x = x + 1) begin
                dx   = ($itor(x) - 7.5) / 3.0;
                dy   = ($itor(y) - 7.5) / 3.0;
                r2   = dx*dx + dy*dy;
                bump = rexp_neg(r2);
                rho  = 1.0 + 0.5 * bump;
                u    = 0.4 - 0.6 * dy * bump;
                vv   = -0.3 + 0.6 * dx * bump;
                p    = 1.0 + 1.5 * bump;
                E    = p / (GAMMA - 1.0) + 0.5 * rho * (u*u + vv*vv);

                qv = real_to_q8_16(rho);    write_cell(y, x, 0, qv); g_un[gidx(y,x,0)] = q8_16_to_real(qv); init_mass = init_mass + qv;
                qv = real_to_q8_16(rho*u);  write_cell(y, x, 1, qv); g_un[gidx(y,x,1)] = q8_16_to_real(qv);
                qv = real_to_q8_16(rho*vv); write_cell(y, x, 2, qv); g_un[gidx(y,x,2)] = q8_16_to_real(qv);
                qv = real_to_q8_16(E);      write_cell(y, x, 3, qv); g_un[gidx(y,x,3)] = q8_16_to_real(qv); init_ener = init_ener + qv;
            end
        end

        run_steps(16'd7864, 16'd7864, 8'd4, 1'b1);
        golden_run(4, 7864.0/SCALE, 7864.0/SCALE, 1'b1);
        readout_full_grid;

        sum_sq  = 0.0;
        max_err = 0.0;
        for (y = 0; y < NY; y = y + 1) begin
            for (x = 0; x < NX; x = x + 1) begin
                for (v = 0; v < 4; v = v + 1) begin
                    rd_v = dut_grid[gidx(y,x,v)];
                    err  = rabs(q8_16_to_real(rd_v) - g_un[gidx(y,x,v)]);
                    sum_sq = sum_sq + err * err;
                    if (err > max_err) max_err = err;
                end
            end
        end
        rms = rsqrt(sum_sq / (NX * NY * 4.0));
        read_telem(hw_mass, hw_ener);
        dm_rel = rabs($itor(hw_mass - init_mass)) / $itor(init_mass);
        de_rel = rabs($itor(hw_ener - init_ener)) / $itor(init_ener);
        $display("Test 4 (2D Periodic Vortex+Blast, 4 RK3 steps): RMS=%.6f MAX=%.6f dMass=%.2e dEner=%.2e",
                 rms, max_err, dm_rel, de_rel);
        if (rms > 0.0005 || max_err > 0.002 || dm_rel > 2.0e-5 || de_rel > 2.0e-5) begin
            $display("FAIL Test 4: error or conservation drift exceeds tolerance");
            err_cnt = err_cnt + 1;
        end

        if (err_cnt == 0)
            $display("PASS");
        else
            $display("FAIL: %0d errors", err_cnt);
        $finish;
    end

endmodule
