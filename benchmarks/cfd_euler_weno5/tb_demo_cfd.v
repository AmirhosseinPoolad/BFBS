// ============================================================================
// tb_demo_cfd.v
// Self-contained RTL demo testbench for cfd_euler_weno5:
//   2D Colliding Twin-Blast Wave (Compressible Euler Hydrodynamics, gamma=1.4)
//   - 5th-order WENO5-JS reconstruction + HLL Riemann solver + SSP-RK3
//   - Signed 24-bit Q8.16 fixed-point arithmetic (NX=16, NY=16, PAR_X=4)
//   - Periodic boundary conditions for exact mass & total energy conservation
//
// Two high-pressure blast cores centered at (4.5, 7.5) and (10.5, 7.5) expand
// radially into uniform ambient gas, carve twin low-density rarefaction
// cavities, collide head-on along x=7.5 to form a high-pressure compression
// wall (Mach stem), and launch symmetric transverse vertical jets.
//
// Outputs (written to current working directory):
//   - cfd_frames.csv : frame,step,x,y,rho,u,v,p
//   - cfd_stats.csv  : frame,step,mass,energy,max_p,max_mach
//
// Usage (from repo root):
//   iverilog -g2005 -o /tmp/demo_cfd.vvp \
//     benchmarks/cfd_euler_weno5/tb_demo_cfd.v \
//     benchmarks/cfd_euler_weno5/cfd_euler_weno5.v
//   mkdir -p demos/cfd_euler_weno5
//   (cd demos/cfd_euler_weno5 && vvp -n /tmp/demo_cfd.vvp)
// ============================================================================

`timescale 1ns/1ps

module tb_demo_cfd;

    localparam NX     = 16;
    localparam NY     = 16;
    localparam PAR_X  = 4;
    localparam DATA_W = 24;
    localparam FRAC_W = 16;
    localparam XW     = 4; // $clog2(NX)
    localparam YW     = 4; // $clog2(NY)
    localparam CELL_W = 4 * DATA_W;

    localparam real SCALE = 65536.0;
    localparam real GAMMA = 1.4;

    // Default RK3 steps (override with +N_STEPS=<k>)
    integer n_steps_run;
    // dt/dx = dt/dy = 10486 / 65536 = 0.1600 (CFL_1D ~ 0.39, rock-solid in 2D SSP-RK3)
    localparam [15:0] DT_DX_CFG = 16'd10486;
    localparam [15:0] DT_DY_CFG = 16'd10486;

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
            if (iv > 8388607)  iv = 8388607;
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

    function integer gidx;
        input integer y, x, v;
        begin
            gidx = (y * NX + x) * 4 + v;
        end
    endfunction

    // ------------------------------------------------------------------------
    // Unmodified DUT Instantiation (NX=16, NY=16, PAR_X=4)
    // ------------------------------------------------------------------------
    reg            rst_n, wr_en, rd_en, bc_per, start;
    reg  [YW-1:0]  addr_y;
    reg  [XW-1:0]  addr_x;
    reg  [1:0]     addr_var;
    reg  [23:0]    wr_data;
    wire           rd_valid, busy, done;
    wire [23:0]    rd_data;
    reg  [15:0]    dt_dx_cfg, dt_dy_cfg;
    reg  [7:0]     n_steps_cfg;
    wire [7:0]     steps_done;
    reg  [2:0]     telem_sel;
    wire [15:0]    telem_data;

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
    // Host Readout Buffer (100% pin-level I/O: rd_en/rd_data + telem_sel/data)
    // Steps 1 SSP-RK3 step at a time and reads every frame and conservation
    // telemetry word through the DUT's external host ports.
    // ------------------------------------------------------------------------
    reg signed [DATA_W-1:0] host_grid [0:NX*NY*4-1];
    integer fd_frames, fd_stats;
    integer err_cnt;
    real    mass_0, energy_0;
    real    max_dm_rel, max_de_rel;
    real    min_rho_all, min_p_all, peak_p_all, peak_mach_all;

    // Task to write a host-readback grid to CSVs and check conservation/positivity
    task log_snapshot;
        input integer fr;
        input integer st;
        input real    telem_m;
        input real    telem_e;
        integer y, x;
        real rho_v, rhou_v, rhov_v, e_v, u_v, v_v, p_v, c_v, spd, mach;
        real max_p, max_mach, dm_rel, de_rel;
        real sym_err_x, sym_err_y, r_a, r_bx, r_by;
        begin
            max_p    = 0.0;
            max_mach = 0.0;
            for (y = 0; y < NY; y = y + 1) begin
                for (x = 0; x < NX; x = x + 1) begin
                    rho_v  = q8_16_to_real(host_grid[gidx(y, x, 0)]);
                    rhou_v = q8_16_to_real(host_grid[gidx(y, x, 1)]);
                    rhov_v = q8_16_to_real(host_grid[gidx(y, x, 2)]);
                    e_v    = q8_16_to_real(host_grid[gidx(y, x, 3)]);

                    if (rho_v <= 0.05) begin
                        $display("FAIL frame %0d (%0d,%0d): non-positive rho=%.6f", fr, x, y, rho_v);
                        err_cnt = err_cnt + 1;
                    end
                    u_v = rhou_v / rho_v;
                    v_v = rhov_v / rho_v;
                    p_v = (GAMMA - 1.0) * (e_v - 0.5 * rho_v * (u_v*u_v + v_v*v_v));
                    if (p_v <= 0.05) begin
                        $display("FAIL frame %0d (%0d,%0d): non-positive p=%.6f", fr, x, y, p_v);
                        err_cnt = err_cnt + 1;
                    end
                    c_v  = rsqrt(GAMMA * p_v / rho_v);
                    spd  = rsqrt(u_v*u_v + v_v*v_v);
                    mach = (c_v > 1.0e-6) ? (spd / c_v) : 0.0;

                    if (p_v > max_p)         max_p = p_v;
                    if (mach > max_mach)     max_mach = mach;
                    if (rho_v < min_rho_all) min_rho_all = rho_v;
                    if (p_v < min_p_all)     min_p_all = p_v;
                    if (p_v > peak_p_all)    peak_p_all = p_v;
                    if (mach > peak_mach_all) peak_mach_all = mach;

                    $fwrite(fd_frames, "%0d,%0d,%0d,%0d,%.6f,%.6f,%.6f,%.6f\n",
                            fr, st, x, y, rho_v, u_v, v_v, p_v);
                end
            end

            // Check X & Y reflection symmetry
            sym_err_x = 0.0;
            sym_err_y = 0.0;
            for (y = 0; y < NY; y = y + 1) begin
                for (x = 0; x < NX; x = x + 1) begin
                    r_a  = q8_16_to_real(host_grid[gidx(y, x, 0)]);
                    r_bx = q8_16_to_real(host_grid[gidx(y, NX-1-x, 0)]);
                    r_by = q8_16_to_real(host_grid[gidx(NY-1-y, x, 0)]);
                    if (rabs(r_a - r_bx) > sym_err_x) sym_err_x = rabs(r_a - r_bx);
                    if (rabs(r_a - r_by) > sym_err_y) sym_err_y = rabs(r_a - r_by);
                end
            end
            if (sym_err_x > 1.0e-3 || sym_err_y > 1.0e-3) begin
                $display("FAIL frame %0d: symmetry broken (sym_x=%.6f sym_y=%.6f)",
                         fr, sym_err_x, sym_err_y);
                err_cnt = err_cnt + 1;
            end

            if (fr == 0) begin
                mass_0   = telem_m;
                energy_0 = telem_e;
            end
            dm_rel = rabs(telem_m - mass_0)   / mass_0;
            de_rel = rabs(telem_e - energy_0) / energy_0;
            if (dm_rel > max_dm_rel) max_dm_rel = dm_rel;
            if (de_rel > max_de_rel) max_de_rel = de_rel;
            if (dm_rel > 5.0e-4 || de_rel > 5.0e-4) begin
                $display("FAIL frame %0d: conservation drift dM=%.2e dE=%.2e", fr, dm_rel, de_rel);
                err_cnt = err_cnt + 1;
            end

            $fwrite(fd_stats, "%0d,%0d,%.6f,%.6f,%.6f,%.6f\n",
                    fr, st, telem_m, telem_e, max_p, max_mach);
            $display("frame %2d (step %2d): mass=%.5f (dM=%.2e) energy=%.5f (dE=%.2e) max_p=%.4f max_M=%.4f",
                     fr, st, telem_m, dm_rel, telem_e, de_rel, max_p, max_mach);
        end
    endtask

    // ------------------------------------------------------------------------
    // Host Write, Pipelined Readout, and Telemetry Tasks
    // ------------------------------------------------------------------------
    task write_cell;
        input integer y, x, v;
        input signed [DATA_W-1:0] val;
        begin
            @(negedge clk);
            wr_en    = 1'b1;
            rd_en    = 1'b0;
            addr_y   = y[YW-1:0];
            addr_x   = x[XW-1:0];
            addr_var = v[1:0];
            wr_data  = val;
            @(posedge clk);
        end
    endtask

    task readout_full_grid;
        integer idx, cap_idx, y_i, x_i, v_i;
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
                    addr_y   = y_i[YW-1:0];
                    addr_x   = x_i[XW-1:0];
                    addr_var = v_i[1:0];
                end else begin
                    rd_en    = 1'b0;
                end
                @(posedge clk);
                #1;
                if (rd_valid && cap_idx < NX * NY * 4) begin
                    host_grid[cap_idx] = rd_data;
                    cap_idx = cap_idx + 1;
                end
                @(negedge clk);
            end
            if (cap_idx != NX * NY * 4) begin
                $display("FAIL: host readout captured %0d words (expected %0d)", cap_idx, NX*NY*4);
                err_cnt = err_cnt + 1;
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

    // ------------------------------------------------------------------------
    // Main Demo Execution
    // ------------------------------------------------------------------------
    integer x, y, st, cyc, tot_cyc;
    real dx1, dy1, dx2, dy2, r1sq, r2sq, g1, g2, bump;
    real rho_init, p_init, e_init;
    reg signed [DATA_W-1:0] qr, qu, qv, qe;
    reg signed [39:0] hw_mass, hw_ener, ref_mass, ref_ener;

    initial begin
        if (!$value$plusargs("N_STEPS=%d", n_steps_run))
            n_steps_run = 20;

        err_cnt       = 0;
        tot_cyc       = 0;
        max_dm_rel    = 0.0;
        max_de_rel    = 0.0;
        min_rho_all   = 1.0e9;
        min_p_all     = 1.0e9;
        peak_p_all    = 0.0;
        peak_mach_all = 0.0;

        rst_n       = 1'b0;
        wr_en       = 1'b0;
        rd_en       = 1'b0;
        start       = 1'b0;
        addr_y      = {YW{1'b0}};
        addr_x      = {XW{1'b0}};
        addr_var    = 2'd0;
        wr_data     = 24'd0;
        dt_dx_cfg   = DT_DX_CFG;
        dt_dy_cfg   = DT_DY_CFG;
        n_steps_cfg = 8'd1; // 1 SSP-RK3 step per launch for pin-level per-frame readout
        bc_per      = 1'b1; // Periodic BCs -> exact mass & energy conservation
        telem_sel   = 3'd0;

        fd_frames = $fopen("cfd_frames.csv", "w");
        fd_stats  = $fopen("cfd_stats.csv",  "w");
        if (fd_frames == 0 || fd_stats == 0) begin
            $display("FAIL: could not open output CSV files");
            $finish;
        end
        $fwrite(fd_frames, "frame,step,x,y,rho,u,v,p\n");
        $fwrite(fd_stats,  "frame,step,mass,energy,max_p,max_mach\n");

        repeat (4) @(posedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);

        $display("=== cfd_euler_weno5 Demo: 2D Colliding Twin-Blast Wave ===");
        $display("Grid: %0dx%0d, PAR_X=%0d, dt/dx=%.4f, steps=%0d, BC=periodic",
                 NX, NY, PAR_X, $itor(DT_DX_CFG)/SCALE, n_steps_run);

        // Initialize twin high-pressure blast cores at (4.5, 7.5) & (10.5, 7.5)
        // Exact X-mirror (4.5 + 10.5 = 15) and Y-mirror (7.5 + 7.5 = 15) symmetry.
        // Ambient: rho=1.0, p=0.25; Peak core: rho~1.6, p~8.75 (35:1 pressure jump -> supersonic Mach > 1)
        for (y = 0; y < NY; y = y + 1) begin
            for (x = 0; x < NX; x = x + 1) begin
                dx1  = $itor(x) - 4.5;
                dy1  = $itor(y) - 7.5;
                dx2  = $itor(x) - 10.5;
                dy2  = $itor(y) - 7.5;
                r1sq = (dx1*dx1 + dy1*dy1) / (2.0 * 1.10 * 1.10);
                r2sq = (dx2*dx2 + dy2*dy2) / (2.0 * 1.10 * 1.10);
                g1   = (r1sq < 5.0) ? rexp_neg(r1sq) : 0.0;
                g2   = (r2sq < 5.0) ? rexp_neg(r2sq) : 0.0;
                bump = g1 + g2;

                rho_init = 1.0 + 0.6 * bump;
                p_init   = 0.25 + 8.5 * bump;
                e_init   = p_init / (GAMMA - 1.0);

                qr = real_to_q8_16(rho_init);
                qu = 24'sd0;
                qv = 24'sd0;
                qe = real_to_q8_16(e_init);

                write_cell(y, x, 0, qr);
                write_cell(y, x, 1, qu);
                write_cell(y, x, 2, qv);
                write_cell(y, x, 3, qe);
            end
        end
        @(negedge clk);
        wr_en = 1'b0;

        // Frame 0 (step 0): read back initial grid via host readout port
        readout_full_grid;
        ref_mass = 40'sd0;
        ref_ener = 40'sd0;
        for (y = 0; y < NY; y = y + 1) begin
            for (x = 0; x < NX; x = x + 1) begin
                ref_mass = ref_mass + host_grid[gidx(y, x, 0)];
                ref_ener = ref_ener + host_grid[gidx(y, x, 3)];
            end
        end
        log_snapshot(0, 0, $itor(ref_mass) / SCALE, $itor(ref_ener) / SCALE);

        // Execute n_steps_run SSP-RK3 steps (1 step per launch), reading out every
        // frame & 40-bit hardware conservation telemetry via the external host ports
        for (st = 1; st <= n_steps_run; st = st + 1) begin
            @(negedge clk);
            n_steps_cfg = 8'd1;
            start       = 1'b1;
            @(posedge clk);
            @(negedge clk);
            start       = 1'b0;

            cyc = 0;
            while (!done) begin
                @(posedge clk);
                cyc = cyc + 1;
                if (cyc > 100000) begin
                    $display("FAIL step %0d: timeout waiting for DUT done", st);
                    $finish;
                end
            end
            tot_cyc = tot_cyc + cyc;
            @(posedge clk);

            if (steps_done !== 8'd1) begin
                $display("FAIL step %0d: steps_done=%0d expected 1", st, steps_done);
                err_cnt = err_cnt + 1;
            end

            // Read back full grid & hardware telemetry via external ports
            readout_full_grid;
            read_telem(hw_mass, hw_ener);

            ref_mass = 40'sd0;
            ref_ener = 40'sd0;
            for (y = 0; y < NY; y = y + 1) begin
                for (x = 0; x < NX; x = x + 1) begin
                    ref_mass = ref_mass + host_grid[gidx(y, x, 0)];
                    ref_ener = ref_ener + host_grid[gidx(y, x, 3)];
                end
            end
            if (hw_mass !== ref_mass || hw_ener !== ref_ener) begin
                $display("FAIL step %0d: telemetry mismatch hw=(%0d,%0d) ref=(%0d,%0d)",
                         st, hw_mass, hw_ener, ref_mass, ref_ener);
                err_cnt = err_cnt + 1;
            end

            log_snapshot(st, st, $itor(hw_mass) / SCALE, $itor(hw_ener) / SCALE);
        end

        $fclose(fd_frames);
        $fclose(fd_stats);

        $display("Summary: %0d RK3 steps in %0d compute cycles | frames=%0d | min_rho=%.4f min_p=%.4f peak_p=%.4f peak_M=%.4f",
                 n_steps_run, tot_cyc, n_steps_run + 1, min_rho_all, min_p_all, peak_p_all, peak_mach_all);
        $display("Conservation: max_dMass=%.2e max_dEnergy=%.2e | telem=EXACT every step (100%% host-port I/O)",
                 max_dm_rel, max_de_rel);
        if (err_cnt == 0)
            $display("PASS");
        else
            $display("FAIL (%0d errors)", err_cnt);
        $finish;
    end

endmodule
