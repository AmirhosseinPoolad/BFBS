// =============================================================================
// tb_demo_galaxy.v
// Visualizable astrophysics N-body demo for nbody_grav (GRAPE-style direct-
// summation gravity accelerator, NI=16 force pipelines, N=64 bodies).
//
// Simulates an Antennae-style 3D tidal collision & merger of two rotating disk
// galaxies (Galaxy A in cyan/blue, Galaxy B in gold/orange: each has 1 massive
// galactic core + 31 orbiting disk stars = 64 gravitating bodies total).
//
// On every host symplectic Leapfrog (kick-drift-kick) timestep — matching the
// real GRAPE host/accelerator split since nbody_grav is a force-only engine —
// ALL pairwise 3D gravitational accelerations (64 x 64 = 4,096 interactions/step)
// are computed directly by the nbody_grav RTL hardware across 4 batches of 16
// pipelines, verified against double-precision direct sum on step 0, and
// logged to:
//   - nbody_traj.csv   : full 3D positions & galaxy IDs for every snapshot
//   - nbody_energy.csv : kinetic, potential, total energy & drift log
//
// Usage (from repo root):
//   iverilog -g2005 -I benchmarks/nbody_grav -o /tmp/demo_nbody.vvp \
//     benchmarks/nbody_grav/tb_demo_galaxy.v \
//     benchmarks/nbody_grav/nbody_grav.v
//   mkdir -p demos/nbody_grav
//   (cd demos/nbody_grav && vvp -n /tmp/demo_nbody.vvp)
// =============================================================================
`timescale 1ns/1ps

module tb_demo_galaxy;
    localparam NI      = 16;
    localparam IW      = 4;
    localparam JAW     = 7;
    localparam N_BODY  = 64;
    localparam N_STEPS = 220;
    localparam SNAP_EVERY = 4; // 56 snapshots (step 0, 4, ..., 220) for smooth GIF
    localparam real PI = 3.14159265358979323846;

    // Position fixed-point scale: 1.0 physical unit = 2^21 integer units
    localparam real POS_SCALE = 2097152.0;        // 2^21
    localparam real MASS_SCALE = 4398046511104.0; // 2^42 (= POS_SCALE^2)
    localparam real EPS_PHYS  = 0.26;
    localparam real DT        = 0.028;

    reg clk = 0;
    reg rst = 1;
    always #5 clk = ~clk;

    reg            j_we = 0, i_we = 0, cfg_we = 0, start = 0;
    reg  [JAW-1:0] j_addr = 0;
    reg  [1:0]     j_word = 0, i_axis = 0, cfg_sel = 0, rd_axis = 0;
    reg  [31:0]    j_data = 0, i_data = 0, cfg_data = 0;
    reg  [IW-1:0]  i_idx = 0, rd_idx = 0;
    wire           busy;
    wire [63:0]    rd_data;

    nbody_grav #(
        .NI  (NI),
        .IW  (IW),
        .JAW (JAW)
    ) dut (
        .clk     (clk),
        .rst     (rst),
        .j_we    (j_we),
        .j_addr  (j_addr),
        .j_word  (j_word),
        .j_data  (j_data),
        .i_we    (i_we),
        .i_idx   (i_idx),
        .i_axis  (i_axis),
        .i_data  (i_data),
        .cfg_we  (cfg_we),
        .cfg_sel (cfg_sel),
        .cfg_data(cfg_data),
        .start   (start),
        .busy    (busy),
        .rd_idx  (rd_idx),
        .rd_axis (rd_axis),
        .rd_data (rd_data)
    );

    // Particle state (double-precision positions/velocities + galaxy membership)
    real    px [0:N_BODY-1], py [0:N_BODY-1], pz [0:N_BODY-1];
    real    vx [0:N_BODY-1], vy [0:N_BODY-1], vz [0:N_BODY-1];
    real    ax [0:N_BODY-1], ay [0:N_BODY-1], az [0:N_BODY-1];
    real    mass [0:N_BODY-1];
    integer gal_id [0:N_BODY-1]; // 0 = Galaxy A (cyan/blue), 1 = Galaxy B (gold/orange)
    integer is_core [0:N_BODY-1];

    // Hardware float encoding helper: value = mant * 2^exp, mant in [2^23, 2^24)
    function [31:0] real_to_nbfloat;
        input real val;
        real v;
        integer e, m;
        begin
            if (val <= 0.0) begin
                real_to_nbfloat = 32'd0;
            end else begin
                v = val;
                e = 0;
                while (v >= 16777216.0) begin v = v * 0.5; e = e + 1; end
                while (v <   8388608.0) begin v = v * 2.0; e = e - 1; end
                m = $rtoi(v + 0.5);
                if (m >= 16777216) begin m = m >> 1; e = e + 1; end
                real_to_nbfloat = {e[7:0], m[23:0]};
            end
        end
    endfunction

    function real pow2_real;
        input integer e;
        real r;
        integer k;
        begin
            r = 1.0;
            if (e >= 0) for (k = 0; k <  e; k = k + 1) r = r * 2.0;
            else        for (k = 0; k < -e; k = k + 1) r = r * 0.5;
            pow2_real = r;
        end
    endfunction

    function signed [31:0] pos_to_int;
        input real p;
        real sc;
        integer iv;
        begin
            sc = p * POS_SCALE;
            if (sc >  1000000000.0) sc =  1000000000.0;
            if (sc < -1000000000.0) sc = -1000000000.0;
            if (sc >= 0.0) iv = $rtoi(sc + 0.5);
            else           iv = -$rtoi((-sc) + 0.5);
            pos_to_int = iv;
        end
    endfunction

    task hw_write;
        input integer kind, addr, word;
        input [31:0] data;
        begin
            @(negedge clk);
            if (kind == 0) begin j_we = 1; j_addr = addr[JAW-1:0]; j_word = word[1:0]; j_data = data; end
            else if (kind == 1) begin i_we = 1; i_idx = addr[IW-1:0]; i_axis = word[1:0]; i_data = data; end
            else begin cfg_we = 1; cfg_sel = word[1:0]; cfg_data = data; end
            @(posedge clk);
            @(negedge clk);
            j_we = 0; i_we = 0; cfg_we = 0;
        end
    endtask

    // Evaluate exact 3D gravitational accelerations for ALL 64 bodies using nbody_grav RTL
    integer ash_cfg;
    real    ash_scale;
    integer total_hw_cycles;

    task compute_hw_forces;
        integer j, b, ii, idx, cyc;
        begin
            // 1. Load all N_BODY j-particles into on-chip j-memory
            for (j = 0; j < N_BODY; j = j + 1) begin
                hw_write(0, j, 0, pos_to_int(px[j]));
                hw_write(0, j, 1, pos_to_int(py[j]));
                hw_write(0, j, 2, pos_to_int(pz[j]));
                hw_write(0, j, 3, real_to_nbfloat(mass[j] * MASS_SCALE));
            end

            // 2. Process all 64 i-particles in 4 batches of NI=16 parallel force pipelines
            for (b = 0; b < (N_BODY / NI); b = b + 1) begin
                for (ii = 0; ii < NI; ii = ii + 1) begin
                    idx = b * NI + ii;
                    hw_write(1, ii, 0, pos_to_int(px[idx]));
                    hw_write(1, ii, 1, pos_to_int(py[idx]));
                    hw_write(1, ii, 2, pos_to_int(pz[idx]));
                end

                @(negedge clk); start = 1'b1; @(posedge clk);
                @(negedge clk); start = 1'b0;
                cyc = 0;
                @(negedge clk);
                while (busy) begin
                    @(negedge clk);
                    cyc = cyc + 1;
                end
                total_hw_cycles = total_hw_cycles + cyc;

                for (ii = 0; ii < NI; ii = ii + 1) begin
                    idx = b * NI + ii;
                    rd_idx = ii[IW-1:0];
                    rd_axis = 2'd0; @(negedge clk); @(negedge clk); ax[idx] = $signed(rd_data) * ash_scale;
                    rd_axis = 2'd1; @(negedge clk); @(negedge clk); ay[idx] = $signed(rd_data) * ash_scale;
                    rd_axis = 2'd2; @(negedge clk); @(negedge clk); az[idx] = $signed(rd_data) * ash_scale;
                end
            end
        end
    endtask

    // Deterministic pseudo-random uniform in [0, 1)
    integer rng_state;
    function real rand_u01;
        input integer dummy;
        integer r;
        begin
            rng_state = rng_state * 1103515245 + 12345;
            r = (rng_state >> 8) & 32'h00FFFFFF;
            rand_u01 = $itor(r) / 16777216.0;
        end
    endfunction

    // Initialize two rotating tilted disk galaxies on a grazing prograde merger trajectory
    task init_colliding_galaxies;
        integer g, k, idx;
        real cx, cy, cz, cvx, cvy, cvz, m_core, m_star;
        real rad, ang, v_circ, lx, ly, lz, lvx, lvy, lvz;
        real tilt, ct, st, spin_dir;
        begin
            rng_state = 32'h20261230;
            m_core = 3.20;
            m_star = 0.036;

            for (g = 0; g < 2; g = g + 1) begin
                if (g == 0) begin
                    // Galaxy A (cyan/blue): starts upper-left, moving right-downward
                    cx = -1.65; cy =  0.75; cz =  0.18;
                    cvx =  0.58; cvy = -0.34; cvz = -0.05;
                    tilt =  0.38; // ~22 deg disk inclination
                    spin_dir = 1.0;
                end else begin
                    // Galaxy B (gold/orange): starts lower-right, moving left-upward
                    cx =  1.65; cy = -0.75; cz = -0.18;
                    cvx = -0.58; cvy =  0.34; cvz =  0.05;
                    tilt = -0.45; // ~-26 deg disk inclination
                    spin_dir = 1.0; // prograde encounter -> dramatic tidal tails!
                end
                ct = $cos(tilt); st = $sin(tilt);

                // Galactic core (index 0 or 32)
                idx = g * 32;
                px[idx] = cx;  py[idx] = cy;  pz[idx] = cz;
                vx[idx] = cvx; vy[idx] = cvy; vz[idx] = cvz;
                mass[idx]    = m_core;
                gal_id[idx]  = g;
                is_core[idx] = 1;

                // 31 orbiting disk stars arranged in concentric golden-angle spiral rings
                for (k = 1; k < 32; k = k + 1) begin
                    idx = g * 32 + k;
                    rad = 0.34 + 1.02 * $sqrt(($itor(k) - 0.5) / 31.0);
                    ang = 2.0 * PI * ($itor(k) * 0.61803398875) + 0.15 * (rand_u01(0) - 0.5);
                    // Circular orbital speed around enclosed softened core + disk mass
                    v_circ = $sqrt((m_core + m_star * ($itor(k) * 0.55)) * (rad * rad) /
                                   $pow(rad * rad + EPS_PHYS * EPS_PHYS, 1.5));

                    lx  =  rad * $cos(ang);
                    ly  =  rad * $sin(ang);
                    lz  =  0.04 * (rand_u01(0) - 0.5);
                    lvx = -spin_dir * v_circ * $sin(ang);
                    lvy =  spin_dir * v_circ * $cos(ang);
                    lvz =  0.03 * (rand_u01(0) - 0.5);

                    // Rotate disk around X-axis by tilt
                    px[idx] = cx + lx;
                    py[idx] = cy + (ly * ct - lz * st);
                    pz[idx] = cz + (ly * st + lz * ct);
                    vx[idx] = cvx + lvx;
                    vy[idx] = cvy + (lvy * ct - lvz * st);
                    vz[idx] = cvz + (lvy * st + lvz * ct);
                    mass[idx]    = m_star;
                    gal_id[idx]  = g;
                    is_core[idx] = 0;
                end
            end
        end
    endtask

    // Compute total kinetic & gravitational potential energy for physics verification
    task compute_energy;
        output real ke, pe;
        integer i, j;
        real dx, dy, dz, r;
        begin
            ke = 0.0; pe = 0.0;
            for (i = 0; i < N_BODY; i = i + 1)
                ke = ke + 0.5 * mass[i] * (vx[i]*vx[i] + vy[i]*vy[i] + vz[i]*vz[i]);
            for (i = 0; i < N_BODY; i = i + 1) begin
                for (j = i + 1; j < N_BODY; j = j + 1) begin
                    dx = px[j] - px[i]; dy = py[j] - py[i]; dz = pz[j] - pz[i];
                    r  = $sqrt(dx*dx + dy*dy + dz*dz + EPS_PHYS*EPS_PHYS);
                    pe = pe - (mass[i] * mass[j]) / r;
                end
            end
        end
    endtask

    // Verify step-0 hardware accelerations against independent double-precision direct sum
    task verify_step0_accuracy;
        integer i, j;
        real dx, dy, dz, r2, f, gx, gy, gz, err, mag, worst_rel;
        begin
            worst_rel = 0.0;
            for (i = 0; i < N_BODY; i = i + 1) begin
                gx = 0.0; gy = 0.0; gz = 0.0;
                for (j = 0; j < N_BODY; j = j + 1) begin
                    dx = px[j] - px[i]; dy = py[j] - py[i]; dz = pz[j] - pz[i];
                    r2 = dx*dx + dy*dy + dz*dz + EPS_PHYS*EPS_PHYS;
                    f  = mass[j] / (r2 * $sqrt(r2));
                    gx = gx + f * dx; gy = gy + f * dy; gz = gz + f * dz;
                end
                mag = $sqrt(gx*gx + gy*gy + gz*gz) + 1e-9;
                err = $sqrt((ax[i]-gx)*(ax[i]-gx) + (ay[i]-gy)*(ay[i]-gy) + (az[i]-gz)*(az[i]-gz)) / mag;
                if (err > worst_rel) worst_rel = err;
            end
            $display("Step-0 RTL vs double-precision direct sum: worst rel force err = %e", worst_rel);
        end
    endtask

    integer step, i, fd_traj, fd_eng;
    real    ke, pe, etot, e0, max_edrift, edrift;

    initial begin
        total_hw_cycles = 0;
        ash_cfg   = -36; // LSB = 2^-36 physical accel (~1.45e-11), headroom up to 2^27
        ash_scale = pow2_real(ash_cfg);

        repeat (4) @(negedge clk);
        rst = 1'b0;
        repeat (2) @(negedge clk);

        // Configure nbody_grav: eps^2 (in integer^2 units), ash, nj=64
        hw_write(2, 0, 0, real_to_nbfloat(EPS_PHYS * EPS_PHYS * MASS_SCALE));
        hw_write(2, 0, 1, ash_cfg[9:0]);
        hw_write(2, 0, 2, N_BODY);

        init_colliding_galaxies();

        fd_traj = $fopen("nbody_traj.csv", "w");
        fd_eng  = $fopen("nbody_energy.csv", "w");
        $fwrite(fd_traj, "step,time,id,gal,core,x,y,z,vx,vy,vz\n");
        $fwrite(fd_eng,  "step,time,ke,pe,etot,rel_drift\n");

        // Initial force evaluation in hardware + accuracy check
        compute_hw_forces();
        verify_step0_accuracy();

        compute_energy(ke, pe);
        e0 = ke + pe;
        max_edrift = 0.0;
        $fwrite(fd_eng, "0,0.0000,%0.6f,%0.6f,%0.6f,0.000000\n", ke, pe, e0);
        for (i = 0; i < N_BODY; i = i + 1)
            $fwrite(fd_traj, "0,0.0000,%0d,%0d,%0d,%0.5f,%0.5f,%0.5f,%0.5f,%0.5f,%0.5f\n",
                    i, gal_id[i], is_core[i], px[i], py[i], pz[i], vx[i], vy[i], vz[i]);

        // Symplectic Leapfrog (Kick-Drift-Kick) driven 100% by nbody_grav RTL forces
        for (step = 1; step <= N_STEPS; step = step + 1) begin
            // Half-step velocity kick + full-step position drift
            for (i = 0; i < N_BODY; i = i + 1) begin
                vx[i] = vx[i] + 0.5 * DT * ax[i];
                vy[i] = vy[i] + 0.5 * DT * ay[i];
                vz[i] = vz[i] + 0.5 * DT * az[i];
                px[i] = px[i] + DT * vx[i];
                py[i] = py[i] + DT * vy[i];
                pz[i] = pz[i] + DT * vz[i];
            end

            // Recompute exact 3D forces in nbody_grav hardware
            compute_hw_forces();

            // Second half-step velocity kick
            for (i = 0; i < N_BODY; i = i + 1) begin
                vx[i] = vx[i] + 0.5 * DT * ax[i];
                vy[i] = vy[i] + 0.5 * DT * ay[i];
                vz[i] = vz[i] + 0.5 * DT * az[i];
            end

            if ((step % SNAP_EVERY) == 0) begin
                compute_energy(ke, pe);
                etot   = ke + pe;
                edrift = $abs(etot - e0) / ($abs(e0) + 1e-9);
                if (edrift > max_edrift) max_edrift = edrift;
                $fwrite(fd_eng, "%0d,%0.4f,%0.6f,%0.6f,%0.6f,%0.6f\n",
                        step, step * DT, ke, pe, etot, edrift);
                for (i = 0; i < N_BODY; i = i + 1)
                    $fwrite(fd_traj, "%0d,%0.4f,%0d,%0d,%0d,%0.5f,%0.5f,%0.5f,%0.5f,%0.5f,%0.5f\n",
                            step, step * DT, i, gal_id[i], is_core[i],
                            px[i], py[i], pz[i], vx[i], vy[i], vz[i]);
            end
        end

        $fclose(fd_traj);
        $fclose(fd_eng);

        $display("nbody_grav: %0d bodies x %0d steps (%0d pairwise force ops), total_hw_cycles=%0d, max |dE/E0|=%0.5f",
                 N_BODY, N_STEPS, N_BODY * N_BODY * (N_STEPS + 1), total_hw_cycles, max_edrift);
        $display("PASS: Wrote nbody_traj.csv and nbody_energy.csv");
        $finish;
    end
endmodule
