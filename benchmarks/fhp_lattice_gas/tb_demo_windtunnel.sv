// ============================================================================
// tb_demo_windtunnel.sv
// Self-contained RTL demo testbench for fhp_lattice_gas:
//   2D Hexagonal Lattice-Gas Wind Tunnel & Bow-Wave Cylinder Scattering
//   - FHP-I cellular automaton (Frisch-Hasslacher-Pomeau 2D hydrodynamics)
//   - ROWS=18 x COLS=28 hexagonal channel (504 sites, 3,024 particle slots)
//   - Solid no-slip bounce-back top/bottom walls (r=0, r=ROWS-1) + circular
//     cylinder obstacle in left-center (cx=10.5, cy=8.5*sqrt(3)/2, R=2.6)
//   - High-density rightward fluid pulse slamming into the cylinder over
//     low-density background wind -> curved reflected bow shock wave,
//     accelerated top/bottom channel jets, low-density wake cavity, and
//     downstream eddy recirculation.
//   - 100% pin-level port I/O: loads via sh_en/sh_in and reads back via sh_out.
//
// Outputs (written to current working directory):
//   - fhp_frames.csv (sequential) or fhp_frame_XX.csv (with +FRAME=k)
//     columns: frame,step,r,c,obs,p_mask  (p_mask in 0..63)
//
// Usage (from repo root):
//   iverilog -g2012 -o /tmp/demo_fhp.vvp \
//     benchmarks/fhp_lattice_gas/tb_demo_windtunnel.sv \
//     benchmarks/fhp_lattice_gas/fhp_lattice_gas.sv
//   mkdir -p demos/fhp_lattice_gas
//   (cd demos/fhp_lattice_gas && seq 0 15 | xargs -P 8 -I{} vvp -n /tmp/demo_fhp.vvp +FRAME={} +N_FRAMES=16)
// ============================================================================

`timescale 1ns/1ps

module tb_demo_windtunnel;
    localparam int ROWS = 18; // even (hexagonal offset rows)
    localparam int COLS = 28;
    localparam int N    = ROWS * COLS;

    int n_frames;
    int step_inc;
    int single_frame;
    bit single_mode;

    logic        clk   = 1'b0;
    logic        rst   = 1'b1;
    logic        sh_en = 1'b0;
    logic        loop  = 1'b0;
    logic [6:0]  sh_in = 7'd0;
    logic [6:0]  sh_out;
    logic        run   = 1'b0;
    logic [15:0] steps = 16'd0;
    logic        busy;

    always #5 clk = ~clk;

    fhp_lattice_gas #(
        .ROWS (ROWS),
        .COLS (COLS)
    ) dut (
        .clk    (clk),
        .rst    (rst),
        .sh_en  (sh_en),
        .sh_in  (loop ? sh_out : sh_in),
        .sh_out (sh_out),
        .run    (run),
        .steps  (steps),
        .busy   (busy)
    );

    // Deterministic 32-bit LCG PRNG for reproducible fluid initialization
    logic [31:0] rng_state = 32'h1357_9BDF;
    function automatic int rand_pct();
        rng_state = rng_state * 32'd1664525 + 32'd1013904223;
        rand_pct  = (rng_state[31:16] * 100) >> 16;
    endfunction

    function automatic int popcount6(input logic [5:0] m);
        popcount6 = m[0] + m[1] + m[2] + m[3] + m[4] + m[5];
    endfunction

    // Flat packed mirrors of DUT state (index idx = r*COLS + c)
    logic [N*6-1:0] p_init, p_snap;
    logic [N-1:0]   obs_init, obs_snap;

    int fd_frames;
    int init_particles, init_obs_cnt;
    int err_cnt;

    // Load initial lattice strictly through the RTL shift-chain input port (sh_en/sh_in)
    task automatic load_lattice();
        int k, sidx;
        begin
            loop = 1'b0;
            for (k = 0; k < N; k++) begin
                sidx = N - 1 - k;
                @(negedge clk);
                sh_en = 1'b1;
                sh_in = {obs_init[sidx], p_init[sidx*6 +: 6]};
            end
            @(negedge clk);
            sh_en = 1'b0;
            sh_in = 7'd0;
        end
    endtask

    // Read full lattice through sh_out (use_loop=1 preserves state; use_loop=0 unloads)
    task automatic read_lattice(input bit use_loop);
        int k, sidx;
        begin
            loop = use_loop;
            for (k = 0; k < N; k++) begin
                sidx = N - 1 - k;
                @(negedge clk);
                obs_snap[sidx]      = sh_out[6];
                p_snap[sidx*6 +: 6] = sh_out[5:0];
                sh_en = 1'b1;
                if (!use_loop) sh_in = 7'd0;
            end
            @(negedge clk);
            sh_en = 1'b0;
            loop  = 1'b0;
        end
    endtask

    task automatic write_snapshot(input int fr, input int st, input bit use_loop);
        int r, c, idx, tot_p, obs_cnt, bow_p, wake_p;
        logic [5:0] pm;
        logic       ob;
        real px_sum, py_sum, vx_site, vy_site;
        begin
            read_lattice(use_loop);

            tot_p   = 0;
            obs_cnt = 0;
            bow_p   = 0;
            wake_p  = 0;
            px_sum  = 0.0;
            py_sum  = 0.0;

            for (r = 0; r < ROWS; r++) begin
                for (c = 0; c < COLS; c++) begin
                    idx = r * COLS + c;
                    ob  = obs_snap[idx];
                    pm  = p_snap[idx*6 +: 6];

                    if (ob !== obs_init[idx]) begin
                        $display("FAIL frame %0d (%0d,%0d): obstacle mutated!", fr, r, c);
                        err_cnt++;
                    end
                    if (ob) obs_cnt++;
                    tot_p += popcount6(pm);

                    // Track upstream bow region (c=5..7) and downstream wake (c=13..19, r=6..11)
                    if (!ob && r >= 6 && r <= 11 && c >= 5 && c <= 7)
                        bow_p += popcount6(pm);
                    if (!ob && r >= 6 && r <= 11 && c >= 13 && c <= 19)
                        wake_p += popcount6(pm);

                    // Hex unit vectors: 0=E(1,0), 1=NE(.5,.866), 2=NW(-.5,.866),
                    //                   3=W(-1,0), 4=SW(-.5,-.866), 5=SE(.5,-.866)
                    vx_site = (pm[0] ? 1.0 : 0.0) + (pm[1] ? 0.5 : 0.0) - (pm[2] ? 0.5 : 0.0)
                            - (pm[3] ? 1.0 : 0.0) - (pm[4] ? 0.5 : 0.0) + (pm[5] ? 0.5 : 0.0);
                    vy_site = (pm[1] ? 0.8660254 : 0.0) + (pm[2] ? 0.8660254 : 0.0)
                            - (pm[4] ? 0.8660254 : 0.0) - (pm[5] ? 0.8660254 : 0.0);
                    px_sum += vx_site;
                    py_sum += vy_site;

                    $fwrite(fd_frames, "%0d,%0d,%0d,%0d,%0d,%0d\n",
                            fr, st, r, c, ob ? 1 : 0, int'(pm));
                end
            end

            if (tot_p != init_particles) begin
                $display("FAIL frame %0d: particle conservation violated! got=%0d exp=%0d",
                         fr, tot_p, init_particles);
                err_cnt++;
            end

            $display("frame %2d (step %3d): particles=%4d (dP=%0d) | net_px=%7.1f | bow_p=%3d wake_p=%3d",
                     fr, st, tot_p, tot_p - init_particles, px_sum, bow_p, wake_p);
        end
    endtask

    int r, c, idx, fr, cur_step, target_steps;
    real hx, hy, dx, dy, dist2;
    logic [5:0] pm_init;
    logic       ob_init;
    string      fname;

    initial begin
        if (!$value$plusargs("N_FRAMES=%d", n_frames))
            n_frames = 16;   // 16 frames (0..15)
        if (!$value$plusargs("STEP_INC=%d", step_inc))
            step_inc = 3;    // 45 total FHP-I lattice steps
        single_mode = $value$plusargs("FRAME=%d", single_frame);

        err_cnt        = 0;
        init_particles = 0;
        init_obs_cnt   = 0;

        if (single_mode) fname = $sformatf("fhp_frame_%02d.csv", single_frame);
        else             fname = "fhp_frames.csv";
        fd_frames = $fopen(fname, "w");
        if (fd_frames == 0) begin
            $display("FAIL: could not open %0s", fname);
            $finish;
        end
        $fwrite(fd_frames, "frame,step,r,c,obs,p_mask\n");

        // Reset DUT so rule-30 chirality RNG rings initialize cleanly in RTL
        repeat (3) @(negedge clk);
        rst = 1'b0;

        if (!single_mode || single_frame == 0) begin
            $display("=== fhp_lattice_gas Demo: 2D Hexagonal Wind Tunnel Cylinder Scattering ===");
            $display("Lattice: %0dx%0d (%0d sites), frames=%0d, step_inc=%0d (total=%0d steps)",
                     ROWS, COLS, N, n_frames, step_inc, (n_frames - 1) * step_inc);
        end

        // Build channel geometry + rightward fluid jet pulse
        p_init   = '0;
        obs_init = '0;
        for (r = 0; r < ROWS; r++) begin
            for (c = 0; c < COLS; c++) begin
                idx = r * COLS + c;
                hx  = real'(c) + ((r % 2) ? 0.5 : 0.0);
                hy  = real'(r) * 0.8660254;
                dx  = hx - 10.5;
                dy  = hy - (8.5 * 0.8660254);
                dist2 = dx * dx + dy * dy;

                // Top/bottom no-slip wind-tunnel walls + circular cylinder (R=2.6)
                if (r == 0 || r == ROWS - 1 || dist2 <= (2.6 * 2.6)) begin
                    ob_init = 1'b1;
                    pm_init = 6'b000000;
                    init_obs_cnt++;
                end else begin
                    ob_init = 1'b0;
                    if (c >= 1 && c <= 7) begin
                        // Dense high-momentum rightward shock slug upstream of cylinder
                        pm_init[0] = (rand_pct() < 96); // E
                        pm_init[1] = (rand_pct() < 90); // NE
                        pm_init[5] = (rand_pct() < 90); // SE
                        pm_init[2] = (rand_pct() < 10); // NW
                        pm_init[4] = (rand_pct() < 10); // SW
                        pm_init[3] = (rand_pct() <  4); // W
                    end else begin
                        // Low-density ambient rightward breeze
                        pm_init[0] = (rand_pct() < 24); // E
                        pm_init[1] = (rand_pct() < 16); // NE
                        pm_init[5] = (rand_pct() < 16); // SE
                        pm_init[2] = (rand_pct() <  4); // NW
                        pm_init[4] = (rand_pct() <  4); // SW
                        pm_init[3] = (rand_pct() <  3); // W
                    end
                    init_particles += popcount6(pm_init);
                end
                obs_init[idx]      = ob_init;
                p_init[idx*6 +: 6] = pm_init;
            end
        end

        // Load initial lattice state strictly through the RTL shift-chain port (sh_en/sh_in)
        load_lattice();

        if (single_mode) begin
            target_steps = single_frame * step_inc;
            if (target_steps > 0) begin
                @(negedge clk);
                run   = 1'b1;
                steps = target_steps[15:0];
                @(negedge clk);
                run   = 1'b0;
                while (busy) @(negedge clk);
            end
            write_snapshot(single_frame, target_steps, 1'b0);
            if (single_frame == 0 && (p_snap !== p_init || obs_snap !== obs_init)) begin
                $display("FAIL frame 0: shift-chain load/readback mismatch!");
                err_cnt++;
            end
        end else begin
            // Frame 0 (step 0): read back via loopback shift chain and verify bit-exact load
            cur_step = 0;
            write_snapshot(0, cur_step, 1'b1);
            if (p_snap !== p_init || obs_snap !== obs_init) begin
                $display("FAIL frame 0: shift-chain load/readback mismatch!");
                err_cnt++;
            end

            // Step the unmodified FHP-I hardware automaton via run/steps/busy
            for (fr = 1; fr < n_frames; fr++) begin
                @(negedge clk);
                run   = 1'b1;
                steps = step_inc[15:0];
                @(negedge clk);
                run   = 1'b0;
                while (busy) @(negedge clk);
                cur_step += step_inc;
                write_snapshot(fr, cur_step, (fr + 1 < n_frames));
            end
        end

        $fclose(fd_frames);

        if (!single_mode) begin
            $display("Summary: %0d steps | frames=%0d | obs_sites=%0d | particles=%0d (exact conservation, 100%% shift-port I/O)",
                     cur_step, n_frames, init_obs_cnt, init_particles);
        end
        if (err_cnt == 0)
            $display("PASS");
        else
            $display("FAIL (%0d errors)", err_cnt);
        $finish;
    end
endmodule
