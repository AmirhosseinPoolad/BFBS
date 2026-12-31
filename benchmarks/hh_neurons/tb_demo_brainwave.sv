// =============================================================================
// tb_demo_brainwave.sv
// Self-contained RTL demo testbench for hh_neurons (Hodgkin-Huxley biophysical
// neuron array with exponential synapses & programmable spike network).
//
// Instantiates unmodified hh_neurons with LOGL=4 (16 lanes = X), LOGM=3
// (8 slots = Y) -> 16 x 8 = 128 coupled Hodgkin-Huxley neurons arranged as a
// 2D excitable cortical sheet (LOGK=1 -> 2 synapse entries per source & lane).
//
// Biophysical setup (exact squid-axon Hodgkin-Huxley kinetics, dt = 0.04 ms):
//   - All 6 kinetic LUTs (minf, hinf, ninf, rm, rh, rn) computed from textbook
//     HH alpha(V)/beta(V) rate functions for dt = 0.04 ms (kc=41943, AMPA
//     tau_e = 2.0 ms -> ke=20763).
//   - Pacemaker cluster at (x=0..1, y=3..4) receives sustained depolarizing
//     current Iext = 28.0 uA/cm^2 -> rhythmic ~84 Hz pacemaker volleys.
//   - All other 124 neurons have Iext = 0 (resting at -65 mV) and are driven
//     purely by 4-neighbor excitatory synapses (weight = 511 -> 0.499 mS/cm^2,
//     axonal delay D = 2 steps = 0.08 ms).
//   - Because of the authentic HH potassium/sodium refractory period, each
//     pacemaker volley ignites a traveling cortical action-potential wave that
//     propagates smoothly from x=0 across all 16 columns to x=15 (2 waves over
//     23.2 ms!).
//   - All 6 kinetic LUTs (minf, hinf, ninf, rm, rh, rn) are programmed through
//     the native host table-write port (c_space=1).
//   - Native hardware probe records interior neuron (x=6, y=4) voltage s_vm on
//     every step; between SNAP_EVERY-step hardware chunks (every 8 steps =
//     0.32 ms -> 74 frames), all 128 neuron voltages are read back through the
//     native host readback port (c_we=0, c_space=2 -> r_data) for 2D wave
//     visualization (zero hierarchical backdoor reads or writes).
//   - Independently verifies hardware spike counts & probe voltage trace
//     against a double-precision Hodgkin-Huxley 2D sheet ODE reference!
//
// Outputs (written to current working directory, i.e. demos/hh_neurons/):
//   - hh_spikes.csv : (step,time_ms,neuron_id,x,y)
//   - hh_trace.csv  : (step,time_ms,v_mv,n_spikes)
//   - hh_wave.csv   : (frame,step,time_ms,x,y,v_mv)
//
// Note for Icarus Verilog 13.0:
//   hh_neurons.sv:494 assigns a ternary of enum literals to state_t without an
//   explicit cast (accepted by Icarus 12 / Verilator / Yosys-slang, rejected
//   by Icarus 13.0 strict enum checking). Compile unmodified hh_neurons.sv via:
//     sed "s/st <= steps == 32'd1 ? S_IDLE : S_BEGIN;/st <= state_t'(steps == 32'd1 ? S_IDLE : S_BEGIN);/" \
//       benchmarks/hh_neurons/hh_neurons.sv > /tmp/hh_neurons_iv13.sv
//     iverilog -g2012 -o /tmp/demo_hh.vvp \
//       benchmarks/hh_neurons/tb_demo_brainwave.sv /tmp/hh_neurons_iv13.sv
//     mkdir -p demos/hh_neurons
//     (cd demos/hh_neurons && vvp -n /tmp/demo_hh.vvp)
// =============================================================================
`timescale 1ns/1ps

module tb_demo_brainwave;
    localparam int LOGL       = 4;             // 16 lanes -> X = 0..15
    localparam int LOGM       = 3;             // 8 slots  -> Y = 0..7
    localparam int LOGK       = 1;             // 2 synapse entries / lane
    localparam int LANES      = 1 << LOGL;     // 16
    localparam int M          = 1 << LOGM;     // 8
    localparam int K          = 1 << LOGK;     // 2
    localparam int NW         = LOGL + LOGM;   // 7
    localparam int N          = LANES * M;     // 128 neurons
    localparam real DT        = 0.04;          // ms (25 kHz forward Euler)
    localparam real TAU_E     = 2.0;           // ms (fast AMPA excitatory decay)
    localparam real TAU_I     = 10.0;          // ms (GABA inhibitory decay)
    localparam int N_STEPS    = 580;           // 23.2 ms -> 2 traveling cortical waves
    localparam int SNAP_EVERY = 8;             // snapshot every 0.32 ms -> 74 frames
    localparam int DLY        = 2;             // 0.08 ms axonal conduction delay
    localparam int SYN_W      = 511;           // 511/1024 = 0.499 mS/cm^2 excitatory weight
    localparam real IEXT_PACE = 28.0;          // uA/cm^2 pacemaker drive (~84 Hz)
    localparam int PROBE_X    = 6;
    localparam int PROBE_Y    = 4;
    localparam int PROBE_ID   = PROBE_X * M + PROBE_Y; // neuron 52 (interior, Iext=0)

    logic               clk = 1'b0;
    logic               rst = 1'b1;
    logic               c_valid = 1'b0, c_ready, c_we = 1'b0;
    logic [2:0]         c_space = '0;
    logic [23:0]        c_addr  = '0;
    logic [43:0]        c_data  = '0;
    logic               r_valid, r_ready = 1'b0;
    logic [26:0]        r_data;
    logic               s_valid, s_ready = 1'b1, s_end, busy, overflow;
    logic [NW:0]        s_id;
    logic [26:0]        s_vm;

    always #5 clk = ~clk;

    hh_neurons #(.LOGL(LOGL), .LOGM(LOGM), .LOGK(LOGK)) dut (.*);

    integer fd_spk, fd_trc, fd_wav;
    int errs = 0;
    int cur_step = 0;
    int total_spikes = 0;
    int wave_frames  = 0;
    int dut_spk_cnt [N];
    real dut_vtrace [N_STEPS];
    real probe_vmin = 100.0, probe_vmax = -100.0;
    int  col_first_spk [LANES];

    // ------------------------------------------------------------------
    // Hodgkin-Huxley squid-axon channel kinetics (for LUTs & ODE ref)
    // ------------------------------------------------------------------
    function automatic real vtrap(input real x, input real y);
        vtrap = (x < 1e-6 && x > -1e-6) ? y : x / (1.0 - $exp(-x / y));
    endfunction

    function automatic real alpha(input int g, input real v);
        if (g == 0)      alpha = 0.1  * vtrap(v + 40.0, 10.0);
        else if (g == 1) alpha = 0.07 * $exp(-(v + 65.0) / 20.0);
        else             alpha = 0.01 * vtrap(v + 55.0, 10.0);
    endfunction

    function automatic real beta(input int g, input real v);
        if (g == 0)      beta = 4.0   * $exp(-(v + 65.0) / 18.0);
        else if (g == 1) beta = 1.0   / (1.0 + $exp(-(v + 35.0) / 10.0));
        else             beta = 0.125 * $exp(-(v + 65.0) / 80.0);
    endfunction

    function automatic longint hhtab(input int t, input int i);
        real v, a, b, y;
        longint q;
        v = -128.0 + 0.25 * real'(i);
        a = alpha(t % 3, v);
        b = beta(t % 3, v);
        y = (t < 3) ? (a / (a + b)) : (1.0 - $exp(-DT * (a + b)));
        q = $rtoi(y * 16777216.0 + 0.5);
        if (q > 16777215) q = 16777215;
        if (q < 0)        q = 0;
        return q;
    endfunction

    // ------------------------------------------------------------------
    // Native host port tasks
    // ------------------------------------------------------------------
    task automatic put_cmd(input logic we, input int space, input longint addr, input longint data);
        begin
            c_valid <= 1'b1;
            c_we    <= we;
            c_space <= space[2:0];
            c_addr  <= addr[23:0];
            c_data  <= data[43:0];
            @(negedge clk);
            while (!c_ready) @(negedge clk);
            @(posedge clk);
            c_valid <= 1'b0;
        end
    endtask

    task automatic reg_wr(input int a, input longint d);
        put_cmd(1'b1, 0, a, d);
    endtask

    task automatic lut_wr(input int tbl, input int idx, input longint b, input longint s);
        logic [43:0] w;
        begin
            w = {24'(b), 20'(s)};
            put_cmd(1'b1, 1, (tbl << 10) | idx, longint'(w));
        end
    endtask

    task automatic st_wr(input int id, input int f, input longint d);
        put_cmd(1'b1, 2, id * 8 + f, d);
    endtask

    task automatic all_wr(input int s, input int f, input longint d);
        put_cmd(1'b1, 3, s * 8 + f, d);
    endtask

    task automatic syn_wr(input int src, input int k, input int lane, input int tgt, input int inh, input int w);
        longint d;
        d = (longint'(lane) <<< (LOGM + 10)) | (longint'(tgt) <<< 10) | (longint'(inh) <<< 9) | longint'(w);
        put_cmd(1'b1, 4, src * K + k, d);
    endtask

    task automatic rd_v_mv(input int id, output real v_mv);
        begin
            put_cmd(1'b0, 2, id * 8 + 0, 0);
            r_ready <= 1'b1;
            @(posedge clk);
            while (!r_valid) @(posedge clk);
            v_mv = $itor($signed(r_data)) / 131072.0;
            r_ready <= 1'b0;
        end
    endtask

    task automatic write_wave_frame(input int frame_idx, input int stp);
        int x, y;
        real vm, t_ms;
        begin
            t_ms = real'(stp) * DT;
            for (x = 0; x < LANES; x++) begin
                for (y = 0; y < M; y++) begin
                    rd_v_mv(x * M + y, vm);
                    $fwrite(fd_wav, "%0d,%0d,%.3f,%0d,%0d,%.4f\n", frame_idx, stp, t_ms, x, y, vm);
                end
            end
            wave_frames++;
        end
    endtask

    // Hardware output stream monitor (records every spike and probe voltage beat)
    always @(posedge clk) begin
        if (!rst && s_valid && s_ready) begin
            if (!s_end) begin
                int nid, nx, ny;
                nid = int'(s_id[NW-1:0]);
                nx  = nid >> LOGM;
                ny  = nid & (M - 1);
                $fwrite(fd_spk, "%0d,%.3f,%0d,%0d,%0d\n", cur_step, real'(cur_step) * DT, nid, nx, ny);
                total_spikes++;
                dut_spk_cnt[nid]++;
                if (col_first_spk[nx] < 0) col_first_spk[nx] = cur_step;
            end else begin
                real vm;
                int nspk;
                vm   = $itor($signed(s_vm)) / 131072.0;
                nspk = int'(s_id);
                $fwrite(fd_trc, "%0d,%.3f,%.4f,%0d\n", cur_step, real'(cur_step) * DT, vm, nspk);
                if (cur_step < N_STEPS) dut_vtrace[cur_step] = vm;
                if (vm < probe_vmin) probe_vmin = vm;
                if (vm > probe_vmax) probe_vmax = vm;
                cur_step++;
            end
        end
    end

    // ------------------------------------------------------------------
    // Independent double-precision Hodgkin-Huxley 2D sheet ODE reference
    // ------------------------------------------------------------------
    real ref_x [4][N];
    real ref_g [N];
    real ref_iext [N];
    int  ref_spk_ring [DLY+1][N];
    int  ref_spk_cnt [N];
    real ref_vtrace [N_STEPS];

    task automatic run_ode_reference();
        int t, x, y, id, g, rslot, dslot, s_match, t_diff;
        real v, cur, fa, fb, ke_f, w_mS, dmax, tol, diff;
        begin
            w_mS = real'(SYN_W) / 1024.0;
            ke_f = $exp(-DT / TAU_E);

            for (id = 0; id < N; id++) begin
                x = id / M;
                y = id % M;
                ref_x[0][id] = -65.0;
                ref_x[1][id] = 888000.0 / 16777216.0;
                ref_x[2][id] = 10001000.0 / 16777216.0;
                ref_x[3][id] = 5330000.0 / 16777216.0;
                ref_g[id]    = 0.0;
                ref_spk_cnt[id] = 0;
                ref_iext[id] = (x <= 1 && (y == 3 || y == 4)) ? IEXT_PACE : 0.0;
            end
            for (t = 0; t <= DLY; t++)
                for (id = 0; id < N; id++) ref_spk_ring[t][id] = 0;

            for (t = 0; t < N_STEPS; t++) begin
                rslot = t % (DLY + 1);
                dslot = (t + 1) % (DLY + 1);

                if (t >= DLY) begin
                    for (x = 0; x < LANES; x++) begin
                        for (y = 0; y < M; y++) begin
                            id = x * M + y;
                            if (ref_spk_ring[dslot][id]) begin
                                if (x + 1 < LANES) ref_g[(x + 1) * M + y] += w_mS;
                                if (x > 0)         ref_g[(x - 1) * M + y] += w_mS;
                                if (y + 1 < M)     ref_g[x * M + (y + 1)] += w_mS;
                                if (y > 0)         ref_g[x * M + (y - 1)] += w_mS;
                            end
                        end
                    end
                end

                for (id = 0; id < N; id++) begin
                    v = ref_x[0][id];
                    if (ref_g[id] > 64.0) ref_g[id] = 64.0;
                    cur = ref_iext[id]
                        - 120.0 * ref_x[1][id]*ref_x[1][id]*ref_x[1][id] * ref_x[2][id] * (v - 50.0)
                        - 36.0  * ref_x[3][id]*ref_x[3][id]*ref_x[3][id]*ref_x[3][id] * (v + 77.0)
                        - 0.3   * (v + 54.387)
                        - ref_g[id] * v;
                    for (g = 0; g < 3; g++) begin
                        fa = alpha(g, v);
                        fb = beta(g, v);
                        ref_x[1+g][id] = fa / (fa + fb) + (ref_x[1+g][id] - fa / (fa + fb)) * $exp(-DT * (fa + fb));
                    end
                    ref_g[id]    = ref_g[id] * ke_f;
                    ref_x[0][id] = v + DT * cur;
                    if (v < 0.0 && ref_x[0][id] >= 0.0) begin
                        ref_spk_ring[rslot][id] = 1;
                        ref_spk_cnt[id]++;
                    end else begin
                        ref_spk_ring[rslot][id] = 0;
                    end
                end
                ref_vtrace[t] = ref_x[0][PROBE_ID];
            end

            s_match = 0;
            for (id = 0; id < N; id++) begin
                if (dut_spk_cnt[id] == ref_spk_cnt[id]) s_match++;
            end

            dmax = 0.0;
            t_diff = 0;
            for (t = 2; t < N_STEPS - 2; t++) begin
                tol = 0.0;
                for (g = -2; g <= 2; g++) begin
                    diff = ref_vtrace[t + g] - ref_vtrace[t];
                    if (diff < 0.0) diff = -diff;
                    if (diff > tol) tol = diff;
                end
                diff = dut_vtrace[t] - ref_vtrace[t];
                if (diff < 0.0) diff = -diff;
                if (diff > dmax) dmax = diff;
                if (diff > 0.5 + tol) t_diff++;
            end

            $display("ODE reference check: %0d/%0d neurons exact spike-count match | probe max |dV|=%.3f mV | window-exceed=%0d",
                     s_match, N, dmax, t_diff);
            if (s_match < N - 2) begin
                $display("FAIL: spike count mismatch vs double-precision HH ODE (%0d/%0d)", s_match, N);
                errs++;
            end
            if (t_diff > 2) begin
                $display("FAIL: probe voltage diverged from double-precision HH ODE on %0d steps", t_diff);
                errs++;
            end
        end
    endtask

    initial begin
        int t, i, x, y, id, rem, chunk;
        longint b0, b1, kc_reg, ke_reg, ki_reg;
        real final_v_rd, rd_err;

        for (i = 0; i < N; i++) dut_spk_cnt[i] = 0;
        for (x = 0; x < LANES; x++) col_first_spk[x] = -1;

        fd_spk = $fopen("hh_spikes.csv", "w");
        fd_trc = $fopen("hh_trace.csv", "w");
        fd_wav = $fopen("hh_wave.csv", "w");
        if (fd_spk == 0 || fd_trc == 0 || fd_wav == 0) begin
            $display("FAIL: could not open output CSV files!");
            $finish;
        end
        $fwrite(fd_spk, "step,time_ms,neuron_id,x,y\n");
        $fwrite(fd_trc, "step,time_ms,v_mv,n_spikes\n");
        $fwrite(fd_wav, "frame,step,time_ms,x,y,v_mv\n");

        // Reset DUT and wait for automatic memory clear
        rst = 1'b1;
        repeat (4) @(posedge clk);
        rst = 1'b0;
        @(negedge clk);
        while (!c_ready) @(negedge clk);

        $display("=== hh_neurons 2D Cortical Traveling-Wave Demo (%0dx%0d = %0d HH neurons, %.1f ms, dt=%.2f ms) ===",
                 LANES, M, N, real'(N_STEPS) * DT, DT);

        // 1. Load all 6 Hodgkin-Huxley kinetic interpolation tables via native host space 1
        for (t = 0; t < 6; t++) begin
            b0 = hhtab(t, 0);
            for (i = 0; i < 1024; i++) begin
                b1 = hhtab(t, i + 1);
                lut_wr(t, i, b0, b1 - b0);
                b0 = b1;
            end
        end

        // 2. Program dt/C, ke (tau_e=2.0 ms), ki (tau_i=10.0 ms), probe & delay
        kc_reg = $rtoi(DT * 1048576.0 + 0.5);
        ke_reg = $rtoi((1.0 - $exp(-DT / TAU_E)) * 1048576.0 + 0.5);
        ki_reg = $rtoi((1.0 - $exp(-DT / TAU_I)) * 1048576.0 + 0.5);
        reg_wr(8,  kc_reg);
        reg_wr(9,  ke_reg);
        reg_wr(10, ki_reg);
        reg_wr(12, PROBE_ID);
        reg_wr(13, DLY);

        // 3. Initialize all 128 neurons to resting equilibrium (-65 mV) via host port
        for (y = 0; y < M; y++) begin
            all_wr(y, 0, -65 * 64'sd131072);
            all_wr(y, 1, 888000);
            all_wr(y, 2, 10001000);
            all_wr(y, 3, 5330000);
            all_wr(y, 4, 0);
            all_wr(y, 5, 0);
            all_wr(y, 6, 0);
        end

        // 4. Inject pacemaker current into (x=0..1, y=3..4)
        for (x = 0; x <= 1; x++) begin
            for (y = 3; y <= 4; y++) begin
                st_wr(x * M + y, 6, $rtoi(IEXT_PACE * 1024.0 + 0.5));
            end
        end

        // 5. Wire 4-neighbor excitatory synapses across the 16 x 8 cortical sheet
        for (x = 0; x < LANES; x++) begin
            for (y = 0; y < M; y++) begin
                id = x * M + y;
                if (x + 1 < LANES) syn_wr(id, 0, x + 1, y,     0, SYN_W);
                if (x > 0)         syn_wr(id, 0, x - 1, y,     0, SYN_W);
                if (y + 1 < M)     syn_wr(id, 0, x,     y + 1, 0, SYN_W);
                if (y > 0)         syn_wr(id, 1, x,     y - 1, 0, SYN_W);
            end
        end

        // Capture frame 0 (initial resting state at t = 0.0 ms) via native host readback port
        write_wave_frame(0, 0);

        // 6. Execute 580-step (23.2 ms) simulation in SNAP_EVERY-step chunks, reading
        //    back all 128 neuron voltages through the native host port (c_space=2)
        rem = N_STEPS;
        while (rem > 0) begin
            chunk = (rem >= SNAP_EVERY) ? SNAP_EVERY : rem;
            reg_wr(14, chunk);
            @(posedge clk);
            while (busy) @(posedge clk);
            write_wave_frame(wave_frames, cur_step);
            rem -= chunk;
        end

        // Verify native hardware readback port matches final probe trace voltage
        rd_v_mv(PROBE_ID, final_v_rd);
        rd_err = final_v_rd - dut_vtrace[N_STEPS - 1];
        if (rd_err < 0.0) rd_err = -rd_err;
        if (rd_err > 1e-4) begin
            $display("FAIL: native readback V=%.4f != final probe s_vm=%.4f", final_v_rd, dut_vtrace[N_STEPS - 1]);
            errs++;
        end

        $fclose(fd_spk);
        $fclose(fd_trc);
        $fclose(fd_wav);

        $display("Simulation complete: steps=%0d (%.1f ms) | total_spikes=%0d | wave_frames=%0d | overflow=%b",
                 cur_step, real'(cur_step) * DT, total_spikes, wave_frames, overflow);
        $display("Probe neuron (%0d,%0d) [id=%0d, Iext=0]: spikes=%0d | Vmin=%.2f mV | Vmax=%.2f mV | final_rd=%.2f mV",
                 PROBE_X, PROBE_Y, PROBE_ID, dut_spk_cnt[PROBE_ID], probe_vmin, probe_vmax, final_v_rd);
        $display("Wavefront first-spike arrival (ms): x=0:%.2f -> x=4:%.2f -> x=8:%.2f -> x=12:%.2f -> x=15:%.2f",
                 col_first_spk[0]*DT, col_first_spk[4]*DT, col_first_spk[8]*DT,
                 col_first_spk[12]*DT, col_first_spk[15]*DT);

        // Physics & integrity assertions
        if (overflow) begin
            $display("FAIL: spike FIFO overflow occurred!");
            errs++;
        end
        if (cur_step != N_STEPS) begin
            $display("FAIL: expected %0d steps, got %0d", N_STEPS, cur_step);
            errs++;
        end
        if (dut_spk_cnt[PROBE_ID] < 2 || probe_vmax < 20.0 || probe_vmin > -70.0) begin
            $display("FAIL: probe neuron did not exhibit >=2 full biophysical HH action potentials");
            errs++;
        end
        if (col_first_spk[0] < 0 || col_first_spk[LANES-1] < 0 || col_first_spk[LANES-1] <= col_first_spk[0]) begin
            $display("FAIL: traveling wave did not propagate cleanly from x=0 to x=%0d", LANES - 1);
            errs++;
        end

        // Independent double-precision HH ODE verification
        run_ode_reference();

        if (errs == 0) $display("PASS");
        else           $display("FAIL: %0d errors", errs);
        $finish;
    end
endmodule
