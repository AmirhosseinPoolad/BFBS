// Self-checking testbench for hh_neurons. Two references:
//   - an integer model of the header (formats, rounding, saturation, delay, FIFO limit), which computes one neuron at a
//     time without any pipeline and gathers the arrivals of a step from the list of all earlier spikes. Every output beat
//     and every state word read back must match it exactly;
//   - the Hodgkin-Huxley equations in double precision with the rate functions evaluated directly (env p), which
//     checks the tables, the number formats and the model itself against the physics.
// ENVS selects what runs. scripts/sim.sh runs the short regression (ENVS = 240), one short form of each environment, in which every
// operation and limit of the header occurs at least once (see the scen_s* tasks). The full suite, ENVS = 15, takes three to four hours:
//   iverilog -g2012 -s tb_hh_neurons -Ptb_hh_neurons.ENVS=15 -o /tmp/hh.vvp tb_hh_neurons.sv hh_neurons.sv
//   vvp -n /tmp/hh.vvp
// Other values are partial runs and do not print PASS.
// Environments of the full suite, side by side, each with a clock that stops when it is done:
//   env a: 16 lanes x 16, 4 entries: random parameters, tables, states and networks up to the ends of all ranges;
//          at the end a reset of loaded tables and synapses
//   env b: 16 lanes x 2, 2 entries: resets spread over a run and over a read-back, and resets placed by the state of the design so that
//          each register meets one away from its reset value; each followed at once by a checked run;
//          delays up to 1023; full spike FIFO
//   env p: 16 lanes x 2: 32 neurons over 60 ms against the real-number reference
//   env d: default size, a few steps
`timescale 1ns/1ps

module hh_env #(
    parameter int LOGL = 4, LOGM = 4, LOGK = 1, SCEN = 0, SEED = 0
) (input logic clk, output logic finished, output int errors);
    localparam int LANES = 1 << LOGL, M = 1 << LOGM, K = 1 << LOGK, NW = LOGL + LOGM, N = LANES * M;
    localparam int HMAX = 1 << 20, TMAX = 8192;        // model: spikes and steps since the last restart

    logic              rst, c_valid, c_ready, c_we, r_valid, r_ready, s_valid, s_ready, s_end, busy, overflow;
    logic [2:0]        c_space;
    logic [23:0]       c_addr;
    logic [43:0]       c_data;
    logic [26:0]       r_data, s_vm;
    logic [NW:0]       s_id;
    hh_neurons #(.LOGL(LOGL), .LOGM(LOGM), .LOGK(LOGK)) dut (.*);

    int seed, cyc, checks, srdy, cgap, n_beats, n_drop, n_sat, n_isat, n_vsat, n_gsat, n_busy_wr;
    initial begin
        seed = 32'h51ab + 77 * SCEN + 1000 * SEED; errors = 0; finished = 0; checks = 0; srdy = 100; cgap = 0; cyc = 0;
        n_beats = 0; n_drop = 0; n_sat = 0; n_isat = 0; n_vsat = 0; n_gsat = 0; n_busy_wr = 0;
    end
    always @(posedge clk) cyc <= cyc + 1;
    function automatic int rnd(input int n); rnd = $unsigned($random(seed)) % n; endfunction
    task err(input string s);
        begin
            errors = errors + 1;
            if (errors < 20) begin $display("ERROR env %0d cycle %0d: %s", SCEN, cyc, s); $fflush; end
            if (SCEN >= 4 && errors == 20) begin $display("FAIL, stopped at 20 errors"); $finish; end
        end
    endtask
    task note(input string s);
        begin $display("env %0d cycle %0d: %s", SCEN, cyc, s); $fflush; end
    endtask
    task covered(input bit ok, input string s);
        if (!ok) err({"not covered: ", s});
    endtask

    // ------------------------------------------------------------------ integer model
    longint            p [16];                         // registers
    longint            tb_b [6][1024], tb_s [6][1024];
    longint            sv [7][N];                      // V m h n ge gi Iext
    logic [LOGM+9:0]   syn [N*K*LANES];                // [source*K + entry][lane]
    int                h_id [HMAX], h_at [TMAX+1];     // accepted spikes of all steps, start index per step
    int                step;
    longint            arr [2][N];                     // weights that arrive in the next step
    logic              m_ovf;
    logic [NW+28:0]    expq [$];                       // {end, id, vm}

    function automatic longint rshift(input longint x, input int s); rshift = (x + (64'sd1 <<< (s - 1))) >>> s; endfunction
    function automatic longint lut(input int t, input longint v);
        longint u, y;
        u = v + 64'sd16777216;
        if (u < 0) u = 0;
        if (u > 33554431) u = 33554431;
        y = tb_b[t][u / 32768] + rshift(tb_s[t][u / 32768] * (u % 32768), 15);
        lut = y < 0 ? 0 : y > 16777215 ? 16777215 : y;
    endfunction
    function automatic longint mul24(input longint a, input longint b); mul24 = rshift(a * b, 24); endfunction
    function automatic longint sx(input longint v, input int w); sx = (v <<< (64 - w)) >>> (64 - w); endfunction
    function automatic longint zx(input longint v, input int w); zx = v & ((64'sd1 <<< w) - 1); endfunction

    task m_restart;
        int i;
        begin
            step = 0; h_at[0] = 0; m_ovf = 0;
            for (i = 0; i < N; i++) begin arr[0][i] = 0; arr[1][i] = 0; end
        end
    endtask
    task m_reset;
        int i, j;
        begin
            p[0] = 122880; p[1] = 36864; p[2] = 19661; p[3] = 12800; p[4] = -19712; p[5] = -13923; p[6] = 0; p[7] = -20480;
            p[8] = 10486; p[9] = 2095; p[10] = 1048; p[11] = 0; p[12] = 0; p[13] = 2;
            for (i = 0; i < 6; i++) for (j = 0; j < 1024; j++) begin tb_b[i][j] = 0; tb_s[i][j] = 0; end
            for (i = 0; i < 7; i++) for (j = 0; j < N; j++) sv[i][j] = 0;
            for (i = 0; i < N*K*LANES; i++) syn[i] = 0;
            expq.delete();
            m_restart;
        end
    endtask
    task m_state(input int f, input int id, input longint d);
        case (f)
            0: sv[0][id] = sx(d, 27);
            1, 2, 3: sv[f][id] = zx(d, 24);
            4, 5: sv[f][id] = zx(d, 26);
            6: sv[6][id] = sx(d, 18);
            default: ;
        endcase
    endtask
    task m_step;
        int i, l, s, k, cnt, acc, lvl;
        longint v, g0, g1, gna, gk, sum, vn;
        longint dr [5];
        logic [LOGM+9:0] w;
        begin
            cnt = 0; acc = 0;
            // spikes that take space during this step; those delivered in it are only freed at its end
            lvl = step + 1 >= p[13] ? h_at[step] - h_at[step + 1 - p[13]] : h_at[step];
            for (s = 0; s < M; s++) for (l = 0; l < LANES; l++) begin
                i = l * M + s;
                v = sv[0][i];
                for (k = 0; k < 2; k++) if (arr[k][i] > 262143) begin arr[k][i] = 262143; n_sat = n_sat + 1; end
                g0 = sv[4][i] + arr[0][i] * 1024; g1 = sv[5][i] + arr[1][i] * 1024;
                if (g0 > 67108863) begin g0 = 67108863; n_gsat = n_gsat + 1; end
                if (g1 > 67108863) begin g1 = 67108863; n_gsat = n_gsat + 1; end
                for (k = 0; k < 5; k++) dr[k] = (v - p[3+k] * 512) >>> 1;
                gna = rshift(p[0] * mul24(mul24(sv[1][i], sv[1][i]), mul24(sv[1][i], sv[2][i])), 18);
                gk  = mul24(sv[3][i], sv[3][i]);
                gk  = rshift(p[1] * mul24(gk, gk), 18);
                sum = sv[6][i] * 4 - rshift(gna * dr[0], 20) - rshift(gk * dr[1], 20) - rshift(p[2] * dr[2], 20)
                      - rshift(g0 * dr[3], 24) - rshift(g1 * dr[4], 24);
                if (sum > 67108863) begin sum = 67108863; n_isat = n_isat + 1; end
                if (sum < -67108864) begin sum = -67108864; n_isat = n_isat + 1; end
                vn = v + rshift(sum * p[8], 15);
                if (vn > 67108863) begin vn = 67108863; n_vsat = n_vsat + 1; end
                if (vn < -67108864) begin vn = -67108864; n_vsat = n_vsat + 1; end
                for (k = 0; k < 3; k++) sv[1+k][i] = sv[1+k][i] + rshift((lut(k, v) - sv[1+k][i]) * lut(3+k, v), 24);
                sv[4][i] = g0 - (g0 * p[9] + 1048575) / 1048576;
                sv[5][i] = g1 - (g1 * p[10] + 1048575) / 1048576;
                sv[0][i] = vn;
                if (v < p[11] && vn >= p[11]) begin
                    expq.push_back({1'b0, (NW+1)'(i), 27'd0});
                    cnt = cnt + 1;
                    if (lvl + acc < N) begin h_id[h_at[step] + acc] = i; acc = acc + 1; end
                    else begin m_ovf = 1; n_drop = n_drop + 1; end
                end
            end
            expq.push_back({1'b1, (NW+1)'(cnt), 27'(sv[0][p[12]])});
            step = step + 1; h_at[step] = h_at[step-1] + acc;
            // arrivals of the next step, with the synapses as they are now
            for (i = 0; i < N; i++) begin arr[0][i] = 0; arr[1][i] = 0; end
            if (step >= p[13])
                for (i = h_at[step - p[13]]; i < h_at[step - p[13] + 1]; i++)
                    for (k = 0; k < K; k++) for (l = 0; l < LANES; l++) begin
                        w = syn[(h_id[i] * K + k) * LANES + l];
                        if (w[8:0] != 0) arr[w[9]][l * M + w[LOGM+9:10]] = arr[w[9]][l * M + w[LOGM+9:10]] + w[8:0];
                    end
        end
    endtask

    // ------------------------------------------------------------------ output monitor
    logic           chk_on, hold;
    logic [NW+28:0] got, held, want;
    int             t_end, t_max, n_end;
    int             st_acc, st_fin;                    // steps of accepted runs, steps ended
    real            vtrace [6100];
    assign got = {s_end, s_id, s_vm};
    initial begin chk_on = 0; hold = 0; t_end = 0; t_max = 0; n_end = 0; st_acc = 0; st_fin = 0; end
    always @(posedge clk) s_ready <= rnd(100) < srdy;
    always @(posedge clk) begin
        hold <= !rst && s_valid && !s_ready; held <= got;
        if (chk_on && !rst) begin
            if (hold && (!s_valid || got !== held)) err("output changed while waiting");
            if (st_acc != st_fin && busy !== 1'b1) err("busy low during a run");
            if (^{s_valid, c_ready, busy, r_valid, overflow} === 1'bx) err("control output is X");
            if (r_valid && c_ready) err("c_ready high with read data waiting");
            if (!c_ready && !busy) err("busy low while no command is taken");
            if (s_valid && s_ready) begin
                n_beats = n_beats + 1; checks = checks + 1;
                if (expq.size() == 0) err("beat without a spike or step");
                else begin
                    want = expq[0];
                    if (got !== want)
                        err($sformatf("beat end %b id %0d vm %0d, expected end %b id %0d vm %0d", s_end, s_id, $signed(s_vm),
                                      want[NW+28], want[NW+27:27], $signed(want[26:0])));
                    void'(expq.pop_front());
                end
                if (s_end) begin
                    if (n_end < 6100) vtrace[n_end] = $itor($signed(s_vm)) / 131072.0;
                    n_end = n_end + 1; st_fin = st_fin + 1;
                    if (cyc - t_end > t_max) t_max = cyc - t_end;
                    t_end = cyc;
                end
            end
        end
    end

    // ------------------------------------------------------------------ host port
    task put(input logic we, input int space, input longint addr, input longint data);
        begin
            if (cgap != 0) repeat (rnd(cgap)) @(posedge clk);
            c_valid <= 1; c_we <= we; c_space <= space; c_addr <= addr; c_data <= data;
            @(negedge clk);                            // c_ready does not depend on the inputs
            while (!c_ready) begin n_busy_wr = n_busy_wr + 1; @(negedge clk); end
            @(posedge clk);
            c_valid <= 0;
        end
    endtask
    task reg_wr(input int a, input longint d);
        begin
            put(1, 0, a, d);
            case (a)
                0, 1, 2, 8, 9, 10: p[a] = zx(d, 18);
                3, 4, 5, 6, 7: p[a] = sx(d, 18);
                11: p[a] = sx(d, 27);
                12: p[a] = zx(d, NW);
                13: begin p[a] = zx(d, 10) < 2 ? 2 : zx(d, 10); m_restart; end
                default: ;
            endcase
        end
    endtask
    task tab_wr(input int t, input int i, input longint base, input longint inc);
        begin
            put(1, 1, t * 1024 + i, (zx(base, 24) <<< 20) | zx(inc, 20));
            if (t < 6) begin tb_b[t][i] = base; tb_s[t][i] = inc; end
        end
    endtask
    task st_wr(input int id, input int f, input longint d);
        begin put(1, 2, id * 8 + f, d); m_state(f, id, d); end
    endtask
    task all_wr(input int s, input int f, input longint d);
        int l;
        begin put(1, 3, s * 8 + f, d); for (l = 0; l < LANES; l++) m_state(f, l * M + s, d); end
    endtask
    task syn_wr(input int src, input int k, input int lane, input int tgt, input int inh, input int w);
        begin
            put(1, 4, src * K + k, (lane <<< (LOGM + 10)) | (tgt <<< 10) | (inh <<< 9) | w);
            syn[(src * K + k) * LANES + lane] = {LOGM'(tgt), 1'(inh), 9'(w)};
        end
    endtask
    // the model computes the run first; the design is then compared while it runs
    task run(input int n);
        int i;
        begin
            for (i = 0; i < n; i++) m_step;
            put(1, 0, 14, n);
            st_acc <= st_acc + n;
        end
    endtask
    task rd(input int id, input int f);
        logic [26:0] e;
        begin
            put(0, rnd(8), id * 8 + f, {$random(seed), $random(seed)});
            e = f == 7 ? 27'd0 : 27'(sv[f][id]);
            r_ready <= 0; repeat (rnd(4) * 4) @(posedge clk);
            r_ready <= 1; @(posedge clk);
            while (!r_valid) @(posedge clk);
            r_ready <= 0;
            checks = checks + 1;
            if (r_data !== e) err($sformatf("state %0d field %0d: %0d, expected %0d", id, f, $signed(r_data), $signed(e)));
        end
    endtask
    task rd_all;
        int i, f;
        for (i = 0; i < N; i++) for (f = 0; f < 7; f++) rd(i, f);
    endtask
    task settle;                                       // all expected output has come
        int t;
        begin
            t = 0; repeat (2) @(posedge clk);
            while ((busy || expq.size() != 0) && t < (SCEN >= 4 ? 40000 : 4000 * M + 2000000)) begin @(posedge clk); t = t + 1; end
            repeat (5) @(posedge clk);
            if (expq.size() != 0) begin err($sformatf("%0d beats missing", expq.size())); expq.delete(); end
            checks = checks + 1;
            if (overflow !== m_ovf) err($sformatf("overflow %b, expected %b", overflow, m_ovf));
        end
    endtask
    task do_reset(input int n);
        begin
            rst <= 1; chk_on = 0; c_valid <= 0; r_ready <= 0;            // sampled at the next clock edge
            repeat (n) @(posedge clk);
            rst <= 0; m_reset; st_acc <= 0; st_fin = 0; chk_on = 1;
        end
    endtask

    // ------------------------------------------------------------------ channel kinetics of the squid axon
    function automatic real vtrap(input real x, input real y);      // x / (1 - exp(-x/y))
        vtrap = (x < 1e-6 && x > -1e-6) ? y : x / (1.0 - $exp(-x / y));
    endfunction
    function automatic real alpha(input int g, input real v);
        alpha = g == 0 ? 0.1 * vtrap(v + 40.0, 10.0) : g == 1 ? 0.07 * $exp(-(v + 65.0) / 20.0) : 0.01 * vtrap(v + 55.0, 10.0);
    endfunction
    function automatic real beta(input int g, input real v);
        beta = g == 0 ? 4.0 * $exp(-(v + 65.0) / 18.0) : g == 1 ? 1.0 / (1.0 + $exp(-(v + 35.0) / 10.0)) : 0.125 * $exp(-(v + 65.0) / 80.0);
    endfunction
    localparam real DT = 0.01;
    function automatic longint hhtab(input int t, input int i);
        real v, a, b, y;
        v = -128.0 + 0.25 * i; a = alpha(t % 3, v); b = beta(t % 3, v);
        y = t < 3 ? a / (a + b) : 1.0 - $exp(-DT * (a + b));
        hhtab = $rtoi(y * 16777216.0 + 0.5);
        if (hhtab > 16777215) hhtab = 16777215;
    endfunction
    task load_hh;
        int t, i;
        for (t = 0; t < 6; t++) for (i = 0; i < 1024; i++) tab_wr(t, i, hhtab(t, i), hhtab(t, i + 1) - hhtab(t, i));
    endtask

    // ------------------------------------------------------------------ random material
    task rd_v(input int n);                            // V of some neurons: holds the effect of every current
        repeat (n) rd(rnd(N), 0);
    endtask
    task rd_rand(input int n);
        repeat (n) rd(rnd(N), rnd(8));
    endtask
    task some_net(input int n, input int wmax);
        repeat (n) syn_wr(rnd(N), rnd(K), rnd(LANES), rnd(M), rnd(2), 1 + rnd(wmax));
    endtask
    function automatic longint pick(input int bits, input int sgn);  // full range, with weight on the ends and on small values
        longint r;
        r = zx({$random(seed), $random(seed)}, bits);
        case (rnd(8))
            0: r = 0;
            1: r = (64'sd1 <<< bits) - 1;
            2: r = 64'sd1 <<< (bits - 1);
            3: r = (64'sd1 <<< (bits - 1)) - 1;
            4: r = r >>> rnd(bits);
            default: ;
        endcase
        pick = sgn != 0 ? sx(r, bits) : r;
    endfunction
    int i0, i1, i2, c0, d0;
    task rnd_regs(input int wild);
        int a;
        for (a = 0; a < 13; a++)
            if (wild != 0 || rnd(3) == 0) case (a)
                0, 1, 2, 9, 10: reg_wr(a, pick(18, 0));
                8: reg_wr(a, rnd(2) != 0 ? 10486 : pick(18, 0));
                3, 4, 5, 6, 7: reg_wr(a, pick(18, 1));
                11: reg_wr(a, rnd(2) != 0 ? 0 : pick(27, 1));
                default: reg_wr(a, rnd(N));
            endcase
    endtask
    task rnd_state;
        int i, f;
        for (i = 0; i < N; i++) for (f = 0; f < 7; f++)
            st_wr(i, f, f == 0 ? (rnd(4) == 0 ? pick(27, 1) : (rnd(200) - 100) * 64'sd131072 + rnd(131072))
                      : f == 6 ? pick(18, 1) : f < 4 ? pick(24, 0) : pick(26, 0) >>> (rnd(2) * 6));
    endtask
    task rnd_tables;
        int t, i;
        for (t = 0; t < 6; t++) for (i = 0; i < 1024; i++) tab_wr(t, i, pick(24, 0), pick(20, 1));
    endtask
    task rnd_net(input int pct, input int spread, input int wmax);
        int s, k, l;
        for (s = 0; s < N; s++) for (k = 0; k < K; k++) for (l = 0; l < LANES; l++)
            syn_wr(s, k, l, rnd(spread), rnd(2), rnd(100) < pct ? 1 + rnd(wmax) : 0);
    endtask
    task rest(input int s);                            // resting state in one slot of all lanes
        begin
            all_wr(s, 0, -65 * 64'sd131072); all_wr(s, 1, 888000); all_wr(s, 2, 10001000); all_wr(s, 3, 5330000);
            all_wr(s, 4, 0); all_wr(s, 5, 0); all_wr(s, 6, 0);
        end
    endtask
    // every neuron spikes every other step: a large constant leak around 0 mV makes the Euler step overshoot
    task flipflop;
        int s;
        begin
            reg_wr(0, 0); reg_wr(1, 0); reg_wr(2, 0); reg_wr(6, 0); reg_wr(7, 0); reg_wr(8, 262143);
            reg_wr(9, 0); reg_wr(10, 0); reg_wr(11, 0);
            for (s = 0; s < M; s++) begin all_wr(s, 4, 67108863); all_wr(s, 5, 0); all_wr(s, 6, 0); all_wr(s, 0, s % 2 == 0 ? 1000 : -1000); end
        end
    endtask

    // Full scale of every current, alone and in all combinations and signs. Register pattern: sign of each reversal
    // potential; neuron: V at either end, each conductance off or at its maximum, Iext at either end.
    task extremes;
        int e, a;
        begin
            rnd_net(0, 1, 1);
            reg_wr(13, 2); reg_wr(0, 262143); reg_wr(1, 262143); reg_wr(9, 0); reg_wr(10, 0);
            for (e = 0; e < 32; e++) begin
                for (a = 0; a < 5; a++) reg_wr(3 + a, e[a] ? 131071 : -131072);
                reg_wr(2, e[0] ^ e[3] ? 262143 : 0);
                reg_wr(8, e % 4 == 3 ? 262143 : 1 + rnd(1000));
                for (i0 = 0; i0 < N; i0++) begin
                    st_wr(i0, 0, i0[0] ? 67108863 - rnd(3) : -67108864 + rnd(3));
                    st_wr(i0, 1, i0[1] ? 16777215 : 0); st_wr(i0, 2, 16777215); st_wr(i0, 3, i0[2] ? 16777215 : 0);
                    st_wr(i0, 4, i0[3] ? 67108863 : 0); st_wr(i0, 5, i0[4] ? 67108863 : 0);
                    st_wr(i0, 6, i0[5] ? 131071 : -131072);
                end
                run(1); settle;
                for (i0 = 0; i0 < N; i0++) rd(i0, 0);
            end
            note("extremes done");
        end
    endtask

    // ------------------------------------------------------------------ env a
    task scen_a;
        begin
            do_reset(3);
            rd(N - 1, 6); rd(0, 0);                    // cleared, up to the last word
            // the usual model with the reset values of the registers, random network
            load_hh;
            for (i0 = 0; i0 < M; i0++) rest(i0);
            for (i0 = 0; i0 < N; i0++) begin
                st_wr(i0, 0, (rnd(110) - 90) * 64'sd131072 + rnd(131072));
                st_wr(i0, 6, rnd(20 * 1024));
            end
            rnd_net(60, M, 60);
            reg_wr(12, 5);
            run(1); run(1); run(150); srdy = 30; run(100); settle; rd_all;
            note("usual model done");
            reg_wr(13, 9); run(200); settle; rd_all;
            srdy = 100;
            // steps without spikes: the time of a step
            reg_wr(11, 67108863); run(3); settle; t_max = 0; t_end = cyc; run(20); settle;
            covered(t_max <= M + 34, $sformatf("step time, %0d clocks", t_max));
            reg_wr(11, 0);
            // everything random
            for (i1 = 0; i1 < 24; i1++) begin
                srdy = i1 % 3 == 0 ? 100 : i1 % 3 == 1 ? 50 : 8;
                cgap = i1 % 4 == 3 ? 5 : 0;
                if (i1 % 4 == 0) rnd_tables;
                if (i1 % 4 == 2) rnd_net(i1 % 8 == 2 ? 100 : 40, i1 % 8 == 2 ? M : 3, 511);
                rnd_regs(i1 % 2); rnd_state;
                if (i1 % 5 == 0) reg_wr(13, rnd(6));
                run(1); settle; rd_all;
                run(1 + rnd(12)); settle; rd_all;
                // no effect: unused spaces, registers, tables and fields, a run of 0 steps
                put(1, 5 + rnd(3), rnd(1 << 24), {$random(seed), $random(seed)});
                put(1, 0, 15, $random(seed)); put(1, 1, (6 + rnd(2)) * 1024 + rnd(1024), {$random(seed), $random(seed)});
                put(1, 2 + rnd(2), rnd(N) * 8 + 7, $random(seed)); put(1, 0, 14, 0);
                rd(rnd(N), 7);
            end
            note("random runs done");
            cgap = 0; srdy = 100;
            // all neurons in step, all weights at full scale into one slot: arrival sums at their limit, time of a delivery
            rnd_net(100, 1, 511);
            for (i0 = 0; i0 < N; i0++) for (i2 = 0; i2 < K; i2++) syn_wr(i0, i2, 3, M - 1, 0, 511);
            flipflop; reg_wr(9, 200000);
            for (i0 = 0; i0 < M; i0++) all_wr(i0, 0, -1000);
            reg_wr(13, 2);
            c0 = n_sat; settle; t_end = cyc; t_max = 0; run(5); settle; rd_all;
            covered(n_sat > c0, "arrival sum limited");
            covered(t_max <= N * K + 34, $sformatf("step time with deliveries, %0d clocks", t_max));
            covered(n_isat > 0 && n_vsat > 0 && n_gsat > 0, "limits of I, V and g");
            covered(n_busy_wr > 1000, "host commands during a run");
            // arrival sums of 2^18 + 4 into conductances that are 0: a sum that wraps would leave them small
            // (the sums above stay over the limit of g even when they wrap). Targets: gi of lane 3, ge of lane 5.
            for (i0 = 0; i0 < N; i0++) for (i2 = 0; i2 < K; i2++) begin
                i1 = (N - 1 - i0) * K + i2;
                syn_wr(i0, i2, 3, M - 1, 1, i1 < 513 ? 511 : i1 == 513 ? 5 : 0);
                syn_wr(i0, i2, 5, M - 1, 0, i1 < 513 ? 511 : i1 == 513 ? 5 : 0);
            end
            flipflop;
            for (i0 = 0; i0 < M; i0++) all_wr(i0, 0, -1000);
            st_wr(5 * M + M - 1, 4, 0);
            reg_wr(13, 2);
            c0 = n_sat; run(3); settle; rd_all;
            covered(n_sat == c0 + 2 && sv[5][3 * M + M - 1] == 67108863 && sv[4][5 * M + M - 1] == 67108863, "arrival sum just over its limit");
            note("arrival limits done");
            extremes;
            // A reset clears tables and synapses: with this many entries the synapse memories need the whole range of the clearing
            // counter, which the write of D before has left in its middle. Then a run in which nothing is loaded again but the
            // states. A write of the probe register offered in the clock of the reset is dropped.
            rnd_tables; rnd_net(100, M, 300);
            reg_wr(12, 5); reg_wr(13, 3); flipflop; run(4); settle;
            covered(c_ready, "idle before the reset");
            rst <= 1; chk_on = 0; c_valid <= 1; c_we <= 1; c_space <= 0; c_addr <= 12; c_data <= 44'd23;
            @(posedge clk);
            rst <= 0; c_valid <= 0; m_reset; st_acc <= 0; st_fin = 0; chk_on = 1;
            flipflop; run(4); settle; rd_all;
            note("reset after tables, network and a write of D done");
        end
    endtask

    // ------------------------------------------------------------------ env b
    task small_net;                                    // every neuron spikes every other step and has strong synapses
        begin
            flipflop;
            for (i2 = 0; i2 < 2 * LANES; i2++) syn_wr(rnd(N), rnd(K), rnd(LANES), rnd(M), 1, 1 + rnd(511));
            syn_wr(N - 1, K - 1, LANES - 1, M - 1, 1, 511);
        end
    endtask
    task reset_case;                                   // number i1
        begin
            srdy = i1 % 3 == 0 ? 100 : i1 % 3 == 1 ? 60 : 15;
            small_net;
            for (i0 = 3; i0 < 6; i0++) reg_wr(i0, pick(18, 1));        // no effect here, but not the reset values
            reg_wr(6, -1);                         // changes V a little, not the steps with spikes
            reg_wr(11, 500); reg_wr(12, rnd(N)); reg_wr(13, 2 + i1 % 2);
            run(100);
            if (i1 % 8 == 7) begin                 // reset with read data under way or waiting instead
                do_reset(1); small_net; put(0, 0, 8 * rnd(N), 0); repeat (i1 / 8 % 13) @(posedge clk);
            end else repeat (40 + i1) @(posedge clk);
            foll = i1 % 4 == 0 ? 0 : i1 % 4 == 2 ? 1 : 2;
            do_reset(1);
            after_reset;
        end
    endtask
    task after_reset;                                  // a run that depends on what the reset has to clear, chosen by foll
        begin
            srdy = 100;
            case (foll)
                0: begin                           // cleared memories: no synapses, no weights under way
                    rd(rnd(N), rnd(7)); flipflop; run(4); settle;
                end
                1: begin                           // registers at their reset values
                    rnd_state; run(3); settle;
                    rd(rnd(N), 4);
                end
                default: begin                     // a new network at once, delay as after reset
                    small_net;
                    syn_wr(1, 0, 2, 0, 1, 300);    // first entry of the neuron that spikes first
                    run(5); settle;
                    for (i0 = 0; i0 < N; i0++) begin rd(i0, 5); if (SCEN == 1) rd(i0, 0); end
                end
            endcase
            foll = 0;
            rd(rnd(N), 5); rd(N - 1, 5); rd(rnd(N), 0);
        end
    endtask

    // Resets placed by the state of the design. `meets` has one bit for each register that a reset has to clear or set: it differs from
    // its reset value, and the run after this reset depends on it (foll). Every bit must have been met by a reset at the end.
    // Not in the list, because they have no effect after a reset: rb_n and steps (written before use), issue (the slots issued
    // again cannot spike) and use_b (both buffers are cleared).
    localparam int NMT = 37;
    int             foll, n_met [NMT];
    logic           rst_q;
    logic [NMT-1:0] meets;
    assign meets = {
        // 36..24: parameters, before a run with the reset values
        {13{foll == 1}} & {dut.probe != 0, dut.vt != 0, dut.ki != 1048, dut.ke != 2095, dut.kc != 10486, dut.ei != -20480, dut.ee != 0,
                           dut.el != -13923, dut.ek != -19712, dut.ena != 12800, dut.gl != 19661, dut.gk != 36864, dut.gna != 122880},
        // 23..14: delay and queue of spikes, before a run with a network
        {10{foll == 2}} & {dut.delay != 2, dut.n_acc > 15, dut.n_lvl != 0, dut.n_rp != 0, dut.n_wp != 0, dut.h_lvl != 0,
                           dut.h_wp != 0, dut.h_rp != 0, dut.dl_n != 0, dut.dl_left != 0 && dut.dl_k != 0},
        // 13..0: before any run
        dut.dl_left != 0, dut.overflow, dut.n_spk != 0, dut.only_ac, dut.clr_a != 0, dut.slot != 0, dut.uv[20] && spiking,
        dut.s_valid, dut.g_v, dut.w_v, dut.f_v, dut.f_wp != dut.f_rp, dut.vec_any, dut.r_valid};
    // in aimed_reset the neurons start together and spike in every other step from the first on
    logic spiking;
    assign spiking = !dut.n_wp[0];
    initial begin foll = 0; rst_q = 1; for (int i = 0; i < NMT; i++) n_met[i] = 0; end
    always @(posedge clk) begin
        rst_q <= rst;
        if (rst && !rst_q) for (int i = 0; i < NMT; i++) if (meets[i] === 1'b1) n_met[i] = n_met[i] + 1;
    end
    function automatic logic at(input int k);
        case (k)
            0: at = dut.r_valid;                       // read data waiting
            1: at = dut.n_acc > 15;                    // most spikes of a step counted for their delivery
            2: at = dut.vec_any && dut.f_wp != dut.f_rp;                                 // one word entering the queue, one in it
            3: at = dut.f_v && dut.w_v && dut.g_v && dut.s_valid && dut.n_acc != 0;      // every stage of the collector occupied
            4: at = dut.uv[20:19] == 2'b11 && spiking; // spikes about to leave the pipelines
            5: at = dut.slot != 0;
            6: at = dut.dl_left != 0 && dut.dl_k != 0 && dut.overflow;                   // between two entries of a delivery
            default: at = dut.dl_left > 1 && dut.dl_k == 0 && dut.dv != 0;               // in a delivery
        endcase
        if (k > 0 && dut.n_wp < 4) at = 0;             // not before the fifth step: spikes delivered and lost, pointers moved
    endfunction
    task aimed_reset(input int k, input int f, input int d);         // state, run after the reset, delay before it
        int t;
        begin
            srdy = k == 3 ? 15 : 60; foll = f;
            small_net;
            for (i0 = 0; i0 < M; i0++) all_wr(i0, 0, -1000);
            st_wr(5, 4, 0);                            // 31 spikes a step: the pointers do not return to 0
            for (i0 = 3; i0 < 6; i0++) reg_wr(i0, pick(18, 1));
            reg_wr(6, -1); reg_wr(11, f == 1 ? 3000000 : 500); reg_wr(12, 1 + rnd(N - 1)); reg_wr(13, d);
            run(k == 0 ? 7 : 12);
            if (k == 0) put(0, 0, 8 * rnd(N), 0);
            t = 0; #1;
            while (!at(k) && t < 4000) begin @(posedge clk); #1; t = t + 1; end
            covered(at(k), $sformatf("state %0d for a reset", k));
            do_reset(1);
            after_reset;
        end
    endtask
    task aimed_resets;
        begin
            aimed_reset(0, 2, 2); aimed_reset(1, 2, 2); aimed_reset(2, 0, 3); aimed_reset(3, 2, 3); aimed_reset(4, 1, 3);
            aimed_reset(5, 1, 3); aimed_reset(6, 2, 3); aimed_reset(7, 2, 3); aimed_reset(7, 0, 2);
            for (i0 = 0; i0 < NMT; i0++) covered(n_met[i0] > 0, $sformatf("reset with bit %0d of `meets`", i0));
            note("resets placed by state done");
        end
    endtask
    task scen_b;
        begin
            do_reset(2);
            // one-clock resets at consecutive clocks of a run with spikes, deliveries and slow output
            for (i1 = 0; i1 < 330; i1++) begin
                reset_case;
            end
            note("reset sweep done");
            aimed_resets;
            // delays, and a new delay with spikes under way
            for (i1 = 0; i1 < 9; i1++) begin
                do_reset(1 + i1 % 2);
                small_net;
                d0 = i1 == 0 ? 0 : i1 == 1 ? 1 : i1 == 2 ? 2 : i1 == 3 ? 3 : i1 == 4 ? 4 : i1 == 5 ? 17 : i1 == 6 ? 1022 : i1 == 7 ? 1023 : 5;
                // few spikes for the long delays: only neuron 5 is active, and it calms down
                if (d0 > 4) for (i0 = 0; i0 < N; i0++) if (i0 != 5) st_wr(i0, 4, 0);
                if (d0 > 1000) reg_wr(9, 60000);
                syn_wr(5, 0, 2, 1, 1, 100); syn_wr(5, 1, 7, 0, 1, 90);
                reg_wr(12, 2 * M + 1);                 // a target: its V is constant until the first arrival
                reg_wr(13, d0);
                run(d0 > 1000 ? 2200 : 60);
                if (d0 > 4) covered(h_at[step] - h_at[step - p[13]] < h_at[step], "spikes delivered after a long delay");
                settle; rd_all;
                reg_wr(13, d0 + 1); run(d0 > 1000 ? 5 : 30); settle; rd_all;
            end
            note("delays done");
            // full FIFO: all spike every other step and stay in it for 9 steps; a write of D clears the flag
            do_reset(1); small_net; reg_wr(13, 9);
            c0 = n_drop; run(40); settle; rd_all;
            covered(n_drop > c0 && m_ovf, "spikes lost at a full FIFO");
            reg_wr(13, 2); run(3); settle;
            covered(!m_ovf, "overflow cleared");
            // exactly full and nothing lost
            do_reset(1); small_net; for (i0 = 0; i0 < M; i0++) all_wr(i0, 0, -1000);
            c0 = n_drop; run(20); settle; rd_all;
            covered(n_drop == c0 && h_at[1] == N, "FIFO exactly full");
        end
    endtask

    // ------------------------------------------------------------------ env p
    // Neuron i gets a constant current of i uA/cm2, except 1 and 3, which only receive spikes of others.
    real    fx [4][N], fg [2][N], fi [N], fv, fa, fb, vref [6100], tol, dmax, isi;
    int     fsp [N][64], fn [N], dsp [N][64], dn [N], tp, fq, lo [N][64], hi [N][64];
    localparam int NST = SCEN == 6 ? 500 : 6000, NPR = SCEN == 6 ? 1 : 3, DLY = SCEN == 6 ? 20 : 100;     // steps, runs, delay
    task scen_p;
        int t, i, g, pr;
        logic [NW+28:0] ev;
        int n_wide;
        real cur;
        begin
            n_wide = 0;
            do_reset(2);
            if (SCEN == 6) direct_hh; else load_hh;
            for (i = 0; i < N; i++) begin fi[i] = (i == 1 || i == 3) ? 0.0 : i; dn[i] = 0; end
            syn_wr(10, 0, 0, 1, 0, 300);               // neuron 10 excites neuron 1 (lane 0, slot 1)
            syn_wr(20, 0, 1, 1, 0, 300); syn_wr(10, 0, 1, 1, 1, 500);     // neuron 3: excited by 20, inhibited by 10
            for (tp = 0; tp < NPR; tp++) begin
                // three runs with different probes: 10 (constant current), 1 and 3 (synaptic input)
                pr = SCEN == 6 ? 1 : tp == 0 ? 10 : tp == 1 ? 1 : 3;
                reg_wr(12, pr); reg_wr(13, DLY);       // delay 1 ms (0.2 ms in the short form)
                for (i = 0; i < M; i++) rest(i);
                for (i = 0; i < N; i++) st_wr(i, 6, $rtoi(fi[i] * 1024.0));
                settle; n_end = 0;
                run(NST);
                if (tp == 0) begin                     // spike times (the design is compared with this list beat by beat)
                    t = 0;
                    for (i = 0; i < expq.size(); i++) begin
                        ev = expq[i];
                        if (ev[NW+28]) t = t + 1;
                        else begin g = ev[NW+27:27]; if (dn[g] < 64) dsp[g][dn[g]] = t; dn[g] = dn[g] + 1; end
                    end
                end
                settle;
                // the same in double precision; also with all currents 0.005 uA/cm2 lower and higher, which shows how
                // sensitive each spike time is (close to the firing threshold, at 6 uA/cm2, 0.001 shifts it by 2 steps)
                for (fq = 2; fq >= 0; fq--) begin
                for (i = 0; i < N; i++) begin
                    fx[0][i] = -65.0; fx[1][i] = 888000 / 16777216.0; fx[2][i] = 10001000 / 16777216.0; fx[3][i] = 5330000 / 16777216.0;
                    fg[0][i] = 0; fg[1][i] = 0; fn[i] = 0;
                end
                for (t = 0; t < NST; t++) begin
                    // arrivals from the reference's own spikes
                    for (i = 0; i < fn[10] && i < 64; i++) if (fsp[10][i] == t - DLY) begin
                        fg[0][1] = fg[0][1] + 300.0 / 1024.0; fg[1][3] = fg[1][3] + 500.0 / 1024.0; end
                    for (i = 0; i < fn[20] && i < 64; i++) if (fsp[20][i] == t - DLY) fg[0][3] = fg[0][3] + 300.0 / 1024.0;
                    for (i = 0; i < N; i++) begin
                        fv = fx[0][i];
                        cur = fi[i] + (fq == 1 ? -0.005 : fq == 2 ? 0.005 : 0.0) - 120.0 * fx[1][i] * fx[1][i] * fx[1][i] * fx[2][i] * (fv - 50.0)
                              - 36.0 * fx[3][i] * fx[3][i] * fx[3][i] * fx[3][i] * (fv + 77.0) - 0.3 * (fv + 54.387)
                              - fg[0][i] * fv - fg[1][i] * (fv + 80.0);
                        for (g = 0; g < 3; g++) begin
                            fa = alpha(g, fv); fb = beta(g, fv);
                            fx[1+g][i] = fa / (fa + fb) + (fx[1+g][i] - fa / (fa + fb)) * $exp(-DT * (fa + fb));
                        end
                        fg[0][i] = fg[0][i] * $exp(-DT / 5.0); fg[1][i] = fg[1][i] * $exp(-DT / 10.0);
                        fx[0][i] = fv + DT * cur;
                        if (fv < 0.0 && fx[0][i] >= 0.0) begin if (fn[i] < 64) fsp[i][fn[i]] = t; fn[i] = fn[i] + 1; end
                    end
                    vref[t] = fx[0][pr];
                end
                for (i = 0; i < N; i++) begin
                    checks = checks + 1;
                    if (dn[i] != fn[i]) err($sformatf("neuron %0d: %0d spikes, reference %0d", i, dn[i], fn[i]));
                    for (t = 0; t < fn[i] && t < 64; t++) begin
                        if (fq == 2 || fsp[i][t] < lo[i][t]) lo[i][t] = fsp[i][t];
                        if (fq == 2 || fsp[i][t] > hi[i][t]) hi[i][t] = fsp[i][t];
                    end
                end
                end
                // trace of the probed neuron: 0.2 mV plus the largest change over two steps
                dmax = 0;
                for (t = 2; t < NST - 2; t++) begin
                    tol = 0;
                    for (g = -2; g <= 2; g++) if ($abs(vref[t+g] - vref[t]) > tol) tol = $abs(vref[t+g] - vref[t]);
                    if ($abs(vtrace[t] - vref[t]) > dmax) dmax = $abs(vtrace[t] - vref[t]);
                    checks = checks + 1;
                    if (!($abs(vtrace[t] - vref[t]) <= 0.2 + tol)) err($sformatf("step %0d: V %f, reference %f", t, vtrace[t], vref[t]));
                end
                $display("env p: probe %0d, largest difference from the real-number reference %.3f mV, %0d spikes", pr, dmax, fn[pr]);
                covered(n_end == NST, "length of the trace");
            end
            for (i = 0; i < N; i++) begin
                for (t = 0; t < fn[i] && t < 64; t++) begin
                    checks = checks + 1;
                    if (dsp[i][t] < lo[i][t] - 2 || dsp[i][t] > hi[i][t] + 2)
                        err($sformatf("neuron %0d spike %0d in step %0d, reference %0d..%0d", i, t, dsp[i][t], lo[i][t], hi[i][t]));
                    if (hi[i][t] - lo[i][t] > 4) n_wide = n_wide + 1;
                end
            end
            $display("env p: %0d spikes with a reference window wider than 4 steps", n_wide);
            covered(n_wide <= 2, "narrow reference windows");
            // textbook figures: silent without current, about 68 Hz at 10 uA/cm2
            if (SCEN == 6) begin
                $display("short p: spikes of neurons 0, 1, 3, 10, 31: %0d %0d %0d %0d %0d", dn[0], dn[1], dn[3], dn[10], dn[31]);
                $display("short p: first spikes in steps %0d %0d %0d %0d", dsp[1][0], dsp[3][0], dsp[10][0], dsp[31][0]);
                if (dn[0] != 0) err("spikes without input");
                covered(dn[1] > 0 && dn[10] > 0 && dn[31] > 0, "firing by current and by synapses");
            end else begin
            isi = (dsp[10][dn[10]-1] - dsp[10][1]) * DT / (dn[10] - 2);
            $display("env p: 10 uA/cm2: %0d spikes, period %.2f ms; 31 uA/cm2: %0d spikes; neurons 1 and 3: %0d and %0d", dn[10], isi, dn[31], dn[1], dn[3]);
            if (dn[0] != 0) err("spikes without input");
            if (!(isi > 14.2 && isi < 15.1)) err("firing rate at 10 uA/cm2");
            covered(dn[1] > 1 && dn[31] > dn[10], "synaptic firing, rate rises with the current");
            end
        end
    endtask

    // ------------------------------------------------------------------ env d
    task scen_d;
        begin
            do_reset(1);
            c0 = cyc;
            rd(N - 1, 0);
            covered(cyc - c0 >= N * K && cyc - c0 < N * K + 40, "clearing time");
            load_hh;
            for (i0 = 0; i0 < M; i0++) begin
                rest(i0); all_wr(i0, 0, (i0 % 5 == 0 ? -1 : -50 - i0 % 30) * 64'sd131072); all_wr(i0, 1, i0 * 60000);
            end
            for (i0 = 0; i0 < 400; i0++) begin i1 = rnd(N); st_wr(i1, 0, (rnd(110) - 90) * 64'sd131072); st_wr(i1, 6, pick(18, 1)); end
            note("tables and states loaded");
            // synapses of sources in all lanes that spike early, and of the last neuron
            for (i0 = 0; i0 < 6000; i0++) syn_wr(rnd(LANES) * M + rnd(M / 5) * 5, rnd(K), rnd(LANES), rnd(M), rnd(2), 1 + rnd(511));
            st_wr(N - 1, 0, -1000); st_wr(N - 1, 6, 131071);
            for (i0 = 0; i0 < LANES; i0++) syn_wr(N - 1, K - 1, i0, M - 1 - i0, 0, 511);
            // probed neurons N - 1 and 0: every bit of the id as 1 and as 0. Their V differs from that of their neighbours
            st_wr(0, 6, 60000);
            reg_wr(12, N - 1); run(3);
            reg_wr(12, 0); run(3); settle;
            for (i0 = 0; i0 < LANES; i0++) rd(i0 * M + M - 1 - i0, 4);
            for (i0 = 0; i0 < 600; i0++) rd(rnd(N), rnd(7));
            covered(h_at[4] > 200, "spikes delivered at the default size");
        end
    endtask

    // ------------------------------------------------------------------ short regression
    // Tables in place without the port, and what the default size needs besides: see scen_sd.
    event put_tables, skip_clear;
    generate
        if (SCEN >= 4) begin : g_direct
            for (genvar l = 0; l < LANES; l++) begin : g_l
                for (genvar t = 0; t < 6; t++) begin : g_t
                    always @(put_tables) for (int i = 0; i < 1024; i++)
                        dut.g_lane[l].u_lane.g_tb[t].u_tb.u_mem.mem[i] = {24'(tb_b[t][i]), 20'(tb_s[t][i])};
                end
                if (SCEN == 7) begin : g_syn
                    always @(skip_clear) for (int i = M; i < N * K - 64; i++) dut.g_lane[l].u_lane.u_syn.mem[i] = '0;
                end
            end
        end
    endgenerate
    task direct_hh;
        int t, i;
        begin
            rd(N - 1, 0);                              // the clearing has ended
            for (t = 0; t < 6; t++) for (i = 0; i < 1024; i++) begin
                tb_b[t][i] = hhtab(t, i); tb_s[t][i] = hhtab(t, i + 1) - hhtab(t, i);
            end
            #1 ->put_tables; @(posedge clk);
        end
    endtask

    // 16 x 16, 4 entries: the content of env a with few repetitions
    task scen_sa;
        begin
            do_reset(3);
            c0 = cyc;
            rd(N - 1, 6);
            covered(cyc - c0 >= N * K && cyc - c0 < N * K + 40, "clearing time");
            rd(0, 0);
            direct_hh;
            for (i0 = 0; i0 < M; i0++) rest(i0);
            for (i0 = 0; i0 < N; i0++) begin
                st_wr(i0, 0, (rnd(110) - 90) * 64'sd131072 + rnd(131072));
                if (i0 % 4 == 0) st_wr(i0, 6, rnd(20 * 1024));
            end
            some_net(1200, 60);
            reg_wr(12, 5);
            run(1); run(14); srdy = 30; run(6); settle; rd_v(40); rd_rand(40);
            reg_wr(13, 9); run(14); settle; rd_rand(40);
            srdy = 100;
            reg_wr(11, 67108863); run(2); settle; t_max = 0; t_end = cyc; run(4); settle;
            covered(t_max <= M + 34, $sformatf("step time, %0d clocks", t_max));
            reg_wr(11, 0);
            note("usual model done");
            // table words through the port, with both ends of every table
            for (i0 = 0; i0 < 700; i0++) tab_wr(i0 % 6, i0 < 6 ? 0 : i0 < 12 ? 1023 : rnd(1024), i0 < 12 ? 16777215 : pick(24, 0), i0 < 12 ? 1000 : pick(20, 1));
            for (i1 = 0; i1 < 3; i1++) begin           // random parameters and states
                srdy = i1 == 0 ? 100 : i1 == 1 ? 50 : 15;
                cgap = i1 == 2 ? 5 : 0;
                if (i1 == 2) some_net(600, 511);
                rnd_regs(i1 % 2);
                i2 = rnd(4);                           // one slot in four
                for (i0 = i2; i0 < N; i0 = i0 + 4) for (d0 = 0; d0 < 7; d0++)
                    st_wr(i0, d0, d0 == 0 ? (rnd(4) == 0 ? pick(27, 1) : (rnd(200) - 100) * 64'sd131072 + rnd(131072))
                                  : d0 == 6 ? pick(18, 1) : d0 < 4 ? pick(24, 0) : pick(26, 0) >>> (rnd(2) * 6));
                if (i1 == 1) reg_wr(13, 3);
                run(1); settle;
                for (i0 = i2; i0 < N; i0 = i0 + 4) rd(i0, i0 % 3 == 0 ? 1 + rnd(3) : 0);
                run(3); settle; rd_v(20); rd_rand(20);
                put(1, 5 + rnd(3), rnd(1 << 24), {$random(seed), $random(seed)});
                put(1, 0, 15, $random(seed)); put(1, 1, (6 + rnd(2)) * 1024 + rnd(1024), {$random(seed), $random(seed)});
                put(1, 2 + rnd(2), rnd(N) * 8 + 7, $random(seed)); put(1, 0, 14, 0);
                rd(rnd(N), 7);
            end
            note("random runs done");
            cgap = 0; srdy = 100;
            // arrival sums of 2^18 + 4, as in env a: gi of lane 3 and ge of lane 5; every spike has K entries to deliver
            for (i0 = 0; i0 < N; i0++) for (i2 = 0; i2 < K; i2++) begin
                i1 = (N - 1 - i0) * K + i2;
                syn_wr(i0, i2, 3, M - 1, 1, i1 < 513 ? 511 : i1 == 513 ? 5 : 0);
                syn_wr(i0, i2, 5, M - 1, 0, i1 < 513 ? 511 : i1 == 513 ? 5 : 0);
            end
            // Lane 7: sums below the limit, an entry in every clock for the same target. Lane 9: conductance at its limit plus arrivals, a
            // sum between 2^27 and 2^27 + 2^26.
            for (i0 = 0; i0 < 33; i0++) for (i2 = 0; i2 < K; i2++) begin
                syn_wr(i0, i2, 7, M - 1, 1, 1 + i0); syn_wr(i0, i2, 9, M - 1, 0, 511);
            end
            // the unused spaces do not write entries (these would add to the sum in lane 7)
            for (i1 = 5; i1 < 8; i1++) put(1, i1, (N - i1) * K, ((M - 1) <<< 10) | (1 <<< 9) | 100);
            flipflop;
            for (i0 = 0; i0 < M; i0++) all_wr(i0, 0, -1000);
            st_wr(5 * M + M - 1, 4, 0);
            reg_wr(13, 2);
            c0 = n_sat; settle; t_end = cyc; t_max = 0; run(3); settle; rd_v(20);
            rd(3 * M + M - 1, 5); rd(5 * M + M - 1, 4); rd(7 * M + M - 1, 5); rd(9 * M + M - 1, 4);
            covered(n_sat == c0 + 2 && sv[5][3 * M + M - 1] == 67108863 && sv[4][5 * M + M - 1] == 67108863, "arrival sum just over its limit");
            covered(t_max > N * K && t_max <= N * K + 34, $sformatf("step time with deliveries, %0d clocks", t_max));
            note("arrival limits done");
            // full scale of the currents as in env a, 6 of the 32 sign patterns, one neuron per combination. VT at the upper limit of V
            // in every other one: V reaches it exactly
            reg_wr(0, 262143); reg_wr(1, 262143); reg_wr(9, 0); reg_wr(10, 0);
            for (i1 = 0; i1 < 6; i1++) begin
                d0 = i1 == 0 ? 0 : i1 == 1 ? 31 : i1 == 2 ? 9 : i1 == 3 ? 22 : i1 == 4 ? 5 : 26;
                for (i0 = 0; i0 < 5; i0++) reg_wr(3 + i0, d0[i0] ? 131071 : -131072);
                reg_wr(2, d0[0] ^ d0[3] ? 262143 : 0);
                reg_wr(8, d0 % 4 == 3 ? 262143 : 1 + rnd(1000));
                reg_wr(11, i1 % 2 == 0 ? 0 : 67108863);
                for (i0 = 0; i0 < 64; i0++) begin
                    st_wr(i0, 0, i0[0] ? 67108863 - 1 - rnd(3) : -67108864 + rnd(3));
                    st_wr(i0, 1, i0[1] ? 16777215 : 0); st_wr(i0, 2, 16777215); st_wr(i0, 3, i0[2] ? 16777215 : 0);
                    st_wr(i0, 4, i0[3] ? 67108863 : 0); st_wr(i0, 5, i0[4] ? 67108863 : 0);
                    st_wr(i0, 6, i0[5] ? 131071 : -131072);
                end
                reg_wr(13, 2); run(1); settle;
                for (i0 = 0; i0 < 64; i0++) rd(i0, 0);
            end
            covered(n_isat > 0 && n_vsat > 0 && n_gsat > 0, "limits of I, V and g");
            covered(n_busy_wr > 100, "host commands during a run");
            note("extremes done");
            // reset with tables and synapses loaded and the clearing counter in its middle; then nothing is loaded but the states
            some_net(600, 300);
            reg_wr(12, 5); reg_wr(13, 3); flipflop; run(3); settle;
            covered(c_ready, "idle before the reset");
            rst <= 1; chk_on = 0; c_valid <= 1; c_we <= 1; c_space <= 0; c_addr <= 12; c_data <= 44'd23;
            @(posedge clk);
            rst <= 0; c_valid <= 0; m_reset; st_acc <= 0; st_fin = 0; chk_on = 1;
            flipflop; run(4); settle; rd_v(40); rd_rand(60);
        end
    endtask

    // 16 x 2, 2 entries: the content of env b
    task scen_sb;
        begin
            do_reset(2);
            aimed_resets;
            for (c0 = 0; c0 < 2; c0++) begin           // delays 0 and 1 (act as 2), then 3 with spikes under way; delay 1023
                do_reset(1);
                small_net;
                syn_wr(5, 0, 2, 1, 1, 100); syn_wr(5, 1, 7, 0, 1, 90);
                reg_wr(12, 2 * M + 1);
                if (c0 == 0) begin
                    reg_wr(13, 0); run(8); settle; rd_v(10); for (i0 = 0; i0 < N; i0++) rd(i0, 5);
                    reg_wr(13, 1); run(6); settle; for (i0 = 0; i0 < N; i0++) rd(i0, 5);
                    reg_wr(13, 3); run(8); settle;
                end else begin
                    // Only neuron 5 spikes. 1000 steps are left out after the first five: the step counters of design and model move on
                    // by 1000 steps without spikes.
                    for (i0 = 0; i0 < N; i0++) if (i0 != 5) st_wr(i0, 4, 0);
                    reg_wr(9, 60000); reg_wr(13, 1023);
                    run(5); settle;
                    #1;
                    for (i0 = 0; i0 < 1000; i0++) begin
                        dut.u_cnt.mem[10'(dut.n_wp + i0)] = '0; step = step + 1; h_at[step] = h_at[step - 1];
                    end
                    dut.n_wp = dut.n_wp + 10'd1000; dut.n_lvl = dut.n_lvl + 10'd1000;
                    run(30);
                    covered(h_at[step + 1 - 1023] > 1, "spikes delivered after the longest delay");
                    settle;
                end
                rd_v(10); for (i0 = 0; i0 < N; i0++) rd(i0, 5);
            end
            note("delays done");
            do_reset(1); small_net; reg_wr(13, 9);
            c0 = n_drop; run(14); settle; rd_v(10); for (i0 = 0; i0 < N; i0++) rd(i0, 5);
            covered(n_drop > c0 && m_ovf, "spikes lost at a full FIFO");
            reg_wr(13, 2); run(3); settle;
            covered(!m_ovf, "overflow cleared");
            do_reset(1); small_net; for (i0 = 0; i0 < M; i0++) all_wr(i0, 0, -1000);
            c0 = n_drop; run(6); settle; rd_v(10); for (i0 = 0; i0 < N; i0++) rd(i0, 5);
            covered(n_drop == c0 && h_at[1] == N, "FIFO exactly full");
        end
    endtask

    // Default size. The clearing sweep covers all state words and the first and last synapse words; the bench clears the synapse words
    // between and moves the counter on. The tables are placed in the memories directly.
    int tgt [36];                                      // targets of random synapses: {neuron, field}
    task scen_sd;
        begin
            do_reset(1);
            repeat (M + 4) @(posedge clk);
            #1 covered(dut.clr_a > M && !c_ready, "clearing");
            ->skip_clear; #0 dut.clr_a = N * K - 64;
            direct_hh;
            // slots 0 and 255 of all lanes spike in the first step; V, m, h, n of the others start at 0 but for some random neurons
            for (i0 = 0; i0 < M; i0 = i0 + M - 1) begin
                rest(i0); all_wr(i0, 0, -131072); all_wr(i0, 1, 16000000); all_wr(i0, 6, 50000);
            end
            repeat (40) begin i1 = rnd(N); st_wr(i1, 0, (rnd(60) - 90) * 64'sd131072); st_wr(i1, 6, pick(18, 1)); end
            note("states loaded");
            for (d0 = 0; d0 < 250; d0++) begin
                i0 = rnd(2); i1 = rnd(LANES); i2 = rnd(M); tgt[d0 % 36] = (i1 * M + i2) * 8 + 4 + i0;
                syn_wr(rnd(LANES) * M + rnd(2) * (M - 1), rnd(K), i1, i2, i0, 1 + rnd(511));
            end
            for (i0 = 0; i0 < LANES; i0++) syn_wr(N - 1, K - 1, i0, M - 1 - i0, 0, 511);
            // The queue of spikes and that of the collector start just before the end of their memories, so that all address bits change.
            #1 dut.h_wp = NW'(N - 100); dut.h_rp = NW'(N - 100); dut.f_wp = (LOGM+1)'(M - 1); dut.f_rp = (LOGM+1)'(M - 1);
            // probed neurons N - 1 and 0: every bit of the id as 1 and as 0. Both differ from the same slot of the other lanes
            st_wr(N - 1, 6, 60000); st_wr(0, 6, 60000);
            reg_wr(12, N - 1); run(1);
            reg_wr(12, 0); run(2); settle;
            for (i0 = rnd(4); i0 < LANES; i0 = i0 + 4) rd(i0 * M + M - 1 - i0, 4);
            for (i0 = 0; i0 < 36; i0++) rd(tgt[i0] / 8, tgt[i0] % 8);      // targets of spikes of all lanes
            rd_rand(6);
            covered(h_at[1] >= 2 * LANES, "spikes delivered at the default size");
        end
    endtask

    initial begin
        rst = 1; c_valid = 0; c_we = 0; c_space = 0; c_addr = 0; c_data = 0; r_ready = 0; s_ready = 0;
        #1;
        case (SCEN) 0: scen_a; 1: scen_b; 2, 6: scen_p; 3: scen_d; 4: scen_sa; 5: scen_sb; default: scen_sd; endcase
        $display("env %0d: %0d cycles, %0d checks, %0d beats, spikes lost %0d, limited: arrivals %0d g %0d I %0d V %0d, errors %0d",
                 SCEN, cyc, checks, n_beats, n_drop, n_sat, n_gsat, n_isat, n_vsat, errors);
        finished = 1;
    end
endmodule

module tb_hh_neurons;
    parameter int SEED = 0;                            // changes all random stimulus
    parameter int ENVS = 240;                          // bits 0..3: a, b, p, d; 4..7: their short forms
    logic       clk = 0;
    logic [7:0] fin;
    int         er [8], total;
    always #5 clk = !clk;
    assign total = er[0] + er[1] + er[2] + er[3] + er[4] + er[5] + er[6] + er[7];
    if (ENVS & 1) begin : a
        hh_env #(.LOGL(4), .LOGM(4), .LOGK(2), .SCEN(0), .SEED(SEED)) e (.clk(clk && !fin[0]), .finished(fin[0]), .errors(er[0]));
    end else begin : a
        assign fin[0] = 1; assign er[0] = 0;
    end
    if (ENVS & 2) begin : b
        hh_env #(.LOGL(4), .LOGM(1), .LOGK(1), .SCEN(1), .SEED(SEED)) e (.clk(clk && !fin[1]), .finished(fin[1]), .errors(er[1]));
    end else begin : b
        assign fin[1] = 1; assign er[1] = 0;
    end
    if (ENVS & 4) begin : p
        hh_env #(.LOGL(4), .LOGM(1), .LOGK(1), .SCEN(2), .SEED(SEED)) e (.clk(clk && !fin[2]), .finished(fin[2]), .errors(er[2]));
    end else begin : p
        assign fin[2] = 1; assign er[2] = 0;
    end
    if (ENVS & 8) begin : d
        hh_env #(.LOGL(7), .LOGM(8), .LOGK(1), .SCEN(3), .SEED(SEED)) e (.clk(clk && !fin[3]), .finished(fin[3]), .errors(er[3]));
    end else begin : d
        assign fin[3] = 1; assign er[3] = 0;
    end
    if (ENVS & 16) begin : sa
        hh_env #(.LOGL(4), .LOGM(4), .LOGK(2), .SCEN(4), .SEED(SEED)) e (.clk(clk && !fin[4]), .finished(fin[4]), .errors(er[4]));
    end else begin : sa
        assign fin[4] = 1; assign er[4] = 0;
    end
    if (ENVS & 32) begin : sb
        hh_env #(.LOGL(4), .LOGM(1), .LOGK(1), .SCEN(5), .SEED(SEED)) e (.clk(clk && !fin[5]), .finished(fin[5]), .errors(er[5]));
    end else begin : sb
        assign fin[5] = 1; assign er[5] = 0;
    end
    if (ENVS & 64) begin : sp
        hh_env #(.LOGL(4), .LOGM(1), .LOGK(1), .SCEN(6), .SEED(SEED)) e (.clk(clk && !fin[6]), .finished(fin[6]), .errors(er[6]));
    end else begin : sp
        assign fin[6] = 1; assign er[6] = 0;
    end
    if (ENVS & 128) begin : sd
        hh_env #(.LOGL(7), .LOGM(8), .LOGK(1), .SCEN(7), .SEED(SEED)) e (.clk(clk && !fin[7]), .finished(fin[7]), .errors(er[7]));
    end else begin : sd
        assign fin[7] = 1; assign er[7] = 0;
    end
    initial begin
        #2;
        wait (&fin);
        if (total != 0) $display("FAIL %0d errors", total);
        else if (ENVS == 240) $display("PASS short regression");
        else if (ENVS == 15) $display("PASS full suite");
        else $display("partial run");
        $finish;
    end
    initial begin
        #100000000;
        $display("FAIL timeout (finished sd sp sb sa d p b a = %b)", fin);
        $finish;
    end
endmodule
