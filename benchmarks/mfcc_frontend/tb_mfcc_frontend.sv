// Self-checking testbench for mfcc_frontend. in.hex holds utterances, exp.hex the expected beats (gen_vectors.py):
// every coefficient must equal the integer model exactly and lie within the given tolerance of the double-precision
// evaluation of the defining formulas. scripts/sim.sh mfcc_frontend runs the sampled reset sweep.
// For every reset offset, run from this benchmark directory:
//   iverilog -g2012 -s tb_mfcc_frontend -Ptb_mfcc_frontend.FULL_RESET_SWEEP=1 -o /tmp/mfcc-full.vvp tb_mfcc_frontend.sv mfcc_frontend.sv
//   timeout 3600 vvp -n /tmp/mfcc-full.vvp
`timescale 1ns/1ps
module tb_mfcc_frontend;
    parameter int PARTS = 15;                    // bit per part of the test, for partial runs
    parameter bit FULL_RESET_SWEEP = 0;
    localparam int NI = 65536, NE = 4096;

    logic               clk = 0, rst = 1;
    logic               in_valid = 0, in_ready, in_last = 0;
    logic signed [15:0] in_data = 0;
    logic               out_valid, out_ready = 0, out_end;
    logic [3:0]         out_idx;
    logic signed [23:0] out_data;
    mfcc_frontend dut (.*);
    always #5 clk = !clk;

    logic [17:0] vi [NI];
    logic [65:0] ve [NE];
    int          ni, ne, nu;                     // samples, beats, utterances
    int          us [256], ue [257];             // first sample and first beat of each utterance
    int          errors = 0, checks = 0, cyc = 0;
    task err(input string s);
        begin
            errors++;
            if (errors <= 20) $display("ERROR cycle %0d: %s", cyc, s);
            if (errors == 100) begin $display("FAIL, stopped at 100 errors"); $finish; end
        end
    endtask

    // ------------------------------------------------------------------ driver: samples si .. se-1
    int   si, se, gap;                           // gap: percentage of clocks without a sample
    int   seed = 1;
    logic feed = 0;
    always @(posedge clk) begin
        cyc <= cyc + 1;
        if (in_valid && in_ready && !rst) begin si = si + 1; in_valid <= 0; end
        if (feed && si < se && (!in_valid || in_ready) && $unsigned($random(seed)) % 100 >= gap) begin
            in_valid <= 1; in_data <= vi[si][15:0]; in_last <= vi[si][16];
        end else if (!in_valid || in_ready) begin
            in_valid <= 0; in_data <= $random(seed); in_last <= $random(seed);
        end
    end

    // ------------------------------------------------------------------ monitor
    int          ei, stall, blk;                 // next expected beat; output: percentage of stalls, clocks per beat
    logic        block = 0, on = 0, held = 0;
    logic [28:0] was;
    logic        new_end;                        // an end beat appears; one that waits may be that of the utterance before
    assign new_end = out_valid && out_end && !held;
    logic [23:0] more = 0;                       // frames added to the counter of the design (test of its upper bits)
    logic [23:0] xd;
    assign xd = ve[ei][47:24] + (ve[ei][64] ? more : 24'd0);
    int          t_beat = 0, period = 0, t_acc = 0, latency = 0, n_acc = 0, bcyc = 0;
    logic        f_beat = 0;                     // a frame of this utterance came before
    logic        closed = 0;                     // last sample accepted, end beat not yet out
    always @(posedge clk) begin
        out_ready <= !block && $unsigned($random(seed)) % 100 >= stall && (blk == 0 || cyc % blk == 0);
        held <= out_valid && !out_ready && !rst; was <= {out_end, out_idx, out_data};
        if (rst) begin closed <= 0; n_acc <= 0; f_beat <= 0; end
        else if (on) begin
            if (^{in_ready, out_valid} === 1'bx) err("control output is X");
            if (held && (!out_valid || {out_end, out_idx, out_data} !== was)) err("beat changed while waiting");
            if (closed && !new_end && in_ready) err("in_ready high before the end beat");
            if (!closed && n_acc < 1024 && !in_ready) err("in_ready low with room in the buffer");
            if (in_valid && in_ready) begin
                n_acc <= in_last ? 0 : n_acc + 1; t_acc <= cyc;
                if (in_last) closed <= 1;
            end
            if (closed && new_end) closed <= in_valid && in_ready && in_last;
            if (out_valid && out_ready) begin
                checks++;
                if (ei >= ne || ei >= ue[nu]) err("beat too many");
                else begin
                    if ({out_end, out_idx} !== ve[ei][64:60] || out_data !== $signed(xd))
                        err($sformatf("beat %0d: end %b idx %0d data %0d, expected end %b idx %0d data %0d", ei, out_end, out_idx,
                                      out_data, ve[ei][64], ve[ei][63:60], $signed(xd)));
                    if (!out_end && !(out_data - $signed(ve[ei][23:0]) <= $signed({1'b0, ve[ei][59:48]})
                                      && $signed(ve[ei][23:0]) - out_data <= $signed({1'b0, ve[ei][59:48]})))
                        err($sformatf("beat %0d: data %0d, reference %0d +- %0d", ei, out_data, $signed(ve[ei][23:0]), ve[ei][59:48]));
                    ei = ei + 1;
                end
                if (out_end) f_beat <= 0;
                if (!out_end && out_idx == 0) begin
                    if (f_beat && cyc - t_beat > period) period <= cyc - t_beat;
                    f_beat <= 1;
                    t_beat <= cyc; latency <= cyc - t_acc;
                end
            end
        end
    end

    // utterances u0 .. u1-1, complete; waits for all beats
    task run(input int u0, input int u1, input int g, input int s, input int b);
        int t;
        begin
            si = us[u0]; se = us[u1]; ei = ue[u0]; gap = g; stall = s; blk = b; feed = 1; on = 1; t = 0;
            while ((si < se || ei < ue[u1]) && t < 600000) begin @(posedge clk); t++; end
            repeat (3) @(posedge clk);
            if (si != se || ei != ue[u1]) err($sformatf("timeout: sample %0d of %0d, beat %0d of %0d", si, se, ei, ue[u1]));
            feed = 0;
        end
    endtask
    // One-clock reset with a sample offered in the same clock, which must not be taken. n even: it is the first sample of
    // utterance u and stays valid until it is taken after the reset; n odd: another one that is withdrawn.
    task reset1(input int n, input int u);
        begin
            #1 rst = 1; on = 0; feed = 0; si = us[u]; se = si;
            in_valid = 1; in_data = n % 2 == 0 ? vi[us[u]][15:0] : 16'sd30000; in_last = n % 4 == 3;
            @(posedge clk); #1;
            rst = 0; on = 1; in_valid = n % 2 == 0; in_data = vi[us[u]][15:0]; in_last = 0;
        end
    endtask

    int d, n;
    int reset_edges = 0, both_active = 0, stalled_resets = 0, last_resets = 0, frame_wraps = 0;
    bit [4:0] front_states = 0;
    bit [2:0] back_states = 0;
    bit [7:0] fft_stages = 0;
    always @(posedge clk) begin
        if (rst && cyc > 0) begin
            reset_edges++;
            front_states[dut.fst] = 1;
            back_states[dut.bst] = 1;
            if (dut.fst == dut.F_FFT) fft_stages[dut.stage] = 1;
            if (dut.fst != dut.F_IDLE && dut.bst != dut.B_IDLE) both_active++;
            if (out_valid && !out_ready) stalled_resets++;
            if (in_valid && in_last) last_resets++;
        end
        if (!rst && dut.release_hop && (&dut.frames)) frame_wraps++;
    end
    initial begin
        $readmemh("in.hex", vi); $readmemh("exp.hex", ve);
        nu = 0; us[0] = 0; ue[0] = 0;
        ni = 0; while (ni < NI - 1 && vi[ni][17] === 1'b0) begin if (vi[ni][16]) begin nu++; us[nu] = ni + 1; end ni++; end
        n = 0; ne = 0; while (ne < NE - 1 && ve[ne][65] === 1'b0) begin if (ve[ne][64]) begin n++; ue[n] = ne + 1; end ne++; end
        if (vi[ni] !== {1'b1, 17'(ni)} || ve[ne] !== {2'b10, 64'(ne)} || n != nu || nu != 74 || ni != 43599 || ne != 2154) begin
            $display("FAIL vector files damaged"); $finish;
        end
        gap = 0; stall = 0; blk = 0; si = 0; se = 0; ei = 0;
        @(posedge clk); #1; rst = 0; on = 1;                    // one clock of reset from power-up
        if (PARTS & 1) begin
            run(3, 4, 0, 0, 0);                                 // a single frame
            $display("latency from the last sample to the first beat: %0d clocks", latency);
            if (latency != 2152) err("latency");
            period = 0; run(0, 1, 0, 0, 0);                     // long utterance at full speed
            $display("longest time between two frames at full speed: %0d clocks", period);
            if (period > 1856) err($sformatf("%0d clocks between frames", period));
        end
        if (PARTS & 2) begin
            run(0, nu, 0, 0, 0);
            run(0, nu, 30, 50, 0);
            run(0, nu, 0, 0, 130);                              // output slower than the design for some frames, then more so
            run(0, 9, 5, 0, 171);
            run(0, 9, 95, 0, 0);                                // samples slower than the design
        end
        if (PARTS & 4) begin
            // output blocked: one frame in the DCT, one waiting behind the split, 1024 samples in the buffer
            block = 1; si = us[0]; se = us[1]; ei = ue[0]; gap = 0; stall = 0; blk = 0; feed = 1;
            repeat (12000) @(posedge clk);
            checks++;
            if (si - us[0] != 1024 + 2 * 160 || in_ready) err($sformatf("%0d samples taken with the output blocked", si - us[0]));
            block = 0; run_rest(1);
            // frame counter: the idle design is given a start value with which 23 frames lead across 2^23
            #1 more = 24'h7ffff0; dut.frames = more;
            run(0, 1, 0, 0, 0);
            #1 more = 24'hfffff0; dut.frames = more;            // same 23 frames now wrap to seven
            run(0, 1, 0, 0, 0);
            if (frame_wraps != 1) err("frame counter wrap coverage");
            #1 more = 0;
            run(3, 4, 0, 0, 0);
        end
        if (PARTS & 8) begin
            // One-clock resets during steady operation, at the start of an
            // utterance, and around its end; each is followed at once by a complete utterance of 400 or 559 samples: one
            // frame, which a sample count one too low (400) or one too high (559) after the reset would change
            // Exercise the split-to-mel handoff, including a blocked handoff.
            for (d = 2252; d <= 2259; d++) sweep(11, d, 0);
            sweep(11, 4300, 1);
            for (d = 0; d < 1900; d += FULL_RESET_SWEEP ? 1 : 31) sweep(11, 2300 + d, 0);
            for (d = 0; d < 440; d += FULL_RESET_SWEEP ? 3 : 13) sweep(11, d, 0);
            for (d = 0; d < 700; d += FULL_RESET_SWEEP ? 7 : 23) sweep(11, 9800 + d, 0);
            for (d = 0; d < 16; d++) begin sweep(1, d, 0); sweep(1, d, 1); end
            for (d = 0; d < 40; d++) sweep(3, 2500 + 10 * d, 1);
            $display("reset edges %0d, both active %0d, front %b, back %b, FFT %b, waiting output %0d, last sample %0d",
                     reset_edges, both_active, front_states, back_states, fft_stages, stalled_resets, last_resets);
            if (reset_edges != (FULL_RESET_SWEEP ? 2228 : 208) || !(&front_states) || !(&back_states) ||
                !(&fft_stages) || both_active == 0 || stalled_resets == 0 || last_resets == 0) err("reset coverage");
        end
        $display("%0d utterances, %0d checks, %0d cycles, %0d errors", nu, checks, cyc, errors);
        if (PARTS != 15) $display("partial run"); else if (errors == 0) $display("PASS"); else $display("FAIL");
        $finish;
    end
    task run_rest(input int u1);
        int t;
        begin
            t = 0; while ((si < se || ei < ue[u1]) && t < 600000) begin @(posedge clk); t++; end
            repeat (3) @(posedge clk);
            if (si != se || ei != ue[u1]) err("timeout after blocking");
            feed = 0;
        end
    endtask
    task sweep(input int u, input int wait_clocks, input logic b);
        begin
            block = b; si = us[u]; se = us[u+1]; ei = ue[u]; gap = 0; stall = 0; blk = 0; feed = 1; on = 1;
            repeat (wait_clocks) @(posedge clk);
            n = 3 + (wait_clocks / 4) % 2;
            reset1(wait_clocks, n); block = 0;
            run(n, n + 1, 0, 0, 0);
        end
    endtask
    initial begin #2000000000; $display("FAIL timeout"); $finish; end
endmodule
