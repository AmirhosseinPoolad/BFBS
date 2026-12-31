// =============================================================================
// tb_demo_grover.sv
// Self-contained RTL demo testbench for qstate_sim (Quantum State-Vector
// Simulator, N=6 qubits = 64 basis states, LP=2 banks).
//
// Executes a complete, authentic 6-qubit Grover's Quantum Search directly on
// the unmodified qstate_sim hardware:
//   - Secret marked state: TARGET = 42 (6'b101010)
//   - Stage 0: INIT |000000> -> H^6 uniform superposition (P = 1/64 = 1.56%)
//   - Stages 1..6 (optimal round(pi/4 * sqrt(64)) = 6 Grover iterations):
//       * Oracle: native multi-controlled Z gate (cmd_ctrl = 6'b011111,
//         cmd_index = 6'b101010, target = 5) flipping phase of |42> only
//       * Diffusion: H^6 -> X^6 -> C^5 Z on |111111> -> X^6 -> H^6
//       * Reads back all 64 complex amplitudes (re, im) via op=4 (READ)
//       * Verifies every amplitude against exact analytical Grover evolution
//   - Stage 7: Sequential hardware measurement (op=3 MEASURE) on all 6 qubits
//       with automatic hardware probability calculation & renormalization,
//       verifying collapse to |101010> (42) with ~99.66% peak probability!
//
// Outputs (written to current working directory, i.e. demos/qstate_sim/):
//   - grover_evolution.csv : (stage,label,state_idx,re,im,prob)
//   - grover_summary.csv   : (stage,label,target_prob,theory_prob,max_amp_err,norm_sum,measured_bits)
//
// Usage (from repo root):
//   iverilog -g2012 -o /tmp/demo_grover.vvp \
//     benchmarks/qstate_sim/qstate_sim.sv \
//     benchmarks/qstate_sim/tb_demo_grover.sv
//   mkdir -p demos/qstate_sim
//   (cd demos/qstate_sim && vvp -n /tmp/demo_grover.vvp)
// =============================================================================
`timescale 1ns/1ps

module tb_demo_grover;
    localparam int N      = 6;
    localparam int LP     = 2;
    localparam int S      = 1 << N;       // 64 basis states
    localparam int TARGET = 42;           // 6'b101010
    localparam int ROUNDS = 6;            // round(pi/4 * sqrt(64)) = 6
    localparam real PI    = 3.14159265358979323846;

    logic         clk = 1'b0;
    logic         rst = 1'b1;
    logic         cmd_valid = 1'b0, cmd_ready, rsp_valid, rsp_ready = 1'b0;
    logic         rsp_bit, rsp_err;
    logic [2:0]   cmd_op = '0;
    logic [4:0]   cmd_target = '0;
    logic [N-1:0] cmd_ctrl = '0, cmd_index = '0;
    logic [143:0] cmd_mat = '0;
    logic [23:0]  cmd_rand = '0;
    logic [25:0]  rsp_p0, rsp_p1;
    logic [49:0]  rsp_amp;

    always #5 clk = ~clk;

    qstate_sim #(.N(N), .LP(LP)) dut (.*);

    integer fd_evo, fd_sum;
    int errs = 0;
    int total_clocks = 0;
    int total_gates  = 0;

    // Fixed-point matrix helpers (Q2.16 signed, 18-bit)
    function automatic logic [17:0] cf(input real v);
        return 18'($rtoi(v * 65536.0 + (v < 0.0 ? -0.5 : 0.5)));
    endfunction

    function automatic logic [143:0] umat(input real a, input real p, input real l);
        return {
            cf($sin(p + l) * $cos(a)), cf($cos(p + l) * $cos(a)),
            cf($sin(p) * $sin(a)),     cf($cos(p) * $sin(a)),
            cf(-$sin(l) * $sin(a)),    cf(-$cos(l) * $sin(a)),
            cf(0.0),                   cf($cos(a))
        };
    endfunction

    function automatic logic [143:0] hmat();
        return umat(PI / 4.0, 0.0, PI);
    endfunction

    function automatic logic [143:0] xmat();
        return umat(PI / 2.0, 0.0, PI);
    endfunction

    function automatic logic [143:0] zmat();
        // diag(1, -1): u00 = +1, u01 = 0, u10 = 0, u11 = -1
        return {18'h00000, 18'h30000, 18'h00000, 18'h00000, 18'h00000, 18'h00000, 18'h00000, 18'h10000};
    endfunction

    // Send one command to qstate_sim and collect its response
    task automatic exec_cmd(
        input int            op,
        input int            t,
        input logic [N-1:0]  ctrl,
        input logic [N-1:0]  idx,
        input logic [143:0]  mat,
        input logic [23:0]   rnd,
        output logic         o_bit,
        output logic         o_err,
        output logic [25:0]  o_p0,
        output logic [25:0]  o_p1,
        output logic [49:0]  o_amp
    );
        int cyc;
        begin
            while (!cmd_ready) @(negedge clk);
            cmd_valid  = 1'b1;
            cmd_op     = 3'(op);
            cmd_target = 5'(t);
            cmd_ctrl   = ctrl;
            cmd_index  = idx;
            cmd_mat    = mat;
            cmd_rand   = rnd;
            @(negedge clk);
            cmd_valid  = 1'b0;

            cyc = 1;
            while (!rsp_valid) begin
                if (cyc > 5000) begin
                    $display("FAIL: qstate_sim command op=%0d timed out!", op);
                    errs++;
                    $finish;
                end
                @(negedge clk);
                cyc++;
            end
            total_clocks += cyc;
            if (op == 1) total_gates++;

            o_bit = rsp_bit;
            o_err = rsp_err;
            o_p0  = rsp_p0;
            o_p1  = rsp_p1;
            o_amp = rsp_amp;

            rsp_ready = 1'b1;
            @(negedge clk);
            rsp_ready = 1'b0;

            if (o_err) begin
                $display("FAIL: unexpected rsp_err on op=%0d target=%0d", op, t);
                errs++;
            end
        end
    endtask

    task automatic apply_gate(input int t, input logic [N-1:0] ctrl, input logic [N-1:0] idx, input logic [143:0] mat);
        logic b, e;
        logic [25:0] p0, p1;
        logic [49:0] amp;
        exec_cmd(1, t, ctrl, idx, mat, 24'd0, b, e, p0, p1, amp);
    endtask

    // Read all 64 amplitudes from hardware via op=4 (READ), write CSV rows, and verify against theory
    task automatic dump_and_check_state(
        input int    stage,
        input string label,
        input int    grover_k,       // -1 for post-measurement collapsed state
        input int    measured_val    // -1 before measurement
    );
        logic b, e;
        logic [25:0] p0, p1;
        logic [49:0] amp;
        logic signed [24:0] re_i, im_i;
        real re_f, im_f, prob_f, norm_sum, target_prob;
        real th, exp_mark, exp_other, exp_re, err_r, err_i, max_err, theory_p;
        int idx;
        begin
            norm_sum    = 0.0;
            target_prob = 0.0;
            max_err     = 0.0;

            th = $asin(1.0 / $sqrt(real'(S)));
            if (grover_k >= 0) begin
                exp_mark  = $sin(real'(2 * grover_k + 1) * th);
                exp_other = $cos(real'(2 * grover_k + 1) * th) / $sqrt(real'(S - 1));
                if (grover_k % 2 == 1) begin
                    exp_mark  = -exp_mark;
                    exp_other = -exp_other;
                end
                theory_p = exp_mark * exp_mark;
            end else begin
                exp_mark  = 1.0;
                exp_other = 0.0;
                theory_p  = 1.0;
            end

            for (idx = 0; idx < S; idx++) begin
                exec_cmd(4, 0, '0, N'(idx), '0, 24'd0, b, e, p0, p1, amp);
                re_i   = $signed(amp[24:0]);
                im_i   = $signed(amp[49:25]);
                re_f   = real'(re_i) / 8388608.0;
                im_f   = real'(im_i) / 8388608.0;
                prob_f = re_f * re_f + im_f * im_f;

                norm_sum += prob_f;
                if (idx == TARGET) target_prob = prob_f;

                exp_re = (idx == TARGET) ? exp_mark : exp_other;
                err_r  = re_f - exp_re; if (err_r < 0.0) err_r = -err_r;
                err_i  = im_f;          if (err_i < 0.0) err_i = -err_i;
                if (err_r > max_err) max_err = err_r;
                if (err_i > max_err) max_err = err_i;

                $fwrite(fd_evo, "%0d,%s,%0d,%.7f,%.7f,%.7f\n", stage, label, idx, re_f, im_f, prob_f);
            end

            $fwrite(fd_sum, "%0d,%s,%.7f,%.7f,%.7e,%.7f,%0d\n",
                    stage, label, target_prob, theory_p, max_err, norm_sum, measured_val);

            $display("Stage %0d [%-18s]: P(|%02d>)=%6.2f%% (theory=%6.2f%%) norm=%.6f max_amp_err=%.2e meas=%0d",
                     stage, label, TARGET, target_prob * 100.0, theory_p * 100.0, norm_sum, max_err, measured_val);

            if (max_err > 1.0e-3) begin
                $display("FAIL [stage %0d]: max_amp_err=%.3e > 1e-3", stage, max_err);
                errs++;
            end
            if (norm_sum < 0.998 || norm_sum > 1.002) begin
                $display("FAIL [stage %0d]: norm_sum=%.6f out of range", stage, norm_sum);
                errs++;
            end
        end
    endtask

    initial begin
        logic b, e;
        logic [25:0] p0, p1;
        logic [49:0] amp;
        logic [N-1:0] meas_bits;
        int q, k;
        string lbl;

        fd_evo = $fopen("grover_evolution.csv", "w");
        fd_sum = $fopen("grover_summary.csv", "w");
        if (fd_evo == 0 || fd_sum == 0) begin
            $display("FAIL: could not open output CSV files!");
            $finish;
        end
        $fwrite(fd_evo, "stage,label,state_idx,re,im,prob\n");
        $fwrite(fd_sum, "stage,label,target_prob,theory_prob,max_amp_err,norm_sum,measured_bits\n");

        repeat (4) @(negedge clk);
        rst = 1'b0;
        @(negedge clk);

        $display("=== qstate_sim 6-Qubit Grover Quantum Search Demo (N=%0d, S=%0d, target=%0d = 6'b%06b) ===",
                 N, S, TARGET, TARGET[N-1:0]);

        // Stage 0: INIT |000000> -> H^6 uniform superposition
        exec_cmd(0, 0, '0, '0, '0, 24'd0, b, e, p0, p1, amp);
        for (q = 0; q < N; q++) apply_gate(q, '0, '0, hmat());
        dump_and_check_state(0, "init_superposition", 0, -1);

        // Stages 1..6: Authentic Grover iterations (Oracle + Diffusion)
        for (k = 1; k <= ROUNDS; k++) begin
            // Oracle: multi-controlled Z on target qubit 5 (TARGET[5] == 1)
            // Only the basis state |TARGET> = |101010> gets phase -1.
            apply_gate(N - 1, ~(N'(1) << (N - 1)), N'(TARGET), zmat());

            // Diffusion operator: H^6 -> X^6 -> C^5 Z on |111111> -> X^6 -> H^6
            for (q = 0; q < N; q++) apply_gate(q, '0, '0, hmat());
            for (q = 0; q < N; q++) apply_gate(q, '0, '0, xmat());
            apply_gate(N - 1, ~(N'(1) << (N - 1)), {N{1'b1}}, zmat());
            for (q = 0; q < N; q++) apply_gate(q, '0, '0, xmat());
            for (q = 0; q < N; q++) apply_gate(q, '0, '0, hmat());

            lbl = $sformatf("grover_iter_%0d", k);
            dump_and_check_state(k, lbl, k, -1);
        end

        // Stage 7: Sequential hardware measurement (op=3) on all 6 qubits
        meas_bits = '0;
        for (q = 0; q < N; q++) begin
            exec_cmd(3, q, '0, '0, '0, 24'h800000, b, e, p0, p1, amp);
            meas_bits[q] = b;
            $display("  MEASURE qubit %0d: p0=%.5f p1=%.5f -> outcome=%0b",
                     q, real'(p0) / 16777216.0, real'(p1) / 16777216.0, b);
        end

        if (meas_bits !== N'(TARGET)) begin
            $display("FAIL: measured 6'b%06b (%0d) != TARGET 6'b%06b (%0d)",
                     meas_bits, meas_bits, TARGET[N-1:0], TARGET);
            errs++;
        end
        dump_and_check_state(ROUNDS + 1, "measured_collapse", -1, int'(meas_bits));

        $fclose(fd_evo);
        $fclose(fd_sum);

        $display("Total hardware gates executed: %0d | Total DUT cycles: %0d | Measured outcome: %0d (6'b%06b)",
                 total_gates, total_clocks, meas_bits, meas_bits);

        if (errs == 0) $display("PASS");
        else           $display("FAIL: %0d errors", errs);
        $finish;
    end
endmodule
