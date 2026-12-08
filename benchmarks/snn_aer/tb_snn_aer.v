// Self-checking TB for snn_aer: a small instance (4 cores x 16 neurons by default) with a
// random network (crossbar, axon types, weights, leaks, thresholds, floors, resets, routes
// to cores and to the host) runs 40 ticks with random host spike injection. A behavioral
// tick-level model in the TB predicts every neuron's spikes; the set of host-routed spikes
// seen on out_* in each tick must match exactly (no missing, extra or duplicate events).
// Override the size with -DTB_NC=.. -DTB_N=.. -DTB_AW=.. -DTB_CW=..
`timescale 1ns/1ps
`ifndef TB_NC
`define TB_NC 4
`define TB_N  16
`define TB_AW 4
`define TB_CW 2
`endif
module tb_snn_aer;
    localparam NC = `TB_NC, N = `TB_N, AW = `TB_AW, CW = `TB_CW, VW = 20, WW = 9;
    localparam NCH = (N + 2 + VW - 1) / VW;
    localparam TICKS = 40;
    reg clk = 0, rst = 1;
    always #5 clk = ~clk;

    reg cfg_we = 0, in_valid = 0, tick = 0;
    reg [1:0] cfg_kind = 0;
    reg [CW-1:0] cfg_core = 0, in_core = 0;
    reg [AW-1:0] cfg_idx = 0, in_axon = 0;
    reg [3:0] cfg_sel = 0;
    reg [VW-1:0] cfg_data = 0;
    wire busy, out_valid;
    wire [CW-1:0] out_core;
    wire [AW-1:0] out_neuron;

    snn_aer #(.NCORES(NC), .N(N), .AW(AW), .CW(CW), .VW(VW), .WW(WW)) dut(
        .clk(clk), .rst(rst), .cfg_we(cfg_we), .cfg_kind(cfg_kind), .cfg_core(cfg_core),
        .cfg_idx(cfg_idx), .cfg_sel(cfg_sel), .cfg_data(cfg_data), .in_valid(in_valid),
        .in_core(in_core), .in_axon(in_axon), .tick(tick), .busy(busy), .out_valid(out_valid),
        .out_core(out_core), .out_neuron(out_neuron));

    // reference model state (flat [core*N + idx])
    reg  [N+1:0] xb [0:NC*N-1];
    integer w [0:NC*N*4-1];
    integer leak [0:NC*N-1], thr [0:NC*N-1], vfl [0:NC*N-1], vrs [0:NC*N-1], v [0:NC*N-1];
    integer rv [0:NC*N-1], rh [0:NC*N-1], rc [0:NC*N-1], ra [0:NC*N-1];
    reg anext [0:NC*N-1];
    reg acur  [0:NC*N-1];
    reg expo  [0:NC*N-1];
    reg goto  [0:NC*N-1];
    integer seed, c, j, a, t, k, vl, errors, nexp, ngot, nspk, ndup, tot_out, tot_spk;

    task cfg(input [1:0] kind, input integer core, input integer idx, input integer sel, input integer data);
        begin
            @(negedge clk);
            cfg_we = 1; cfg_kind = kind; cfg_core = core; cfg_idx = idx; cfg_sel = sel; cfg_data = data;
            @(negedge clk);
            cfg_we = 0;
        end
    endtask

    function integer rnd(input integer lo, input integer hi);
        rnd = lo + {$random(seed)} % (hi - lo + 1);
    endfunction

    always @(posedge clk) if (out_valid) begin
        if (goto[out_core*N + out_neuron]) ndup = ndup + 1;
        goto[out_core*N + out_neuron] = 1;
        ngot = ngot + 1;
    end

    reg [NCH*VW-1:0] row;
    initial begin
        seed = 7; errors = 0; tot_out = 0; tot_spk = 0;
        repeat (3) @(posedge clk);
        rst = 0;
        // ---- random network ----
        for (c = 0; c < NC; c = c + 1) begin
            for (a = 0; a < N; a = a + 1) begin
                row = 0;
                for (j = 0; j < N; j = j + 1) row[j] = (rnd(0, 99) < 35);
                row[N +: 2] = rnd(0, 3);
                xb[c*N + a] = row[N+1:0];
                for (k = 0; k < NCH; k = k + 1) cfg(3, 0, 0, k, row[k*VW +: VW]);
                cfg(1, c, a, 0, 0);
            end
            for (j = 0; j < N; j = j + 1) begin
                k = c*N + j;
                w[k*4+0] = rnd(-20, 60); w[k*4+1] = rnd(-60, 20); w[k*4+2] = rnd(0, 120); w[k*4+3] = rnd(-120, 120);
                leak[k] = rnd(-8, 3); thr[k] = rnd(40, 200); vfl[k] = -rnd(0, 150); vrs[k] = rnd(-20, 10);
                v[k] = rnd(-30, 30);
                rv[k] = (rnd(0, 9) != 0); rh[k] = (rnd(0, 2) == 0); rc[k] = rnd(0, NC-1); ra[k] = rnd(0, N-1);
                cfg(0, c, j, 0, w[k*4+0]); cfg(0, c, j, 1, w[k*4+1]);
                cfg(0, c, j, 2, w[k*4+2]); cfg(0, c, j, 3, w[k*4+3]);
                cfg(0, c, j, 4, leak[k]); cfg(0, c, j, 5, thr[k]);
                cfg(0, c, j, 6, vfl[k]);  cfg(0, c, j, 7, vrs[k]);
                cfg(0, c, j, 8, v[k]);
                cfg(2, c, j, 0, (rv[k] << (1+CW+AW)) | (rh[k] << (CW+AW)) | (rc[k] << AW) | ra[k]);
            end
        end
        for (k = 0; k < NC*N; k = k + 1) anext[k] = 0;
        repeat (4) @(posedge clk);

        // ---- ticks ----
        for (t = 0; t < TICKS; t = t + 1) begin
            // host injection (also some duplicates of already-set axons)
            for (k = 0; k < rnd(0, 2*NC); k = k + 1) begin
                c = rnd(0, NC-1); a = rnd(0, N-1);
                anext[c*N + a] = 1;
                @(negedge clk); in_valid = 1; in_core = c; in_axon = a;
                @(negedge clk); in_valid = 0;
            end
            // reference tick
            for (k = 0; k < NC*N; k = k + 1) begin acur[k] = anext[k]; anext[k] = 0; expo[k] = 0; goto[k] = 0; end
            for (c = 0; c < NC; c = c + 1)
                for (a = 0; a < N; a = a + 1)
                    if (acur[c*N + a])
                        for (j = 0; j < N; j = j + 1)
                            if (xb[c*N + a][j]) v[c*N + j] = v[c*N + j] + w[(c*N + j)*4 + xb[c*N + a][N +: 2]];
            nexp = 0; nspk = 0;
            for (k = 0; k < NC*N; k = k + 1) begin
                vl = v[k] + leak[k];
                if (vl >= thr[k]) begin
                    v[k] = vrs[k]; nspk = nspk + 1;
                    if (rv[k]) begin
                        if (rh[k]) begin expo[k] = 1; nexp = nexp + 1; end
                        else anext[rc[k]*N + ra[k]] = 1;
                    end
                end else v[k] = (vl < vfl[k]) ? vfl[k] : vl;
            end
            // DUT tick
            ngot = 0; ndup = 0;
            while (busy) @(negedge clk);
            @(negedge clk); tick = 1;
            @(negedge clk); tick = 0;
            while (busy) @(negedge clk);
            @(negedge clk);
            for (k = 0; k < NC*N; k = k + 1)
                if (expo[k] !== goto[k]) begin
                    errors = errors + 1;
                    if (errors < 20) $display("FAIL tick %0d core %0d neuron %0d: exp %0d got %0d", t, k / N, k % N, expo[k], goto[k]);
                end
            if (ndup) begin errors = errors + 1; $display("FAIL tick %0d: %0d duplicate events", t, ndup); end
            tot_out = tot_out + nexp; tot_spk = tot_spk + nspk;
            $display("tick %0d: %0d spikes, %0d to host (got %0d)", t, nspk, nexp, ngot);
        end
        if (tot_out < TICKS) begin errors = errors + 1; $display("FAIL: network too quiet (%0d host events)", tot_out); end
        if (errors == 0) $display("PASS (%0d ticks, %0d spikes, %0d host events)", TICKS, tot_spk, tot_out);
        else $display("FAIL: %0d errors", errors);
        $finish;
    end
endmodule
