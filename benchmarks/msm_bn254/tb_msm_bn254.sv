// Self-checking testbench for msm_bn254. Expected results come from gen_msm.py (affine arithmetic).
//   adder       msm_padd alone: 200 additions of curve points (equal, opposite, identity operands, both
//               representatives of a coordinate), 200 at the ends of the number range and 40 that take
//               the intermediate sums to their extremes, one per clock
//   divider     msm_div alone: quotients for reduced and unreduced operands, Z = 0 in both representations
//   rtl_small,  the complete design, small and with the default parameters
//   rtl_default
//   others      the design with the adder pipelines held (they cost most of the simulation time) and
//               their results supplied by tb_addmodel with the same latency: many jobs, scalar and digit
//               limits, input errors, gaps, output stalls, bucket conflicts, one-clock resets.
//               tiny is the smallest configuration: after a reset its next result comes before an addition or
//               division that was under way at the reset would have ended. In short, the last addition started
//               before the reset would be written to the registers after they are cleared and before they are read.
// The environments run one after the other.
`timescale 1ns/1ps

// Projective addition by plain modular arithmetic, 97 clocks
module tb_addmodel (
    input  logic         clk,
    input  logic [761:0] p1,
    input  logic [761:0] p2,
    output logic [761:0] r
);
    localparam logic [255:0] P = 256'h30644e72e131a029b85045b68181585d97816a916871ca8d3c208c16d87cfd47;
    function automatic logic [255:0] mm(input logic [255:0] a, input logic [255:0] b);
        logic [511:0] t;
        t  = 512'(a) * 512'(b);
        t  = t % 512'(P);
        mm = t[255:0];
    endfunction
    logic [761:0]  ring [0:127];
    logic [6:0]    wp = '0;
    logic [1523:0] seen;
    logic [255:0]  x1, y1, z1, x2, y2, z2, a, b, c, d, e, g, x, y, z;
    logic [761:0]  res;
    always @(posedge clk) begin
        if ({p1, p2} !== seen) begin
            seen = {p1, p2};
            {x1, y1, z1} = {2'b0, p1[761:508], 2'b0, p1[507:254], 2'b0, p1[253:0]};
            {x2, y2, z2} = {2'b0, p2[761:508], 2'b0, p2[507:254], 2'b0, p2[253:0]};
            a = (mm(x1, y2) + mm(x2, y1)) % P;
            b = (mm(y1, z2) + mm(y2, z1)) % P;
            c = mm(256'd9, (mm(x1, z2) + mm(x2, z1)) % P);
            d = mm(256'd3, mm(x1, x2));
            g = mm(256'd9, mm(z1, z2));
            e = (mm(y1, y2) + g) % P;
            g = (mm(y1, y2) + P - g) % P;
            x = (mm(a, g) + P - mm(b, c)) % P;
            y = (mm(g, e) + mm(c, d)) % P;
            z = (mm(e, b) + mm(d, a)) % P;
            res = {x[253:0], y[253:0], z[253:0]};
        end
        ring[wp] <= res;
        wp       <= wp + 1'b1;
    end
    assign r = ring[7'(wp - 7'd97)];
endmodule


module tb_adder (
    input  logic start,
    output logic done
);
    localparam int LAT = 97;
    localparam int N   = 440;
    localparam logic [255:0] P = 256'h30644e72e131a029b85045b68181585d97816a916871ca8d3c208c16d87cfd47;
    logic         clk = 1'b0;
    logic [255:0] v [0:N*12-1];
    logic [253:0] x1, y1, z1, x2, y2, z2, x3, y3, z3;
    integer       i, b, errs, checks, inf;
    msm_padd dut (.*);
    always #5 clk = (start === 1'b1 && done === 1'b0) ? !clk : 1'b0;

    function automatic logic [255:0] mm(input logic [255:0] a, input logic [255:0] c);
        logic [511:0] t;
        t  = 512'(a) * 512'(c);
        t  = t % 512'(P);
        mm = t[255:0];
    endfunction

    initial begin
        done = 1'b0; errs = 0; checks = 0; inf = 0;
        $readmemh("adder.hex", v);
        wait (start === 1'b1);
        for (i = 0; i < N + LAT; i = i + 1) begin
            @(negedge clk);
            if (i >= LAT) begin
                b = (i - LAT) * 12;
                checks = checks + 1;
                if (256'(x3) % P !== v[b+6] || 256'(y3) % P !== v[b+7] || 256'(z3) % P !== v[b+8]) begin
                    errs = errs + 1;
                    if (errs < 10) $display("adder: case %0d wrong", i - LAT);
                end
                // the affine sum is a second reference, it does not use the formula
                if (v[b+11] == 1) begin
                    inf = inf + 1;
                    if (256'(z3) % P !== 0 || 256'(y3) % P === 0) errs = errs + 1;
                end
                if (v[b+11] == 0 && (256'(z3) % P === 0 || mm(v[b+9], z3) !== 256'(x3) % P || mm(v[b+10], z3) !== 256'(y3) % P))
                    errs = errs + 1;
            end
            if (i < N) begin
                x1 = v[12*i];
                y1 = v[12*i+1];
                z1 = v[12*i+2];
                x2 = v[12*i+3];
                y2 = v[12*i+4];
                z2 = v[12*i+5];
            end
        end
        if (checks != N || inf < 20) errs = errs + 1;
        $display("adder: %0d additions, %0d with sum at infinity, %0d errors", checks, inf, errs);
        done = 1'b1;
    end
endmodule


module tb_div (
    input  logic start,
    output logic done
);
    localparam int N = 160;
    logic         clk = 1'b0;
    logic         rst, go, d_done, inf;
    logic [255:0] v [0:N*6-1];
    logic [253:0] xi, yi, zi, xo, yo;
    integer       i, t, longest, errs, checks, zeros;
    msm_div dut (.clk(clk), .rst(rst), .start(go), .xi(xi), .yi(yi), .zi(zi), .done(d_done), .inf(inf), .xo(xo), .yo(yo));
    always #5 clk = (start === 1'b1 && done === 1'b0) ? !clk : 1'b0;

    initial begin
        done = 1'b0; errs = 0; checks = 0; zeros = 0; longest = 0;
        rst = 1'b0; go = 1'b0;
        $readmemh("divider.hex", v);
        wait (start === 1'b1);
        @(negedge clk) rst = 1'b1;
        @(negedge clk) rst = 1'b0;
        for (i = 0; i < N; i = i + 1) begin
            xi = v[6*i][253:0];
            yi = v[6*i+1][253:0];
            zi = v[6*i+2][253:0];
            go = 1'b1;
            @(negedge clk);
            go = 1'b0;
            {xi, yi, zi} = '1;                 // operands are taken in the clock of start
            t = 1;
            while (d_done !== 1'b1 && t < 3000) begin
                @(negedge clk);
                t = t + 1;
            end
            checks = checks + 1;
            if (t > longest) longest = t;
            if (inf === 1'b1) zeros = zeros + 1;
            if (d_done !== 1'b1 || 256'(xo) !== v[6*i+3] || 256'(yo) !== v[6*i+4] || inf !== v[6*i+5][0]) begin
                errs = errs + 1;
                if (errs < 10) $display("divider: case %0d wrong", i);
            end
            @(negedge clk);
            if (d_done !== 1'b0) errs = errs + 1;                // a pulse of one clock
        end
        if (checks != N || zeros < 10 || longest > 2550) errs = errs + 1;
        $display("divider: %0d divisions, %0d with Z = 0, longest %0d clocks, %0d errors", checks, zeros, longest, errs);
        done = 1'b1;
    end
endmodule


module tb_env #(
    parameter     FILE     = "small.hex",
    parameter int C        = 4,
    parameter int LANES    = 2,
    parameter int SEG_LOG  = 1,
    parameter int SCALAR_W = 14,
    parameter bit MODEL    = 1'b1,             // adders replaced by tb_addmodel
    parameter int JOBS     = 1,                // results expected
    parameter int TAIL     = 5000,             // limit for the clocks from the last beat to the result
    parameter int RATE     = 0,                // limit for the input clocks of the first job, 0: not checked
    parameter int CONFL    = 0,                // the retry FIFO has to reach its threshold
    parameter int RESETS   = 0                 // reset test instead of a plain run; 2: only during the reduction
) (
    input  logic start,
    output logic done
);
    localparam int W    = (SCALAR_W + 2 + C - 1) / C;
    localparam int WL   = (W + LANES - 1) / LANES;
    localparam int BD   = WL << (C-1);
    localparam int MAXW = 8192;

    logic         clk = 1'b0;
    logic         rst, in_valid, in_ready, in_last, res_valid, res_ready, res_last, res_inf, res_err;
    logic [127:0] in_data, res_data;
    msm_bn254 #(.C(C), .LANES(LANES), .SEG_LOG(SEG_LOG), .SCALAR_W(SCALAR_W)) dut (.*);
    always #5 clk = (start === 1'b1 && done === 1'b0) ? !clk : 1'b0;

    integer errs, checks, cyc;
    logic [6:0] fifo_max;
    logic [LANES-1:0][5:0] fifo_cnt;
    genvar g;
    generate for (g = 0; g < LANES; g = g + 1) begin : g_mon
        assign fifo_cnt[g] = dut.g_lane[g].u.rq_cnt;
        if (MODEL) begin : g_model
            wire [761:0] r;
            tb_addmodel u_model (.clk(clk), .p1(dut.g_lane[g].u.pa), .p2(dut.g_lane[g].u.pb), .r(r));
            initial begin
                force dut.g_lane[g].u.add_clk = 1'b0;
                force dut.g_lane[g].u.res     = r;
            end
        end
    end endgenerate

    logic [135:0] s [0:MAXW-1];
    integer       n_words, sent, got;          // jobs completely sent, results completely taken
    integer       t_first, t_last, t_rate, t_tail, t_beg, t_lim;

    task automatic fail(input integer code);
        errs = errs + 1;
        if (errs <= 20) $display("%s (C=%0d LANES=%0d): error %0d at clock %0d, job %0d", FILE, C, LANES, code, cyc, got);
    endtask

    // ---- checks in every clock ----
    logic         pv;
    logic [130:0] pd;
    integer       m;
    always @(negedge clk) if (start === 1'b1) begin
        cyc = cyc + 1;
        if (rst === 1'b0) begin
            if ((^{in_ready, res_valid}) === 1'bx) fail(1);
            if (sent > got && in_ready !== 1'b0) fail(2);           // closed until the result is taken
            if (sent == got && res_valid !== 1'b0) fail(3);
            if (pv && (res_valid !== 1'b1 || {res_last, res_inf, res_err, res_data} !== pd)) fail(4);
            for (m = 0; m < LANES; m = m + 1) if (fifo_cnt[m] > fifo_max) fifo_max = 7'(fifo_cnt[m]);
        end
        pv = rst === 1'b0 && res_valid === 1'b1 && !res_ready;
        pd = {res_last, res_inf, res_err, res_data};
    end

    always @(posedge clk) if (rst === 1'b1) pv = 1'b0;          // a reset may withdraw a result

    // Inputs change just after the rising edge, so that the checks above see settled values.
    integer sd;
    // ---- one input beat, at most lim clocks ----
    task automatic beat(input logic [127:0] d, input logic l, input integer lim);
        integer t;
        logic   ok;
        in_valid = 1'b1;
        in_data  = d;
        in_last  = l;
        ok = 1'b0;
        for (t = 0; t < lim && !ok; t = t + 1) begin
            @(negedge clk);
            ok = in_ready;
            @(posedge clk);
            #1;
        end
        if (!ok) fail(5);
        in_valid = 1'b0;
        in_data  = {4{$urandom}};
        in_last  = 1'($urandom);
    endtask

    // ---- one output beat ----
    task automatic word(input logic [135:0] e, input logic l, input integer lim);
        integer t;
        logic   ok;
        res_ready = 1'b1;
        ok = 1'b0;
        for (t = 0; t < lim && !ok; t = t + 1) begin
            @(negedge clk);
            ok = res_valid;
            if (ok) begin
                checks = checks + 1;
                if ({res_err, res_inf, res_data} !== {e[129], e[128], e[127:0]}) fail(6);
                if (res_last !== l) fail(7);
            end
            @(posedge clk);
            #1;
        end
        if (!ok) fail(8);
        res_ready = 1'b0;
    endtask

    integer i_in, i_out, gap, stall, nb, first, new_job;
    logic   in_end, out_end;

    task automatic run_input;
        gap = 0; first = 1; new_job = 1;
        for (i_in = 0; s[i_in][135:128] != 8'hff; i_in = i_in + 1) begin
            if (s[i_in][135:128] == 8'h20) gap = s[i_in][7:0];
            if (s[i_in][135:129] == 7'd0) begin
                while (($urandom & 255) < gap) begin
                    @(posedge clk);
                    #1;
                end
                beat(s[i_in][127:0], s[i_in][128], 4*TAIL);
                if (first) t_first = cyc;      // clearing after the reset not included
                if (new_job) t_beg = cyc;
                first   = 0;
                new_job = s[i_in][128];
                if (s[i_in][128]) begin
                    t_last = cyc;
                    if (sent == 0) t_rate = cyc - t_first;
                    sent = sent + 1;
                end
            end
        end
        in_end = 1'b1;
    endtask

    task automatic run_output;
        stall = 0; nb = 0; t_lim = 0;
        for (i_out = 0; s[i_out][135:128] != 8'hff; i_out = i_out + 1) begin
            if (s[i_out][135:128] == 8'h20) stall = s[i_out][15:8];
            if (s[i_out][135:128] == 8'h30) t_lim = s[i_out][31:0];
            if (s[i_out][135:132] == 4'd1) begin
                while (sent == got) begin                  // bounded by the limits of the input side
                    @(posedge clk);
                    #1;
                end
                if (nb == 0) begin
                    while (!res_valid && cyc - t_last < TAIL) begin
                        @(posedge clk);
                        #1;
                    end
                    if (cyc - t_last > t_tail) t_tail = cyc - t_last;
                    if (t_lim != 0 && cyc - t_beg > t_lim) begin
                        fail(15);
                        $display("%0d clocks from the first beat to the result, limit %0d", cyc - t_beg, t_lim);
                    end
                    t_lim = 0;
                end
                while (($urandom & 255) < stall) begin
                    @(posedge clk);
                    #1;
                end
                word(s[i_out], nb == 3, 4);
                nb = (nb + 1) & 3;
                if (nb == 0) got = got + 1;
            end
        end
        out_end = 1'b1;
    endtask

    // ---- resets of one clock ----
    // Job 0 of the script is interrupted, job 1 follows without a pause and is checked.
    integer jb [0:2], je [0:1];                // first input beat of jobs, first expected word of jobs
    integer t_ready, n_rst, seen_err, seen_fifo;

    task automatic scan;
        integer q, k;
        k = 0;
        for (q = 0; s[q][135:128] != 8'hff; q = q + 1) begin
            if (s[q][135:129] == 7'd0 && (q == 0 || s[q-1][135:129] != 7'd0)) jb[k] = q;
            if (s[q][135:132] == 4'd1 && s[q-1][135:132] != 4'd1) begin
                je[k] = q;
                k = k + 1;
            end
        end
    endtask

    // mode 0: reset arg clocks after the first beat is offered
    // mode 1: reset arg2 clocks after the sequencer enters state arg
    // mode 2: reset after arg output beats, output blocked for arg2 clocks
    // mode 3: reset arg2 clocks after the divider is done
    task automatic interrupt(input integer mode, input integer arg, input integer arg2);
        integer q, t, cnt, o;
        logic   hit, acc;
        q = jb[0]; cnt = 0; o = 0; hit = 1'b0;
        for (t = 0; !hit; t = t + 1) begin
            in_valid  = q < je[0];
            in_data   = s[q][127:0];
            in_last   = s[q][128];
            res_ready = mode == 2 && o < arg;
            @(negedge clk);
            acc = in_valid && in_ready;
            if (res_valid && res_ready) o = o + 1;
            case (mode)
                0:       hit = t >= arg;
                1:       begin if (cnt != 0 || dut.st == arg) cnt = cnt + 1; hit = cnt > arg2; end
                2:       begin if (res_valid && o >= arg) cnt = cnt + 1; hit = cnt > arg2; end
                default: begin if (cnt != 0 || dut.d_done) cnt = cnt + 1; hit = cnt > arg2; end
            endcase
            if (t > 4*TAIL) begin
                fail(9);
                hit = 1'b1;
            end
            if (hit) begin
                #1 rst = 1'b1;                 // sampled by the next rising edge only
                if (dut.err) seen_err = seen_err + 1;
                if (fifo_cnt[0] != 0) seen_fifo = seen_fifo + 1;
            end
            @(posedge clk);
            #1;
            if (acc) q = q + 1;
            if (q == je[0]) sent = 1;
        end
        rst = 1'b0;
        res_ready = 1'b0;
        sent = 0;
        n_rst = n_rst + 1;
        // the next job is offered at once; the bucket memory has to be cleared first
        t = 0;
        in_valid = 1'b1;
        in_data  = s[jb[1]][127:0];
        in_last  = s[jb[1]][128];
        @(negedge clk);
        while (!in_ready && t < 2*BD) begin
            t = t + 1;
            @(negedge clk);
        end
        checks = checks + 1;
        if (t != BD) fail(10);
        @(posedge clk);
        #1;
        for (q = jb[1] + 1; q < je[1]; q = q + 1) beat(s[q][127:0], s[q][128], TAIL);
        sent = 1;
        word(s[je[1]], 1'b0, TAIL);
        for (q = 1; q < 4; q = q + 1) word(s[je[1]+q], q == 3, 4);
        got  = 0;
        sent = 0;
        // nothing else may come out
        repeat (4) begin
            @(posedge clk);
            #1;
        end
    endtask

    integer a1, a2;
    initial begin
        done = 1'b0; errs = 0; checks = 0; cyc = 0; fifo_max = '0; sent = 0; got = 0; pv = 1'b0;
        t_tail = 0; t_rate = 0; t_last = 0; in_end = 1'b0; out_end = 1'b0;
        n_rst = 0; seen_err = 0; seen_fifo = 0;
        rst = 1'b0; in_valid = 1'b0; in_data = '0; in_last = 1'b0; res_ready = 1'b0;
        for (sd = 0; sd < MAXW; sd = sd + 1) s[sd] = {8'hff, 128'd0};
        $readmemh(FILE, s);
        wait (start === 1'b1);
        @(posedge clk);
        #1 rst = 1'b1;                         // the first reset lasts one clock as well
        @(posedge clk);
        #1 rst = 1'b0;
        if (RESETS == 0) begin
            fork
                run_input;
                run_output;
            join
            if (got != JOBS || checks != 4*JOBS) fail(11);
            if (RATE != 0 && t_rate > RATE) fail(12);
            if (CONFL != 0 && fifo_max < 7'd24) fail(13);
            $display("%s (C=%0d LANES=%0d SEG_LOG=%0d SCALAR_W=%0d%s): %0d jobs, %0d clocks, first job input %0d, longest tail %0d, retry FIFO %0d, %0d errors",
                     FILE, C, LANES, SEG_LOG, SCALAR_W, MODEL ? "" : ", complete RTL", got, cyc, t_rate, t_tail, fifo_max, errs);
        end else begin
            scan;
            if (RESETS == 2) begin
                for (a1 = 3; a1 <= 12; a1 = a1 + 1)
                    if (a1 != 10 && (a1 != 5 && a1 != 6 || SEG_LOG > 1))
                        for (a2 = 0; a2 < 36; a2 = a2 + 4) interrupt(1, a1, a2);
            end else begin
            for (a1 = 0; a1 < 130; a1 = a1 + 1)          interrupt(0, a1, 0);
            for (a1 = 130; a1 < 1000; a1 = a1 + 23)      interrupt(0, a1, 0);
            for (a1 = 1; a1 <= 15; a1 = a1 + 1)                     // every state of the sequencer
                if ((a1 != 5 && a1 != 6 || SEG_LOG > 1) && (a1 != 12 || W > 1))
                    for (a2 = 0; a2 < 6; a2 = a2 + 1)      interrupt(1, a1, a2);
            for (a1 = 2; a1 <= 12; a1 = a1 + 1)
                if ((a1 != 5 && a1 != 6 || SEG_LOG > 1) && a1 != 10 && (a1 != 12 || W > 1))
                    for (a2 = 40; a2 < 110; a2 = a2 + 30)  interrupt(1, a1, a2);
            for (a1 = 0; a1 < 4; a1 = a1 + 1)
                for (a2 = 0; a2 < 2; a2 = a2 + 1)          interrupt(2, a1, a2);
            for (a2 = 0; a2 < 3; a2 = a2 + 1)              interrupt(3, 0, a2);
            end
            if (RESETS == 1 && (seen_err < 20 || seen_fifo < 5)) fail(14);
            $display("%s (C=%0d LANES=%0d SEG_LOG=%0d SCALAR_W=%0d): %0d resets (error flag set at %0d, retry FIFO in use at %0d), %0d clocks, %0d errors",
                     FILE, C, LANES, SEG_LOG, SCALAR_W, n_rst, seen_err, seen_fifo, cyc, errs);
        end
        done = 1'b1;
    end
endmodule


module tb_msm_bn254;
    localparam int NE = 11;
    logic [NE:0]   go;
    logic [NE-1:0] fin;
    integer        errs, checks;
    assign go[0] = 1'b1;
    assign go[NE:1] = fin & go[NE-1:0];

    tb_adder u_add (.start(go[0]), .done(fin[0]));
    tb_env #(.FILE("small.hex"), .JOBS(58), .TAIL(8000), .CONFL(1))
        u_small (.start(go[1]), .done(fin[1]));
    tb_env #(.FILE("three.hex"), .C(5), .LANES(3), .SEG_LOG(2), .SCALAR_W(30), .JOBS(29), .TAIL(12000), .CONFL(1))
        u_three (.start(go[2]), .done(fin[2]));
    tb_env #(.FILE("wide.hex"), .C(7), .LANES(1), .SEG_LOG(3), .SCALAR_W(256), .JOBS(5), .TAIL(60000), .CONFL(1))
        u_wide (.start(go[3]), .done(fin[3]));
    tb_env #(.FILE("default.hex"), .C(11), .LANES(4), .SEG_LOG(4), .SCALAR_W(256), .JOBS(4), .TAIL(49000), .RATE(2600))
        u_default (.start(go[4]), .done(fin[4]));
    tb_env #(.FILE("reset.hex"), .C(3), .LANES(2), .SEG_LOG(1), .SCALAR_W(6), .TAIL(8000), .RESETS(1))
        u_reset (.start(go[5]), .done(fin[5]));
    tb_env #(.FILE("rtl_small.hex"), .C(4), .LANES(1), .SCALAR_W(14), .MODEL(0), .JOBS(4), .TAIL(8000))
        u_rtl_small (.start(go[6]), .done(fin[6]));
    tb_env #(.FILE("rtl_default.hex"), .C(11), .LANES(4), .SEG_LOG(4), .SCALAR_W(256), .MODEL(0), .JOBS(1), .TAIL(49000))
        u_rtl_default (.start(go[7]), .done(fin[7]));
    tb_div u_div (.start(go[8]), .done(fin[8]));
    tb_env #(.FILE("tiny.hex"), .C(3), .LANES(1), .SEG_LOG(1), .SCALAR_W(1), .TAIL(4000), .RESETS(1))
        u_tiny (.start(go[9]), .done(fin[9]));
    tb_env #(.FILE("short.hex"), .C(3), .LANES(1), .SEG_LOG(1), .SCALAR_W(25), .TAIL(9000), .RESETS(2))
        u_short (.start(go[10]), .done(fin[10]));

    initial begin
        #1;
        wait (go[NE] === 1'b1);
        #1;
        errs   = u_add.errs + u_small.errs + u_three.errs + u_wide.errs + u_default.errs + u_reset.errs
               + u_rtl_small.errs + u_rtl_default.errs + u_div.errs + u_tiny.errs + u_short.errs;
        checks = u_add.checks + u_small.checks + u_three.checks + u_wide.checks + u_default.checks + u_reset.checks
               + u_rtl_small.checks + u_rtl_default.checks + u_div.checks + u_tiny.checks + u_short.checks;
        if (errs == 0 && u_reset.n_rst > 200 && u_tiny.n_rst > 200 && u_short.n_rst > 60) $display("PASS: %0d checks", checks);
        else $display("FAIL: %0d errors, %0d checks", errs, checks);
        $finish;
    end
    initial begin
        #100_000_000;                          // 10 million clocks
        $display("FAIL: timeout, environments done %b", fin);
        $finish;
    end
endmodule
