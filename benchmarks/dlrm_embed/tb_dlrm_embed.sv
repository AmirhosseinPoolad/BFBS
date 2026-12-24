// Self-checking testbench for dlrm_embed. Three instances run the programs of gen_vectors.py
// (format there): two small configurations and the default size.
//  - every result, and on the way to it every pooled vector, dot-product word and block of hidden
//    outputs, in order and exactly once, against the reference
//  - input gaps counted from the last accepted beat, blocked output, all queues full, bags of 0 to
//    256 rows, accumulators at both ends of their range, several models loaded one after the other,
//    every second time in the clock in which idle rises and without a reset
//  - idle in every clock against the beats accepted and the results taken
//  - one-clock resets at random and in chosen states of every stage; after each one nothing may
//    move until a beat is accepted, and the loaded model must still be there
`timescale 1ns/1ps

module dl_run #(
    parameter int NT = 8, ROW_AW = 6, D = 32, P = 16, HB = 16, H1 = 48, H2 = 32, DEFAULT = 0,
    parameter string FILE = "small.hex"
) (input logic clk, output logic done, output int errors, output int checks);
    localparam int NV = NT + 1, NU = NT/2;
    localparam int WQ = NT*D/4 + D/4 + (NV*NU+3)/4 + HB/4 + H1/4 + H2/4 + 1;    // expected words per query
    // byte offsets within them
    localparam int XV = NT*D, XW = XV + D, XH = XW + (NV*NU+3)/4*4, X1 = XH + HB, X2 = X1 + H1, XR = X2 + H2;

    logic               rst = 1;
    logic               cfg_valid = 0;
    logic [2:0]         cfg_sel = 0;
    logic [23:0]        cfg_addr = 0;
    logic [31:0]        cfg_data = 0;
    logic               idle, in_valid = 0, in_ready, in_sparse = 0, in_last = 0;
    logic [3:0]         in_table = 0;
    logic [2:0]         in_count = 0;
    logic [63:0]        in_data = 0;
    logic               out_valid, out_ready = 0;
    logic signed [10:0] out_logit;
    logic [15:0]        out_prob;

    generate if (DEFAULT) begin : g_d
        dlrm_embed dut (.*);
    end else begin : g_d
        dlrm_embed #(.NT(NT), .ROW_AW(ROW_AW), .D(D), .P(P), .HB(HB), .H1(H1), .H2(H2)) dut (.*);
    end endgenerate

    integer n_scen = 0, seed = 32'h51;
    task fail(input [8*32-1:0] what, input integer q, input [255:0] got, input [255:0] want);
        begin
            errors = errors + 1;
            if (errors < 20) begin
                $display("FAIL %0s scenario %0d query %0d: %0s: got %0h, expected %0h, t=%0t", FILE, n_scen, q, what, got, want, $time);
                $fflush;
            end
        end
    endtask

    // ------------------------------------------------------------------ program
    logic [31:0] prog [0:262143];
    integer      bt, xp, nq = 0, nb = 0;            // first beat, first expected word, queries, beats
    integer      gap, stall;
    logic        run = 0;
    function [255:0] want_bytes(input integer q, input integer at, input integer n);
        integer i, b;
        begin
            want_bytes = 0;
            for (i = 0; i < n; i = i + 1) begin
                b = at + i;
                want_bytes[8*i +: 8] = prog[xp + q*WQ + b/4] >> (8*(b%4));
            end
        end
    endfunction

    // ------------------------------------------------------------------ query driver
    // the gap is drawn when a beat is accepted, so it separates accepted beats for certain
    integer   ibeat = 0, wait_n = 0, gaps [0:7], t_acc = 0, t_now = 0, t_busy = 0;
    integer   cov_tfull = 0, cov_dfull = 0, cov_ofull = 0;
    logic     took = 0;
    task put_beat;
        begin
            in_valid  = run && ibeat < nb && wait_n == 0;
            {in_last, in_sparse} = prog[bt + 3*ibeat][1:0];
            in_table  = prog[bt + 3*ibeat][7:4];
            in_count  = prog[bt + 3*ibeat][10:8];
            in_data   = {prog[bt + 3*ibeat + 2], prog[bt + 3*ibeat + 1]};
        end
    endtask
    always @(posedge clk) begin
        took <= !rst && in_valid && in_ready;
        t_now <= t_now + 1;
        if (!rst && in_valid && in_ready) begin
            t_acc <= t_now;
            if (ibeat > 0) gaps[t_now - t_acc > 7 ? 7 : t_now - t_acc] = gaps[t_now - t_acc > 7 ? 7 : t_now - t_acc] + 1;
        end
        if (!rst && run && !(&g_d.dut.t_room)) cov_tfull = cov_tfull + 1;
        if (!rst && run && !g_d.dut.dense_room) cov_dfull = cov_dfull + 1;
        if (!rst && g_d.dut.on == 4) cov_ofull = cov_ofull + 1;
    end
    always @(negedge clk) begin
        if (!run) begin in_valid = 0; out_ready = 0; end
        else begin
            if (took) begin
                ibeat = ibeat + 1;
                wait_n = gap == 0 ? 0 : gap == 1 ? $urandom(seed) % 4 : ($urandom(seed) % 16 == 0 ? $urandom(seed) % 200 : 0);
            end else if (wait_n > 0) wait_n = wait_n - 1;
            put_beat;
            out_ready = stall == 255 ? t_now % 1024 < 4 : $urandom(seed) % 100 >= stall;
        end
    end

    // ------------------------------------------------------------------ every stage against the reference
    integer cov_part = 0, cov_infl = 0;
    integer c_p, c_pt, c_o, c_ow, c_b, c_t, c_ob, c_r, base, cov_neg = 0, cov_pos = 0;
    logic   quiet = 0, held_v = 0;
    integer cov_quiet = 0;
    logic [26:0] held;
    integer q_in = 0; logic q_open = 0;             // complete queries accepted, one in progress
    always @(posedge clk) begin
        if (!rst && n_scen > 0) begin
            if (idle !== (!q_open && q_in == c_r)) fail("idle", c_r, idle, !q_open && q_in == c_r);
            if (idle === 1'b0 && q_open && q_in == c_r) cov_part = cov_part + 1;
            if (idle === 1'b0 && !q_open) cov_infl = cov_infl + 1;
        end
        if (rst) begin
            quiet = 1; held_v = 0; q_in = 0; q_open = 0;
            c_p = 0; c_pt = 0; c_o = 0; c_ow = 0; c_b = 0; c_t = 0; c_ob = 0; c_r = 0;
        end else begin
            if (quiet) begin
                if (idle !== 1'b1) fail("idle after reset", 0, idle, 1);
                if ({out_valid, g_d.dut.r_v, g_d.dut.wb_v, g_d.dut.o_v, g_d.dut.p_v, g_d.dut.t_full, g_d.dut.issue, g_d.dut.f_go} !== 0)
                    fail("activity after reset", 0, 1, 0);
                if (in_valid && in_ready) begin quiet = 0; cov_quiet = cov_quiet + 1; checks = checks + 1; end
            end
            if (g_d.dut.p_v[g_d.dut.PL-1]) begin
                if (c_p >= nq) fail("extra pooled vector", c_p, 1, 0);
                else check("pooled vector", c_p, g_d.dut.p_y, want_bytes(c_p, c_pt*D, D));
                c_pt = c_pt + 1; if (c_pt == NT) begin c_pt = 0; c_p = c_p + 1; end
            end
            if (g_d.dut.o_v) begin
                if (c_o >= nq) fail("extra dot products", c_o, 1, 0);
                else check("dot products", c_o, g_d.dut.o_d, want_bytes(c_o, XW + c_ow*NU, NU));
                c_ow = c_ow + 1; if (c_ow == NV) begin c_ow = 0; c_o = c_o + 1; end
            end
            if (g_d.dut.wb_v && g_d.dut.lay != 4) begin
                case (g_d.dut.lay)
                    0: base = XH; 1: base = XV; 2: base = X1; default: base = X2;
                endcase
                check("hidden outputs", g_d.dut.lay < 2 ? c_b : c_t, g_d.dut.wb_d,
                      want_bytes(g_d.dut.lay < 2 ? c_b : c_t, base + c_ob*P, P));
                c_ob = c_ob + 1;
                if (c_ob*P == (g_d.dut.lay == 0 ? HB : g_d.dut.lay == 1 ? D : g_d.dut.lay == 2 ? H1 : H2)) begin
                    c_ob = 0;
                    if (g_d.dut.lay == 1) c_b = c_b + 1;
                    if (g_d.dut.lay == 3) c_t = c_t + 1;
                end
            end
            if (held_v && {out_valid, out_logit, out_prob} !== {1'b1, held}) fail("result held while blocked", c_r, 0, 0);
            held_v = out_valid && !out_ready; held = {out_logit, out_prob};
            if (out_valid === 1'bx || in_ready === 1'bx) fail("handshake unknown", c_r, 0, 0);
            if (out_valid && out_ready) begin
                if (c_r >= nq) fail("extra result", c_r, 1, 0);
                else check("result", c_r, {5'd0, out_logit, out_prob}, prog[xp + c_r*WQ + WQ - 1]);
                if (out_logit < 0) cov_neg = cov_neg + 1; else cov_pos = cov_pos + 1;
                c_r = c_r + 1; t_busy = t_now;
            end
            if (in_valid && in_ready) begin q_open = !in_last; if (in_last) q_in = q_in + 1; end
        end
    end
    task check(input [8*32-1:0] what, input integer q, input [255:0] got, input [255:0] want);
        begin checks = checks + 1; if (got !== want) fail(what, q, got, want); end
    endtask

    // ------------------------------------------------------------------ configuration
    function [31:0] mix(input [31:0] v);
        begin
            mix = v ^ (v >> 15); mix = mix * 32'h2C1B3C6D;
            mix = mix ^ (mix >> 12); mix = mix * 32'h297A2D39;
            mix = mix ^ (mix >> 15);
        end
    endfunction
    function [31:0] row_word(input [31:0] model, input [31:0] t, input [31:0] row, input [31:0] w);
        case (row[5:0])
            6'd63:   row_word = 32'h80808080;
            6'd62:   row_word = 32'h7f7f7f7f;
            6'd61:   row_word = 32'h807f807f;
            default: row_word = mix(model*32'h9E3779B1 + t*32'h85EBCA6B + row*32'hC2B2AE35 + w*32'h27D4EB2F);
        endcase
    endfunction
    task cfg(input integer sel, input [23:0] ad, input [31:0] dt);
        begin
            cfg_valid = 1; cfg_sel = sel; cfg_addr = ad; cfg_data = dt;
            @(negedge clk);
            cfg_valid = 0;
            if ($urandom(seed) % 16 == 0) begin cfg_data = 32'hxxxxxxxx; @(negedge clk); end
        end
    endtask

    // ------------------------------------------------------------------ resets
    localparam int NK = 16;
    integer cov_rst [0:NK-1];
    function at_state(input integer k);             // the next edge is an active one of this stage
        case (k)
            0:  at_state = in_valid && in_ready && in_last;
            1:  at_state = in_valid && in_ready && !in_last;
            2:  at_state = g_d.dut.g_tab[1].u_tab.e3;
            3:  at_state = g_d.dut.p_go;
            4:  at_state = g_d.dut.p_v[g_d.dut.PL-1] && (&g_d.dut.p_t[g_d.dut.PL-1]);
            5:  at_state = g_d.dut.f_go && g_d.dut.f_end;
            6:  at_state = g_d.dut.f1_wv;
            7:  at_state = g_d.dut.o_v && g_d.dut.o_w == NV-1;
            8:  at_state = g_d.dut.wb_v && g_d.dut.wb_end && g_d.dut.lay == 1;
            9:  at_state = g_d.dut.wb_v && g_d.dut.wb_end && g_d.dut.lay == 3;
            10: at_state = g_d.dut.wb_v && g_d.dut.lay == 4;
            11: at_state = g_d.dut.r_v;
            12: at_state = out_valid && out_ready;
            13: at_state = g_d.dut.es == g_d.dut.E_IDLE && g_d.dut.start_t;
            14: at_state = g_d.dut.es == g_d.dut.E_IDLE && g_d.dut.start_b;
            default: at_state = g_d.dut.dense_push;
        endcase
    endfunction
    task start(input integer clocks);               // called just after a falling edge
        begin
            if (clocks > 0) begin
                rst = 1; run = 0; in_valid = 0;
                repeat (clocks) @(negedge clk);
                rst = 0;
            end
            ibeat = 0; wait_n = 0; took = 0;
            q_in = 0; c_p = 0; c_o = 0; c_b = 0; c_t = 0; c_r = 0;
            if (clocks > 0 && $urandom(seed) % 2) repeat (3) @(negedge clk);     // idle clocks in which stray activity would show
            run = 1; 
        end
    endtask

    integer fd, pc, i, j, k, w, resets, t0;
    initial begin
        done = 0; errors = 0; checks = 0;
        for (i = 0; i < NK; i = i + 1) cov_rst[i] = 0;
        for (i = 0; i < 8; i = i + 1) gaps[i] = 0;
        for (i = 0; i < 262144; i = i + 1) prog[i] = 0;
        fd = $fopen(FILE, "r"); i = 0;
        if (fd != 0) while (i < 262143 && $fscanf(fd, "%h", prog[i]) == 1) i = i + 1;
        if (i == 0 || i == 262143) fail("program missing or too long", 0, i, 0);
        @(negedge clk);
        rst = 1; @(negedge clk); rst = 0; @(negedge clk);
        pc = 0;
        while (prog[pc] != 0) begin
            if (prog[pc] < 3 && idle !== 1'b1) fail("idle before a load", 0, idle, 1);
            case (prog[pc])
                1: begin
                    for (i = 0; i < prog[pc+2]; i = i + 1) cfg(prog[pc+1], prog[pc+3+2*i], prog[pc+4+2*i]);
                    pc = pc + 3 + 2*prog[pc+2];
                end
                2: begin
                    for (i = 0; i < prog[pc+2]; i = i + 1)
                        for (j = 0; j < D/4; j = j + 1)
                            cfg(0, ((prog[pc+3+i][23:16] << ROW_AW) + prog[pc+3+i][15:0])*(D/4) + j,
                                row_word(prog[pc+1], prog[pc+3+i][23:16], prog[pc+3+i][15:0], j));
                    pc = pc + 3 + prog[pc+2];
                end
                default: begin
                    n_scen = n_scen + 1;
                    gap = prog[pc+1][7:0]; stall = prog[pc+1][15:8]; resets = prog[pc+1][16];
                    nq = prog[pc+2]; nb = prog[pc+3]; bt = pc + 4; xp = bt + 3*nb;
                    start(n_scen % 2);
                    if (resets) for (k = 0; k < 6*NK; k = k + 1) begin
                        repeat ($urandom(seed) % 1500) @(negedge clk);
                        if (k >= NK) begin
                            for (w = 0; w < 4000 && !at_state(k % NK); w = w + 1) @(negedge clk);
                            if (at_state(k % NK)) cov_rst[k % NK] = cov_rst[k % NK] + 1;
                        end
                        start(1);
                    end
                    t0 = t_now;
                    for (w = 0; w < 2000*nq + 100*nb + 20000 && c_r < nq; w = w + 1) @(negedge clk);
                    w = t_busy - t0;
                    if (n_scen % 2 == 0) repeat (300) @(negedge clk);
                    check("results", nq, c_r, nq);
                    check("beats", nq, ibeat, nb);
                    check("pooled queries", nq, c_p, nq);
                    check("dot-product queries", nq, c_o, nq);
                    check("bottom network", nq, c_b, nq);
                    check("top network", nq, c_t, nq);
                    check("idle at the end", nq, idle, 1);
                    $display("  %0s scenario %0d: %0d queries, %0d beats, %0d clocks", FILE, n_scen, nq, nb, w);
                    $fflush;
                    run = 0;
                    @(negedge clk);
                    pc = xp + nq*WQ;
                end
            endcase
        end
        $display("%0s: %0d checks, %0d errors; clocks with a table queue full %0d, dense queue full %0d, output queue full %0d; logits <0 %0d, >=0 %0d; quiet after %0d resets",
                 FILE, checks, errors, cov_tfull, cov_dfull, cov_ofull, cov_neg, cov_pos, cov_quiet);
        $display("  clocks between beats 1: %0d, 2: %0d, 3: %0d, 4: %0d, 5: %0d, 6: %0d, more: %0d",
                 gaps[1], gaps[2], gaps[3], gaps[4], gaps[5], gaps[6], gaps[7]);
        if (n_scen != (DEFAULT ? 2 : 11)) fail("scenarios", 0, n_scen, 0);
        if (cov_part < 5 || cov_infl < 1000) fail("idle coverage", cov_part, cov_infl, 1000);
        if (!DEFAULT) begin
            for (i = 0; i < NK; i = i + 1) if (cov_rst[i] < 3) fail("reset coverage", i, cov_rst[i], 3);
            if (cov_tfull < 100 || cov_dfull < 100 || cov_ofull < 100 || cov_neg < 20 || cov_pos < 20) fail("coverage", 0, 0, 1);
            for (i = 1; i < 5; i = i + 1) if (gaps[i] < 50) fail("gap coverage", i, gaps[i], 50);
        end
        $fflush;
        done = 1;
    end
endmodule

module tb_dlrm_embed;
    logic clk = 0;
    always #5 clk = !clk;
    wire [2:0] d;
    int e [0:2];
    int n [0:2];
    dl_run #(.FILE("small.hex")) u0 (clk && d[0] !== 1'b1, d[0], e[0], n[0]);
    dl_run #(.NT(4), .ROW_AW(8), .D(8), .P(8), .HB(24), .H1(16), .H2(16), .FILE("narrow.hex")) u1 (clk && d[1] !== 1'b1, d[1], e[1], n[1]);
    dl_run #(.NT(16), .ROW_AW(16), .D(32), .P(16), .HB(64), .H1(64), .H2(32), .DEFAULT(1), .FILE("full.hex")) u2 (clk && d[2] !== 1'b1, d[2], e[2], n[2]);
    initial begin
        wait (&d === 1'b1);
        if (e[0] + e[1] + e[2] == 0 && n[0] > 10000 && n[1] > 8000 && n[2] > 2000) $display("PASS (%0d checks)", n[0] + n[1] + n[2]);
        else $display("FAIL: %0d errors", e[0] + e[1] + e[2]);
        $finish;
    end
    initial begin #100000000; $display("FAIL: timeout"); $finish; end
endmodule
