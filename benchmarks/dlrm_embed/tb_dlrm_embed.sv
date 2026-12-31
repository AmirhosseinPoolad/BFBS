// Self-checking testbench for dlrm_embed. The programs of gen_vectors.py (format there) run on a small
// configuration (narrow.hex), on the default size (full.hex) and on two sizes at the documented limits:
// long.hex has a layer of 1016 inputs, edge.hex has NT/2 = P and the largest hidden layer 2P; both have
// ROW_AW = 4. FULL = 1 adds small.hex, the last two scenarios of full.hex and more resets.
//  - every result, and on the way to it every pooled vector, dot-product word and block of hidden
//    outputs, in order and exactly once, against the reference
//  - input gaps counted from the last accepted beat, blocked output, all queues full (at the default
//    size too), bags of 0 to 256 rows, several models loaded one after the other, every second time in
//    the clock in which idle rises and without a reset
//  - every product and sum at both ends of its range: bags of 256 full-scale rows with the largest
//    multiplier, a block of inputs and weights of -128, 1016 inputs of -128 plus the largest bias; every
//    shift from 1 to 31 with a visible rounding
//  - the values between shift and saturation: full-scale sums with the largest multiplier at shift 0, and
//    for every power of two up to there a result just above it and one just below its negative, so each
//    bit decides the saturation alone once; then every shift with results in range, in tables, dot
//    products and layers
//  - the kinds of configuration words loaded in both orders and mixed word by word, so a word that also
//    acts as another kind is not repaired by the rest of the load; rows and blocks of weights interrupted
//    after every word by a write of every other kind to the same word position
//  - at the default size rows that differ in one index bit, for every bit, in every table
//  - idle in every clock against the beats accepted and the results taken
//  - one-clock resets at random and in chosen states of every stage; after each one nothing may
//    move until a beat is accepted, and the loaded model must still be there
//  - all memories hold a known pattern before the first load, so a word that is not written, or is
//    read from the wrong place, shows as a wrong value and not as an unknown one
//  - inputs without a meaning carry junk: table and count of dense beats, the configuration bus
//    without cfg_valid, configuration data above the width of the field, relu where there is none
`timescale 1ns/1ps

module dl_run #(
    parameter int NT = 8, ROW_AW = 6, D = 32, P = 16, HB = 16, H1 = 48, H2 = 32, DEFAULT = 0, FULL = 0,
    parameter int SCEN = 54,                        // scenarios expected in the program
    parameter int LIMIT = 0,                        // size at a limit: a short program, no coverage gates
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

    // ------------------------------------------------------------------ memories before the first load
    function [255:0] junk(input integer a, input integer b);
        logic [31:0] v;
        begin
            v = 32'h9E3779B1*(a + 1) ^ 32'h01010101*(b + 1);
            junk = {8{v}};
        end
    endfunction
    for (genvar t = 0; t < NT; t++) begin : g_jt
        initial begin
            for (int a = 0; a < (1 << ROW_AW); a++) g_d.dut.g_tab[t].u_tab.mem[a] = junk(a, t);
            for (int a = 0; a < 512; a++) g_d.dut.g_tab[t].u_tab.fm[a] = junk(a, t);
        end
    end
    for (genvar n = 0; n < P; n++) begin : g_jn
        initial begin
            for (int a = 0; a < (1 << g_d.dut.WAW); a++) g_d.dut.g_row[n].wm[a] = junk(a, n);
            for (int a = 0; a < (1 << g_d.dut.BAW); a++) g_d.dut.g_row[n].bm[a] = junk(a, n);
        end
    end
    for (genvar r = 0; r < P/NU; r++) begin : g_jr
        initial for (int a = 0; a < $size(g_d.dut.g_dotm[r].m); a++) g_d.dut.g_dotm[r].m[a] = junk(a, r);
    end
    initial begin
        for (int a = 0; a < 32; a++) g_d.dut.dmem[a] = junk(a, 1);
        for (int a = 0; a < 2*NT; a++) g_d.dut.vmem[a] = junk(a, 2);
        for (int a = 0; a < (1 << g_d.dut.AAW); a++) g_d.dut.act[a] = junk(a, 3);
        for (int a = 0; a < 2048; a++) g_d.dut.cal[a] = junk(a, 4);
    end

    integer n_scen = 0, seed = 32'h51;
    task fail(input [8*32-1:0] what, input integer q, input [255:0] got, input [255:0] want);
        begin
            errors = errors + 1;
            if (errors < 20) begin
                $display("FAIL %0s scenario %0d query %0d: %0s: got %0h, expected %0h, t=%0t", FILE, n_scen, q, what, got, want, $time);
                $fflush;
            end else begin
                $display("FAIL: stopped after %0d errors in %0s", errors, FILE);
                $finish;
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
    integer   blocked = 0;                          // clocks since the input last moved while it wanted to
    logic     took = 0;
    logic [31:0] jk;
    task put_beat;
        begin
            in_valid  = run && ibeat < nb && wait_n == 0;
            {in_last, in_sparse} = prog[bt + 3*ibeat][1:0];
            in_table  = prog[bt + 3*ibeat][7:4];
            in_count  = prog[bt + 3*ibeat][10:8];
            in_data   = {prog[bt + 3*ibeat + 2], prog[bt + 3*ibeat + 1]};
            jk        = mix(ibeat + 32'h1234567);
            if (!in_sparse) begin in_table = jk[3:0]; in_count = jk[6:4]; end
        end
    endtask
    always @(posedge clk) begin
        took <= !rst && in_valid && in_ready;
        t_now <= t_now + 1;
        blocked <= !rst && in_valid && !in_ready ? blocked + 1 : 0;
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
            if (t_now % 16 == 0) begin cfg_sel = $urandom(seed); cfg_addr = $urandom(seed); cfg_data = $urandom(seed); end
            out_ready = stall == 255 ? t_now % 512 < 4 : stall == 254 ? blocked >= 32 || ibeat >= nb : $urandom(seed) % 100 >= stall;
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
            jk = $urandom(seed);
            if (sel == 2) cfg_data[31:24] = jk[7:0];
            if (sel == 3 && ad > 4) cfg_data[31] = jk[0];
            if (sel == 4) cfg_data[31:16] = jk[15:0];
            @(negedge clk);
            cfg_valid = 0;
            if ($urandom(seed) % 16 == 0) begin cfg_data = ~dt; @(negedge clk); end
        end
    endtask

    // ------------------------------------------------------------------ resets
    localparam int NK = 16, ROUNDS = FULL ? 6 : 3;
    integer cov_rst [0:NK-1], cov_rfull = 0, cov_rhalf = 0;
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
    logic   skip;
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
            skip = prog[pc][8] && !FULL;
            if (prog[pc][7:0] != 3 && idle !== 1'b1) fail("idle before a load", 0, idle, 1);
            case (prog[pc][7:0])
                1: begin
                    for (i = 0; i < prog[pc+2] && !skip; i = i + 1) cfg(prog[pc+1], prog[pc+3+2*i], prog[pc+4+2*i]);
                    pc = pc + 3 + 2*prog[pc+2];
                end
                2: begin
                    for (i = 0; i < prog[pc+2] && !skip; i = i + 1)
                        for (j = 0; j < D/4; j = j + 1)
                            cfg(0, ((prog[pc+3+i][23:16] << ROW_AW) + prog[pc+3+i][15:0])*(D/4) + j,
                                row_word(prog[pc+1], prog[pc+3+i][23:16], prog[pc+3+i][15:0], j));
                    pc = pc + 3 + prog[pc+2];
                end
                4: begin
                    for (i = 0; i < prog[pc+1] && !skip; i = i + 1) cfg(prog[pc+2+2*i][26:24], prog[pc+2+2*i][23:0], prog[pc+3+2*i]);
                    pc = pc + 2 + 2*prog[pc+1];
                end
                default: if (skip) pc = pc + 4 + 3*prog[pc+3] + prog[pc+2]*WQ;
                else begin
                    n_scen = n_scen + 1;
                    gap = prog[pc+1][7:0]; stall = prog[pc+1][15:8]; resets = prog[pc+1][17:16];
                    nq = prog[pc+2]; nb = prog[pc+3]; bt = pc + 4; xp = bt + 3*nb;
                    start(n_scen % 2);
                    if (resets == 1) for (k = 0; k < ROUNDS*NK; k = k + 1) begin
                        repeat ($urandom(seed) % (FULL ? 1500 : 600)) @(negedge clk);
                        if (k >= NK) begin
                            for (w = 0; w < 4000 && !at_state(k % NK); w = w + 1) @(negedge clk);
                            if (at_state(k % NK)) cov_rst[k % NK] = cov_rst[k % NK] + 1;
                        end
                        start(1);
                    end
                    if (resets == 2) begin
                        for (w = 0; w < 4000 && (&g_d.dut.t_room || g_d.dut.on != 4); w = w + 1) @(negedge clk);
                        if (!(&g_d.dut.t_room) && g_d.dut.on == 4) cov_rfull = cov_rfull + 1;
                        start(1);
                        repeat (700) @(negedge clk);
                        start(1);
                        for (w = 0; w < 4000 && g_d.dut.dbeat == 0; w = w + 1) @(negedge clk);     // between the beats of a dense word
                        if (g_d.dut.dbeat != 0) cov_rhalf = cov_rhalf + 1;
                        start(1);
                    end
                    t0 = t_now;
                    while (c_r < nq && (t_now - t0 < 8000 || t_now - t_acc < 8000 || t_now - t_busy < 8000)) @(negedge clk);
                    if (c_r < nq) begin                                     // neither a beat nor a result for 8000 clocks
                        $display("FAIL %0s scenario %0d: stuck after %0d of %0d results", FILE, n_scen, c_r, nq);
                        $finish;
                    end
                    w = t_busy - t0;
                    if (n_scen % 2 == 0) repeat (nq == 1 ? 40 : 300) @(negedge clk);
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
        if (n_scen != SCEN) fail("scenarios", 0, n_scen, SCEN);
        if (!LIMIT && (cov_part < 5 || cov_infl < 1000)) fail("idle coverage", cov_part, cov_infl, 1000);
        if (!LIMIT && (cov_tfull < 100 || cov_dfull < 100 || cov_ofull < 100 || cov_neg < 10 || cov_pos < 10)) fail("coverage", 0, 0, 1);
        if (DEFAULT && cov_rfull == 0) fail("reset with full queues", 0, 0, 1);
        if (DEFAULT && cov_rhalf == 0) fail("reset within a dense word", 0, 0, 1);
        if (!DEFAULT && !LIMIT) begin
            for (i = 0; i < NK; i = i + 1) if (cov_rst[i] < ROUNDS/2 + 1) fail("reset coverage", i, cov_rst[i], ROUNDS/2 + 1);
            for (i = 1; i < 5; i = i + 1) if (gaps[i] < 50) fail("gap coverage", i, gaps[i], 50);
        end
        $fflush;
        done = 1;
    end
endmodule

module tb_dlrm_embed #(parameter int FULL = 0);
    logic clk = 0;
    always #5 clk = !clk;
    wire [4:0] d;
    int e [0:4];
    int n [0:4];
    if (FULL) begin : g_small
        dl_run #(.FULL(FULL), .FILE("small.hex")) u0 (clk && d[0] !== 1'b1, d[0], e[0], n[0]);
    end else begin : g_small
        assign d[0] = 1'b1;
        assign e[0] = 0;
        assign n[0] = 0;
    end
    dl_run #(.NT(4), .ROW_AW(8), .D(8), .P(8), .HB(24), .H1(16), .H2(16), .FULL(FULL), .FILE("narrow.hex")) u1 (clk && d[1] !== 1'b1, d[1], e[1], n[1]);
    dl_run #(.NT(16), .ROW_AW(16), .D(32), .P(16), .HB(64), .H1(64), .H2(32), .DEFAULT(1), .FULL(FULL), .SCEN(FULL ? 49 : 47), .FILE("full.hex")) u2 (clk && d[2] !== 1'b1, d[2], e[2], n[2]);
    dl_run #(.NT(4), .ROW_AW(4), .D(8), .P(8), .HB(1016), .H1(16), .H2(8), .LIMIT(1), .SCEN(9), .FILE("long.hex")) u3 (clk && d[3] !== 1'b1, d[3], e[3], n[3]);
    dl_run #(.NT(16), .ROW_AW(4), .D(8), .P(8), .HB(16), .H1(16), .H2(8), .LIMIT(1), .SCEN(2), .FILE("edge.hex")) u4 (clk && d[4] !== 1'b1, d[4], e[4], n[4]);
    initial begin
        wait (&d === 1'b1);
        if (e[0] + e[1] + e[2] + e[3] + e[4] == 0 && n[0] >= (FULL ? 23000 : 0) && n[1] > (FULL ? 20000 : 9500) && n[2] > (FULL ? 8000 : 5800)
            && n[3] > 2900 && n[4] > 1900)
            if (FULL) $display("PASS (%0d checks, full suite)", n[0] + n[1] + n[2] + n[3] + n[4]);
            else $display("PASS (%0d checks, default run)", n[0] + n[1] + n[2] + n[3] + n[4]);
        else $display("FAIL: %0d errors", e[0] + e[1] + e[2] + e[3] + e[4]);
        $finish;
    end
    initial begin #100000000; $display("FAIL: timeout"); $finish; end
endmodule
