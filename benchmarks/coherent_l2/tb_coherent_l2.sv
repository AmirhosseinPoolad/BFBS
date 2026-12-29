// Self-checking testbench for coherent_l2.
//
// l2_harness runs one configuration of the design against
//  - a word-level golden memory. The only thing taken from inside the design is the clock in which each
//    L1 executes an operation; operands come from the bench's own issue log. The golden memory applies
//    the operations in that order and predicts every response. Two L1s touching one line in the same
//    clock with a write among them is an error (single writer / multiple readers).
//  - response-only checks that use no internal signal: concurrent ADD 1 must return every count exactly
//    once. Concurrent swaps preserve the sum (modulo 2^32) and XOR of the returned and resident words.
//  - a memory model with random stalls, reordered and interleaved read lines, read data sampled when the
//    request is accepted and writes that take effect only with their acknowledge (worst case for a
//    writeback racing a refetch)
//  - a directory audit when idle: inclusion, sharer bits, single owner
//  - the event counters, against transfers counted at the memory port and exact values for a directed
//    MESI sequence
// The top runs a default-geometry port test and three traffic configurations. All 12 protocol races must occur.
`timescale 1ns/1ps
`include "tb_cache_ports.svh"

module l2_harness #(
    parameter int NC = 4, L1_SETS = 4, L1_WAYS = 2, L2_SETS = 8, L2_WAYS = 4, NM = 3, NWB = 2,
    parameter int NT = 8,          // tags in use
    parameter int NS = 16,         // low line-address values in use (at most 1024)
    parameter int OPS = 20000,     // operations per random phase
    parameter int SWEEP = 0,       // also write and read back every line of the address pool
    parameter     NAME = "cfg"
) (
    input  logic go,
    output logic done,
    output int   errors,
    output int   checks
);
    localparam int CI = $clog2(NC), MI = $clog2(NM), QD = 16, NL = NT*NS;
    localparam int NCOV = 12;
    logic clk = 0, rst = 1;
    always begin wait (go && !done); #5 clk = ~clk; end    // only the active configuration is clocked

    logic req_valid = 0, req_ready, resp_valid, resp_ready = 0;
    logic [CI-1:0] req_core = 0, resp_core;
    logic [2:0] req_op = 0, stat_sel = 0;
    logic [29:0] req_addr = 0;
    logic [31:0] req_wdata = 0, resp_data, stat_data;
    logic [3:0] req_be = 0;
    logic ar_valid, ar_ready = 0, r_valid = 0, r_ready, w_valid, w_ready = 0, w_last, b_valid = 0;
    logic [25:0] ar_line, w_line;
    logic [MI-1:0] ar_id, r_id = 0;
    logic [63:0] r_data = 0, w_data;

    coherent_l2 #(.NC(NC), .L1_SETS(L1_SETS), .L1_WAYS(L1_WAYS), .L2_SETS(L2_SETS), .L2_WAYS(L2_WAYS),
                  .NM(NM), .NWB(NWB)) dut (
        .clk(clk), .rst(rst), .req_valid(req_valid), .req_ready(req_ready), .req_core(req_core),
        .req_op(req_op), .req_addr(req_addr), .req_wdata(req_wdata), .req_be(req_be),
        .resp_valid(resp_valid), .resp_ready(resp_ready), .resp_core(resp_core), .resp_data(resp_data),
        .mem_ar_valid(ar_valid), .mem_ar_ready(ar_ready), .mem_ar_line(ar_line), .mem_ar_id(ar_id),
        .mem_r_valid(r_valid), .mem_r_ready(r_ready), .mem_r_id(r_id), .mem_r_data(r_data),
        .mem_w_valid(w_valid), .mem_w_ready(w_ready), .mem_w_line(w_line), .mem_w_data(w_data),
        .mem_w_last(w_last), .mem_b_valid(b_valid), .stat_sel(stat_sel), .stat_data(stat_data));

    initial begin errors = 0; checks = 0; done = 0; end
    task automatic err(input string s);
        begin
            errors = errors + 1;
            if (errors <= 10) $display("FAIL %s @%0t: %s", NAME, $time, s);
        end
    endtask
    function automatic int rnd(input int n); rnd = $urandom_range(n - 1, 0); endfunction

    // -------------------------------------------------------------- address pool
    // line address = {hi(t), s}. The tags include all zeros, all ones and pairs one bit apart.
    logic [15:0] hi [0:15];
    initial begin
        hi[0]=16'h0000; hi[1]=16'hFFFF; hi[2]=16'h8000; hi[3]=16'h0001; hi[4]=16'hA5C3; hi[5]=16'hA5C2;
        hi[6]=16'h7FFF; hi[7]=16'h1234; hi[8]=16'h5234; hi[9]=16'h0100; hi[10]=16'hFEFF; hi[11]=16'h3333;
        hi[12]=16'hCCCC; hi[13]=16'h0F0F; hi[14]=16'hE001; hi[15]=16'h4000;
    end
    function automatic int l2k(input logic [25:0] l);
        begin
            l2k = -1;
            for (int t = 0; t < NT; t++) if (hi[t] == l[25:10] && l[9:0] < NS) l2k = t*NS + l[9:0];
        end
    endfunction
    function automatic logic [29:0] wa(input int k, input int w);
        wa = {hi[k / NS], 10'(k % NS), 4'(w)};
    endfunction
    function automatic logic [63:0] init_beat(input int k, input int b);
        init_beat = (64'(k*8 + b) + 64'd1) * 64'h9E3779B97F4A7C15;
    endfunction

    logic [63:0] memd [0:NL*8-1];
    logic [31:0] gold [0:NL*16-1];
    initial for (int i = 0; i < NL*8; i++) begin
        memd[i] = init_beat(i / 8, i % 8);
        {gold[2*i+1], gold[2*i]} = memd[i];
    end

    // -------------------------------------------------------------- stimulus knobs
    int  g_left = 0;                               // operations still to issue
    int  g_mode = 0;                               // 0 random, 1 counters, 2 unique swaps, 3 write lines, 4 read lines, 5 read all words
    int  g_lines = 1, g_base = 0, g_wr = 50, g_rate = 100, g_rdy = 100, g_cores = NC, g_lat = 0, g_mem = 100, g_stride = 1;
    int  uniq = 1, sweep_k = 0;
    // directed operation
    logic d_go = 0; int d_core, d_op, d_k, d_w; logic [31:0] d_wd; logic [3:0] d_be;

    // -------------------------------------------------------------- issue log, commit and response checks
    logic [2:0]  lg_op [0:NC*QD-1];
    int          lg_k  [0:NC*QD-1];
    logic [3:0]  lg_w  [0:NC*QD-1];
    logic [31:0] lg_wd [0:NC*QD-1];
    logic [3:0]  lg_be [0:NC*QD-1];
    logic [31:0] lg_ex [0:NC*QD-1];
    int          lg_t  [0:NC*QD-1];
    int iptr [0:NC-1], cptr [0:NC-1], rptr [0:NC-1];
    int issued = 0, responded = 0, total_responses = 0, cyc = 0, max_lat = 0;
    logic [31:0] last_resp;
    // response-only bookkeeping
    logic seen [0:4*65536-1];
    logic [31:0] sum_w = 0, sum_r = 0, xor_w = 0, xor_r = 0;

    wire [NC-1:0] cm;
    for (genvar c = 0; c < NC; c++) begin : mon
        assign cm[c] = dut.core[c].u_l1.commit;
    end

    function automatic logic [31:0] alu(input logic [2:0] op, input logic [31:0] o, w, input logic [3:0] be);
        begin
            alu = o;
            if (op == 1) begin
                for (int i = 0; i < 4; i++) if (be[i]) alu[8*i +: 8] = w[8*i +: 8];
            end
            else if (op == 2) alu = o + w;
            else if (op == 3) alu = o & w;
            else if (op == 4) alu = o | w;
            else if (op == 5) alu = o ^ w;
            else if (op == 6) begin if (w > o) alu = w; end
            else if (op == 7) begin if (w < o) alu = w; end
        end
    endfunction

    int e, ck [0:NC-1]; logic cw [0:NC-1];
    int gi, rc, ic, ik, iw, io; logic [31:0] iwd; logic [3:0] ibe; logic take;
    logic        pv_resp = 0; logic [CI+31:0] pp_resp;
    logic        pv_ar = 0;   logic [MI+25:0] pp_ar;
    logic        pv_w = 0;    logic [90:0]    pp_w;

    always @(posedge clk) begin
        cyc <= cyc + 1;
        if (rst) begin
            for (int c = 0; c < NC; c++) begin iptr[c] = 0; cptr[c] = 0; rptr[c] = 0; end
            issued = 0; responded = 0; req_valid <= 0; resp_ready <= 0; g_left = 0;
            pv_resp = 0; pv_ar = 0; pv_w = 0;
        end else begin
            // operations executed in this clock
            for (int c = 0; c < NC; c++) if (cm[c]) begin
                e = c*QD + cptr[c] % QD;
                if (cptr[c] >= iptr[c]) err("an L1 executed an operation that was never issued");
                gi = lg_k[e]*16 + lg_w[e];
                lg_ex[e] = gold[gi];
                gold[gi] = alu(lg_op[e], gold[gi], lg_wd[e], lg_be[e]);
                ck[c] = lg_k[e]; cw[c] = lg_op[e] != 0;
                for (int d = 0; d < c; d++)
                    if (cm[d] && ck[d] == ck[c] && (cw[d] || cw[c])) err("two L1s use a line at once, one writing");
                cptr[c] = cptr[c] + 1;
            end
            // responses
            if (resp_valid && resp_ready) begin
                rc = resp_core; e = rc*QD + rptr[rc] % QD;
                checks = checks + 1;
                if (rptr[rc] >= cptr[rc]) err("response without an executed operation");
                else if (resp_data !== lg_ex[e])
                    err($sformatf("core %0d op %0d line %0d word %0d: got %h expected %h", rc, lg_op[e],
                                  lg_k[e], lg_w[e], resp_data, lg_ex[e]));
                if (cyc - lg_t[e] > max_lat) max_lat = cyc - lg_t[e];
                if (g_mode == 1 && lg_op[e] == 2) begin
                    if (resp_data > 65535) err("counter value out of range");
                    else begin
                        if (seen[{lg_w[e][1:0], resp_data[15:0]}]) err("a counter value was returned twice");
                        seen[{lg_w[e][1:0], resp_data[15:0]}] = 1;
                    end
                end
                if (g_mode == 2) begin sum_r = sum_r + resp_data; xor_r = xor_r ^ resp_data; end
                last_resp = resp_data;
                rptr[rc] = rptr[rc] + 1; responded = responded + 1; total_responses++;
            end
            resp_ready <= rnd(100) < g_rdy;
            // requests
            if (req_valid && req_ready) begin
                ic = req_core; e = ic*QD + iptr[ic] % QD;
                lg_op[e] = req_op; lg_k[e] = l2k(req_addr[29:4]); lg_w[e] = req_addr[3:0];
                lg_wd[e] = req_wdata; lg_be[e] = req_be; lg_t[e] = cyc;
                iptr[ic] = iptr[ic] + 1; issued = issued + 1;
                if (iptr[ic] - rptr[ic] > QD) err("bench log overflow");
            end
            if (!req_valid || req_ready) begin
                take = 0; ibe = 4'hF; ic = rnd(g_cores); iw = rnd(16); iwd = $urandom; ik = 0; io = 0;
                if (d_go) begin
                    take = 1; d_go = 0; ic = d_core; io = d_op; ik = d_k; iw = d_w; iwd = d_wd; ibe = d_be;
                end else if (g_left > 0 && rnd(100) < g_rate) begin
                    take = 1; g_left = g_left - 1;
                    ik = (g_base + rnd(g_lines)*g_stride) % NL;
                    case (g_mode)
                        0: begin
                            io = rnd(100) < g_wr ? 1 + (rnd(2) ? 0 : rnd(7)) : 0;
                            if (io == 1 && rnd(2)) ibe = rnd(16);
                            if (rnd(4) == 0) iwd = {4{8'(rnd(256))}};
                        end
                        1: begin ik = g_base; iw = rnd(4); io = 2; iwd = 1; end
                        2: begin
                            io = 1; iw = rnd(8); iwd = uniq * 32'h9E3779B1; uniq = uniq + 1;
                            ik = g_base; sum_w = sum_w + iwd; xor_w = xor_w ^ iwd;
                        end
                        3: begin ik = sweep_k; io = 1; sweep_k = sweep_k + 1; end
                        4: begin ik = sweep_k; io = 0; sweep_k = sweep_k + 1; end
                        default: begin
                            ik = (g_base + (sweep_k / 16)*g_stride) % NL; iw = sweep_k % 16; io = 0; sweep_k = sweep_k + 1;
                        end
                    endcase
                end
                req_valid <= take;
                if (take) begin
                    req_core <= ic; req_op <= io; req_addr <= wa(ik, iw); req_wdata <= iwd; req_be <= ibe;
                end
            end
            // a stalled output must hold its payload
            if (pv_resp && !(resp_valid && {resp_core, resp_data} === pp_resp)) err("response changed while stalled");
            if (pv_ar && !(ar_valid && {ar_id, ar_line} === pp_ar)) err("mem_ar changed while stalled");
            if (pv_w && !(w_valid && {w_last, w_line, w_data} === pp_w)) err("mem_w changed while stalled");
            pv_resp = resp_valid && !resp_ready; pp_resp = {resp_core, resp_data};
            pv_ar = ar_valid && !ar_ready; pp_ar = {ar_id, ar_line};
            pv_w = w_valid && !w_ready; pp_w = {w_last, w_line, w_data};
        end
    end

    // -------------------------------------------------------------- memory model
    logic        rb_v [0:NM-1];
    int          rb_beat [0:NM-1], rb_dly [0:NM-1];
    logic [63:0] rb_d [0:NM*8-1];
    logic [63:0] wq_d [0:63];                      // 8 pending lines
    int          wq_k [0:7], wq_dly [0:7];
    int          wq_in = 0, wq_out = 0, wbt = 0, n_rd = 0, n_wr = 0, j, k0, pick;
    logic [25:0] wline0;
    always @(posedge clk) begin
        b_valid <= 0;
        if (rst) begin
            for (int m = 0; m < NM; m++) rb_v[m] = 0;
            wq_in = 0; wq_out = 0; wbt = 0; n_rd = 0; n_wr = 0;
            r_valid <= 0; ar_ready <= 0; w_ready <= 0;
        end else begin
            // write acknowledge: only now does the line change
            if (wq_out < wq_in) begin
                if (wq_dly[wq_out % 8] > 0) wq_dly[wq_out % 8] = wq_dly[wq_out % 8] - 1;
                else begin
                    for (int b = 0; b < 8; b++) memd[wq_k[wq_out % 8]*8 + b] = wq_d[(wq_out % 8)*8 + b];
                    b_valid <= 1; wq_out = wq_out + 1;
                end
            end
            if (ar_valid && ar_ready) begin
                k0 = l2k(ar_line); n_rd = n_rd + 1;
                if (k0 < 0) err($sformatf("read of an unused line %h", ar_line));
                else if (ar_id >= NM) err("bad read id");
                else begin
                    if (rb_v[ar_id]) err("read id reused while busy");
                    rb_v[ar_id] = 1; rb_beat[ar_id] = 0; rb_dly[ar_id] = g_lat + rnd(g_lat + 1);
                    for (int b = 0; b < 8; b++) rb_d[ar_id*8 + b] = memd[k0*8 + b];
                end
            end
            for (int m = 0; m < NM; m++) if (rb_v[m] && rb_dly[m] > 0) rb_dly[m] = rb_dly[m] - 1;
            if (!r_valid || r_ready) begin
                r_valid <= 0; pick = -1; j = rnd(NM);
                for (int m = 0; m < NM; m++) if (rb_v[(j + m) % NM] && rb_dly[(j + m) % NM] == 0) pick = (j + m) % NM;
                if (pick >= 0 && rnd(100) < g_mem) begin
                    r_valid <= 1; r_id <= pick; r_data <= rb_d[pick*8 + rb_beat[pick]];
                    rb_beat[pick] = rb_beat[pick] + 1;
                    if (rb_beat[pick] == 8) rb_v[pick] = 0;
                end
            end
            if (w_valid && w_ready) begin
                if (wbt == 0) wline0 = w_line;
                if (w_line !== wline0 || w_last !== (wbt == 7)) err("malformed write burst");
                wq_d[(wq_in % 8)*8 + wbt] = w_data;
                wbt = wbt + 1;
                if (wbt == 8) begin
                    wbt = 0; k0 = l2k(w_line); n_wr = n_wr + 1;
                    if (k0 < 0) begin err($sformatf("write of an unused line %h", w_line)); k0 = 0; end
                    wq_k[wq_in % 8] = k0; wq_dly[wq_in % 8] = g_lat + rnd(g_lat + 1); wq_in = wq_in + 1;
                end
            end
            ar_ready <= rnd(100) < g_mem;
            w_ready  <= rnd(100) < g_mem && wq_in - wq_out < 7;
        end
    end

    // -------------------------------------------------------------- directory audit
    localparam int TW1 = 2 + $clog2(L2_WAYS) + 26 - $clog2(L1_SETS);
    localparam int TI2 = 26 - $clog2(L2_SETS), EW2 = 3 + NC + TI2;
    logic [TW1-1:0] s1 [0:NC*L1_WAYS*L1_SETS-1];
    logic [EW2-1:0] s2 [0:L2_WAYS*L2_SETS-1];
    event snap;
    for (genvar c = 0; c < NC; c++) begin : snc
        for (genvar w = 0; w < L1_WAYS; w++) begin : snw
            always @(snap) for (int s = 0; s < L1_SETS; s++)
                s1[(c*L1_WAYS + w)*L1_SETS + s] = dut.core[c].u_l1.way[w].u_tag.mem[s];
        end
    end
    for (genvar w = 0; w < L2_WAYS; w++) begin : snl
        always @(snap) for (int s = 0; s < L2_SETS; s++) s2[w*L2_SETS + s] = dut.u_l2.way[w].u_tag.mem[s];
    end
    int n_valid = 0;
    task automatic audit;
        logic [TW1-1:0] a; logic [EW2-1:0] d; logic [25:0] ln; int lw; logic [NC-1:0] sh;
        begin
            -> snap; #1;
            for (int c = 0; c < NC; c++) for (int w = 0; w < L1_WAYS; w++) for (int s = 0; s < L1_SETS; s++) begin
                a = s1[(c*L1_WAYS + w)*L1_SETS + s];
                if (^a === 1'bx) err("L1 tag is X");
                else if (a[TW1-1 -: 2] != 0) begin
                    n_valid = n_valid + 1; checks = checks + 1;
                    ln = {a[25-$clog2(L1_SETS):0], ($clog2(L1_SETS))'(s)};
                    lw = a[TW1-3 -: $clog2(L2_WAYS)];
                    d  = s2[lw*L2_SETS + ln % L2_SETS]; sh = d[TI2 +: NC];
                    if (!d[EW2-1] || d[TI2-1:0] != ln / L2_SETS) err("L1 line missing in the L2 (inclusion)");
                    else if (!sh[c]) err("L1 holds a line the directory does not list");
                    else if (a[TW1-1] && (!d[EW2-3] || (sh & (sh - 1'b1)) != 0)) err("owned line without exclusive directory entry");
                end
            end
        end
    endtask

    // -------------------------------------------------------------- coverage of protocol races
    int cov [0:NCOV-1];
    initial for (int i = 0; i < NCOV; i++) cov[i] = 0;
    logic [NM-1:0] x_put, x_lost;
    for (genvar m = 0; m < NM; m++) begin : cvm
        assign x_put[m]  = dut.u_l2.mshr[m].put_here;
        assign x_lost[m] = dut.u_l2.t2_v && dut.u_l2.t2_m[m] && dut.u_l2.m_have[m] && dut.u_l2.m_getm[m]
                           && !(dut.u_l2.t2_hit && (|(dut.u_l2.t2_shr & dut.u_l2.m_req[m])));
        always @(posedge clk) if (!rst) begin
            if (dut.u_l2.m_st[m] == 5 && !dut.u_l2.r_req[m]) cov[0] = cov[0] + 1;
            if (x_put[m]) cov[1] = cov[1] + 1;
            if (x_lost[m]) cov[2] = cov[2] + 1;
            if (dut.u_l2.m_st[m] == 1 && !dut.u_l2.t_req[m]) cov[5] = cov[5] + 1;
            if (dut.u_l2.p_gnt[m] && !dut.u_l2.m_hit[m]) cov[8] = cov[8] + 1;
            if (dut.u_l2.ack_go && dut.u_l2.cq_id == m && !dut.u_l2.cq_kept && dut.u_l2.m_hit[m]
                && !dut.u_l2.m_getm[m]) cov[7] = cov[7] + 1;
        end
    end
    always @(posedge clk) if (!rst) begin
        if (dut.u_l2.m_free == 0 && dut.u_l2.a_valid != 0) cov[3] = cov[3] + 1;
        if (dut.u_l2.cq_v && dut.u_l2.cq_block) cov[4] = cov[4] + 1;
        if (dut.u_l2.g_ev != 0 && !dut.u_l2.wb_room) cov[6] = cov[6] + 1;
        if (dut.u_l2.d_stall) cov[9] = cov[9] + 1;
        if ((dut.u_l2.c_valid & ~dut.u_l2.c_ready) != 0) cov[10] = cov[10] + 1;
        if (dut.u_l2.rq_v && !dut.u_l2.rq_go) cov[11] = cov[11] + 1;
    end

    // -------------------------------------------------------------- sequences
    int stv [0:7], idle, lastr;
    task automatic drain;
        begin
            idle = 0; lastr = -1;
            @(negedge clk);
            while ((g_left > 0 || d_go || req_valid || issued != responded) && idle < 20000) begin
                @(negedge clk);
                if (responded != lastr) begin lastr = responded; idle = 0; end else idle = idle + 1;
            end
            if (idle >= 20000) begin
                err($sformatf("no progress: %0d issued, %0d responded", issued, responded));
                $display("FAIL %s: hang", NAME); $finish;
            end
            repeat (6*8 + 20) @(negedge clk);
        end
    endtask
    task automatic stats;
        for (int i = 0; i < 8; i++) begin
            stat_sel = i;
            @(negedge clk);
            if (^stat_data === 1'bx) err($sformatf("counter %0d contains X", i));
            stv[i] = stat_data;
        end
    endtask
    task automatic settle;                         // idle, everything written, counters and directory agree
        begin
            drain; idle = 0;
            while ((wq_in != wq_out || w_valid) && idle < 5000) begin @(negedge clk); idle = idle + 1; end
            stats;
            checks = checks + 3;
            if (stv[0] != stv[1] + stv[2]) err("counters: requests != hits + misses");
            if (stv[2] != n_rd) err($sformatf("counters: %0d misses, %0d memory reads", stv[2], n_rd));
            if (stv[7] != n_wr) err($sformatf("counters: %0d writebacks, %0d memory writes", stv[7], n_wr));
            audit;
        end
    endtask
    task automatic op(input int c, o, k, w, input logic [31:0] wd, input logic [3:0] be);
        begin
            d_core = c; d_op = o; d_k = k; d_w = w; d_wd = wd; d_be = be; d_go = 1;
            drain;
        end
    endtask
    int st0 [0:7];
    // directed operation with the exact counter increments it must cause:
    // requests, hits, misses, dataless grants, probes, dirty acks, PutM
    task automatic opx(input int c, o, k, w, input logic [31:0] wd, expv, input logic [27:0] inc);
        begin
            stats; for (int i = 0; i < 7; i++) st0[i] = stv[i];
            op(c, o, k, w, wd, 4'hF);
            stats;
            checks = checks + 8;
            if (last_resp !== expv) err($sformatf("directed op core %0d: got %h expected %h", c, last_resp, expv));
            for (int i = 0; i < 7; i++)
                if (stv[i] - st0[i] != inc[4*(6-i) +: 4])
                    err($sformatf("directed core %0d op %0d line %0d: counter %0d moved by %0d", c, o, k, i, stv[i] - st0[i]));
        end
    endtask
    task automatic phase(input int mode, n, base, lines, wr, cores, rate, rdy, lat, memp);
        int before_phase;
        begin
            before_phase = total_responses;
            g_mode = mode; g_base = base; g_lines = lines; g_wr = wr; g_cores = cores; g_rate = rate;
            g_rdy = rdy; g_lat = lat; g_mem = memp; sweep_k = 0;
            g_left = n;
            settle;
            if (total_responses - before_phase != n)
                err($sformatf("phase expected %0d responses, received %0d", n, total_responses - before_phase));
            $display("%s: mode %0d, %0d operations, clock %0d, %0d errors", NAME, mode, n, cyc, errors); $fflush;
        end
    endtask
    task automatic reset_dut;
        begin
            @(negedge clk); rst = 1; d_go = 0;
            repeat (3) @(negedge clk);
            for (int i = 0; i < NL*8; i++) {gold[2*i+1], gold[2*i]} = memd[i];
            rst = 0;
            @(negedge clk);
            if (req_ready) err("req_ready high during tag initialisation");
            while (!req_ready) @(negedge clk);
        end
    endtask

    logic [31:0] v0, v1; int total; int L; logic [31:0] s8, x8;
    initial begin
        wait (go);
        reset_dut;
        // ---- MESI walk on line L, word 3 and neighbours of the same line
        L = NL - 1; v0 = gold[L*16 + 3]; v1 = gold[L*16 + 9]; g_rdy = 100;
        //                                             req hit mis nod prb dty put
        opx(0, 0, L, 3, 0, v0,                         28'h1_0_1_0_0_0_0);   // miss, granted E
        opx(0, 1, L, 3, 32'h11111111, v0,              28'h0_0_0_0_0_0_0);   // silent E to M
        opx(1, 0, L, 3, 0, 32'h11111111,               28'h1_1_0_0_1_1_0);   // owner downgraded, dirty data
        opx(0, 0, L, 9, 0, v1,                         28'h0_0_0_0_0_0_0);   // still holds it in S
        opx(1, 2, L, 3, 5, 32'h11111111,               28'h1_1_0_1_1_0_0);   // upgrade without data
        opx(0, 6, L, 9, 32'hFFFFFFFF, v1,              28'h1_1_0_0_1_1_0);   // GetM takes the line from its owner
        opx(1, 3, L, 3, 32'h0000FFFF, 32'h11111116,    28'h1_1_0_0_1_1_0);
        opx(1, 5, L, 3, 32'hF0000001, 32'h00001116,    28'h0_0_0_0_0_0_0);
        opx(1, 4, L, 3, 32'h00000F00, 32'hF0001117,    28'h0_0_0_0_0_0_0);
        opx(1, 7, L, 3, 32'h00000007, 32'hF0001F17,    28'h0_0_0_0_0_0_0);
        opx(1, 0, L, 3, 0, 32'h00000007,               28'h0_0_0_0_0_0_0);
        if (NC > 2) begin
            opx(2, 0, L, 9, 0, 32'hFFFFFFFF,           28'h1_1_0_0_1_1_0);
            opx(3, 0, L, 9, 0, 32'hFFFFFFFF,           28'h1_1_0_0_0_0_0);   // third sharer, no probe
            opx(0, 1, L, 9, 32'h0, 32'hFFFFFFFF,       28'h1_1_0_0_3_0_0);   // three clean invalidations
            opx(2, 0, L, 9, 0, 32'h0,                  28'h1_1_0_0_1_1_0);
        end
        op(1, 1, L, 3, 32'hAABBCCDD, 4'b0101);                               // byte enables
        op(0, 0, L, 3, 0, 4'h0);
        checks = checks + 1;
        if (last_resp !== 32'h00BB00DD) err("byte-enable store");
        settle;

        // ---- random traffic
        phase(0, OPS, 0, NL, 50, NC, 100, 100, 0, 100);      // whole pool, fast memory
        phase(0, OPS/2, 0, NL, 50, NC, 100, 100, 40, 30);     // slow, stalling memory
        phase(0, OPS, 3, 3, 50, NC, 100, 100, 0, 100);       // three hot lines
        phase(0, OPS, 5, 1, 30, NC, 100, 40, 5, 60);         // one hot line, response backpressure
        phase(0, OPS/4, 0, NL, 90, NC, 100, 100, 60, 100);   // write heavy, long write-ack latency
        phase(0, OPS/4, 0, NL, 50, 1, 100, 100, 3, 80);      // a single core
        phase(0, OPS/2, 0, NL, 40, NC, 20, 100, 10, 80);     // light load

        // ---- lines of one L2 set, more than its ways, with slow write acknowledges: a dirty victim is
        //      wanted again while its writeback is still on the way. Then every word of those lines.
        g_stride = NS;
        phase(0, OPS/2, 2, NT, 70, NC, 100, 100, 25, 100);
        phase(5, NT*16, 2, NT, 0, NC, 100, 100, 0, 100);
        g_stride = 1;
        if (!SWEEP) phase(5, NL*16, 0, NL, 0, NC, 100, 100, 0, 100);

        // ---- counters in one line, checked from the responses alone
        for (int w = 0; w < 4; w++) op(w % NC, 1, 7, w, 0, 4'hF);
        for (int i = 0; i < 4*65536; i++) seen[i] = 0;
        phase(1, OPS/2, 7, 1, 0, NC, 100, 100, 0, 100);
        g_mode = 0; total = 0;
        for (int w = 0; w < 4; w++) begin
            op((w + 1) % NC, 0, 7, w, 0, 4'hF);
            total = total + last_resp; checks = checks + 1;
            for (int i = 0; i < last_resp; i++) if (!seen[w*65536 + i]) begin err("counter value never returned"); i = last_resp; end
        end
        if (total != OPS/2) err($sformatf("counters add up to %0d, expected %0d", total, OPS/2));

        // ---- sum and XOR of unique swaps, checked from host responses alone
        s8 = 0; x8 = 0; sum_w = 0; xor_w = 0; sum_r = 0; xor_r = 0;
        for (int w = 0; w < 8; w++) begin op(w % NC, 0, 11, w, 0, 4'hF); sum_w = sum_w + last_resp; xor_w = xor_w ^ last_resp; end
        phase(2, OPS/2, 11, 1, 0, NC, 100, 70, 0, 100);
        g_mode = 0;
        for (int w = 0; w < 8; w++) begin op((w + 3) % NC, 0, 11, w, 0, 4'hF); s8 = s8 + last_resp; x8 = x8 ^ last_resp; end
        checks = checks + 1;
        if (sum_w !== sum_r + s8 || xor_w !== (xor_r ^ x8)) err("swap sum or XOR mismatch");

        // ---- every line of the pool
        if (SWEEP) begin
            phase(3, NL, 0, 1, 100, NC, 100, 100, 2, 100);
            phase(4, NL, 0, 1, 0, NC, 100, 100, 2, 100);
        end

        // ---- reset in the middle of traffic, several times
        for (int i = 0; i < 4; i++) begin
            g_mode = 0; g_base = 0; g_lines = NL; g_wr = 60; g_cores = NC; g_rate = 100; g_rdy = 80; g_lat = 10; g_mem = 60;
            g_left = 1000000;
            repeat (700 + 311*i) @(negedge clk);
            reset_dut;
            phase(0, OPS/4, 0, NL, 50, NC, 100, 100, 2, 90);
        end

        // ---- final read: every word of the pool, or one word of each line of the large pool
        if (SWEEP) phase(4, NL, 0, 1, 0, NC, 100, 100, 0, 100);
        else       phase(5, NL*16, 0, NL, 0, NC, 100, 100, 0, 100);
        $display("%s: %0d checks, %0d errors, %0d L1 lines audited, longest operation %0d clocks", NAME, checks, errors, n_valid, max_lat);
        if (n_valid < 10) err("directory audit saw no lines");
        done = 1;
    end
endmodule

module tb_coherent_l2 #(parameter bit EXTENDED = 0);
    logic ports_done;
    integer port_checks, port_errors;
    cache_port_test ports(.go(1'b1), .done(ports_done), .checks(port_checks), .errors(port_errors));
    logic [2:0] done; int e0, e1, e2, c0, c1, c2; logic [2:0] go = 0; int bad = 0, tot;
    // small caches, few MSHRs: constant evictions and conflicts
    l2_harness #(.NC(4), .L1_SETS(4), .L1_WAYS(2), .L2_SETS(8), .L2_WAYS(4), .NM(3), .NWB(2),
                 .NT(8), .NS(16), .OPS(EXTENDED ? 10000 : 1200), .NAME("small")) h0 (.go(go[0]), .done(done[0]), .errors(e0), .checks(c0));
    // 16 cores whose L1s together exceed the L2
    l2_harness #(.NC(16), .L1_SETS(2), .L1_WAYS(4), .L2_SETS(8), .L2_WAYS(8), .NM(8), .NWB(4),
                 .NT(12), .NS(16), .OPS(EXTENDED ? 5000 : 256), .NAME("crowded")) h1 (.go(go[1]), .done(done[1]), .errors(e1), .checks(c1));
    // Default hardware: the extended sweep covers all 1024 sets. The ordinary sweep uses the low 16.
    l2_harness #(.NC(16), .L1_SETS(64), .L1_WAYS(4), .L2_SETS(1024), .L2_WAYS(8), .NM(16), .NWB(4),
                 .NT(12), .NS(EXTENDED ? 1024 : 16), .OPS(EXTENDED ? 5000 : 256), .SWEEP(1), .NAME("default")) h2 (.go(go[2]), .done(done[2]), .errors(e2), .checks(c2));
    initial begin
        wait (ports_done);
        go[0] = 1; wait (done[0]); go[1] = 1; wait (done[1]); go[2] = 1; wait (done[2]);
        $display("race coverage: refetch held by writeback %0d, PutM during probe %0d, upgrade lost %0d, MSHRs full %0d,",
                 h0.cov[0]+h1.cov[0]+h2.cov[0], h0.cov[1]+h1.cov[1]+h2.cov[1], h0.cov[2]+h1.cov[2]+h2.cov[2], h0.cov[3]+h1.cov[3]+h2.cov[3]);
        $display("  PutM held by lookup %0d, lookup held by PutM %0d, writeback buffer full %0d, owner had dropped line %0d,",
                 h0.cov[4]+h1.cov[4]+h2.cov[4], h0.cov[5]+h1.cov[5]+h2.cov[5], h0.cov[6]+h1.cov[6]+h2.cov[6], h0.cov[7]+h1.cov[7]+h2.cov[7]);
        $display("  back-invalidation %0d, grant stalled %0d, channel C stalled %0d, fill stalled %0d",
                 h0.cov[8]+h1.cov[8]+h2.cov[8], h0.cov[9]+h1.cov[9]+h2.cov[9], h0.cov[10]+h1.cov[10]+h2.cov[10], h0.cov[11]+h1.cov[11]+h2.cov[11]);
        for (int i = 0; i < 12; i++)
            if (h0.cov[i] + h1.cov[i] + h2.cov[i] == 0) begin bad = bad + 1; $display("FAIL: race %0d never reached", i); end
        tot = c0 + c1 + c2;
        // Lower bounds exclude responses during interrupted phases. Each completed
        // phase independently checks its exact response count in both workloads.
        $display("traffic responses: small %0d, crowded %0d, default %0d",
                 h0.total_responses, h1.total_responses, h2.total_responses);
        if (h0.total_responses < h0.OPS*7 + h0.NT*16 + 2*h0.NL*16 + 41 ||
            h1.total_responses < h1.OPS*7 + h1.NT*16 + 2*h1.NL*16 + 41 ||
            h2.total_responses < h2.OPS*7 + h2.NT*16 + 3*h2.NL + 41)
            $fatal(1, "FAIL insufficient traffic responses");
        if (EXTENDED && tot <= 100000) $fatal(1, "FAIL incomplete extended workload");
        if (e0 + e1 + e2 + port_errors + bad == 0)
            $display("PASS (%0d traffic checks, %0d port checks)", tot, port_checks);
        else $display("FAIL: %0d errors, %0d races missed, %0d traffic checks", e0 + e1 + e2 + port_errors, bad, tot);
        $finish;
    end
    initial begin #2000000000; $display("FAIL: timeout"); $finish; end
endmodule
