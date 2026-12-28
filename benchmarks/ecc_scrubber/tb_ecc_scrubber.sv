// Self-checking test bench for ecc_scrubber.
//
// Each instance has a model that predicts req_ready, the read answers, cfg_rdata and log_valid for every clock.
// It keeps the data and the wrong bits of each word separately, so it needs no encoder; the syndrome
// comes from the table of columns below. At the end of each part the raw memory is compared, too.
// Wrong bits come from the injection registers and from the outside, by flipping bits in the memory.
`timescale 1ns/1ps

module tb_ecc_scrubber;
    logic clk = 0;
    always #5 clk = !clk;
    logic [3:0] fin;
    int e0, e1, e2, e3;

    ecs_bench #(.AW(4),  .PATIENCE(1),   .KIND(0)) a (.clk, .finished(fin[0]), .errs(e0));   // resets, counters at their limits
    ecs_bench #(.AW(6),  .PATIENCE(5),   .KIND(1)) b (.clk, .finished(fin[1]), .errs(e1));   // random traffic
    ecs_bench #(.AW(13), .PATIENCE(16),  .KIND(2)) c (.clk, .finished(fin[2]), .errs(e2));   // default size, all 1 and 2 bit errors
    ecs_bench #(.AW(16), .PATIENCE(255), .KIND(3)) d (.clk, .finished(fin[3]), .errs(e3));   // largest size

    initial begin
        wait (&fin);
        if (e0 + e1 + e2 + e3 == 0) $display("PASS");
        else                        $display("FAIL: %0d errors", e0 + e1 + e2 + e3);
        $finish;
    end
    initial begin
        #60_000_000;
        $display("FAIL: timeout, finished %b", fin);
        $finish;
    end
endmodule

module ecs_bench #(
    parameter int AW = 4, parameter int PATIENCE = 1, parameter int KIND = 0
) (
    input  logic clk,
    output logic finished,
    output int   errs
);
    localparam int N = 1 << AW;

    // columns of data bits 0..63; bits of the same weight in order, each row 27 ones with the check bit
    localparam logic [0:511] TAB = {
        8'h07, 8'h0b, 8'h13, 8'h23, 8'h43, 8'h83, 8'h0d, 8'h15, 8'h25, 8'h45, 8'h85, 8'h19, 8'h29, 8'h49, 8'h89, 8'h31,
        8'h51, 8'h91, 8'h61, 8'ha1, 8'hc1, 8'h0e, 8'h16, 8'h26, 8'h46, 8'h86, 8'h1a, 8'h2a, 8'h4a, 8'h8a, 8'h32, 8'h52,
        8'h92, 8'h62, 8'ha2, 8'hc2, 8'h1c, 8'h2c, 8'h4c, 8'h8c, 8'h34, 8'h54, 8'h94, 8'h64, 8'ha4, 8'hc4, 8'h38, 8'h58,
        8'h98, 8'h68, 8'ha8, 8'hc8, 8'h70, 8'hb0, 8'hd0, 8'he0, 8'h1f, 8'h3e, 8'h7c, 8'hf8, 8'hf1, 8'he3, 8'hc7, 8'h8f};
    function automatic logic [7:0] col(input int b);
        col = (b < 64) ? TAB[8*b +: 8] : 8'(1 << (b - 64));
    endfunction
    function automatic logic [7:0] syndrome(input logic [71:0] w);
        syndrome = '0;
        for (int b = 0; b < 72; b++) if (w[b]) syndrome ^= col(b);
    endfunction
    // which single bit has this syndrome; -1: none
    int bit_of [0:255];
    initial begin
        for (int i = 0; i < 256; i++) bit_of[i] = -1;
        for (int b = 0; b < 72; b++) bit_of[col(b)] = b;
    end

    // ---- design ----
    logic          rst = 0, req_valid = 0, req_we = 0, cfg_we = 0;
    logic [AW-1:0] req_addr = 0;
    logic [63:0]   req_wdata = 0;
    logic [7:0]    req_strb = 0;
    logic [2:0]    cfg_addr = 0;
    logic [31:0]   cfg_wdata = 0;
    logic          req_ready, rd_valid, rd_ce, rd_ue, log_valid;
    logic [63:0]   rd_data;
    logic [31:0]   cfg_rdata;
    ecc_scrubber #(.AW(AW), .PATIENCE(PATIENCE)) dut (.*);

    task automatic fail(input string what);
        errs++;
        if (errs <= 20) $display("ERROR AW=%0d clock %0d: %s", AW, t, what);
    endtask

    // =============================== model ===============================
    // One call per clock, just before the edge that ends clock t.
    int t = 0;
    int known = 0;                              // clocks since the first reset
    logic [63:0] md [0:N-1];                    // intended data
    logic [71:0] me [0:N-1];                    // wrong bits of the stored word
    // operation waiting for the memory
    logic        hv = 0, hinj;
    int          hop, ha;
    logic [63:0] hd;
    logic [7:0]  hst;
    // operations under way, by the clock in which they end (modulo 8)
    logic        xv [0:7], xce [0:7], xue [0:7], xw [0:7], xinj [0:7];
    int          xop [0:7], xa [0:7];
    logic [63:0] xd [0:7];
    logic [71:0] xe [0:7];
    logic [7:0]  xs [0:7];
    // registers
    logic        on = 0, arm = 0, taken = 0, ovf = 0, pend = 0;
    int          intv = 0, nce = 0, nue = 0, sweeps = 0, saddr = 0, ini = 0, next_due = 0, since = 0;
    logic [71:0] mask = 0;
    logic [31:0] lq [0:15];
    int          lr = 0, ln = 0;
    logic [31:0] m_rdata;
    // bits flipped from outside in this clock
    logic        fl_v = 0;
    int          fl_a = 0;
    logic [71:0] fl_m = 0;

    // coverage
    int c_rd, c_ce[0:2], c_ue[0:2], c_stall[0:2], c_urgent, c_drop, c_ovf, c_fullpop, c_clrev, c_clrovf, c_again, c_inj, c_inj2,
        c_poison, c_strb0, c_multi, c_mis, c_alias, c_fullbad, c_sat, c_rst, c_rst_busy, c_rst_arm, c_rst_init, c_scrubs, c_clrfull[0:1];

    task automatic model;
        logic stall, urgent, ready, need, take_h, take_s, clr, popped;
        logic [71:0] e;
        logic [63:0] raw, res;
        logic [7:0]  syn;
        int   s, k, b;

        // writes of the clock before, then flips of this clock
        s = (t + 7) % 8;
        if (xv[s] && xw[s]) begin md[xa[s]] = xd[s]; me[xa[s]] = xe[s]; end
        xv[s] = 0;
        if (fl_v) me[fl_a] ^= fl_m;

        // ---- outputs of this clock ----
        s = t % 8;
        if (known > 0) begin
            if (rd_valid !== (xv[s] && xop[s] == 0)) fail("rd_valid");
            else if (rd_valid) begin
                c_rd++;
                if (rd_data !== xd[s]) fail($sformatf("rd_data %h, expected %h", rd_data, xd[s]));
                if (rd_ce !== xce[s] || rd_ue !== xue[s]) fail($sformatf("flags %b%b, expected %b%b", rd_ce, rd_ue, xce[s], xue[s]));
            end
            if (log_valid !== (ln != 0)) fail("log_valid");
        end
        if (known > 1 && cfg_rdata !== m_rdata) fail($sformatf("cfg_rdata %h, expected %h", cfg_rdata, m_rdata));

        // ---- the operation at the memory ----
        stall = 0;
        need = hst != 8'hFF;
        if (hv && need)
            for (int i = 0; i < 3; i++) begin
                k = (t + i) % 8;
                if (xv[k] && xop[k] == 1 && xa[k] == ha) begin stall = 1; if (!rst) c_stall[i]++; end
            end
        if (hv && !stall) begin
            k = (t + 3) % 8;
            e = me[ha]; syn = syndrome(e); b = bit_of[syn];
            xv[k] = 1; xop[k] = hop; xa[k] = ha; xs[k] = syn; xinj[k] = hinj;
            xce[k] = need && syn != 0 && b >= 0;
            xue[k] = need && syn != 0 && b < 0;
            if (need && $countones(e) == 1 && !xce[k] || need && $countones(e) == 2 && !xue[k]) fail("table of the bench");
            raw = md[ha] ^ e[63:0];
            if (xce[k] && b < 64) raw[b] = !raw[b];
            for (int i = 0; i < 8; i++) res[8*i +: 8] = hst[i] ? hd[8*i +: 8] : raw[8*i +: 8];
            xd[k] = res;
            xw[k] = hop == 1 || xce[k];
            xe[k] = (xue[k] ? 72'h3_0000_0000_0000_0000 : 72'h0) ^ (hinj ? mask : 72'h0);
            if (!rst) begin
                if (need && $countones(e) > 2) begin c_multi++; if (xce[k]) c_mis++; if (syn == 0) c_alias++; end
                if (!need && e != 0) c_fullbad++;
                if (hop == 1 && hst == 0) c_strb0++;
                if (hop == 1 && xue[k]) c_poison++;
                if (xce[k]) for (int i = 0; i < 3; i++) if (xv[(t+i)%8] && xce[(t+i)%8] && xop[(t+i)%8] != 1 && xa[(t+i)%8] == ha) c_again++;
            end
        end

        // ---- arbitration ----
        if (!on || ini > 0) pend = 0;
        urgent = pend && t - since >= PATIENCE;
        ready  = ini == 0 && !stall && !urgent;
        if (known > 0 && req_ready !== ready) fail($sformatf("req_ready %b", req_ready));
        take_h = req_valid && ready;
        take_s = pend && !stall && (urgent || !req_valid);
        if (urgent && req_valid && !rst) c_urgent++;

        // ---- value of cfg_rdata in the next clock ----
        case (cfg_addr)
            0: m_rdata = {16'(intv), 15'd0, on};
            1: m_rdata = mask[31:0];
            2: m_rdata = mask[63:32];
            3: m_rdata = {23'd0, arm, mask[71:64]};
            4: m_rdata = {16'(nue), 16'(nce)};
            5: m_rdata = {16'(sweeps), 16'(saddr)};
            6: m_rdata = ln != 0 ? lq[lr] : 0;
            7: m_rdata = {19'd0, 5'(ln), 6'd0, ovf, ini > 0};
        endcase

        // ---- events of the operation that ends ----
        clr = cfg_we && cfg_addr == 0 && cfg_wdata[1];
        if (clr && !rst) begin
            if (xv[s] && (xce[s] || xue[s])) c_clrev++;
            if (ovf) c_clrovf++;
            if (xv[s] && xce[s] && nce == 65535) c_clrfull[0]++;
            if (xv[s] && xue[s] && nue == 65535) c_clrfull[1]++;
        end
        if (clr) begin nce = 0; nue = 0; ovf = 0; end
        popped = cfg_we && cfg_addr == 6 && ln > 0;
        if (popped) begin lr = (lr + 1) % 16; ln--; end
        if (xv[s] && (xce[s] || xue[s])) begin
            if (xce[s] && nce < 65535) nce++; else if (xce[s] && !rst) c_sat |= 1;
            if (xue[s] && nue < 65535) nue++; else if (xue[s] && !rst) c_sat |= 2;
            if (!rst) begin if (xce[s]) c_ce[xop[s]]++; else c_ue[xop[s]]++; end
            if (ln < 16) begin
                if (popped && ln == 15 && !rst) c_fullpop++;
                lq[(lr + ln) % 16] = {1'b1, xue[s], 2'(xop[s]), 4'd0, xs[s], 16'(xa[s])};
                ln++;
            end else begin ovf = 1; if (!rst) c_ovf++; end
        end

        // ---- next operation ----
        if (!stall) begin
            hv = 0; hinj = 0; hst = 0; hop = 2;
            if (ini > 0)     begin hv = 1; hop = 1; ha = N - ini; hd = 0; hst = 8'hFF; end
            else if (take_h) begin
                hv = 1; hop = req_we ? 1 : 0; ha = req_addr; hd = req_wdata; hst = req_we ? req_strb : 8'h00;
                hinj = req_we && arm && !taken;
                if (req_we && arm && taken && !rst) c_inj2++;
                if (hinj) begin taken = 1; if (!rst) c_inj++; end
            end else if (take_s) begin hv = 1; ha = saddr; end
        end

        // ---- scrub times ----
        if (take_s) begin
            pend = 0;
            if (!rst) c_scrubs++;
            saddr++;
            if (saddr == N) begin saddr = 0; sweeps = (sweeps + 1) % 65536; end
        end
        if (!on || ini > 0) next_due = t + 1;
        else if (t == next_due) begin
            if (pend) begin if (!rst) c_drop++; end
            else begin pend = 1; since = t + 1; end
            next_due = t + intv + 1;
        end
        if (ini > 0) ini--;

        // ---- register writes ----
        if (cfg_we && cfg_addr == 0) begin on = cfg_wdata[0]; intv = cfg_wdata[31:16]; end
        if (cfg_we && !arm)
            case (cfg_addr)
                1: mask[31:0]  = cfg_wdata;
                2: mask[63:32] = cfg_wdata;
                3: begin mask[71:64] = cfg_wdata[7:0]; arm = cfg_wdata[8]; end
                default: ;
            endcase
        if (xv[s] && xinj[s]) begin arm = 0; taken = 0; end

        if (rst) begin
            c_rst++;
            if (known > 0) begin
                if (xv[(t+1)%8] || xv[(t+2)%8] || xv[(t+3)%8]) c_rst_busy++;
                if (arm) c_rst_arm++;
                if (ini > 0) c_rst_init++;
            end
            // the write that ends in the reset clock still happens; it does not matter, the memory is cleared
            for (int i = 0; i < 8; i++) if (i != s) xv[i] = 0;
            hv = 0; on = 0; arm = 0; taken = 0; ovf = 0; pend = 0; intv = 0; nce = 0; nue = 0; sweeps = 0; saddr = 0;
            mask = 0; ln = 0; lr = 0; ini = N;
            if (known == 0) known = 1;
        end else if (known > 0) known++;
        t++;
    endtask
    initial for (int i = 0; i < 8; i++) xv[i] = 0;
    always @(posedge clk) if (!finished) model;

    // ---- raw memory against the model, when nothing is under way ----
    task automatic compare;
        logic [71:0] w;
        for (int i = 0; i < N; i++) begin
            w = {8'd0, md[i]};
            w = {syndrome(w), md[i]} ^ me[i];
            if (dut.mem[i] !== w) fail($sformatf("word %0d is %h, expected %h", i, dut.mem[i], w));
        end
    endtask

    // =============================== stimulus ===============================
    // Everything changes at the falling edge.
    int p_req, p_wr, p_full, p_flip, p_cfg, p_near, p_rst, span;
    task automatic idle(input int n);
        repeat (n) begin
            req_valid = 0; cfg_we = 0; rst = 0; fl_v = 0;
            @(negedge clk);
        end
    endtask
    function automatic logic pct(input int p);
        pct = ($urandom % 100) < p;
    endfunction
    task automatic flip(input int a, input logic [71:0] m);
        fl_v = 1; fl_a = a; fl_m = m;
        dut.mem[a] = dut.mem[a] ^ m;
    endtask
    function automatic logic [71:0] some_bits(input int n);
        some_bits = 0;
        for (int i = 0; i < n; i++) some_bits[$urandom % 72] = 1;
    endfunction
    int la = 0;
    task automatic random_clocks(input int n);
        repeat (n) begin
            req_valid = pct(p_req);
            req_we    = pct(p_wr);
            req_addr  = pct(p_near) ? AW'(la) : AW'($urandom % span);
            la        = req_addr;
            req_wdata = {$urandom, $urandom};
            req_strb  = pct(p_full) ? 8'hFF : pct(20) ? 8'h00 : 8'($urandom);
            cfg_we    = pct(p_cfg);
            cfg_addr  = $urandom;
            cfg_wdata = $urandom;
            if (cfg_addr == 0) cfg_wdata = {16'($urandom % (pct(50) ? 4 : 40)), 14'd0, pct(20), pct(85)};
            if (cfg_addr == 1 || cfg_addr == 2) cfg_wdata = pct(60) ? 0 : 1 << ($urandom % 32);
            if (cfg_addr == 3) cfg_wdata = {23'd0, pct(70), pct(60) ? 8'd0 : 8'(1 << ($urandom % 8))};
            fl_v = 0;
            if (pct(p_flip)) flip(pct(50) ? la : $urandom % span, some_bits(pct(70) ? 1 : pct(70) ? 2 : 3 + $urandom % 4));
            rst = pct(p_rst) && pct(20);
            @(negedge clk);
        end
        req_valid = 0; cfg_we = 0; fl_v = 0; rst = 0;
    endtask
    task automatic reg_write(input int a, input logic [31:0] d);
        cfg_we = 1; cfg_addr = a; cfg_wdata = d;
        @(negedge clk);
        cfg_we = 0;
    endtask
    task automatic request(input logic we, input int a, input logic [63:0] d, input logic [7:0] s);
        logic r;
        req_valid = 1; req_we = we; req_addr = a; req_wdata = d; req_strb = s;
        r = 0;
        while (!r) begin
            #4 r = req_ready;                   // just before the edge
            @(negedge clk);
        end
        req_valid = 0;
    endtask
    task automatic wait_ready;
        req_valid = 0;
        while (!req_ready) @(negedge clk);
    endtask
    task automatic quiet;                       // scrubber off, pipeline empty
        reg_write(0, 0);
        idle(10);
    endtask

    int found;
    task automatic need_cov(input string what, input int n, input int least);
        $display("  AW=%0d %s: %0d", AW, what, n);
        if (n < least) fail($sformatf("coverage of '%s'", what));
    endtask

    initial begin
        finished = 0; errs = 0;
        @(negedge clk);
        if (KIND != 0) idle(3);
        rst = 1; @(negedge clk); rst = 0;       // one clock
        p_req = 80; p_wr = 40; p_full = 40; p_flip = 5; p_cfg = 20; p_near = 40; p_rst = 0; span = N;

        case (KIND)
        0: begin
            random_clocks(20000);
            quiet; compare;
            // one-clock resets at random times, everything else going on; long and short runs between them
            p_rst = 10; p_flip = 10; random_clocks(80000);
            p_rst = 25; random_clocks(30000);
            p_rst = 0;  idle(N + 5); compare;
            // the state after one reset, looked at word by word
            for (int i = 0; i < 400; i++) begin
                random_clocks(20 + i % 60);
                rst = 1; req_valid = 1; req_we = 1; cfg_we = 1; cfg_addr = i; cfg_wdata = 32'h0003_01FD; @(negedge clk); rst = 0;
                req_valid = 0; cfg_we = 0;
                if (i % 2) begin                // the first operations are byte writes; mask and arm bit must be gone
                    wait_ready;
                    for (int k = 0; k < 4; k++) request(1, k, {$urandom, $urandom}, 8'h0F);
                end
                for (int k = 0; k < 8; k++) begin cfg_addr = k; idle(1); end
                idle(N); compare;
            end
            // scrubbing without pause, all words uncorrectable, until that counter stops
            quiet;
            for (int i = 0; i < N; i++) begin flip(i, 72'h11); @(negedge clk); end
            fl_v = 0;
            reg_write(0, 32'h3);
            cfg_addr = 4;
            idle(66000);
            reg_write(0, 32'h3);                // cleared while it is full and events go on
            cfg_addr = 4;
            idle(8);
            quiet;
            for (int i = 0; i < N; i++) request(1, i, {$urandom, $urandom}, 8'hFF);
            // more than 65535 corrected errors, register 4 watched
            cfg_addr = 4;
            for (int i = 0; i < 65800; i++) begin
                flip(i % N, 72'd1 << (i % 72));
                req_valid = 1; req_we = 0; req_addr = i;
                @(negedge clk);
            end
            // the same clear for this counter
            for (int i = 0; i < 40; i++) begin
                flip(i % N, 72'd1 << (i % 72));
                req_addr = i;
                cfg_we = i == 20; cfg_addr = cfg_we ? 0 : 4; cfg_wdata = 32'h2;
                @(negedge clk);
            end
            cfg_addr = 4;
            idle(8);
            // the sweep counter, set close to its limit in design and model
            dut.sweeps = 16'd65530; sweeps = 65530;
            reg_write(0, 32'h1);
            cfg_addr = 5;
            idle(N * 20);
            // long intervals: read back, then the next address to scrub is watched for several periods
            quiet;
            reg_write(0, 32'hFFFF_0000);
            cfg_addr = 0; idle(3);
            found = c_scrubs;
            reg_write(0, {16'd1000, 16'h0001});
            cfg_addr = 5; idle(5005);
            reg_write(0, {16'hFFFF, 16'h0001});
            cfg_addr = 5; idle(140000);
            need_cov("scrubs at long intervals", c_scrubs - found, 6);
            quiet;
            found = c_sat;
            need_cov("counters at 65535", found == 3, 1);
            need_cov("corrected-error counter cleared at 65535 with an event", c_clrfull[0], 1);
            need_cov("uncorrectable-error counter cleared at 65535 with an event", c_clrfull[1], 1);
            need_cov("sweeps modulo 65536", sweeps > 0 && sweeps < 20, 1);
            need_cov("resets", c_rst, 3000);
            need_cov("resets with operations under way", c_rst_busy, 1000);
            need_cov("resets with the injection armed", c_rst_arm, 100);
            need_cov("resets during the initialisation", c_rst_init, 300);
        end
        1: begin
            random_clocks(30000);
            p_near = 80; p_req = 100; random_clocks(30000);
            p_cfg = 60;  random_clocks(30000);
            p_wr = 5; p_flip = 60; p_near = 60; random_clocks(30000);
            p_req = 100; p_cfg = 1; p_flip = 1; random_clocks(30000);
            p_req = 10; p_cfg = 5; random_clocks(30000);
            quiet; compare;
        end
        2: begin
            wait_ready;
            idle(5);
            compare;
            // every single and every double error in a stored word, by injection
            for (int i = 0; i < 72; i++)
                for (int j = i; j < 72; j++) begin
                    logic [71:0] m;
                    int          a;
                    m = (72'd1 << i) | (72'd1 << j);
                    a = $urandom;
                    reg_write(1, m[31:0]); reg_write(2, m[63:32]); reg_write(3, {24'd1, m[71:64]});
                    request(1, a, {$urandom, $urandom}, 8'hFF);
                    request(0, a, 0, 0);
                    if (j == i) request(0, a, 0, 0);
                    reg_write(6, 0);
                    idle(8);
                    if (j > i && c_ue[0] != found + 1 || j == i && c_ue[0] != found) fail("double error not reported");
                    found = c_ue[0];
                end
            need_cov("double errors", c_ue[0], 72*71/2);
            need_cov("single errors", c_ce[0], 72);
            random_clocks(40000);
            quiet;
            // one sweep mends every word with one wrong bit
            for (int i = 0; i < N; i++) begin flip(i, me[i] | 72'd1 << (i % 72) ); @(negedge clk); end
            fl_v = 0;
            for (int i = 0; i < N; i++) request(1, i, {$urandom, $urandom}, 8'hFF);
            for (int i = 0; i < N; i++) begin flip(i, 72'd1 << (i % 72)); @(negedge clk); end
            fl_v = 0;
            idle(5);
            reg_write(0, 32'h3);
            idle(N + 10);
            quiet;
            found = 0;
            for (int i = 0; i < N; i++) if (me[i] != 0) found++;
            if (found != 0) fail("words not mended by one sweep");
            compare;
        end
        default: begin
            p_near = 20;
            random_clocks(N + 20);
            span = 8; random_clocks(10000);
            p_req = 100; p_cfg = 0;
            reg_write(0, 32'h0000_0001);
            random_clocks(10000);
            for (int i = 0; i < 2000; i++) request($urandom, 16'hFFF0 + $urandom % 32, {$urandom, $urandom}, $urandom);
            quiet; compare;
        end
        endcase

        need_cov("reads", c_rd, 1000);
        need_cov("requests displaced by a scrub", c_urgent, KIND == 0 ? 0 : 20);
        if (KIND < 2) begin
            for (int i = 0; i < 3; i++) begin
                need_cov($sformatf("corrected, operation %0d", i), c_ce[i], 100);
                need_cov($sformatf("uncorrectable, operation %0d", i), c_ue[i], 100);
                need_cov($sformatf("waits, write %0d clocks from its end", i), c_stall[i], 100);
            end
            need_cov("scrubs dropped", c_drop, 100);
            need_cov("log entries dropped", c_ovf, 100);
            need_cov("full log emptied and filled in one clock", c_fullpop, 10);
            need_cov("cleared with an event", c_clrev, 20);
            need_cov("overflow cleared", c_clrovf, 20);
            need_cov("error counted again", c_again, 20);
            need_cov("injections", c_inj, 100);
            need_cov("writes behind an injection", c_inj2, 20);
            need_cov("merged into an uncorrectable word", c_poison, 100);
            need_cov("writes without strobes", c_strb0, 100);
            need_cov("three or more wrong bits", c_multi, 100);
            need_cov("miscorrected", c_mis, 20);
            need_cov("full writes over wrong bits", c_fullbad, 100);
        end
        $display("AW=%0d: %0d clocks, %0d reads, %0d scrubs, %0d errors", AW, t, c_rd, c_scrubs, errs);
        finished = 1;
    end
endmodule
