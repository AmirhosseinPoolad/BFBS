// Self-checking test bench for ecc_scrubber.
//
// Each instance has a model that predicts req_ready, the read answers, cfg_rdata and log_valid for every clock.
// It keeps the data and the wrong bits of each word separately, so it needs no encoder; the syndrome
// comes from the table of columns below. At the end of each part the raw memory is compared, too.
// Wrong bits come from the injection registers and from the outside, by flipping bits in the memory.
//
// The default run decides the corners by construction: address compares and log addresses bit by bit, all 256 syndromes,
// all strobes, resets with every register at a set value, counters preset next to each carry and to their limit.
// With the plusarg FULL the random parts are longer, and both event counters also count to 65535 by themselves.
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
        #20_000_000;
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
        if (errs == 100) begin $display("FAIL: stopped after 100 errors"); $finish; end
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
        c_poison, c_strb0, c_multi, c_mis, c_alias, c_fullbad, c_sat, c_rst, c_rst_busy, c_rst_arm, c_rst_init, c_scrubs, c_clrfull[0:1],
        c_rst_set[0:1], c_rst_last[0:1], c_logaddr;
    logic [AW-1:0] near [0:2];                  // address bits that alone kept an operation from waiting, by distance
    logic [255:0]  syn_seen = 0, strb_seen = 0; // syndromes met by reads; strobes of writes offered behind a write to the same word
    initial for (int i = 0; i < 3; i++) near[i] = 0;

    task automatic model;
        logic stall, urgent, ready, need, take_h, take_s, clr, popped;
        logic [71:0] e;
        logic [63:0] raw, res;
        logic [7:0]  syn;
        int   s, k, b;

        if (rst && known > 0) begin             // what a reset meets
            if (ini == 1 || ini == 2) c_rst_last[ini - 1]++;
            if (on && intv == 65535 && mask == '1 && arm && nce == 65535 && nue == 65535 && sweeps == 65535 && saddr == N - 1 &&
                ln == 16 && lr == 15 && ovf) c_rst_set[taken]++;
        end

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
                if (xv[k] && xop[k] == 1 && !rst && $countones(xa[k] ^ ha) == 1) near[i] |= AW'(xa[k] ^ ha);
            end
        if (hv && hop == 1 && !rst)
            for (int i = 0; i < 3; i++) if (xv[(t+i)%8] && xop[(t+i)%8] == 1 && xa[(t+i)%8] == ha) strb_seen[hst] = 1;
        if (hv && !stall) begin
            k = (t + 3) % 8;
            e = me[ha]; syn = syndrome(e); b = bit_of[syn];
            if (hop == 0 && !rst) syn_seen[syn] = 1;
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
    int seed = 32'h2024_0000 + KIND;            // a sequence of its own for each instance
    function automatic int unsigned rnd();
        rnd = $random(seed);
    endfunction
    // Everything changes at the falling edge.
    int p_req, p_wr, p_full, p_flip, p_cfg, p_near, p_rst, span;
    task automatic idle(input int n);
        repeat (n) begin
            req_valid = 0; cfg_we = 0; rst = 0; fl_v = 0;
            @(negedge clk);
        end
    endtask
    function automatic logic pct(input int p);
        pct = (rnd() % 100) < p;
    endfunction
    task automatic flip(input int a, input logic [71:0] m);
        fl_v = 1; fl_a = a; fl_m = m;
        dut.mem[a] = dut.mem[a] ^ m;
    endtask
    function automatic logic [71:0] some_bits(input int n);
        some_bits = 0;
        for (int i = 0; i < n; i++) some_bits[rnd() % 72] = 1;
    endfunction
    int la = 0;
    task automatic random_clocks(input int n);
        repeat (n) begin
            req_valid = pct(p_req);
            req_we    = pct(p_wr);
            req_addr  = pct(p_near) ? AW'(la) : AW'(rnd() % span);
            la        = req_addr;
            req_wdata = {rnd(), rnd()};
            req_strb  = pct(p_full) ? 8'hFF : pct(20) ? 8'h00 : 8'(rnd());
            cfg_we    = pct(p_cfg);
            cfg_addr  = rnd();
            cfg_wdata = rnd();
            if (cfg_addr == 0) cfg_wdata = {16'(rnd() % (pct(50) ? 4 : 40)), 14'(rnd()), pct(20), pct(85)};
            if (cfg_addr == 1 || cfg_addr == 2) cfg_wdata = pct(60) ? 0 : 1 << (rnd() % 32);
            if (cfg_addr == 3) cfg_wdata = {23'(rnd()), pct(70), pct(60) ? 8'd0 : 8'(1 << (rnd() % 8))};
            fl_v = 0;
            if (pct(p_flip)) flip(pct(50) ? la : rnd() % span, some_bits(pct(70) ? 1 : pct(70) ? 2 : 3 + rnd() % 4));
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

    // ---- corners, decided one by one ----
    function automatic logic [63:0] rnd64();
        rnd64 = {rnd(), rnd()};
    endfunction
    // A read 1, 2 or 3 clocks behind a write to an address that differs in one bit: it must not wait.
    task automatic near_addresses;
        int a;
        quiet;
        for (int g = 0; g < 3; g++)
            for (int k = 0; k < AW; k++) begin
                a = rnd() % N;
                request(1, a, rnd64(), 8'hFF);
                repeat (g) request(0, a ^ (N - 1), 0, 0);
                request(0, a ^ (1 << k), 0, 0);
                repeat (3) request(0, a ^ (N - 1), 0, 0);
            end
        for (int i = 0; i < 3; i++) need_cov($sformatf("address bits decided, distance %0d", i + 1), $countones(near[i]), AW);
    endtask
    // Every syndrome, by wrong check bits; the data words are the 64 unit vectors, which the raw compare looks at.
    task automatic all_syndromes;
        quiet;
        for (int i = 0; i < 256; i++) begin
            request(1, i, 64'd1 << (i % 64), 8'hFF);
            idle(5);
            if (i % N == N - 1 || i == 255) compare;
            flip(i % N, {8'(i), 64'd0}); @(negedge clk); fl_v = 0;
            request(0, i, 0, 0);
        end
        idle(5); compare;
        need_cov("syndromes", $countones(syn_seen), 256);
    endtask
    // Every set of strobes directly behind a write to the same word, then over a word with one wrong bit.
    task automatic all_strobes;
        quiet;
        for (int i = 0; i < 256; i++) begin
            request(1, i, rnd64(), 8'hFF);
            request(1, i, rnd64(), i);
            request(0, i, 0, 0);
            idle(4);
            flip(i % N, 72'd1 << (i % 72)); @(negedge clk); fl_v = 0;
            request(1, i, rnd64(), i);
            request(0, i, 0, 0);
        end
        idle(5); compare;
        need_cov("strobes behind a write", $countones(strb_seen), 256);
    endtask
    // Log entries of the addresses with one bit set and with one bit clear.
    task automatic log_addresses;
        int a;
        quiet;
        repeat (17) reg_write(6, 0);
        for (int i = 0; i < 2 * AW; i++) begin
            a = (1 << (i % AW)) ^ (i < AW ? 0 : N - 1);
            request(1, a, rnd64(), 8'hFF);
            idle(4);
            flip(a, 72'd1 << (i % 72)); @(negedge clk); fl_v = 0;
            request(0, a, 0, 0);
            idle(5);
            cfg_addr = 6; idle(2);
            if (ln == 1 && m_rdata[15:0] == 16'(a)) c_logaddr++;
            reg_write(6, rnd());
        end
        need_cov("log entries, address bit by bit", c_logaddr, 2 * AW);
    endtask
    task automatic read_registers;
        for (int k = 0; k < 8; k++) begin cfg_addr = k; idle(1); end
        idle(1);
    endtask
    // An uncorrectable word at address 1, read n times.
    task automatic read_bad(input int n);
        request(1, 1, rnd64(), 8'hFF);
        idle(4);
        flip(1, 72'h11); @(negedge clk); fl_v = 0;
        repeat (n) request(0, 1, 0, 0);
        idle(5);
    endtask
    // Bits without a function, read-only registers, and registers 1..3 while the injection is armed.
    task automatic register_corners;
        quiet;
        request(1, 2, rnd64(), 8'hFF); idle(4);
        flip(2, 72'h10); @(negedge clk); fl_v = 0;
        request(0, 2, 0, 0);
        read_bad(20);                           // counters, log and overflow flag not zero
        reg_write(0, 32'h0000_FFFC); read_registers;
        reg_write(3, 32'hFFFF_FEFF); read_registers;
        for (int k = 1; k < 8; k++) begin       // bit 1 clears in register 0 only
            reg_write(k, k == 3 ? 32'h2 : k == 6 ? rnd() : 32'hFFFF_FFFF); read_registers;
        end
        reg_write(0, 32'h2); read_registers;
        for (int k = 0; k < 2; k++) begin
            reg_write(1, k ? 32'h0000_0001 : 32'h0); reg_write(2, k ? 32'h0 : 32'h8000_0000); reg_write(3, 32'h0000_0100);
            for (int j = 1; j < 4; j++) reg_write(j, 32'hFFFF_FEFF ^ (k ? 32'h0 : 32'h1FF));
            read_registers;
            request(1, 3, rnd64(), 8'hFF); request(0, 3, 0, 0); idle(4);
            read_registers;
        end
    endtask
    // One reset clock with every register at a set value. since_wr: clocks since the armed write was taken, 0: not yet.
    task automatic loaded_reset(input int since_wr, input logic twice);
        quiet;
        wait_ready;
        read_bad(20);
        while (lr != 15) reg_write(6, 0);       // full, so there are enough entries
        read_bad(20);
        reg_write(1, '1); reg_write(2, '1); reg_write(0, 32'hFFFF_FFFD);
        idle(8);                                // the first scrub is over, the next one far away
        dut.n_ce = '1; dut.n_ue = '1; dut.sweeps = '1; dut.scrub_addr = '1;
        nce = 65535; nue = 65535; sweeps = 65535; saddr = N - 1;
        reg_write(3, '1);
        repeat (4) request(0, 4, 0, 0);
        if (since_wr > 0) request(1, 5, rnd64(), 8'hFF);
        repeat (since_wr - 1) request(0, 4, 0, 0);
        rst = 1; req_valid = 1; req_we = 0; req_addr = 1; cfg_we = 1; cfg_addr = 0; cfg_wdata = 32'hFFFF_FFFD;
        @(negedge clk);
        rst = 0; req_valid = 0; cfg_we = 0;
        read_registers;
        if (twice)                              // two more, in the last but one and in the last clock of the initialisation
            for (int k = 2; k > 0; k--) begin
                while (ini > k) idle(1);
                rst = 1; @(negedge clk); rst = 0;
            end
        wait_ready;
        idle(6);
        compare;
        // byte writes, then one injection and its log entry
        for (int k = 0; k < 4; k++) request(1, k, rnd64(), 8'h0F);
        idle(5);
        reg_write(1, 32'h4); reg_write(2, 0); reg_write(3, 32'h100);
        request(1, 6, rnd64(), 8'hFF); request(0, 6, 0, 0);
        idle(6);
        read_registers;
        reg_write(6, 0);
        read_registers;
    endtask
    // The counters around each carry, one bit away from their limit, at the limit, and cleared there.
    task automatic one_each(input logic clr);   // one corrected, one uncorrectable read; cleared in the clock of either
        for (int u = 0; u < 2; u++) begin
            if (u == 0) begin flip(2, 72'h1); @(negedge clk); fl_v = 0; end
            request(0, u ? 1 : 2, 0, 0);
            idle(3);
            if (clr) reg_write(0, 32'h2);
            cfg_addr = 4; idle(4);
            if (clr && u == 0) begin dut.n_ce = '1; dut.n_ue = '1; nce = 65535; nue = 65535; end
        end
    endtask
    task automatic counter_corners;
        quiet;
        request(1, 2, rnd64(), 8'hFF);
        read_bad(1);
        for (int i = 0; i < 33; i++) begin
            nce = i < 16 ? (1 << i) - 1 : i < 32 ? 65535 ^ (1 << (i - 16)) : 65534; nue = nce;
            dut.n_ce = nce; dut.n_ue = nue;
            one_each(0);
        end
        one_each(0);
        one_each(1);
        request(1, 1, 0, 8'hFF);
        for (int i = 0; i < 17; i++) begin      // the sweep counter
            sweeps = (1 << i) - 1; saddr = N - 1;
            dut.sweeps = sweeps; dut.scrub_addr = '1;
            reg_write(0, 32'hFFFF_0001);
            cfg_addr = 5; idle(6);
            quiet;
        end
    endtask

    logic full;
    initial begin
        finished = 0; errs = 0;
        full = $test$plusargs("FULL");
        @(negedge clk);
        if (KIND != 0) idle(3);
        rst = 1; @(negedge clk); rst = 0;       // one clock
        p_req = 80; p_wr = 40; p_full = 40; p_flip = 5; p_cfg = 20; p_near = 40; p_rst = 0; span = N;

        case (KIND)
        0: begin
            random_clocks(full ? 20000 : 6000);
            quiet; compare;
            near_addresses; all_syndromes; all_strobes; log_addresses; register_corners; counter_corners;
            for (int i = 0; i < 10; i++) loaded_reset(i % 5, i > 4);
            need_cov("resets with all registers set, injection armed", c_rst_set[0], 2);
            need_cov("resets with all registers set, armed write under way", c_rst_set[1], 8);
            need_cov("resets in the last clock of the initialisation", c_rst_last[0], 5);
            need_cov("resets in the last but one", c_rst_last[1], 5);
            // one-clock resets at random times, everything else going on; long and short runs between them
            p_rst = 10; p_flip = 10; random_clocks(full ? 80000 : 30000);
            p_rst = 25; p_cfg = 40; random_clocks(full ? 30000 : 16000); p_cfg = 20;
            p_rst = 0;  idle(N + 5); compare;
            // the state after one reset, looked at word by word
            for (int i = 0; i < (full ? 400 : 120); i++) begin
                random_clocks(20 + i % 60);
                rst = 1; req_valid = 1; req_we = 1; cfg_we = 1; cfg_addr = i; cfg_wdata = 32'h0003_01FD; @(negedge clk); rst = 0;
                req_valid = 0; cfg_we = 0;
                if (i % 2) begin                // the first operations are byte writes; mask and arm bit must be gone
                    wait_ready;
                    for (int k = 0; k < 4; k++) request(1, k, {rnd(), rnd()}, 8'h0F);
                end
                for (int k = 0; k < 8; k++) begin cfg_addr = k; idle(1); end
                idle(N); compare;
            end
            if (full) begin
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
                for (int i = 0; i < N; i++) request(1, i, {rnd(), rnd()}, 8'hFF);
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
            end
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
            for (int k = 0; k < 10; k++) begin
                reg_write(0, {16'(1 << k), 16'h0001});
                cfg_addr = 5; idle((2 << k) + 8);
                quiet;
            end
            reg_write(0, {16'hFFFF, 16'h0001});
            cfg_addr = 5; idle(full ? 140000 : 65550);
            need_cov("scrubs at intervals of 1 to 512 and 65535", c_scrubs - found, 32);
            quiet;
            found = c_sat;
            need_cov("counters at 65535", found == 3, 1);
            need_cov("corrected-error counter cleared at 65535 with an event", c_clrfull[0], 1);
            need_cov("uncorrectable-error counter cleared at 65535 with an event", c_clrfull[1], 1);
            need_cov("sweeps modulo 65536", sweeps > 0 && sweeps < 20, 1);
            need_cov("resets", c_rst, full ? 3000 : 800);
            need_cov("resets with operations under way", c_rst_busy, full ? 1000 : 500);
            need_cov("resets with the injection armed", c_rst_arm, 100);
            need_cov("resets during the initialisation", c_rst_init, full ? 300 : 200);
        end
        1: begin
            random_clocks(full ? 30000 : 7000);
            p_near = 80; p_req = 100; random_clocks(full ? 30000 : 7000);
            p_cfg = 60;  random_clocks(full ? 30000 : 7000);
            p_wr = 5; p_flip = 60; p_near = 60; random_clocks(full ? 30000 : 7000);
            p_req = 100; p_cfg = 1; p_flip = 1; random_clocks(full ? 30000 : 7000);
            p_req = 10; p_cfg = 5; random_clocks(full ? 30000 : 7000);
            near_addresses; all_strobes; log_addresses;
            for (int i = 0; i < 5; i++) loaded_reset(i, i == 0);
            need_cov("resets with all registers set", c_rst_set[0] + c_rst_set[1], 5);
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
                    a = rnd();
                    reg_write(1, m[31:0]); reg_write(2, m[63:32]); reg_write(3, {24'd1, m[71:64]});
                    request(1, a, {rnd(), rnd()}, 8'hFF);
                    request(0, a, 0, 0);
                    if (j == i) request(0, a, 0, 0);
                    reg_write(6, 0); reg_write(6, 0);
                    idle(2);
                end
            idle(8);
            need_cov("double errors", c_ue[0], 72*71/2);
            if (c_ue[0] != 72*71/2) fail("number of double errors");
            need_cov("single errors", c_ce[0], 72);
            random_clocks(full ? 40000 : 12000);
            near_addresses; all_syndromes; all_strobes; log_addresses; register_corners;
            loaded_reset(0, 0); loaded_reset(2, 1);
            need_cov("resets with all registers set", c_rst_set[0] + c_rst_set[1], 2);
            need_cov("resets in the last clock of the initialisation", c_rst_last[0], 1);
            need_cov("resets in the last but one", c_rst_last[1], 1);
            quiet;
            // one sweep mends every word with one wrong bit
            for (int i = 0; i < N; i++) begin flip(i, me[i] | 72'd1 << (i % 72) ); @(negedge clk); end
            fl_v = 0;
            for (int i = 0; i < N; i++) request(1, i, {rnd(), rnd()}, 8'hFF);
            for (int i = 0; i < N; i++) begin flip(i, 72'd1 << (i % 72)); @(negedge clk); end
            fl_v = 0;
            idle(5);
            reg_write(0, 32'h3);
            cfg_addr = 5;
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
            span = 8; random_clocks(full ? 10000 : 2000);
            near_addresses; log_addresses;
            dut.scrub_addr = 16'hFF00; saddr = 16'hFF00;    // over the last address
            p_req = 100; p_cfg = 0;
            reg_write(0, 32'h0000_0001);
            cfg_addr = 5; random_clocks(full ? 10000 : 6000);
            for (int i = 0; i < 300; i++) begin cfg_addr = 5; idle(1); end
            for (int i = 0; i < 2000; i++) request(rnd(), 16'hFFF0 + rnd() % 32, {rnd(), rnd()}, rnd());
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
