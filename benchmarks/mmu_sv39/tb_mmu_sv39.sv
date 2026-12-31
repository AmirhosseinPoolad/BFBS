// Self-checking testbench for mmu_sv39: three sizes run the programs of gen_program.py (format there).
//  - every answer (fault code and page number, in order, exactly once) against the reference model
//  - the memory port: addresses, stable requests, one read at a time, and the exact number of reads
//    where the program knows what the caches must have kept
//  - full rate on L1 hits, a bound on the reads one request may wait for, sections cut short by
//    one-clock resets, ready low exactly as long as documented after each of them
`timescale 1ns/1ps

module mmu_run #(
    parameter int IE = 4, DE = 8, L2_AW = 3, CP1 = 4, CP2 = 2, DEFAULT = 0, NSEC = 7,
    parameter string FILE = "small.hex"
) (input logic clk, output logic done, output int errors, output int checks);
    logic        rst = 1;
    logic        i_valid = 0, i_ready, i_resp, d_valid = 0, d_ready, d_rs1 = 0, d_rs2 = 0, d_sum = 0, d_mxr = 0, d_resp;
    logic [63:0] i_va = 0, d_va = 0, m_rdata = 0;
    logic [1:0]  i_priv = 0, i_fault, d_op = 0, d_priv = 0, d_fault;
    logic [43:0] i_ppn, d_ppn;
    logic [15:0] d_asid = 0;
    logic        m_valid, m_ready = 0, m_rvalid = 0, m_rerr = 0;
    logic [52:0] m_addr;
    generate if (DEFAULT) begin : g_d
        mmu_sv39 dut (.*);
    end else begin : g_d
        mmu_sv39 #(.IE(IE), .DE(DE), .L2_AW(L2_AW), .CP1(CP1), .CP2(CP2)) dut (.*);
    end endgenerate

    integer seed = 32'h99, n_sec = 0;
    task fail(input [8*32-1:0] what, input integer n, input [63:0] got, input [63:0] want);
        begin
            errors = errors + 1;
            if (errors < 20) begin
                $display("FAIL %0s section %0d item %0d: %0s: got %0h, expected %0h, t=%0t", FILE, n_sec, n, what, got, want, $time);
                $fflush;
            end
        end
    endtask

    // ------------------------------------------------------------------ program, queues of the two ports
    logic [63:0] prog [0:262143];
    logic [1:0]  iq_priv [0:16383];
    logic [63:0] iq_va [0:16383], iq_e [0:16383], iq_a [0:16383];
    logic [23:0] dq_ctl [0:16383];
    logic [63:0] dq_va [0:16383], dq_e [0:16383], dq_a [0:16383];
    integer      iw = 0, ir = 0, ik = 0, dw = 0, dr = 0, dk = 0;    // written, accepted, answered
    integer      gap = 0, stall = 0, lat = 0;

    // ------------------------------------------------------------------ memory
    logic [63:0] mem [0:131071];                    // 256 frames
    logic        bad [0:131071];
    logic [35:0] ftag [0:255];
    integer      nfr = 0, reads = 0, wait_m = 0;
    logic        pend = 0, held = 0; logic [52:0] ma, ha;
    always @(posedge clk) begin
        if (rst) begin pend = 0; held = 0; end
        else begin
            if (held && (m_valid !== 1'b1 || m_addr !== ha)) fail("memory request withdrawn", reads, m_addr, ha);
            held = m_valid && !m_ready; ha = m_addr;
            if (m_rvalid) pend = 0;
            if (m_valid === 1'bx) fail("m_valid unknown", 0, 0, 0);
            if (m_valid && m_ready) begin
                if (pend) fail("second read outstanding", reads, 1, 0);
                pend = 1; ma = m_addr; reads = reads + 1; wait_m = lat == 0 ? 0 : $urandom(seed) % (lat + 1);
                if (ir > ik && (iacc_rd < reads - bound)) fail("fetch waits too long", ik, reads - iacc_rd, bound);
                if (dr > dk && (dacc_rd < reads - bound)) fail("data access waits too long", dk, reads - dacc_rd, bound);
            end
        end
    end
    // a miss may find a walk of the other port in progress and lose once more: 3 walks of 3 reads
    localparam int bound = 9;
    integer iacc_rd = 0, dacc_rd = 0;               // reads when the oldest open request was accepted
    always @(negedge clk) begin
        m_rvalid = 0; m_rdata = {$urandom(seed), $urandom(seed)}; m_rerr = $urandom(seed);
        if (pend && wait_m == 0) begin
            m_rvalid = 1;
            if (ma[16:9] < nfr && ftag[ma[16:9]] === ma[52:17]) begin m_rdata = mem[ma[16:0]]; m_rerr = bad[ma[16:0]]; end
            else begin m_rdata = 64'h1 | {$urandom(seed), 10'd0}; m_rerr = 1; end      // looks like a pointer
        end else if (pend) wait_m = wait_m - 1;
        m_ready = $urandom(seed) % 100 >= stall;
    end

    // ------------------------------------------------------------------ drivers and checks of the answers
    logic        satp_seen = 0;
    integer      t = 0, i_run = 0, d_run = 0, n_f [0:2];
    logic        i_new [0:16383];
    logic        i_took = 0, d_took = 0, i_go = 0, d_go = 0;
    integer      t_rst = 0;
    logic        seen_ready = 1;
    always @(posedge clk) begin
        t = t + 1; i_took = 0; d_took = 0;
        if (rst) begin
            t_rst = t; seen_ready = 0; i_run = 0; d_run = 0;
        end else begin
            if (i_resp === 1'bx || d_resp === 1'bx || i_ready === 1'bx || d_ready === 1'bx) fail("handshake unknown", 0, 0, 0);
            if (!seen_ready && (i_ready || d_ready)) begin
                seen_ready = 1; checks = checks + 1;
                if (t - t_rst != (1 << L2_AW) + 2 || !i_ready || !d_ready) fail("ready after reset", t - t_rst, {i_ready, d_ready}, (1 << L2_AW) + 2);
            end
            if (d_resp) begin
                if (dk >= dr) fail("data answer without request", dk, 1, 0);
                else begin
                    checks = checks + 1;
                    if ({18'd0, d_fault, d_ppn} !== dq_e[dk] && {18'd0, d_fault, d_ppn} !== dq_a[dk]) fail("data answer", dk, {d_fault, d_ppn}, dq_e[dk]);
                    if (dq_ctl[dk][1:0] == 3) satp_seen = 1;     // a fetch accepted in this clock is a new one
                    n_f[d_fault] = n_f[d_fault] + 1;
                end
                dk = dk + 1; dacc_rd = reads;
            end
            if (i_resp) begin
                if (ik >= ir) fail("fetch answer without request", ik, 1, 0);
                else begin
                    checks = checks + 1;
                    if ({18'd0, i_fault, i_ppn} !== (i_new[ik] ? iq_a[ik] : iq_e[ik])) fail("fetch answer", ik, {i_fault, i_ppn}, i_new[ik] ? iq_a[ik] : iq_e[ik]);
                    n_f[i_fault] = n_f[i_fault] + 1;
                end
                ik = ik + 1; iacc_rd = reads;
            end
            if (d_valid && d_ready) begin
                d_took = 1; if (dr == dk) dacc_rd = reads;
                dr = dr + 1; d_run = d_run + 1;
            end else d_run = 0;
            if (i_valid && i_ready) begin
                i_took = 1; if (ir == ik) iacc_rd = reads;
                i_new[ir] = (iq_e[ir] !== iq_a[ir]) && satp_seen;
                if (iq_e[ir] !== iq_a[ir]) cov_alt[i_new[ir]] = cov_alt[i_new[ir]] + 1;
                ir = ir + 1; i_run = i_run + 1;
            end else i_run = 0;
            if (i_run >= 1 && i_run > i_max) i_max = i_run;
            if (d_run >= 1 && d_run > d_max) d_max = d_run;
        end
    end
    integer i_max = 0, d_max = 0, cov_alt [0:1];
    always @(negedge clk) begin
        if (rst) begin i_valid = 0; d_valid = 0; end
        else begin
            if (i_took || !i_valid) begin
                i_valid = ir < iw && $urandom(seed) % 100 >= gap;
                i_va = i_valid ? iq_va[ir] : {$urandom(seed), $urandom(seed)}; i_priv = i_valid ? iq_priv[ir] : $urandom(seed);
            end
            if (d_took || !d_valid) begin
                // a satp write comes some clocks later, so that fetches get in before and after it
                d_valid = dr < dw && $urandom(seed) % 100 >= gap && (dq_ctl[dr][1:0] != 3 || $urandom(seed) % 8 == 0);
                d_va = d_valid ? dq_va[dr] : {$urandom(seed), $urandom(seed)};
                {d_asid, d_rs2, d_rs1, d_mxr, d_sum, d_priv, d_op} = d_valid ? dq_ctl[dr] : $urandom(seed);
            end
        end
    end

    // ------------------------------------------------------------------ interpreter
    integer fd, pc, sec, i, cut, resets, w, n_abort = 0;
    logic   timeout;
    task drain;
        begin
            for (w = 0; w < 400000 && (ik < iw || dk < dw) && cut != 0; w = w + 1) begin
                @(negedge clk); if (cut > 0) cut = cut - 1;
            end
            if (w == 400000) fail("no progress", ik, dk, dw);
            if (cut != 0) begin                     // all answered: nothing may follow
                repeat (3) @(negedge clk);
                iw = 0; ir = 0; ik = 0; dw = 0; dr = 0; dk = 0; satp_seen = 0;
            end
        end
    endtask
    initial begin
        done = 0; errors = 0; checks = 0;
        for (i = 0; i < 3; i = i + 1) n_f[i] = 0;
        cov_alt[0] = 0; cov_alt[1] = 0;
        for (i = 0; i < 262144; i = i + 1) prog[i] = 0;
        fd = $fopen(FILE, "r"); i = 0;
        if (fd != 0) while (i < 262143 && $fscanf(fd, "%h", prog[i]) == 1) i = i + 1;
        if (i == 0 || i == 262143) fail("program missing or too long", 0, i, 0);
        pc = 0; sec = 0; cut = -1; resets = 0;
        @(negedge clk);
        while (prog[pc] != 0 && errors < 200) begin
            if (cut == 0) begin                     // leave this run of the section
                n_abort = n_abort + 1; pc = sec;
            end
            case (prog[pc])
                1: begin
                    if (pc != sec || n_sec == 0) begin sec = pc; resets = prog[pc+1]; n_sec = n_sec + 1; end
                    rst = 1; iw = 0; ir = 0; ik = 0; dw = 0; dr = 0; dk = 0; satp_seen = 0; reads = 0;
                    i_valid = 0; d_valid = 0; m_rvalid = 0;
                    @(negedge clk); rst = 0;
                    cut = resets > 0 ? 1 + $urandom(seed) % (resets % 2 ? 60 : 9000) : -1; resets = resets - 1;
                    nfr = prog[pc+2];
                    for (i = 0; i < nfr; i = i + 1) ftag[i] = prog[pc+3+i][43:8];
                    for (i = 0; i < 131072; i = i + 1) begin mem[i] = 0; bad[i] = 0; end
                    pc = pc + 3 + nfr;
                end
                2: begin mem[prog[pc+1]] = prog[pc+2]; bad[prog[pc+1]] = prog[pc+3]; pc = pc + 4; end
                3: begin iq_priv[iw] = prog[pc+1]; iq_va[iw] = prog[pc+2]; iq_e[iw] = prog[pc+3]; iq_a[iw] = prog[pc+4]; iw = iw + 1; pc = pc + 5; end
                4, 9: begin
                    dq_ctl[dw] = prog[pc+1]; dq_va[dw] = prog[pc+2]; dq_e[dw] = prog[pc+3];
                    dq_a[dw] = prog[pc] == 9 ? prog[pc+4] : prog[pc+3];
                    dw = dw + 1; pc = pc + (prog[pc] == 9 ? 5 : 4);
                end
                5: begin drain; pc = pc + 1; end
                6: begin
                    drain;
                    if (cut != 0) begin
                        if (prog[pc+1] != ~64'd0) begin checks = checks + 1; if (reads != prog[pc+1]) fail("memory reads", pc, reads, prog[pc+1]); end
                        reads = 0; iacc_rd = 0; dacc_rd = 0; pc = pc + 2;
                    end
                end
                7: begin gap = prog[pc+1]; stall = prog[pc+2]; lat = prog[pc+3]; pc = pc + 4; end
                8: begin
                    i_max = 0; d_max = 0;
                    drain;
                    if (cut != 0) begin
                        checks = checks + 1;
                        if ((prog[pc+1] == 1 ? d_max : i_max) < prog[pc+2]) fail("accesses per clock", pc, prog[pc+1] == 1 ? d_max : i_max, prog[pc+2]);
                        pc = pc + 3;
                    end
                end
                default: begin fail("program", pc, prog[pc], 0); pc = 262143; end
            endcase
        end
        drain;
        $display("%0s: %0d checks, %0d errors; answers ok %0d, page fault %0d, access fault %0d; %0d runs cut short; fetches around a satp write: old %0d, new %0d",
                 FILE, checks, errors, n_f[0], n_f[1], n_f[2], n_abort, cov_alt[0], cov_alt[1]);
        if (n_sec != NSEC || n_abort != 12 || cov_alt[0] < 20 || cov_alt[1] < 20 || n_f[2] < 100) fail("coverage", n_sec, n_abort, 12);
        $fflush;
        done = 1;
    end
endmodule

module tb_mmu_sv39;
    logic clk = 0;
    always #5 clk = !clk;
    wire [2:0] d;
    int e [0:2];
    int n [0:2];
    mmu_run #(.IE(2), .DE(2), .L2_AW(1), .CP1(2), .CP2(2), .FILE("tiny.hex")) u0 (clk && d[0] !== 1'b1, d[0], e[0], n[0]);
    mmu_run #(.FILE("small.hex")) u1 (clk && d[1] !== 1'b1, d[1], e[1], n[1]);
    mmu_run #(.IE(32), .DE(32), .L2_AW(8), .CP1(8), .CP2(4), .DEFAULT(1), .FILE("full.hex")) u2 (clk && d[2] !== 1'b1, d[2], e[2], n[2]);
    initial begin
        wait (&d === 1'b1);
        if (e[0] + e[1] + e[2] == 0 && n[0] > 10000 && n[1] > 20000 && n[2] > 30000) $display("PASS (%0d checks)", n[0] + n[1] + n[2]);
        else $display("FAIL: %0d errors", e[0] + e[1] + e[2]);
        $finish;
    end
    initial begin #50000000; $display("FAIL: timeout"); $finish; end
endmodule
